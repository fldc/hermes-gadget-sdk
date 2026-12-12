// The motion task: reads acceleration at 10 Hz (5 Hz on the watch) on its own device
// handle on the shared I2C bus, maps the axes into the device frame and keeps
// milli-g in atomics. It posts no events: a latest-value sensor at
// 10 Hz would only fill the event queue. The app task polls samples() and calls
// App::on_motion only when the count moved, so a sensor that stops answering
// goes stale in the core instead of repeating its last sample.
#include "port.hpp"  // first: pulls in FreeRTOS.h ahead of task.h/queue.h

#include <cstring>

#include "esp_log.h"
#include "freertos/task.h"

namespace hgp {
namespace {

const char* TAG = "hg.motion";
constexpr uint32_t kPeriodMs = 100;  // 10 Hz, inside the core's 5-25 Hz window

}  // namespace

bool MotionInput::begin(const ImuConfig& cfg, i2c_master_bus_handle_t bus) {
  if (!bus || !cfg.enabled) return false;
  cfg_ = cfg;
  if (i2c_master_probe(bus, cfg.addr, 50) != ESP_OK) {
    ESP_LOGW(TAG, "no IMU at 0x%02x; face-down sleep stays off", cfg.addr);
    return false;
  }
  i2c_device_config_t dev = {};
  dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev.device_address = cfg.addr;
  dev.scl_speed_hz = 400000;
  if (i2c_master_bus_add_device(bus, &dev, &dev_) != ESP_OK) return false;
  if (!start_chip()) {
    chip_.reset();
    bmi270_.reset();
    i2c_master_bus_rm_device(dev_);
    dev_ = nullptr;
    ESP_LOGW(TAG, "the IMU at 0x%02x answered but did not start", cfg.addr);
    return false;
  }
  if (xTaskCreate(&MotionInput::task, "hg-motion", 3072, this, 5, nullptr) != pdPASS) {
    ESP_LOGE(TAG, "could not start the motion task; face-down sleep stays off");
    chip_.reset();
    bmi270_.reset();
    i2c_master_bus_rm_device(dev_);
    dev_ = nullptr;
    return false;
  }
  ESP_LOGI(TAG, "%s ready", chip_name());
  return true;
}

bool MotionInput::start_chip() {
  const auto read = [this](uint8_t reg, uint8_t* data, size_t size) {
    return i2c_master_transmit_receive(dev_, &reg, 1, data, size, 50) == ESP_OK;
  };
  // The reset's boot time. pdMS_TO_TICKS rounds down (one tick at 100 Hz)
  // and the current tick is partly gone: two more ticks make the wait at least `ms`.
  const auto delay = [](uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms) + 2); };
  if (cfg_.chip == ImuChip::Bma4) {
    // Bosch BMA423/BMA456, low-power acceleration only. No feature engine.
    if (!read(0x00, &bma_id_, 1) || (bma_id_ != 0x13 && bma_id_ != 0x16)) return false;
    const auto write = [this, &delay](uint8_t reg, uint8_t value) {
      const uint8_t buf[] = {reg, value};
      if (i2c_master_transmit(dev_, buf, sizeof(buf), 50) != ESP_OK) return false;
      delay(1);  // leave at least 450 us between writes in advanced power save
      return true;
    };
    return write(0x7c, 0x03) &&  // advanced power save
           write(0x41, 0x00) &&  // +/- 2 g
           write(0x40, 0x15) &&  // low power, average two samples, 12.5 Hz
           write(0x7d, 0x04);    // accelerometer only
  }
  if (cfg_.chip == ImuChip::Bmi270) {
    bmi270_ = std::make_unique<hg::Bmi270>(
        read,
        [this](uint8_t reg, const uint8_t* data, size_t size) {
          uint8_t buf[hg::Bmi270::kBurst + 1];
          if (size > hg::Bmi270::kBurst) return false;
          buf[0] = reg;
          std::memcpy(buf + 1, data, size);
          return i2c_master_transmit(dev_, buf, size + 1, 50) == ESP_OK;
        },
        delay);
    return bmi270_->begin();
  }
  chip_ = std::make_unique<hg::Qmi8658>(
      read,
      [this](uint8_t reg, uint8_t value) {
        const uint8_t buf[2] = {reg, value};
        return i2c_master_transmit(dev_, buf, sizeof(buf), 50) == ESP_OK;
      },
      delay);
  return chip_->begin();
}

bool MotionInput::read_chip(int16_t mg[3]) {
  if (cfg_.chip == ImuChip::Bma4) {
    uint8_t reg = 0x12, data[6];
    if (i2c_master_transmit_receive(dev_, &reg, 1, data, sizeof(data), 50) != ESP_OK) return false;
    // Both chips left-align the signed reading (12 or 16 bits) in a 16-bit word.
    for (int i = 0; i < 3; ++i) {
      const int16_t raw = static_cast<int16_t>(data[2 * i] | (data[2 * i + 1] << 8));
      mg[i] = static_cast<int16_t>(raw * 1000 / 16384);
    }
    return true;
  }
  return bmi270_ ? bmi270_->read(mg) : chip_->read(mg);
}

void MotionInput::latest(int16_t& x, int16_t& y, int16_t& z) const {
  x = x_.load(std::memory_order_relaxed);
  y = y_.load(std::memory_order_relaxed);
  z = z_.load(std::memory_order_relaxed);
}

void MotionInput::task(void* arg) {
  auto* self = static_cast<MotionInput*>(arg);
  int32_t smooth[3] = {0, 0, 0};
  const bool watch = self->cfg_.chip == ImuChip::Bma4;
  bool have = false;
  for (;;) {
    int16_t mg[3];
    if (self->read_chip(mg)) {
      const int16_t src[3] = {mg[0], mg[1], mg[2]};
      const int8_t from[3] = {self->cfg_.x_from, self->cfg_.y_from, self->cfg_.z_from};
      const int8_t sign[3] = {self->cfg_.x_sign, self->cfg_.y_sign, self->cfg_.z_sign};
      for (int i = 0; i < 3; ++i) {
        const int32_t mapped = src[from[i]] * sign[i];
        // Wrist turns use consecutive raw samples. Other boards smooth with alpha 0.5.
        smooth[i] = have && !watch ? (smooth[i] + mapped) / 2 : mapped;
      }
      self->x_.store(static_cast<int16_t>(smooth[0]), std::memory_order_relaxed);
      self->y_.store(static_cast<int16_t>(smooth[1]), std::memory_order_relaxed);
      self->z_.store(static_cast<int16_t>(smooth[2]), std::memory_order_relaxed);
      self->samples_.fetch_add(1, std::memory_order_release);  // publishes the sample above
      have = true;
    }  // a failed read skips the sample
    vTaskDelay(pdMS_TO_TICKS(watch ? 200 : kPeriodMs));
  }
}

}  // namespace hgp
