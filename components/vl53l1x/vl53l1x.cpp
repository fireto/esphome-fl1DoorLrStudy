#include "vl53l1x.h"

namespace esphome {
namespace vl53l1x {

static const char *const TAG = "VL53L1X";

void VL53L1X::dump_config() {
  ESP_LOGCONFIG(TAG, "VL53L1X:");
  LOG_I2C_DEVICE(this);
  if (this->ranging_mode != nullptr) {
    ESP_LOGCONFIG(TAG, "  Ranging: %s", this->ranging_mode->name);
  }
  if (offset.has_value()) {
    ESP_LOGCONFIG(TAG, "  Offset: %dmm", this->offset.value());
  }
  if (xtalk.has_value()) {
    ESP_LOGCONFIG(TAG, "  XTalk: %dcps", this->xtalk.value());
  }
  if (this->interrupt_pin != nullptr) {
    LOG_PIN("  Interrupt Pin: ", this->interrupt_pin);
  }
  if (this->xshut_pin != nullptr) {
    LOG_PIN("  XShut Pin: ", this->xshut_pin);
  }
}

void VL53L1X::setup() {
  ESP_LOGD(TAG, "Beginning setup");

  // Bind the ESPHome I2C device to the platform layer before any sensor I/O.
  vl53l1x_i2c_set_device(this);

  // TODO use xshut_pin, if given, to change address
  auto status = this->init();
  if (status != VL53L1_ERROR_NONE) {
    this->mark_failed();
    return;
  }
  ESP_LOGD(TAG, "Device initialized");

  if (this->offset.has_value()) {
    ESP_LOGI(TAG, "Setting offset calibration to %d", this->offset.value());
    status = this->sensor.SetOffsetInMm(this->offset.value());
    if (status != VL53L1_ERROR_NONE) {
      ESP_LOGE(TAG, "Could not set offset calibration, error code: %d", status);
      this->mark_failed();
      return;
    }
  }

  if (this->xtalk.has_value()) {
    ESP_LOGI(TAG, "Setting crosstalk calibration to %d", this->xtalk.value());
    status = this->sensor.SetXTalk(this->xtalk.value());
    if (status != VL53L1_ERROR_NONE) {
      ESP_LOGE(TAG, "Could not set crosstalk calibration, error code: %d", status);
      this->mark_failed();
      return;
    }
  }

  if (this->interrupt_pin != nullptr) {
    this->interrupt_pin->setup();
    this->interrupt_pin->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
    ESP_LOGI(TAG, "Interrupt pin configured (active LOW)");
  }

  ESP_LOGI(TAG, "Setup complete");
}

VL53L1_Error VL53L1X::init() {
  ESP_LOGD(TAG, "Trying to initialize");

  VL53L1_Error status;

  // Verify this is actually a VL53L1X before proceeding.
  // Valid model IDs: 0xEACC (VL53L1X) and 0xEBAA (VL53L1CB).
  // This check prevents false-positive init on other I2C devices at address 0x29.
  uint16_t model_id = 0;
  status = sensor.GetSensorId(&model_id);
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Failed to read model ID, error: %d", status);
    return status;
  }
  if (model_id != 0xEACC && model_id != 0xEBAA) {
    ESP_LOGE(TAG, "Device at 0x%02X is not a VL53L1X (model_id=0x%04X, expected 0xEACC or 0xEBAA)", address_, model_id);
    return VL53L1_ERROR_CONTROL_INTERFACE;
  }
  ESP_LOGD(TAG, "VL53L1X model ID confirmed: 0x%04X", model_id);

  // If address is non-default, set and try again.
  if (address_ != (sensor.GetI2CAddress() >> 1)) {
    ESP_LOGD(TAG, "Setting different address");
    status = sensor.SetI2CAddress(address_ << 1);
    if (status != VL53L1_ERROR_NONE) {
      ESP_LOGE(TAG, "Failed to change address. Error: %d", status);
      return status;
    }
  }

  status = wait_for_boot();
  if (status != VL53L1_ERROR_NONE) {
    return status;
  }

  ESP_LOGD(TAG, "Found device, initializing...");
  status = sensor.Init();
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Could not initialize device, error code: %d", status);
    return status;
  }

  return status;
}

VL53L1_Error VL53L1X::wait_for_boot() {
  // Wait for firmware to copy NVM device_state into registers.
  // The sensor ACKs its I2C address immediately after reset but may NACK
  // register reads until the firmware boot is complete (~1-3 ms).  Do NOT
  // exit on the first I2C error – keep polling until the timeout expires.
  delayMicroseconds(1200);

  uint8_t device_state = 0;
  auto start = millis();
  while ((millis() - start) < this->timeout) {
    VL53L1_Error status = get_device_state(&device_state);
    if (status == VL53L1_ERROR_NONE && (device_state & 0x01) == 0x01) {
      ESP_LOGD(TAG, "Finished waiting for boot. Device state: %d", device_state);
      return VL53L1_ERROR_NONE;
    }
    delay(1);
    App.feed_wdt();
  }

  ESP_LOGW(TAG, "Timed out waiting for boot. state: %d", device_state);
  return VL53L1_ERROR_TIME_OUT;
}

VL53L1_Error VL53L1X::get_device_state(uint8_t *device_state) {
  VL53L1_Error status = sensor.GetBootState(device_state);
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Failed to read device state. error: %d", status);
    return status;
  }

  // Our own logic...device_state is 255 when unable to complete read
  // Not sure why and why other libraries don't account for this.
  // Maybe somehow this is supposed to be 0, and it is getting messed up in I2C layer.
  if (*device_state == 255) {
    *device_state = 98;  // Unknown
  }

  ESP_LOGV(TAG, "Device state: %d", *device_state);

  return VL53L1_ERROR_NONE;
}

void VL53L1X::set_ranging_mode(const RangingMode *mode) {
  if (this->is_failed()) {
    ESP_LOGE(TAG, "Cannot set ranging mode while component is failed");
    return;
  }

  // Distance mode / timing budget must not be changed while ranging is active.
  if (this->ranging_active_) {
    this->sensor.StopRanging();
    this->ranging_active_ = false;
  }

  auto status = this->sensor.SetDistanceMode(mode->mode);
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Could not set distance mode: %d, error code: %d", mode->mode, status);
    return;
  }

  status = this->sensor.SetTimingBudgetInMs(mode->timing_budget);
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Could not set timing budget: %d ms, error code: %d", mode->timing_budget, status);
    return;
  }

  status = this->sensor.SetInterMeasurementInMs(mode->delay_between_measurements);
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Could not set measurement delay: %d ms, error code: %d", mode->delay_between_measurements, status);
    return;
  }

  this->ranging_mode = mode;
  ESP_LOGI(TAG, "Set ranging mode: %s", mode->name);
}

VL53L1_Error VL53L1X::apply_roi_(const ROI &roi) {
  ESP_LOGVV(TAG, "Setting new ROI: { width: %d, height: %d, center: %d }", roi.width, roi.height, roi.center);
  auto status = this->sensor.SetROI(roi.width, roi.height);
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Could not set ROI width/height, error code: %d", status);
    return status;
  }
  status = this->sensor.SetROICenter(roi.center);
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Could not set ROI center, error code: %d", status);
  }
  return status;
}

optional<uint16_t> VL53L1X::read_distance(ROI *roi, const ROI *next_roi, VL53L1_Error &status) {
  if (this->is_failed()) {
    ESP_LOGW(TAG, "Cannot read distance while component is failed");
    return {};
  }

  // The in-flight frame belongs to last_roi. If the caller wants a different
  // zone (startup, recalibration), the pipeline must be resynced via stop/start.
  // In steady alternation this never triggers: the previous read already
  // programmed this caller's ROI as next_roi.
  if (this->ranging_active_ && (!this->last_roi.has_value() || *roi != this->last_roi.value())) {
    this->sensor.StopRanging();
    this->ranging_active_ = false;
  }

  // Phase 1: start continuous ranging (returns {} — caller retries next loop()).
  if (!this->ranging_active_) {
    if (!this->last_roi.has_value() || *roi != this->last_roi.value()) {
      status = this->apply_roi_(*roi);
      if (status != VL53L1_ERROR_NONE) {
        return {};
      }
      this->last_roi = *roi;
    }
    status = this->sensor.StartRanging();
    if (status != VL53L1_ERROR_NONE) {
      ESP_LOGE(TAG, "Could not start ranging, error code: %d", status);
      return {};
    }
    this->ranging_active_ = true;
    this->ranging_start_time_ = millis();
    return {};  // Not ready yet — try again next loop()
  }

  // Phase 2: non-blocking data-ready check.
  if ((millis() - this->ranging_start_time_) > 2000) {
    ESP_LOGE(TAG, "Timed out waiting for distance measurement");
    status = VL53L1_ERROR_TIME_OUT;
    this->sensor.StopRanging();
    this->ranging_active_ = false;
    return {};
  }

  bool dataReady = false;
  if (this->interrupt_pin != nullptr) {
    // INT is open-drain active-LOW: LOW = data ready, no I2C needed.
    // If the pin hasn't fired after 2x the expected measurement window,
    // the wire is likely not connected — fall back to I2C polling.
    uint32_t elapsed = millis() - this->ranging_start_time_;
    uint32_t expected_ms = this->ranging_mode != nullptr
                               ? (uint32_t)(this->ranging_mode->delay_between_measurements) * 2
                               : 500;
    if (this->interrupt_pin->digital_read() == 0) {
      dataReady = true;
    } else if (elapsed > expected_ms) {
      ESP_LOGW(TAG, "INT pin did not fire after %dms — falling back to I2C poll (wire connected?)", elapsed);
      uint8_t ready = false;
      status = this->sensor.CheckForDataReady(&ready);
      if (status != VL53L1_ERROR_NONE) {
        ESP_LOGE(TAG, "Failed to check if data is ready, error code: %d", status);
        this->sensor.StopRanging();
        this->ranging_active_ = false;
        return {};
      }
      dataReady = ready;
    }
  } else {
    uint8_t ready = false;
    status = this->sensor.CheckForDataReady(&ready);
    if (status != VL53L1_ERROR_NONE) {
      ESP_LOGE(TAG, "Failed to check if data is ready, error code: %d", status);
      this->sensor.StopRanging();
      this->ranging_active_ = false;
      return {};
    }
    dataReady = ready;
  }
  if (!dataReady) {
    return {};  // Not ready yet — caller will retry next loop()
  }

  // Phase 3: data is ready — read it, program the next zone's ROI, then clear
  // the interrupt. Ranging stays active: in autonomous mode the next frame only
  // starts after the interrupt is cleared, so the new ROI applies to it and the
  // pipeline alternates zones with zero stop/start overhead.
  uint16_t distance;
  status = this->sensor.GetDistanceInMm(&distance);
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Could not get distance, error code: %d", status);
    this->sensor.StopRanging();
    this->ranging_active_ = false;
    return {};
  }

  if (next_roi != nullptr && (!this->last_roi.has_value() || *next_roi != this->last_roi.value())) {
    status = this->apply_roi_(*next_roi);
    if (status != VL53L1_ERROR_NONE) {
      // ROI state is now unknown — stop so the next call resyncs cleanly.
      this->sensor.StopRanging();
      this->ranging_active_ = false;
      return {distance};  // This frame's reading is still valid
    }
    this->last_roi = *next_roi;
  }

  status = this->sensor.ClearInterrupt();
  if (status != VL53L1_ERROR_NONE) {
    ESP_LOGE(TAG, "Could not clear interrupt, error code: %d", status);
    this->sensor.StopRanging();
    this->ranging_active_ = false;
    return {distance};  // This frame's reading is still valid
  }

  this->ranging_start_time_ = millis();  // Timeout window restarts per frame
  ESP_LOGV(TAG, "Finished distance read: %d", distance);
  return {distance};
}

}  // namespace vl53l1x
}  // namespace esphome
