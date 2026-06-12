#include "roode.h"

namespace esphome {
namespace roode {

static const char *const TAG = "Roode";
static const char *const SETUP = "Setup";
static const char *const CALIBRATION = "Sensor Calibration";

static const char *vl53l1_status_str(VL53L1_Error code) {
  switch (code) {
    case 0:   return "OK";
    case -1:  return "CALIBRATION_WARNING";
    case -2:  return "MIN_CLIPPED";
    case -3:  return "UNDEFINED";
    case -4:  return "INVALID_PARAMS";
    case -5:  return "NOT_SUPPORTED";
    case -6:  return "RANGE_ERROR";
    case -7:  return "TIME_OUT";
    case -8:  return "MODE_NOT_SUPPORTED";
    case -9:  return "BUFFER_TOO_SMALL";
    case -10: return "COMMS_BUFFER_TOO_SMALL";
    case -11: return "GPIO_NOT_EXISTING";
    case -12: return "GPIO_NOT_SUPPORTED";
    case -13: return "CONTROL_INTERFACE";
    case -14: return "INVALID_COMMAND";
    case -15: return "DIVISION_BY_ZERO";
    default:  return "UNKNOWN";
  }
}

void Roode::dump_config() {
  ESP_LOGCONFIG(TAG, "Roode:");
  ESP_LOGCONFIG(TAG, "  Sample size: %d", samples);
  LOG_UPDATE_INTERVAL(this);
  entry.dump_config();
  exit.dump_config();
}

void Roode::setup() {
  ESP_LOGI(SETUP, "Booting Roode %s", VERSION);
  if (version_sensor != nullptr) {
    version_sensor->publish_state(VERSION);
  }
  ESP_LOGI(SETUP, "Using sampling with sampling size: %d", samples);

  if (this->distanceSensor->is_failed()) {
    this->mark_failed();
    ESP_LOGE(TAG, "Roode cannot be setup without a valid VL53L1X sensor");
    return;
  }

  left_zone_ = invert_direction_ ? &exit : &entry;
  reset_path_tracking();
  calibrate_zones();
  this->high_freq_.start();
}

void Roode::update() {
  if (distance_entry != nullptr) {
    distance_entry->publish_state(entry.getDistance());
  }
  if (distance_exit != nullptr) {
    distance_exit->publish_state(exit.getDistance());
  }
}

void Roode::loop() {
  App.feed_wdt();
  Zone *next_zone = this->current_zone == &this->entry ? &this->exit : &this->entry;
  // The next zone's ROI is programmed into the sensor before this frame's
  // interrupt is cleared, so frames alternate zones without stop/start cycles.
  bool fresh = this->current_zone->readDistance(distanceSensor, &next_zone->roi);
  if (!fresh) {
    return;
  }
  this->sensor_status = this->current_zone->sensor_status;
  if (handle_sensor_status()) {
    path_tracking(this->current_zone);
  }
  this->current_zone = next_zone;
}

bool Roode::handle_sensor_status() {
  // Codes -1..-27 are hard errors; -28..-40 are warnings that still yield a valid reading.
  const bool error = (sensor_status != VL53L1_ERROR_NONE && sensor_status > -28);
  if (error) {
    ESP_LOGE(TAG, "Ranging failed with an error. status: %d", sensor_status);
    if (status_sensor != nullptr) {
      status_sensor->publish_state(sensor_status);
    }
    if (status_text_sensor_ != nullptr) {
      status_text_sensor_->publish_state(vl53l1_status_str(sensor_status));
    }
  } else if (last_sensor_status != VL53L1_ERROR_NONE) {
    // Recovery: transition from error back to OK
    if (status_sensor != nullptr) {
      status_sensor->publish_state(sensor_status);
    }
    if (status_text_sensor_ != nullptr) {
      status_text_sensor_->publish_state(vl53l1_status_str(VL53L1_ERROR_NONE));
    }
  }
  last_sensor_status = sensor_status;
  sensor_status = VL53L1_ERROR_NONE;
  return !error;
}

void Roode::path_tracking(Zone *zone) {
  int CurrentZoneStatus = NOBODY;
  int AllZonesCurrentStatus = 0;
  int AnEventHasOccured = 0;

  // Use sliding-window minimum to debounce noisy readings — a single close reading
  // should trigger SOMEONE, so min is more reliable than last or average distance.
  if (zone->getMinDistance() < zone->threshold.max && zone->getMinDistance() > zone->threshold.min) {
    CurrentZoneStatus = SOMEONE;
    // Only publish true on the NOBODY→SOMEONE transition, not every frame.
    if (presence_sensor != nullptr && left_previous_status_ == NOBODY && right_previous_status_ == NOBODY) {
      presence_sensor->publish_state(true);
    }
  }

  // left zone
  if (zone == this->left_zone_) {
    if (CurrentZoneStatus != left_previous_status_) {
      AnEventHasOccured = 1;
      if (CurrentZoneStatus == SOMEONE) {
        AllZonesCurrentStatus += 1;
      }
      if (right_previous_status_ == SOMEONE) {
        AllZonesCurrentStatus += 2;
      }
      left_previous_status_ = CurrentZoneStatus;
    }
  }
  // right zone
  else {
    if (CurrentZoneStatus != right_previous_status_) {
      AnEventHasOccured = 1;
      if (CurrentZoneStatus == SOMEONE) {
        AllZonesCurrentStatus += 2;
      }
      if (left_previous_status_ == SOMEONE) {
        AllZonesCurrentStatus += 1;
      }
      right_previous_status_ = CurrentZoneStatus;
    }
  }

  if (AnEventHasOccured) {
    ESP_LOGD(TAG, "Event has occured, AllZonesCurrentStatus: %d", AllZonesCurrentStatus);

    if ((left_previous_status_ == NOBODY) && (right_previous_status_ == NOBODY)) {
      ESP_LOGD(TAG, "Nobody anywhere, AllZonesCurrentStatus: %d", AllZonesCurrentStatus);
      if (path_track_filling_size_ == 4) {
        // path_track encodes zone activity as: left=1, right=2, both=3.
        // Entry sequence: right first (2), both (3), left last (1) → [2,3,1]
        // Exit  sequence: left first (1), both (3), right last (2) → [1,3,2]
        if ((path_track_[1] == 1) && (path_track_[2] == 3) && (path_track_[3] == 2)) {
          ESP_LOGI("Roode pathTracking", "Exit detected.");
          this->updateCounter(-1);
          if (entry_exit_event_sensor != nullptr) {
            entry_exit_event_sensor->publish_state("Exit");
          }
        } else if ((path_track_[1] == 2) && (path_track_[2] == 3) && (path_track_[3] == 1)) {
          ESP_LOGI("Roode pathTracking", "Entry detected.");
          this->updateCounter(1);
          if (entry_exit_event_sensor != nullptr) {
            entry_exit_event_sensor->publish_state("Entry");
          }
        } else {
          ESP_LOGD(TAG, "Unmatched path sequence [%d,%d,%d] — crossing not counted", path_track_[1], path_track_[2],
                   path_track_[3]);
        }
      } else if (path_track_filling_size_ > 2) {
        ESP_LOGD(TAG, "Incomplete path sequence [%d,%d] (%d events) — not counted", path_track_[1], path_track_[2],
                 path_track_filling_size_ - 1);
      }
      path_track_filling_size_ = 1;
    } else {
      if (path_track_filling_size_ == 4) {
        // More than 4 events before the doorway cleared (dwell, door swing,
        // noise). Clamp like the original ST algorithm: overwrite the last
        // slot. Never reset zone statuses here — they describe a person who
        // is still in the FOV, and clearing them re-triggers phantom events.
        path_track_[3] = AllZonesCurrentStatus;
      } else {
        path_track_[path_track_filling_size_] = AllZonesCurrentStatus;
        path_track_filling_size_++;
      }
    }
  }

  if (presence_sensor != nullptr && presence_sensor->state) {
    if (left_previous_status_ == NOBODY && right_previous_status_ == NOBODY) {
      presence_sensor->publish_state(false);
    }
  }
}

void Roode::updateCounter(int delta) {
  if (this->people_counter == nullptr) {
    return;
  }
  auto next = std::max(0.0f, this->people_counter->state + (float) delta);
  ESP_LOGI(TAG, "Updating people count: %d", (int) next);
  auto call = this->people_counter->make_call();
  call.set_value(next);
  call.perform();
}

void Roode::recalibration() {
  current_zone = &entry;
  reset_path_tracking();
  calibrate_zones();
}

void Roode::reset_path_tracking() {
  path_track_[0] = path_track_[1] = path_track_[2] = path_track_[3] = 0;
  path_track_filling_size_ = 1;
  left_previous_status_ = NOBODY;
  right_previous_status_ = NOBODY;
}

const vl53l1x::RangingMode *Roode::determine_ranging_mode(uint16_t average_entry_zone_distance,
                                                          uint16_t average_exit_zone_distance) {
  // Only min matters: max >= min so all "max > threshold" guards in the original were always true.
  uint16_t min = std::min(average_entry_zone_distance, average_exit_zone_distance);
  if (min <= short_distance_threshold) {
    return vl53l1x::Ranging::Short;
  }
  if (min <= medium_distance_threshold) {
    return vl53l1x::Ranging::Medium;
  }
  if (min <= medium_long_distance_threshold) {
    return vl53l1x::Ranging::Long;
  }
  if (min <= long_distance_threshold) {
    return vl53l1x::Ranging::Longer;
  }
  return vl53l1x::Ranging::Longest;
}

void Roode::calibrate_zones() {
  ESP_LOGI(SETUP, "Calibrating sensor zones");

  entry.reset_roi(orientation_ == Parallel ? 167 : 195);
  exit.reset_roi(orientation_ == Parallel ? 231 : 60);

  calibrateDistance();

  entry.roi_calibration(entry.threshold.idle, exit.threshold.idle, orientation_);
  entry.calibrateThreshold(distanceSensor, number_attempts);
  exit.roi_calibration(entry.threshold.idle, exit.threshold.idle, orientation_);
  exit.calibrateThreshold(distanceSensor, number_attempts);

  App.feed_wdt();
  publish_sensor_configuration(entry, exit);
  ESP_LOGI(SETUP, "Finished calibrating sensor zones");
}

void Roode::calibrateDistance() {
  auto *const initial = distanceSensor->get_ranging_mode_override().value_or(vl53l1x::Ranging::Longest);
  distanceSensor->set_ranging_mode(initial);

  entry.calibrateThreshold(distanceSensor, number_attempts);
  exit.calibrateThreshold(distanceSensor, number_attempts);

  if (distanceSensor->get_ranging_mode_override().has_value()) {
    return;
  }
  auto *mode = determine_ranging_mode(entry.threshold.idle, exit.threshold.idle);
  if (mode != initial) {
    distanceSensor->set_ranging_mode(mode);
  }
}

void Roode::publish_sensor_configuration(Zone &entry, Zone &exit) {
  if (max_threshold_entry_sensor != nullptr) {
    max_threshold_entry_sensor->publish_state(entry.threshold.max);
  }
  if (max_threshold_exit_sensor != nullptr) {
    max_threshold_exit_sensor->publish_state(exit.threshold.max);
  }
  if (min_threshold_entry_sensor != nullptr) {
    min_threshold_entry_sensor->publish_state(entry.threshold.min);
  }
  if (min_threshold_exit_sensor != nullptr) {
    min_threshold_exit_sensor->publish_state(exit.threshold.min);
  }
  if (entry_roi_height_sensor != nullptr) {
    entry_roi_height_sensor->publish_state(entry.roi.height);
  }
  if (entry_roi_width_sensor != nullptr) {
    entry_roi_width_sensor->publish_state(entry.roi.width);
  }
  if (exit_roi_height_sensor != nullptr) {
    exit_roi_height_sensor->publish_state(exit.roi.height);
  }
  if (exit_roi_width_sensor != nullptr) {
    exit_roi_width_sensor->publish_state(exit.roi.width);
  }
}

}  // namespace roode
}  // namespace esphome
