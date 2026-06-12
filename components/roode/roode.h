#pragma once
#include <math.h>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/application.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "../vl53l1x/vl53l1x.h"
#include "orientation.h"
#include "zone.h"

using TofSensor = esphome::vl53l1x::VL53L1X;

namespace esphome {
namespace roode {

constexpr int NOBODY = 0;
constexpr int SOMEONE = 1;

#define VERSION "1.5.1"

class Roode : public PollingComponent {
 public:
  void setup() override;
  void update() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::PROCESSOR; };

  TofSensor *get_tof_sensor() { return this->distanceSensor; }
  void set_tof_sensor(TofSensor *sensor) { this->distanceSensor = sensor; }
  void set_invert_direction(bool dir) { invert_direction_ = dir; }
  void set_orientation(Orientation val) { orientation_ = val; }
  void set_sampling_size(uint8_t size) {
    samples = size;
    entry.set_max_samples(size);
    exit.set_max_samples(size);
  }
  void set_number_attempts(int n) { this->number_attempts = n; }
  void set_distance_entry(sensor::Sensor *s) { distance_entry = s; }
  void set_distance_exit(sensor::Sensor *s) { distance_exit = s; }
  void set_people_counter(number::Number *counter) { this->people_counter = counter; }
  void set_max_threshold_entry_sensor(sensor::Sensor *s) { max_threshold_entry_sensor = s; }
  void set_max_threshold_exit_sensor(sensor::Sensor *s) { max_threshold_exit_sensor = s; }
  void set_min_threshold_entry_sensor(sensor::Sensor *s) { min_threshold_entry_sensor = s; }
  void set_min_threshold_exit_sensor(sensor::Sensor *s) { min_threshold_exit_sensor = s; }
  void set_entry_roi_height_sensor(sensor::Sensor *s) { entry_roi_height_sensor = s; }
  void set_entry_roi_width_sensor(sensor::Sensor *s) { entry_roi_width_sensor = s; }
  void set_exit_roi_height_sensor(sensor::Sensor *s) { exit_roi_height_sensor = s; }
  void set_exit_roi_width_sensor(sensor::Sensor *s) { exit_roi_width_sensor = s; }
  void set_sensor_status_sensor(sensor::Sensor *s) { status_sensor = s; }
  void set_sensor_status_text_sensor(text_sensor::TextSensor *s) { status_text_sensor_ = s; }
  void set_presence_sensor_binary_sensor(binary_sensor::BinarySensor *s) { presence_sensor = s; }
  void set_version_text_sensor(text_sensor::TextSensor *s) { version_sensor = s; }
  void set_entry_exit_event_text_sensor(text_sensor::TextSensor *s) { entry_exit_event_sensor = s; }
  void recalibration();

  Zone entry{0};
  Zone exit{1};

 protected:
  TofSensor *distanceSensor;
  Zone *current_zone = &entry;
  sensor::Sensor *distance_entry{};
  sensor::Sensor *distance_exit{};
  number::Number *people_counter{};
  sensor::Sensor *max_threshold_entry_sensor{};
  sensor::Sensor *max_threshold_exit_sensor{};
  sensor::Sensor *min_threshold_entry_sensor{};
  sensor::Sensor *min_threshold_exit_sensor{};
  sensor::Sensor *exit_roi_height_sensor{};
  sensor::Sensor *exit_roi_width_sensor{};
  sensor::Sensor *entry_roi_height_sensor{};
  sensor::Sensor *entry_roi_width_sensor{};
  sensor::Sensor *status_sensor{};
  text_sensor::TextSensor *status_text_sensor_{};
  binary_sensor::BinarySensor *presence_sensor{};
  text_sensor::TextSensor *version_sensor{};
  text_sensor::TextSensor *entry_exit_event_sensor{};

  VL53L1_Error last_sensor_status = VL53L1_ERROR_NONE;
  VL53L1_Error sensor_status = VL53L1_ERROR_NONE;
  // Frames arrive every ~25-105 ms (continuous ranging); without this the
  // 16 ms main-loop interval adds up to 16 ms latency to every data-ready poll.
  HighFrequencyLoopRequester high_freq_;
  void path_tracking(Zone *zone);
  void reset_path_tracking();
  bool handle_sensor_status();
  void calibrateDistance();
  void calibrate_zones();
  const vl53l1x::RangingMode *determine_ranging_mode(uint16_t entry_distance, uint16_t exit_distance);
  void publish_sensor_configuration(Zone &entry, Zone &exit);
  void updateCounter(int delta);
  Orientation orientation_{Parallel};
  uint8_t samples{2};
  bool invert_direction_{false};
  int number_attempts{20};
  Zone *left_zone_{&entry};
  int path_track_[4]{0, 0, 0, 0};
  int path_track_filling_size_{1};
  int left_previous_status_{NOBODY};
  int right_previous_status_{NOBODY};
  static constexpr int short_distance_threshold = 1300;
  static constexpr int medium_distance_threshold = 2000;
  static constexpr int medium_long_distance_threshold = 2700;
  static constexpr int long_distance_threshold = 3400;
};

class RecalibrationButton : public button::Button, public Component {
 public:
  void set_roode(Roode *roode) { this->roode_ = roode; }
  void press_action() override { this->roode_->recalibration(); }

 protected:
  Roode *roode_;
};

}  // namespace roode
}  // namespace esphome
