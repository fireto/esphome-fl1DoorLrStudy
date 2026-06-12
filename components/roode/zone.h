#pragma once
#include <deque>
#include <math.h>

#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "esphome/core/optional.h"
#include "../vl53l1x/vl53l1x.h"
#include "orientation.h"

using TofSensor = esphome::vl53l1x::VL53L1X;

namespace esphome {
namespace roode {

using vl53l1x::ROI;

struct Threshold {
  uint16_t idle{0};
  uint16_t min{0};
  optional<uint8_t> min_percentage{};
  uint16_t max{0};
  optional<uint8_t> max_percentage{};
  void set_min(uint16_t val) { this->min = val; }
  void set_min_percentage(uint8_t val) { this->min_percentage = val; }
  void set_max(uint16_t val) { this->max = val; }
  void set_max_percentage(uint8_t val) { this->max_percentage = val; }
};

class Zone {
 public:
  explicit Zone(uint8_t id) : id{id} {};
  void dump_config() const;
  /** `next_roi` is programmed for the following frame (continuous ranging);
   *  defaults to this zone's own ROI when nullptr (calibration loops). */
  bool readDistance(TofSensor *distanceSensor, const ROI *next_roi = nullptr);
  void reset_roi(uint8_t default_center);
  void calibrateThreshold(TofSensor *distanceSensor, int number_attempts);
  void roi_calibration(uint16_t entry_threshold, uint16_t exit_threshold, Orientation orientation);
  const uint8_t id;
  uint16_t getDistance() const;
  uint16_t getMinDistance() const;
  ROI roi{};
  ROI roi_override{};
  Threshold threshold{};
  void set_max_samples(uint8_t max) { max_samples = max; };
  VL53L1_Error sensor_status = VL53L1_ERROR_NONE;

 protected:
  int getOptimizedValues(int *values, int sum, int size);
  VL53L1_Error last_sensor_status = VL53L1_ERROR_NONE;
  uint16_t last_distance{0};
  uint16_t min_distance{0};
  std::deque<uint16_t> samples;
  uint8_t max_samples{2};
};

}  // namespace roode
}  // namespace esphome
