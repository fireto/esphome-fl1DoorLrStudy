#include "zone.h"
#include <vector>

namespace esphome {
namespace roode {

static const char *const TAG = "Zone";
static const char *const CALIBRATION = "Zone calibration";

void Zone::dump_config() const {
  ESP_LOGCONFIG(TAG, "   %s", id == 0U ? "Entry" : "Exit");
  ESP_LOGCONFIG(TAG, "     ROI: { width: %d, height: %d, center: %d }", roi.width, roi.height, roi.center);
  auto pct = [](uint16_t part, uint16_t whole) -> int { return whole > 0 ? (part * 100) / whole : 0; };
  ESP_LOGCONFIG(TAG, "     Threshold: { min: %dmm (%d%%), max: %dmm (%d%%), idle: %dmm }", threshold.min,
                threshold.min_percentage.value_or(pct(threshold.min, threshold.idle)), threshold.max,
                threshold.max_percentage.value_or(pct(threshold.max, threshold.idle)), threshold.idle);
}

bool Zone::readDistance(TofSensor *distanceSensor, const ROI *next_roi) {
  last_sensor_status = sensor_status;

  auto result = distanceSensor->read_distance(&roi, next_roi != nullptr ? next_roi : &roi, sensor_status);
  if (!result.has_value()) {
    return false;  // Not ready yet or error
  }

  last_distance = result.value();
  samples.push_back(result.value());
  if (samples.size() > max_samples) {
    samples.pop_front();
  };
  min_distance = *std::min_element(samples.begin(), samples.end());

  return true;  // Fresh reading obtained
}

void Zone::reset_roi(uint8_t default_center) {
  roi.width = roi_override.width ?: 6;
  roi.height = roi_override.height ?: 16;
  roi.center = roi_override.center ?: default_center;
  ESP_LOGD(TAG, "%s ROI reset: { width: %d, height: %d, center: %d }", id == 0U ? "Entry" : "Exit", roi.width,
           roi.height, roi.center);
}

void Zone::calibrateThreshold(TofSensor *distanceSensor, int number_attempts) {
  ESP_LOGD(CALIBRATION, "Beginning. zoneId: %d", id);
  std::vector<int> zone_distances(number_attempts);
  int sum = 0;
  for (int i = 0; i < number_attempts; i++) {
    // Non-blocking read_distance() may need several calls before data is ready.
    while (!this->readDistance(distanceSensor)) {
      App.feed_wdt();
      delay(1);
    }
    zone_distances[i] = this->getDistance();
    sum += zone_distances[i];
  };
  threshold.idle = this->getOptimizedValues(zone_distances.data(), sum, number_attempts);

  if (threshold.max_percentage.has_value()) {
    threshold.max = (threshold.idle * threshold.max_percentage.value()) / 100;
  }
  if (threshold.min_percentage.has_value()) {
    threshold.min = (threshold.idle * threshold.min_percentage.value()) / 100;
  }
  // Clear calibration readings so live tracking starts with a clean sample buffer.
  samples.clear();

  auto pct = [](uint16_t part, uint16_t whole) -> int { return whole > 0 ? (part * 100) / whole : 0; };
  ESP_LOGI(CALIBRATION, "Calibrated threshold for zone. zoneId: %d, idle: %d, min: %d (%d%%), max: %d (%d%%)", id,
           threshold.idle, threshold.min, threshold.min_percentage.value_or(pct(threshold.min, threshold.idle)),
           threshold.max, threshold.max_percentage.value_or(pct(threshold.max, threshold.idle)));
}

void Zone::roi_calibration(uint16_t entry_threshold, uint16_t exit_threshold, Orientation orientation) {
  // Empirical formula: ROI size scales with distance so the sensor FOV covers the
  // doorway regardless of mounting height. Constants (0.15, 0.34) are VL53L1X
  // optics parameters; result is clamped to [4,8] SPAD columns.
  uint16_t min_threshold = std::min(entry_threshold, exit_threshold);
  int ROI_size;
  if (min_threshold == 0) {
    ROI_size = 6;  // fallback when calibration produced no valid distance
  } else {
    int f = 16 * (1 - (0.15 * 2) / (0.34 * (min_threshold / 1000.0)));
    ROI_size = std::min(8, std::max(4, f));
  }
  this->roi.width = this->roi_override.width ?: ROI_size;
  this->roi.height = this->roi_override.height ?: ROI_size * 2;
  if (this->roi_override.center) {
    this->roi.center = this->roi_override.center;
  } else {
    if (orientation == Parallel) {
      switch (this->roi.width) {
        case 4:
          this->roi.center = this->id == 0U ? 150 : 247;
          break;
        case 5:
        case 6:
          this->roi.center = this->id == 0U ? 159 : 239;
          break;
        case 7:
        case 8:
          this->roi.center = this->id == 0U ? 167 : 231;
          break;
      }
    } else {
      switch (this->roi.width) {
        case 4:
          this->roi.center = this->id == 0U ? 193 : 58;
          break;
        case 5:
        case 6:
          this->roi.center = this->id == 0U ? 194 : 59;
          break;
        case 7:
        case 8:
          this->roi.center = this->id == 0U ? 195 : 60;
          break;
      }
    }
  }
  ESP_LOGI(CALIBRATION, "Calibrated ROI for zone. zoneId: %d, width: %d, height: %d, center: %d", id, roi.width,
           roi.height, roi.center);
}

int Zone::getOptimizedValues(int *values, int sum, int size) {
  int sum_squared = 0;
  int avg = sum / size;

  for (int i = 0; i < size; i++) {
    sum_squared = sum_squared + (values[i] * values[i]);
  }
  int variance = sum_squared / size - (avg * avg);
  int sd = sqrt(variance);
  ESP_LOGD(CALIBRATION, "Zone AVG: %d", avg);
  ESP_LOGD(CALIBRATION, "Zone SD: %d", sd);
  return std::max(0, avg - sd);
}

uint16_t Zone::getDistance() const { return this->last_distance; }
uint16_t Zone::getMinDistance() const { return this->min_distance; }

}  // namespace roode
}  // namespace esphome
