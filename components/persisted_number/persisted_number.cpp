#include "persisted_number.h"
#include "esphome/core/log.h"

namespace esphome {
namespace number {

auto PersistedNumber::control(float newValue) -> void {
  this->publish_state(newValue);
  if (this->restore_value_) {
    this->pref_.save(&newValue);
  }
}

auto PersistedNumber::setup() -> void {
  float value;
  if (!this->restore_value_) {
    value = this->traits.get_min_value();
  } else {
    this->pref_ = this->make_entity_preference<float>();
    if (this->pref_.load(&value)) {
      ESP_LOGI("number", "'%s': Restored state %f", LOG_STR_ARG(this->get_log_name()), value);
    } else {
      ESP_LOGI("number", "'%s': No previous state found", LOG_STR_ARG(this->get_log_name()));
      value = this->traits.get_min_value();
    }
  }
  this->publish_state(value);
}

}  // namespace number
}  // namespace esphome
