#include "comfoair_controls.h"

#ifdef USE_COMFOAIR_CONTROLS

#include <cmath>

#include "comfoair.h"

namespace esphome::comfoair {

namespace {
constexpr uint8_t GET_PROPERTY = 0x01;
constexpr uint8_t SET_PROPERTY = 0x03;
constexpr uint8_t TEMPHUMCONTROL = 0x1d;
constexpr uint8_t TEMP_HUMIDITY_SUBUNIT = 0x01;
constexpr uint8_t READ_VALUE = 0x10;
constexpr uint8_t READ_VALUE_AND_LIMITS = 0x70;
constexpr uint8_t FIXED_MODE = 1;

constexpr uint16_t PROFILE_PDO = 67;
constexpr uint16_t SUPPLY_ONLY_PDO = 70;
constexpr uint16_t EXTRACT_ONLY_PDO = 71;
constexpr uint16_t EFFECTIVE_TARGET_PDO = 212;

using Selection = ComfoairSelection;
using RmiOrder = Comfoair::RmiOrder;
constexpr std::array<Selection, 3> PROPERTY_SELECTS{
    Selection::PROFILE_MODE, Selection::HUMIDITY_COMFORT, Selection::HUMIDITY_PROTECTION};
constexpr std::array<uint8_t, 5> SELECT_PROPERTIES{0, 0, 0x08, 0x06, 0x07};
constexpr std::array<uint8_t, 5> MAX_SELECT_INDEX{2, 2, 1, 2, 2};
// Profile PDO values are Normal, Cool, Warm. The RMI property IDs are in a different order.
constexpr std::array<uint8_t, 3> TARGET_PROPERTIES{0x0b, 0x0c, 0x0a};
constexpr std::array<const char *, 3> PROFILE_COMMANDS{"temp_profile_normal", "temp_profile_cool", "temp_profile_warm"};

int16_t read_int16(const uint8_t *data) {
  return static_cast<int16_t>(data[0] | (static_cast<uint16_t>(data[1]) << 8));
}
}  // namespace

void ComfoairBoostButton::press_action() { this->unit_->send_command("boost_20_min"); }

void ComfoairSelect::control(size_t index) { this->controls_->set_selection(this->kind_, index); }

void ComfoairFixedTarget::control(float value) { this->controls_->set_fixed_target(this->profile_, value); }

void ComfoairControls::refresh() {
  this->unit_->request_data(PROFILE_PDO);
  this->unit_->request_data(SUPPLY_ONLY_PDO);
  this->unit_->request_data(EXTRACT_ONLY_PDO);
  if (this->unit_->rmi_busy())
    return;

  for (const auto kind : PROPERTY_SELECTS)
    this->read_selection_(kind);
  for (size_t profile = 0; profile < TARGET_PROPERTIES.size(); ++profile)
    this->read_target_(profile, true);
}

void ComfoairControls::handle_pdo(uint16_t pdo, uint8_t value) {
  if (pdo == PROFILE_PDO && value < TARGET_PROPERTIES.size()) {
    this->profile_ = value;
    this->publish_selection_(Selection::PROFILE, value);
    return;
  }
  if (value > 1)
    return;
  if (pdo == SUPPLY_ONLY_PDO)
    this->supply_only_ = value;
  else if (pdo == EXTRACT_ONLY_PDO)
    this->extract_only_ = value;
  else
    return;

  if (this->supply_only_ >= 0 && this->extract_only_ >= 0 && !(this->supply_only_ && this->extract_only_))
    this->publish_selection_(Selection::AIRFLOW, this->supply_only_ ? 1 : this->extract_only_ ? 2 : 0);
}

void ComfoairControls::publish_selection_(Selection kind, size_t index) {
  auto *entity = this->selects_[static_cast<size_t>(kind)];
  if (entity->active_index() != index)
    entity->publish_state(index);
}

void ComfoairControls::set_selection(Selection kind, size_t index) {
  const auto slot = static_cast<size_t>(kind);
  if (index > MAX_SELECT_INDEX[slot])
    return;
  if (kind == Selection::AIRFLOW) {
    this->unit_->queue_airflow_commands(index);
    return;
  }
  if (kind == Selection::PROFILE) {
    this->unit_->send_command(PROFILE_COMMANDS[index]);
    return;
  }

  const auto property = SELECT_PROPERTIES[slot];
  this->unit_->queue_rmi({SET_PROPERTY, TEMPHUMCONTROL, TEMP_HUMIDITY_SUBUNIT, property, static_cast<uint8_t>(index)},
                         [this, kind, property](const CAN_FRAME *reply) {
                           if (reply == nullptr)
                             ESP_LOGW(TAG, "Setting write (0x%02x) did not receive a successful reply", property);
                           this->read_selection_(kind, {}, true);
                         });
}

void ComfoairControls::read_selection_(Selection kind, SelectionCallback callback, bool follow_up) {
  const auto slot = static_cast<size_t>(kind);
  const auto property = SELECT_PROPERTIES[slot];
  this->unit_->queue_rmi({GET_PROPERTY, TEMPHUMCONTROL, TEMP_HUMIDITY_SUBUNIT, READ_VALUE, property},
                         [this, kind, slot, property, callback = std::move(callback)](const CAN_FRAME *reply) {
                           if (reply == nullptr || reply->length != 1 || reply->data.uint8[0] > MAX_SELECT_INDEX[slot]) {
                             if (callback)
                               ESP_LOGW(TAG, "Could not confirm setting 0x%02x on the unit", property);
                             return;
                           }
                           const uint8_t value = reply->data.uint8[0];
                           if (callback)
                             callback(value);
                           this->publish_selection_(kind, value);
                         }, follow_up ? RmiOrder::FOLLOW_UP : RmiOrder::NORMAL);
}

void ComfoairControls::read_target_(size_t profile, bool include_limits, bool refresh_effective_target) {
  const auto property = TARGET_PROPERTIES[profile];
  const auto read_type = include_limits ? READ_VALUE_AND_LIMITS : READ_VALUE;
  this->unit_->queue_rmi({GET_PROPERTY, TEMPHUMCONTROL, TEMP_HUMIDITY_SUBUNIT, read_type, property},
                         [this, profile, include_limits, refresh_effective_target](const CAN_FRAME *reply) {
                           if (reply == nullptr || (reply->length != 2 && !(include_limits && reply->length == 8))) {
                             if (include_limits)
                               this->read_target_(profile, false, refresh_effective_target);
                             else if (refresh_effective_target)
                               ESP_LOGW(TAG, "Could not confirm the fixed target on the unit");
                             return;
                           }

                           const int16_t value = read_int16(reply->data.uint8);
                           auto *entity = this->targets_[profile];
                           if (reply->length == 8) {
                             const int16_t minimum = read_int16(reply->data.uint8 + 2);
                             const int16_t maximum = read_int16(reply->data.uint8 + 4);
                             const int16_t step = read_int16(reply->data.uint8 + 6);
                             if (minimum < maximum && minimum <= value && value <= maximum &&
                                 step > 0 && step <= maximum - minimum) {
                               entity->traits.set_min_value(minimum / 10.0f);
                               entity->traits.set_max_value(maximum / 10.0f);
                               entity->traits.set_step(step / 10.0f);
                             }
                           }
                           const float target = value / 10.0f;
                           if (!entity->has_state() || entity->state != target)
                             entity->publish_state(target);
                           if (refresh_effective_target)
                             this->unit_->request_data(EFFECTIVE_TARGET_PDO);
                         }, refresh_effective_target ? RmiOrder::FOLLOW_UP : RmiOrder::NORMAL);
}

void ComfoairControls::set_fixed_target(size_t profile, float value, bool follow_up) {
  const auto *entity = this->targets_[profile];
  const auto &traits = entity->traits;
  if (!std::isfinite(value) || value < traits.get_min_value() || value > traits.get_max_value()) {
    ESP_LOGW(TAG, "Fixed target outside the supported range %.1f–%.1f °C", traits.get_min_value(), traits.get_max_value());
    return;
  }
  const int32_t encoded = std::lround(value * 10.0f);
  const int32_t minimum = std::lround(traits.get_min_value() * 10.0f);
  const int32_t step = std::lround(traits.get_step() * 10.0f);
  if (step <= 0 || std::abs(value * 10.0f - encoded) > 0.01f || (encoded - minimum) % step != 0) {
    ESP_LOGW(TAG, "Fixed target must use the unit's %.1f °C step", traits.get_step());
    return;
  }

  const auto property = TARGET_PROPERTIES[profile];
  const auto raw = static_cast<uint16_t>(encoded);
  this->unit_->queue_rmi({SET_PROPERTY, TEMPHUMCONTROL, TEMP_HUMIDITY_SUBUNIT, property,
                         static_cast<uint8_t>(raw), static_cast<uint8_t>(raw >> 8)},
                         [this, profile, property](const CAN_FRAME *reply) {
                           if (reply == nullptr)
                             ESP_LOGW(TAG, "Fixed target write (0x%02x) did not receive a successful reply", property);
                           this->read_target_(profile, true, true);
                         }, follow_up ? RmiOrder::FOLLOW_UP : RmiOrder::NORMAL);
}

void ComfoairControls::set_climate_target(float value, optional<climate::ClimateMode> mode) {
  this->read_selection_(Selection::PROFILE_MODE, [this, value, mode](uint8_t profile_mode) {
    if (profile_mode != FIXED_MODE) {
      ESP_LOGW(TAG, "Set the profile mode to Fixed to use the climate temperature control");
      return;
    }
    // A combined climate call explicitly changes the selected profile and its target.
    int8_t profile = this->profile_;
    if (mode == climate::CLIMATE_MODE_AUTO)
      profile = 0;
    else if (mode == climate::CLIMATE_MODE_COOL)
      profile = 1;
    else if (mode == climate::CLIMATE_MODE_HEAT)
      profile = 2;
    if (profile < 0) {
      ESP_LOGW(TAG, "Waiting for the active temperature profile from the unit");
      this->unit_->request_data(PROFILE_PDO);
      return;
    }
    this->set_fixed_target(profile, value, true);
  });
}

}  // namespace esphome::comfoair

#endif  // USE_COMFOAIR_CONTROLS
