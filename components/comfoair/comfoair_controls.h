#pragma once

#include "esphome/core/defines.h"

#ifdef USE_COMFOAIR_CONTROLS

#include <array>
#include <functional>

#include "esphome/components/button/button.h"
#include "esphome/components/climate/climate_traits.h"
#include "esphome/components/number/number.h"
#include "esphome/components/select/select.h"

namespace esphome::comfoair {

class Comfoair;
class ComfoairControls;

enum class ComfoairSelection : uint8_t { AIRFLOW, PROFILE, PROFILE_MODE, HUMIDITY_COMFORT, HUMIDITY_PROTECTION };

class ComfoairBoostButton final : public button::Button {
 public:
  explicit ComfoairBoostButton(Comfoair *unit) : unit_(unit) {}

 protected:
  void press_action() override;

 private:
  Comfoair *unit_;
};

class ComfoairSelect final : public select::Select {
 public:
  ComfoairSelect(ComfoairControls *controls, ComfoairSelection kind) : controls_(controls), kind_(kind) {}

 protected:
  void control(size_t index) override;

 private:
  ComfoairControls *controls_;
  ComfoairSelection kind_;
};

class ComfoairFixedTarget final : public number::Number {
 public:
  ComfoairFixedTarget(ComfoairControls *controls, size_t profile) : controls_(controls), profile_(profile) {}

 protected:
  void control(float value) override;

 private:
  ComfoairControls *controls_;
  size_t profile_;
};

class ComfoairControls {
 public:
  explicit ComfoairControls(Comfoair *unit) : unit_(unit) {}
  void set_select(ComfoairSelection kind, ComfoairSelect *entity) { this->selects_[static_cast<size_t>(kind)] = entity; }
  void set_target(size_t profile, ComfoairFixedTarget *entity) { this->targets_[profile] = entity; }

  void refresh();
  void handle_pdo(uint16_t pdo, uint8_t value);
  void set_selection(ComfoairSelection kind, size_t index);
  void set_fixed_target(size_t profile, float value, bool follow_up = false);
  void set_climate_target(float value, optional<climate::ClimateMode> mode);

 private:
  using SelectionCallback = std::function<void(uint8_t)>;

  void read_selection_(ComfoairSelection kind, SelectionCallback callback = {}, bool follow_up = false);
  void read_target_(size_t profile, bool include_limits, bool refresh_effective_target = false);
  void publish_selection_(ComfoairSelection kind, size_t index);

  Comfoair *unit_;
  std::array<ComfoairSelect *, 5> selects_{};
  std::array<ComfoairFixedTarget *, 3> targets_{};
  int8_t profile_{-1};
  int8_t supply_only_{-1};
  int8_t extract_only_{-1};
};

}  // namespace esphome::comfoair

#endif  // USE_COMFOAIR_CONTROLS
