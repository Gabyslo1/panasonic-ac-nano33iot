// PanasonicTypes.h - types and interface shared by both protocol implementations.
//
// Both PanasonicWLAN::Driver and PanasonicCNT::Driver inherit from IDriver,
// so the MqttBridge can talk to either one polymorphically.
//
// Original ESPHome component: (C) DomiStyle, MIT license.
// https://github.com/DomiStyle/esphome-panasonic-ac

#pragma once

#include <Arduino.h>
#include <cmath>

namespace panasonic {

// --- Version ---
static const char *const VERSION = "2.5.0-nano33iot";

// --- Climate limits (from upstream esppac.h) ---
static const uint8_t MIN_TEMPERATURE = 16;
static const uint8_t MAX_TEMPERATURE = 30;
static const float   TEMPERATURE_STEP = 0.5f;
static const float   TEMPERATURE_TOLERANCE = 2.0f;
static const uint8_t TEMPERATURE_THRESHOLD = 100;

// --- Climate state types (replace ESPHome enums) ---
enum class ClimateMode : uint8_t { Off, HeatCool, Cool, Heat, Dry, FanOnly };
enum class ClimateAction : uint8_t { Off, Idle, Cooling, Heating, Drying, Fan };
enum class SwingMode : uint8_t { Off, Both, Vertical, Horizontal };
enum class ProtocolType : uint8_t { WLAN, CNT };

// Snapshot of climate state. Driver pushes this to a Listener.
// Fields not supported by a given protocol stay at their default (NaN / false).
struct State {
  ClimateMode   mode = ClimateMode::Off;
  ClimateAction action = ClimateAction::Off;
  float         target_temperature = NAN;
  float         current_temperature = NAN;
  float         outside_temperature = NAN;
  SwingMode     swing_mode = SwingMode::Off;
  const char*   fan_mode = "Automatic";
  const char*   preset = "Normal";
  const char*   horizontal_swing = "center";
  const char*   vertical_swing = "center";
  bool          nanoex = false;

  // CN-CNT only
  bool          eco = false;
  bool          econavi = false;
  bool          mild_dry = false;
  float         power_consumption = NAN;  // watts

  bool          ready = false;
};

// --- Log levels (loose mapping of ESP_LOGV/D/I/W/E) ---
static const uint8_t LOG_VERBOSE = 0;
static const uint8_t LOG_DEBUG   = 1;
static const uint8_t LOG_INFO    = 2;
static const uint8_t LOG_WARN    = 3;
static const uint8_t LOG_ERROR   = 4;

// --- Listener interface ---
class Listener {
 public:
  virtual ~Listener() = default;
  virtual void on_state_changed(const State &s) = 0;
  virtual void on_log(uint8_t /*level*/, const char * /*msg*/) {}
};

// --- Abstract driver interface ---
// Both protocol classes implement this. MqttBridge holds a reference.
class IDriver {
 public:
  virtual ~IDriver() = default;

  virtual void setup() = 0;
  virtual void loop() = 0;

  virtual ProtocolType protocol_type() const = 0;
  virtual const State &state() const = 0;

  virtual void set_listener(Listener *l) = 0;
  virtual void set_current_temperature_offset(int8_t v) = 0;
  virtual void set_outside_temperature_offset(int8_t v) = 0;

  // Common control surface
  virtual bool set_mode(ClimateMode m) = 0;
  virtual bool set_target_temperature(float c) = 0;
  virtual bool set_fan_mode(const char *fan_mode) = 0;
  virtual bool set_swing_mode(SwingMode sm) = 0;
  virtual bool set_preset(const char *preset) = 0;
  virtual bool set_vertical_swing_position(const char *pos) = 0;
  virtual bool set_horizontal_swing_position(const char *pos) = 0;
  virtual bool set_nanoex(bool on) = 0;

  // CNT-only features. Default no-op stubs for WLAN.
  virtual bool set_eco(bool /*on*/)      { return false; }
  virtual bool set_econavi(bool /*on*/)  { return false; }
  virtual bool set_mild_dry(bool /*on*/) { return false; }
};

// --- String <-> enum helpers ---
inline const char *mode_to_str(ClimateMode m) {
  switch (m) {
    case ClimateMode::Off:      return "off";
    case ClimateMode::HeatCool: return "heat_cool";
    case ClimateMode::Cool:     return "cool";
    case ClimateMode::Heat:     return "heat";
    case ClimateMode::Dry:      return "dry";
    case ClimateMode::FanOnly:  return "fan_only";
  }
  return "off";
}

inline ClimateMode str_to_mode(const char *s) {
  if (!s) return ClimateMode::Off;
  if (!strcmp(s, "off"))       return ClimateMode::Off;
  if (!strcmp(s, "heat_cool")) return ClimateMode::HeatCool;
  if (!strcmp(s, "auto"))      return ClimateMode::HeatCool;
  if (!strcmp(s, "cool"))      return ClimateMode::Cool;
  if (!strcmp(s, "heat"))      return ClimateMode::Heat;
  if (!strcmp(s, "dry"))       return ClimateMode::Dry;
  if (!strcmp(s, "fan_only"))  return ClimateMode::FanOnly;
  return ClimateMode::Off;
}

inline const char *action_to_str(ClimateAction a) {
  switch (a) {
    case ClimateAction::Off:     return "off";
    case ClimateAction::Idle:    return "idle";
    case ClimateAction::Cooling: return "cooling";
    case ClimateAction::Heating: return "heating";
    case ClimateAction::Drying:  return "drying";
    case ClimateAction::Fan:     return "fan";
  }
  return "off";
}

inline const char *swing_to_str(SwingMode s) {
  switch (s) {
    case SwingMode::Off:        return "off";
    case SwingMode::Both:       return "both";
    case SwingMode::Vertical:   return "vertical";
    case SwingMode::Horizontal: return "horizontal";
  }
  return "off";
}

inline SwingMode str_to_swing(const char *s) {
  if (!s) return SwingMode::Off;
  if (!strcmp(s, "both"))       return SwingMode::Both;
  if (!strcmp(s, "vertical"))   return SwingMode::Vertical;
  if (!strcmp(s, "horizontal")) return SwingMode::Horizontal;
  return SwingMode::Off;
}

// --- determine_action implementation, shared (matches upstream esppac.cpp) ---
inline ClimateAction determine_action(const State &s) {
  if (s.mode == ClimateMode::Off)     return ClimateAction::Off;
  if (s.mode == ClimateMode::FanOnly) return ClimateAction::Fan;
  if (s.mode == ClimateMode::Dry)     return ClimateAction::Drying;

  bool cool_like = (s.mode == ClimateMode::Cool || s.mode == ClimateMode::HeatCool);
  bool heat_like = (s.mode == ClimateMode::Heat || s.mode == ClimateMode::HeatCool);

  if (cool_like && !std::isnan(s.current_temperature) &&
      s.current_temperature + TEMPERATURE_TOLERANCE >= s.target_temperature) {
    return ClimateAction::Cooling;
  }
  if (heat_like && !std::isnan(s.current_temperature) &&
      s.current_temperature - TEMPERATURE_TOLERANCE <= s.target_temperature) {
    return ClimateAction::Heating;
  }
  return ClimateAction::Idle;
}

}  // namespace panasonic
