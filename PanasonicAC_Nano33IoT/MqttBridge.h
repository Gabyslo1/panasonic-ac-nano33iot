// MqttBridge.h - Home Assistant MQTT bridge.
// Works with either PanasonicWLAN::Driver or PanasonicCNT::Driver via
// the panasonic::IDriver interface.

#pragma once

#include <Arduino.h>
#include <ArduinoMqttClient.h>
#include "PanasonicTypes.h"

class MqttBridge : public panasonic::Listener {
 public:
  MqttBridge(MqttClient &mqtt,
             panasonic::IDriver &driver,
             const char *device_id,
             const char *friendly_name);

  void configure_lwt();   // call before mqtt.connect()
  void on_connected();    // call after successful mqtt.connect()
  bool on_message(const String &topic, const String &payload);

  // panasonic::Listener
  void on_state_changed(const panasonic::State &s) override;
  void on_log(uint8_t level, const char *msg) override;

  String availability_topic() const  { return base_ + "/status"; }
  String mode_state_topic() const    { return base_ + "/mode/state"; }
  String mode_cmd_topic() const      { return base_ + "/mode/set"; }
  String temp_state_topic() const    { return base_ + "/temperature/state"; }
  String temp_cmd_topic() const      { return base_ + "/temperature/set"; }
  String curr_temp_topic() const     { return base_ + "/current_temperature/state"; }
  String out_temp_topic() const      { return base_ + "/outside_temperature/state"; }
  String fan_state_topic() const     { return base_ + "/fan_mode/state"; }
  String fan_cmd_topic() const       { return base_ + "/fan_mode/set"; }
  String preset_state_topic() const  { return base_ + "/preset_mode/state"; }
  String preset_cmd_topic() const    { return base_ + "/preset_mode/set"; }
  String swing_state_topic() const   { return base_ + "/swing_mode/state"; }
  String swing_cmd_topic() const     { return base_ + "/swing_mode/set"; }
  String vswing_state_topic() const  { return base_ + "/vertical_swing/state"; }
  String vswing_cmd_topic() const    { return base_ + "/vertical_swing/set"; }
  String hswing_state_topic() const  { return base_ + "/horizontal_swing/state"; }
  String hswing_cmd_topic() const    { return base_ + "/horizontal_swing/set"; }
  String nanoex_state_topic() const  { return base_ + "/nanoex/state"; }
  String nanoex_cmd_topic() const    { return base_ + "/nanoex/set"; }
  String eco_state_topic() const     { return base_ + "/eco/state"; }
  String eco_cmd_topic() const       { return base_ + "/eco/set"; }
  String econavi_state_topic() const { return base_ + "/econavi/state"; }
  String econavi_cmd_topic() const   { return base_ + "/econavi/set"; }
  String mild_dry_state_topic() const{ return base_ + "/mild_dry/state"; }
  String mild_dry_cmd_topic() const  { return base_ + "/mild_dry/set"; }
  String power_topic() const         { return base_ + "/power_consumption/state"; }
  String action_topic() const        { return base_ + "/action/state"; }

 private:
  MqttClient &mqtt_;
  panasonic::IDriver &driver_;
  String device_id_;
  String friendly_name_;
  String base_;
  panasonic::State last_published_{};
  bool first_publish_ = true;

  bool is_cnt() const { return driver_.protocol_type() == panasonic::ProtocolType::CNT; }

  void publish_discovery();
  void publish_field(const String &topic, const String &value, bool retain = true);
};
