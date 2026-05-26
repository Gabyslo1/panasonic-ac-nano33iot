// PanasonicCNT.h - Panasonic CZ-TACG1 (CN-CNT) protocol port.
//
// Faithful port of DomiStyle/esphome-panasonic-ac (esppac_cnt.{h,cpp}).
// Original (C) DomiStyle, MIT license.
//
// Protocol summary: polling-based. Every 5s the controller sends a 0x70-headed
// poll packet; AC replies with a 10-byte data record. Commands are 0xF0-headed
// frames carrying the same 10-byte structure with modified fields.
// No handshake, no packet counters. Single checksum byte (negated sum).

#pragma once

#include "config.h"

#ifdef USE_PROTOCOL_CNT

#include <Arduino.h>
#include <vector>
#include "PanasonicTypes.h"

namespace PanasonicCNT {

static const uint8_t BUFFER_SIZE = 128;
static const uint8_t READ_TIMEOUT = 20;

static const uint8_t CTRL_HEADER = 0xF0;
static const uint8_t POLL_HEADER = 0x70;

static const uint32_t POLL_INTERVAL = 5000;
static const uint32_t CMD_INTERVAL  = 250;

enum class CommandType : uint8_t { Normal, Response };

enum class ACState : uint8_t { Initializing, Ready };

class Driver : public panasonic::IDriver {
 public:
  Driver(HardwareSerial &serial, panasonic::Listener *listener);

  // IDriver
  void setup() override;
  void loop() override;
  panasonic::ProtocolType protocol_type() const override { return panasonic::ProtocolType::CNT; }
  const panasonic::State &state() const override { return cached_; }

  void set_listener(panasonic::Listener *l) override { listener_ = l; }
  void set_current_temperature_offset(int8_t v) override { current_temperature_offset_ = v; }
  void set_outside_temperature_offset(int8_t v) override { outside_temperature_offset_ = v; }

  bool set_mode(panasonic::ClimateMode m) override;
  bool set_target_temperature(float c) override;
  bool set_fan_mode(const char *fan_mode) override;
  bool set_swing_mode(panasonic::SwingMode sm) override;
  bool set_preset(const char *preset) override;
  bool set_vertical_swing_position(const char *pos) override;
  bool set_horizontal_swing_position(const char *pos) override;
  bool set_nanoex(bool on) override;
  bool set_eco(bool on) override;
  bool set_econavi(bool on) override;
  bool set_mild_dry(bool on) override;

 private:
  HardwareSerial &serial_;
  panasonic::Listener *listener_;
  int8_t current_temperature_offset_ = 0;
  int8_t outside_temperature_offset_ = 0;

  std::vector<uint8_t> rx_buffer_;
  uint32_t last_read_ = 0;
  uint32_t last_packet_sent_ = 0;
  uint32_t last_packet_received_ = 0;

  ACState state_ = ACState::Initializing;
  bool waiting_for_response_ = false;

  // The 10-byte state record received from the AC (data[0..9])
  std::vector<uint8_t> data_;
  // Pending command buffer (built up by control calls, flushed in handle_cmd())
  std::vector<uint8_t> cmd_;

  panasonic::State cached_;

  void read_data();
  void handle_poll();
  void handle_cmd();
  void handle_packet();
  bool verify_packet();

  // Decode data_[] into cached_ + emit to listener
  void apply_data(bool include_temperatures_and_power);

  void send_command(std::vector<uint8_t> command, CommandType type, uint8_t header);
  void send_packet(const std::vector<uint8_t> &packet, CommandType type);

  // Ensure cmd_ is initialized from the most recent state record before mutating.
  void prime_cmd();

  void publish_state();
  void log(uint8_t level, const char *msg);
  void log_packet(const std::vector<uint8_t> &data, bool outgoing);
};

}  // namespace PanasonicCNT

#endif  // USE_PROTOCOL_CNT
