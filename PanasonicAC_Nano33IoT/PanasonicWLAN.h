// PanasonicWLAN.h - Panasonic DNSK-P11 (CN-WLAN) protocol port.
//
// Faithful port of DomiStyle/esphome-panasonic-ac (esppac.h + esppac_wlan.h).
// Original (C) DomiStyle, MIT license.
//
// Hardware:
//   - Serial1 (D0/D1) -> level shifter -> AC CN-WLAN connector at 9600 8E1
//   - The Nano 33 IoT GPIOs are 3.3V and NOT 5V-tolerant. Level shifter required.

#pragma once

#include "config.h"

#ifdef USE_PROTOCOL_WLAN

#include <Arduino.h>
#include <vector>
#include "PanasonicTypes.h"

namespace PanasonicWLAN {

// --- Protocol constants (from esppac_wlan.h) ---
static const uint8_t BUFFER_SIZE = 128;
static const uint8_t READ_TIMEOUT = 20;
static const uint8_t HEADER = 0x5A;

static const uint32_t INIT_TIMEOUT = 10000;
static const uint32_t INIT_END_TIMEOUT = 10000;
static const uint32_t FIRST_POLL_TIMEOUT = 650;
static const uint32_t POLL_INTERVAL = 30000;
static const uint32_t RESPONSE_TIMEOUT = 600;
static const uint32_t INIT_FAIL_TIMEOUT = 30000;

enum class CommandType : uint8_t { Normal, Response, Resend };

enum class ACState : uint8_t {
  Initializing, Handshake, FirstPoll, HandshakeEnding, Ready, Failed,
};

class Driver : public panasonic::IDriver {
 public:
  Driver(HardwareSerial &serial, panasonic::Listener *listener);

  // IDriver
  void setup() override;
  void loop() override;
  panasonic::ProtocolType protocol_type() const override { return panasonic::ProtocolType::WLAN; }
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
  // eco/econavi/mild_dry: not supported on DNSK-P11; inherit IDriver no-op stubs.

 private:
  HardwareSerial &serial_;
  panasonic::Listener *listener_;
  int8_t current_temperature_offset_ = 0;
  int8_t outside_temperature_offset_ = 0;

  std::vector<uint8_t> rx_buffer_;
  uint32_t init_time_ = 0;
  uint32_t last_read_ = 0;
  uint32_t last_packet_sent_ = 0;
  uint32_t last_packet_received_ = 0;

  ACState state_ = ACState::Initializing;
  bool waiting_for_response_ = false;
  uint8_t transmit_packet_count_ = 0;
  uint8_t receive_packet_count_ = 0;

  const uint8_t *last_command_ = nullptr;
  size_t last_command_length_ = 0;

  uint8_t set_queue_[16][2];
  uint8_t set_queue_index_ = 0;

  panasonic::State cached_;

  void read_data();
  void handle_init_packets();
  void handle_handshake_packet();
  void handle_poll();
  void handle_packet();
  void handle_resend();
  bool verify_packet();

  void send_set_command();
  void send_command(const uint8_t *cmd, size_t len, CommandType type = CommandType::Normal);
  void send_packet(std::vector<uint8_t> packet, CommandType type = CommandType::Normal);
  void set_value(uint8_t key, uint8_t value);

  void update_outside_temperature(int8_t raw);
  void update_current_temperature(int8_t raw);
  void update_target_temperature(uint8_t raw);
  void update_swing_vertical(const char *swing);
  void update_swing_horizontal(const char *swing);
  void update_nanoex(bool nanoex);

  void publish_state();
  void log(uint8_t level, const char *msg);
  void log_packet(const std::vector<uint8_t> &data, bool outgoing);
};

}  // namespace PanasonicWLAN

#endif  // USE_PROTOCOL_WLAN
