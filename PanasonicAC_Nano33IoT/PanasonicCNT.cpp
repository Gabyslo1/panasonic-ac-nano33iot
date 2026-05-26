// PanasonicCNT.cpp - port of DomiStyle/esphome-panasonic-ac CN-CNT (CZ-TACG1) protocol.
//
// Behavior preserved verbatim from the original ESPHome component:
//   - Polling: send 0x70-headed poll every 5s
//   - AC replies with 0x70-headed 10-byte state record
//   - Commands: 0xF0-headed 10-byte payload, sent at most every 250ms
//   - Single byte checksum: sum of all bytes (including header+length) = 0 mod 256
//     (sender computes by subtracting all bytes from 0; verifier sums all to 0)
//   - State decoding uses bit-field layout in data[0..9]:
//       data[0]: mode (high nib) | power (low nib)
//       data[1]: target temperature * 2 (in TEMPERATURE_STEP units)
//       data[2]: mild_dry (0x7F = on, 0x80 = off)
//       data[3]: fan speed (0xA0/auto, 0x30..0x70)
//       data[4]: vertical swing (high nib) | horizontal swing (low nib)
//       data[5]: nanoex bit (0x40) | econavi bit (0x10) | preset (low nib)
//       data[8]: eco (0x40 = on, 0x00 = off)

#include "PanasonicCNT.h"

#ifdef USE_PROTOCOL_CNT

#include <cmath>

namespace PanasonicCNT {

using panasonic::ClimateMode;
using panasonic::ClimateAction;
using panasonic::SwingMode;
using panasonic::State;
using panasonic::Listener;

// Poll command (10 bytes of zeros, header+length+checksum prepended in send_command).
static const std::vector<uint8_t> CMD_POLL = {0x00, 0x00, 0x00, 0x00, 0x00,
                                              0x00, 0x00, 0x00, 0x00, 0x00};

// ============================================================================
// Decode helpers (from esppac_cnt.cpp, verbatim)
// ============================================================================
static ClimateMode determine_mode(uint8_t mode) {
  uint8_t nib1 = (mode >> 4) & 0x0F;  // mode in high nib
  uint8_t nib2 = (mode >> 0) & 0x0F;  // power in low nib

  if (nib2 == 0x00) return ClimateMode::Off;

  switch (nib1) {
    case 0x00: return ClimateMode::HeatCool;
    case 0x03: return ClimateMode::Cool;
    case 0x04: return ClimateMode::Heat;
    case 0x02: return ClimateMode::Dry;
    case 0x06: return ClimateMode::FanOnly;
    default:   return ClimateMode::Off;
  }
}

static const char *determine_fan_speed(uint8_t speed) {
  switch (speed) {
    case 0xA0: return "Automatic";
    case 0x30: return "1";
    case 0x40: return "2";
    case 0x50: return "3";
    case 0x60: return "4";
    case 0x70: return "5";
    default:   return "Unknown";
  }
}

static const char *determine_vertical_swing(uint8_t swing) {
  uint8_t nib = (swing >> 4) & 0x0F;
  switch (nib) {
    case 0x0E: return "swing";
    case 0x0F: return "auto";
    case 0x01: return "up";
    case 0x02: return "up_center";
    case 0x03: return "center";
    case 0x04: return "down_center";
    case 0x05: return "down";
    case 0x00: return "unsupported";
    default:   return "Unknown";
  }
}

static const char *determine_horizontal_swing(uint8_t swing) {
  uint8_t nib = swing & 0x0F;
  switch (nib) {
    case 0x0D: return "auto";
    case 0x09: return "left";
    case 0x0A: return "left_center";
    case 0x06: return "center";
    case 0x0B: return "right_center";
    case 0x0C: return "right";
    case 0x00: return "unsupported";
    default:   return "Unknown";
  }
}

static const char *determine_preset(uint8_t preset) {
  uint8_t nib = preset & 0x0F;
  switch (nib) {
    case 0x02: return "Powerful";
    case 0x04: return "Quiet";
    case 0x00: return "Normal";
    default:   return "Normal";
  }
}

static bool determine_preset_nanoex(uint8_t preset) {
  return ((preset >> 4) & 0x04) == 0x04;
}

static bool determine_eco(uint8_t value)      { return value == 0x40; }
static bool determine_econavi(uint8_t value)  { return (value & 0x10) == 0x10; }
static bool determine_mild_dry(uint8_t value) { return value == 0x7F; }

static uint16_t determine_power_consumption(uint8_t b28, uint8_t b29, uint8_t offset) {
  return (uint16_t)(b28 + (b29 * 256)) - offset;
}

// ============================================================================
// Driver impl
// ============================================================================
Driver::Driver(HardwareSerial &serial, Listener *listener)
    : serial_(serial), listener_(listener), data_(10, 0) {
  rx_buffer_.reserve(BUFFER_SIZE);
}

void Driver::setup() {
  last_packet_sent_ = millis();
  log(panasonic::LOG_INFO, "Using CZ-TACG1 protocol via CN-CNT");
}

void Driver::loop() {
  read_data();

  if (millis() - last_read_ > READ_TIMEOUT && !rx_buffer_.empty()) {
    log_packet(rx_buffer_, false);
    if (!verify_packet()) return;
    waiting_for_response_ = false;
    last_packet_received_ = millis();
    handle_packet();
    rx_buffer_.clear();
  }

  handle_cmd();
  handle_poll();
}

void Driver::read_data() {
  while (serial_.available()) {
    if (rx_buffer_.size() >= BUFFER_SIZE) {
      log(panasonic::LOG_ERROR, "rx buffer overflow, clearing");
      rx_buffer_.clear();
    }
    rx_buffer_.push_back((uint8_t) serial_.read());
    last_read_ = millis();
  }
}

bool Driver::verify_packet() {
  if (rx_buffer_.size() < 12) {
    log(panasonic::LOG_WARN, "Dropping invalid packet (length)");
    rx_buffer_.clear();
    return false;
  }
  if (rx_buffer_[0] != CTRL_HEADER && rx_buffer_[0] != POLL_HEADER) {
    log(panasonic::LOG_WARN, "Dropping invalid packet (header)");
    rx_buffer_.clear();
    return false;
  }
  // byte[1] = payload length = total - header(1) - length(1) - checksum(1)
  if (rx_buffer_[1] != rx_buffer_.size() - 3) {
    log(panasonic::LOG_DEBUG, "Dropping invalid packet (length mismatch)");
    rx_buffer_.clear();
    return false;
  }
  uint8_t checksum = 0;
  for (uint8_t b : rx_buffer_) checksum += b;
  if (checksum != 0) {
    log(panasonic::LOG_DEBUG, "Dropping invalid packet (checksum)");
    rx_buffer_.clear();
    return false;
  }
  return true;
}

void Driver::handle_packet() {
  if (rx_buffer_[0] == POLL_HEADER) {
    // Copy 10-byte state record from offset 2..11
    data_.assign(rx_buffer_.begin() + 2, rx_buffer_.begin() + 12);
    apply_data(/*include_temperatures_and_power=*/true);
    publish_state();
    if (state_ != ACState::Ready) {
      state_ = ACState::Ready;
      log(panasonic::LOG_INFO, "CZ-TACG1 protocol ready");
    }
  } else {
    log(panasonic::LOG_DEBUG, "Received unknown packet");
  }
}

// Decode data_[0..9] into cached_; for poll responses also decode the temperature
// and power-consumption fields that live at rx_buffer_[18..22] and [28..30].
void Driver::apply_data(bool include_temperatures_and_power) {
  cached_.mode = determine_mode(data_[0]);
  cached_.fan_mode = determine_fan_speed(data_[3]);

  const char *vsw = determine_vertical_swing(data_[4]);
  const char *hsw = determine_horizontal_swing(data_[4]);
  if (vsw && strcmp(vsw, "Unknown") != 0) cached_.vertical_swing = vsw;
  if (hsw && strcmp(hsw, "Unknown") != 0) cached_.horizontal_swing = hsw;

  // Synthesized swing mode (upstream's rule: vertical=="auto" + horizontal=="auto" -> BOTH, etc.)
  if (!strcmp(vsw, "auto") && !strcmp(hsw, "auto")) cached_.swing_mode = SwingMode::Both;
  else if (!strcmp(vsw, "auto"))                    cached_.swing_mode = SwingMode::Vertical;
  else if (!strcmp(hsw, "auto"))                    cached_.swing_mode = SwingMode::Horizontal;
  else                                              cached_.swing_mode = SwingMode::Off;

  cached_.preset  = determine_preset(data_[5]);
  cached_.nanoex  = determine_preset_nanoex(data_[5]);
  cached_.econavi = determine_econavi(data_[5]);
  cached_.eco     = determine_eco(data_[8]);
  cached_.mild_dry = determine_mild_dry(data_[2]);

  // Target temperature: data[1] is raw value in 0.5 deg increments.
  {
    float t = (float)data_[1] * panasonic::TEMPERATURE_STEP;
    t += (float)current_temperature_offset_;
    if (t <= (float)panasonic::TEMPERATURE_THRESHOLD) cached_.target_temperature = t;
  }

  if (include_temperatures_and_power) {
    // Current temperature: rx_buffer_[18] preferred, fallback [21], 0x80 = unsupported
    if (rx_buffer_.size() > 21) {
      int8_t raw = 0; bool have = false;
      if (rx_buffer_[18] != 0x80) { raw = (int8_t)rx_buffer_[18]; have = true; }
      else if (rx_buffer_[21] != 0x80) { raw = (int8_t)rx_buffer_[21]; have = true; }
      if (have) {
        int16_t t = (int16_t)raw + current_temperature_offset_;
        if (t <= (int16_t)panasonic::TEMPERATURE_THRESHOLD) cached_.current_temperature = (float)t;
      }
    }
    // Outside temperature: rx_buffer_[19] preferred, fallback [22], 0x80 = unsupported
    if (rx_buffer_.size() > 22) {
      int8_t raw = 0; bool have = false;
      if (rx_buffer_[19] != 0x80) { raw = (int8_t)rx_buffer_[19]; have = true; }
      else if (rx_buffer_[22] != 0x80) { raw = (int8_t)rx_buffer_[22]; have = true; }
      if (have) {
        int16_t t = (int16_t)raw + outside_temperature_offset_;
        if (t <= (int16_t)panasonic::TEMPERATURE_THRESHOLD) cached_.outside_temperature = (float)t;
      }
    }
    // Power consumption: bytes [28]+[29]<<8 - [30]
    if (rx_buffer_.size() > 30) {
      uint16_t p = determine_power_consumption(rx_buffer_[28], rx_buffer_[29], rx_buffer_[30]);
      cached_.power_consumption = (float)p;
    }
  }
}

void Driver::publish_state() {
  cached_.ready = (state_ == ACState::Ready);
  cached_.action = panasonic::determine_action(cached_);
  if (listener_) listener_->on_state_changed(cached_);
}

// ============================================================================
// TX
// ============================================================================
void Driver::send_command(std::vector<uint8_t> command, CommandType type, uint8_t header) {
  uint8_t length = command.size();
  command.insert(command.begin(), header);
  command.insert(command.begin() + 1, length);

  uint8_t checksum = 0;
  for (uint8_t b : command) checksum -= b;  // matches upstream's subtraction loop
  command.push_back(checksum);

  send_packet(command, type);
}

void Driver::send_packet(const std::vector<uint8_t> &packet, CommandType type) {
  last_packet_sent_ = millis();
  if (type != CommandType::Response) waiting_for_response_ = true;

  serial_.write(packet.data(), packet.size());
  serial_.flush();
  log_packet(packet, true);
}

void Driver::handle_poll() {
  if (millis() - last_packet_sent_ > POLL_INTERVAL) {
    log(panasonic::LOG_VERBOSE, "Polling AC");
    send_command(CMD_POLL, CommandType::Normal, POLL_HEADER);
  }
}

void Driver::handle_cmd() {
  if (!cmd_.empty() && millis() - last_packet_sent_ > CMD_INTERVAL) {
    log(panasonic::LOG_VERBOSE, "Sending command");
    send_command(cmd_, CommandType::Normal, CTRL_HEADER);
    cmd_.clear();
  }
}

// Pull the current state record into cmd_ so mutators have something to modify.
void Driver::prime_cmd() {
  if (cmd_.empty()) cmd_ = data_;
}

// ============================================================================
// IDriver control API — all mutators tweak cmd_, flushed on next handle_cmd()
// ============================================================================
bool Driver::set_mode(ClimateMode m) {
  if (state_ != ACState::Ready) return false;
  prime_cmd();
  switch (m) {
    case ClimateMode::Cool:     cmd_[0] = 0x34; break;
    case ClimateMode::Heat:     cmd_[0] = 0x44; break;
    case ClimateMode::Dry:      cmd_[0] = 0x24; break;
    case ClimateMode::HeatCool: cmd_[0] = 0x04; break;
    case ClimateMode::FanOnly:  cmd_[0] = 0x64; break;
    case ClimateMode::Off:      cmd_[0] = cmd_[0] & 0xF0; break;  // strip power nib
  }
  return true;
}

bool Driver::set_target_temperature(float c) {
  if (state_ != ACState::Ready) return false;
  prime_cmd();
  float adjusted = c - (float)current_temperature_offset_;
  cmd_[1] = (uint8_t)(adjusted / panasonic::TEMPERATURE_STEP);
  return true;
}

bool Driver::set_fan_mode(const char *fan_mode) {
  if (state_ != ACState::Ready || !fan_mode) return false;
  prime_cmd();
  // Reset preset nib (upstream: if current preset != Normal, clear right nib of cmd[5])
  if (strcmp(cached_.preset, "Normal") != 0) cmd_[5] = cmd_[5] & 0xF0;

  if      (!strcmp(fan_mode, "Automatic")) cmd_[3] = 0xA0;
  else if (!strcmp(fan_mode, "1"))         cmd_[3] = 0x30;
  else if (!strcmp(fan_mode, "2"))         cmd_[3] = 0x40;
  else if (!strcmp(fan_mode, "3"))         cmd_[3] = 0x50;
  else if (!strcmp(fan_mode, "4"))         cmd_[3] = 0x60;
  else if (!strcmp(fan_mode, "5"))         cmd_[3] = 0x70;
  else return false;
  return true;
}

bool Driver::set_swing_mode(SwingMode sm) {
  if (state_ != ACState::Ready) return false;
  prime_cmd();
  switch (sm) {
    case SwingMode::Both:       cmd_[4] = 0xFD; break;
    case SwingMode::Off:        cmd_[4] = 0x36; break;  // both to center
    case SwingMode::Vertical:   cmd_[4] = 0xF6; break;  // v swing, h center
    case SwingMode::Horizontal: cmd_[4] = 0x3D; break;  // h swing, v center
  }
  return true;
}

bool Driver::set_preset(const char *preset) {
  if (state_ != ACState::Ready || !preset) return false;
  prime_cmd();
  if      (!strcmp(preset, "Normal"))   cmd_[5] = (cmd_[5] & 0xF0);
  else if (!strcmp(preset, "Powerful")) cmd_[5] = (cmd_[5] & 0xF0) | 0x02;
  else if (!strcmp(preset, "Quiet"))    cmd_[5] = (cmd_[5] & 0xF0) | 0x04;
  else return false;
  return true;
}

bool Driver::set_vertical_swing_position(const char *pos) {
  if (state_ != ACState::Ready || !pos) return false;
  prime_cmd();
  if      (!strcmp(pos, "down"))        cmd_[4] = (cmd_[4] & 0x0F) | 0x50;
  else if (!strcmp(pos, "down_center")) cmd_[4] = (cmd_[4] & 0x0F) | 0x40;
  else if (!strcmp(pos, "center"))      cmd_[4] = (cmd_[4] & 0x0F) | 0x30;
  else if (!strcmp(pos, "up_center"))   cmd_[4] = (cmd_[4] & 0x0F) | 0x20;
  else if (!strcmp(pos, "up"))          cmd_[4] = (cmd_[4] & 0x0F) | 0x10;
  else if (!strcmp(pos, "swing"))       cmd_[4] = (cmd_[4] & 0x0F) | 0xE0;
  else if (!strcmp(pos, "auto"))        cmd_[4] = (cmd_[4] & 0x0F) | 0xF0;
  else return false;
  return true;
}

bool Driver::set_horizontal_swing_position(const char *pos) {
  if (state_ != ACState::Ready || !pos) return false;
  prime_cmd();
  if      (!strcmp(pos, "left"))         cmd_[4] = (cmd_[4] & 0xF0) | 0x09;
  else if (!strcmp(pos, "left_center"))  cmd_[4] = (cmd_[4] & 0xF0) | 0x0A;
  else if (!strcmp(pos, "center"))       cmd_[4] = (cmd_[4] & 0xF0) | 0x06;
  else if (!strcmp(pos, "right_center")) cmd_[4] = (cmd_[4] & 0xF0) | 0x0B;
  else if (!strcmp(pos, "right"))        cmd_[4] = (cmd_[4] & 0xF0) | 0x0C;
  else if (!strcmp(pos, "auto"))         cmd_[4] = (cmd_[4] & 0xF0) | 0x0D;
  else return false;
  return true;
}

bool Driver::set_nanoex(bool on) {
  if (state_ != ACState::Ready) return false;
  prime_cmd();
  cmd_[5] = on ? ((cmd_[5] & 0x0F) | 0x40) : (cmd_[5] & 0x0F);
  return true;
}

bool Driver::set_eco(bool on) {
  if (state_ != ACState::Ready) return false;
  prime_cmd();
  cmd_[8] = on ? 0x40 : 0x00;
  return true;
}

bool Driver::set_econavi(bool on) {
  if (state_ != ACState::Ready) return false;
  prime_cmd();
  cmd_[5] = on ? 0x10 : 0x00;
  return true;
}

bool Driver::set_mild_dry(bool on) {
  if (state_ != ACState::Ready) return false;
  prime_cmd();
  cmd_[2] = on ? 0x7F : 0x80;
  return true;
}

// --- logging ---
void Driver::log(uint8_t level, const char *msg) {
  if (listener_) listener_->on_log(level, msg);
}

void Driver::log_packet(const std::vector<uint8_t> &data, bool outgoing) {
  if (!listener_) return;
  char buf[3 * BUFFER_SIZE + 8];
  size_t off = 0;
  off += snprintf(buf + off, sizeof(buf) - off, "%s:", outgoing ? "TX" : "RX");
  for (uint8_t b : data) {
    if (off + 4 >= sizeof(buf)) break;
    off += snprintf(buf + off, sizeof(buf) - off, " %02X", b);
  }
  buf[off] = '\0';
  listener_->on_log(panasonic::LOG_VERBOSE, buf);
}

}  // namespace PanasonicCNT

#endif  // USE_PROTOCOL_CNT
