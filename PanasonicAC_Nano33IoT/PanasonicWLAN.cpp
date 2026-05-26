// PanasonicWLAN.cpp - port of DomiStyle/esphome-panasonic-ac WLAN (DNSK-P11) protocol.
//
// Behavior preserved verbatim from the original ESPHome component:
//   - 16-step handshake driven by AC responses
//   - 0x5A header, byte-1 packet counter, last byte = two's-complement checksum
//   - Separate tx/rx packet counters; 0xFE rollover special-case
//   - Sync packet (0x66) triggers re-handshake
//   - Set-queue batched into a single command on send
//   - Ping reply, report ack, query response, command ack
//   - 30s polling cadence once Ready
//   - Resend last command after RESPONSE_TIMEOUT silence

#include "PanasonicWLAN.h"

#ifdef USE_PROTOCOL_WLAN

#include <cmath>

namespace PanasonicWLAN {

using panasonic::ClimateMode;
using panasonic::ClimateAction;
using panasonic::SwingMode;
using panasonic::State;
using panasonic::Listener;

// ============================================================================
// Command tables (from esppac_commands_wlan.h)
// ============================================================================
static const uint8_t CMD_HANDSHAKE_1[]{0x00, 0x06, 0x00, 0x00};
static const uint8_t CMD_HANDSHAKE_2[]{0x00, 0x09, 0x00, 0x00};
static const uint8_t CMD_HANDSHAKE_3[]{0x00, 0x0C, 0x00, 0x00};
static const uint8_t CMD_HANDSHAKE_4[]{0x00, 0x10, 0x00, 0x01, 0x20};
static const uint8_t CMD_HANDSHAKE_5[]{0x00, 0x11, 0x00, 0x02, 0x00, 0x01};
static const uint8_t CMD_HANDSHAKE_6[]{0x00, 0x12, 0x00, 0x04, 0x01, 0x10, 0x11, 0x12};
static const uint8_t CMD_HANDSHAKE_7[]{0x00, 0x41, 0x00, 0x00};
static const uint8_t CMD_HANDSHAKE_8[]{0x01, 0x4C, 0x00, 0x00};
static const uint8_t CMD_HANDSHAKE_9[]{0x10, 0x00, 0x00, 0x00};
static const uint8_t CMD_HANDSHAKE_10[]{0x10, 0x01, 0x00, 0x05, 0x01, 0x30, 0x01, 0x00, 0x01};
static const uint8_t CMD_HANDSHAKE_11[]{0x00, 0x18, 0x00, 0x00};
static const uint8_t CMD_HANDSHAKE_12[]{0x01, 0x00, 0x00, 0x01, 0x10};
static const uint8_t CMD_HANDSHAKE_13[]{0x10, 0x08, 0x00, 0x09, 0x01, 0x01, 0x30, 0x01, 0x01, 0x02, 0x42, 0x01, 0x42};
static const uint8_t CMD_HANDSHAKE_14[]{0x01, 0x89, 0x00, 0x07, 0x00, 0xB8, 0xB7, 0xF1, 0x9B, 0x4F, 0xA6};
static const uint8_t CMD_HANDSHAKE_15[]{0x00, 0xA0, 0x00, 0x13, 0x00, 0x08, 0x30, 0x32, 0x2E, 0x30, 0x33, 0x2E,
                                        0x30, 0x30, 0x08, 0x30, 0x31, 0x30, 0x31, 0x30, 0x31, 0x30, 0x33};
static const uint8_t CMD_HANDSHAKE_16[]{0x01, 0x00, 0x00, 0x01, 0x11};

static const uint8_t CMD_PING[]{0x01, 0x81, 0x00, 0x03, 0x00, 0x11, 0x12};

static const uint8_t CMD_POLL[]{0x10, 0x09, 0x00, 0x38, 0x01, 0x01, 0x30, 0x01, 0x11, 0x00, 0x80, 0x00,
                                0x00, 0xB0, 0x00, 0x02, 0x31, 0x00, 0x00, 0xA0, 0x00, 0x00, 0xA1, 0x00,
                                0x00, 0xA5, 0x00, 0x00, 0xA4, 0x00, 0x00, 0xB2, 0x00, 0x02, 0x35, 0x00,
                                0x02, 0x33, 0x00, 0x02, 0x34, 0x00, 0x02, 0x32, 0x00, 0x00, 0xBB, 0x00,
                                0x00, 0xBE, 0x00, 0x02, 0x20, 0x00, 0x02, 0x21, 0x00, 0x00, 0x86, 0x00};

static const uint8_t CMD_REPORT_ACK[]{0x10, 0x8A, 0x00, 0x04, 0x00, 0x01, 0x30, 0x01};

// ============================================================================
// Decode helpers (from esppac_wlan.cpp, verbatim)
// ============================================================================
static ClimateMode determine_mode(uint8_t mode) {
  switch (mode) {
    case 0x41: return ClimateMode::HeatCool;
    case 0x42: return ClimateMode::Cool;
    case 0x43: return ClimateMode::Heat;
    case 0x44: return ClimateMode::Dry;
    case 0x45: return ClimateMode::FanOnly;
    default:   return ClimateMode::Off;
  }
}

static const char *determine_fan_speed(uint8_t speed) {
  switch (speed) {
    case 0x32: return "1";
    case 0x33: return "2";
    case 0x34: return "3";
    case 0x35: return "4";
    case 0x36: return "5";
    case 0x41: return "Automatic";
    default:   return "Unknown";
  }
}

static const char *determine_preset(uint8_t preset) {
  switch (preset) {
    case 0x43: return "Quiet";
    case 0x42: return "Powerful";
    case 0x41: return "Normal";
    default:   return "Normal";
  }
}

static const char *determine_swing_vertical(uint8_t swing) {
  switch (swing) {
    case 0x42: return "down";
    case 0x45: return "down_center";
    case 0x43: return "center";
    case 0x44: return "up_center";
    case 0x41: return "up";
    default:   return "Unknown";
  }
}

static const char *determine_swing_horizontal(uint8_t swing) {
  switch (swing) {
    case 0x42: return "left";
    case 0x5C: return "left_center";
    case 0x43: return "center";
    case 0x56: return "right_center";
    case 0x41: return "right";
    default:   return "Unknown";
  }
}

static SwingMode determine_swing(uint8_t swing) {
  switch (swing) {
    case 0x41: return SwingMode::Both;
    case 0x42: return SwingMode::Off;
    case 0x43: return SwingMode::Vertical;
    case 0x44: return SwingMode::Horizontal;
    default:   return SwingMode::Off;
  }
}

static bool determine_nanoex(uint8_t nanoex) {
  return nanoex != 0x42;
}

// ============================================================================
// Driver impl
// ============================================================================
Driver::Driver(HardwareSerial &serial, Listener *listener)
    : serial_(serial), listener_(listener) {
  rx_buffer_.reserve(BUFFER_SIZE);
}

void Driver::setup() {
  init_time_ = millis();
  last_packet_sent_ = millis();
  log(panasonic::LOG_INFO, "Using DNSK-P11 protocol via CN-WLAN");
}

void Driver::loop() {
  if (state_ != ACState::Ready) {
    handle_init_packets();
    if (millis() - init_time_ > INIT_FAIL_TIMEOUT) {
      log(panasonic::LOG_ERROR, "Initialization failed (timeout); retrying");
      // Auto-recover: re-arm and start over. (Upstream's mark_failed() permanently
      // stops the component; we don't have a supervisor so we retry instead.)
      init_time_ = millis();
      state_ = ACState::Initializing;
      transmit_packet_count_ = 0;
      receive_packet_count_ = 0;
      rx_buffer_.clear();
      waiting_for_response_ = false;
      return;
    }
  }

  if (millis() - last_read_ > READ_TIMEOUT && !rx_buffer_.empty()) {
    log_packet(rx_buffer_, false);
    if (!verify_packet()) return;
    waiting_for_response_ = false;
    last_packet_received_ = millis();

    if (state_ == ACState::Ready || state_ == ACState::FirstPoll ||
        state_ == ACState::HandshakeEnding) {
      handle_packet();
    } else {
      handle_handshake_packet();
    }
    rx_buffer_.clear();
  }

  read_data();
  handle_resend();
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

void Driver::handle_init_packets() {
  if (state_ == ACState::Initializing) {
    if (millis() - init_time_ > INIT_TIMEOUT) {
      log(panasonic::LOG_DEBUG, "Starting handshake [1/16]");
      send_command(CMD_HANDSHAKE_1, sizeof(CMD_HANDSHAKE_1));
      delay(3);
      send_command(CMD_HANDSHAKE_2, sizeof(CMD_HANDSHAKE_2));
      state_ = ACState::Handshake;
    }
  } else if (state_ == ACState::FirstPoll &&
             millis() - last_packet_sent_ > FIRST_POLL_TIMEOUT) {
    log(panasonic::LOG_DEBUG, "Polling for the first time");
    send_command(CMD_POLL, sizeof(CMD_POLL));
    state_ = ACState::HandshakeEnding;
  } else if (state_ == ACState::HandshakeEnding &&
             millis() - last_packet_sent_ > INIT_END_TIMEOUT) {
    log(panasonic::LOG_DEBUG, "Finishing handshake [16/16]");
    send_command(CMD_HANDSHAKE_16, sizeof(CMD_HANDSHAKE_16));
  }
}

bool Driver::verify_packet() {
  if (rx_buffer_.size() < 5) {
    log(panasonic::LOG_WARN, "Dropping invalid packet (length)");
    rx_buffer_.clear();
    return false;
  }
  if (rx_buffer_[0] == 0x66) {
    log(panasonic::LOG_INFO, "Received sync packet, triggering re-init");
    init_time_ -= INIT_TIMEOUT;
    rx_buffer_.clear();
    return false;
  }
  if (rx_buffer_[0] != HEADER) {
    log(panasonic::LOG_WARN, "Dropping invalid packet (header)");
    rx_buffer_.clear();
    return false;
  }

  if (state_ == ACState::Ready && waiting_for_response_) {
    if (rx_buffer_[1] != (uint8_t)(transmit_packet_count_ - 1) &&
        rx_buffer_[1] != 0xFE) {
      log(panasonic::LOG_WARN, "Correcting shifted tx counter");
      receive_packet_count_ = rx_buffer_[1];
    }
  } else if (state_ == ACState::Ready) {
    if (rx_buffer_[1] != receive_packet_count_) {
      log(panasonic::LOG_WARN, "Correcting shifted rx counter");
      receive_packet_count_ = rx_buffer_[1];
    }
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

// --- update helpers ---
void Driver::update_outside_temperature(int8_t temperature) {
  int16_t t = (int16_t)temperature + outside_temperature_offset_;
  if (t > (int16_t)panasonic::TEMPERATURE_THRESHOLD) {
    log(panasonic::LOG_WARN, "Out-of-range outside temperature");
    return;
  }
  cached_.outside_temperature = (float)t;
}

void Driver::update_current_temperature(int8_t temperature) {
  int16_t t = (int16_t)temperature + current_temperature_offset_;
  if (t > (int16_t)panasonic::TEMPERATURE_THRESHOLD) {
    log(panasonic::LOG_WARN, "Out-of-range current temperature");
    return;
  }
  cached_.current_temperature = (float)t;
}

void Driver::update_target_temperature(uint8_t raw_value) {
  float temperature = (float)raw_value * panasonic::TEMPERATURE_STEP;
  temperature += (float)current_temperature_offset_;
  if (temperature > (float)panasonic::TEMPERATURE_THRESHOLD) {
    log(panasonic::LOG_WARN, "Out-of-range target temperature");
    return;
  }
  cached_.target_temperature = temperature;
}

void Driver::update_swing_vertical(const char *swing) {
  if (swing && strcmp(swing, "Unknown") != 0) cached_.vertical_swing = swing;
}

void Driver::update_swing_horizontal(const char *swing) {
  if (swing && strcmp(swing, "Unknown") != 0) cached_.horizontal_swing = swing;
}

void Driver::update_nanoex(bool nanoex) { cached_.nanoex = nanoex; }

void Driver::publish_state() {
  cached_.ready = (state_ == ACState::Ready);
  cached_.action = panasonic::determine_action(cached_);
  if (listener_) listener_->on_state_changed(cached_);
}

// --- packet handlers ---
void Driver::handle_packet() {
  if (rx_buffer_[2] == 0x01 && rx_buffer_[3] == 0x01) {
    log(panasonic::LOG_DEBUG, "Answering ping");
    send_command(CMD_PING, sizeof(CMD_PING), CommandType::Response);
    return;
  }

  if (rx_buffer_[2] == 0x10 && rx_buffer_[3] == 0x89) {
    log(panasonic::LOG_DEBUG, "Received query response");
    if (rx_buffer_.size() != 125) {
      log(panasonic::LOG_WARN, "Invalid query response size");
      return;
    }
    if (rx_buffer_[14] == 0x31) {
      cached_.mode = ClimateMode::Off;
    } else {
      cached_.mode = determine_mode(rx_buffer_[18]);
    }
    update_target_temperature((int8_t)rx_buffer_[22]);
    update_current_temperature((int8_t)rx_buffer_[62]);
    update_outside_temperature((int8_t)rx_buffer_[66]);
    update_swing_horizontal(determine_swing_horizontal(rx_buffer_[34]));
    update_swing_vertical(determine_swing_vertical(rx_buffer_[38]));
    update_nanoex(determine_nanoex(rx_buffer_[50]));
    cached_.fan_mode = determine_fan_speed(rx_buffer_[26]);
    cached_.preset   = determine_preset(rx_buffer_[42]);
    cached_.swing_mode = determine_swing(rx_buffer_[30]);
    publish_state();
    return;
  }

  if (rx_buffer_[2] == 0x10 && rx_buffer_[3] == 0x88) {
    log(panasonic::LOG_VERBOSE, "Received command ack");
    return;
  }

  if (rx_buffer_[2] == 0x10 && rx_buffer_[3] == 0x0A) {
    log(panasonic::LOG_VERBOSE, "Received report");
    send_command(CMD_REPORT_ACK, sizeof(CMD_REPORT_ACK), CommandType::Response);
    if (rx_buffer_.size() < 13) {
      log(panasonic::LOG_ERROR, "Report too short");
      return;
    }
    uint8_t pair_count = rx_buffer_[10];
    for (uint8_t i = 0; i < pair_count; i++) {
      size_t idx = (size_t)(4 * 3) + (size_t)(i * 4);
      if (idx + 2 >= rx_buffer_.size()) break;
      uint8_t key = rx_buffer_[idx];
      uint8_t val = rx_buffer_[idx + 2];
      switch (key) {
        case 0x80: if (val == 0x31) cached_.mode = ClimateMode::Off; break;
        case 0xB0: cached_.mode = determine_mode(val); break;
        case 0x31: update_target_temperature((int8_t)val); break;
        case 0xA0: cached_.fan_mode = determine_fan_speed(val); break;
        case 0xB2: cached_.preset = determine_preset(val); break;
        case 0xA1: cached_.swing_mode = determine_swing(val); break;
        case 0xA5: update_swing_horizontal(determine_swing_horizontal(val)); break;
        case 0xA4: update_swing_vertical(determine_swing_vertical(val)); break;
        case 0x33: update_nanoex(determine_nanoex(val)); break;
        case 0x20: break;
        default: break;
      }
    }
    publish_state();
    return;
  }

  if (rx_buffer_[2] == 0x01 && rx_buffer_[3] == 0x80) {
    log(panasonic::LOG_INFO, "DNSK-P11 protocol ready");
    state_ = ACState::Ready;
    cached_.ready = true;
    publish_state();
    return;
  }

  log(panasonic::LOG_WARN, "Received unknown packet");
}

void Driver::handle_handshake_packet() {
  uint8_t b2 = rx_buffer_[2], b3 = rx_buffer_[3];
  if      (b2 == 0x00 && b3 == 0x89) { log(panasonic::LOG_DEBUG, "HS [2/16]");  send_command(CMD_HANDSHAKE_3,  sizeof(CMD_HANDSHAKE_3));  }
  else if (b2 == 0x00 && b3 == 0x8C) { log(panasonic::LOG_DEBUG, "HS [3/16]");  send_command(CMD_HANDSHAKE_4,  sizeof(CMD_HANDSHAKE_4));  }
  else if (b2 == 0x00 && b3 == 0x90) { log(panasonic::LOG_DEBUG, "HS [4/16]");  send_command(CMD_HANDSHAKE_5,  sizeof(CMD_HANDSHAKE_5));  }
  else if (b2 == 0x00 && b3 == 0x91) { log(panasonic::LOG_DEBUG, "HS [5/16]");  send_command(CMD_HANDSHAKE_6,  sizeof(CMD_HANDSHAKE_6));  }
  else if (b2 == 0x00 && b3 == 0x92) { log(panasonic::LOG_DEBUG, "HS [6/16]");  send_command(CMD_HANDSHAKE_7,  sizeof(CMD_HANDSHAKE_7));  }
  else if (b2 == 0x00 && b3 == 0xC1) { log(panasonic::LOG_DEBUG, "HS [7/16]");  send_command(CMD_HANDSHAKE_8,  sizeof(CMD_HANDSHAKE_8));  }
  else if (b2 == 0x01 && b3 == 0xCC) { log(panasonic::LOG_DEBUG, "HS [8/16]");  send_command(CMD_HANDSHAKE_9,  sizeof(CMD_HANDSHAKE_9));  }
  else if (b2 == 0x10 && b3 == 0x80) { log(panasonic::LOG_DEBUG, "HS [9/16]");  send_command(CMD_HANDSHAKE_10, sizeof(CMD_HANDSHAKE_10)); }
  else if (b2 == 0x10 && b3 == 0x81) { log(panasonic::LOG_DEBUG, "HS [10/16]"); send_command(CMD_HANDSHAKE_11, sizeof(CMD_HANDSHAKE_11)); }
  else if (b2 == 0x00 && b3 == 0x98) { log(panasonic::LOG_DEBUG, "HS [11/16]"); send_command(CMD_HANDSHAKE_12, sizeof(CMD_HANDSHAKE_12)); }
  else if (b2 == 0x01 && b3 == 0x80) { log(panasonic::LOG_DEBUG, "HS [12/16]"); send_command(CMD_HANDSHAKE_13, sizeof(CMD_HANDSHAKE_13)); }
  else if (b2 == 0x10 && b3 == 0x88) { log(panasonic::LOG_DEBUG, "HS [13/16] (ignored)"); }
  else if (b2 == 0x10 && b3 == 0x09) {
    log(panasonic::LOG_DEBUG, "HS [14/16] rx counter");
    receive_packet_count_ = rx_buffer_[1];
    send_command(CMD_HANDSHAKE_14, sizeof(CMD_HANDSHAKE_14), CommandType::Response);
  }
  else if (b2 == 0x00 && b3 == 0x20) {
    log(panasonic::LOG_DEBUG, "HS [15/16]");
    state_ = ACState::FirstPoll;
    send_command(CMD_HANDSHAKE_15, sizeof(CMD_HANDSHAKE_15), CommandType::Response);
  }
  else {
    log(panasonic::LOG_WARN, "Unknown handshake packet");
  }
}

void Driver::handle_poll() {
  if (state_ == ACState::Ready && millis() - last_packet_sent_ > POLL_INTERVAL) {
    log(panasonic::LOG_VERBOSE, "Polling AC");
    send_command(CMD_POLL, sizeof(CMD_POLL));
  }
}

void Driver::handle_resend() {
  if (waiting_for_response_ &&
      millis() - last_packet_sent_ > RESPONSE_TIMEOUT &&
      rx_buffer_.empty()) {
    log(panasonic::LOG_DEBUG, "Resending previous packet");
    send_command(last_command_, last_command_length_, CommandType::Resend);
  }
}

// --- tx ---
void Driver::send_set_command() {
  if (set_queue_index_ == 0) return;

  int packetLength = (3 * 4) + (set_queue_index_ * 4);
  std::vector<uint8_t> packet(packetLength, 0);
  packet[2] = 0x10; packet[3] = 0x08;
  packet[4] = 0x00; packet[5] = (uint8_t)((4 * set_queue_index_) - 1 + 6);
  packet[6] = 0x01; packet[7] = 0x01;
  packet[8]  = 0x30; packet[9]  = 0x01;
  packet[10] = set_queue_index_; packet[11] = 0x00;

  for (uint8_t i = 0; i < set_queue_index_; i++) {
    packet[12 + (i * 4) + 0] = set_queue_[i][0];
    packet[12 + (i * 4) + 1] = 0x01;
    packet[12 + (i * 4) + 2] = set_queue_[i][1];
    packet[12 + (i * 4) + 3] = 0x00;
  }

  send_packet(packet, CommandType::Normal);
  set_queue_index_ = 0;
}

void Driver::send_command(const uint8_t *command, size_t commandLength, CommandType type) {
  std::vector<uint8_t> packet(commandLength + 3, 0);
  for (size_t i = 0; i < commandLength; i++) packet[i + 2] = command[i];
  last_command_ = command;
  last_command_length_ = commandLength;
  send_packet(packet, type);
}

void Driver::send_packet(std::vector<uint8_t> packet, CommandType type) {
  uint8_t length = (uint8_t)packet.size();
  uint8_t checksum = 0;
  packet[0] = HEADER;

  uint8_t packetCount = transmit_packet_count_;
  if (type == CommandType::Response)      packetCount = receive_packet_count_;
  else if (type == CommandType::Resend)   packetCount = transmit_packet_count_ - 1;
  packet[1] = packetCount;

  for (uint8_t b : packet) checksum += b;
  checksum = (uint8_t)(~checksum + 1);
  packet[length - 1] = checksum;

  last_packet_sent_ = millis();

  if (type == CommandType::Normal) {
    if (transmit_packet_count_ == 0xFE) transmit_packet_count_ = 0x01;
    else                                transmit_packet_count_++;
  } else if (type == CommandType::Response) {
    if (receive_packet_count_ == 0xFE) receive_packet_count_ = 0x01;
    else                               receive_packet_count_++;
  }

  if (type != CommandType::Response) waiting_for_response_ = true;

  serial_.write(packet.data(), packet.size());
  serial_.flush();
  log_packet(packet, true);
}

void Driver::set_value(uint8_t key, uint8_t value) {
  if (set_queue_index_ >= 15) {
    log(panasonic::LOG_ERROR, "Set queue overflow");
    set_queue_index_ = 0;
    return;
  }
  set_queue_[set_queue_index_][0] = key;
  set_queue_[set_queue_index_][1] = value;
  set_queue_index_++;
}

// --- IDriver control API ---
bool Driver::set_mode(ClimateMode m) {
  if (state_ != ACState::Ready) return false;
  switch (m) {
    case ClimateMode::Cool:     set_value(0xB0, 0x42); set_value(0x80, 0x30); break;
    case ClimateMode::Heat:     set_value(0xB0, 0x43); set_value(0x80, 0x30); break;
    case ClimateMode::Dry:      set_value(0xB0, 0x44); set_value(0x80, 0x30); break;
    case ClimateMode::HeatCool: set_value(0xB0, 0x41); set_value(0x80, 0x30); break;
    case ClimateMode::FanOnly:  set_value(0xB0, 0x45); set_value(0x80, 0x30); break;
    case ClimateMode::Off:      set_value(0x80, 0x31); break;
  }
  cached_.mode = m;
  publish_state();
  send_set_command();
  return true;
}

bool Driver::set_target_temperature(float c) {
  if (state_ != ACState::Ready) return false;
  float adjusted = c - (float)current_temperature_offset_;
  set_value(0x31, (uint8_t)(adjusted * 2.0f));
  send_set_command();
  return true;
}

bool Driver::set_fan_mode(const char *fan_mode) {
  if (state_ != ACState::Ready || !fan_mode) return false;
  if      (!strcmp(fan_mode, "Automatic")) { set_value(0xB2, 0x41); set_value(0xA0, 0x41); }
  else if (!strcmp(fan_mode, "1"))         { set_value(0xB2, 0x41); set_value(0xA0, 0x32); }
  else if (!strcmp(fan_mode, "2"))         { set_value(0xB2, 0x41); set_value(0xA0, 0x33); }
  else if (!strcmp(fan_mode, "3"))         { set_value(0xB2, 0x41); set_value(0xA0, 0x34); }
  else if (!strcmp(fan_mode, "4"))         { set_value(0xB2, 0x41); set_value(0xA0, 0x35); }
  else if (!strcmp(fan_mode, "5"))         { set_value(0xB2, 0x41); set_value(0xA0, 0x36); }
  else return false;
  send_set_command();
  return true;
}

bool Driver::set_swing_mode(SwingMode sm) {
  if (state_ != ACState::Ready) return false;
  switch (sm) {
    case SwingMode::Both:       set_value(0xA1, 0x41); break;
    case SwingMode::Off:        set_value(0xA1, 0x42); set_value(0xA4, 0x43);
                                set_value(0xA5, 0x43); set_value(0x35, 0x42); break;
    case SwingMode::Vertical:   set_value(0xA1, 0x43); set_value(0xA5, 0x43); break;
    case SwingMode::Horizontal: set_value(0xA1, 0x44); set_value(0xA4, 0x43); break;
  }
  send_set_command();
  return true;
}

bool Driver::set_preset(const char *preset) {
  if (state_ != ACState::Ready || !preset) return false;
  if      (!strcmp(preset, "Normal"))   { set_value(0xB2, 0x41); set_value(0x35, 0x42); set_value(0x34, 0x42); }
  else if (!strcmp(preset, "Powerful")) { set_value(0xB2, 0x42); set_value(0x35, 0x42); set_value(0x34, 0x42); }
  else if (!strcmp(preset, "Quiet"))    { set_value(0xB2, 0x43); set_value(0x35, 0x42); set_value(0x34, 0x42); }
  else return false;
  send_set_command();
  return true;
}

bool Driver::set_vertical_swing_position(const char *pos) {
  if (state_ != ACState::Ready || !pos) return false;
  if      (!strcmp(pos, "down"))        set_value(0xA4, 0x42);
  else if (!strcmp(pos, "down_center")) set_value(0xA4, 0x45);
  else if (!strcmp(pos, "center"))      set_value(0xA4, 0x43);
  else if (!strcmp(pos, "up_center"))   set_value(0xA4, 0x44);
  else if (!strcmp(pos, "up"))          set_value(0xA4, 0x41);
  else                                  return false;
  send_set_command();
  return true;
}

bool Driver::set_horizontal_swing_position(const char *pos) {
  if (state_ != ACState::Ready || !pos) return false;
  if      (!strcmp(pos, "left"))         set_value(0xA5, 0x42);
  else if (!strcmp(pos, "left_center"))  set_value(0xA5, 0x5C);
  else if (!strcmp(pos, "center"))       set_value(0xA5, 0x43);
  else if (!strcmp(pos, "right_center")) set_value(0xA5, 0x56);
  else if (!strcmp(pos, "right"))        set_value(0xA5, 0x41);
  else                                   return false;
  send_set_command();
  return true;
}

bool Driver::set_nanoex(bool on) {
  if (state_ != ACState::Ready) return false;
  set_value(0x33, on ? 0x45 : 0x42);
  send_set_command();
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

}  // namespace PanasonicWLAN

#endif  // USE_PROTOCOL_WLAN
