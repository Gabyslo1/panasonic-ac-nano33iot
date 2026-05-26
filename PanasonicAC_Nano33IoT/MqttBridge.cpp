// MqttBridge.cpp
#include "MqttBridge.h"
#include <cmath>

static const char *MODE_LIST    = "[\"off\",\"heat_cool\",\"cool\",\"heat\",\"dry\",\"fan_only\"]";
static const char *FAN_LIST     = "[\"Automatic\",\"1\",\"2\",\"3\",\"4\",\"5\"]";
static const char *PRESET_LIST  = "[\"Normal\",\"Powerful\",\"Quiet\"]";
static const char *SWING_LIST   = "[\"off\",\"both\",\"vertical\",\"horizontal\"]";
// CNT vertical swing has extra "swing"/"auto" positions; WLAN doesn't.
static const char *VSWING_LIST_WLAN = "[\"up\",\"up_center\",\"center\",\"down_center\",\"down\"]";
static const char *VSWING_LIST_CNT  = "[\"auto\",\"swing\",\"up\",\"up_center\",\"center\",\"down_center\",\"down\"]";
static const char *HSWING_LIST_WLAN = "[\"left\",\"left_center\",\"center\",\"right_center\",\"right\"]";
static const char *HSWING_LIST_CNT  = "[\"auto\",\"left\",\"left_center\",\"center\",\"right_center\",\"right\"]";

MqttBridge::MqttBridge(MqttClient &mqtt,
                       panasonic::IDriver &driver,
                       const char *device_id,
                       const char *friendly_name)
    : mqtt_(mqtt),
      driver_(driver),
      device_id_(device_id),
      friendly_name_(friendly_name) {
  base_ = String("panasonic_ac/") + device_id_;
}

void MqttBridge::configure_lwt() {
  String topic = availability_topic();
  mqtt_.beginWill(topic.c_str(), strlen("offline"), true, 1);
  mqtt_.print("offline");
  mqtt_.endWill();
}

void MqttBridge::on_connected() {
  publish_field(availability_topic(), "online");

  mqtt_.subscribe(mode_cmd_topic().c_str());
  mqtt_.subscribe(temp_cmd_topic().c_str());
  mqtt_.subscribe(fan_cmd_topic().c_str());
  mqtt_.subscribe(preset_cmd_topic().c_str());
  mqtt_.subscribe(swing_cmd_topic().c_str());
  mqtt_.subscribe(vswing_cmd_topic().c_str());
  mqtt_.subscribe(hswing_cmd_topic().c_str());
  mqtt_.subscribe(nanoex_cmd_topic().c_str());
  if (is_cnt()) {
    mqtt_.subscribe(eco_cmd_topic().c_str());
    mqtt_.subscribe(econavi_cmd_topic().c_str());
    mqtt_.subscribe(mild_dry_cmd_topic().c_str());
  }

  publish_discovery();
  first_publish_ = true;
  on_state_changed(driver_.state());
}

bool MqttBridge::on_message(const String &topic, const String &payload) {
  if (topic == mode_cmd_topic())   { driver_.set_mode(panasonic::str_to_mode(payload.c_str())); return true; }
  if (topic == temp_cmd_topic())   {
    float t = payload.toFloat();
    if (t >= 16.0f && t <= 30.0f) driver_.set_target_temperature(t);
    return true;
  }
  if (topic == fan_cmd_topic())    { driver_.set_fan_mode(payload.c_str()); return true; }
  if (topic == preset_cmd_topic()) { driver_.set_preset(payload.c_str()); return true; }
  if (topic == swing_cmd_topic())  { driver_.set_swing_mode(panasonic::str_to_swing(payload.c_str())); return true; }
  if (topic == vswing_cmd_topic()) { driver_.set_vertical_swing_position(payload.c_str()); return true; }
  if (topic == hswing_cmd_topic()) { driver_.set_horizontal_swing_position(payload.c_str()); return true; }
  if (topic == nanoex_cmd_topic()) { driver_.set_nanoex(payload == "ON" || payload == "on" || payload == "1"); return true; }

  if (is_cnt()) {
    if (topic == eco_cmd_topic())      { driver_.set_eco(payload == "ON" || payload == "on" || payload == "1"); return true; }
    if (topic == econavi_cmd_topic())  { driver_.set_econavi(payload == "ON" || payload == "on" || payload == "1"); return true; }
    if (topic == mild_dry_cmd_topic()) { driver_.set_mild_dry(payload == "ON" || payload == "on" || payload == "1"); return true; }
  }
  return false;
}

void MqttBridge::publish_field(const String &topic, const String &value, bool retain) {
  if (!mqtt_.connected()) return;
  mqtt_.beginMessage(topic.c_str(), value.length(), retain, 0, false);
  mqtt_.print(value);
  mqtt_.endMessage();
}

void MqttBridge::on_state_changed(const panasonic::State &s) {
  bool force = first_publish_;
  first_publish_ = false;

  if (force || s.mode != last_published_.mode)
    publish_field(mode_state_topic(), panasonic::mode_to_str(s.mode));
  if (force || s.action != last_published_.action)
    publish_field(action_topic(), panasonic::action_to_str(s.action));
  if ((force || s.target_temperature != last_published_.target_temperature) && !std::isnan(s.target_temperature))
    publish_field(temp_state_topic(), String(s.target_temperature, 1));
  if ((force || s.current_temperature != last_published_.current_temperature) && !std::isnan(s.current_temperature))
    publish_field(curr_temp_topic(), String(s.current_temperature, 1));
  if ((force || s.outside_temperature != last_published_.outside_temperature) && !std::isnan(s.outside_temperature))
    publish_field(out_temp_topic(), String(s.outside_temperature, 0));
  if (force || strcmp(s.fan_mode, last_published_.fan_mode) != 0)
    publish_field(fan_state_topic(), s.fan_mode);
  if (force || strcmp(s.preset, last_published_.preset) != 0)
    publish_field(preset_state_topic(), s.preset);
  if (force || s.swing_mode != last_published_.swing_mode)
    publish_field(swing_state_topic(), panasonic::swing_to_str(s.swing_mode));
  if (force || strcmp(s.vertical_swing, last_published_.vertical_swing) != 0)
    publish_field(vswing_state_topic(), s.vertical_swing);
  if (force || strcmp(s.horizontal_swing, last_published_.horizontal_swing) != 0)
    publish_field(hswing_state_topic(), s.horizontal_swing);
  if (force || s.nanoex != last_published_.nanoex)
    publish_field(nanoex_state_topic(), s.nanoex ? "ON" : "OFF");

  if (is_cnt()) {
    if (force || s.eco != last_published_.eco)
      publish_field(eco_state_topic(), s.eco ? "ON" : "OFF");
    if (force || s.econavi != last_published_.econavi)
      publish_field(econavi_state_topic(), s.econavi ? "ON" : "OFF");
    if (force || s.mild_dry != last_published_.mild_dry)
      publish_field(mild_dry_state_topic(), s.mild_dry ? "ON" : "OFF");
    if ((force || s.power_consumption != last_published_.power_consumption) && !std::isnan(s.power_consumption))
      publish_field(power_topic(), String(s.power_consumption, 0));
  }

  last_published_ = s;
}

void MqttBridge::on_log(uint8_t level, const char *msg) {
  const char *lvl;
  switch (level) {
    case panasonic::LOG_ERROR:   lvl = "E"; break;
    case panasonic::LOG_WARN:    lvl = "W"; break;
    case panasonic::LOG_INFO:    lvl = "I"; break;
    case panasonic::LOG_DEBUG:   lvl = "D"; break;
    default:                     lvl = "V"; break;
  }
  Serial.print('[');
  Serial.print(lvl);
  Serial.print("] ");
  Serial.println(msg);
}

void MqttBridge::publish_discovery() {
  const char *model = is_cnt()
      ? "CZ-TACG1 replacement (Arduino Nano 33 IoT)"
      : "DNSK-P11 replacement (Arduino Nano 33 IoT)";

  String avt = availability_topic();
  String dev = String("\"device\":{")
             + "\"identifiers\":[\"" + device_id_ + "\"],"
             + "\"name\":\"" + friendly_name_ + "\","
             + "\"manufacturer\":\"Panasonic\","
             + "\"model\":\"" + model + "\","
             + "\"sw_version\":\"" + panasonic::VERSION + "\"}";
  String avail = String("\"availability_topic\":\"") + avt + "\","
               + "\"payload_available\":\"online\","
               + "\"payload_not_available\":\"offline\"";

  const char *vswing_list = is_cnt() ? VSWING_LIST_CNT : VSWING_LIST_WLAN;
  const char *hswing_list = is_cnt() ? HSWING_LIST_CNT : HSWING_LIST_WLAN;

  // Climate
  {
    String cfg_topic = String("homeassistant/climate/") + device_id_ + "/config";
    String p = "{";
    p += "\"name\":\"" + friendly_name_ + "\",";
    p += "\"unique_id\":\"" + device_id_ + "\",";
    p += "\"mode_command_topic\":\"" + mode_cmd_topic() + "\",";
    p += "\"mode_state_topic\":\"" + mode_state_topic() + "\",";
    p += "\"modes\":"; p += MODE_LIST; p += ",";
    p += "\"temperature_command_topic\":\"" + temp_cmd_topic() + "\",";
    p += "\"temperature_state_topic\":\"" + temp_state_topic() + "\",";
    p += "\"current_temperature_topic\":\"" + curr_temp_topic() + "\",";
    p += "\"min_temp\":16,\"max_temp\":30,\"temp_step\":0.5,";
    p += "\"fan_mode_command_topic\":\"" + fan_cmd_topic() + "\",";
    p += "\"fan_mode_state_topic\":\"" + fan_state_topic() + "\",";
    p += "\"fan_modes\":"; p += FAN_LIST; p += ",";
    p += "\"preset_mode_command_topic\":\"" + preset_cmd_topic() + "\",";
    p += "\"preset_mode_state_topic\":\"" + preset_state_topic() + "\",";
    p += "\"preset_modes\":"; p += PRESET_LIST; p += ",";
    p += "\"swing_mode_command_topic\":\"" + swing_cmd_topic() + "\",";
    p += "\"swing_mode_state_topic\":\"" + swing_state_topic() + "\",";
    p += "\"swing_modes\":"; p += SWING_LIST; p += ",";
    p += "\"action_topic\":\"" + action_topic() + "\",";
    p += avail + ",";
    p += dev;
    p += "}";
    publish_field(cfg_topic, p);
  }

  // Outside temperature
  {
    String cfg_topic = String("homeassistant/sensor/") + device_id_ + "_outside/config";
    String p = "{";
    p += "\"name\":\"" + friendly_name_ + " Outside Temperature\",";
    p += "\"unique_id\":\"" + device_id_ + "_outside\",";
    p += "\"state_topic\":\"" + out_temp_topic() + "\",";
    p += "\"unit_of_measurement\":\"°C\",\"device_class\":\"temperature\",\"state_class\":\"measurement\",";
    p += avail + ","; p += dev; p += "}";
    publish_field(cfg_topic, p);
  }

  // nanoeX switch
  {
    String cfg_topic = String("homeassistant/switch/") + device_id_ + "_nanoex/config";
    String p = "{";
    p += "\"name\":\"" + friendly_name_ + " nanoeX\",";
    p += "\"unique_id\":\"" + device_id_ + "_nanoex\",";
    p += "\"command_topic\":\"" + nanoex_cmd_topic() + "\",";
    p += "\"state_topic\":\"" + nanoex_state_topic() + "\",";
    p += "\"payload_on\":\"ON\",\"payload_off\":\"OFF\",";
    p += avail + ","; p += dev; p += "}";
    publish_field(cfg_topic, p);
  }

  // V/H swing selects
  {
    String cfg_topic = String("homeassistant/select/") + device_id_ + "_vswing/config";
    String p = "{";
    p += "\"name\":\"" + friendly_name_ + " Vertical Swing\",";
    p += "\"unique_id\":\"" + device_id_ + "_vswing\",";
    p += "\"command_topic\":\"" + vswing_cmd_topic() + "\",";
    p += "\"state_topic\":\"" + vswing_state_topic() + "\",";
    p += "\"options\":"; p += vswing_list; p += ",";
    p += avail + ","; p += dev; p += "}";
    publish_field(cfg_topic, p);
  }
  {
    String cfg_topic = String("homeassistant/select/") + device_id_ + "_hswing/config";
    String p = "{";
    p += "\"name\":\"" + friendly_name_ + " Horizontal Swing\",";
    p += "\"unique_id\":\"" + device_id_ + "_hswing\",";
    p += "\"command_topic\":\"" + hswing_cmd_topic() + "\",";
    p += "\"state_topic\":\"" + hswing_state_topic() + "\",";
    p += "\"options\":"; p += hswing_list; p += ",";
    p += avail + ","; p += dev; p += "}";
    publish_field(cfg_topic, p);
  }

  // CNT-only entities
  if (is_cnt()) {
    // eco
    {
      String cfg_topic = String("homeassistant/switch/") + device_id_ + "_eco/config";
      String p = "{";
      p += "\"name\":\"" + friendly_name_ + " Eco\",";
      p += "\"unique_id\":\"" + device_id_ + "_eco\",";
      p += "\"command_topic\":\"" + eco_cmd_topic() + "\",";
      p += "\"state_topic\":\"" + eco_state_topic() + "\",";
      p += "\"payload_on\":\"ON\",\"payload_off\":\"OFF\",";
      p += avail + ","; p += dev; p += "}";
      publish_field(cfg_topic, p);
    }
    // econavi
    {
      String cfg_topic = String("homeassistant/switch/") + device_id_ + "_econavi/config";
      String p = "{";
      p += "\"name\":\"" + friendly_name_ + " Econavi\",";
      p += "\"unique_id\":\"" + device_id_ + "_econavi\",";
      p += "\"command_topic\":\"" + econavi_cmd_topic() + "\",";
      p += "\"state_topic\":\"" + econavi_state_topic() + "\",";
      p += "\"payload_on\":\"ON\",\"payload_off\":\"OFF\",";
      p += avail + ","; p += dev; p += "}";
      publish_field(cfg_topic, p);
    }
    // mild_dry
    {
      String cfg_topic = String("homeassistant/switch/") + device_id_ + "_mild_dry/config";
      String p = "{";
      p += "\"name\":\"" + friendly_name_ + " Mild Dry\",";
      p += "\"unique_id\":\"" + device_id_ + "_mild_dry\",";
      p += "\"command_topic\":\"" + mild_dry_cmd_topic() + "\",";
      p += "\"state_topic\":\"" + mild_dry_state_topic() + "\",";
      p += "\"payload_on\":\"ON\",\"payload_off\":\"OFF\",";
      p += avail + ","; p += dev; p += "}";
      publish_field(cfg_topic, p);
    }
    // power consumption
    {
      String cfg_topic = String("homeassistant/sensor/") + device_id_ + "_power/config";
      String p = "{";
      p += "\"name\":\"" + friendly_name_ + " Power Consumption\",";
      p += "\"unique_id\":\"" + device_id_ + "_power\",";
      p += "\"state_topic\":\"" + power_topic() + "\",";
      p += "\"unit_of_measurement\":\"W\",\"device_class\":\"power\",\"state_class\":\"measurement\",";
      p += avail + ","; p += dev; p += "}";
      publish_field(cfg_topic, p);
    }
  }
}
