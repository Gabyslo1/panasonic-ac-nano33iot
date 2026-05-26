// PanasonicAC_Nano33IoT.ino
//
// Panasonic AC controller for Arduino Nano 33 IoT.
// Supports DNSK-P11 (CN-WLAN) and CZ-TACG1 (CN-CNT) protocols, selected in config.h.
// Bridges to Home Assistant via MQTT with auto-discovery.
//
// Required libraries (install via Library Manager):
//   - WiFiNINA
//   - ArduinoMqttClient
//
// Wiring (see README.md):
//   D0 (RX1)  <- AC TX, via 5V<->3.3V bidirectional level shifter
//   D1 (TX1)  -> AC RX, via level shifter
//   3V3       -> level-shifter LV
//   VIN/5V    -> level-shifter HV (or use AC's 5V supply)
//   GND       -> common
//
// SAFETY: Nano 33 IoT GPIOs are 3.3V and NOT 5V-tolerant. The level shifter
// is mandatory. Disconnect AC mains before opening the unit.

#include <WiFiNINA.h>
#include <ArduinoMqttClient.h>

#include "config.h"
#include "secrets.h"

#ifdef USE_PROTOCOL_WLAN
  #include "PanasonicWLAN.h"
  using DriverImpl = PanasonicWLAN::Driver;
#elif defined(USE_PROTOCOL_CNT)
  #include "PanasonicCNT.h"
  using DriverImpl = PanasonicCNT::Driver;
#endif

#include "MqttBridge.h"

WiFiClient   wifiClient;
MqttClient   mqtt(wifiClient);
DriverImpl   driver(Serial1, nullptr);  // listener wired up in setup()
MqttBridge   bridge(mqtt, driver, DEVICE_ID, FRIENDLY_NAME);

static uint32_t last_wifi_attempt = 0;
static uint32_t last_mqtt_attempt = 0;
static const uint32_t WIFI_RETRY_MS = 10000;
static const uint32_t MQTT_RETRY_MS = 5000;

static void connect_wifi();
static void connect_mqtt();
static void handle_mqtt_message(int messageSize);

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}

  Serial.println();
  Serial.print("Panasonic AC driver v");
  Serial.print(panasonic::VERSION);
  Serial.print(" - ");
#ifdef USE_PROTOCOL_WLAN
  Serial.println("DNSK-P11 (CN-WLAN)");
#else
  Serial.println("CZ-TACG1 (CN-CNT)");
#endif

  Serial1.begin(9600, SERIAL_8E1);

  driver.set_listener(&bridge);
  driver.set_current_temperature_offset(CURRENT_TEMPERATURE_OFFSET);
  driver.set_outside_temperature_offset(OUTSIDE_TEMPERATURE_OFFSET);
  driver.setup();

  connect_wifi();

  mqtt.setId(DEVICE_ID);
#ifdef MQTT_USERNAME
  mqtt.setUsernamePassword(MQTT_USERNAME, MQTT_PASSWORD);
#endif
  mqtt.setKeepAliveInterval(30 * 1000);
  bridge.configure_lwt();
  mqtt.onMessage(handle_mqtt_message);

  connect_mqtt();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - last_wifi_attempt > WIFI_RETRY_MS) connect_wifi();
  }
  if (WiFi.status() == WL_CONNECTED && !mqtt.connected()) {
    if (millis() - last_mqtt_attempt > MQTT_RETRY_MS) connect_mqtt();
  }
  if (mqtt.connected()) mqtt.poll();

  driver.loop();
}

static void connect_wifi() {
  last_wifi_attempt = millis();
  Serial.print("[wifi] Connecting to ");
  Serial.println(WIFI_SSID);

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[wifi] OK  IP=");
    Serial.print(WiFi.localIP());
    Serial.print("  RSSI=");
    Serial.println(WiFi.RSSI());
  } else {
    Serial.println("[wifi] failed, will retry");
  }
}

static void connect_mqtt() {
  last_mqtt_attempt = millis();
  Serial.print("[mqtt] Connecting to ");
  Serial.print(MQTT_HOST);
  Serial.print(':');
  Serial.println(MQTT_PORT);

  if (!mqtt.connect(MQTT_HOST, MQTT_PORT)) {
    Serial.print("[mqtt] connect failed, code=");
    Serial.println(mqtt.connectError());
    return;
  }
  Serial.println("[mqtt] connected");
  bridge.on_connected();
}

static void handle_mqtt_message(int messageSize) {
  String topic = mqtt.messageTopic();
  String payload;
  payload.reserve(messageSize);
  while (mqtt.available()) payload += (char) mqtt.read();

  Serial.print("[mqtt] ");
  Serial.print(topic);
  Serial.print(" = ");
  Serial.println(payload);

  bridge.on_message(topic, payload);
}
