// config.h - compile-time configuration.
//
// Edit ONE of the protocol defines below and the identity strings to match
// your unit. The Arduino IDE recompiles when you change this file.

#pragma once

// ---- Pick exactly ONE protocol ----
// CN-WLAN  -> DNSK-P11 connector (newer units, handshake-based)
// CN-CNT   -> CZ-TACG1 connector (polling-based, supports eco/econavi/mild_dry/power)
#define USE_PROTOCOL_WLAN
// #define USE_PROTOCOL_CNT

#if defined(USE_PROTOCOL_WLAN) && defined(USE_PROTOCOL_CNT)
#error "Pick exactly ONE of USE_PROTOCOL_WLAN / USE_PROTOCOL_CNT in config.h"
#endif
#if !defined(USE_PROTOCOL_WLAN) && !defined(USE_PROTOCOL_CNT)
#error "Pick one of USE_PROTOCOL_WLAN / USE_PROTOCOL_CNT in config.h"
#endif

// ---- Identity ----
// Used as the MQTT topic prefix, HA unique_id, and MQTT client ID.
// Must be unique per unit if you flash multiple Nano boards.
#define DEVICE_ID      "panasonic_ac_living"
#define FRIENDLY_NAME  "Panasonic AC Living Room"

// ---- Optional sensor offsets (matches upstream's current/outside_temperature_offset) ----
// If the AC's internal sensors read systematically high/low, offset them here.
#define CURRENT_TEMPERATURE_OFFSET  0   // -15..+15
#define OUTSIDE_TEMPERATURE_OFFSET  0   // -15..+15
