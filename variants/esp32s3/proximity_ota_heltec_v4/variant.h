#pragma once

#include "../heltec_v4/variant.h"

#undef HAS_TRAFFIC_MANAGEMENT
#define HAS_TRAFFIC_MANAGEMENT 0

#undef GPS_L76K
#undef PIN_GPS_RESET
#undef PIN_GPS_EN
#undef PIN_GPS_STANDBY
#undef PIN_GPS_PPS
#undef GPS_TX_PIN
#undef GPS_RX_PIN
#undef GPS_THREAD_INTERVAL

#define LED_POWER 35
#define PROXIMITY_OTA_ENABLED 1
#define PROXIMITY_OTA_FWSTORE_LABEL "fwstore"
