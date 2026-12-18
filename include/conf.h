#ifndef CONF_H
#define CONF_H

#include <stdint.h>
#include "connect.h"

#ifndef DISABLE_BROWNOUT
#define DISABLE_BROWNOUT 0
#endif

enum ControlMode : uint8_t {
  MODE_BLUETOOTH = 0,
  MODE_WIFI = 1
};

const int   MQTT_PORT     = 1883;
const char* const MQTT_CLIENT   = "esp32_robot";
const char* const TOPIC_CMD     = "robot/cmd";
const char* const TOPIC_STATUS  = "robot/status";
const char* const TOPIC_ONLINE  = "robot/online";

const uint16_t MQTT_KEEPALIVE_SEC = 5;
const unsigned long DRIVE_WATCHDOG_MS = 700;
const unsigned long MODE_BTN_DEBOUNCE_US = 50000UL;
const unsigned long MODE_SWITCH_COOLDOWN_MS = 500;
const uint32_t WDT_TIMEOUT_SEC = 5;

const int MODE_BTN_PIN   = 0;
const int STATUS_LED_PIN = 2;

const int FRONT_LEFT_EN = 13, FRONT_LEFT_IN1 = 27, FRONT_LEFT_IN2 = 14;
const int FRONT_RIGHT_IN3 = 25, FRONT_RIGHT_IN4 = 26, FRONT_RIGHT_EN = 33;
const int REAR_LEFT_EN   = 32, REAR_LEFT_IN1   = 18, REAR_LEFT_IN2   = 19;
const int REAR_RIGHT_IN3   = 21, REAR_RIGHT_IN4   = 22, REAR_RIGHT_EN   = 23;
const int ESC_PIN          = 4;

const bool REVERSE_FRONT_LEFT = true;
const bool REVERSE_REAR_LEFT = true;
const bool REVERSE_FRONT_RIGHT = false;
const bool REVERSE_REAR_RIGHT = false;

const int PWM_FREQ = 1000;
const int PWM_RES  = 8;
const int CH_FL = 0, CH_FR = 1, CH_RL = 2, CH_RR = 3;
const int CH_ESC = 4;
const int ESC_FREQ = 50;
const int ESC_RES  = 16;
const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;
const int ESC_MIN_PCT = 50;
const int ESC_DS4_MIN_PCT = 60;
const int ESC_DEFAULT_PCT = 60;
const int ESC_STEP_PCT = 10;
const int ESC_RAMP_STEP_US = 20;
const unsigned long ESC_RAMP_INTERVAL_MS = 20;
const unsigned long ESC_SAVE_DELAY_MS = 800;
const int MIN_PWM = 70;
const float TURN_SHARPNESS = 1.25f;

#endif
