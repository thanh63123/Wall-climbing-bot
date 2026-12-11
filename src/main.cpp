#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Bluepad32.h>
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "esp_coexist.h"

static void __attribute__((constructor)) disableBrownoutEarly() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
}

enum ControlMode : uint8_t {
  MODE_BLUETOOTH = 0,
  MODE_WIFI = 1
};

const char* WIFI_SSID     = "ThanhiPhone13";
const char* WIFI_PASSWORD = "okokokok";
const char* MQTT_BROKER   = "172.20.10.2";
const int   MQTT_PORT     = 1883;
const char* MQTT_CLIENT   = "esp32_robot";
const char* TOPIC_CMD     = "robot/cmd";
const char* TOPIC_STATUS  = "robot/status";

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

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);
Preferences  prefs;

ControllerPtr pads[BP32_MAX_GAMEPADS];
ControlMode currentMode = MODE_BLUETOOTH;
bool padActive = false;
bool escEnabled = false;
int escPct = ESC_DEFAULT_PCT;
int escCurrentUs = ESC_MIN_US;
int escTargetUs = ESC_MIN_US;
unsigned long lastEscRamp = 0;
bool escSavePending = false;
unsigned long escSaveAt = 0;
bool escBtnPrev = false;
bool escUpPrev = false;
bool escDownPrev = false;
unsigned long lastEscToggle = 0;
unsigned long lastEscStep = 0;
bool padLedSynced = false;
bool wifiWasConnected = false;
bool mqttWasConnected = false;
bool mqttFirstTry = true;
unsigned long lastMqttTry = 0;
unsigned long lastBtPollInWifi = 0;

volatile bool btnIsrTriggered = false;
bool btnHandled = false;
unsigned long btnLowSince = 0;

void IRAM_ATTR onModeBtnISR() {
  btnIsrTriggered = true;
}

void driveMotor(int ch, int inA, int inB, bool reversed, int speed) {
  if (reversed) speed = -speed;
  int mag = constrain(abs(speed), 0, 255);
  if      (speed > 0) { digitalWrite(inA, HIGH); digitalWrite(inB, LOW);  }
  else if (speed < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); }
  else                { digitalWrite(inA, LOW);  digitalWrite(inB, LOW);  }
  ledcWrite(ch, mag);
}

int applyMin(int v) {
  if (abs(v) < 15) return 0;
  int s = v > 0 ? 1 : -1;
  int m = constrain(abs(v), 1, 255);
  return s * map(m, 1, 255, MIN_PWM, 255);
}

void setTank(int left, int right) {
  left = applyMin(left);
  right = applyMin(right);
  driveMotor(CH_FL, FRONT_LEFT_IN1, FRONT_LEFT_IN2, REVERSE_FRONT_LEFT, left);
  driveMotor(CH_RL, REAR_LEFT_IN1, REAR_LEFT_IN2, REVERSE_REAR_LEFT, left);
  driveMotor(CH_FR, FRONT_RIGHT_IN3, FRONT_RIGHT_IN4, REVERSE_FRONT_RIGHT, right);
  driveMotor(CH_RR, REAR_RIGHT_IN3, REAR_RIGHT_IN4, REVERSE_REAR_RIGHT, right);
}

void arcade(int y, int x) {
  y = constrain(y, -255, 255);
  x = constrain(x, -255, 255);
  if (y == 0) {
    setTank(x, -x);
    return;
  }
  if (x == 0) {
    setTank(y, y);
    return;
  }
  float rawMag = hypotf((float)x, (float)y);
  int mag = constrain((int)roundf(rawMag), 0, 255);
  float steer = fabsf((float)x) / rawMag;
  float factor = 1.0f - steer * TURN_SHARPNESS;
  if (factor < 0.0f) factor = 0.0f;
  int outer = (y > 0) ? mag : -mag;
  int inner = (int)roundf(outer * factor);
  if (x > 0) setTank(outer, inner);
  else setTank(inner, outer);
}

void stopAll() { setTank(0, 0); }

int escPctToUs(int pct) {
  pct = constrain(pct, 0, 100);
  return map(pct, 0, 100, ESC_MIN_US, ESC_MAX_US);
}

void writeEscUs(int us) {
  us = constrain(us, ESC_MIN_US, ESC_MAX_US);
  uint32_t duty = ((uint32_t)us * 65536UL) / 20000UL;
  ledcWrite(CH_ESC, duty);
}

void syncGamepadLed(ControllerPtr p) {
  if (!p || !p->isConnected()) return;
  if (!escEnabled) {
    p->setColorLED(0, 40, 255);
    return;
  }
  if (escPct <= 60)      p->setColorLED(0, 255, 0);
  else if (escPct <= 70) p->setColorLED(255, 170, 0);
  else if (escPct <= 80) p->setColorLED(255, 40, 0);
  else if (escPct <= 90) p->setColorLED(220, 0, 255);
  else                   p->setColorLED(255, 0, 0);
}

void syncAllGamepadLeds() {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (pads[i] && pads[i]->isConnected()) syncGamepadLed(pads[i]);
  }
}

void publishEscStatus() {
  if (!mqtt.connected()) return;
  char buf[32];
  int outUs = escEnabled ? escTargetUs : ESC_MIN_US;
  snprintf(buf, sizeof(buf), "ESC:%s:%d:%d", escEnabled ? "ON" : "OFF", escPct, outUs);
  mqtt.publish(TOPIC_STATUS, buf);
}

void scheduleEscSave() {
  escSavePending = true;
  escSaveAt = millis() + ESC_SAVE_DELAY_MS;
}

void setEscLevel(int pct, bool save) {
  pct = constrain(pct, ESC_MIN_PCT, 100);
  escPct = pct;
  if (escEnabled) {
    escTargetUs = escPctToUs(escPct);
  }
  if (save) scheduleEscSave();
  Serial.printf("[ESC] LEVEL -> %d%% (%d us) [%s]\n", escPct, escPctToUs(escPct), escEnabled ? "ON" : "OFF");
  syncAllGamepadLeds();
  publishEscStatus();
}

void setEsc(bool on) {
  escEnabled = on;
  if (on) {
    escTargetUs = escPctToUs(escPct);
    Serial.printf("[ESC] ON -> %d%% (%d us)\n", escPct, escTargetUs);
  } else {
    escTargetUs = ESC_MIN_US;
    escCurrentUs = ESC_MIN_US;
    writeEscUs(ESC_MIN_US);
    Serial.printf("[ESC] OFF (saved %d%%)\n", escPct);
  }
  syncAllGamepadLeds();
  publishEscStatus();
}

void toggleEsc() {
  setEsc(!escEnabled);
}

void updateEsc() {
  unsigned long now = millis();
  if (escSavePending && (long)(now - escSaveAt) >= 0) {
    escSavePending = false;
    prefs.putInt("escPct", escPct);
    Serial.printf("[ESC] Saved to Flash: %d%%\n", escPct);
  }
  if (escCurrentUs == escTargetUs) return;
  if (now - lastEscRamp < ESC_RAMP_INTERVAL_MS) return;
  lastEscRamp = now;
  if (escCurrentUs < escTargetUs) {
    escCurrentUs = min(escCurrentUs + ESC_RAMP_STEP_US, escTargetUs);
  } else {
    escCurrentUs = max(escCurrentUs - ESC_RAMP_STEP_US, escTargetUs);
  }
  writeEscUs(escCurrentUs);
}

void moveForward(int spd)  { setTank(spd, spd); }
void moveBackward(int spd) { setTank(-spd, -spd); }
void turnLeft(int spd)     { setTank(-spd, spd); }
void turnRight(int spd)    { setTank(spd, -spd); }

void onMessage(char* topic, byte* payload, unsigned int len) {
  if (currentMode != MODE_WIFI) return;

  String msg;
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
  msg.toUpperCase();
  Serial.printf("[MQTT] %s -> %s\n", topic, msg.c_str());

  if (msg.startsWith("ESC:")) {
    String arg = msg.substring(4);
    if (arg == "ON") setEsc(true);
    else if (arg == "OFF") setEsc(false);
    else if (arg == "TOGGLE") toggleEsc();
    else if (arg == "STATUS") publishEscStatus();
    else if (arg.startsWith("SET:")) {
      int pct = arg.substring(4).toInt();
      setEscLevel(pct, true);
    } else {
      int pct = arg.toInt();
      if (pct <= 0) setEsc(false);
      else {
        escPct = constrain(pct, ESC_MIN_PCT, 100);
        scheduleEscSave();
        setEsc(true);
      }
    }
    return;
  }

  if (msg.startsWith("DRIVE:")) {
    String args = msg.substring(6);
    int comma = args.indexOf(',');
    int y = args.toInt();
    int x = (comma != -1) ? args.substring(comma + 1).toInt() : 0;
    arcade(y, x);
    mqtt.publish(TOPIC_STATUS, msg.c_str());
    return;
  }

  int spd = 255;
  int colon = msg.indexOf(':');
  if (colon != -1) {
    spd = constrain(msg.substring(colon + 1).toInt(), 0, 255);
    msg = msg.substring(0, colon);
  }

  if      (msg == "FORWARD")        moveForward(spd);
  else if (msg == "BACKWARD")       moveBackward(spd);
  else if (msg == "LEFT")           turnLeft(spd);
  else if (msg == "RIGHT")          turnRight(spd);
  else if (msg == "FORWARD_LEFT")   arcade(spd, -spd);
  else if (msg == "FORWARD_RIGHT")  arcade(spd, spd);
  else if (msg == "BACKWARD_LEFT")  arcade(-spd, -spd);
  else if (msg == "BACKWARD_RIGHT") arcade(-spd, spd);
  else                              stopAll();

  mqtt.publish(TOPIC_STATUS, msg.c_str());
}

void onConnectedController(ControllerPtr ctl) {
  if (currentMode != MODE_BLUETOOTH) {
    ctl->disconnect();
    return;
  }
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (pads[i] == nullptr) {
      Serial.printf("Gamepad connected: %s\n", ctl->getModelName().c_str());
      pads[i] = ctl;
      padLedSynced = false;
      return;
    }
  }
}

void onDisconnectedController(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (pads[i] == ctl) {
      Serial.println("Gamepad disconnected");
      pads[i] = nullptr;
      escBtnPrev = false;
      escUpPrev = false;
      escDownPrev = false;
      padLedSynced = false;
      if (padActive) {
        stopAll();
        padActive = false;
      }
      if (escEnabled) setEsc(false);
      return;
    }
  }
}

int shape(int v) {
  if (abs(v) < 40) return 0;
  return constrain(v * 255 / 512, -255, 255);
}

void processGamepad(ControllerPtr p) {
  if (!padLedSynced) {
    padLedSynced = true;
    syncGamepadLed(p);
  }

  unsigned long now = millis();
  bool oPressed = p->b();
  if (oPressed && !escBtnPrev && (now - lastEscToggle >= 200)) {
    lastEscToggle = now;
    toggleEsc();
    if (escEnabled) p->playDualRumble(0, 120, 180, 80);
    else            p->playDualRumble(0, 60, 100, 0);
  }
  escBtnPrev = oPressed;

  bool r1Pressed = p->r1();
  if (r1Pressed && !escUpPrev && (now - lastEscStep >= 150)) {
    lastEscStep = now;
    int nextPct = ((escPct / ESC_STEP_PCT) + 1) * ESC_STEP_PCT;
    if (nextPct < ESC_DS4_MIN_PCT) nextPct = ESC_DS4_MIN_PCT;
    if (nextPct > 100) nextPct = 100;
    if (nextPct != escPct) {
      setEscLevel(nextPct, true);
      p->playDualRumble(0, 80, 160, 0);
    } else {
      p->playDualRumble(0, 220, 0, 220);
    }
  }
  escUpPrev = r1Pressed;

  bool l1Pressed = p->l1();
  if (l1Pressed && !escDownPrev && (now - lastEscStep >= 150)) {
    lastEscStep = now;
    int nextPct = (escPct % ESC_STEP_PCT == 0) ? (escPct - ESC_STEP_PCT) : ((escPct / ESC_STEP_PCT) * ESC_STEP_PCT);
    if (nextPct < ESC_DS4_MIN_PCT) nextPct = ESC_DS4_MIN_PCT;
    if (nextPct != escPct) {
      setEscLevel(nextPct, true);
      p->playDualRumble(0, 80, 160, 0);
    } else {
      p->playDualRumble(0, 220, 0, 220);
    }
  }
  escDownPrev = l1Pressed;

  if (p->a()) {
    stopAll();
    padActive = false;
    return;
  }

  int y = shape(-p->axisY());
  int x = shape(p->axisX());
  int rx = shape(p->axisRX());
  if (abs(rx) > abs(x)) x = rx;

  uint8_t d = p->dpad();
  if (d & 0x01) y = 255;
  if (d & 0x02) y = -255;
  if (d & 0x04) x = 255;
  if (d & 0x08) x = -255;

  if (x != 0 || y != 0) {
    arcade(y, x);
    padActive = true;
  } else if (padActive) {
    stopAll();
    padActive = false;
  }
}

void enterBluetoothMode(bool save) {
  currentMode = MODE_BLUETOOTH;
  stopAll();
  setEsc(false);
  escBtnPrev = false;
  escUpPrev = false;
  escDownPrev = false;
  padLedSynced = false;
  padActive = false;
  wifiWasConnected = false;
  mqttWasConnected = false;

  if (mqtt.connected()) {
    mqtt.publish(TOPIC_STATUS, "MODE_BT");
    mqtt.disconnect();
  }

  if (WiFi.getMode() != WIFI_MODE_NULL) {
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(true, false);
    WiFi.mode(WIFI_OFF);
  }

  esp_coex_preference_set(ESP_COEX_PREFER_BT);
  BP32.enableNewBluetoothConnections(true);
  digitalWrite(STATUS_LED_PIN, HIGH);

  if (save) prefs.putUChar("mode", MODE_BLUETOOTH);
  Serial.println("\n=== Mode: BLUETOOTH (Wi-Fi OFF) ===");
}

void enterWifiMode(bool save) {
  currentMode = MODE_WIFI;
  stopAll();
  setEsc(false);
  escBtnPrev = false;
  escUpPrev = false;
  escDownPrev = false;
  padLedSynced = false;
  padActive = false;

  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (pads[i] != nullptr) {
      if (pads[i]->isConnected()) pads[i]->disconnect();
      pads[i] = nullptr;
    }
  }

  BP32.enableNewBluetoothConnections(false);
  esp_coex_preference_set(ESP_COEX_PREFER_WIFI);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(WIFI_PS_MIN_MODEM);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  wifiWasConnected = false;
  mqttWasConnected = false;
  mqttFirstTry = true;
  lastMqttTry = 0;
  digitalWrite(STATUS_LED_PIN, LOW);

  if (save) prefs.putUChar("mode", MODE_WIFI);
  Serial.println("\n=== Mode: WIFI + MQTT (Bluetooth OFF) ===");
  Serial.printf("Connecting to %s...\n", WIFI_SSID);
}

void toggleMode() {
  if (currentMode == MODE_BLUETOOTH) enterWifiMode(true);
  else enterBluetoothMode(true);
}

bool pollModeButton() {
  if (btnIsrTriggered) {
    btnIsrTriggered = false;
    btnHandled = true;
    return true;
  }
  if (digitalRead(MODE_BTN_PIN) == LOW) {
    if (btnLowSince == 0) btnLowSince = millis();
    if (!btnHandled && millis() - btnLowSince >= 60) {
      btnHandled = true;
      return true;
    }
  } else {
    btnLowSince = 0;
    btnHandled = false;
  }
  return false;
}

void maintainWifiAndMqtt() {
  bool wifiNow = (WiFi.status() == WL_CONNECTED);
  if (wifiNow && !wifiWasConnected) {
    wifiWasConnected = true;
    mqttFirstTry = true;
    Serial.printf("WiFi connected, IP: %s\n", WiFi.localIP().toString().c_str());
  } else if (!wifiNow && wifiWasConnected) {
    wifiWasConnected = false;
    mqttWasConnected = false;
    stopAll();
    if (escEnabled) setEsc(false);
    Serial.println("WiFi disconnected");
  }

  if (!wifiNow) return;

  if (mqtt.connected()) {
    mqtt.loop();
    return;
  }

  if (mqttWasConnected) {
    mqttWasConnected = false;
    stopAll();
    if (escEnabled) setEsc(false);
    Serial.println("MQTT disconnected");
  }

  unsigned long now = millis();
  if (!mqttFirstTry && now - lastMqttTry < 3000) return;
  mqttFirstTry = false;
  lastMqttTry = now;

  Serial.print("MQTT connecting...");
  if (!btnHandled) {
    btnIsrTriggered = false;
    attachInterrupt(digitalPinToInterrupt(MODE_BTN_PIN), onModeBtnISR, FALLING);
  }
  bool ok = mqtt.connect(MQTT_CLIENT);
  detachInterrupt(digitalPinToInterrupt(MODE_BTN_PIN));

  if (ok) {
    mqttWasConnected = true;
    Serial.println("OK");
    mqtt.subscribe(TOPIC_CMD);
    mqtt.publish(TOPIC_STATUS, "READY");
    publishEscStatus();
  } else {
    Serial.printf(" failed (rc=%d)\n", mqtt.state());
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  ledcSetup(CH_ESC, ESC_FREQ, ESC_RES);
  ledcAttachPin(ESC_PIN, CH_ESC);
  writeEscUs(ESC_MIN_US);

  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Robot Boot ===");

  pinMode(MODE_BTN_PIN, INPUT_PULLUP);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  int dirPins[] = {FRONT_LEFT_IN1, FRONT_LEFT_IN2, FRONT_RIGHT_IN3, FRONT_RIGHT_IN4,
                   REAR_LEFT_IN1,   REAR_LEFT_IN2,   REAR_RIGHT_IN3,   REAR_RIGHT_IN4};
  for (int p : dirPins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  ledcSetup(CH_FL, PWM_FREQ, PWM_RES); ledcAttachPin(FRONT_LEFT_EN, CH_FL);
  ledcSetup(CH_FR, PWM_FREQ, PWM_RES); ledcAttachPin(FRONT_RIGHT_EN, CH_FR);
  ledcSetup(CH_RL, PWM_FREQ, PWM_RES); ledcAttachPin(REAR_LEFT_EN, CH_RL);
  ledcSetup(CH_RR, PWM_FREQ, PWM_RES); ledcAttachPin(REAR_RIGHT_EN, CH_RR);
  Serial.println("LEDC OK");

  stopAll();

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);
  Serial.printf("Bluepad32 firmware: %s\n", BP32.firmwareVersion());

  wifiClient.setTimeout(1);
  mqtt.setSocketTimeout(2);
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMessage);

  prefs.begin("robot", false);
  escPct = constrain(prefs.getInt("escPct", ESC_DEFAULT_PCT), ESC_MIN_PCT, 100);
  Serial.printf("[ESC] Loaded saved level: %d%% (%d us)\n", escPct, escPctToUs(escPct));
  uint8_t saved = prefs.getUChar("mode", MODE_BLUETOOTH);
  if (saved == MODE_WIFI) enterWifiMode(false);
  else enterBluetoothMode(false);

  Serial.println("Press BOOT button (GPIO 0) to toggle Bluetooth / Wi-Fi mode");
}

void loop() {
  updateEsc();

  if (pollModeButton()) {
    toggleMode();
  }

  if (currentMode == MODE_BLUETOOTH) {
    if (BP32.update()) {
      for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        ControllerPtr p = pads[i];
        if (p && p->isConnected() && p->hasData() && p->isGamepad()) processGamepad(p);
      }
    }
  } else {
    maintainWifiAndMqtt();
    unsigned long now = millis();
    if (now - lastBtPollInWifi >= 500) {
      lastBtPollInWifi = now;
      BP32.update();
    }
  }

  delay(1);
}
