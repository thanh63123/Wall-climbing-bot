#include "control.h"
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Bluepad32.h>
#include <Preferences.h>
#include <math.h>
#include "esp_coexist.h"
#include "esp_task_wdt.h"
#include "conf.h"
#include "actuators.h"

struct PadState {
  bool escBtnPrev = false;
  bool escUpPrev = false;
  bool escDownPrev = false;
  bool ledSynced = false;
};

static WiFiClient   wifiClient;
static PubSubClient mqtt(wifiClient);
static Preferences  prefs;

static ControllerPtr pads[BP32_MAX_GAMEPADS];
static PadState padStates[BP32_MAX_GAMEPADS];
static int activeDriveSlot = -1;
static ControlMode currentMode = MODE_BLUETOOTH;
static unsigned long lastEscToggle = 0;
static unsigned long lastEscStep = 0;
static bool wifiWasConnected = false;
static bool mqttWasConnected = false;
static bool mqttFirstTry = true;
static unsigned long lastMqttTry = 0;
static unsigned long lastBtPollInWifi = 0;

static bool wifiDriving = false;
static unsigned long lastDriveCmdMs = 0;
static String lastPublishedDrive;

static volatile bool btnIsrTriggered = false;
static volatile uint32_t btnIsrFallUs = 0;
static volatile bool btnIsrLow = false;
static bool btnHandled = false;
static unsigned long btnLowSince = 0;
static unsigned long lastModeSwitchMs = 0;

static void IRAM_ATTR onModeBtnISR() {
  uint32_t nowUs = (uint32_t)micros();
  if (digitalRead(MODE_BTN_PIN) == LOW) {
    if (!btnIsrLow) {
      btnIsrLow = true;
      btnIsrFallUs = nowUs;
    }
  } else {
    if (btnIsrLow) {
      btnIsrLow = false;
      if ((uint32_t)(nowUs - btnIsrFallUs) >= MODE_BTN_DEBOUNCE_US) {
        btnIsrTriggered = true;
      }
    }
  }
}

static bool pollModeButton() {
  unsigned long now = millis();
  if (btnIsrTriggered) {
    btnIsrTriggered = false;
    if (now - lastModeSwitchMs >= MODE_SWITCH_COOLDOWN_MS) {
      btnHandled = true;
      lastModeSwitchMs = now;
      return true;
    }
    return false;
  }
  if (digitalRead(MODE_BTN_PIN) == LOW) {
    if (btnLowSince == 0) btnLowSince = now;
    if (!btnHandled && (now - btnLowSince >= 60) && (now - lastModeSwitchMs >= MODE_SWITCH_COOLDOWN_MS)) {
      btnHandled = true;
      lastModeSwitchMs = now;
      return true;
    }
  } else {
    btnLowSince = 0;
    btnHandled = false;
  }
  return false;
}

static void resetAllPadStates() {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    padStates[i] = PadState{};
  }
  activeDriveSlot = -1;
}

static int countConnectedPads() {
  int count = 0;
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (pads[i] != nullptr && pads[i]->isConnected()) count++;
  }
  return count;
}

static bool parseStrictInt(const String& raw, int& out) {
  String s = raw;
  s.trim();
  if (s.length() == 0) return false;
  unsigned int start = 0;
  if (s[0] == '-' || s[0] == '+') {
    if (s.length() == 1) return false;
    start = 1;
  }
  if (s.length() - start > 9) return false;
  for (unsigned int i = start; i < s.length(); i++) {
    if (!isDigit(s[i])) return false;
  }
  out = (int)s.toInt();
  return true;
}

static void syncGamepadLed(ControllerPtr p) {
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

static void onConnectedController(ControllerPtr ctl) {
  if (currentMode != MODE_BLUETOOTH) {
    ctl->disconnect();
    return;
  }
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (pads[i] == nullptr) {
      Serial.printf("Gamepad connected [slot %d]: %s\n", i, ctl->getModelName().c_str());
      pads[i] = ctl;
      padStates[i] = PadState{};
      return;
    }
  }
  ctl->disconnect();
}

static void onDisconnectedController(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (pads[i] == ctl) {
      Serial.printf("Gamepad disconnected [slot %d]\n", i);
      pads[i] = nullptr;
      padStates[i] = PadState{};
      if (activeDriveSlot == i) {
        stopAll();
        activeDriveSlot = -1;
      }
      if (countConnectedPads() == 0) {
        if (activeDriveSlot != -1) {
          stopAll();
          activeDriveSlot = -1;
        }
        if (escEnabled) setEsc(false);
      }
      return;
    }
  }
}

static int shape(int v) {
  if (abs(v) < 40) return 0;
  return constrain(v * 255 / 512, -255, 255);
}

static void processGamepad(int idx, ControllerPtr p, bool brakeActive) {
  PadState& st = padStates[idx];
  if (!st.ledSynced) {
    st.ledSynced = true;
    syncGamepadLed(p);
  }

  unsigned long now = millis();
  bool oPressed = p->b();
  if (oPressed && !st.escBtnPrev && (now - lastEscToggle >= 200)) {
    lastEscToggle = now;
    toggleEsc();
    if (escEnabled) p->playDualRumble(0, 120, 180, 80);
    else            p->playDualRumble(0, 60, 100, 0);
  }
  st.escBtnPrev = oPressed;

  bool r1Pressed = p->r1();
  if (r1Pressed && !st.escUpPrev && (now - lastEscStep >= 150)) {
    lastEscStep = now;
    int nextPct = ((escPct / ESC_STEP_PCT) + 1) * ESC_STEP_PCT;
    if (nextPct < ESC_DS4_MIN_PCT) nextPct = ESC_DS4_MIN_PCT;
    if (nextPct > 100) nextPct = 100;
    if (nextPct > escPct) {
      setEscLevel(nextPct, true);
      p->playDualRumble(0, 80, 160, 0);
    } else {
      p->playDualRumble(0, 220, 0, 220);
    }
  }
  st.escUpPrev = r1Pressed;

  bool l1Pressed = p->l1();
  if (l1Pressed && !st.escDownPrev && (now - lastEscStep >= 150)) {
    lastEscStep = now;
    if (escPct <= ESC_DS4_MIN_PCT) {
      p->playDualRumble(0, 220, 0, 220);
    } else {
      int nextPct = (escPct % ESC_STEP_PCT == 0) ? (escPct - ESC_STEP_PCT) : ((escPct / ESC_STEP_PCT) * ESC_STEP_PCT);
      if (nextPct < ESC_DS4_MIN_PCT) nextPct = ESC_DS4_MIN_PCT;
      if (nextPct < escPct) {
        setEscLevel(nextPct, true);
        p->playDualRumble(0, 80, 160, 0);
      } else {
        p->playDualRumble(0, 220, 0, 220);
      }
    }
  }
  st.escDownPrev = l1Pressed;

  if (brakeActive || p->a()) {
    stopAll();
    activeDriveSlot = -1;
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
    if (activeDriveSlot == -1 || activeDriveSlot == idx) {
      activeDriveSlot = idx;
      arcade(y, x);
    }
  } else if (activeDriveSlot == idx) {
    stopAll();
    activeDriveSlot = -1;
  }
}

static void gamepadInit() {
  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);
  Serial.printf("Bluepad32 firmware: %s\n", BP32.firmwareVersion());
}

static void onMessage(char* topic, byte* payload, unsigned int len) {
  if (currentMode != MODE_WIFI) return;

  String msg;
  msg.reserve(len);
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
  msg.trim();
  msg.toUpperCase();
  if (msg.length() == 0) return;
  Serial.printf("[MQTT] %s -> %s\n", topic, msg.c_str());

  if (msg.startsWith("ESC:")) {
    String arg = msg.substring(4);
    arg.trim();
    if (arg == "ON") setEsc(true);
    else if (arg == "OFF") setEsc(false);
    else if (arg == "TOGGLE") toggleEsc();
    else if (arg == "STATUS") publishEscStatus();
    else if (arg.startsWith("SET:")) {
      int pct = 0;
      if (parseStrictInt(arg.substring(4), pct) && pct > 0) {
        setEscLevel(pct, true);
      } else {
        Serial.printf("[ESC] Ignored invalid SET payload: %s\n", msg.c_str());
      }
    } else {
      int pct = 0;
      if (!parseStrictInt(arg, pct)) {
        Serial.printf("[ESC] Ignored invalid payload: %s\n", msg.c_str());
        return;
      }
      if (pct == 0) {
        setEsc(false);
      } else if (pct > 0) {
        escPct = constrain(pct, ESC_MIN_PCT, 100);
        scheduleEscSave();
        setEsc(true);
      } else {
        Serial.printf("[ESC] Ignored negative payload: %s\n", msg.c_str());
      }
    }
    return;
  }

  if (msg.startsWith("DRIVE:")) {
    String args = msg.substring(6);
    int comma = args.indexOf(',');
    int y = 0;
    int x = 0;
    bool validY = (comma != -1) ? parseStrictInt(args.substring(0, comma), y) : parseStrictInt(args, y);
    bool validX = (comma != -1) ? parseStrictInt(args.substring(comma + 1), x) : true;
    if (!validY || !validX) {
      Serial.printf("[MQTT] Ignored invalid DRIVE payload: %s\n", msg.c_str());
      return;
    }
    y = constrain(y, -255, 255);
    x = constrain(x, -255, 255);
    if (y == 0 && x == 0) {
      stopAll();
      wifiDriving = false;
      lastPublishedDrive = "STOP";
      mqtt.publish(TOPIC_STATUS, "STOP");
    } else {
      arcade(y, x);
      wifiDriving = true;
      lastDriveCmdMs = millis();
      String norm = "DRIVE:" + String(y) + "," + String(x);
      if (lastPublishedDrive != norm) {
        lastPublishedDrive = norm;
        mqtt.publish(TOPIC_STATUS, norm.c_str());
      }
    }
    return;
  }

  int spd = 255;
  String cmd = msg;
  int colon = msg.indexOf(':');
  if (colon != -1) {
    int parsedSpd = 0;
    if (!parseStrictInt(msg.substring(colon + 1), parsedSpd)) {
      Serial.printf("[MQTT] Ignored invalid speed payload: %s\n", msg.c_str());
      return;
    }
    spd = constrain(parsedSpd, 0, 255);
    cmd = msg.substring(0, colon);
    cmd.trim();
  }

  int diag = (int)roundf((float)spd * 0.70710678f);
  bool isMove = true;
  if      (cmd == "FORWARD")        moveForward(spd);
  else if (cmd == "BACKWARD")       moveBackward(spd);
  else if (cmd == "LEFT")           turnLeft(spd);
  else if (cmd == "RIGHT")          turnRight(spd);
  else if (cmd == "FORWARD_LEFT")   arcade(diag, -diag);
  else if (cmd == "FORWARD_RIGHT")  arcade(diag, diag);
  else if (cmd == "BACKWARD_LEFT")  arcade(-diag, -diag);
  else if (cmd == "BACKWARD_RIGHT") arcade(-diag, diag);
  else {
    stopAll();
    isMove = false;
  }

  if (isMove && spd > 0) {
    wifiDriving = true;
    lastDriveCmdMs = millis();
    if (lastPublishedDrive != msg) {
      lastPublishedDrive = msg;
      mqtt.publish(TOPIC_STATUS, cmd.c_str());
    }
  } else {
    wifiDriving = false;
    lastPublishedDrive = "STOP";
    mqtt.publish(TOPIC_STATUS, "STOP");
  }
}

static void maintainWifiAndMqtt() {
  bool wifiNow = (WiFi.status() == WL_CONNECTED);
  if (wifiNow && !wifiWasConnected) {
    wifiWasConnected = true;
    mqttFirstTry = true;
    Serial.printf("WiFi connected, IP: %s\n", WiFi.localIP().toString().c_str());
  } else if (!wifiNow && wifiWasConnected) {
    wifiWasConnected = false;
    mqttWasConnected = false;
    wifiDriving = false;
    lastPublishedDrive = "";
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
    wifiDriving = false;
    lastPublishedDrive = "";
    stopAll();
    if (escEnabled) setEsc(false);
    Serial.println("MQTT disconnected");
  }

  unsigned long now = millis();
  if (!mqttFirstTry && now - lastMqttTry < 3000) return;
  mqttFirstTry = false;
  lastMqttTry = now;

  Serial.print("MQTT connecting...");
  bool isrAttached = false;
  if (!btnHandled && digitalRead(MODE_BTN_PIN) == HIGH) {
    btnIsrTriggered = false;
    btnIsrLow = false;
    btnIsrFallUs = 0;
    attachInterrupt(digitalPinToInterrupt(MODE_BTN_PIN), onModeBtnISR, CHANGE);
    isrAttached = true;
  }
  esp_task_wdt_reset();
  bool ok = mqtt.connect(MQTT_CLIENT, TOPIC_ONLINE, 1, true, "OFFLINE");
  esp_task_wdt_reset();
  if (isrAttached) {
    detachInterrupt(digitalPinToInterrupt(MODE_BTN_PIN));
    if (btnIsrLow && digitalRead(MODE_BTN_PIN) == LOW) {
      if ((uint32_t)((uint32_t)micros() - btnIsrFallUs) >= MODE_BTN_DEBOUNCE_US) {
        btnIsrTriggered = true;
      }
    }
    btnIsrLow = false;
  }

  if (ok) {
    wifiClient.setNoDelay(true);
    mqttWasConnected = true;
    lastPublishedDrive = "";
    Serial.println("OK");
    mqtt.publish(TOPIC_ONLINE, "ONLINE", true);
    mqtt.subscribe(TOPIC_CMD);
    mqtt.publish(TOPIC_STATUS, "READY");
    publishEscStatus();
  } else {
    Serial.printf(" failed (rc=%d)\n", mqtt.state());
  }
}

static void mqttInit() {
  wifiClient.setTimeout(1);
  mqtt.setSocketTimeout(2);
  mqtt.setKeepAlive(MQTT_KEEPALIVE_SEC);
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMessage);
}

static void enterBluetoothMode(bool save) {
  currentMode = MODE_BLUETOOTH;
  stopAll();
  wifiDriving = false;
  lastPublishedDrive = "";
  setEsc(false);
  resetAllPadStates();
  wifiWasConnected = false;
  mqttWasConnected = false;

  if (mqtt.connected()) {
    WiFi.setSleep(WIFI_PS_NONE);
    wifiClient.setNoDelay(true);
    mqtt.publish(TOPIC_ONLINE, "MODE_BT", true);
    mqtt.publish(TOPIC_STATUS, "MODE_BT");
    mqtt.loop();
    delay(100);
    mqtt.disconnect();
    delay(100);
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

static void enterWifiMode(bool save) {
  currentMode = MODE_WIFI;
  stopAll();
  wifiDriving = false;
  lastPublishedDrive = "";
  setEsc(false);
  resetAllPadStates();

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

static void toggleMode() {
  esp_task_wdt_reset();
  if (currentMode == MODE_BLUETOOTH) enterWifiMode(true);
  else enterBluetoothMode(true);
  esp_task_wdt_reset();
}

bool isMqttConnected() {
  return mqtt.connected();
}

void publishStatus(const char* payload) {
  mqtt.publish(TOPIC_STATUS, payload);
}

void saveEscPct(int pct) {
  prefs.putInt("escPct", pct);
}

void controlInit() {
  gamepadInit();
  mqttInit();

  prefs.begin("robot", false);
  escPct = constrain(prefs.getInt("escPct", ESC_DEFAULT_PCT), ESC_MIN_PCT, 100);
  Serial.printf("[ESC] Loaded saved level: %d%% (%d us)\n", escPct, escPctToUs(escPct));
  uint8_t saved = prefs.getUChar("mode", MODE_BLUETOOTH);
  if (saved == MODE_WIFI) enterWifiMode(false);
  else enterBluetoothMode(false);
}

void controlUpdate() {
  if (pollModeButton()) {
    toggleMode();
  }

  if (currentMode == MODE_BLUETOOTH) {
    if (BP32.update()) {
      bool anyBrake = false;
      for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        ControllerPtr p = pads[i];
        if (p && p->isConnected() && p->isGamepad() && p->a()) {
          anyBrake = true;
          break;
        }
      }
      if (anyBrake) {
        stopAll();
        activeDriveSlot = -1;
      }
      for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        ControllerPtr p = pads[i];
        if (p && p->isConnected() && p->hasData() && p->isGamepad()) processGamepad(i, p, anyBrake);
      }
    }
  } else {
    maintainWifiAndMqtt();
    unsigned long now = millis();
    if (wifiDriving && (now - lastDriveCmdMs >= DRIVE_WATCHDOG_MS)) {
      stopAll();
      wifiDriving = false;
      lastPublishedDrive = "STOP";
      Serial.println("[WATCHDOG] Drive timeout -> STOP");
      if (mqtt.connected()) {
        mqtt.publish(TOPIC_STATUS, "STOP");
      }
    }
    if (now - lastBtPollInWifi >= 500) {
      lastBtPollInWifi = now;
      BP32.update();
    }
  }
}
