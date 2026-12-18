#include "actuators.h"
#include <Arduino.h>
#include "conf.h"
#include "control.h"

bool escEnabled = false;
int escPct = ESC_DEFAULT_PCT;

static int escCurrentUs = ESC_MIN_US;
static int escTargetUs = ESC_MIN_US;
static unsigned long lastEscRamp = 0;
static bool escSavePending = false;
static unsigned long escSaveAt = 0;

static void driveMotor(int ch, int inA, int inB, bool reversed, int speed) {
  if (reversed) speed = -speed;
  int mag = constrain(abs(speed), 0, 255);
  if      (speed > 0) { digitalWrite(inA, HIGH); digitalWrite(inB, LOW);  }
  else if (speed < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); }
  else                { digitalWrite(inA, LOW);  digitalWrite(inB, LOW);  }
  ledcWrite(ch, mag);
}

static int applyMin(int v) {
  if (abs(v) < 15) return 0;
  int s = v > 0 ? 1 : -1;
  int m = constrain(abs(v), 1, 255);
  return s * map(m, 1, 255, MIN_PWM, 255);
}

static void setTank(int left, int right) {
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

void moveForward(int spd)  { setTank(spd, spd); }
void moveBackward(int spd) { setTank(-spd, -spd); }
void turnLeft(int spd)     { setTank(-spd, spd); }
void turnRight(int spd)    { setTank(spd, -spd); }

void motorInit() {
  int dirPins[] = {FRONT_LEFT_IN1, FRONT_LEFT_IN2, FRONT_RIGHT_IN3, FRONT_RIGHT_IN4,
                   REAR_LEFT_IN1,   REAR_LEFT_IN2,   REAR_RIGHT_IN3,   REAR_RIGHT_IN4};
  for (int p : dirPins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  int enPins[] = {FRONT_LEFT_EN, FRONT_RIGHT_EN, REAR_LEFT_EN, REAR_RIGHT_EN};
  for (int p : enPins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  ledcSetup(CH_FL, PWM_FREQ, PWM_RES); ledcAttachPin(FRONT_LEFT_EN, CH_FL); ledcWrite(CH_FL, 0);
  ledcSetup(CH_FR, PWM_FREQ, PWM_RES); ledcAttachPin(FRONT_RIGHT_EN, CH_FR); ledcWrite(CH_FR, 0);
  ledcSetup(CH_RL, PWM_FREQ, PWM_RES); ledcAttachPin(REAR_LEFT_EN, CH_RL); ledcWrite(CH_RL, 0);
  ledcSetup(CH_RR, PWM_FREQ, PWM_RES); ledcAttachPin(REAR_RIGHT_EN, CH_RR); ledcWrite(CH_RR, 0);
}

int escPctToUs(int pct) {
  pct = constrain(pct, 0, 100);
  return map(pct, 0, 100, ESC_MIN_US, ESC_MAX_US);
}

static void writeEscUs(int us) {
  us = constrain(us, ESC_MIN_US, ESC_MAX_US);
  uint32_t duty = ((uint32_t)us * 65536UL) / 20000UL;
  ledcWrite(CH_ESC, duty);
}

void publishEscStatus() {
  if (!isMqttConnected()) return;
  char buf[32];
  int outUs = escEnabled ? escTargetUs : ESC_MIN_US;
  snprintf(buf, sizeof(buf), "ESC:%s:%d:%d", escEnabled ? "ON" : "OFF", escPct, outUs);
  publishStatus(buf);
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
    saveEscPct(escPct);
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

void escInit() {
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(ESC_PIN, LOW);
  ledcSetup(CH_ESC, ESC_FREQ, ESC_RES);
  ledcAttachPin(ESC_PIN, CH_ESC);
  writeEscUs(ESC_MIN_US);
}
