#include <Arduino.h>
#include "esp_task_wdt.h"
#include "conf.h"
#include "actuators.h"
#include "control.h"
#if DISABLE_BROWNOUT
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#endif

#if DISABLE_BROWNOUT
static void __attribute__((constructor)) disableBrownoutEarly() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
}
#endif

void setup() {
#if DISABLE_BROWNOUT
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
#endif
  escInit();
  motorInit();
  stopAll();
  pinMode(MODE_BTN_PIN, INPUT_PULLUP);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Robot Boot ===");
  Serial.println("LEDC OK");

  controlInit();

  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
  esp_task_wdt_add(NULL);

  Serial.println("Press BOOT button (GPIO 0) to toggle Bluetooth / Wi-Fi mode");
}

void loop() {
  esp_task_wdt_reset();
  updateEsc();
  controlUpdate();
  delay(1);
}
