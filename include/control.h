#ifndef CONTROL_H
#define CONTROL_H

void controlInit();
void controlUpdate();
void syncAllGamepadLeds();
bool isMqttConnected();
void publishStatus(const char* payload);
void saveEscPct(int pct);

#endif
