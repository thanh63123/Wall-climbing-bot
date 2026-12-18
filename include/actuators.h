#ifndef ACTUATORS_H
#define ACTUATORS_H

extern bool escEnabled;
extern int escPct;

void motorInit();
void arcade(int y, int x);
void stopAll();
void moveForward(int spd);
void moveBackward(int spd);
void turnLeft(int spd);
void turnRight(int spd);

void escInit();
int escPctToUs(int pct);
void publishEscStatus();
void scheduleEscSave();
void setEscLevel(int pct, bool save);
void setEsc(bool on);
void toggleEsc();
void updateEsc();

#endif
