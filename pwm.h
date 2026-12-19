#ifndef PWM_H
#define PWM_H

void initPWM();
void heaterOn();
void heaterOff();
void setPWM(int pwm);

// Forces heater OFF and waits for the analog front-end to settle.
// The next setPWM() call starts the calculated heater pulse.
void startTempRead();

#endif
