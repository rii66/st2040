#include <Arduino.h>
#include "pwm.h"
#include "config.h"
#include "GlobalState.h"

#if defined(ARDUINO_ARCH_RP2040)
#include <hardware/gpio.h>
#include <pico/time.h>

static volatile alarm_id_t heaterOffAlarm = 0;

// Runs from the RP2040 alarm interrupt. HIGH is the safe/OFF state for
// the Wagiminator-style high-side N-MOSFET charge-pump driver.
static int64_t heaterOffCallback(alarm_id_t id, void *user_data) {
    (void)id;
    (void)user_data;

    gpio_put(PWM_PIN, true);
    heaterOffAlarm = 0;
    return 0; // one-shot alarm
}

static void cancelHeaterOffAlarm() {
    const alarm_id_t alarm = heaterOffAlarm;
    if (alarm != 0) {
        cancel_alarm(alarm);
        heaterOffAlarm = 0;
    }
}
#endif

void initPWM() {
    // Preload the OFF level before enabling the output to reduce startup glitches.
    digitalWrite(PWM_PIN, HIGH);
    pinMode(PWM_PIN, OUTPUT);
    digitalWrite(PWM_PIN, HIGH);

#if defined(ARDUINO_ARCH_RP2040)
    gpio_put(PWM_PIN, true);
#else
    analogWriteRange(PWM_MAX_VAL);
#endif

    pwmOut = 0;
    heaterOff();
}

void heaterOff() {
#if defined(ARDUINO_ARCH_RP2040)
    cancelHeaterOffAlarm();
    gpio_put(PWM_PIN, true);   // HIGH = OFF
#else
    analogWrite(PWM_PIN, PWM_MAX_VAL);
#endif
}

void heaterOn() {
    setPWM(pwmOut);
}

void setPWM(int pwm) {
    if (pwm < 0) pwm = 0;

    const int lim = (maxPwmLimit > 0) ? maxPwmLimit : PWM_MAX_VAL;
    if (pwm > lim) pwm = lim;
    if (pwm > PWM_MAX_VAL) pwm = PWM_MAX_VAL;

    pwmOut = pwm;

    if (pwmOut == 0) {
        heaterOff();
        return;
    }

#if defined(ARDUINO_ARCH_RP2040)
    // The control update has already held the heater OFF while the ADC settled.
    // Reserve the settling interval and a small guard before the next 40 ms cycle.
    const uint32_t maxOnUs =
        (HEATER_PERIOD_MS * 1000UL) - HEATER_SETTLE_US - HEATER_GUARD_US;
    const uint32_t onUs =
        (maxOnUs * (uint32_t)pwmOut + (PWM_MAX_VAL / 2)) / PWM_MAX_VAL;

    cancelHeaterOffAlarm();

    gpio_put(PWM_PIN, false);  // LOW = ON
    heaterOffAlarm = add_alarm_in_us(onUs, heaterOffCallback, nullptr, true);

    // Fail safe: if the one-shot alarm cannot be allocated, turn the heater off.
    if (heaterOffAlarm == 0) {
        gpio_put(PWM_PIN, true);
    }
#else
    // Generic fallback. RP2040 is the validated target for the 40 ms alarm path.
    // Active-LOW output reserves a small OFF slice at the end of each PWM period.
    const uint32_t maxOn = PWM_MAX_VAL - 8;
    const uint32_t on = (maxOn * (uint32_t)pwmOut) / PWM_MAX_VAL;
    analogWrite(PWM_PIN, PWM_MAX_VAL - on);
#endif
}

void startTempRead() {
    // Force the high-side switch OFF so the charge pump can recharge and the
    // analog front-end can settle before the shared ADC value is sampled.
    heaterOff();
    delayMicroseconds(HEATER_SETTLE_US);
}
