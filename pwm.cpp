#include <Arduino.h>
#include "pwm.h"
#include "config.h"
#include "GlobalState.h"

#if defined(ARDUINO_ARCH_RP2040)
#include <hardware/clocks.h>
#include <hardware/gpio.h>
#include <hardware/pwm.h>

static uint heaterPwmSlice = 0;
static uint heaterPwmChannel = 0;
static uint32_t heaterPwmWindowUs = 0;
static bool heaterPwmReady = false;
#endif

void initPWM() {
    // Preload the active-LOW driver to OFF before enabling the output.
    digitalWrite(PWM_PIN, HIGH);
    pinMode(PWM_PIN, OUTPUT);
    digitalWrite(PWM_PIN, HIGH);

#if defined(ARDUINO_ARCH_RP2040)
    heaterPwmSlice = pwm_gpio_to_slice_num(PWM_PIN);
    heaterPwmChannel = pwm_gpio_to_channel(PWM_PIN);

    // The measurement/settling phase is performed with the heater OFF.
    // The remaining hardware-PWM window starts after that phase.
    heaterPwmWindowUs =
        (HEATER_PERIOD_MS * 1000UL) - HEATER_SETTLE_US;

    pwm_config cfg = pwm_get_default_config();

    // 1 MHz counter: one PWM count equals one microsecond.
    const float divider = (float)clock_get_hz(clk_sys) / 1000000.0f;
    pwm_config_set_clkdiv(&cfg, divider);
    pwm_config_set_wrap(&cfg, (uint16_t)(heaterPwmWindowUs - 1));

    // Keep the slice stopped until a non-zero heater command arrives.
    pwm_init(heaterPwmSlice, &cfg, false);
    pwm_set_chan_level(
        heaterPwmSlice,
        heaterPwmChannel,
        (uint16_t)heaterPwmWindowUs
    );
    pwm_set_counter(heaterPwmSlice, 0);

    heaterPwmReady = true;
#endif

    pwmOut = 0;
    heaterOff();
}

void heaterOff() {
#if defined(ARDUINO_ARCH_RP2040)
    // Preload the SIO output latch HIGH, then disconnect PWM immediately.
    gpio_put(PWM_PIN, true);
    gpio_set_function(PWM_PIN, GPIO_FUNC_SIO);
    gpio_set_dir(PWM_PIN, GPIO_OUT);

    if (heaterPwmReady) {
        pwm_set_enabled(heaterPwmSlice, false);
    }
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
    if (!heaterPwmReady || heaterPwmWindowUs <= HEATER_GUARD_US) {
        heaterOff();
        return;
    }

    // Wagiminator-style active-LOW burst:
    //   initial HIGH = OFF / charge-pump recharge
    //   then LOW      = ON for the calculated time
    //   PWM wrap      = hardware returns the output HIGH / OFF
    //
    // The slice is stopped while updating CC, so the new compare value
    // is latched immediately rather than waiting for a later PWM wrap.
    heaterOff();

    const uint32_t maxOnUs = heaterPwmWindowUs - HEATER_GUARD_US;
    const uint32_t onUs =
        (maxOnUs * (uint32_t)pwmOut + (PWM_MAX_VAL / 2)) / PWM_MAX_VAL;
    const uint32_t offUs = heaterPwmWindowUs - onUs;

    pwm_set_chan_level(
        heaterPwmSlice,
        heaterPwmChannel,
        (uint16_t)offUs
    );
    pwm_set_counter(heaterPwmSlice, 0);

    // Start the slice while the pin is still held HIGH in SIO mode.
    // At counter = 0 the PWM output is HIGH (heater OFF); only then
    // connect the running PWM signal to the driver input.
    pwm_set_enabled(heaterPwmSlice, true);
    gpio_set_function(PWM_PIN, GPIO_FUNC_PWM);
#else
    // Generic fallback for non-RP2040 builds. RP2040 is the target for
    // the 40 ms hardware-timed heater window above.
    const uint32_t maxOn = PWM_MAX_VAL - 8;
    const uint32_t on = (maxOn * (uint32_t)pwmOut) / PWM_MAX_VAL;
    analogWrite(PWM_PIN, PWM_MAX_VAL - on);
#endif
}

void startTempRead() {
    // Force HIGH/OFF and hold it while the analog front-end settles.
    // setPWM() starts the next hardware-timed heater pulse after sampling.
    heaterOff();
    delayMicroseconds(HEATER_SETTLE_US);
}
