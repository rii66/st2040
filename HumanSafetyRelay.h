#ifndef HUMAN_SAFETY_RELAY_H
#define HUMAN_SAFETY_RELAY_H

#include <Arduino.h>

// Human-safety relay controller for the Hot-Air heater supply.
// GPIO drives the EL817 input stage; the external NPN stage switches
// the separately powered relay coils. Never drive relay coils from GPIO.
//
// Active level assumes GPIO HIGH turns on the EL817 input LED and,
// through the isolated driver, energizes both relay coils.
// Keep an external hardware pull-down so the relays remain OFF during
// reset, boot, or an unpowered MCU.

class HumanSafetyRelay {
public:
  enum State : uint8_t {
    OFF = 0,
    WAIT_FAN,
    WAIT_DELAY,
    WAIT_ZC,
    READY,
    STOPPING
  };

  explicit HumanSafetyRelay(
      uint8_t pin = 6,
      uint32_t startDelayMs = 5000UL,
      uint32_t stopDelayMs = 25UL,
      uint32_t zcTimeoutMs = 200UL)
      : relayPin(pin),
        startDelay(startDelayMs),
        stopDelay(stopDelayMs),
        zcTimeout(zcTimeoutMs) {}

  void begin() {
    // External pull-down is still required for a guaranteed hardware OFF.
    digitalWrite(relayPin, LOW);
    pinMode(relayPin, OUTPUT);
    setRelay(false);
    state = OFF;
    fault = false;
    stateTimer = 0;
  }

  // Call only after the user explicitly requests Hot-Air ON.
  void requestOn() {
    setRelay(false);
    fault = false;
    state = WAIT_FAN;
    stateTimer = millis();
  }

  // Normal stop: heater must be commanded OFF before calling this.
  // Wait for triac commutation margin, then release the relays.
  void requestOff(bool immediate = false) {
    if (immediate || !relayOn) {
      setRelay(false);
      state = OFF;
      return;
    }

    state = STOPPING;
    stateTimer = millis();
  }

  // Call periodically from the main loop (not from an ISR).
  void update(bool handleValid, bool fanReady, bool zeroCrossValid) {
    const uint32_t now = millis();

    if (state == OFF) return;

    if (state == STOPPING) {
      if (now - stateTimer >= stopDelay) {
        setRelay(false);
        state = OFF;
      }
      return;
    }

    // Handle removal/fault is an immediate hardware-power release.
    if (!handleValid) {
      emergencyOff();
      return;
    }

    switch (state) {
      case WAIT_FAN:
        if (fanReady) {
          stateTimer = now;
          state = WAIT_DELAY;
        }
        break;

      case WAIT_DELAY:
        if (!fanReady) {
          state = WAIT_FAN;
          break;
        }

        if (now - stateTimer >= startDelay) {
          setRelay(true);
          stateTimer = now;
          state = WAIT_ZC;
        }
        break;

      case WAIT_ZC:
        if (!fanReady) {
          emergencyOff();
        } else if (zeroCrossValid) {
          state = READY;
        } else if (now - stateTimer >= zcTimeout) {
          emergencyOff();
        }
        break;

      case READY:
        if (!fanReady || !zeroCrossValid) {
          emergencyOff();
        }
        break;

      default:
        break;
    }
  }

  void emergencyOff() {
    setRelay(false);
    state = OFF;
    fault = true;
  }

  bool readyToHeat() const {
    return state == READY && relayOn && !fault;
  }

  bool isRelayOn() const { return relayOn; }
  bool isFaulted() const { return fault; }
  State getState() const { return state; }

private:
  uint8_t relayPin;
  uint32_t startDelay;
  uint32_t stopDelay;
  uint32_t zcTimeout;
  uint32_t stateTimer = 0;

  bool relayOn = false;
  bool fault = false;
  State state = OFF;

  void setRelay(bool on) {
    relayOn = on;
    digitalWrite(relayPin, on ? HIGH : LOW);
  }
};

#endif
