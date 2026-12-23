#ifndef CONFIG_H

#define CONFIG_H

#include <stdint.h>

// ============================================================
// Dioscuri SLAVE — RP2040
// Master ESP / WiFi / Web via UART
// Port dari Dioscurios V1
// ============================================================

// ---- UART hardware link to ESP ----
// Arduino-Pico uses Serial1 (UART0) on GP0/GP1; Serial is USB CDC debug.
#define PIN_UART_TX          0     // GP0 / UART0 TX
#define PIN_UART_RX          1     // GP1 / UART0 RX
#define UART_BAUD            115200

// ---- DISPLAY (dual Nokia 105 - PIO0 9-bit serial bus) ----
// PIO0 drives shared LCD data/clock; each LCD has its own CS.
#define PIN_LCD_SCK          18    // GP18 / PIO serial clock
#define PIN_LCD_SDA          19    // GP19 / PIO serial data out
#define PIN_LCD_CS1          16    // LCD 1 chip select (GPIO)
#define PIN_LCD_CS2          17    // LCD 2 chip select (GPIO)
#define PIN_LCD_RESET        20    // Shared LCD reset

// ---- OLED I2C 0.96" ----
#define PIN_OLED_SDA         4     // I2C0 SDA
#define PIN_OLED_SCL         5     // I2C0 SCL

// ---- Encoder dual ----
#define ENC_A                7     // physical 10
#define ENC_B                8     // physical 11
#define ENC_SW               9

#define PIN_ENC2_A           10    // physical 14
#define PIN_ENC2_B           11    // physical 15
#define PIN_ENC2_SW          12

// ---- Analog / sleep ----
#define PIN_POT_FAN          28    // physical 34 (ADC2)
#define MOTION_PIN           21
#define PIN_SLEEP2           22

#define TEMP_PIN             26    // physical 31 (ADC0)
#define PIN_HOTAIR_ADC       27    // physical 32 (ADC1)

// ---- PWM / heater ----
// PWM_PIN is the solder-heater high-side driver input (active LOW).
// Hot-air heater and fan keep their separate pins and control.
#define PWM_PIN              13
#define PIN_HEATER_AC        14
#define PIN_FAN_PWM          15
#define PIN_ZERO_CROSS       2

// ---- Buzzer / Hot-Air human-safety relay ----
#define BUZZER_PIN           3
#define PIN_HOTAIR_RELAY     6     // GP6 -> EL817 input / isolated dual-relay driver

// ---- PID defaults ----
#define PID_KP_T12           3.2f
#define PID_KI_T12           0.12f
#define PID_KD_T12           1.8f
#define PID_KP_C210          2.8f
#define PID_KI_C210          0.10f
#define PID_KD_C210          1.4f
#define PID_KP_CUSTOM        3.0f
#define PID_KI_CUSTOM       0.11f
#define PID_KD_CUSTOM        1.6f

// ---- Temp limits (single source) ----
#define TEMP_MIN             100
#define TEMP_MAX_T12         450
#define TEMP_MAX_C210        380
#define TEMP_MAX_CUSTOM      600
#define TEMP_MAX_HOTAIR      500
#define TEMP_MIN_C           TEMP_MIN
#define TEMP_MAX_C           TEMP_MAX_HOTAIR

#define DEFAULT_TEMP         320
#define DEFAULT_BOOST_TEMP   470
#define DEFAULT_SLEEP_TEMP   195
#define DEFAULT_BOOST_TIME   12
#define DEFAULT_HOTAIR_TEMP  300

#define OFFSET_TEMP_T12      0
#define OFFSET_TEMP_C210     0
#define OFFSET_ADC_T12       0
#define OFFSET_ADC_C210      0
#define OFFSET_TEMP_CUSTOM   0
#define OFFSET_ADC_CUSTOM   0

#define ADC_NO_TIP           150
#define ADC_NO_TIP_PTC       4000

// PTC/CUSTOM ADC calibration endpoints
#define ADC_CUSTOM_MIN       700
#define ADC_CUSTOM_MAX       1515

// ---- Solder heater: Wagiminator-style time-proportional control ----
// One control window every 40 ms (25 Hz). The gate driver is active LOW:
// HIGH = heater OFF / charge-pump recharge, LOW = heater ON.
#define HEATER_PERIOD_MS     40
#define HEATER_SETTLE_US     1000
#define HEATER_GUARD_US      250

// Keep the existing high-frequency setting for hot-air/fan PWM.
#define PWM_FREQ             20000
#define PWM_RES              8
#define PWM_MAX_VAL          255
#define MAX_PWM_T12          255
#define MAX_PWM_C210         71
#define MAX_PWM_CUSTOM       255

#define POWER_PERIOD         100
#define HEATER_MAX_POWER     100
#define FAN_PWM_FREQ         PWM_FREQ
#define FAN_PWM_RES          8
#define FAN_MIN_SPEED        60
#define MAX_PWM_HOTAIR       255
#define MAX_FAN_PWM          255

#define TEMP_AMBIENT_C       28
const uint16_t TEMP_TIP[3] = {200, 300, 400};

#endif
