#pragma once
#include <Arduino.h>

// RP2040 ADC + DMA: GP26/ADC0, GP27/ADC1, GP28/ADC2.
void adcDmaBegin();

// Process the latest completed DMA buffer once.
void adcProcessIfReady();

// Wait for two new DMA completions after an analog settling delay.
bool adcWaitForFreshBuffer(uint32_t timeout_us = 5000UL);

// Latest averaged 12-bit values (0-4095).
uint16_t adcGetTip();       // GP26 - TEMP_PIN
uint16_t adcGetHotAir();    // GP27 - PIN_HOTAIR_ADC
uint16_t adcGetFanPot();    // GP28 - PIN_POT_FAN

// Diagnostics.
uint32_t adcGetSampleCount();
uint32_t adcGetCoalescedBufferCount();
uint32_t adcGetFifoOverflowCount();
uint32_t adcGetInvalidBufferCount();
