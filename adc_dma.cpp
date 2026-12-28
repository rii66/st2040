#include "adc_dma.h"

#include <string.h>

#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/address_mapped.h"
#include "hardware/sync.h"
#include "pico/time.h"
#include "pico/platform.h"

#define NUM_CHANNELS          3
#define SAMPLES_PER_CHANNEL   32
#define BUFFER_LEN            (SAMPLES_PER_CHANNEL * NUM_CHANNELS)
#define ROUND_ROBIN_MASK      0b00000111

// 48 MHz ADC clock / (1 + 479) = approx. 100 kS/s total.
// 96 samples per buffer = approx. 960 us per buffer.
#define ADC_CLKDIV            479.0f

static uint16_t bufferA[BUFFER_LEN] __attribute__((aligned(4)));
static uint16_t bufferB[BUFFER_LEN] __attribute__((aligned(4)));
static uint16_t processSnapshot[BUFFER_LEN];

static bool dma_writing_a = true;
static volatile bool data_ready = false;
static uint16_t* volatile ready_buf = nullptr;
static int dma_chan = -1;

static uint16_t avgTip = 0;
static uint16_t avgHotAir = 0;
static uint16_t avgFan = 0;
static uint32_t sampleCount = 0;

static volatile uint32_t completedBufferCount = 0;
static volatile uint32_t coalescedBufferCount = 0;
static volatile uint32_t fifoOverflowCount = 0;
static uint32_t invalidBufferCount = 0;

static void processBuffer(const uint16_t* buf) {
    uint32_t sum0 = 0, sum1 = 0, sum2 = 0;

    for (int i = 0; i < SAMPLES_PER_CHANNEL; i++) {
        const uint16_t s0 = buf[i * NUM_CHANNELS + 0];
        const uint16_t s1 = buf[i * NUM_CHANNELS + 1];
        const uint16_t s2 = buf[i * NUM_CHANNELS + 2];

        // FIFO error flag occupies bit 12 when err_in_fifo is enabled.
        if (((s0 | s1 | s2) & 0xF000u) != 0) {
            ++invalidBufferCount;
            return;
        }

        sum0 += s0;
        sum1 += s1;
        sum2 += s2;
    }

    avgTip = (uint16_t)(sum0 / SAMPLES_PER_CHANNEL);
    avgHotAir = (uint16_t)(sum1 / SAMPLES_PER_CHANNEL);
    avgFan = (uint16_t)(sum2 / SAMPLES_PER_CHANNEL);
    sampleCount += SAMPLES_PER_CHANNEL;
}

static void __not_in_flash_func(dma_handler)() {
    const uint32_t irq_mask = 1u << dma_chan;
    if ((dma_hw->ints0 & irq_mask) == 0) return;
    dma_hw->ints0 = irq_mask;

    uint16_t* completed_buf = dma_writing_a ? bufferA : bufferB;
    uint16_t* next_buf = dma_writing_a ? bufferB : bufferA;
    dma_writing_a = !dma_writing_a;

    // Stop free-running and wait for the in-flight conversion to finish
    // before draining, otherwise a late FIFO word can shift channel phase.
    adc_run(false);
    while ((adc_hw->cs & ADC_CS_READY_BITS) == 0) {
        tight_loop_contents();
    }
    adc_fifo_drain();

    const bool fifo_overflow = (adc_hw->fcs & ADC_FCS_OVER_BITS) != 0;
    if (fifo_overflow) {
        hw_set_bits(&adc_hw->fcs, ADC_FCS_OVER_BITS);
        ++fifoOverflowCount;
    }

    ++completedBufferCount;

    if (data_ready) ++coalescedBufferCount;

    if (fifo_overflow) {
        ready_buf = nullptr;
        data_ready = false;
    } else {
        ready_buf = completed_buf;
        data_ready = true;
    }

    // Re-establish round-robin phase at ADC0 for the next DMA block.
    adc_select_input(0);

    // Arm DMA before ADC produces the next FIFO word.
    dma_channel_set_write_addr(dma_chan, next_buf, false);
    dma_channel_set_trans_count(dma_chan, BUFFER_LEN, true);
    adc_run(true);
}

void adcDmaBegin() {
    data_ready = false;
    ready_buf = nullptr;
    dma_writing_a = true;

    avgTip = avgHotAir = avgFan = 0;
    sampleCount = 0;
    completedBufferCount = 0;
    coalescedBufferCount = 0;
    fifoOverflowCount = 0;
    invalidBufferCount = 0;

    adc_init();
    adc_run(false);

    adc_gpio_init(26);
    adc_gpio_init(27);
    adc_gpio_init(28);

    adc_set_round_robin(ROUND_ROBIN_MASK);
    adc_select_input(0);

    adc_fifo_setup(
        true,   // FIFO enabled
        true,   // DREQ enabled
        1,      // DREQ threshold: one sample
        true,   // include SAR conversion error flag
        false   // 12-bit conversion result
    );

    adc_set_clkdiv(ADC_CLKDIV);

    adc_fifo_drain();
    if (adc_hw->fcs & ADC_FCS_OVER_BITS) {
        hw_set_bits(&adc_hw->fcs, ADC_FCS_OVER_BITS);
    }
    adc_select_input(0);

    dma_chan = dma_claim_unused_channel(true);
    dma_channel_config cfg = dma_channel_get_default_config(dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_dreq(&cfg, DREQ_ADC);

    dma_channel_configure(
        dma_chan, &cfg, bufferA, &adc_hw->fifo, BUFFER_LEN, false
    );

    dma_channel_set_irq0_enabled(dma_chan, true);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    dma_channel_start(dma_chan);
    adc_run(true);
}

void adcProcessIfReady() {
    bool have_buffer = false;

    // Copy the completed buffer before DMA can wrap around and reuse it.
    const uint32_t irq_state = save_and_disable_interrupts();
    if (data_ready && ready_buf != nullptr) {
        memcpy(processSnapshot, ready_buf, sizeof(processSnapshot));
        ready_buf = nullptr;
        data_ready = false;
        have_buffer = true;
    }
    restore_interrupts(irq_state);

    if (have_buffer) processBuffer(processSnapshot);
}

bool adcWaitForFreshBuffer(uint32_t timeout_us) {
    const uint32_t start_count = completedBufferCount;
    const uint32_t start_time = time_us_32();

    // Two completed blocks ensure the returned block was acquired wholly
    // after the caller's analog settling delay began.
    while ((uint32_t)(completedBufferCount - start_count) < 2u) {
        if ((uint32_t)(time_us_32() - start_time) >= timeout_us) return false;
        tight_loop_contents();
    }

    while (true) {
        const uint32_t irq_state = save_and_disable_interrupts();
        const bool ready = data_ready && (ready_buf != nullptr);
        restore_interrupts(irq_state);

        if (ready) return true;
        if ((uint32_t)(time_us_32() - start_time) >= timeout_us) return false;
        tight_loop_contents();
    }
}

uint16_t adcGetTip() {
    adcProcessIfReady();
    return avgTip;
}

uint16_t adcGetHotAir() {
    adcProcessIfReady();
    return avgHotAir;
}

uint16_t adcGetFanPot() {
    adcProcessIfReady();
    return avgFan;
}

uint32_t adcGetSampleCount() { return sampleCount; }
uint32_t adcGetCoalescedBufferCount() { return coalescedBufferCount; }
uint32_t adcGetFifoOverflowCount() { return fifoOverflowCount; }
uint32_t adcGetInvalidBufferCount() { return invalidBufferCount; }
