/*
 * radio_pio_bus.c: RadioBusOps on PIO1 SM0 with one DMA channel, polled, no IRQ.
 * Little-endian 32-bit word mode: DMA moves memory words as stored and the PIO shifts
 * each MSB first (research_bus.md 2.2). Core 0 main loop only; the transfer ops run from RAM.
 */
#include "radio_pio_bus.h"
#include "radio_port.h"
#include "radio_ram.h"

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/timer.h"
#include "radio_gspi.pio.h"

static dma_channel_config s_cfg_tx, s_cfg_rx, s_cfg_sink;
static uint32_t s_sink;              // discarded rx words land here
static uint32_t s_cs_high_us;

static void park_pins(void) {
    gpio_init(RADIO_PIN_CS);
    gpio_set_dir(RADIO_PIN_CS, GPIO_OUT);
    gpio_put(RADIO_PIN_CS, 1);
    // Data low across the power-on edge selects gSPI on the strap (research_bus.md 1.3).
    gpio_init(RADIO_PIN_DATA);
    gpio_set_dir(RADIO_PIN_DATA, GPIO_OUT);
    gpio_put(RADIO_PIN_DATA, 0);
    gpio_init(RADIO_PIN_CLK);
    gpio_set_dir(RADIO_PIN_CLK, GPIO_OUT);
    gpio_put(RADIO_PIN_CLK, 0);
}

void radio_pio_bus_claim_pio(void) {
    gpio_init(RADIO_PIN_REG_ON);
    gpio_set_dir(RADIO_PIN_REG_ON, GPIO_OUT);
    gpio_put(RADIO_PIN_REG_ON, 0);
    park_pins();

    pio_sm_claim(RADIO_PIO, RADIO_PIO_SM);
    pio_add_program_at_offset(RADIO_PIO, &radio_gspi_program, RADIO_PIO_OFFSET);
    pio_sm_config c = radio_gspi_program_get_default_config(RADIO_PIO_OFFSET);
    sm_config_set_out_pins(&c, RADIO_PIN_DATA, 1);
    sm_config_set_set_pins(&c, RADIO_PIN_DATA, 1);
    sm_config_set_in_pins(&c, RADIO_PIN_DATA);
    sm_config_set_sideset_pins(&c, RADIO_PIN_CLK);
    sm_config_set_out_shift(&c, false, true, 32);
    sm_config_set_in_shift(&c, false, true, 32);
    sm_config_set_clkdiv_int_frac(&c, RADIO_PIO_CLKDIV, 0);
    pio_sm_init(RADIO_PIO, RADIO_PIO_SM, RADIO_PIO_OFFSET, &c);
}

void radio_pio_bus_claim_dma(void) {
    PIO p = RADIO_PIO;
    dma_channel_claim(RADIO_DMA_CH);
    s_cfg_tx = dma_channel_get_default_config(RADIO_DMA_CH);
    channel_config_set_transfer_data_size(&s_cfg_tx, DMA_SIZE_32);
    channel_config_set_read_increment(&s_cfg_tx, true);
    channel_config_set_write_increment(&s_cfg_tx, false);
    channel_config_set_dreq(&s_cfg_tx, pio_get_dreq(p, RADIO_PIO_SM, true));
    s_cfg_rx = dma_channel_get_default_config(RADIO_DMA_CH);
    channel_config_set_transfer_data_size(&s_cfg_rx, DMA_SIZE_32);
    channel_config_set_read_increment(&s_cfg_rx, false);
    channel_config_set_write_increment(&s_cfg_rx, true);
    channel_config_set_dreq(&s_cfg_rx, pio_get_dreq(p, RADIO_PIO_SM, false));
    s_cfg_sink = s_cfg_rx;
    channel_config_set_write_increment(&s_cfg_sink, false);
}

static void op_power(void *ctx, bool on) {
    (void)ctx;
    if (on) {
        gpio_put(RADIO_PIN_REG_ON, 1);
        return;
    }
    dma_channel_abort(RADIO_DMA_CH);
    pio_sm_set_enabled(RADIO_PIO, RADIO_PIO_SM, false);
    park_pins();
    gpio_put(RADIO_PIN_REG_ON, 0);
}

static void op_attach(void *ctx) {
    (void)ctx;
    PIO p = RADIO_PIO;
    const uint32_t both = (1u << RADIO_PIN_DATA) | (1u << RADIO_PIN_CLK);
    pio_sm_set_pins_with_mask(p, RADIO_PIO_SM, 0, both);
    pio_sm_set_pindirs_with_mask(p, RADIO_PIO_SM, 1u << RADIO_PIN_CLK, both);
    gpio_set_pulls(RADIO_PIN_DATA, false, true);
    gpio_set_input_hysteresis_enabled(RADIO_PIN_DATA, true);
    // The synchroniser's two cycles would move the sample point at 76.8 MHz PIO clock.
    hw_set_bits(&p->input_sync_bypass, 1u << RADIO_PIN_DATA);
    gpio_set_drive_strength(RADIO_PIN_CLK, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(RADIO_PIN_CLK, GPIO_SLEW_RATE_FAST);
    pio_gpio_init(p, RADIO_PIN_DATA);
    pio_gpio_init(p, RADIO_PIN_CLK);
}

// X and Y go through the FIFO because they exceed set's 5-bit immediate. Each out
// leaves the OSR empty; a pull would be a no-op on a full OSR while autopull is on.
static void RADIO_HOT_RAM(op_begin)(void *ctx, uint32_t cmd, uint32_t tx_bytes, uint32_t rx_bytes) {
    (void)ctx;
    PIO p = RADIO_PIO;
    const uint sm = RADIO_PIO_SM;
    pio_sm_set_enabled(p, sm, false);
    pio_sm_clear_fifos(p, sm);
    pio_sm_restart(p, sm);
    pio_sm_clkdiv_restart(p, sm);
    pio_sm_put(p, sm, 32u + tx_bytes * 8u - 1u);
    pio_sm_exec(p, sm, pio_encode_out(pio_x, 32));
    pio_sm_put(p, sm, rx_bytes * 8u - 1u);
    pio_sm_exec(p, sm, pio_encode_out(pio_y, 32));
    pio_sm_exec(p, sm, pio_encode_set(pio_pindirs, 1));
    pio_sm_exec(p, sm, pio_encode_jmp(RADIO_PIO_OFFSET));
    gpio_put(RADIO_PIN_CS, 0);
    pio_sm_put(p, sm, cmd);
    pio_sm_set_enabled(p, sm, true);
}

static void RADIO_HOT_RAM(op_tx)(void *ctx, const void *src, uint32_t bytes) {
    (void)ctx;
    dma_channel_configure(RADIO_DMA_CH, &s_cfg_tx, &RADIO_PIO->txf[RADIO_PIO_SM], src,
                          bytes / 4u, true);
}

static void RADIO_HOT_RAM(op_rx)(void *ctx, void *dst, uint32_t bytes) {
    (void)ctx;
    dma_channel_configure(RADIO_DMA_CH, dst ? &s_cfg_rx : &s_cfg_sink, dst ? dst : &s_sink,
                          &RADIO_PIO->rxf[RADIO_PIO_SM], bytes / 4u, true);
}

static bool RADIO_HOT_RAM(op_busy)(void *ctx) {
    (void)ctx;
    return dma_channel_is_busy(RADIO_DMA_CH);
}

static void RADIO_HOT_RAM(op_end)(void *ctx) {
    (void)ctx;
    gpio_put(RADIO_PIN_CS, 1);
    s_cs_high_us = time_us_32();
}

static void op_abort(void *ctx) {
    (void)ctx;
    dma_channel_abort(RADIO_DMA_CH);
    pio_sm_set_enabled(RADIO_PIO, RADIO_PIO_SM, false);
    pio_sm_exec(RADIO_PIO, RADIO_PIO_SM, pio_encode_set(pio_pindirs, 0));
    pio_sm_clear_fifos(RADIO_PIO, RADIO_PIO_SM);
    gpio_put(RADIO_PIN_CS, 1);
    s_cs_high_us = time_us_32();
}

// The radio needs about 100 ns after CS rises before the level means "interrupt".
// Inline spin: busy_wait_us_32() lives in RAM and would grow .data.
static bool op_irq_line(void *ctx) {
    (void)ctx;
    while (time_us_32() == s_cs_high_us) {}
    return gpio_get(RADIO_PIN_DATA);
}

static uint32_t RADIO_HOT_RAM(op_now_us)(void *ctx) {
    (void)ctx;
    return time_us_32();
}

const RadioBusOps radio_pio_ops = {
    .power = op_power, .attach = op_attach, .begin = op_begin, .tx = op_tx, .rx = op_rx,
    .busy = op_busy, .end = op_end, .abort = op_abort, .irq_line = op_irq_line,
    .now_us = op_now_us,
};
