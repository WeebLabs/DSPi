/*
 * radio_id.c: boot-time radio identity check, gSPI bit-banged through pin callbacks (SDK-free).
 * Wire behaviour copies radio_gspi.pio and radio_bus.c in power-on mode (research_bus.md 1.3, 2.6, 2.8).
 */
#include "radio_id.h"
#include "radio_bus.h"

static uint32_t rot16(uint32_t v) { return (v << 16) | (v >> 16); }

uint32_t radio_id_read_test(const RadioIdPins *p, void *ctx) {
    const uint32_t cmd = rot16(radio_cmd(false, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4));
    uint32_t v = 0;
    p->cs(ctx, false);
    for (int i = 31; i >= 0; i--) {
        p->data_out(ctx, ((cmd >> i) & 1u) != 0);   // data changes with the clock low
        p->wait_us(ctx, RADIO_ID_HALF_US);
        p->clk(ctx, true);                          // the radio samples on the rising edge
        // It drives the first reply bit from this last command edge: release now to keep contention short.
        if (i == 0) p->data_release(ctx);
        p->wait_us(ctx, RADIO_ID_HALF_US);
        p->clk(ctx, false);
    }
    for (int i = 0; i < 32; i++) {
        p->wait_us(ctx, RADIO_ID_HALF_US);
        v = (v << 1) | (p->data_in(ctx) ? 1u : 0u);  // sampled with the clock low, as the PIO does
        p->clk(ctx, true);
        p->wait_us(ctx, RADIO_ID_HALF_US);
        p->clk(ctx, false);
    }
    p->cs(ctx, true);
    return rot16(v);
}

bool radio_id_check(const RadioIdPins *p, void *ctx) {
    // Data low across the power-on edge selects gSPI on the strap (research_bus.md 1.3).
    p->reg_on(ctx, false);
    p->cs(ctx, true);
    p->clk(ctx, false);
    p->data_out(ctx, false);
    p->wait_us(ctx, RADIO_ID_OFF_US);
    p->reg_on(ctx, true);
    p->wait_us(ctx, RADIO_ID_ON_US);
    p->data_release(ctx);
    bool ok = false;
    for (uint32_t i = 0; i < RADIO_ID_TRIES && !ok; i++) {
        if (i) p->wait_us(ctx, RADIO_ID_GAP_US);
        ok = radio_id_read_test(p, ctx) == RADIO_TEST_PATTERN;
    }
    p->reg_on(ctx, false);
    return ok;
}
