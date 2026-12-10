/*
 * radio_id_test.c: the boot-time ID check (radio/radio_id.c) against a pin-level gSPI model.
 * Wire words are literals from cyw43-driver's put/get_swap32 byte order, not from radio_bus.h.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "radio_bus.h"
#include "radio_id.h"
#include "test_util.h"

#define WIRE_CMD   0xA0044000u   // read, F0, 0x14, 4 bytes, incrementing, in power-on 16-bit mode
#define WIRE_REPLY 0xBEADFEEDu   // 0xFEEDBEAD as the radio shifts it out in that mode

typedef struct {
    // Board.
    int      ready_ms;        // radio answers this long after WL_REG_ON rises; -1 never (or no radio)
    bool     idle_level;      // data wire level when nothing drives it
    // Pins.
    bool     reg_on, cs, clk, host_drive, host_level, chip_drive, chip_level;
    uint64_t t_us, t_off_us, t_on_us;
    // Chip.
    int      bit;             // rising edges since CS fell
    uint32_t cmd_in;
    // Results.
    int      errors, contention, reads, answers, power_ons;
    bool     strap_low;       // data driven low on the last WL_REG_ON rise
    uint64_t on_gap_us;       // WL_REG_ON low time before the last rise
} Model;

static void contend(Model *m) { if (m->host_drive && m->chip_drive) m->contention++; }

static void m_reg_on(void *c, bool high) {
    Model *m = c;
    contend(m);
    if (high && !m->reg_on) {
        m->on_gap_us = m->t_us - m->t_off_us;
        m->strap_low = m->host_drive && !m->host_level;
        m->t_on_us = m->t_us;
        m->power_ons++;
    } else if (!high && m->reg_on) {
        m->t_off_us = m->t_us;
        m->chip_drive = false;
    }
    m->reg_on = high;
}

static void m_cs(void *c, bool high) {
    Model *m = c;
    contend(m);
    if (!high && m->cs) {
        if (m->clk) m->errors++;   // CS falls with the clock low
        m->bit = 0;
        m->cmd_in = 0;
        m->reads++;
    }
    if (high) m->chip_drive = false;
    m->cs = high;
}

static bool chip_ready(const Model *m) {
    return m->reg_on && m->ready_ms >= 0 && m->t_us - m->t_on_us >= (uint64_t)m->ready_ms * 1000u;
}

static void m_clk(void *c, bool high) {
    Model *m = c;
    bool rise = high && !m->clk;
    m->clk = high;
    if (rise && !m->cs) {
        if (m->bit < 32) {
            if (!m->host_drive) m->errors++;   // a command bit nobody drives
            m->cmd_in = (m->cmd_in << 1) | (m->host_level ? 1u : 0u);
        }
        m->bit++;
        // From the last command edge on, each rising edge launches the next reply bit.
        int k = m->bit - 32;
        if (k >= 0 && m->cmd_in == WIRE_CMD && chip_ready(m)) {
            if (k == 0) m->answers++;
            m->chip_drive = true;
            m->chip_level = k < 32 ? ((WIRE_REPLY >> (31 - k)) & 1u) != 0 : false;
        }
    }
    // The radio samples on the rising edge, so the driver only releases right after it.
    if (!rise) contend(m);
}

static void m_data_out(void *c, bool high) {
    Model *m = c;
    if (m->clk && !m->cs) m->errors++;   // data changes only with the clock low
    m->host_drive = true;
    m->host_level = high;
    contend(m);
}

static void m_data_release(void *c) { ((Model *)c)->host_drive = false; }

static bool m_data_in(void *c) {
    Model *m = c;
    if (m->host_drive || m->clk) m->errors++;   // sampled released, with the clock low
    return m->chip_drive ? m->chip_level : m->idle_level;
}

static void m_wait(void *c, uint32_t us) {
    Model *m = c;
    contend(m);
    m->t_us += us;
}

static const RadioIdPins k_model = {
    .reg_on = m_reg_on, .cs = m_cs, .clk = m_clk, .data_out = m_data_out,
    .data_release = m_data_release, .data_in = m_data_in, .wait_us = m_wait,
};

static void fresh(Model *m, int ready_ms, bool idle_level) {
    memset(m, 0, sizeof *m);
    m->ready_ms = ready_ms;
    m->idle_level = idle_level;
    m->cs = true;            // as the probe leaves GPIO 25 before the check: an output, set high first
    m->host_drive = true;    // GPIO 24 parked low by the caller
}

static void check_clean(const Model *m, const char *what) {
    CHECK(m->errors == 0, "%s: %d framing errors", what, m->errors);
    CHECK(m->contention == 0, "%s: %d contention windows", what, m->contention);
}

static void test_words(void) {
    CHECK(((radio_cmd(false, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4) << 16) |
           (radio_cmd(false, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4) >> 16)) == WIRE_CMD,
          "radio_cmd rotated by 16 is the cyw43-driver wire command");
    CHECK(((RADIO_TEST_PATTERN << 16) | (RADIO_TEST_PATTERN >> 16)) == WIRE_REPLY, "pattern on the wire");
}

static void test_one_read(void) {
    Model m;
    fresh(&m, 0, false);
    m.reg_on = true;
    m.host_drive = false;
    uint32_t v = radio_id_read_test(&k_model, &m);
    CHECK(v == RADIO_TEST_PATTERN, "one read: 0x%08x", (unsigned)v);
    CHECK(m.cmd_in == WIRE_CMD, "command on the wire 0x%08x", (unsigned)m.cmd_in);
    CHECK(m.bit == 64, "64 rising edges (32 command, 32 reply), got %d", m.bit);
    CHECK(m.cs && !m.clk && !m.host_drive, "CS high, clock low, data released after a read");
    check_clean(&m, "one read");
}

static void test_check(const char *what, int ready_ms, bool idle, bool want) {
    Model m;
    fresh(&m, ready_ms, idle);
    bool ok = radio_id_check(&k_model, &m);
    CHECK(ok == want, "%s: answered %d, expected %d", what, ok, want);
    CHECK(m.power_ons == 1, "%s: one power-on, got %d", what, m.power_ons);
    CHECK(m.on_gap_us >= 10000u, "%s: WL_REG_ON low %llu us before power-on", what,
          (unsigned long long)m.on_gap_us);
    CHECK(m.strap_low, "%s: data held low across the power-on edge", what);
    CHECK(!m.reg_on && m.cs && !m.clk && !m.host_drive, "%s: radio off, CS high, clock low, data released", what);
    CHECK(m.reads >= 1 && m.reads <= (int)RADIO_ID_TRIES, "%s: %d reads", what, m.reads);
    if (want) CHECK(m.answers == 1, "%s: stops at the first answer (%d answered)", what, m.answers);
    if (!want) CHECK(m.reads == (int)RADIO_ID_TRIES, "%s: every try used, %d", what, m.reads);
    check_clean(&m, what);
    printf("  %-40s %s after %d reads, %.1f ms\n", what, ok ? "answered" : "no answer", m.reads,
           (double)m.t_us / 1000.0);
}

int main(void) {
    test_words();
    test_one_read();
    test_check("radio ready at 50 ms", 50, false, true);
    test_check("radio ready at 120 ms (retries)", 120, false, true);
    test_check("radio ready at 270 ms (late)", 270, false, true);
    test_check("radio ready at 400 ms (too late)", 400, false, false);
    test_check("no radio, data wire pulled low", -1, false, false);
    test_check("no radio, data wire high (VBUS sense)", -1, true, false);
    return test_summary("radio_id_test");
}
