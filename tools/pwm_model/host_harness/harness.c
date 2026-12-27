// Host harness: the unmodified audio_pwm_multi.c compiled against fake registers (stubs/fake_hw.h),
// with scenario tests in main(). Build and run with tools/pwm_model/test_host_harness.py.
#include "fake_hw.h"
#include "audio_pwm_multi.c"

// pwm_mod.c is built with -Dpwm_mod_run=pwm_mod_run_real; the wrapper below adds checks and cost.
void pwm_mod_run_real(const pwm_mod_cfg_t *cfg, pwm_mod_ch_t ch[2], const int32_t *ring, uint32_t mask,
                      uint32_t ring_frame, bool swap, uint32_t *fifo, uint32_t fifo_word, uint32_t n);

#define MAXI PICO_AUDIO_PWM_MAX_INSTANCES
#define PIN_HIZ (-2)
#define PIN_HIGH (-1)
#define PIN_OTHER (-3)
#define INF 1e300

pwm_hw_t fake_pwm_hw;
dma_hw_t fake_dma_hw;
dma_debug_hw_t fake_dma_debug_hw;
timer_hw_t fake_timer_hw;
systick_hw_t fake_systick_hw;

// ===================================================================== simulated time
static double g_now;      // ps
static double g_cycles;   // sys cycles since reset
static double g_ppm;      // sys clock trim against the 1 MHz timer (soft VCXO)

static double cyc_ps(void) { return 1e12 / ((double)FAKE_SYS_HZ * (1.0 + g_ppm * 1e-6)); }
static uint64_t now_us64(void) { return (uint64_t)(g_now / 1e6); }
static double now_us(void) { return g_now / 1e6; }

// ===================================================================== knobs and counters
static double g_cost_frame_cyc, g_cost_pulse_cyc, g_cost_mult, g_seg_extra_us, g_cost_sample_us, g_cost_timer_us;
static double g_jump_on_touch_us, g_jump_after_touch_us, g_jump_now_us;
static int g_jump_pass;
static bool g_core1_parked;
static double g_core1_block_until;
static double g_spin_us;

static uint32_t g_viol, g_viol_first_i, g_viol_first_w, g_viol_first_f;
static uint32_t g_map_bad, g_consumed_bad, g_play_mismatch, g_abs_idx_mismatch;
static uint32_t g_abort_enabled, g_abort_count, g_credit_bursts, g_claim_errors;
static uint32_t g_alarm_writes, g_alarm_fires, g_seg_late, g_cleared_pending, g_diff_words;
static double g_max_run_cost_us;

// ===================================================================== PWM slice model
typedef struct {
    bool running;
    uint32_t p;            // cycles since the last wrap (valid while frozen)
    double next_wrap;      // ps (valid while running)
    uint32_t latched_cc, top_latched;
    uint32_t ctr_shadow;
    uint32_t last_ctr_write;
    bool ctr_written;
} slice_model_t;
static slice_model_t sm[NUM_PWM_SLICES];

static uint32_t sl_period(const slice_model_t *m) { return 2u * (m->top_latched + 1u); }
static uint32_t sl_ctr(const slice_model_t *m, uint32_t p) {
    return p <= m->top_latched ? p : 2u * m->top_latched + 1u - p;
}
static uint32_t sl_cur_p(const slice_model_t *m) {
    if (!m->running) return m->p;
    uint32_t per = sl_period(m);
    double left = (m->next_wrap - g_now) / cyc_ps();
    uint32_t pl = (uint32_t)ceil(left - 1e-6);
    if (pl > per) pl = per;
    if (pl == 0) pl = per;
    return per - pl;
}

// ===================================================================== GPIO model and pin log
typedef struct {
    gpio_function_t fn;
    uint outover, oeover;
    bool dir_out;
} gpio_model_t;
static gpio_model_t gm[NUM_BANK0_GPIOS];

static int pin_level(uint pin) {
    const gpio_model_t *g = &gm[pin];
    bool oe = g->oeover == GPIO_OVERRIDE_HIGH ? true
            : g->oeover == GPIO_OVERRIDE_LOW  ? false
            : (g->fn == GPIO_FUNC_PWM || (g->fn == GPIO_FUNC_SIO && g->dir_out));
    if (!oe) return PIN_HIZ;
    if (g->outover == GPIO_OVERRIDE_LOW) return 0;
    if (g->outover == GPIO_OVERRIDE_HIGH) return PIN_HIGH;
    if (g->fn != GPIO_FUNC_PWM) return PIN_OTHER;
    const slice_model_t *m = &sm[pwm_gpio_to_slice_num(pin)];
    uint32_t duty = (m->latched_cc >> (16u * (pin & 1u))) & 0xFFFFu;
    if (!m->running) return fake_pwm_hw.slice[pwm_gpio_to_slice_num(pin)].ctr < duty ? PIN_HIGH : 0;
    return (int)duty;
}

typedef struct {
    double t;
    int lvl;
} pev_t;
static pev_t *g_plog[NUM_BANK0_GPIOS];
static size_t g_pn[NUM_BANK0_GPIOS], g_pcap[NUM_BANK0_GPIOS];
static uint g_track[16];
static int g_ntrack;

static void track_pin(uint pin) { g_track[g_ntrack++] = pin; }

static void observe_pins(void) {
    for (int i = 0; i < g_ntrack; i++) {
        uint pin = g_track[i];
        int l = pin_level(pin);
        if (g_pn[pin] && g_plog[pin][g_pn[pin] - 1].lvl == l) continue;
        if (g_pn[pin] == g_pcap[pin]) {
            g_pcap[pin] = g_pcap[pin] ? 2 * g_pcap[pin] : 1024;
            g_plog[pin] = realloc(g_plog[pin], g_pcap[pin] * sizeof(pev_t));
        }
        g_plog[pin][g_pn[pin]++] = (pev_t){now_us(), l};
    }
}

// ===================================================================== DMA model
typedef struct {
    bool busy, claimed;
    uintptr_t rd, wr;
    uint32_t count, reload;
    uint32_t abs;          // absolute word index of the next fetch, FIFO word coordinates
    bool abs_valid;
} dma_model_t;
static dma_model_t dm[NUM_DMA_CHANNELS];

typedef struct {
    bool dev_on, dev_found;
    uint32_t dev_expect, dev_abs, dev_val;
    bool hold_on;
    uint32_t hold_expect, hold_bad, hold_n;
    bool ramp_on, ramp_nz;
    int ramp_state;
    uint32_t ramp_prev, ramp_max_step, ramp_half, ramp_silence;
    uint32_t ramp_bad_dec, ramp_bad_over, ramp_bad_halves, ramp_first_nz, ramp_reach, ramp_after_n, ramp_after_bad;
    uint32_t first_val;
    bool first_seen;
} watch_t;
static watch_t g_w[NUM_DMA_CHANNELS];

static void on_fetch(uint ch, uint32_t v, uint32_t idx) {
    dma_model_t *d = &dm[ch];
    watch_t *w = &g_w[ch];
    if (d->abs_valid && (d->abs & PWM_FIFO_MASK) != idx) g_abs_idx_mismatch++;
    if (!w->first_seen) { w->first_seen = true; w->first_val = v; }
    if (w->dev_on && !w->dev_found && v != w->dev_expect) {
        w->dev_found = true;
        w->dev_abs = d->abs;
        w->dev_val = v;
    }
    if (w->hold_on) {
        w->hold_n++;
        if (v != w->hold_expect) w->hold_bad++;
    }
    if (w->ramp_on) {
        uint32_t lo = v & 0xFFFFu, hi = v >> 16;
        if (w->ramp_state == 0) {
            if (lo != hi) w->ramp_bad_halves++;
            if (lo < w->ramp_prev) w->ramp_bad_dec++;
            if (lo > w->ramp_half) w->ramp_bad_over++;
            if (lo >= w->ramp_prev && lo - w->ramp_prev > w->ramp_max_step) w->ramp_max_step = lo - w->ramp_prev;
            if (lo && !w->ramp_nz) { w->ramp_nz = true; w->ramp_first_nz = d->abs; }
            if (v == w->ramp_silence) { w->ramp_state = 1; w->ramp_reach = d->abs; }
            w->ramp_prev = lo;
        } else {
            w->ramp_after_n++;
            if (v != w->ramp_silence) w->ramp_after_bad++;
        }
    }
    d->abs++;
}

static void dma_trigger(uint ch);

static void dma_transfer(uint ch) {
    dma_model_t *d = &dm[ch];
    uint32_t ctrl = fake_dma_hw.ch[ch].al1_ctrl;
    uint32_t v = *(volatile uint32_t *)d->rd;
    if (((ctrl >> 15) & 0x3Fu) != DREQ_FORCE) on_fetch(ch, v, (uint32_t)((d->rd >> 2) & PWM_FIFO_MASK));
    int tgt = -1;
    for (uint x = 0; x < NUM_DMA_CHANNELS; x++)
        if (d->wr == (uintptr_t)&fake_dma_hw.ch[x].al1_transfer_count_trig) tgt = (int)x;
    if (ctrl & (1u << 4)) {
        uint32_t ring = (ctrl >> 6) & 0xFu;
        if (ring && !((ctrl >> 10) & 1u)) {
            uintptr_t mask = ((uintptr_t)1 << ring) - 1u;
            d->rd = (d->rd & ~mask) | ((d->rd + 4u) & mask);
        } else {
            d->rd += 4u;
        }
    }
    if (ctrl & (1u << 5)) d->wr += 4u;
    fake_dma_hw.ch[ch].read_addr = (uint32_t)d->rd;
    bool endless = PICO_RP2350 && (d->count >> 28) == 0xFu;
    if (!endless && --d->count == 0) d->busy = false;
    if (tgt >= 0) {
        fake_dma_hw.ch[tgt].al1_transfer_count_trig = v;
        dm[tgt].reload = v;
        dma_trigger((uint)tgt);
    } else {
        *(volatile uint32_t *)d->wr = v;
    }
    if (!endless && d->count == 0) {
        uint32_t chain = (ctrl >> 11) & 0xFu;
        if (chain != ch) dma_trigger(chain);
    }
}

static void dma_trigger(uint ch) {
    dma_model_t *d = &dm[ch];
    uint32_t ctrl = fake_dma_hw.ch[ch].al1_ctrl;
    d->busy = true;
    d->count = d->reload;
    if (((ctrl >> 15) & 0x3Fu) == DREQ_FORCE) {
        while (d->busy) dma_transfer(ch);
        return;
    }
    while (d->busy && fake_dma_debug_hw.ch[ch].dbg_ctdreq) {
        fake_dma_debug_hw.ch[ch].dbg_ctdreq--;
        g_credit_bursts++;
        dma_transfer(ch);
    }
}

static void dma_dreq(uint dreq) {
    for (uint ch = 0; ch < NUM_DMA_CHANNELS; ch++) {
        uint32_t ctrl = fake_dma_hw.ch[ch].al1_ctrl;
        if (!(ctrl & 1u) || ((ctrl >> 15) & 0x3Fu) != dreq) continue;
        if (dm[ch].busy) dma_transfer(ch);
        else if (fake_dma_debug_hw.ch[ch].dbg_ctdreq < 63u) fake_dma_debug_hw.ch[ch].dbg_ctdreq++;
    }
}

static void dma_abort_model(uint ch) {
    g_abort_count++;
    for (uint i = 0; i < pwm_instance_count; i++)
        if (pwm_instances[i]->dma_channel == ch && pwm_instances[i]->enabled) g_abort_enabled++;
    dm[ch].busy = false;
}

// ===================================================================== timer and NVIC model
static bool al_claimed[NUM_FAKE_ALARMS], al_armed[NUM_FAKE_ALARMS];
static uint32_t al_target[NUM_FAKE_ALARMS];
static uint32_t tm_raw;
static bool tm_pend_alarm, tm_pend_armed, tm_pend_intr, g_alarm_touched;
static bool nvic_pending[NUM_FAKE_IRQS], nvic_enabled[NUM_FAKE_IRQS];
static irq_handler_t nvic_handler[NUM_FAKE_IRQS];

static double alarm_fire_ps(uint a) {
    if (!al_claimed[a] || !al_armed[a]) return INF;
    uint64_t nu = now_us64();
    uint32_t d = al_target[a] - (uint32_t)nu;
    if (d == 0 || d > 0x80000000u) return INF;   // equality match: a passed target never fires
    return (double)(nu + d) * 1e6;
}

static void sync_timer(void) {
    if (tm_pend_armed) {
        uint32_t m = fake_timer_hw.armed_arr[0];
        for (uint a = 0; a < NUM_FAKE_ALARMS; a++)
            if (m & (1u << a)) al_armed[a] = false;
        fake_timer_hw.armed_arr[0] = 0;
        tm_pend_armed = false;
    }
    if (tm_pend_intr) {
        tm_raw &= ~fake_timer_hw.intr_arr[0];
        fake_timer_hw.intr_arr[0] = 0;
        tm_pend_intr = false;
    }
    if (tm_pend_alarm) {
        for (uint a = 0; a < NUM_FAKE_ALARMS; a++) {
            if (!al_claimed[a]) continue;
            al_target[a] = fake_timer_hw.alarm_arr[0][a];
            al_armed[a] = true;
        }
        g_alarm_writes++;
        tm_pend_alarm = false;
    }
    fake_timer_hw.timerawl_arr[0] = (uint32_t)now_us64();
}

static void sync_slices(void) {
    for (uint s = 0; s < NUM_PWM_SLICES; s++) {
        slice_model_t *m = &sm[s];
        uint32_t p = sl_cur_p(m);
        if (fake_pwm_hw.slice[s].ctr != m->ctr_shadow) {
            uint32_t c = fake_pwm_hw.slice[s].ctr;
            m->last_ctr_write = c;
            m->ctr_written = true;
            if (c > m->top_latched) c = m->top_latched;
            p = p <= m->top_latched ? c : 2u * m->top_latched + 1u - c;
            if (m->running) m->next_wrap = g_now + (double)(sl_period(m) - p) * cyc_ps();
        }
        bool en = (fake_pwm_hw.en >> s) & 1u;
        if (en && !m->running) {
            m->running = true;
            m->next_wrap = g_now + (double)(sl_period(m) - p) * cyc_ps();
        } else if (!en && m->running) {
            m->running = false;
        }
        if (!m->running) {
            m->latched_cc = fake_pwm_hw.slice[s].cc;
            m->top_latched = fake_pwm_hw.slice[s].top;
            if (p >= sl_period(m)) p = 0;
        }
        m->p = p;
        uint32_t c = sl_ctr(m, p);
        fake_pwm_hw.slice[s].ctr = c;
        m->ctr_shadow = c;
    }
}

static void sync_dma(void) {
    uint32_t m = fake_dma_hw.abort;
    if (m) {
        fake_dma_hw.abort = 0;
        for (uint ch = 0; ch < NUM_DMA_CHANNELS; ch++)
            if (m & (1u << ch)) dma_abort_model(ch);
    }
    for (uint ch = 0; ch < NUM_DMA_CHANNELS; ch++)
        fake_dma_hw.ch[ch].ctrl_trig_arr[0] = fake_dma_hw.ch[ch].al1_ctrl | (dm[ch].busy ? DMA_CH0_CTRL_TRIG_BUSY_BITS : 0u);
}

static void sync_all(void) {
    sync_timer();
    sync_dma();
    sync_slices();
}

static void move_time(double t) {
    g_cycles += (t - g_now) / cyc_ps();
    g_now = t;
    if (fake_systick_hw.csr & 1u) fake_systick_hw.cvr = 0xFFFFFFu - ((uint32_t)(uint64_t)g_cycles & 0xFFFFFFu);
}

static void slice_wrap(uint s) {
    slice_model_t *m = &sm[s];
    m->latched_cc = fake_pwm_hw.slice[s].cc;
    m->top_latched = fake_pwm_hw.slice[s].top;
    m->next_wrap += (double)sl_period(m) * cyc_ps();
    dma_dreq(DREQ_PWM_WRAP0 + s);
}

// Advances simulated time, running slice wraps, DMA and alarms. True if it stopped on a new IRQ.
static bool advance_to(double t_end, bool stop_on_irq) {
    sync_all();
    for (;;) {
        double te = t_end;
        bool ev = false;
        for (uint s = 0; s < NUM_PWM_SLICES; s++)
            if (sm[s].running && sm[s].next_wrap <= te) { te = sm[s].next_wrap; ev = true; }
        for (uint a = 0; a < NUM_FAKE_ALARMS; a++) {
            double ft = alarm_fire_ps(a);
            if (ft <= te) { te = ft; ev = true; }
        }
        if (!ev) { if (t_end > g_now) move_time(t_end); break; }
        if (te > g_now) move_time(te);
        bool wrapped = false;
        for (uint s = 0; s < NUM_PWM_SLICES; s++)
            if (sm[s].running && sm[s].next_wrap <= g_now + 0.5) { slice_wrap(s); wrapped = true; }
        if (wrapped) observe_pins();
        bool irq = false;
        for (uint a = 0; a < NUM_FAKE_ALARMS; a++) {
            if (al_claimed[a] && al_armed[a] && (uint32_t)now_us64() == al_target[a]) {
                al_armed[a] = false;
                tm_raw |= 1u << a;
                g_alarm_fires++;
                if (fake_timer_hw.inte & (1u << a)) { nvic_pending[a] = true; irq = true; }
            }
        }
        if (irq && stop_on_irq) { sync_timer(); return true; }
    }
    sync_timer();
    return false;
}

// ===================================================================== pump instrumentation
static bool g_in_pump;
static uint32_t g_shadow[MAXI][PWM_FIFO_WORDS];
static bool g_sample_pending[NUM_DMA_CHANNELS];
static uint32_t g_sample_abs[NUM_DMA_CHANNELS];

typedef struct {
    double start_us, end_us;
    int first_slot;
    uint32_t rr_after, target_before, target_after, slot_mask;
} pass_rec_t;
#define MAX_PASS 65536
static pass_rec_t g_pass[MAX_PASS];
static int g_npass;
static bool g_rec;
static double g_pass_start_us;
static uint32_t g_pass_start_read;
static bool g_pass_first_read;

static audio_pwm_instance_t *inst_by_ch(uint ch) {
    for (uint i = 0; i < pwm_instance_count; i++)
        if (pwm_instances[i]->dma_channel == ch) return pwm_instances[i];
    return NULL;
}

// Pump writes happen between hooks, while DMA is frozen. A changed word's target is the one ahead
// of the pump's play estimate; it must not already be fetched.
static void fifo_diff_check(void) {
    for (uint k = 0; k < pwm_instance_count; k++) {
        audio_pwm_instance_t *inst = pwm_instances[k];
        uint idx = inst->instance_index, ch = inst->dma_channel;
        uint32_t *f = pwm_fifo_store[idx];
        if (!memcmp(f, g_shadow[idx], sizeof g_shadow[idx])) continue;
        bool chk = dm[ch].abs_valid && dm[ch].busy;
        uint32_t F = dm[ch].abs, pe = inst->fs.play.words;
        for (uint32_t i = 0; i < PWM_FIFO_WORDS; i++) {
            if (f[i] == g_shadow[idx][i]) continue;
            g_shadow[idx][i] = f[i];
            if (!chk) continue;
            g_diff_words++;
            uint32_t w = pe + 1u + ((i - (pe + 1u)) & PWM_FIFO_MASK);
            if ((int32_t)(w - F) < 0) {
                if (!g_viol) { g_viol_first_i = i; g_viol_first_w = w; g_viol_first_f = F; }
                g_viol++;
            }
        }
    }
}

static void pump_hook(void) {
    if (!g_in_pump) return;
    fifo_diff_check();
    for (uint ch = 0; ch < NUM_DMA_CHANNELS; ch++) {
        if (!g_sample_pending[ch]) continue;
        g_sample_pending[ch] = false;
        audio_pwm_instance_t *inst = inst_by_ch(ch);
        if (inst && dm[ch].abs_valid && inst->fs.play.words != g_sample_abs[ch]) g_play_mismatch++;
    }
}

static void dispatch(uint irq) {
    nvic_pending[irq] = false;
    g_in_pump = true;
    memcpy(g_shadow, pwm_fifo_store, sizeof g_shadow);
    g_pass_start_us = now_us();
    g_pass_first_read = true;
    pass_rec_t rec = {now_us(), 0, -1, 0, pump_target, 0, 0};
    if (g_rec && g_npass < MAX_PASS) g_pass[g_npass] = rec;
    nvic_handler[irq]();
    pump_hook();
    g_in_pump = false;
    if (g_rec && g_npass < MAX_PASS) {
        g_pass[g_npass].end_us = now_us();
        g_pass[g_npass].rr_after = pump_rr;
        g_pass[g_npass].target_after = pump_target;
        g_npass++;
    }
    if (tm_raw & fake_timer_hw.inte & (1u << irq)) nvic_pending[irq] = true;
}

static void try_dispatch(void) {
    if (g_in_pump) return;
    for (bool again = true; again;) {
        again = false;
        if (g_core1_parked || g_now < g_core1_block_until) return;
        for (uint irq = 0; irq < NUM_FAKE_IRQS; irq++) {
            if (nvic_pending[irq] && nvic_enabled[irq] && nvic_handler[irq]) {
                dispatch(irq);
                again = true;
            }
        }
    }
}

// Core 0 waits `us` while Core 1 serves the pump.
static void sim_us(double us) {
    double t_end = g_now + us * 1e6;
    for (;;) {
        try_dispatch();
        if (g_now >= t_end) break;
        double lim = t_end;
        if (!g_core1_parked && g_core1_block_until > g_now && g_core1_block_until < lim) lim = g_core1_block_until;
        advance_to(lim, true);
    }
}

// ===================================================================== SDK stub implementations
void tight_loop_contents(void) {
    if (g_in_pump) { advance_to(g_now + 1e5, false); return; }
    sim_us(g_spin_us);
}
uint32_t save_and_disable_interrupts(void) { return 0; }
void restore_interrupts(uint32_t status) { (void)status; }
uint32_t clock_get_hz(enum clock_index clk) { (void)clk; return FAKE_SYS_HZ; }

void pwm_init(uint slice, pwm_config *c, bool start) {
    sync_all();
    slice_model_t *m = &sm[slice];
    fake_pwm_hw.en &= ~(1u << slice);
    sync_slices();
    fake_pwm_hw.slice[slice].csr = c->csr;
    fake_pwm_hw.slice[slice].div = c->div;
    fake_pwm_hw.slice[slice].top = c->top;
    fake_pwm_hw.slice[slice].cc = 0;
    fake_pwm_hw.slice[slice].ctr = 0;
    m->p = 0;
    m->ctr_shadow = 0;
    m->top_latched = c->top;
    m->latched_cc = 0;
    if (start) fake_pwm_hw.en |= 1u << slice;
    sync_slices();
}

void gpio_set_function(uint gpio, gpio_function_t fn) { sync_all(); gm[gpio].fn = fn; observe_pins(); }
gpio_function_t gpio_get_function(uint gpio) { return gm[gpio].fn; }
void gpio_disable_pulls(uint gpio) { (void)gpio; }
void gpio_set_oeover(uint gpio, uint value) { sync_all(); gm[gpio].oeover = value; observe_pins(); }
void gpio_set_outover(uint gpio, uint value) { sync_all(); gm[gpio].outover = value; observe_pins(); }
void gpio_set_dir(uint gpio, bool out) { sync_all(); gm[gpio].dir_out = out; observe_pins(); }

void dma_channel_set_config(uint ch, const dma_channel_config *c, bool trigger) {
    sync_all();
    fake_dma_hw.ch[ch].al1_ctrl = c->ctrl;
    if (trigger) dma_trigger(ch);
}
void dma_channel_set_write_addr(uint ch, volatile void *addr, bool trigger) {
    sync_all();
    dm[ch].wr = (uintptr_t)addr;
    fake_dma_hw.ch[ch].write_addr = (uint32_t)(uintptr_t)addr;
    if (trigger) dma_trigger(ch);
}
void dma_channel_set_read_addr(uint ch, const volatile void *addr, bool trigger) {
    sync_all();
    dm[ch].rd = (uintptr_t)addr;
    fake_dma_hw.ch[ch].read_addr = (uint32_t)(uintptr_t)addr;
    if (trigger) dma_trigger(ch);
}
void dma_channel_set_trans_count(uint ch, uint32_t count, bool trigger) {
    sync_all();
    dm[ch].reload = count;
    if (trigger) dma_trigger(ch);
}
void dma_channel_configure(uint ch, const dma_channel_config *c, volatile void *write_addr,
                           const volatile void *read_addr, uint count, bool trigger) {
    dma_channel_set_config(ch, c, false);
    dma_channel_set_write_addr(ch, write_addr, false);
    dma_channel_set_read_addr(ch, read_addr, false);
    dma_channel_set_trans_count(ch, count, trigger);
}
void dma_channel_abort(uint ch) { sync_all(); dma_abort_model(ch); }
void dma_channel_claim(uint ch) { if (dm[ch].claimed) g_claim_errors++; dm[ch].claimed = true; }
void dma_channel_unclaim(uint ch) { if (!dm[ch].claimed) g_claim_errors++; dm[ch].claimed = false; }

dma_channel_hw_t *dma_channel_hw_addr(uint ch) {
    sync_all();
    if (g_in_pump) {
        pump_hook();
        if (g_cost_sample_us > 0) advance_to(g_now + g_cost_sample_us * 1e6, false);
        g_sample_abs[ch] = dm[ch].abs;
        g_sample_pending[ch] = true;
    }
    return &fake_dma_hw.ch[ch];
}

void irq_set_exclusive_handler(uint num, irq_handler_t handler) {
    if (nvic_handler[num]) g_claim_errors++;
    nvic_handler[num] = handler;
}
void irq_remove_handler(uint num, irq_handler_t handler) {
    sync_all();
    if (nvic_handler[num] != handler) g_claim_errors++;
    nvic_handler[num] = NULL;
}
void irq_set_priority(uint num, uint8_t prio) { (void)num; (void)prio; }
void irq_set_enabled(uint num, bool enabled) { sync_all(); nvic_enabled[num] = enabled; }
void irq_clear(uint num) {
    sync_all();
    if (nvic_pending[num]) g_cleared_pending++;
    nvic_pending[num] = false;
}

int hardware_alarm_claim_unused(bool required) {
    (void)required;
    for (uint a = 0; a < NUM_FAKE_ALARMS; a++)
        if (!al_claimed[a]) { al_claimed[a] = true; return (int)a; }
    return -1;
}
uint hardware_alarm_get_irq_num(uint alarm_num) { return alarm_num; }
void hardware_alarm_unclaim(uint alarm_num) {
    if (!al_claimed[alarm_num]) g_claim_errors++;
    al_claimed[alarm_num] = false;
    al_armed[alarm_num] = false;
}

uint32_t time_us_32(void) { sync_all(); pump_hook(); return (uint32_t)now_us64(); }
uint64_t time_us_64(void) { sync_all(); pump_hook(); return now_us64(); }

int fake_timer_touch(int what) {
    sync_all();
    if (what == FAKE_TOUCH_ALARM) {
        if (g_jump_on_touch_us > 0) {
            double j = g_jump_on_touch_us;
            g_jump_on_touch_us = 0;
            advance_to(g_now + j * 1e6, false);
            g_jump_now_us = now_us();
            g_jump_pass = g_npass;
        }
        tm_pend_alarm = true;
        g_alarm_touched = true;
    } else if (what == FAKE_TOUCH_ARMED) {
        tm_pend_armed = true;
    } else {
        tm_pend_intr = true;
    }
    return 0;
}

int fake_timer_read(void) {
    sync_all();
    pump_hook();
    if (g_in_pump && g_cost_timer_us > 0) advance_to(g_now + g_cost_timer_us * 1e6, false);
    if (g_jump_after_touch_us > 0 && g_alarm_touched) {
        double j = g_jump_after_touch_us;
        g_jump_after_touch_us = 0;
        advance_to(g_now + j * 1e6, false);
        g_jump_now_us = now_us();
        g_jump_pass = g_npass;
    }
    g_alarm_touched = false;
    sync_timer();
    if (g_in_pump && g_pass_first_read) {
        g_pass_first_read = false;
        g_pass_start_read = fake_timer_hw.timerawl_arr[0];
    }
    return 0;
}

int fake_dma_ctrl_read(void) {
    sync_all();
    return 0;
}

// ===================================================================== slots and producer
enum { GEN_SILENCE, GEN_TONE, GEN_IMPULSE };
typedef struct {
    audio_pwm_instance_t inst;
    int32_t ring[PICO_AUDIO_PWM_RING_FRAMES * 2u];
    bool prod;
    uint32_t target;
    int gen;
    uint32_t imp_frame;
} slot_t;
static slot_t S[MAXI];

void pwm_mod_run(const pwm_mod_cfg_t *cfg, pwm_mod_ch_t ch[2], const int32_t *ring, uint32_t mask,
                 uint32_t ring_frame, bool swap, uint32_t *fifo, uint32_t fifo_word, uint32_t n) {
    for (int i = 0; i < MAXI; i++) {
        audio_pwm_instance_t *inst = &S[i].inst;
        if (inst->fifo != fifo) continue;
        if (fifo_word != (ring_frame - inst->off.d) * inst->cfg.k - inst->off.n) g_map_bad++;
        if (g_in_pump) {
            double el = now_us() - (double)g_pass_start_read;
            if (el >= PWM_PUMP_BUDGET_US + 1.0 + g_cost_sample_us + 2.0 * g_cost_timer_us) g_seg_late++;
            if (g_rec && g_npass < MAX_PASS) {
                if (g_pass[g_npass].first_slot < 0) g_pass[g_npass].first_slot = i;
                g_pass[g_npass].slot_mask |= 1u << i;
            }
        }
        break;
    }
    if (g_in_pump) {
        pump_hook();
        double us = (g_cost_frame_cyc + g_cost_pulse_cyc * cfg->k) * n * g_cost_mult / (FAKE_SYS_HZ / 1e6) + g_seg_extra_us;
        if (us > g_max_run_cost_us) g_max_run_cost_us = us;
        advance_to(g_now + us * 1e6, false);
    }
    pwm_mod_run_real(cfg, ch, ring, mask, ring_frame, swap, fifo, fifo_word, n);
}

static bool h_setup(int i, uint32_t fs, int level, uint pin_l) {
    audio_pwm_config_t cfg = {(uint8_t)pin_l, (uint8_t)(pin_l + 1u), (uint8_t)i, (uint8_t)(8 + i), (uint8_t)level, S[i].ring};
    S[i].target = 96;
    return audio_pwm_setup(&S[i].inst, fs, &cfg);
}

static void h_mark(int i) {
    audio_pwm_instance_t *inst = &S[i].inst;
    dma_model_t *d = &dm[inst->dma_channel];
    d->abs = inst->consumed.words;
    d->abs_valid = true;
    if (((d->rd >> 2) & PWM_FIFO_MASK) != (inst->consumed.words & PWM_FIFO_MASK)) g_abs_idx_mismatch++;
}

static void h_start(int n) {
    audio_pwm_instance_t *l[MAXI];
    for (int i = 0; i < n; i++) l[i] = &S[i].inst;
    audio_pwm_enable_sync(l, (uint)n);
    for (int i = 0; i < n; i++) h_mark(i);
}

static void sample(slot_t *s, uint32_t f, int32_t *l, int32_t *r) {
    *l = *r = 0;
    if (s->gen == GEN_TONE) {
        double fs = (double)s->inst.freq;
        *l = (int32_t)(4194304.0 * sin(2.0 * M_PI * 1000.0 * f / fs));
        *r = (int32_t)(4194304.0 * sin(2.0 * M_PI * 1500.0 * f / fs));
    } else if (s->gen == GEN_IMPULSE && f == s->imp_frame) {
        *l = *r = 4194304;
    }
}

static void producer_tick(void) {
    for (int i = 0; i < MAXI; i++) {
        slot_t *s = &S[i];
        audio_pwm_instance_t *inst = &s->inst;
        if (!inst->ring || !inst->enabled) continue;
        uint32_t c = audio_pwm_ring_consumed_frames(inst);
        dma_model_t *d = &dm[inst->dma_channel];
        if (d->abs_valid && d->busy && inst->consumed.words != d->abs) g_consumed_bad++;
        if (!s->prod) continue;
        // The group skip the firmware does after an underrun.
        int32_t behind = (int32_t)(c + inst->reader_lead_frames - inst->wr_frames);
        if (behind > 0) audio_pwm_ring_skip(inst, (uint32_t)behind + 8u);
        int32_t fill = (int32_t)(inst->wr_frames - c);
        if (fill >= (int32_t)s->target) continue;
        uint32_t n = s->target - (uint32_t)fill;
        int32_t l[512], r[512];
        for (uint32_t j = 0; j < n; j++) sample(s, inst->wr_frames + j, &l[j], &r[j]);
        audio_pwm_ring_write_s32(inst, l, r, n);
    }
}

static void run_ms(double ms) {
    double left = ms * 1000.0;
    while (left > 0) {
        double c = left < 125.0 ? left : 125.0;
        sim_us(c);
        producer_tick();
        left -= c;
    }
}

// ===================================================================== reset
static void h_reset(void) {
    if (pump_alarm >= 0) audio_pwm_pump_stop();
    pwm_instance_count = 0;
    memset(pwm_instances, 0, sizeof pwm_instances);
    pump_hold = 0;
    pump_busy = false;
    pump_target = 0;
    pump_rr = 0;
    pump_busy_us = 0;
    pump_busy_frac_cycles = 0;
    pump_cycles_per_us = 1;
    memset(pwm_fifo_store, 0, sizeof pwm_fifo_store);

    memset(&fake_pwm_hw, 0, sizeof fake_pwm_hw);
    memset(&fake_dma_hw, 0, sizeof fake_dma_hw);
    memset(&fake_dma_debug_hw, 0, sizeof fake_dma_debug_hw);
    memset(&fake_timer_hw, 0, sizeof fake_timer_hw);
    memset(&fake_systick_hw, 0, sizeof fake_systick_hw);
    memset(sm, 0, sizeof sm);
    memset(dm, 0, sizeof dm);
    memset(g_w, 0, sizeof g_w);
    memset(al_claimed, 0, sizeof al_claimed);
    memset(al_armed, 0, sizeof al_armed);
    memset(nvic_pending, 0, sizeof nvic_pending);
    memset(nvic_enabled, 0, sizeof nvic_enabled);
    memset(nvic_handler, 0, sizeof nvic_handler);
    memset(g_sample_pending, 0, sizeof g_sample_pending);
    tm_raw = 0;
    tm_pend_alarm = tm_pend_armed = tm_pend_intr = g_alarm_touched = false;
    for (uint p = 0; p < NUM_BANK0_GPIOS; p++) {
        gm[p] = (gpio_model_t){GPIO_FUNC_NULL, GPIO_OVERRIDE_NORMAL, GPIO_OVERRIDE_NORMAL, false};
        g_pn[p] = 0;
    }
    g_ntrack = 0;
    g_now = g_cycles = g_ppm = 0;

    g_cost_frame_cyc = 200;
    g_cost_pulse_cyc = 60;
    g_cost_mult = 1;
    g_seg_extra_us = 0;
    g_cost_sample_us = 0.3;
    g_cost_timer_us = 0;
    g_jump_on_touch_us = g_jump_after_touch_us = g_jump_now_us = 0;
    g_jump_pass = -1;
    g_core1_parked = false;
    g_core1_block_until = 0;
    g_spin_us = 1.0;
    g_viol = g_map_bad = g_consumed_bad = g_play_mismatch = g_abs_idx_mismatch = 0;
    g_abort_enabled = g_abort_count = g_credit_bursts = g_claim_errors = 0;
    g_alarm_writes = g_alarm_fires = g_seg_late = g_cleared_pending = g_diff_words = 0;
    g_max_run_cost_us = 0;
    g_npass = 0;
    g_rec = false;
    g_in_pump = false;
    memset(S, 0, sizeof S);
}

// ===================================================================== test helpers
static char g_msg[1024];
static uint32_t g_rate;
static int g_level;
static double g_p1, g_p2;

#define CHECK(cond, ...)                                     \
    do {                                                     \
        if (!(cond)) {                                       \
            snprintf(g_msg, sizeof g_msg, __VA_ARGS__);      \
            return false;                                    \
        }                                                    \
    } while (0)

static bool globals_ok(void) {
    CHECK(!g_viol, "%u pump writes onto fetched words (first idx %u target word %u, DMA at %u)", g_viol,
          g_viol_first_i, g_viol_first_w, g_viol_first_f);
    CHECK(!g_map_bad, "%u run segments broke frame f -> word f*K - n", g_map_bad);
    CHECK(!g_consumed_bad, "%u consumed reads differ from the DMA word count", g_consumed_bad);
    CHECK(!g_play_mismatch, "%u pump play samples differ from the DMA word count", g_play_mismatch);
    CHECK(!g_abs_idx_mismatch, "%u DMA fetches off the FIFO word coordinate", g_abs_idx_mismatch);
    CHECK(!g_abort_enabled, "%u DMA aborts while the instance was still enabled", g_abort_enabled);
    CHECK(!g_credit_bursts, "%u DMA transfers from stale DREQ credit", g_credit_bursts);
    CHECK(!g_claim_errors, "%u claim/unclaim errors", g_claim_errors);
    CHECK(!g_seg_late, "%u run segments started past the pass budget", g_seg_late);
    return true;
}

static const char *lvl_name(int l) { return l == 0 ? "low" : l == 1 ? "med" : "high"; }

static uint32_t half_of(const audio_pwm_instance_t *inst) { return inst->silence_word & 0xFFFFu; }

static bool start_running(int n, uint32_t fs, int level) {
    for (int i = 0; i < n; i++) CHECK(h_setup(i, fs, level, 2u + 2u * (uint)i), "setup slot %d failed", i);
    CHECK(audio_pwm_pump_start(), "pump start failed");
    sim_us(300);
    h_start(n);
    for (int i = 0; i < n; i++) S[i].prod = true;
    run_ms(AUDIO_PWM_RAMP_MS + 8.0);
    for (int i = 0; i < n; i++) CHECK(S[i].inst.mode == AUDIO_PWM_MODE_RUN, "slot %d not in run mode", i);
    return true;
}

// Pin log from t_from: no static high or other drive, steps at most max_step, and 0 before release.
static bool pin_ramp_check(uint pin, double t_from, bool expect_release, int min_start, int max_step) {
    size_t n = g_pn[pin], i = 0;
    pev_t *e = g_plog[pin];
    int prev = -100;
    while (i < n && e[i].t <= t_from) prev = e[i++].lvl;
    CHECK(prev >= min_start, "pin %u: level %d at the stop, expected a hold of at least %d", pin, prev, min_start);
    int worst = 0;
    bool released = false;
    for (; i < n; i++) {
        int l = e[i].lvl;
        CHECK(l != PIN_HIGH && l != PIN_OTHER, "pin %u: static high or foreign drive at %.1f us", pin, e[i].t);
        if (l == PIN_HIZ) {
            CHECK(prev == 0, "pin %u: released at duty %d (step to high-Z) at %.1f us", pin, prev, e[i].t);
            released = true;
            break;
        }
        int step = abs(l - prev);
        if (step > worst) worst = step;
        CHECK(step <= max_step, "pin %u: duty step %d -> %d at %.1f us", pin, prev, l, e[i].t);
        prev = l;
    }
    if (expect_release) CHECK(released, "pin %u: never released", pin);
    else CHECK(!released && prev == 0, "pin %u: ended at %d, expected muxed and low", pin, prev);
    return true;
}

static bool impulse_check(int i, const char *when) {
    slot_t *s = &S[i];
    audio_pwm_instance_t *inst = &s->inst;
    uint ch = inst->dma_channel;
    uint32_t f0 = inst->wr_frames + 8u;
    s->gen = GEN_IMPULSE;
    s->imp_frame = f0;
    g_w[ch].dev_on = true;
    g_w[ch].dev_found = false;
    g_w[ch].dev_expect = inst->silence_word;
    run_ms(4);
    g_w[ch].dev_on = false;
    s->gen = GEN_SILENCE;
    CHECK(g_w[ch].dev_found, "%s: impulse at frame %u never reached the DMA", when, f0);
    uint32_t want = (f0 - inst->off.d) * inst->cfg.k - inst->off.n;
    CHECK(g_w[ch].dev_abs == want, "%s: impulse frame %u played from word %u, expected %u (K %u n %u)", when, f0,
          g_w[ch].dev_abs, want, inst->cfg.k, inst->off.n);
    return true;
}

// ===================================================================== tests
static bool t_setup_pins_low(void) {
    uint32_t rates[3] = {44100, 48000, 96000};
    for (int r = 0; r < 3; r++) {
        h_reset();
        track_pin(2);
        track_pin(3);
        observe_pins();
        CHECK(h_setup(0, rates[r], PWM_LEVEL_MEDIUM, 2), "setup failed");
        audio_pwm_instance_t *inst = &S[0].inst;
        sim_us(1000);
        CHECK(audio_pwm_pump_start(), "pump start");
        sim_us(500);
        audio_pwm_instance_t *l[1] = {inst};
        uint32_t mask = audio_pwm_enable_sync_prepare(l, 1);
        CHECK(mask == 1u << inst->slice, "prepare mask %x", mask);
        sim_us(100);
        CHECK(pin_level(2) == 0 && pin_level(3) == 0, "pins %d %d, expected driven low before the start",
              pin_level(2), pin_level(3));
        CHECK(dm[0].abs == 0, "DMA moved before the synchronized start");
        double t_start = now_us();
        audio_pwm_enable_sync_start(mask, NULL, 0);
        h_mark(0);
        S[0].prod = true;
        run_ms(AUDIO_PWM_RAMP_MS + 5.0);
        for (uint pin = 2; pin <= 3; pin++) {
            pev_t *e = g_plog[pin];
            size_t i = 0;
            while (i < g_pn[pin] && e[i].lvl == PIN_HIZ) i++;
            CHECK(i < g_pn[pin], "pin %u never driven", pin);
            for (; i < g_pn[pin] && e[i].lvl == 0; i++) {}
            CHECK(i < g_pn[pin], "pin %u never ramped", pin);
            CHECK(e[i].lvl > 0, "pin %u: level %d (high-Z %d, static high %d) before the ramp at %.1f us", pin,
                  e[i].lvl, PIN_HIZ, PIN_HIGH, e[i].t);
            CHECK(e[i].t > t_start, "pin %u rose before the start", pin);
            for (; i < g_pn[pin]; i++) CHECK(e[i].lvl >= 0, "pin %u: level %d during the ramp", pin, e[i].lvl);
            CHECK(e[g_pn[pin] - 1].lvl == (int)half_of(inst), "pin %u ended at %d", pin, e[g_pn[pin] - 1].lvl);
        }
        if (!globals_ok()) return false;
    }
    return true;
}

static bool t_ramp(void) {
    CHECK(h_setup(0, g_rate, g_level, 2), "setup failed");
    audio_pwm_instance_t *inst = &S[0].inst;
    track_pin(2);
    CHECK(audio_pwm_pump_start(), "pump start");
    sim_us(300);
    audio_pwm_instance_t *l[1] = {inst};
    uint32_t mask = audio_pwm_enable_sync_prepare(l, 1);
    slice_model_t *m = &sm[inst->slice];
    uint32_t top = inst->cfg.top;
    CHECK(fake_pwm_hw.slice[inst->slice].top == top - 1u, "wrap register %u, expected %u", fake_pwm_hw.slice[inst->slice].top, top - 1u);
    CHECK(fake_pwm_hw.slice[inst->slice].csr & PWM_CH0_CSR_PH_CORRECT_BITS, "slice not phase-correct");
    CHECK(fake_pwm_hw.slice[inst->slice].div == 16u, "slice divider not 1");
    CHECK(inst->silence_word == pwm_mod_silence_word(top), "hold word is not pwm_mod_silence_word");
    watch_t *w = &g_w[0];
    w->ramp_on = true;
    w->ramp_half = half_of(inst);
    w->ramp_silence = inst->silence_word;
    double t0 = now_us();
    audio_pwm_enable_sync_start(mask, NULL, 0);
    sync_all();
    CHECK(m->ctr_written && m->last_ctr_write == top - 1u, "CTR preload %u, expected TOP-1 = %u", m->last_ctr_write, top - 1u);
    h_mark(0);
    S[0].prod = true;
    run_ms(AUDIO_PWM_RAMP_MS + 8.0);
    w->ramp_on = false;
    CHECK(w->first_seen && w->first_val == 0, "first fetched word %08x, expected 0 %% duty", w->first_val);
    CHECK(w->ramp_state == 1, "ramp never reached the hold word %08x", inst->silence_word);
    CHECK(!w->ramp_bad_halves && !w->ramp_bad_dec && !w->ramp_bad_over,
          "ramp shape: %u unequal halves, %u decreases, %u above floor(TOP/2)", w->ramp_bad_halves, w->ramp_bad_dec,
          w->ramp_bad_over);
    CHECK(w->ramp_max_step <= 1u, "ramp step %u counts", w->ramp_max_step);
    uint32_t len = w->ramp_reach - w->ramp_first_nz, rw = inst->ramp_words;
    CHECK(len <= rw && len + 65536u / (uint32_t)((half_of(inst) << 16) / rw) + 2u >= rw, "ramp length %u words, ramp_words %u", len, rw);
    CHECK(w->ramp_after_n > 2000 && !w->ramp_after_bad, "after the ramp: %u of %u words not the hold word", w->ramp_after_bad,
          w->ramp_after_n);
    CHECK(inst->mode == AUDIO_PWM_MODE_RUN, "not in run mode");
    size_t i = 0;
    while (i < g_pn[2] && g_plog[2][i].t < t0) i++;
    for (; i < g_pn[2]; i++) CHECK(g_plog[2][i].lvl >= 0 && g_plog[2][i].lvl <= (int)half_of(inst), "pin level %d", g_plog[2][i].lvl);
    S[0].gen = GEN_TONE;
    w->dev_on = true;
    w->dev_expect = inst->silence_word;
    run_ms(3);
    CHECK(w->dev_found, "tone never left the hold word");
    return globals_ok();
}

static bool t_stop_pump_ramp_then_teardown(void) {
    if (!start_running(1, g_rate, PWM_LEVEL_MEDIUM)) return false;
    track_pin(2);
    track_pin(3);
    observe_pins();
    double t0 = now_us();
    audio_pwm_instance_t *l[1] = {&S[0].inst};
    CHECK(audio_pwm_ramp_down_wait(l, 1, 100), "ramp_down_wait timed out");
    CHECK(S[0].inst.stop_done && S[0].inst.mode == AUDIO_PWM_MODE_STOPPED, "not stopped");
    sim_us(500);
    audio_pwm_teardown(&S[0].inst);
    sim_us(200);
    int half = (int)half_of(&S[0].inst);
    return pin_ramp_check(2, t0, true, half, 2) && pin_ramp_check(3, t0, true, half, 2) && globals_ok();
}

static bool t_teardown_running(void) {
    if (!start_running(1, g_rate, PWM_LEVEL_MEDIUM)) return false;
    track_pin(2);
    track_pin(3);
    observe_pins();
    double t0 = now_us();
    int half = (int)half_of(&S[0].inst);
    audio_pwm_teardown(&S[0].inst);
    sim_us(200);
    return pin_ramp_check(2, t0, true, half, 2) && pin_ramp_check(3, t0, true, half, 2) && globals_ok();
}

static bool t_quiesce_running(void) {
    if (!start_running(1, g_rate, PWM_LEVEL_MEDIUM)) return false;
    track_pin(2);
    track_pin(3);
    observe_pins();
    double t0 = now_us();
    int half = (int)half_of(&S[0].inst);
    audio_pwm_quiesce(&S[0].inst);
    sim_us(500);
    CHECK(gm[2].fn == GPIO_FUNC_PWM, "quiesce released the pins");
    return pin_ramp_check(2, t0, false, half, 2) && pin_ramp_check(3, t0, false, half, 2) && globals_ok();
}

// Two slots trade pin pairs, so each takes the slice the other leaves: both run afterwards.
static bool t_swap_slices(void) {
    if (!start_running(2, g_rate, PWM_LEVEL_MEDIUM)) return false;
    const uint l[2] = {S[0].inst.pin_l, S[1].inst.pin_l}, r[2] = {S[0].inst.pin_r, S[1].inst.pin_r};
    for (int i = 0; i < 2; i++) {
        audio_pwm_quiesce(&S[i].inst);
        release_pins(&S[i].inst);
    }
    for (int i = 0; i < 2; i++) CHECK(audio_pwm_attach_pins(&S[i].inst, l[1 - i], r[1 - i]), "slot %d refused", i);
    h_start(2);
    run_ms(AUDIO_PWM_RAMP_MS + 5.0);
    for (int i = 0; i < 2; i++) {
        CHECK(S[i].inst.mode == AUDIO_PWM_MODE_RUN, "slot %d not running", i);
        CHECK(pwm_hw->en & (1u << S[i].inst.slice), "slot %d: slice %u is off", i, S[i].inst.slice);
    }
    return globals_ok();
}

static bool t_change_pins_running(void) {
    if (!start_running(1, g_rate, PWM_LEVEL_MEDIUM)) return false;
    track_pin(2);
    track_pin(3);
    track_pin(10);
    track_pin(11);
    observe_pins();
    double t0 = now_us();
    int half = (int)half_of(&S[0].inst);
    audio_pwm_quiesce(&S[0].inst);
    release_pins(&S[0].inst);
    CHECK(audio_pwm_attach_pins(&S[0].inst, 10, 11), "attach refused");
    sim_us(500);
    if (!pin_ramp_check(2, t0, true, half, 2) || !pin_ramp_check(3, t0, true, half, 2)) return false;
    for (uint pin = 10; pin <= 11; pin++) {
        size_t i = 0;
        while (i < g_pn[pin] && g_plog[pin][i].lvl == PIN_HIZ) i++;
        CHECK(i < g_pn[pin], "new pin %u never driven", pin);
        for (; i < g_pn[pin]; i++) CHECK(g_plog[pin][i].lvl == 0, "new pin %u level %d before a start", pin, g_plog[pin][i].lvl);
    }
    h_start(1);
    run_ms(AUDIO_PWM_RAMP_MS + 5.0);
    CHECK(S[0].inst.mode == AUDIO_PWM_MODE_RUN, "no run after the pin move");
    CHECK(pin_level(10) == half, "new pin at %d after restart", pin_level(10));
    return globals_ok();
}

static bool t_disabled_hold_teardown(void) {
    if (!start_running(1, g_rate, PWM_LEVEL_MEDIUM)) return false;
    track_pin(2);
    track_pin(3);
    int half = (int)half_of(&S[0].inst);
    audio_pwm_set_enabled(&S[0].inst, false);
    run_ms(3);
    observe_pins();
    CHECK(pin_level(2) == half && g_pn[2] == 1, "disabled slot not holding %d steadily (level %d)", half, pin_level(2));
    double t0 = now_us();
    audio_pwm_teardown(&S[0].inst);
    sim_us(200);
    return pin_ramp_check(2, t0, true, half, 2) && pin_ramp_check(3, t0, true, half, 2) && globals_ok();
}

static bool t_disabled_hold_ramp_down_wait(void) {
    if (!start_running(1, g_rate, PWM_LEVEL_MEDIUM)) return false;
    track_pin(2);
    track_pin(3);
    int half = (int)half_of(&S[0].inst);
    audio_pwm_set_enabled(&S[0].inst, false);
    run_ms(2);
    observe_pins();
    double t0 = now_us();
    audio_pwm_instance_t *l[1] = {&S[0].inst};
    CHECK(audio_pwm_ramp_down_wait(l, 1, 100), "ramp_down_wait false on a disabled slot");
    sim_us(300);
    if (!pin_ramp_check(2, t0, false, half, 2) || !pin_ramp_check(3, t0, false, half, 2)) return false;
    audio_pwm_teardown(&S[0].inst);
    sim_us(200);
    return pin_ramp_check(2, t0, true, half, 2) && globals_ok();
}

// p1: 0 strict (2 counts), 1 allows the lead's worth of ramp. p2: 0 mid ramp up, 1 mid ramp down.
static bool t_teardown_mid_ramp(void) {
    audio_pwm_instance_t *inst = &S[0].inst;
    if (g_p2 == 0) {
        CHECK(h_setup(0, g_rate, PWM_LEVEL_MEDIUM, 2), "setup");
        CHECK(audio_pwm_pump_start(), "pump");
        sim_us(300);
        h_start(1);
        S[0].prod = true;
        run_ms(AUDIO_PWM_RAMP_MS * 0.4);
        CHECK(inst->mode == AUDIO_PWM_MODE_RAMP_UP, "not mid-ramp");
    } else {
        if (!start_running(1, g_rate, PWM_LEVEL_MEDIUM)) return false;
        audio_pwm_request_stop(inst);
        run_ms(AUDIO_PWM_RAMP_MS * 0.4);
        CHECK(inst->mode == AUDIO_PWM_MODE_RAMP_DOWN, "not mid-ramp");
    }
    track_pin(2);
    observe_pins();
    double t0 = now_us();
    int lvl = pin_level(2);
    uint32_t lead_counts = (uint32_t)ceil((double)PWM_PUMP_LEAD_WORDS * half_of(inst) / inst->ramp_words);
    int bound = g_p1 == 0 ? 2 : 2 + (int)lead_counts;
    audio_pwm_teardown(inst);
    sim_us(200);
    int worst = 0;
    for (size_t i = 1; i < g_pn[2]; i++)
        if (g_plog[2][i].t > t0 && g_plog[2][i].lvl >= 0 && g_plog[2][i - 1].lvl >= 0)
            worst = abs(g_plog[2][i].lvl - g_plog[2][i - 1].lvl) > worst ? abs(g_plog[2][i].lvl - g_plog[2][i - 1].lvl) : worst;
    printf("INFO teardown_mid_ramp_%s_%u: playing %d, largest step %d counts (lead's worth %u)\n", g_p2 == 0 ? "up" : "down",
           g_rate, lvl, worst, lead_counts);
    return pin_ramp_check(2, t0, true, lvl > 20 ? 20 : lvl, bound) && globals_ok();
}

// Observation only: restarting a slot that holds 50 % (set_enabled true after false from run).
static bool t_restart_from_hold_info(void) {
    if (!start_running(1, g_rate, PWM_LEVEL_MEDIUM)) return false;
    track_pin(2);
    audio_pwm_set_enabled(&S[0].inst, false);
    run_ms(1);
    observe_pins();
    double t0 = now_us();
    h_start(1);
    run_ms(1);
    int lo = 1 << 30;
    double t_lo = 0, t_back = 0;
    for (size_t i = 0; i < g_pn[2]; i++) {
        if (g_plog[2][i].t < t0) continue;
        if (g_plog[2][i].lvl < lo) { lo = g_plog[2][i].lvl; t_lo = g_plog[2][i].t; }
        if (lo == 0 && !t_back && g_plog[2][i].lvl > 0) t_back = g_plog[2][i].t;
    }
    printf("INFO restart_from_hold_%u: hold %d, minimum %d at +%.2f us, driven again +%.2f us (frozen-low window %.2f us)\n",
           g_rate, (int)half_of(&S[0].inst), lo, t_lo - t0, t_back - t0, t_back - t_lo);
    return globals_ok();
}

static bool t_flash(void) {
    g_ppm = g_p1;
    if (!start_running(1, g_rate, g_level)) return false;
    audio_pwm_instance_t *inst = &S[0].inst;
    if (g_level == PWM_LEVEL_LOW && !impulse_check(0, "before the window")) return false;
    S[0].gen = GEN_TONE;   // so the hold check sees the FIFO really change
    run_ms(3);
    S[0].gen = GEN_SILENCE;
    S[0].prod = false;
    audio_pwm_flash_silence();
    for (uint32_t i = 0; i < PWM_FIFO_WORDS; i++)
        CHECK(inst->fifo[i] == inst->silence_word, "FIFO word %u is %08x after flash_silence", i, inst->fifo[i]);
    g_core1_parked = true;
    g_w[0].hold_on = true;
    g_w[0].hold_expect = inst->silence_word;
    double win_ms = g_p2 < 0 ? -g_p2 : g_p2;
    if (g_p2 > 0) {
        for (double t = 0; t < win_ms; t += 1.0) {
            sim_us(1000);
            audio_pwm_ring_silence_pump(inst, PICO_AUDIO_PWM_RING_FRAMES);
        }
    } else {
        sim_us(win_ms * 1000.0);
    }
    g_w[0].hold_on = false;
    CHECK(g_w[0].hold_n > 1000 && !g_w[0].hold_bad, "%u of %u words in the window were not the hold word", g_w[0].hold_bad,
          g_w[0].hold_n);
    g_core1_parked = false;
    sim_us(30);
    audio_pwm_flash_resume();
    CHECK(inst->consumed.words == dm[0].abs, "after resume consumed %u, DMA %u", inst->consumed.words, dm[0].abs);
    CHECK(inst->fs.play.words == dm[0].abs, "after resume pump play %u, DMA %u", inst->fs.play.words, dm[0].abs);
    uint32_t c = audio_pwm_ring_consumed_frames(inst);
    int32_t gap = (int32_t)(c + 96u - inst->wr_frames);
    if (gap > 0) audio_pwm_ring_skip(inst, (uint32_t)gap);
    S[0].prod = true;
    run_ms(3);
    if (g_level == PWM_LEVEL_LOW && !impulse_check(0, "after the window")) return false;
    run_ms(2);
    return globals_ok();
}

static void pass_window(int *a, int *b) {
    *a = 0;
    *b = g_npass;
}

// Kernel cost multiplier at which one full chunk at K takes 95 % of PWM_PUMP_SEG_MAX_US: the heaviest
// load whose segments stay inside the bound the guard is sized for. With every slot it overloads a pass.
static double chunk_mult(uint32_t k) {
    double us = (g_cost_frame_cyc + g_cost_pulse_cyc * k) * pwm_fifo_chunk_frames(k) / (FAKE_SYS_HZ / 1e6);
    return 0.95 * (PWM_PUMP_SEG_MAX_US - g_cost_sample_us) / us;
}

// Every slot at High and over budget: no admission gate exists, so the pump alone must keep thread mode fed.
static bool t_pump_timebox_rr(void) {
    int n = MAXI;
    if (!start_running(n, g_rate, PWM_LEVEL_HIGH)) return false;
    for (int i = 0; i < n; i++) S[i].gen = GEN_TONE;   // rewrites must change memory for the write check
    g_cost_mult = chunk_mult(S[0].inst.cfg.k);
    g_rec = true;
    g_npass = 0;
    run_ms(20);
    int a, b;
    pass_window(&a, &b);
    CHECK(b - a > 40, "only %d passes", b - a);
    int cuts = 0, starved = 0;
    int last_run[MAXI];
    for (int i = 0; i < n; i++) last_run[i] = a;
    double max_busy = 0;
    uint32_t ran_mask = 0;
    for (int j = a; j < b; j++) {
        pass_rec_t *p = &g_pass[j];
        double busy = p->end_us - p->start_us;
        if (busy > max_busy) max_busy = busy;
        CHECK(busy <= PWM_PUMP_BUDGET_US + 1.0 + g_max_run_cost_us + 3.0 * g_cost_sample_us + 1.0, "pass %d busy %.1f us", j, busy);
        CHECK(g_max_run_cost_us + g_cost_sample_us <= PWM_PUMP_SEG_MAX_US, "segment %.1f us past the bound", g_max_run_cost_us);
        bool cut = busy >= PWM_PUMP_BUDGET_US;
        cuts += cut;
        if (cut && j + 1 < b) CHECK(g_pass[j + 1].first_slot == (int)p->rr_after, "pass %d cut at slot %u, next pass started with %d", j,
                                    p->rr_after, g_pass[j + 1].first_slot);
        if (j + 1 < b) CHECK(g_pass[j + 1].start_us - p->end_us >= PWM_PUMP_MIN_GAP_US - 1.0, "overload: pass %d gap %.1f us", j,
                             g_pass[j + 1].start_us - p->end_us);
        ran_mask |= p->slot_mask;
        for (int i = 0; i < n; i++) {
            if (p->slot_mask & (1u << i)) last_run[i] = j;
            if (j - last_run[i] > starved) starved = j - last_run[i];
        }
    }
    CHECK(cuts > (b - a) / 2, "budget cut only %d of %d passes", cuts, b - a);
    CHECK(ran_mask == (1u << n) - 1u, "slots never served under overload: mask %x", ran_mask);
    uint32_t jumps = 0;
    for (int i = 0; i < n; i++) jumps += S[i].inst.pump_jumps;
    CHECK(jumps > 0 && g_diff_words > 0, "overload never took the behind path (%u jumps, %u words checked)", jumps, g_diff_words);
    printf("INFO pump_timebox_rr %u: %d passes, %d cut, longest %.1f us, longest segment %.1f us, longest wait %d passes, "
           "%u behind jumps, %u pump writes checked against DMA\n",
           g_rate, b - a, cuts, max_busy, g_max_run_cost_us, starved, jumps, g_diff_words);
    // Back to nominal load: every slot is served in every pass again.
    g_cost_mult = 1.0;
    run_ms(10);
    g_npass = 0;
    run_ms(5);
    for (int j = 0; j < g_npass; j++)
        CHECK(g_pass[j].slot_mask == (1u << n) - 1u, "after recovery pass %d served mask %x", j, g_pass[j].slot_mask);
    return globals_ok();
}

static bool t_pump_period_and_min_gap(void) {
    if (!start_running(MAXI, 48000, PWM_LEVEL_HIGH)) return false;
    for (int i = 0; i < MAXI; i++) S[i].gen = GEN_TONE;
    g_rec = true;
    g_npass = 0;
    run_ms(10);
    for (int j = 0; j + 1 < g_npass; j++) {
        pass_rec_t *p = &g_pass[j];
        CHECK(p->target_after == p->target_before + PWM_PUMP_PERIOD_US, "light load: pass %d target %u, expected %u", j,
              p->target_after, p->target_before + PWM_PUMP_PERIOD_US);
        CHECK((uint32_t)g_pass[j + 1].start_us == p->target_after, "pass %d fired at %.2f, armed %u", j + 1, g_pass[j + 1].start_us,
              p->target_after);
    }
    g_cost_mult = chunk_mult(S[0].inst.cfg.k);
    g_npass = 0;
    run_ms(10);
    int gapped = 0;
    for (int j = 0; j + 1 < g_npass; j++) {
        pass_rec_t *p = &g_pass[j];
        uint32_t now_end = (uint32_t)p->end_us;
        uint32_t want = p->target_before + PWM_PUMP_PERIOD_US;
        if ((int32_t)(want - now_end) < (int32_t)PWM_PUMP_MIN_GAP_US) { want = now_end + PWM_PUMP_MIN_GAP_US; gapped++; }
        CHECK(p->target_after == want, "pass %d target %u, expected %u", j, p->target_after, want);
        CHECK(g_pass[j + 1].start_us - p->end_us >= PWM_PUMP_MIN_GAP_US - 1.0, "pass %d gap %.1f us", j,
              g_pass[j + 1].start_us - p->end_us);
        CHECK((uint32_t)g_pass[j + 1].start_us == p->target_after, "pass %d fired at %.2f, armed %u", j + 1, g_pass[j + 1].start_us,
              p->target_after);
    }
    CHECK(gapped > 5, "overload never hit the minimum gap (%d)", gapped);
    g_cost_mult = 1.0;
    run_ms(5);
    return globals_ok();
}

static bool t_pump_alarm_passed(void) {
    if (!start_running(1, 48000, PWM_LEVEL_MEDIUM)) return false;
    g_rec = true;
    g_npass = 0;
    run_ms(1);
    if (g_p1 > 0) g_jump_after_touch_us = 300;
    else g_jump_on_touch_us = 300;
    run_ms(5);
    int j = g_jump_pass;
    CHECK(j >= 0 && j + 2 < g_npass, "jump never happened (pass %d of %d)", j, g_npass);
    pass_rec_t *p = &g_pass[j];
    uint32_t want = (uint32_t)g_jump_now_us + PWM_PUMP_MIN_GAP_US;
    CHECK(p->target_after == want, "re-armed at %u, expected now + gap = %u", p->target_after, want);
    CHECK((uint32_t)g_pass[j + 1].start_us == want, "next pass at %.2f, expected %u", g_pass[j + 1].start_us, want);
    for (int k = j + 1; k + 1 < g_npass; k++)
        CHECK(g_pass[k + 1].start_us - g_pass[k].start_us <= PWM_PUMP_PERIOD_US + 1.0, "pass gap %.1f us after the re-arm",
              g_pass[k + 1].start_us - g_pass[k].start_us);
    CHECK(g_npass - j > 15, "pump stopped after the re-arm (%d passes)", g_npass - j);
    if (g_p1 > 0) CHECK(g_cleared_pending == 1, "irq_clear dropped %u pending IRQs, expected the passed alarm's 1", g_cleared_pending);
    else CHECK(g_cleared_pending == 0, "irq_clear dropped %u pending IRQs, expected 0", g_cleared_pending);
    return globals_ok();
}

static bool t_pump_behind_stall(void) {
    if (!start_running(1, g_rate, PWM_LEVEL_LOW)) return false;
    audio_pwm_instance_t *inst = &S[0].inst;
    // Tone first so every rewrite changes memory; then a silent stall, whose jump zeroes the modulator.
    S[0].gen = GEN_TONE;
    for (int k = 0; k < 2; k++) {
        uint32_t j0 = inst->pump_jumps;
        g_core1_block_until = g_now + g_p1 * 1e6;
        run_ms(g_p1 / 1000.0 + 3.0);
        CHECK(inst->pump_jumps > j0, "no behind jump after a %.0f us stall", g_p1);
        S[0].gen = GEN_SILENCE;
        run_ms(3);
    }
    if (!impulse_check(0, "after the stall")) return false;
    return globals_ok();
}

static bool t_checker_selftest(void) {
    if (!start_running(1, 96000, PWM_LEVEL_HIGH)) return false;
    S[0].gen = GEN_TONE;
    // A normal pass starts writing about a lead minus one period ahead of play (about 320 us).
    g_seg_extra_us = 400;
    run_ms(5);
    bool caught = g_viol > 0;
    g_viol = 0;
    g_seg_late = 0;
    g_seg_extra_us = 0;
    CHECK(caught, "a 400 us segment (past the frontier's slack) was not flagged");
    g_abort_enabled = 0;
    ring_dma_stop(&S[0].inst);   // enabled still true: the abort-order probe must see it
    CHECK(g_abort_enabled == 1, "abort-order probe missed an abort while enabled");
    g_abort_enabled = 0;
    return true;
}

static bool t_late_writes(void) {
    if (!start_running(1, 48000, PWM_LEVEL_MEDIUM)) return false;
    audio_pwm_instance_t *inst = &S[0].inst;
    S[0].prod = false;
    uint32_t d = inst->off.d;
    for (int k = 0; k < 400 && (int32_t)(inst->fs.next_frame + d - inst->wr_frames) <= 4; k++) sim_us(50);
    CHECK((int32_t)(inst->fs.next_frame + d - inst->wr_frames) > 4, "pump never read past the writer");
    int32_t z[4] = {0};
    uint32_t lw = inst->late_writes, dr = inst->drop_frames;
    audio_pwm_ring_write_s32(inst, z, z, 1);
    CHECK(inst->late_writes == lw + 1, "write behind the pump: late_writes %u -> %u", lw, inst->late_writes);
    uint32_t edge = inst->fs.next_frame + d - 1u;
    if ((int32_t)(edge - inst->wr_frames) > 0) audio_pwm_ring_skip(inst, edge - inst->wr_frames);
    CHECK(inst->wr_frames == edge, "skip landed at %u, wanted %u", inst->wr_frames, edge);
    audio_pwm_ring_write_s32(inst, z, z, 1);
    CHECK(inst->late_writes == lw + 2, "write at the last read frame not counted");
    audio_pwm_ring_write_s32(inst, z, z, 1);
    CHECK(inst->late_writes == lw + 2, "write at the first unread frame counted as late");
    CHECK(inst->drop_frames == dr, "writes dropped");
    S[0].prod = true;
    run_ms(3);
    return globals_ok();
}

static bool t_disable_order(void) {
    if (!start_running(1, 48000, PWM_LEVEL_MEDIUM)) return false;
    uint32_t a0 = g_abort_count;
    audio_pwm_set_enabled(&S[0].inst, false);
    CHECK(g_abort_count > a0, "set_enabled(false) never aborted DMA");
    CHECK(!dm[0].busy, "DMA still running after set_enabled(false)");
    CHECK(fake_pwm_hw.slice[S[0].inst.slice].cc == S[0].inst.silence_word, "hold word not written to CC");
    h_start(1);
    run_ms(3);
    audio_pwm_teardown(&S[0].inst);
    return globals_ok();
}

static bool t_busy_accounting(void) {
    if (!start_running(2, 96000, PWM_LEVEL_HIGH)) return false;
    g_rec = true;
    g_npass = 0;
    uint32_t b0 = audio_pwm_pump_busy_us();
    run_ms(10);
    uint32_t b1 = audio_pwm_pump_busy_us();
    double sum = 0;
    for (int j = 0; j < g_npass; j++) sum += g_pass[j].end_us - g_pass[j].start_us;
    double got = (double)(b1 - b0);
    CHECK(fabs(got - sum) <= 0.002 * sum + 2.0, "pump_busy_us %.0f, measured %.1f", got, sum);
    return globals_ok();
}

// ===================================================================== registry
typedef struct {
    const char *name;
    bool (*fn)(void);
    uint32_t rate;
    int level;
    double p1, p2;
    const char *xfail;
} test_t;

static test_t T[256];
static int NT;
static void reg(const char *name, bool (*fn)(void), uint32_t rate, int level, double p1, double p2, const char *xfail) {
    T[NT++] = (test_t){strdup(name), fn, rate, level, p1, p2, xfail};
}

int main(int argc, char **argv) {
    const char *filter = argc > 1 ? argv[1] : NULL;
    char nm[128];
    uint32_t rates[3] = {44100, 48000, 96000};
    reg("setup_pins_low", t_setup_pins_low, 0, 0, 0, 0, NULL);
    for (int r = 0; r < 3; r++)
        for (int l = 0; l < 3; l++) {
            snprintf(nm, sizeof nm, "ramp_up_%u_%s", rates[r], lvl_name(l));
            reg(nm, t_ramp, rates[r], l, 0, 0, NULL);
        }
    for (int r = 0; r < 3; r += 2) {
        snprintf(nm, sizeof nm, "stop_pump_ramp_then_teardown_%u", rates[r]); reg(nm, t_stop_pump_ramp_then_teardown, rates[r], 0, 0, 0, NULL);
        snprintf(nm, sizeof nm, "teardown_running_%u", rates[r]); reg(nm, t_teardown_running, rates[r], 0, 0, 0, NULL);
        snprintf(nm, sizeof nm, "quiesce_running_%u", rates[r]); reg(nm, t_quiesce_running, rates[r], 0, 0, 0, NULL);
        snprintf(nm, sizeof nm, "change_pins_running_%u", rates[r]); reg(nm, t_change_pins_running, rates[r], 0, 0, 0, NULL);
        snprintf(nm, sizeof nm, "swap_slices_%u", rates[r]); reg(nm, t_swap_slices, rates[r], 0, 0, 0, NULL);
        snprintf(nm, sizeof nm, "disabled_hold_teardown_%u", rates[r]); reg(nm, t_disabled_hold_teardown, rates[r], 0, 0, 0, NULL);
        snprintf(nm, sizeof nm, "disabled_hold_ramp_down_wait_%u", rates[r]); reg(nm, t_disabled_hold_ramp_down_wait, rates[r], 0, 0, 0, NULL);
        snprintf(nm, sizeof nm, "teardown_mid_ramp_up_strict_%u", rates[r]);
        reg(nm, t_teardown_mid_ramp, rates[r], 0, 0, 0, NULL);
        snprintf(nm, sizeof nm, "teardown_mid_ramp_up_%u", rates[r]); reg(nm, t_teardown_mid_ramp, rates[r], 0, 1, 0, NULL);
        snprintf(nm, sizeof nm, "teardown_mid_ramp_down_strict_%u", rates[r]);
        reg(nm, t_teardown_mid_ramp, rates[r], 0, 0, 1, NULL);
        snprintf(nm, sizeof nm, "teardown_mid_ramp_down_%u", rates[r]); reg(nm, t_teardown_mid_ramp, rates[r], 0, 1, 1, NULL);
        snprintf(nm, sizeof nm, "restart_from_hold_info_%u", rates[r]); reg(nm, t_restart_from_hold_info, rates[r], 0, 0, 0, NULL);
    }
    for (int r = 0; r < 3; r++) {
        snprintf(nm, sizeof nm, "flash_low_%u_+300ppm_60ms_ticked", rates[r]); reg(nm, t_flash, rates[r], 0, 300, 60, NULL);
        snprintf(nm, sizeof nm, "flash_low_%u_-300ppm_400ms_unticked", rates[r]); reg(nm, t_flash, rates[r], 0, -300, -400, NULL);
    }
    reg("flash_high_96000_+500ppm_1000ms_ticked", t_flash, 96000, 2, 500, 1000, NULL);
    reg("flash_med_44100_-500ppm_800ms_unticked", t_flash, 44100, 1, -500, -800, NULL);
    for (int r = 0; r < 3; r++) {
        snprintf(nm, sizeof nm, "pump_timebox_round_robin_all_high_%u", rates[r]); reg(nm, t_pump_timebox_rr, rates[r], 0, 0, 0, NULL);
    }
    reg("pump_period_lock_and_min_gap", t_pump_period_and_min_gap, 0, 0, 0, 0, NULL);
    reg("pump_alarm_passed_before_store", t_pump_alarm_passed, 0, 0, 0, 0, NULL);
    reg("pump_alarm_passed_after_store", t_pump_alarm_passed, 0, 0, 1, 0, NULL);
    for (int r = 0; r < 3; r++) {
        snprintf(nm, sizeof nm, "pump_behind_stall_800us_%u", rates[r]); reg(nm, t_pump_behind_stall, rates[r], 0, 800, 0, NULL);
        snprintf(nm, sizeof nm, "pump_behind_stall_3ms_lap_%u", rates[r]); reg(nm, t_pump_behind_stall, rates[r], 0, 3000, 0, NULL);
    }
    reg("checker_selftest", t_checker_selftest, 0, 0, 0, 0, NULL);
    reg("late_writes", t_late_writes, 0, 0, 0, 0, NULL);
    reg("disable_clears_enabled_before_dma_stop", t_disable_order, 0, 0, 0, 0, NULL);
    reg("pump_busy_accounting", t_busy_accounting, 0, 0, 0, 0, NULL);

    int fails = 0, ran = 0;
    for (int i = 0; i < NT; i++) {
        if (filter && !strstr(T[i].name, filter)) continue;
        h_reset();
        g_rate = T[i].rate;
        g_level = T[i].level;
        g_p1 = T[i].p1;
        g_p2 = T[i].p2;
        g_msg[0] = 0;
        bool ok = T[i].fn();
        ran++;
        if (T[i].xfail) {
            if (ok) { printf("XPASS %s (expected fail: %s)\n", T[i].name, T[i].xfail); fails++; }
            else printf("XFAIL %s: %s [%s]\n", T[i].name, T[i].xfail, g_msg);
        } else if (ok) {
            printf("PASS %s\n", T[i].name);
        } else {
            printf("FAIL %s: %s\n", T[i].name, g_msg);
            fails++;
        }
        fflush(stdout);
    }
    printf("SUMMARY %s ran %d failed %d\n", PICO_RP2350 ? "rp2350" : "rp2040", ran, fails);
    return fails ? 1 : 0;
}
