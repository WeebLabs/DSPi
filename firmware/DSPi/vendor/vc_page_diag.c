/*
 * vc_page_diag.c: DIAG page (0xF0). Command set: vendor_command_overhaul_plan.md section 5.13.
 */

#include "vc_core.h"
#include "config.h"
#include "clock_diag.h"
#include "loopback.h"
#include "loop_prof.h"
#include "eq_prof.h"
#include "wirecap.h"
#ifdef DSPI_RADIO_BENCH
#include "wireless.h"
#ifdef DSPI_RADIO_BENCH
#include "radio/cc_probe.h"
#endif
#ifdef DSPI_RADIO_BENCH
#include "radio/net_tcp.h"
#endif
#include "usb_health.h"
#include "sbc_bench.h"
#include "bt_audio.h"
#include "tusb.h"
#endif
#if defined(DSPI_RADIO_BENCH) && defined(DSPI_RADIO_AIRPLAY)
#include "airplay_bench.h"
#endif
#ifdef DSPI_BT_PROF
#include "bt_audio.h"
#endif
#ifdef DSPI_SBC_PROF
#include "radio/sbc_prof.h"
#include "hardware/clocks.h"
#endif
#ifdef DSPI_AC3_BENCH
#include "ac3_bench.h"
#include "dts_prof.h"
#include "hardware/clocks.h"
#endif
#ifdef DSPI_AAC_BENCH
#include "aac_bench.h"
#endif
#ifdef DSPI_APTX_BENCH
#include "aptx_bench.h"
#endif
#ifdef DSPI_AP_PROF
#include "airplay.h"
#endif

#ifdef DSPI_VBAN_PROBE
#include "vban_probe.h"
#endif
#if DSPI_CLOCK_DIAG
// Served on every transport. The assert below keeps it inside the UART and I2C reply buffer.
static VcResult diag_clock_diag_get(VcCtx *c) {
    ClockDiagPacket diag;
    clock_diag_get_snapshot(&diag);
    vc_reply(c, &diag, sizeof(diag));
    return VC_OK;
}
_Static_assert(sizeof(ClockDiagPacket) <= VC_REPLY_MAX, "DIAG.CLOCK_DIAG exceeds the reply buffer");
#endif

#ifdef DSPI_LOOPBACK
static VcResult diag_loopback_stats_get(VcCtx *c) {
    vc_out_u32(c, 0, loopback_get_overflow_count());
    vc_out_u32(c, 4, loopback_get_underrun_count());
    return VC_OK;
}
#endif

#ifdef DSPI_LOOP_PROF
static VcResult diag_lp_section_get(VcCtx *c) {
    if (c->addr >= LOOP_PROF_SECTIONS) return VC_ERR_ADDRESS;
    vc_out_u32(c, 0, loop_prof_section_worst((uint8_t)c->addr));
    return VC_OK;
}

static VcResult diag_lp_job_get(VcCtx *c) {
    if (c->addr >= BG_JOB_COUNT) return VC_ERR_ADDRESS;
    vc_out_u32(c, 0, loop_prof_job_worst((uint8_t)c->addr));
    return VC_OK;
}

static VcResult diag_lp_command_get(VcCtx *c) {
    uint32_t us;
    if (!loop_prof_command_worst(c->addr, &us)) return VC_ERR_ADDRESS;
    vc_out_u32(c, 0, us);
    return VC_OK;
}

static VcResult diag_lp_bg_pace_get(VcCtx *c) {
    vc_out_u16(c, 0, bg_test_pace);
    return VC_OK;
}

static VcResult diag_lp_bg_pace_set(VcCtx *c) {
    uint16_t n = vc_in_u16(c, 0);
    bg_test_pace = n ? n : 1;
    return VC_OK;
}

static VcResult diag_lp_reset_set(VcCtx *c) {
    (void)c;
    loop_prof_reset();
    return VC_OK;
}
#endif

#ifdef DSPI_EQ_PROF
// Each core's u64 total is reread until stable, since the owning core may be mid-update.
static VcResult diag_eq_prof_get(VcCtx *c) {
    for (int k = 0; k < 2; k++) {
        uint64_t cyc; uint32_t calls, smp;
        do { cyc = eq_prof[k].cycles; calls = eq_prof[k].calls; smp = eq_prof[k].samples; }
        while (cyc != eq_prof[k].cycles);
        uint16_t o = (uint16_t)(k * 24);
        vc_out_u32(c, o, (uint32_t)cyc);
        vc_out_u32(c, (uint16_t)(o + 4), (uint32_t)(cyc >> 32));
        vc_out_u32(c, (uint16_t)(o + 8), calls);
        vc_out_u32(c, (uint16_t)(o + 12), smp);
        vc_out_u32(c, (uint16_t)(o + 16), eq_prof[k].min_cycles);
        vc_out_u32(c, (uint16_t)(o + 20), eq_prof[k].min_samples);
    }
    return VC_OK;
}

static VcResult diag_eq_prof_reset_min_set(VcCtx *c) {
    (void)c;
    eq_prof[0].reset_min = true;
    eq_prof[1].reset_min = true;
    return VC_OK;
}
#endif

#ifdef DSPI_WIRECAP
static VcResult wirecap_vc(WirecapResult r) {
    switch (r) {
        case WIRECAP_OK:        return VC_OK;
        case WIRECAP_ERR_STATE: return VC_ERR_STATE;
        case WIRECAP_ERR_VALUE: return VC_ERR_VALUE;
        default:                return VC_ERR_BUSY;
    }
}

static VcResult diag_wirecap_arm_set(VcCtx *c) {
    return wirecap_vc(wirecap_arm(vc_in_u8(c, 0), vc_in_u8(c, 1), vc_in_u16(c, 2),
                                  vc_in_u8(c, 4), vc_in_u32(c, 6)));
}

static VcResult diag_wirecap_status_get(VcCtx *c) {
    wirecap_status(c->out);
    return VC_OK;
}

static VcResult diag_wirecap_read_get(VcCtx *c) {
    c->out_len = wirecap_read((uint32_t)c->addr * 256u, c->out, 256);
    return c->out_len ? VC_OK : VC_ERR_STATE;
}
_Static_assert(VC_REPLY_MAX >= 256, "DIAG.WIRECAP_READ chunks are 256 bytes");

static VcResult diag_wirecap_clkgen_get(VcCtx *c) {
    wirecap_clkgen_status(c->out);
    return VC_OK;
}

static VcResult diag_wirecap_clkgen_set(VcCtx *c) {
    return wirecap_vc(wirecap_clkgen_set(vc_in_u8(c, 0) != 0, vc_in_u32(c, 1)));
}

static VcResult diag_wirecap_glitch_set(VcCtx *c) {
    return wirecap_vc(wirecap_clkgen_glitch(vc_in_u8(c, 0), vc_in_u8(c, 1)));
}

static VcResult diag_wirecap_rate_set(VcCtx *c) {
    return wirecap_vc(wirecap_request_rate(vc_in_u32(c, 0)));
}
#endif

#ifdef DSPI_AC3_BENCH
static VcResult diag_ac3_bench_run_set(VcCtx *c) {
    uint8_t codec = vc_in_u8(c, 0);
    if (codec > AC3_BENCH_CODEC_AC3_LIVE) return VC_ERR_VALUE;
    ac3_bench_request(vc_in_u32(c, 1), codec);
    return VC_OK;
}

_Static_assert(sizeof(Ac3BenchResult) == 48, "DIAG.AC3_BENCH_RESULT is 48 bytes");

static VcResult diag_ac3_bench_result_get(VcCtx *c) {
    Ac3BenchResult r;
    ac3_bench_get(&r);
    memcpy(c->out, &r, sizeof(r));
    return VC_OK;
}
#endif

#ifdef DSPI_AAC_BENCH
static VcResult diag_aac_bench_get(VcCtx *c) {
    memcpy(c->out, aac_bench_result(), sizeof(AacBenchResult));
    return VC_OK;
}

static VcResult diag_aac_bench_set(VcCtx *c) {
    int r = aac_bench_start(vc_in_u8(c, 0));
    return r == AAC_BENCH_BUSY ? VC_ERR_BUSY : (r < 0 ? VC_ERR_STATE : VC_OK);
}

static VcResult diag_aac_bench_stage_get(VcCtx *c) {
    return aac_bench_stage(c->addr, c->out) ? VC_OK : VC_ERR_ADDRESS;
}

static VcResult diag_aac_bench_frames_get(VcCtx *c) {
    return aac_bench_frames(c->addr, c->out) ? VC_OK : VC_ERR_ADDRESS;
}
#endif

#ifdef DSPI_APTX_BENCH
static VcResult diag_aptx_bench_get(VcCtx *c) {
    memcpy(c->out, aptx_bench_result(), sizeof(AptxBenchResult));
    return VC_OK;
}

static VcResult diag_aptx_bench_set(VcCtx *c) {
    int r = aptx_bench_start(c->in, c->in_len);
    return r == APTX_BENCH_BUSY ? VC_ERR_BUSY : r == APTX_BENCH_BAD_ARG ? VC_ERR_VALUE : VC_OK;
}

static VcResult diag_aptx_bench_run_get(VcCtx *c) {
    return aptx_bench_run(c->addr, c->out) ? VC_OK : VC_ERR_ADDRESS;
}

static VcResult diag_aptx_bench_hist_get(VcCtx *c) {
    return aptx_bench_hist(c->addr, c->out) ? VC_OK : VC_ERR_ADDRESS;
}

static VcResult diag_aptx_micro_get(VcCtx *c) {
    return aptx_bench_micro(c->addr, c->out) ? VC_OK : VC_ERR_ADDRESS;
}
#endif

#ifdef DSPI_AC3_BENCH
// Dispatch runs on the core 0 main loop, the only writer, so reads never tear.
static VcResult diag_dts_prof_get(VcCtx *c) {
    const DtsProf *p = (c->addr & 0x100) ? &dts_prof_bench : &dts_prof;
    uint16_t s = c->addr & 0xFF;
    if (s >= DTS_PROF_STAGES || (c->addr & ~0x1FFu)) return VC_ERR_ADDRESS;
    const DtsProfStage *st = &p->st[s];
    vc_out_u32(c, 0, (uint32_t)st->cycles);
    vc_out_u32(c, 4, (uint32_t)(st->cycles >> 32));
    vc_out_u32(c, 8, st->calls);
    vc_out_u32(c, 12, st->units);
    vc_out_u32(c, 16, st->calls ? st->min : 0);
    vc_out_u32(c, 20, st->max);
    vc_out_u32(c, 24, (uint32_t)st->irq);
    vc_out_u32(c, 28, (uint32_t)(st->irq >> 32));
    vc_out_u32(c, 32, st->xacc);
    vc_out_u32(c, 36, st->xhit);
    return VC_OK;
}

static VcResult diag_dts_prof_info_get(VcCtx *c) {
    if (c->addr > 1) return VC_ERR_ADDRESS;
    const DtsProf *p = c->addr ? &dts_prof_bench : &dts_prof;
    vc_out_u32(c, 0, DTS_PROF_STAGES);
    vc_out_u32(c, 4, clock_get_hz(clk_sys));
    for (int w = 0; w < DTS_PROF_XIP_WINDOWS; w++) {
        vc_out_u32(c, (uint16_t)(8 + w * 8), p->xip_acc[w]);
        vc_out_u32(c, (uint16_t)(12 + w * 8), p->xip_hit[w]);
    }
    vc_out_u32(c, 32, p->meter_busy_us);
    vc_out_u32(c, 36, (uint32_t)p->bench_frame_cycles);
    vc_out_u32(c, 40, (uint32_t)(p->bench_frame_cycles >> 32));
    vc_out_u32(c, 44, p->bench_frames);
    vc_out_u32(c, 48, p->bench_min_sum);
    vc_out_u32(c, 52, (uint32_t)p->irq_cyc);
    vc_out_u32(c, 56, (uint32_t)(p->irq_cyc >> 32));
    vc_out_u32(c, 60, p->irq_n);
    return VC_OK;
}

static VcResult diag_dts_prof_irq_get(VcCtx *c) {
    const DtsProf *p = (c->addr & 0x100) ? &dts_prof_bench : &dts_prof;
    uint16_t v = c->addr & 0xFF;
    if (v >= sizeof(p->vec_n) / sizeof(p->vec_n[0]) || (c->addr & ~0x1FFu)) return VC_ERR_ADDRESS;
    vc_out_u32(c, 0, p->vec_cyc[v]);
    vc_out_u32(c, 4, p->vec_n[v]);
    return VC_OK;
}
_Static_assert(DTS_PROF_XIP_WINDOWS == 3, "DIAG.DTS_PROF_INFO carries three XIP windows");

static VcResult diag_dts_prof_reset_set(VcCtx *c) {
    (void)c;
    dts_prof_reset();
    return VC_OK;
}
#endif

#ifdef DSPI_RADIO_BENCH
static VcResult diag_radio_pause_get(VcCtx *c) {
    const RadioPauseResult *p = &wireless_radio()->svc.pause;
    vc_out_u8(c, 0, p->state);
    vc_out_u8(c, 1, p->fn);
    vc_out_u16(c, 2, p->hold_ms);
    const uint32_t v[6] = { p->runs, p->mismatches, p->pattern_fails, p->errors,
                            p->last_held_us, p->quiesced };
    memcpy(c->out + 4, v, sizeof v);
    return VC_OK;
}

static VcResult diag_radio_pause_set(VcCtx *c) {
    uint8_t fn = vc_in_u8(c, 0);
    uint16_t ms = vc_in_u16(c, 1);
    if ((fn != 1 && fn != 2) || ms == 0 || ms > 1000) return VC_ERR_VALUE;
    int r = wireless_pause_start(fn, ms);
    return r == RADIO_ERR_BUSY ? VC_ERR_BUSY : (r < 0 ? VC_ERR_STATE : VC_OK);
}

static VcResult diag_radio_verify_get(VcCtx *c) {
    const RadioVerify *v = &wireless_radio()->verify;
    vc_out_u8(c, 0, v->state);
    vc_out_u8(c, 1, v->match);
    vc_out_u32(c, 4, v->crc_blob);
    vc_out_u32(c, 8, v->crc_read);
    vc_out_u32(c, 12, v->first_mismatch);
    vc_out_u32(c, 16, v->bytes);
    return VC_OK;
}

static VcResult diag_radio_verify_set(VcCtx *c) {
    (void)c;
    if (!wireless_present()) return VC_ERR_UNSUPPORTED;   // wireless_init() never ran
    wireless_restart(true);
    return VC_OK;
}

static VcResult diag_bt_snoop_get(VcCtx *c) {
    const BtSnoop *s = wireless_bt_snoop();
    uint16_t off = c->addr, n = 0;
    if (off > s->used) return VC_ERR_ADDRESS;
    n = (uint16_t)(s->used - off);
    if (n > 192u) n = 192u;
    vc_out_u16(c, 0, s->used);
    vc_out_u16(c, 2, s->dropped);
    memcpy(c->out + 4, s->log + off, n);
    c->out_len = (uint16_t)(4u + n);
    return VC_OK;
}

static VcResult diag_usb_health_get(VcCtx *c) {
    const UsbHealth *h = usb_health();
    const UsbHealthPrev *p = usb_health_prev();
    vc_out_u32(c, 0, h->setups);
    vc_out_u32(c, 4, h->ep0_done);
    const uint16_t n[6] = { h->bus_resets, h->unplugs, h->suspends, h->resumes, h->mounts, h->umounts };
    memcpy(c->out + 8, n, sizeof n);
    memcpy(c->out + 20, h->last_setup, 8);
    vc_out_u32(c, 28, h->last_setup_us ? (time_us_32() - h->last_setup_us) / 1000u : 0xFFFFFFFFu);
    vc_out_u8(c, 32, (uint8_t)((tud_mounted() ? 1u : 0u) | (tud_suspended() ? 2u : 0u) | (tud_ready() ? 4u : 0u)));
    vc_out_u8(c, 33, p->reset);
    vc_out_u16(c, 34, (uint16_t)h->served);
    memcpy(c->out + 36, p->words, sizeof p->words);
    return VC_OK;
}

static VcResult diag_usb_ep0_get(VcCtx *c) {
    usb_health_ep0_state(c->out);
    return VC_OK;
}

static VcResult diag_radio_ctrl_get(VcCtx *c) {
    const RadioStoreRec *r = wireless_store();
    vc_out_u8(c, 0, r ? r->ctrl_enable : 0);
    return VC_OK;
}
static VcResult diag_radio_ctrl_set(VcCtx *c) { return (VcResult)wireless_ctrl_enable_set(c->in[0]); }

static VcResult diag_radio_peaks_get(VcCtx *c) {
    const WirelessPollPeaks *k = wireless_poll_peaks();
    memcpy(c->out, k->peak_us, sizeof k->peak_us);
    vc_out_u16(c, 10, k->worst_us);
    memcpy(c->out + 12, k->seg_us, sizeof k->seg_us);
    vc_out_u32(c, 20, k->worst_us ? (time_us_32() - k->worst_at_us) / 1000u : 0xFFFFFFFFu);
    const uint8_t b[8] = { k->phase, k->wifi_state, k->join_step0, k->join_step1,
                           k->flags, k->ioctl0, k->ioctl1, k->bt_state };
    memcpy(c->out + 24, b, sizeof b);
    memcpy(c->out + 32, k->calls, sizeof k->calls);
    vc_out_u8(c, 52, k->bt_step0);
    vc_out_u8(c, 53, k->bt_step1);
    vc_out_u32(c, 56, wireless_passes);
    return VC_OK;
}
_Static_assert(WPHASE_COUNT == 5, "DIAG.RADIO_POLL_PEAKS carries five phases");

static VcResult diag_radio_peaks_set(VcCtx *c) {
    (void)c;
    wireless_poll_peaks_clear();
    return VC_OK;
}

static VcResult diag_radio_net_renew_set(VcCtx *c) {
    if (c->in[0] < 1 || c->in[0] > 3) return VC_ERR_VALUE;
    wireless_net_force(c->in[0]);
    return VC_OK;
}

static VcResult diag_radio_tcp_get(VcCtx *c) {
    const NetTcp *t = wireless_tcp();
    const uint8_t b[4] = { t->state, t->flags, t->retries, t->why };
    memcpy(c->out, b, sizeof b);
    vc_out_u16(c, 4, t->lport);
    vc_out_u16(c, 6, t->pport);
    vc_out_u32(c, 8, t->pip);
    vc_out_u16(c, 12, t->swnd);
    vc_out_u16(c, 14, t->txl);
    vc_out_u16(c, 16, t->rto_ms);
    vc_out_u16(c, 18, t->mss);
    memcpy(c->out + 20, &t->st, sizeof t->st);
    return VC_OK;
}
_Static_assert(sizeof(NetTcpStats) == 24, "DIAG.RADIO_TCP_STATUS carries 12 counters");

static VcResult diag_radio_big_get(VcCtx *c) {
    const WirelessBigSink *k = wireless_big_sink();
    const RadioSvc *s = &wireless_radio()->svc;
    const uint32_t w[7] = { k->dgrams, k->bytes, k->sum, k->gaps, k->reorder, k->wrong_src, k->other_port };
    for (unsigned i = 0; i < 7; i++) vc_out_u32(c, (uint16_t)(4u * i), w[i]);
    vc_out_u16(c, 28, k->dgrams ? k->min_len : 0);
    vc_out_u16(c, 30, k->max_len);
    vc_out_u32(c, 32, k->last_seq);
    vc_out_u8(c, 36, (uint8_t)((k->on ? 1u : 0u) | (s->big_buf ? 2u : 0u)));
    vc_out_u16(c, 38, s->big_cap);
    net_put32(c->out + 40, k->peer);   // network order, as SET takes it
    return VC_OK;
}

static VcResult diag_radio_prof_get(VcCtx *c) {
    const NetBigProf *b = &net_big_prof;
    vc_out_u32(c, 0, b->frames);
    const uint16_t t[6] = { b->csum_us, b->csum_worst, b->cb_us, b->cb_worst, b->total_us, b->total_worst };
    for (unsigned i = 0; i < 6; i++) vc_out_u16(c, (uint16_t)(4u + 2u * i), t[i]);
    vc_out_u8(c, 16, b->mode);
#if defined(DSPI_RADIO_AIRPLAY)
    const ApBenchResult *r = airplay_bench_result();
    vc_out_u16(c, 20, r->unit_first_worst);
    vc_out_u16(c, 22, r->unit_worst);
    vc_out_u16(c, 24, r->edge_worst);
    vc_out_u16(c, 26, r->over_100);
#endif
    const uint16_t h[8] = { b->mdns_last, b->mdns_worst, b->mdns_len, b->tcp_worst, b->tcp_len, b->ap_udp_worst,
                            b->ap_tx_worst, b->ap_play_worst };
    for (unsigned i = 0; i < 8; i++) vc_out_u16(c, (uint16_t)(28u + 2u * i), h[i]);
    vc_out_u8(c, 44, b->worst_tag);
    vc_out_u8(c, 45, b->pm_state);
    vc_out_u32(c, 48, (uint32_t)b->pm);
    vc_out_u32(c, 52, (uint32_t)b->btc);
    return VC_OK;
}

static VcResult diag_radio_prof_set(VcCtx *c) {
    if (c->in[0] & ~0x3Fu || ((c->in[0] & 0x20u) && c->in_len < 2)) return VC_ERR_VALUE;
    memset(&net_big_prof, 0, sizeof net_big_prof);
    net_big_prof.mode = (uint8_t)(c->in[0] & 0x0Fu);
    net_big_prof.btc_set = (c->in[0] & 0x20u) ? (int16_t)c->in[1] : -1;
    if (c->in[0] & 0x30u) net_big_prof.pm_state = 1;
    return VC_OK;
}

static VcResult diag_radio_big_set(VcCtx *c) {
    if (c->in[0] > 1 || (c->in_len != 1 && c->in_len != 5)) return VC_ERR_VALUE;
    uint32_t peer = c->in_len == 5 ? (uint32_t)c->in[1] << 24 | (uint32_t)c->in[2] << 16 | (uint32_t)c->in[3] << 8 | c->in[4] : 0;
    wireless_big_sink_config(c->in[0] != 0, peer);
    return VC_OK;
}

static VcResult diag_radio_country_get(VcCtx *c) {
    wireless_country_reply(c->out);
    return VC_OK;
}

static VcResult diag_radio_country_set(VcCtx *c) {
    if (c->in_len != 8 && c->in_len != 32) return VC_ERR_LENGTH;
    char extra[24] = { 0 };
    if (c->in_len == 32) memcpy(extra, c->in + 8, sizeof extra);
    int32_t rev;
    memcpy(&rev, c->in + 4, 4);
    return (VcResult)wireless_country_try(c->in[0], (const char *)c->in + 1, rev, extra);
}
_Static_assert(CC_PROBE_REPLY <= VC_REPLY_MAX, "DIAG.RADIO_COUNTRY exceeds the reply buffer");
#endif

#if defined(DSPI_RADIO_BENCH) && defined(DSPI_RADIO_AIRPLAY)
static VcResult diag_radio_rsa_get(VcCtx *c) {
    const ApBenchResult *r = airplay_bench_result();
    vc_out_u8(c, 0, r->state);
    vc_out_u8(c, 1, r->op);
    vc_out_u8(c, 2, r->ok);
    vc_out_u8(c, 3, r->err);
    const uint32_t a[3] = { r->wall_us, r->cpu_us, r->steps };
    for (unsigned i = 0; i < 3; i++) vc_out_u32(c, (uint16_t)(4u + 4u * i), a[i]);
    vc_out_u16(c, 16, r->worst_step_us);
    vc_out_u16(c, 18, r->worst_gap_us);
    const uint32_t b[5] = { r->units, r->passes, r->aes_bytes_per_s, r->aes_ns_per_1408, r->aes_check };
    for (unsigned i = 0; i < 5; i++) vc_out_u32(c, (uint16_t)(20u + 4u * i), b[i]);
    return VC_OK;
}

static VcResult diag_radio_rsa_set(VcCtx *c) {
    if (c->in[0] < AP_BENCH_SIGN || c->in[0] > AP_BENCH_AES) return VC_ERR_VALUE;
    return airplay_bench_start(c->in[0]) == 0 ? VC_OK : VC_ERR_STATE;
}
#endif

#ifdef DSPI_RADIO_BENCH
static VcResult diag_radio_sbc_get(VcCtx *c) {
    const SbcBenchResult *r = sbc_bench_result();
    vc_out_u8(c, 0, r->state);
    vc_out_u8(c, 1, r->ok);
    vc_out_u8(c, 2, r->passes);
    vc_out_u8(c, 3, r->passes_done);
    const uint32_t a[4] = { r->frames, r->cpu_us, r->steps, r->wall_us };
    for (unsigned i = 0; i < 4; i++) vc_out_u32(c, (uint16_t)(4u + 4u * i), a[i]);
    const uint16_t b[4] = { r->frame_min_us, r->frame_max_us, r->block_worst_us, r->step_worst_us };
    for (unsigned i = 0; i < 4; i++) vc_out_u16(c, (uint16_t)(20u + 2u * i), b[i]);
    vc_out_u32(c, 28, r->sum);
    return VC_OK;
}

static VcResult diag_radio_sbc_set(VcCtx *c) {
    return sbc_bench_start(c->in[0]) == 0 ? VC_OK : VC_ERR_STATE;
}
#endif

#ifdef DSPI_SBC_PROF
static VcResult diag_radio_sbc_prof_get(VcCtx *c) {
    if (c->addr >= SBC_PROF_KINDS) return VC_ERR_ADDRESS;
    const SbcProfKind *k = &sbc_prof.k[c->addr];
    vc_out_u8(c, 0, SBC_PROF_STAGES);
    vc_out_u8(c, 1, (uint8_t)c->addr);
    vc_out_u32(c, 4, clock_get_hz(clk_sys));
    vc_out_u32(c, 8, k->frames);
    vc_out_u32(c, 12, k->frames ? k->min : 0);
    vc_out_u32(c, 16, k->max);
    vc_out_u32(c, 20, (uint32_t)k->total);
    vc_out_u32(c, 24, (uint32_t)(k->total >> 32));
    for (unsigned i = 0; i < SBC_PROF_STAGES; i++) {
        vc_out_u32(c, (uint16_t)(28u + 8u * i), (uint32_t)k->stage[i]);
        vc_out_u32(c, (uint16_t)(32u + 8u * i), (uint32_t)(k->stage[i] >> 32));
    }
    vc_out_u32(c, 76, k->xacc);
    vc_out_u32(c, 80, k->xhit);
    vc_out_u32(c, 84, sbc_prof.lap_cyc);
    vc_out_u32(c, 88, sbc_prof.lap_ram_cyc);
    return VC_OK;
}
_Static_assert(SBC_PROF_STAGES == 6, "DIAG.RADIO_SBC_PROF carries six stages");
#endif

#ifdef DSPI_RADIO_BENCH
static VcResult diag_bt_inject_get(VcCtx *c) {
    bt_audio_inject_get(c->out);
    return VC_OK;
}

static VcResult diag_bt_inject_set(VcCtx *c) {
    int16_t ppm = (int16_t)(c->in[2] | (c->in[3] << 8));
    uint16_t stall = (uint16_t)(c->in[4] | (c->in[5] << 8));
    if (c->in[0] > 4) return VC_ERR_VALUE;
    return bt_audio_inject_set(c->in[0], ppm, c->in[1], stall) == 0 ? VC_OK : VC_ERR_STATE;
}

#ifdef DSPI_BT_AAC
static VcResult diag_bt_aac_inject_get(VcCtx *c) {
    if (c->addr >= BT_AAC_INJ_PAGES) return VC_ERR_ADDRESS;
    bt_audio_aac_inject_get(c->out, c->addr);
    return VC_OK;
}

static VcResult diag_bt_aac_inject_set(VcCtx *c) {
    if (c->addr || c->in[0] > 1 || c->in[1] > 1) return VC_ERR_VALUE;
    return bt_audio_aac_inject_set(c->in, c->in_len) == 0 ? VC_OK : VC_ERR_STATE;
}
_Static_assert(BT_AAC_INJ_LEN <= VC_REPLY_MAX, "DIAG.BT_AAC_INJECT exceeds the reply buffer");
#endif

#ifdef DSPI_BT_APTX
static VcResult diag_bt_aptx_inject_set(VcCtx *c) {
    if (c->addr || c->in[0] > 1 || c->in[1] > 1) return VC_ERR_VALUE;
    return bt_audio_aptx_inject_set(c->in, c->in_len) == 0 ? VC_OK : VC_ERR_STATE;
}
#endif

static VcResult diag_bt_headroom_get(VcCtx *c) {
    if (c->addr >= BT_HEADROOM_PAGES) return VC_ERR_ADDRESS;
    bt_audio_headroom_get(c->out, c->addr);
    return VC_OK;
}

static VcResult diag_bt_headroom_set(VcCtx *c) {
    (void)c;
    bt_audio_headroom_clear();
    return VC_OK;
}
_Static_assert(BT_HEADROOM_LEN <= VC_REPLY_MAX, "DIAG.BT_HEADROOM exceeds the reply buffer");
#endif

#ifdef DSPI_BT_PROF
static VcResult diag_bt_prof_get(VcCtx *c) {
    bt_prof_read(c->out, c->addr);
    return VC_OK;
}

static VcResult diag_bt_prof_set(VcCtx *c) {
    (void)c;
    bt_prof_reset();
    return VC_OK;
}
#endif

#ifdef DSPI_AP_PROF
static VcResult diag_ap_prof_get(VcCtx *c) {
    return airplay_prof_read(c->out, c->addr) ? VC_OK : VC_ERR_ADDRESS;
}

static VcResult diag_ap_prof_set(VcCtx *c) {
    (void)c;
    airplay_prof_clear();
    return VC_OK;
}
#endif

#ifdef DSPI_VBAN_PROBE
static VcResult diag_vban_probe_get(VcCtx *c) {
    return vban_probe_get(c->out, c->addr) ? VC_OK : VC_ERR_ADDRESS;
}

static VcResult diag_vban_probe_set(VcCtx *c) {
    (void)c;
    vban_probe_clear();
    return VC_OK;
}

static VcResult diag_vban_probe_log_get(VcCtx *c) {
    vban_probe_log(c->out, c->addr);
    return VC_OK;
}

static VcResult diag_radio_knob_get(VcCtx *c) {
    vban_probe_knob_get(c->out, c->addr);
    return VC_OK;
}

static VcResult diag_radio_knob_set(VcCtx *c) {
    return vban_probe_knob_set(c->in, c->in_len) ? VC_OK : VC_ERR_STATE;
}

static VcResult diag_vban_probe_radio_log_get(VcCtx *c) {
    vban_probe_radio_log(c->out, c->addr);
    return VC_OK;
}
_Static_assert(VBAN_PROBE_REPLY <= VC_REPLY_MAX, "DIAG.VBAN_PROBE exceeds the reply buffer");
#endif

#define VC_PAGE_DEF "pages/diag.def"
#include "vc_page_table.inc"
