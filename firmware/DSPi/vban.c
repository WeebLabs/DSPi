/*
 * vban.c: see vban.h. Not the input, VBAN only reads headers, for the auto switch. As the input it
 * holds INPUT_ARENA_WIRELESS, the lent codec_dec block and the shared playout block (vban_block()).
 */
#include "vban.h"

#include <stddef.h>
#include <string.h>
#include "airplay.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "bt_audio.h"
#include "dsp_pipeline.h"
#include "flash_storage.h"
#include "input_servo.h"
#include "output_latency.h"
#include "radio/ctrl_radio.h"
#include "radio/radio_store.h"
#include "radio/wl_share.h"
#include "usb_audio.h"
#include "wireless.h"

enum { VF_ON = 0x01, VF_AUTO = 0x02, VF_SEL = 0x04, VF_CLAIM = 0x08 };
static uint8_t  s_f;         // VF_*: VF_CLAIM, the auto switch requested the input and no stream plays yet
static uint8_t  s_ret;       // the input the auto switch left, plus one (WL_AUTO_NONE): RAM only
static uint32_t s_live_us;   // the claim's request, then the last pass with a stream: the return's clock

static VbanBlock *blk(void) { return vban_block(); }
static VbRecv *core(void) { return &vban_block()->core; }

static const uint8_t *stored_name(void) {
    static const uint8_t none[VB_NAME_LEN];
    const RadioStoreRec *r = wireless_store();
    return r ? r->vban_name : none;
}

// ---- datagrams ----

// A stream named as stored, while VBAN is not the input: the rule AirPlay's doorman follows
// (wl_share_ap_auto()), with Bluetooth's or AirPlay's stream as the other one.
static void auto_take(void) {
    if ((s_f & (VF_ON | VF_AUTO | VF_CLAIM)) != (VF_ON | VF_AUTO)) return;
    uint8_t v = wl_share_ap_auto(true, true, true, bt_audio_streaming() || airplay_playing(), input_source_change_pending,
                                 pending_input_source == INPUT_SOURCE_VBAN);
    uint8_t active = active_input_source;
    uint8_t from = wl_share_auto_from(wl_share_auto_from(active, INPUT_SOURCE_BLUETOOTH, bt_audio_auto_ret()),
                                      INPUT_SOURCE_AIRPLAY, airplay_auto_ret());
    if (v != WL_AP_TAKE || !input_source_request(INPUT_SOURCE_VBAN, INPUT_REQ_VB_AUTO)) return;
    s_ret = wl_share_auto_arm(s_ret, from, INPUT_SOURCE_VBAN);
    s_f |= VF_CLAIM;
    s_live_us = time_us_32();
    wireless_wake();
}

static void listen(const NetUdpRx *u) {
    VbHdr h;
    if (vb_parse(u->data, u->len, &h) == VB_H_OK && vb_name_match(h.name, stored_name())) auto_take();
}

static bool take(RadioSvc *s, const NetUdpRx *u) {
    if (u->dport != VB_PORT || !(s_f & VF_ON)) return false;
    if (s_f & VF_SEL) {
        vb_udp(core(), u, time_us_32());
        s->media = bt_audio_wifi_hold();
    } else {
        listen(u);
    }
    return true;
}

static bool vban_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    return take(s, u) || ctrl_radio_udp(ctx, n, s, u);
}

static bool vban_big(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
#ifdef DSPI_RADIO_BENCH
    return take(s, u) || wireless_big_sink_udp(ctx, n, s, u);
#else
    (void)ctx, (void)n;
    return take(s, u);
#endif
}

bool net_udp_cut(NetIf *n, const uint8_t *udp) {
    if (!n->ip || net_be16(udp + 2) != VB_PORT || (s_f & (VF_ON | VF_SEL)) != VF_ON) return false;
    NetUdpRx u = { 0 };
    u.dport = VB_PORT;
    u.data = udp + NET_UDP_HDR;
    u.len = (uint16_t)(net_be16(udp + 4) - NET_UDP_HDR);   // the whole datagram's: vb_parse() checks it
    listen(&u);
    return true;
}

void vban_init(NetIf *n) {
    n->on_udp = vban_udp;
    n->udp_ctx = NULL;
    n->on_big_udp = vban_big;
    n->big_ctx = NULL;
}

void vban_config(bool enabled, bool auto_sw) {
    s_f = (uint8_t)((s_f & (VF_SEL | VF_CLAIM)) | (enabled ? VF_ON : 0u) | (auto_sw ? VF_AUTO : 0u));
    if (!(enabled && auto_sw)) {
        s_ret = WL_AUTO_NONE;   // the return belongs to the auto switch
        s_f &= (uint8_t)~VF_CLAIM;
    }
    wireless_wake();
}

// The claim ends once the stream plays, or VB_TIMEOUT_US after the request without one; the return waits
// WL_SHARE_HOLD_US after the last stream (wireless_sources_spec.md section 7).
void vban_poll(RadioSvc *s, bool link) {
    uint32_t now = time_us_32();
    bool sel = (s_f & VF_SEL) != 0, live = sel && vb_live(core(), now);
    // The bench sink's buffer, if lent, gives way.
    if (sel && link && s->big_buf != blk()->big) radio_svc_lend_big(s, blk()->big, AP_BIG_BYTES);
    if ((s_f & VF_CLAIM) && (live || now - s_live_us >= VB_TIMEOUT_US)) s_f &= (uint8_t)~VF_CLAIM;
    if (live) s_live_us = now;
    bool gone = !(s_f & VF_CLAIM) && !live && now - s_live_us >= WL_SHARE_HOLD_US;
    uint8_t target = input_source_change_pending ? pending_input_source : active_input_source;
    uint8_t r = wl_share_auto_return(&s_ret, (s_f & (VF_ON | VF_AUTO)) == (VF_ON | VF_AUTO), target, INPUT_SOURCE_VBAN, gone);
    if (r != WL_AUTO_NONE) input_source_request((uint8_t)(r - 1u), INPUT_REQ_VB_AUTO);
}

bool vban_playing(void) { return (s_f & VF_SEL) && vb_live(core(), time_us_32()); }
bool vban_started(void) { return (s_f & VF_CLAIM) || vban_playing(); }
uint8_t vban_auto_ret(void) { return s_ret; }
void vban_input_chosen(void) { s_ret = WL_AUTO_NONE; }

uint8_t vban_wl_live(void) {
    const RadioBoot *rb = wireless_radio();
    return (uint8_t)((active_input_source == INPUT_SOURCE_VBAN ? 1u : 0u) |
                     ((s_f & VF_ON) && rb->net.link && rb->net.ip ? 2u : 0u) | (vban_playing() ? 4u : 0u) |
                     (s_ret != WL_AUTO_NONE ? 8u : 0u) | ((s_f & VF_CLAIM) ? 16u : 0u));
}

// ---- VBAN as the input source (main.c) ----

bool vban_selectable(void) { return (s_f & VF_ON) != 0; }
bool vban_sel(void) { return (s_f & VF_SEL) != 0; }

void vban_select(void) {
    if (s_f & VF_SEL) return;
    input_arena_claim(INPUT_ARENA_WIRELESS);
    VbanBlock *b = blk();
    memset(b, 0, offsetof(VbanBlock, map));
    VbRecv *v = &b->core;
    v->u = (uint8_t *)&input_capture_arena;
    v->u_frames = sizeof(InputCaptureArena) / 4u;
#ifdef DSPI_CODEC_OWNER
    v->u2 = (uint8_t *)codec_dec_try_claim(CODEC_OWNER_AIRPLAY);   // NULL only while the AAC bench runs
    v->u2_frames = v->u2 ? sizeof(CodecDecoder) / 4u : 0u;
#endif
    v->map = b->map;
    v->lat_ms = airplay_latency_ms();
    vb_start(v, time_us_32());
    b->skip_seen = slot_skipped_frames(0);
    s_f |= VF_SEL;
    wireless_wake();   // the large-frame buffer is lent on a full pass
}

void vban_deselect(void) {
    if (!(s_f & VF_SEL)) return;
    wireless_big_return(blk()->big);   // the radio never writes the block once it is AirPlay's
    s_f &= (uint8_t)~VF_SEL;
    wifi_input_live = false;
#ifdef DSPI_CODEC_OWNER
    codec_dec_release(CODEC_OWNER_AIRPLAY);
#endif
    input_arena_release(INPUT_ARENA_WIRELESS);
    input_servo_reset();   // park the VCXO; no longer tracking
}

// A stream at another rate is locked only while a reset is open, which is how the rate gets retuned.
bool vban_locked(void) {
    VbRecv *v = core();
    bool l = (s_f & VF_SEL) && vb_live(v, time_us_32()) && (v->rate == audio_state.freq || preset_loading);
    wifi_input_live = l;
    return l;
}

uint32_t vban_rate(void) { return wifi_input_live ? core()->rate : 0u; }

void vban_prefill_begin(void) {
    if (s_f & VF_SEL) vb_hold(core());
}

void vban_prefill_end(void) {
    if (!(s_f & VF_SEL)) return;
    blk()->skip_seen = slot_skipped_frames(0);   // the outputs were stopped: nothing skipped is owed
    vb_resync(core());
}

// Audio is not carried across the blackout: pulls are silence until the handshake after it resyncs.
void vban_flash_restart(void) {
    if (s_f & VF_SEL) vb_hold(core());
}

// Pull model, as AirPlay's: what slot 0 needs, silence included, with the time its first frame is heard.
void vban_deliver(void) {
    if (!(s_f & VF_SEL)) return;
    VbanBlock *b = blk();
    VbRecv *v = &b->core;
    if (!vban_locked() || output_type_switch_in_progress || slot_fill_at_target(0)) return;
    if (v->rate != audio_state.freq) {   // the reset's rate change is still to come; the prefill resyncs
        vb_hold(v);
        return;
    }
    uint32_t min_frames, n = producer_block_bounds(&min_frames);
    if (!n) return;
    if (n > 192u) n = 192u;
    uint32_t now = time_us_32(), fill;
    if (!get_slot_consumer_fill_frames(0, &fill)) fill = output_ring_target_frames;
    int16_t pcm[192][2];
    vb_pull(v, pcm, n, now, (uint32_t)((uint64_t)fill * 1000000u / v->rate));
    for (uint32_t i = 0; i < n; i++) {   // the preamp is read once a pull, as the S/PDIF poll does
        buf_l[i] = (float)pcm[i][0] * (1.0f / 32768.0f) * global_preamp_linear[0];
        buf_r[i] = (float)pcm[i][1] * (1.0f / 32768.0f) * global_preamp_linear[1];
    }
    process_input_block(n);
    uint32_t sk = slot_skipped_frames(0);
    int32_t dsk = (int32_t)(sk - b->skip_seen);
    b->skip_seen = sk;
    vb_skipped(v, dsk > 0 ? (uint32_t)dsk : 0u);
}

static float play_hz(void) { return (float)core()->rate * (1.0f + core()->ppm * 1e-6f); }

void vban_seed_servo(void) {
    if (wifi_input_live) input_servo_seed(play_hz(), core()->rate);
}

void vban_servo(void) {
    VbanBlock *b = blk();
    if (!(s_f & VF_SEL) || !wifi_input_live || audio_state.freq != b->core.rate) return;
    vb_tick(&b->core, time_us_32());
    if (input_servo_tick_due(&b->servo_us)) input_servo_apply(play_hz(), -1);
}

// ---- RADIO.VBAN_STATUS and RADIO.VBAN_NAME (layouts: pages/radio.def) ----

static void put16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

void vban_status(uint8_t out[VBAN_STATUS_LEN]) {
    memset(out, 0, VBAN_STATUS_LEN);
    out[0] = (uint8_t)(s_f & (VF_ON | VF_AUTO | VF_SEL));
    out[132] = (uint8_t)((s_ret != WL_AUTO_NONE ? 1u : 0u) | ((s_f & VF_CLAIM) ? 2u : 0u));
    out[133] = s_ret;
    if (!(s_f & VF_SEL)) return;
    VbanBlock *b = blk();
    VbRecv *v = &b->core;
    uint32_t now = time_us_32();
    bool live = vb_live(v, now);
    const RadioBoot *rb = wireless_radio();
    out[0] |= (uint8_t)((wifi_input_live ? 8u : 0u) | (live ? 16u : 0u) | (live && v->hold ? 32u : 0u) |
                        (rb->svc.big_buf == b->big ? 64u : 0u) | (v->u2 ? 128u : 0u));
    out[1] = v->state;
    if (live) {
        out[2] = (uint8_t)(v->hdr[2] + 1u);
        out[3] = v->hdr[3];
        out[4] = (uint8_t)(v->src >> 24), out[5] = (uint8_t)(v->src >> 16), out[6] = (uint8_t)(v->src >> 8);
        out[7] = (uint8_t)v->src;
        put16(out + 8, v->sport);
        put16(out + 10, v->spp);
        memcpy(out + 12, v->name, VB_NAME_LEN);
        put32(out + 28, v->rate);
        put16(out + 32, (uint16_t)(v->lat_us / 1000u));
    }
    put16(out + 34, vb_max_ms(v, live ? v->rate : 48000u));
    put32(out + 36, v->n);
    put32(out + 40, vb_fill(v));
    const VbStats *st = &v->st;
    const uint32_t c[10] = { st->packets, st->bytes, st->lost, st->late, st->reorder, st->dup, st->foreign,
                             st->refused, st->bad, st->overflow };
    memcpy(out + 44, c, sizeof c);
    put32(out + 84, st->max_gap_us);
    memcpy(out + 88, st->hist, sizeof st->hist);
    put32(out + 100, st->underruns);
    put32(out + 104, st->silent);
    put32(out + 108, st->resyncs);
    put32(out + 112, st->skips);
    put32(out + 116, (uint32_t)(int32_t)(v->ppm * 100.0f));
    put32(out + 120, (uint32_t)v->err_us);
    put16(out + 124, st->windows);
    put16(out + 126, st->streams);
    put32(out + 128, st->packets ? (now - v->last_us) / 1000u : 0xFFFFFFFFu);
    _Static_assert(VBAN_STATUS_LEN == 134u, "RADIO.VBAN_STATUS length is in pages/radio.def");
}

void vban_status_clear(void) {
    if (s_f & VF_SEL) vb_clear(core());
}
