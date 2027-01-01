/*
 * radio_svc.c: per-pass radio service once F2 is up (SDK-free).
 * Protocol: Documentation/Features/wifi_bluetooth/research_bus.md sections 2.9 and 5.
 */
#include "radio_svc.h"
#include "bt_prof.h"
#include "radio_ram.h"

#include <string.h>

#ifdef DSPI_VBAN_PROBE
#include "vban_probe.h"
#define VP_DROP(why, len) vban_probe_drop(why, len)
#else
#define VP_DROP(why, len) ((void)0)
#endif

_Alignas(4) uint8_t radio_pkt[RADIO_PKT_BYTES];

#define SYNC_TIMEOUT_US  200u
#define XFER_TIMEOUT_US  20000u     // an asynchronous transfer with no progress this long is aborted
#define PAUSE_BP_ADDR    0x00000100u
#define PAUSE_F1_BYTES   64u
#define PAUSE_F1_HEAD    8u
#define PAUSE_VER_LEN    128u
#define BODY_CAP         (RADIO_PKT_BYTES - SDPCM_PEEK_LEN)

// Kinds that land in radio_pkt come first: pkt_owned() tests them with one compare.
enum { KIND_RESP = 0, KIND_EVENT, KIND_DATA, KIND_DISCARD, KIND_BIG };
#ifdef DSPI_RADIO_BENCH
enum { PS_START = 0, PS_F1_HELD, PS_F2_WAIT, PS_F2_HOLD, PS_F2_RESUMED };
#endif

static uint32_t now_us(const RadioSvc *s) { return s->bus->ops->now_us(s->bus->ctx); }
static bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }
static uint16_t round4(uint32_t n) { return (uint16_t)((n + 3u) & ~3u); }
static uint16_t peek_len(const RadioSvc *s) {
    uint16_t p = round4(s->rx_frame_len);
    return p < SDPCM_PEEK_LEN ? p : (uint16_t)SDPCM_PEEK_LEN;
}

// Stall timeouts count from the last segment issued, not the transfer start: a main loop
// held off for tens of ms must not abort a healthy transfer that only needs re-arming.
static void xfer_mark(RadioSvc *s, uint32_t now) {
    s->xfer_seg = s->bus->seg_i;
    s->xfer_t0 = now;
}

uint32_t radio_svc_now(const RadioSvc *s) { return now_us(s); }

void radio_svc_init(RadioSvc *s, RadioBus *bus) {
    memset(s, 0, sizeof *s);
    s->bus = bus;
    sdpcm_init(&s->sdpcm);
}

// ---- ioctl engine ----

static void ioctl_fail(RadioSvc *s, int err) {
    s->ioctl_state = RADIO_IOCTL_FAILED;
    s->ioctl_err = (int8_t)err;
}

static bool pkt_owned(const RadioSvc *s) {
    // A large frame lands in the lent buffer, never in radio_pkt.
    if (s->tx_eth_len || s->rx_held || (s->rx_phase == RADIO_RX_BODY && s->rx_kind < KIND_DISCARD))
        return true;
#ifdef DSPI_RADIO_BENCH
    return s->pause.state == RADIO_PAUSE_RUNNING && s->pause.fn == 1;
#else
    return false;
#endif
}

static int ioctl_check(const RadioSvc *s, uint32_t payload_len) {
    if (s->ioctl_state != RADIO_IOCTL_IDLE || pkt_owned(s)) return RADIO_ERR_BUSY;
    if (SDPCM_CTL_HDR_LEN + payload_len > RADIO_PKT_BYTES) return RADIO_ERR_ARG;
    return RADIO_OK;
}

// Payload bytes [0, used) are already in radio_pkt; zero the padding up to the word end.
static void ioctl_queue(RadioSvc *s, uint32_t cmd, bool set, uint16_t used, uint16_t resp_cap) {
    uint16_t end = round4(SDPCM_CTL_HDR_LEN + used);
    memset(radio_pkt + SDPCM_CTL_HDR_LEN + used, 0, (size_t)(end - SDPCM_CTL_HDR_LEN - used));
    s->ioctl_cmd = cmd;
    s->ioctl_set = set;
    s->tx_head_len = used;
    s->tx_body = NULL;
    s->tx_body_len = 0;
    s->ioctl_resp_cap = resp_cap;
    s->ioctl_len = 0;
    s->ioctl_status = 0;
    s->ioctl_if = 0;
    s->ioctl_err = 0;
    s->ioctl_deadline = now_us(s) + RADIO_IOCTL_TIMEOUT_US;
    s->ioctl_rx_seen = false;
    s->ioctl_state = RADIO_IOCTL_QUEUED;
#ifdef DSPI_VBAN_PROBE
    const uint8_t *nm = radio_pkt + SDPCM_CTL_HDR_LEN;
    if ((cmd == WLC_SET_VAR || cmd == WLC_GET_VAR) && !memcmp(nm, "bsscfg:", 7)) nm += 7;
    uint32_t tag = cmd == WLC_SET_VAR || cmd == WLC_GET_VAR ? (uint32_t)nm[0] | (uint32_t)nm[1] << 8 |
                   (uint32_t)nm[2] << 16 | (uint32_t)nm[3] << 24 : 0u;
    vban_probe_note(VP_EV_IOCTL, (uint16_t)(cmd | (set ? 0x8000u : 0u)), tag);
#endif
}

int radio_ioctl_start(RadioSvc *s, uint32_t cmd, bool set, const void *payload,
                      uint16_t len, uint16_t resp_len) {
    uint32_t total = (uint32_t)len + (set ? 0u : resp_len);
    int r = ioctl_check(s, total);
    if (r) return r;
    uint8_t *p = radio_pkt + SDPCM_CTL_HDR_LEN;
    if (len) memmove(p, payload, len);
    memset(p + len, 0, total - len);
    ioctl_queue(s, cmd, set, (uint16_t)total, resp_len);
    return RADIO_OK;
}

int radio_iovar_set(RadioSvc *s, const char *name, const void *val, uint16_t len) {
    size_t n = strlen(name) + 1;
    uint32_t total = (uint32_t)n + len;
    int r = ioctl_check(s, total);
    if (r) return r;
    uint8_t *p = radio_pkt + SDPCM_CTL_HDR_LEN;
    memcpy(p, name, n);
    if (len) memmove(p + n, val, len);
    ioctl_queue(s, WLC_SET_VAR, true, (uint16_t)total, 0);
    return RADIO_OK;
}

int radio_ioctl_set_parts(RadioSvc *s, uint32_t cmd, const char *name, const void *a, uint16_t alen,
                          const void *b, uint16_t blen, uint16_t vlen) {
    size_t n = name ? strlen(name) + 1 : 0;
    if ((uint32_t)alen + blen > vlen) return RADIO_ERR_ARG;
    uint32_t total = (uint32_t)n + vlen;
    int r = ioctl_check(s, total);
    if (r) return r;
    uint8_t *p = radio_pkt + SDPCM_CTL_HDR_LEN;
    if (n) memcpy(p, name, n);
    if (alen) memcpy(p + n, a, alen);
    if (blen) memcpy(p + n + alen, b, blen);
    memset(p + n + alen + blen, 0, vlen - alen - blen);
    ioctl_queue(s, name ? WLC_SET_VAR : cmd, true, (uint16_t)total, 0);
    return RADIO_OK;
}

int radio_iovar_get(RadioSvc *s, const char *name, uint16_t resp_len) {
    size_t n = strlen(name) + 1;
    if (n > RADIO_PKT_BYTES) return RADIO_ERR_ARG;
    return radio_ioctl_start(s, WLC_GET_VAR, false, name, (uint16_t)n, resp_len);
}

int radio_ioctl_start_gather(RadioSvc *s, uint32_t cmd, const void *head, uint16_t head_len,
                             const void *body, uint16_t body_len) {
    if ((head_len & 3u) || (body_len && (!body || ((uintptr_t)body & 3u))) ||
        SDPCM_CTL_HDR_LEN + (uint32_t)head_len + body_len > RADIO_F2_MAX)
        return RADIO_ERR_ARG;
    int r = ioctl_check(s, head_len);
    if (r) return r;
    if (head_len) memmove(radio_pkt + SDPCM_CTL_HDR_LEN, head, head_len);
    ioctl_queue(s, cmd, true, head_len, 0);
    s->tx_body = body;
    s->tx_body_len = body_len;
    s->tx_tail = 0;
    uint16_t whole = (uint16_t)(body_len & ~3u);
    if (body_len & 3u) memcpy(&s->tx_tail, s->tx_body + whole, body_len & 3u);
    return RADIO_OK;
}

#ifdef DSPI_VBAN_PROBE
int radio_ioctl_get_big(RadioSvc *s, uint32_t cmd, const void *head, uint16_t head_len, uint8_t *buf,
                        uint16_t body_len, uint16_t cap) {
    if (SDPCM_CTL_HDR_LEN + (uint32_t)head_len + body_len > cap) return RADIO_ERR_ARG;
    int r = radio_ioctl_start_gather(s, cmd, head, head_len, buf, body_len);
    if (r) return r;
    s->ioctl_set = false;
    s->ioctl_resp_cap = (uint16_t)(head_len + body_len);
    s->vp_resp = buf;
    s->vp_cap = cap;
    return RADIO_OK;
}
#endif

int radio_ioctl_poll(RadioSvc *s, uint16_t *resp_len, int32_t *status) {
    switch (s->ioctl_state) {
    case RADIO_IOCTL_IDLE:
        return RADIO_ERR_ARG;
    case RADIO_IOCTL_DONE:
        s->ioctl_state = RADIO_IOCTL_IDLE;
        if (status) *status = s->ioctl_status;
        if (s->ioctl_status != 0) return RADIO_ERR_IOCTL;
        if (resp_len) *resp_len = s->ioctl_len;
        return RADIO_OK;
    case RADIO_IOCTL_FAILED:
        s->ioctl_state = RADIO_IOCTL_IDLE;
        return s->ioctl_err ? s->ioctl_err : RADIO_ERR_TIMEOUT;
    default:
        return RADIO_PENDING;
    }
}

bool RADIO_HOT_RAM(radio_ioctl_idle)(const RadioSvc *s) { return s->ioctl_state == RADIO_IOCTL_IDLE; }

// ---- Ethernet TX ----

// A response arriving while a request waits takes radio_pkt back from a queued frame.
bool RADIO_HOT_RAM(radio_pkt_free)(const RadioSvc *s) {
    uint8_t st = s->ioctl_state;
    return !pkt_owned(s) && s->rx_phase != RADIO_RX_TX && s->rx_phase != RADIO_RX_HDR &&
           st != RADIO_IOCTL_QUEUED && st != RADIO_IOCTL_SENDING && st != RADIO_IOCTL_DONE;
}

// No credit above the control reserve: the frame is refused at once rather than queued, so
// it never holds radio_pkt (and with it the ioctl engine) while the radio withholds credit.
static bool eth_tx_ok(const RadioSvc *s) { return radio_pkt_free(s) && sdpcm_can_send(&s->sdpcm, true); }

bool radio_svc_spare_credit(const RadioSvc *s) { return sdpcm_can_send(&s->sdpcm, true); }

uint8_t *RADIO_UDP_RAM(radio_eth_tx_buf)(RadioSvc *s) { return eth_tx_ok(s) ? radio_pkt + RADIO_ETH_OFF : NULL; }

int RADIO_UDP_RAM(radio_eth_send)(RadioSvc *s, uint16_t len) {
    if (len > RADIO_ETH_MAX) return RADIO_ERR_ARG;
    if (!eth_tx_ok(s)) return RADIO_ERR_BUSY;
    if (len < 60u) {
        memset(radio_pkt + RADIO_ETH_OFF + len, 0, 60u - len);
        len = 60u;
    }
#ifdef DSPI_VBAN_PROBE
    vban_probe_tx(radio_pkt + RADIO_ETH_OFF, len);
#endif
    s->tx_eth_len = (uint16_t)(RADIO_ETH_OFF + len);
    s->tx_eth_deadline = now_us(s) + RADIO_ETH_TX_TIMEOUT_US;
    return RADIO_OK;
}

static void eth_drop(RadioSvc *s) {
    s->tx_eth = false;
    s->tx_eth_len = 0;
    s->stats.eth_drops++;
}

static void eth_send(RadioSvc *s) {
    sdpcm_build_data(&s->sdpcm, radio_pkt, (uint16_t)(s->tx_eth_len - RADIO_ETH_OFF));
    uint16_t total = round4(s->tx_eth_len);
    memset(radio_pkt + s->tx_eth_len, 0, (size_t)(total - s->tx_eth_len));
    RadioSeg seg = { radio_pkt, total, 0, 0 };
    if (radio_bus_start(s->bus, radio_cmd(true, RADIO_FN_WLAN, 0, total), &seg, 1) < 0) {
        eth_drop(s);
        return;
    }
    s->tx_eth = true;
    s->rx_phase = RADIO_RX_TX;
    xfer_mark(s, now_us(s));
}

static void ioctl_send(RadioSvc *s) {
    uint16_t payload = (uint16_t)(s->tx_head_len + s->tx_body_len);
    sdpcm_build_ioctl(&s->sdpcm, radio_pkt, s->ioctl_cmd, s->ioctl_set, s->ioctl_if, payload);
    RadioSeg seg[3];
    uint8_t n = 0;
    uint16_t head = round4(SDPCM_CTL_HDR_LEN + s->tx_head_len);
    uint32_t total = head;
    RadioSeg h = { radio_pkt, head, 0, 0 };
    seg[n++] = h;
    uint16_t whole = (uint16_t)(s->tx_body_len & ~3u);
    if (whole) {
        RadioSeg b = { (void *)(uintptr_t)s->tx_body, whole, 0, 0 };
        seg[n++] = b;
        total += whole;
    }
    if (s->tx_body_len & 3u) {
        RadioSeg t = { &s->tx_tail, 4, 0, 0 };
        seg[n++] = t;
        total += 4;
    }
    int r = radio_bus_start(s->bus, radio_cmd(true, RADIO_FN_WLAN, 0, total), seg, n);
    if (r < 0) {
        ioctl_fail(s, r);
        return;
    }
    s->ioctl_state = RADIO_IOCTL_SENDING;
    s->rx_phase = RADIO_RX_TX;
    xfer_mark(s, now_us(s));
}

// ---- F2 receive ----

static void rx_complete(RadioSvc *s) {
    int r = radio_bus_finish(s->bus);
    s->rx_phase = RADIO_RX_IDLE;
    if (s->rx_kind == KIND_DISCARD) return;
#ifdef DSPI_VBAN_PROBE
    if (s->rx_kind == KIND_RESP && s->vp_whole && r >= 0) {
        uint8_t *f = s->vp_resp;
        s->vp_whole = false;
        memcpy(f, s->rx_hdr, peek_len(s));
        if (s->rx_cdc_late) {
            CdcHdr cdc;
            cdc_parse(f + s->rx_off - CDC_HDR_LEN, CDC_HDR_LEN, &cdc);
            if (cdc.id != s->sdpcm.ioctl_id) return;
            if (cdc.len < s->rx_copy) s->rx_copy = (uint16_t)cdc.len;
            s->ioctl_status = cdc.status;
        }
        memmove(f, f + s->rx_off, s->rx_copy);
        s->ioctl_len = s->rx_copy;
        s->ioctl_state = RADIO_IOCTL_DONE;
        s->handed++;
        return;
    }
    s->vp_whole = false;
#endif
    if (r < 0) {
        s->stats.frame_errors++;
        VP_DROP(VP_DROP_BUS, s->rx_frame_len);
        if (s->rx_kind == KIND_RESP) ioctl_fail(s, r);
        return;
    }
    if (s->rx_kind == KIND_BIG) {
        // The buffer starts at frame byte (rx_off & ~3); the body after the peek is already there.
        uint16_t base = (uint16_t)(s->rx_off & ~3u);
        memcpy(s->big_buf, (const uint8_t *)s->rx_hdr + base, (size_t)(peek_len(s) - base));
        s->big_held = true;
        return;
    }
    memcpy(radio_pkt, s->rx_hdr, peek_len(s));
    if (s->rx_kind == KIND_DATA) {
        s->rx_held = true;   // handed up on the next pass, so the read and the IP work never share one
        return;
    }
    if (s->rx_kind == KIND_RESP) {
        if (s->rx_cdc_late) {
            CdcHdr cdc;
            cdc_parse(radio_pkt + s->rx_off - CDC_HDR_LEN, CDC_HDR_LEN, &cdc);
            if (cdc.id != s->sdpcm.ioctl_id) {
                s->stats.rx_discards++;
                return;
            }
            if (cdc.len < s->rx_copy) s->rx_copy = (uint16_t)cdc.len;
            s->ioctl_status = cdc.status;
        }
        memmove(radio_pkt, radio_pkt + s->rx_off, s->rx_copy);
        s->ioctl_len = s->rx_copy;
        s->ioctl_state = RADIO_IOCTL_DONE;
        s->handed++;
        return;
    }
    uint16_t avail = s->rx_frame_len < RADIO_PKT_BYTES ? s->rx_frame_len : (uint16_t)RADIO_PKT_BYTES;
    RadioEvent ev;
    int off = bdc_payload_offset(radio_pkt + s->rx_off, (uint16_t)(avail - s->rx_off));
    // Two event-channel frames without a Broadcom event arrive at every boot: dropped, not errors.
    if (off < 0 || radio_event_parse(radio_pkt + s->rx_off + off,
                                     (uint16_t)(avail - s->rx_off - off), &ev) < 0) {
        s->stats.rx_discards++;
        VP_DROP(VP_DROP_EVENT, s->rx_frame_len);
        return;
    }
    s->stats.events++;
    s->handed++;
    if (s->on_event) s->on_event(s->ev_ctx, &ev);
}

// A held data frame: rx_off is the Ethernet offset (late: the BDC offset), rx_copy the frame length.
static void eth_deliver(RadioSvc *s) {
    s->rx_held = false;
    uint16_t kept = s->rx_copy < RADIO_PKT_BYTES ? s->rx_copy : (uint16_t)RADIO_PKT_BYTES;
    if (s->rx_cdc_late) {
        uint32_t e = s->rx_off + BDC_HDR_LEN;
        if (e <= kept) e += 4u * radio_pkt[s->rx_off + 3];
        if (e >= kept ||
            !s->eth_filter(s->ev_ctx, radio_pkt + e, (uint16_t)(kept - e), (uint16_t)(s->rx_copy - e))) {
            s->stats.rx_discards++;
            VP_DROP(VP_DROP_FILTER, s->rx_copy);
            return;
        }
        s->rx_off = (uint16_t)e;
    }
    uint16_t have = (uint16_t)(kept - s->rx_off), len = (uint16_t)(s->rx_copy - s->rx_off);
    if (have > RADIO_ETH_MAX) have = RADIO_ETH_MAX;
    if (s->rx_off != RADIO_ETH_OFF) memmove(radio_pkt + RADIO_ETH_OFF, radio_pkt + s->rx_off, have);
    s->media = false;
    s->on_eth(s->ev_ctx, s, radio_pkt + RADIO_ETH_OFF, have, len);
    if (!s->media) s->handed++;
}

static void xfer_abort(RadioSvc *s);

static void big_deliver(RadioSvc *s) {
    s->big_held = false;
    s->media = false;
    if (s->on_big && s->big_buf)
        s->on_big(s->ev_ctx, s, s->big_buf + (s->rx_off & 3u), (uint16_t)(s->rx_copy - s->rx_off));
    if (!s->media) s->handed++;
}

void radio_svc_lend_big(RadioSvc *s, uint8_t *buf, uint16_t cap) {
    radio_svc_take_big(s);
    if (!buf || ((uintptr_t)buf & 3u) || cap < RADIO_PKT_BYTES) return;
    s->big_buf = buf;
    s->big_cap = (uint16_t)(cap & ~3u);
}

// Destination chosen: fetch what is kept, discard the rest through the bus remainder.
static void rx_go(RadioSvc *s) {
    RadioBus *b = s->bus;
    uint16_t padded = round4(s->rx_frame_len), peek = peek_len(s);
    uint16_t want = 0;
    if (s->rx_kind == KIND_BIG) {
        if (b->state == RADIO_BUS_HELD) {
            radio_bus_append_rx(b, s->big_buf + (peek - (s->rx_off & ~3u)), (uint16_t)(padded - peek));
            radio_bus_resume(b);
        }
        s->rx_phase = RADIO_RX_BODY;
        xfer_mark(s, now_us(s));
        if (radio_bus_poll(b) == RADIO_BUS_DONE) rx_complete(s);
        else radio_bus_expect(b, (uint32_t)padded - peek);
        return;
    }
#ifdef DSPI_VBAN_PROBE
    if (s->rx_kind == KIND_RESP && s->vp_whole) {
        if (b->state == RADIO_BUS_HELD) {
            if (padded > peek) radio_bus_append_rx(b, s->vp_resp + peek, (uint16_t)(padded - peek));
            radio_bus_resume(b);
        }
        s->rx_phase = RADIO_RX_BODY;
        xfer_mark(s, now_us(s));
        if (radio_bus_poll(b) == RADIO_BUS_DONE) rx_complete(s);
        else radio_bus_expect(b, (uint32_t)padded - peek);
        return;
    }
#endif
    if (s->rx_kind == KIND_RESP) {
        uint32_t end = (uint32_t)s->rx_off + s->rx_copy;
        if (end > peek) want = round4(end - peek);
    } else if (s->rx_kind == KIND_EVENT || s->rx_kind == KIND_DATA) {
        want = (uint16_t)(padded - peek);
        if (want > BODY_CAP) {
            want = BODY_CAP;
            s->stats.rx_discards++;
            VP_DROP(VP_DROP_CUT, s->rx_frame_len);
        }
    }
    if (want > padded - peek) want = (uint16_t)(padded - peek);
    if (b->state == RADIO_BUS_HELD) {
        if (want) radio_bus_append_rx(b, radio_pkt + SDPCM_PEEK_LEN, want);
        radio_bus_resume(b);
    }
    s->rx_phase = RADIO_RX_BODY;
    xfer_mark(s, now_us(s));
    if (radio_bus_poll(b) == RADIO_BUS_DONE) rx_complete(s);
    else radio_bus_expect(b, (uint32_t)padded - peek);
}

#ifdef DSPI_RADIO_BENCH
static bool pause_wants_frame(const RadioSvc *s) {
    return s->pause.state == RADIO_PAUSE_RUNNING && s->pause.fn == 2 && s->pause_step == PS_F2_WAIT;
}
#endif

// Data frame: the filter decides from the Ethernet header in the peek, then the frame is
// kept only while radio_pkt is free. Short frames arrive with the SDPCM header padded past
// the peek (as ioctl responses do); those are filtered once read.
static void rx_data(RadioSvc *s, const uint8_t *h, uint16_t avail, const SdpcmRx *rx) {
    bool late = rx->hdr_len + BDC_HDR_LEN > avail;
    uint32_t eth = (uint32_t)rx->hdr_len + BDC_HDR_LEN;
    if (!late) eth += 4u * h[rx->hdr_len + 3];
    if (eth >= rx->len || eth >= RADIO_PKT_BYTES) {
        s->stats.rx_discards++;
        VP_DROP(VP_DROP_HDR, rx->len);
        return;
    }
    if (!late) {
        uint16_t seen = (uint16_t)(avail > eth ? avail - eth : 0);
        if (!s->eth_filter(s->ev_ctx, h + eth, seen, (uint16_t)(rx->len - eth))) {
            s->stats.rx_discards++;
            VP_DROP(VP_DROP_FILTER, rx->len);
            return;
        }
        // The lent buffer starts at the word holding the Ethernet header, so the body after the
        // peek lands word aligned. Frames too long for it are cut and dropped as without one.
        uint32_t base = eth & ~3u;
        if (rx->len > RADIO_PKT_BYTES && s->big_buf && base < avail &&
            round4(s->rx_frame_len) - base <= s->big_cap) {
            s->rx_kind = KIND_BIG;
            s->rx_off = (uint16_t)eth;
            s->rx_copy = rx->len;
            return;
        }
    }
    if (s->ioctl_state == RADIO_IOCTL_QUEUED || s->tx_eth_len) {
        s->stats.rx_discards++;
        s->stats.eth_drops++;
        VP_DROP(VP_DROP_BUSY, rx->len);
        return;
    }
    s->rx_kind = KIND_DATA;
    s->rx_cdc_late = late;
    s->rx_off = (uint16_t)(late ? rx->hdr_len : eth);
    s->rx_copy = rx->len;
}

// Header peek is in rx_hdr with CS still low: parse it and choose the destination.
static void rx_header(RadioSvc *s) {
    const uint8_t *h = (const uint8_t *)s->rx_hdr;
    uint16_t len = s->rx_frame_len, peek = peek_len(s);
    uint16_t avail = peek < len ? peek : len;
    SdpcmRx rx;
    CdcHdr cdc;
    s->rx_kind = KIND_DISCARD;
    s->stats.f2_rx++;
    if (s->ioctl_state == RADIO_IOCTL_QUEUED) s->ioctl_rx_seen = true;
#ifdef DSPI_VBAN_PROBE
    uint8_t vp_prev = s->sdpcm.rx_seq;
    bool vp_bad = false;
#endif
    if (sdpcm_parse(&s->sdpcm, h, avail, &rx) < 0 || rx.len > len) {
        s->stats.frame_errors++;
        VP_DROP(VP_DROP_FRAME, len);
#ifdef DSPI_VBAN_PROBE
        vp_bad = true;
#endif
    } else if (rx.credit_only) {
        // credit already applied by the parse
    } else if (rx.chan == SDPCM_CHAN_CONTROL) {
        // The radio may pad the SDPCM header far past the peek (224 bytes seen on a GET
        // response). Then the CDC header is checked once the frame is in radio_pkt.
        uint32_t off = (uint32_t)rx.hdr_len + CDC_HDR_LEN;
        bool late = off > avail;
        if (off > rx.len || (!late && cdc_parse(h + rx.hdr_len, CDC_HDR_LEN, &cdc) < 0)) {
            s->stats.frame_errors++;
        } else if (s->ioctl_state == RADIO_IOCTL_WAIT && off <= RADIO_PKT_BYTES &&
                   (late || cdc.id == s->sdpcm.ioctl_id)) {
            uint32_t plen = rx.len - off;
            if (!late && cdc.len < plen) plen = cdc.len;
            if (plen > s->ioctl_resp_cap) plen = s->ioctl_resp_cap;
            if (off + plen > RADIO_PKT_BYTES) plen = RADIO_PKT_BYTES - off;
#ifdef DSPI_VBAN_PROBE
            s->vp_whole = s->vp_resp && round4(len) <= s->vp_cap;
            if (s->vp_whole) {
                plen = rx.len - off;
                if (!late && cdc.len < plen) plen = cdc.len;
                if (plen > s->ioctl_resp_cap) plen = s->ioctl_resp_cap;
            }
#endif
            if (s->tx_eth_len) eth_drop(s);
            s->rx_kind = KIND_RESP;
            s->rx_cdc_late = late;
            s->rx_off = (uint16_t)off;
            s->rx_copy = (uint16_t)plen;
            if (!late) s->ioctl_status = cdc.status;
#ifdef DSPI_RADIO_BENCH
            if (pause_wants_frame(s)) {
                s->pause_step = PS_F2_HOLD;
                s->pause_t0 = now_us(s);
                s->pause_until = s->pause_t0 + (uint32_t)s->pause.hold_ms * 1000u;
                s->ioctl_deadline = s->pause_until + RADIO_IOCTL_TIMEOUT_US;
                return;
            }
#endif
        } else {
            s->stats.rx_discards++;
        }
    } else if (rx.chan == SDPCM_CHAN_EVENT && s->ioctl_state != RADIO_IOCTL_QUEUED) {
        if (s->tx_eth_len) eth_drop(s);   // an event matters more than one reply
        s->rx_kind = KIND_EVENT;
        s->rx_off = rx.hdr_len;
    } else if (rx.chan == SDPCM_CHAN_DATA && s->eth_filter && s->on_eth) {
        rx_data(s, h, avail, &rx);
    } else {
        s->stats.rx_discards++;   // data, unknown channel, or an event while a request waits
        VP_DROP(VP_DROP_CHAN, (uint16_t)(rx.chan << 12 | (rx.len & 0xFFFu)));
    }
#ifdef DSPI_VBAN_PROBE
    if (!vp_bad) vban_probe_rx_seq(vp_prev, rx.seq, s->sdpcm.flow);
#endif
    rx_go(s);
}

static bool rx_start(RadioSvc *s) {
    RadioBus *b = s->bus;
    if (!(b->status & RADIO_ST_F2_PKT_AVAIL)) return false;
    uint16_t len = (uint16_t)RADIO_ST_F2_PKT_LEN(b->status);
    if (len == 0) {
        // A length the bus cannot read: terminate the frame in the radio.
        s->stats.frame_errors++;
        radio_reg_write(b, RADIO_FN_BP, RADIO_F1_FRAME_CTRL, 1, 1);
        return true;
    }
    s->rx_frame_len = len;
    if (radio_f2_read_start(b, len, s->rx_hdr, peek_len(s)) < 0) return false;
    s->rx_phase = RADIO_RX_HDR;
    if (radio_bus_wait(b, SYNC_TIMEOUT_US) < 0) {
        s->stats.frame_errors++;
        s->rx_phase = RADIO_RX_IDLE;
        return true;
    }
    rx_header(s);
    return true;
}

// ---- bench bus-pause test ----
#ifdef DSPI_RADIO_BENCH

static void pause_end(RadioSvc *s, bool check_pattern) {
    RadioPauseResult *p = &s->pause;
    if (check_pattern) {
        uint32_t v = 0;
        if (radio_reg_read(s->bus, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) < 0 || v != RADIO_TEST_PATTERN)
            p->pattern_fails++;
    }
    p->runs++;
    p->state = RADIO_PAUSE_DONE;
    s->pause_step = PS_START;
}

static void pause_f1_finish(RadioSvc *s, bool quiesce) {
    RadioBus *b = s->bus;
    RadioPauseResult *p = &s->pause;
    p->last_held_us = now_us(s) - s->pause_t0;
    radio_bus_resume(b);
    int r = radio_bus_wait(b, SYNC_TIMEOUT_US);
    if (r == RADIO_OK) r = radio_bus_finish(b);
    s->rx_phase = RADIO_RX_IDLE;
    if (r < 0) p->errors++;
    else if (memcmp(radio_pkt, radio_pkt + PAUSE_F1_BYTES, PAUSE_F1_BYTES) != 0) p->mismatches++;
    if (quiesce) p->quiesced++;
    pause_end(s, !quiesce);
}

// Reference read into radio_pkt[0..63], then the same read held after 8 data bytes.
static int pause_f1_hold(RadioSvc *s) {
    RadioBus *b = s->bus;
    int r = radio_bp_read(b, PAUSE_BP_ADDR, radio_pkt, PAUSE_F1_BYTES);
    if (r < 0) return r;
    RadioSeg seg[2] = {
        { radio_pkt + PAUSE_F1_BYTES, PAUSE_F1_HEAD, 1, 1 },
        { radio_pkt + PAUSE_F1_BYTES + PAUSE_F1_HEAD, PAUSE_F1_BYTES - PAUSE_F1_HEAD, 1, 0 },
    };
    uint32_t f1 = (PAUSE_BP_ADDR & (RADIO_WINDOW_SIZE - 1u)) | 0x8000u;
    r = radio_bus_start(b, radio_cmd(false, RADIO_FN_BP, f1, PAUSE_F1_BYTES), seg, 2);
    if (r < 0) return r;
    r = radio_bus_wait(b, SYNC_TIMEOUT_US);
    if (r < 0) return r;
    if (b->state != RADIO_BUS_HELD) {
        radio_bus_finish(b);
        return RADIO_ERR_ARG;
    }
    s->pause_t0 = now_us(s);
    s->pause_until = s->pause_t0 + (uint32_t)s->pause.hold_ms * 1000u;
    s->pause_step = PS_F1_HELD;
    s->rx_phase = RADIO_RX_PAUSE;
    return RADIO_OK;
}

// Returns true when the pause run used the bus this pass.
static bool pause_poll(RadioSvc *s) {
    RadioPauseResult *p = &s->pause;
    if (p->fn == 1) {
        if (pause_f1_hold(s) < 0) {
            p->errors++;
            pause_end(s, true);
        }
        return true;
    }
    if (s->pause_step == PS_START) {
        if (s->ioctl_state != RADIO_IOCTL_IDLE) return false;
        int r = radio_iovar_get(s, "ver", PAUSE_VER_LEN);
        if (r == RADIO_ERR_BUSY) return false;
        if (r < 0) {
            p->errors++;
            pause_end(s, true);
            return true;
        }
        s->pause_step = PS_F2_WAIT;
        return false;
    }
    if (s->ioctl_state != RADIO_IOCTL_DONE && s->ioctl_state != RADIO_IOCTL_FAILED) return false;
    uint16_t n = 0;
    int32_t st = 0;
    int r = radio_ioctl_poll(s, &n, &st);
    // PS_F2_WAIT here means the response completed without the hold taking place.
    if (r != RADIO_OK || s->pause_step != PS_F2_RESUMED) p->errors++;
    else if (s->ref_ver && strncmp((const char *)radio_pkt, s->ref_ver, strlen(s->ref_ver)) != 0)
        p->mismatches++;
    pause_end(s, true);
    return true;
}

int radio_svc_pause_start(RadioSvc *s, uint8_t fn, uint16_t hold_ms) {
    if (fn != 1 && fn != 2) return RADIO_ERR_ARG;
    if (s->quiesced || s->pause.state == RADIO_PAUSE_RUNNING || s->ioctl_state != RADIO_IOCTL_IDLE)
        return RADIO_ERR_BUSY;
    s->pause.state = RADIO_PAUSE_RUNNING;
    s->pause.fn = fn;
    s->pause.hold_ms = hold_ms;
    s->pause_step = PS_START;
    return RADIO_OK;
}
#endif

// ---- per-pass service ----

static void xfer_abort(RadioSvc *s) {
    radio_bus_wait(s->bus, 0);
    if (s->bus->state == RADIO_BUS_DONE) radio_bus_finish(s->bus);
    if (s->rx_phase == RADIO_RX_TX && s->tx_eth)
        eth_drop(s);
    else if (s->rx_phase == RADIO_RX_TX || (s->rx_phase == RADIO_RX_BODY && s->rx_kind == KIND_RESP))
        ioctl_fail(s, RADIO_ERR_TIMEOUT);
    else if (s->rx_phase == RADIO_RX_BODY) {
        s->stats.frame_errors++;
        VP_DROP(VP_DROP_ABORT, s->rx_frame_len);
    }
#ifdef DSPI_VBAN_PROBE
    s->vp_whole = false;
#endif
    // Drop the half-read frame in the radio; the write also refreshes the stale status word.
    if (s->rx_phase == RADIO_RX_BODY) radio_reg_write(s->bus, RADIO_FN_BP, RADIO_F1_FRAME_CTRL, 1, 1);
    s->rx_phase = RADIO_RX_IDLE;
}

// Advances the transaction the service owns; completion dispatches it.
static void advance(RadioSvc *s, uint32_t now) {
    RadioBus *b = s->bus;
    switch (s->rx_phase) {
    case RADIO_RX_TX:
    case RADIO_RX_BODY: {
        RadioBusState st = radio_bus_poll(b);
        // Only the status word is left, and the PIO has already clocked it in: not worth another pass.
        if (st == RADIO_BUS_RUN && s->rx_phase == RADIO_RX_BODY && b->seg_i == b->nseg + 2u) {
            radio_bus_wait(b, SYNC_TIMEOUT_US);
            st = (RadioBusState)b->state;
        }
        if (st != RADIO_BUS_DONE) {
            if (b->seg_i != s->xfer_seg) xfer_mark(s, now);
            else if (after(now, s->xfer_t0 + XFER_TIMEOUT_US)) xfer_abort(s);
            return;
        }
        if (s->rx_phase == RADIO_RX_BODY) {
            rx_complete(s);
            return;
        }
        int r = radio_bus_finish(b);
        s->rx_phase = RADIO_RX_IDLE;
        s->stats.f2_tx++;
        if (s->tx_eth) {
            s->tx_eth = false;
            s->tx_eth_len = 0;
            if (r < 0) s->stats.eth_drops++;
            return;
        }
        if (r < 0) ioctl_fail(s, r);
        else if (s->ioctl_state == RADIO_IOCTL_SENDING) s->ioctl_state = RADIO_IOCTL_WAIT;
        return;
    }
    case RADIO_RX_HDR:
#ifdef DSPI_RADIO_BENCH
        if (s->pause_step == PS_F2_HOLD) {
            if (!after(now, s->pause_until)) return;
            s->pause.last_held_us = now - s->pause_t0;
            s->pause_step = PS_F2_RESUMED;
            rx_go(s);
            return;
        }
#endif
        if (radio_bus_poll(b) != RADIO_BUS_RUN) rx_header(s);
        return;
#ifdef DSPI_RADIO_BENCH
    case RADIO_RX_PAUSE:
        if (after(now, s->pause_until)) pause_f1_finish(s, false);
        return;
#endif
    default:
        return;
    }
}

static void irq_check(RadioSvc *s, uint32_t now) {
    RadioBus *b = s->bus;
    if (!b->ops->irq_line(b->ctx) && !after(now, radio_svc_backstop_us(s))) return;
    s->last_irq_check_us = now;
    uint32_t v = 0;
    if (radio_reg_read(b, RADIO_FN_BUS, RADIO_F0_INT_STATUS, 2, &v) < 0) return;
    s->stats.irq_polls++;
    if (v & RADIO_F0_INT_F1) s->bt_irq = true;
    // Bit 13 follows the SDIO core's bit 5 and a write here cannot clear it, so it alone needs no write.
    if (v & ~RADIO_F0_INT_F1) radio_reg_write(b, RADIO_FN_BUS, RADIO_F0_INT_STATUS, 2, v);
}

void radio_svc_poll(RadioSvc *s) {
    if (s->quiesced || s->bus->lease) return;   // nothing it does can use the bus before the holder collects
    RadioBus *b = s->bus;
    uint32_t now = now_us(s);
    if ((s->ioctl_state == RADIO_IOCTL_QUEUED || s->ioctl_state == RADIO_IOCTL_WAIT) &&
        after(now, s->ioctl_deadline)) {
        s->stats.ioctl_timeouts++;
        // Never sent, yet frames kept coming: the radio is alive but withheld credit (a flood).
        bool starved = s->ioctl_state == RADIO_IOCTL_QUEUED && s->ioctl_rx_seen;
        ioctl_fail(s, starved ? RADIO_ERR_CREDIT : RADIO_ERR_TIMEOUT);
    }
    if (s->rx_phase != RADIO_RX_IDLE) {
        advance(s, now);
        return;
    }
    if (s->rx_held) {
        eth_deliver(s);
        return;
    }
    if (s->big_held) {
        big_deliver(s);
        return;
    }
#ifdef DSPI_RADIO_BENCH
    if (s->pause.state == RADIO_PAUSE_RUNNING && pause_poll(s)) return;
#endif
    if (s->tx_eth_len && after(now, s->tx_eth_deadline)) eth_drop(s);
    if (s->tx_eth_len || s->ioctl_state == RADIO_IOCTL_QUEUED) {
        bool data = s->tx_eth_len != 0;
        bool ready = (b->status & RADIO_ST_F2_RX_READY) != 0;
        if (!ready) {
            uint32_t v;
            radio_reg_read(b, RADIO_FN_BUS, RADIO_F0_STATUS, 4, &v);
            ready = (b->status & RADIO_ST_F2_RX_READY) != 0;
        }
        if (ready && sdpcm_can_send(&s->sdpcm, data)) {
            if (data) eth_send(s);
            else ioctl_send(s);
            if (s->rx_phase == RADIO_RX_TX) advance(s, now);
            return;
        }
        s->stats.credit_stalls++;
    }
    if (s->ioctl_state != RADIO_IOCTL_DONE && rx_start(s)) return;
    BTP(uint8_t btp_c = bt_prof.bus_ctx; bt_prof.bus_ctx = BTP_CTX_IRQ;)
    irq_check(s, now);
    BTP(bt_prof.bus_ctx = btp_c;)
}

// Mirrors radio_svc_poll(): each term is a branch there that can act. RAM, as every UP pass asks it.
bool RADIO_HOT_RAM(radio_svc_due)(const RadioSvc *s, uint32_t now) {
    const RadioBus *b = s->bus;
    if (s->quiesced || b->lease) return false;
    return s->ioctl_state == RADIO_IOCTL_QUEUED || s->ioctl_state == RADIO_IOCTL_WAIT || s->rx_phase != RADIO_RX_IDLE ||
           s->rx_held || s->big_held || radio_svc_pause_running(s) || s->tx_eth_len ||
           (s->ioctl_state != RADIO_IOCTL_DONE && (b->status & RADIO_ST_F2_PKT_AVAIL)) || b->ops->irq_line(b->ctx) ||
           (int32_t)(now - radio_svc_backstop_us(s)) >= 0;
}

// timeout_us bounds the wait for each next segment, so an interrupt that delays one
// re-arm does not abort the transfer.
int radio_svc_quiesce(RadioSvc *s, uint32_t timeout_us) {
    RadioBus *b = s->bus;
    uint32_t t0 = now_us(s);
    uint8_t seg = b->seg_i, phase = s->rx_phase;
    s->quiesced = true;
    // A leased read never belongs to the service (rx_phase stays IDLE): end it here, its holder collects.
    if (b->lease) return radio_bus_lease_settle(b, timeout_us);
    while (s->rx_phase != RADIO_RX_IDLE) {
        uint32_t now = now_us(s);
#ifdef DSPI_RADIO_BENCH
        if (s->rx_phase == RADIO_RX_PAUSE) {
            pause_f1_finish(s, true);
        } else if (s->rx_phase == RADIO_RX_HDR && s->pause_step == PS_F2_HOLD) {
            s->pause.last_held_us = now - s->pause_t0;
            s->pause.quiesced++;
            s->pause_step = PS_F2_RESUMED;
            rx_go(s);
        } else
#endif
        if (s->rx_phase == RADIO_RX_HDR) {
            if (radio_bus_poll(b) != RADIO_BUS_RUN) rx_header(s);
        } else {
            advance(s, now);
        }
        if (b->seg_i != seg || s->rx_phase != phase) {
            seg = b->seg_i;
            phase = s->rx_phase;
            t0 = now_us(s);
        } else if (s->rx_phase != RADIO_RX_IDLE && now_us(s) - t0 > timeout_us) {
            xfer_abort(s);
            return RADIO_ERR_TIMEOUT;
        }
    }
    return RADIO_OK;
}

void radio_svc_resume(RadioSvc *s) { s->quiesced = false; }

void radio_svc_take_big(RadioSvc *s) {
    // The DMA may still be writing the lent buffer: stop it and drop the frame in the radio.
    if (s->rx_phase == RADIO_RX_BODY && s->rx_kind == KIND_BIG) {
        if (radio_bus_poll(s->bus) == RADIO_BUS_DONE) {
            radio_bus_finish(s->bus);
            s->rx_phase = RADIO_RX_IDLE;
            s->stats.rx_discards++;
            VP_DROP(VP_DROP_TAKE, s->rx_frame_len);
        } else {
            xfer_abort(s);
        }
    }
    s->big_held = false;
    s->big_buf = NULL;
    s->big_cap = 0;
}
