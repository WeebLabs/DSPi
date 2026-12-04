/*
 * bt_audio.c: see bt_audio.h. The host's working memory is a lease on the tail of the input
 * capture arena, the same span AirPlay leases, so only one of the two holds it at a time
 * ("Bluetooth audio" in current_architecture.md).
 */
#include "bt_audio.h"

#include <string.h>
#include "config.h"
#include "input_source_names.h"
#include "usb_descriptors.h"
#include "wireless.h"
#include "radio/radio_boot.h"
#include "radio/sbc_dec.h"
#if defined(DSPI_RADIO_AIRPLAY)
#include "airplay.h"
#endif

// Past every member of the inputs it coexists with: the AirPlay lease offset (airplay.c).
#if PICO_RP2350
#define BT_LEASE_OFF 8192u
_Static_assert(sizeof(((InputCaptureArena *)0)->adat_ring) <= BT_LEASE_OFF, "ADAT ring reaches the Bluetooth lease");
#else
#define BT_LEASE_OFF 4096u
_Static_assert(sizeof(((InputCaptureArena *)0)->i2s_ring) <= BT_LEASE_OFF, "I2S ring reaches the Bluetooth lease");
#endif
_Static_assert(sizeof(((InputCaptureArena *)0)->usb_slots) <= BT_LEASE_OFF, "USB slots reach the Bluetooth lease");

typedef struct {
    BtLink   link;
    BtHost   host;
    SbcDec   dec;
    uint8_t  proof[SBC_FRAME_MAX];
    uint16_t proof_len;      // a frame waiting for (or in) its decode
    bool     proof_busy;
    uint16_t peak;
    bool     bond_pending;
    uint8_t  bond[RADIO_STORE_BOND_LEN];
} BtLease;
_Static_assert(BT_LEASE_OFF + sizeof(BtLease) <= sizeof(InputCaptureArena), "Bluetooth lease fits the arena");

// Bond record (radio record bonds[]): address, key, key type, sequence (0: empty slot), volume.
enum { B_ADDR = 0, B_KEY = 6, B_TYPE = 22, B_SEQ = 23, B_VOL = 25 };

static BtLease   *s_bt;       // the lease, NULL when none
static RadioBoot *s_rb;
static uint8_t    s_cfg;

static BtLease *lease(void) { return (BtLease *)(void *)((uint8_t *)&input_capture_arena + BT_LEASE_OFF); }

static bool fits(InputArenaOwner o) {
#if PICO_RP2350
    return o == INPUT_ARENA_USB || o == INPUT_ARENA_ADAT;
#else
    return o == INPUT_ARENA_USB || o == INPUT_ARENA_I2S;
#endif
}

static bool airplay_holds(void) {
#if defined(DSPI_RADIO_AIRPLAY)
    return airplay_leased();
#else
    return false;
#endif
}

static uint8_t scan_of(uint8_t cfg) {
    return (uint8_t)((cfg & BT_CFG_DISCOVERABLE ? BT_SCAN_INQUIRY : 0u) | (cfg & BT_CFG_CONNECTABLE ? BT_SCAN_PAGE : 0u));
}

static uint16_t seq_of(const uint8_t *b) { return (uint16_t)(b[B_SEQ] | (b[B_SEQ + 1] << 8)); }

static bool bond_find(void *ctx, const uint8_t addr[6], uint8_t key[16]) {
    BtLease *l = ctx;
    if (l->bond_pending && memcmp(l->bond + B_ADDR, addr, 6) == 0) {
        memcpy(key, l->bond + B_KEY, 16);
        return true;
    }
    const RadioStoreRec *r = wireless_store();
    for (unsigned i = 0; r && i < RADIO_STORE_BONDS; i++) {
        const uint8_t *b = r->bonds[i];
        if (seq_of(b) && memcmp(b + B_ADDR, addr, 6) == 0) {
            memcpy(key, b + B_KEY, 16);
            return true;
        }
    }
    return false;
}

static void bond_new(void *ctx, const uint8_t addr[6], const uint8_t key[16], uint8_t type) {
    BtLease *l = ctx;
    memset(l->bond, 0, sizeof l->bond);
    memcpy(l->bond + B_ADDR, addr, 6);
    memcpy(l->bond + B_KEY, key, 16);
    l->bond[B_TYPE] = type;
    l->bond_pending = wireless_bt_bond_queue() == 0;
}

static void name_fn(char out[32]) { device_name_get(out); }

static void media_frame(void *ctx, const uint8_t *f, uint16_t n) {
    BtLease *l = ctx;
    if (l->proof_busy || n > sizeof l->proof) return;
    memcpy(l->proof, f, n);
    l->proof_len = n;
}

static void lease_take(void) {
    BtLease *l = lease();
    memset(&l->link, 0, sizeof l->link);
    l->link.host = &l->host;
    l->link.scan = scan_of(s_cfg);
    BtHostOps *o = &l->link.ops;
    o->bond_find = bond_find;
    o->bond_new = bond_new;
    o->name = name_fn;
    o->media_frame = media_frame;
    o->ctx = l;
    o->did_product = USB_PRODUCT_ID;
    o->did_version = FW_VERSION_PACKED;
    l->proof_len = 0;
    l->proof_busy = false;
    l->peak = 0;
    l->bond_pending = false;
    memset(&l->host, 0, sizeof l->host);
    s_bt = l;
    bt_ctl_attach(&s_rb->bt, &l->link);
}

// Nothing of the lease is touched after this returns. An unwritten bond is lost (re-pair).
static void lease_end(void) {
    bt_ctl_detach(&s_rb->bt);
    if (s_bt) memset(s_bt->bond, 0, sizeof s_bt->bond);
    s_bt = NULL;
}

void bt_audio_init(RadioBoot *rb) { s_rb = rb; }

void bt_audio_config(uint8_t cfg) {
    s_cfg = cfg & BT_CFG_MASK;
    if (!(s_cfg & BT_CFG_ON) && s_bt) lease_end();
    if (s_bt) {
        s_bt->link.scan = scan_of(s_cfg);
        bt_host_set_scan(&s_bt->host, s_bt->link.scan);
    }
}

bool bt_audio_leased(void) { return s_bt != NULL; }

// One SBC block of the proof frame per pass (about 45 us on RP2040, sbc_bench.c).
static void proof_step(BtLease *l) {
    BtMediaStats *m = &l->host.ms;
    if (!l->proof_busy) {
        if (!l->proof_len) return;
        sbc_dec_reset(&l->dec);
        if (sbc_dec_begin(&l->dec, l->proof, l->proof_len) < 0) {
            m->proofs_bad++;
            l->proof_len = 0;
            return;
        }
        l->proof_busy = true;
        l->peak = 0;
        return;
    }
    int32_t o0[SBC_MAX_SB], o1[SBC_MAX_SB];
    if (sbc_dec_block(&l->dec, o0, o1)) {
        for (unsigned i = 0; i < l->dec.h.subbands; i++) {
            int32_t a = o0[i] >> 16, b = l->dec.h.channels == 2 ? o1[i] >> 16 : 0;
            uint16_t pa = (uint16_t)(a < 0 ? -a : a), pb = (uint16_t)(b < 0 ? -b : b);
            if (pa > l->peak) l->peak = pa;
            if (pb > l->peak) l->peak = pb;
        }
        return;
    }
    m->proofs_ok++;
    m->proof_peak = l->peak;
    l->proof_busy = false;
    l->proof_len = 0;
}

void bt_audio_poll(void) {
    if (!(s_cfg & BT_CFG_ON)) return;
    if (!s_bt) {
        if (!fits(input_arena_get_owner()) || airplay_holds()) return;
        lease_take();
    }
    proof_step(s_bt);
}

void bt_audio_arena_claim(InputArenaOwner owner) {
    if (s_bt && !fits(owner)) lease_end();
}

void bt_audio_bond_apply(RadioStoreRec *n) {
    if (!s_bt || !s_bt->bond_pending) return;
    uint8_t *slot = NULL;
    uint16_t top = 0;
    for (unsigned i = 0; i < RADIO_STORE_BONDS; i++) {
        uint8_t *b = n->bonds[i];
        if (seq_of(b) > top) top = seq_of(b);
        if (seq_of(b) && memcmp(b + B_ADDR, s_bt->bond + B_ADDR, 6) == 0) slot = b;
    }
    for (unsigned i = 0; !slot && i < RADIO_STORE_BONDS; i++)
        if (!seq_of(n->bonds[i])) slot = n->bonds[i];
    if (!slot) {   // full: the oldest goes
        slot = n->bonds[0];
        for (unsigned i = 1; i < RADIO_STORE_BONDS; i++)
            if (seq_of(n->bonds[i]) < seq_of(slot)) slot = n->bonds[i];
    }
    uint16_t seq = (uint16_t)(top + 1u);
    if (!seq) seq = 1;
    s_bt->bond[B_SEQ] = (uint8_t)seq;
    s_bt->bond[B_SEQ + 1] = (uint8_t)(seq >> 8);
    s_bt->bond[B_VOL] = slot[B_VOL];
    memcpy(slot, s_bt->bond, RADIO_STORE_BOND_LEN);
    memset(s_bt->bond, 0, sizeof s_bt->bond);
    s_bt->bond_pending = false;
}

static void put16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

// Little-endian fields; layout in pages/radio.def (BT_AUDIO_STATUS).
void bt_audio_status(uint8_t out[BT_AUDIO_STATUS_LEN]) {
    memset(out, 0, BT_AUDIO_STATUS_LEN);
    const BtCtl *c = &s_rb->bt;
    uint8_t f = s_cfg & BT_CFG_ON ? BT_AF_ON : 0u;
    if ((s_cfg & BT_CFG_ON) && !s_bt && (!fits(input_arena_get_owner()) || airplay_holds())) f |= BT_AF_NO_ARENA;
    if (c->state == BT_STATE_READY) f |= BT_AF_READY;
    if (wireless_bt_pending() & 0x200u) f |= BT_AF_BOND_QUEUED;
    const RadioStoreRec *r = wireless_store();
    uint8_t bonds = 0;
    for (unsigned i = 0; r && i < RADIO_STORE_BONDS; i++) bonds += seq_of(r->bonds[i]) != 0;
    out[25] = bonds;
    if (s_bt) {
        const BtHost *h = &s_bt->host;
        const BtMediaStats *m = &h->ms;
        const BtLink *l = &s_bt->link;
        f |= BT_AF_LEASED;
        if (h->connected) f |= BT_AF_CONNECTED;
        if (h->encrypted) f |= BT_AF_ENCRYPTED;
        if (h->av.state == BT_AV_STREAMING) f |= BT_AF_STREAMING;
        out[1] = h->state;
        out[2] = h->err;
        out[3] = h->err_status;
        put16(out + 4, h->err_op);
        out[6] = h->scan;
        out[7] = h->scan_set;
        for (unsigned i = 0; i < 6; i++) out[8 + i] = h->peer[5 - i];
        out[14] = h->disc_reason;
        out[15] = h->key_size;
        out[16] = h->av.state;
        for (unsigned i = 0; i < BT_L2_CHANS; i++) out[17] += h->ch[i].state == BT_CH_OPEN;
        memcpy(out + 18, h->av.sbc, 4);
        memcpy(out + 22, m->last_hdr, 3);
        put16(out + 26, m->proofs_ok);
        put16(out + 28, m->proofs_bad);
        put16(out + 30, m->proof_peak);
        const uint32_t a[7] = { m->packets, m->bytes, m->gaps, m->frames, m->frame_errs, m->max_gap_us, m->worst_late_us };
        for (unsigned i = 0; i < 7; i++) put32(out + 32 + 4 * i, a[i]);
        put16(out + 60, m->reorder);
        put16(out + 62, m->smallest);
        put16(out + 64, m->largest);
        put16(out + 66, m->starts);
        for (unsigned i = 0; i < BT_GAP_BINS; i++) put16(out + 68 + 2 * i, m->hist[i]);
        for (unsigned i = 0; i < BT_HYP; i++) {
            put16(out + 80 + 2 * i, m->hyp_miss[i]);
            put16(out + 94 + 2 * i, m->hyp_ev[i]);
        }
        put32(out + 108, l->rx_recs);
        put32(out + 112, l->tx_recs);
        put32(out + 116, l->chunks);
        put16(out + 120, (uint16_t)l->rx_drops);
        put16(out + 122, BT_N_COUNT);
        for (unsigned i = 0; i < BT_N_COUNT; i++) put16(out + 124 + 2 * i, h->n[i]);
    }
    out[0] = f;
}
