/*
 * vc_bulk.c: the transient region and its lock, shared by USB, UART, I2C and
 * flash writes, VC_F_BULK routing on every transport, and the USB chunk sessions
 * of STORE.ALL_PARAMS_CHUNK.
 */

#include "vc_internal.h"
#include "config.h"
#include "usb_audio.h"
#include "bulk_params.h"
#include "transient_region.h"
#include "rta.h"
#include "hardware/sync.h"
#include "pico/time.h"

_Static_assert(WIRE_BULK_BUF_SIZE <= 0xFFFFu, "bulk length must fit a u16 wLength");
_Static_assert(sizeof(WireBulkParams) <= WIRE_BULK_BUF_SIZE, "chunk offsets index bulk_param_buf");
_Static_assert(TRANSIENT_RTA_OFFSET <= WIRE_BULK_BUF_SIZE,
               "STORE.ALL_PARAMS reaches the analyser tail, so it is the evicting command");

#define VC_BULK_PARAMS_LEN ((uint16_t)sizeof(WireBulkParams))

// In .bss_aligned, where its 256-byte alignment costs no padding (zeroed by audio_input.c).
TransientRegion __attribute__((section(".bss.aligned.transient_region"))) transient_region;

uint8_t *vc_bulk_buf(void) { return bulk_param_buf; }
uint16_t vc_bulk_cap(void) { return (uint16_t)WIRE_BULK_BUF_SIZE; }

// ---- Transient region lock ----
// One owner at a time; after a SET is handed over, bulk_params_pending guards the
// buffer until the main loop has applied it. Owner is CtrlSource + 1, 0 = free.
// An owner that reaches the analyser tail "evicts" (transient_region.h).
#define BULK_OWNER_NONE  0u
#define BULK_OWNER_USB   ((uint8_t)(CTRL_SOURCE_USB + 1))
#define BULK_OWNER_FLASH 0x80u
#ifdef DSPI_RADIO
#define BULK_OWNER_RADIO 0x81u   // Wi-Fi settings stage and scan table; wireless.c times them out
_Static_assert(TRANSIENT_RTA_OFFSET >= TRANSIENT_RADIO_BYTES, "the radio stage and scan must not reach the analyser");
#endif
static volatile uint8_t bulk_buf_owner = BULK_OWNER_NONE;
static volatile bool bulk_owner_evicts;
static bool bulk_tail_checked;          // the owner's first tail store passed its check
static uint32_t bulk_owner_since;

static inline uint8_t bulk_owner_for(CtrlSource src) { return (uint8_t)(src + 1); }

// USB gets a longer stale window because EP0 has no refresh hook; FLASH never expires.
// Interrupts disabled by the caller.
static void bulk_reclaim_stale(void) {
    if (bulk_buf_owner == BULK_OWNER_NONE || bulk_buf_owner == BULK_OWNER_FLASH) return;
#ifdef DSPI_RADIO
    if (bulk_buf_owner == BULK_OWNER_RADIO) return;
#endif
    uint32_t limit = (bulk_buf_owner == BULK_OWNER_USB) ? 3000000u : 500000u;
    if ((uint32_t)(time_us_32() - bulk_owner_since) > limit) {
        bulk_buf_owner = BULK_OWNER_NONE;
        bulk_owner_evicts = false;
    }
}

// Interrupts disabled by the caller. In thread context an analyser writer can
// only be mid-write on core 1 or under us, so refuse and let the caller retry;
// the I2C ISR instead checks at its first tail byte (vendor_bulk_store).
static bool bulk_evict_rta(void) {
    rta_evict();
    return __get_current_exception() != 0 || !rta_writer_busy();
}

// The I2C target ISR acquires when a bulk SET header arrives, racing the main loop.
static bool bulk_take(uint8_t owner, bool evicts) {
    uint32_t save = save_and_disable_interrupts();
    bulk_reclaim_stale();
    bool ok = (bulk_buf_owner == BULK_OWNER_NONE && !bulk_params_pending);
    if (ok && evicts) ok = bulk_evict_rta();
    if (ok) {
        bulk_buf_owner = owner;
        bulk_owner_evicts = evicts;
        bulk_tail_checked = false;
        bulk_owner_since = time_us_32();
    }
    restore_interrupts(save);
    return ok;
}

static void bulk_drop(uint8_t owner) {
    uint32_t save = save_and_disable_interrupts();
    if (bulk_buf_owner == owner) {
        bulk_buf_owner = BULK_OWNER_NONE;
        bulk_owner_evicts = false;
    }
    restore_interrupts(save);
}

// Every external caller streams STORE.ALL_PARAMS, which reaches the analyser tail.
bool vendor_bulk_try_acquire(CtrlSource src) { return bulk_take(bulk_owner_for(src), true); }
void vendor_bulk_release(CtrlSource src) { bulk_drop(bulk_owner_for(src)); }

bool transient_region_flash_acquire(void) {
    return bulk_take(BULK_OWNER_FLASH, TRANSIENT_FLASH_EVICTS_RTA);
}
void transient_region_flash_release(void) { bulk_drop(BULK_OWNER_FLASH); }
bool transient_region_flash_holds(void) { return bulk_buf_owner == BULK_OWNER_FLASH; }

#ifdef DSPI_RADIO
bool transient_region_radio_acquire(void) { return bulk_take(BULK_OWNER_RADIO, false); }
void transient_region_radio_release(void) { bulk_drop(BULK_OWNER_RADIO); }
bool transient_region_radio_holds(void) { return bulk_buf_owner == BULK_OWNER_RADIO; }
bool transient_region_radio_to_flash(void) {
    uint32_t save = save_and_disable_interrupts();
    bool ok = bulk_buf_owner == BULK_OWNER_RADIO;
    if (ok) bulk_buf_owner = BULK_OWNER_FLASH;
    restore_interrupts(save);
    return ok;
}
#endif

bool transient_region_rta_free(void) {
    bulk_reclaim_stale();
    return !(bulk_buf_owner != BULK_OWNER_NONE && bulk_owner_evicts) && !bulk_params_pending;
}

// The owner check and the store are one step, so a stale reclaim (by FLASH, say)
// can never land behind a byte from the transport it took the region from. The
// first tail byte also waits out an analyser write that began before the eviction.
bool vendor_bulk_store(CtrlSource src, uint16_t idx, uint8_t b) {
    uint32_t save = save_and_disable_interrupts();
    bool ok = bulk_buf_owner == bulk_owner_for(src) && idx < sizeof(transient_region.bytes);
    if (ok && idx >= TRANSIENT_RTA_OFFSET && !bulk_tail_checked) {
        ok = bulk_owner_evicts && !rta_writer_busy();
        bulk_tail_checked = ok;
    }
    if (ok) transient_region.bytes[idx] = b;
    restore_interrupts(save);
    return ok;
}

// A slow transport refreshes the stale timer while it streams (a full bulk
// transfer takes about 0.5 s at 115200 baud).
void vendor_bulk_touch(CtrlSource src) {
    if (bulk_buf_owner == bulk_owner_for(src)) bulk_owner_since = time_us_32();
}

bool vendor_bulk_usb_holds(void) { return bulk_buf_owner == BULK_OWNER_USB; }

// The transports route a SET payload into bulk_param_buf on this answer and the
// dispatcher reads it back from there, so both must use this one function.
// A paged length the handler refuses still lands here, so the result code matches USB.
bool vendor_is_bulk_set(uint16_t wIndex, uint8_t bRequest, uint16_t wLength) {
    uint16_t id = (uint16_t)((vc_page_of(0x41, wIndex) << 8) | bRequest);
    return id == VC_STORE_ALL_PARAMS && wLength != 0 && wLength <= WIRE_BULK_BUF_SIZE;
}

bool ctrl_is_bulk_get(uint16_t wIndex, uint8_t bRequest) {
    return (uint16_t)((vc_page_of(0xC1, wIndex) << 8) | bRequest) == VC_STORE_ALL_PARAMS;
}

// USB holds the lock from SETUP to the status ACK (vc_usb.c); the SETUP-stage
// cleanup in tud_vendor_control_xfer_cb drops it if the host abandons a transfer.
bool vc_bulk_usb_acquire(bool evicts) { return bulk_take(BULK_OWNER_USB, evicts); }
void vc_bulk_usb_release(void) { vendor_bulk_release(CTRL_SOURCE_USB); }

// A chunk session reaches the analyser tail; an earlier USB hold may not have.
static bool vc_bulk_usb_hold_evicting(void) {
    uint32_t save = save_and_disable_interrupts();
    bool ok = bulk_buf_owner == BULK_OWNER_USB && (bulk_owner_evicts || bulk_evict_rta());
    if (ok) bulk_owner_evicts = true;
    restore_interrupts(save);
    return ok;
}

// UART and I2C stream only STORE.ALL_PARAMS (ctrl_dispatch_get/set supply the
// buffer); internal callers have no bulk buffer. USB-only bulk commands never get here.
VcResult vc_bulk_ext_check(CtrlSource src, uint16_t id, const VcCmd *e) {
    if (!(e->flags & VC_F_BULK) || src == CTRL_SOURCE_USB) return VC_OK;
    if ((src == CTRL_SOURCE_UART || src == CTRL_SOURCE_I2C) && id == VC_STORE_ALL_PARAMS)
        return VC_OK;
#ifdef DSPI_RADIO
    if (ctrl_source_wireless(src) && id == VC_STORE_ALL_PARAMS_CHUNK) return VC_OK;
#endif
    return VC_ERR_BLOCKED;
}

// On OK the reply stays in bulk_param_buf under src's lock for the transport to stream.
uint8_t vc_bulk_ext_get(CtrlSource src, uint8_t page, uint8_t cmd, uint16_t addr,
                        const uint8_t **out, uint16_t *out_len) {
    uint16_t id = (uint16_t)((page << 8) | cmd);
    const VcCmd *e = NULL;
    VcResult r = vc_check(src, true, page, cmd, addr, 0, &e);
    if (r == VC_OK) {
        if (!vendor_bulk_try_acquire(src)) return CTRL_STATUS_BULK_LOCKED;
        r = vc_run(src, true, e, id, addr, NULL, 0, bulk_param_buf, vc_bulk_cap(), out, out_len);
        if (r != VC_OK) vendor_bulk_release(src);
    }
    vc_record(src, true, id, addr, r);
    return (uint8_t)r;
}

// The payload is already in bulk_param_buf under src's lock. The handler sets
// bulk_params_pending on OK, so the lock is dropped only then; on failure the
// transport releases it, keeping release and its own state in one place.
uint8_t vc_bulk_ext_set(CtrlSource src, uint8_t page, uint8_t cmd, uint16_t addr,
                        uint16_t len) {
    uint16_t id = (uint16_t)((page << 8) | cmd);
    const VcCmd *e = NULL;
    VcResult r = vc_check(src, false, page, cmd, addr, len, &e);
    if (r == VC_OK) {
        // Refreshed with the owner check, so the 500 ms stale reclaim in the I2C
        // ISR cannot take the buffer before the handler sets bulk_params_pending.
        uint32_t save = save_and_disable_interrupts();
        bool owned = (bulk_buf_owner == bulk_owner_for(src));
        if (owned) bulk_owner_since = time_us_32();
        restore_interrupts(save);
        if (!owned) return CTRL_STATUS_BULK_LOCKED;
        r = vc_run(src, false, e, id, addr, bulk_param_buf, len, NULL, 0, NULL, NULL);
        if (r == VC_OK) vendor_bulk_release(src);
    }
    vc_record(src, false, id, addr, r);
    return (uint8_t)r;
}

// ---- Chunk sessions ----
// A session spans several EP0 transfers and keeps the USB bulk lock between
// them. Any other request reaching tud_vendor_control_xfer_cb closes it
// (see vc_bulk_chunk_continues).

static bool     usb_chunk_get_open = false;   // snapshot parked in bulk_param_buf
static bool     usb_chunk_get_done = false;   // final chunk queued; release at ACK
static bool     usb_chunk_set_open = false;
static uint16_t usb_chunk_set_received = 0;   // next expected byte offset

void usb_chunk_sessions_close(void) {
    usb_chunk_get_open = false;
    usb_chunk_get_done = false;
    usb_chunk_set_open = false;
    usb_chunk_set_received = 0;
}

bool vc_bulk_chunk_continues(uint16_t id, bool is_get) {
    if (id != VC_STORE_ALL_PARAMS_CHUNK) return false;
    return is_get ? usb_chunk_get_open : usb_chunk_set_open;
}

// Offset 0 (re)opens a session under the lock; later offsets must continue the
// session the lock still guards.
static VcResult vc_chunk_open(bool is_get) {
    if (vendor_bulk_usb_holds() ? !vc_bulk_usb_hold_evicting()
                                : !vc_bulk_usb_acquire(true))
        return VC_ERR_BUSY;
    usb_chunk_sessions_close();
    if (is_get) usb_chunk_get_open = true;
    else        usb_chunk_set_open = true;
    return VC_OK;
}

static bool vc_chunk_live(bool is_get) {
    return vendor_bulk_usb_holds() && (is_get ? usb_chunk_get_open : usb_chunk_set_open);
}

#ifdef DSPI_RADIO
// ---- Wireless chunk sessions ----
// Keyed by the owner of the bulk lock: a session lives only while its source holds the
// lock, so the external 500 ms stale rule also ends it. Other requests leave it open.
enum { EXT_CHUNK_NONE = 0, EXT_CHUNK_GET, EXT_CHUNK_SET, EXT_CHUNK_GET_DONE };
static uint8_t  ext_chunk_kind;
static uint16_t ext_chunk_next;   // SET: next expected byte offset

static bool ext_chunk_live(CtrlSource src, uint8_t kind) {
    return bulk_buf_owner == bulk_owner_for(src) && ext_chunk_kind == kind;
}

// Offset 0 (re)opens under the lock, which a chunk session takes as an evicting owner.
static VcResult ext_chunk_open(CtrlSource src, uint8_t kind) {
    if (bulk_buf_owner == bulk_owner_for(src)) {
        uint32_t save = save_and_disable_interrupts();
        bool ok = bulk_owner_evicts || bulk_evict_rta();
        if (ok) bulk_owner_evicts = true;
        restore_interrupts(save);
        if (!ok) return VC_ERR_BUSY;
    } else if (!vendor_bulk_try_acquire(src)) {
        return VC_ERR_BUSY;
    }
    ext_chunk_kind = kind;
    ext_chunk_next = 0;
    return VC_OK;
}

static void ext_chunk_close(CtrlSource src) {
    ext_chunk_kind = EXT_CHUNK_NONE;
    vendor_bulk_release(src);
}

static VcResult ext_chunk_get(VcCtx *c) {
    uint16_t off = c->addr;
    if (off >= VC_BULK_PARAMS_LEN) return VC_ERR_ADDRESS;
    if (c->out != bulk_param_buf + off) return VC_ERR_BLOCKED;
    if (c->out_cap == 0) return VC_ERR_LENGTH;
    if (off == 0) {
        VcResult r = ext_chunk_open(c->src, EXT_CHUNK_GET);
        if (r != VC_OK) return r;
        bulk_params_collect(&transient_region.bulk);
    } else if (!ext_chunk_live(c->src, EXT_CHUNK_GET)) {
        return VC_ERR_STATE;   // no snapshot: restart at offset 0
    }
    // The final chunk keeps the lock until ctrl_chunk_reply_done(): the reply is still in the buffer.
    if ((uint32_t)off + c->out_cap >= VC_BULK_PARAMS_LEN) ext_chunk_kind = EXT_CHUNK_GET_DONE;
    vendor_bulk_touch(c->src);
    c->out_len = c->out_cap;
    return VC_OK;
}

void ctrl_chunk_reply_done(CtrlSource src) {
    if (ext_chunk_live(src, EXT_CHUNK_GET_DONE)) ext_chunk_close(src);
}

// A wireless source holds the lock only for a chunk session; a queued apply has already released it.
void ctrl_chunk_abort(CtrlSource src) {
    if (bulk_buf_owner == bulk_owner_for(src)) ext_chunk_close(src);
}

// The payload is already at bulk_param_buf + off (vc_bulk_ext_chunk_set).
static VcResult ext_chunk_set(VcCtx *c) {
    uint16_t off = c->addr;
    if (c->in != bulk_param_buf + off) return VC_ERR_BLOCKED;
    if (!ext_chunk_live(c->src, EXT_CHUNK_SET) || off != ext_chunk_next) return VC_ERR_STATE;
    ext_chunk_next = (uint16_t)(off + c->in_len);
    vendor_bulk_touch(c->src);
    if (ext_chunk_next < VC_BULK_PARAMS_LEN) return VC_OK;
    VcResult r = vc_bulk_params_check(bulk_param_buf);
    if (r == VC_OK) bulk_params_pending = true;   // guards bulk_param_buf until the apply
    ext_chunk_close(c->src);
    return r;
}

uint8_t vc_bulk_ext_chunk_get(CtrlSource src, uint16_t off, uint16_t want,
                              const uint8_t **out, uint16_t *out_len) {
    uint8_t page = (uint8_t)(VC_STORE_ALL_PARAMS_CHUNK >> 8), cmd = (uint8_t)VC_STORE_ALL_PARAMS_CHUNK;
    const VcCmd *e = NULL;
    *out = NULL;
    *out_len = 0;
    VcResult r = vc_check(src, true, page, cmd, off, 0, &e);
    if (r == VC_OK) {
        uint16_t room = off < VC_BULK_PARAMS_LEN ? (uint16_t)(VC_BULK_PARAMS_LEN - off) : 0;
        uint16_t cap = want < room ? want : room;
        r = vc_run(src, true, e, VC_STORE_ALL_PARAMS_CHUNK, off, NULL, 0,
                   bulk_param_buf + (room ? off : 0), cap, out, out_len);
    }
    vc_record(src, true, VC_STORE_ALL_PARAMS_CHUNK, off, r);
    return (uint8_t)r;
}

// Offset 0 opens the session before the payload is stored; a later offset must continue it.
uint8_t vc_bulk_ext_chunk_set(CtrlSource src, uint16_t off, const uint8_t *in, uint16_t n) {
    uint8_t page = (uint8_t)(VC_STORE_ALL_PARAMS_CHUNK >> 8), cmd = (uint8_t)VC_STORE_ALL_PARAMS_CHUNK;
    const VcCmd *e = NULL;
    VcResult r = vc_check(src, false, page, cmd, off, n, &e);
    if (r == VC_OK && off >= VC_BULK_PARAMS_LEN) r = VC_ERR_ADDRESS;
    if (r == VC_OK && (uint32_t)off + n > VC_BULK_PARAMS_LEN) r = VC_ERR_LENGTH;
    if (r == VC_OK) {
        if (off == 0) r = ext_chunk_open(src, EXT_CHUNK_SET);
        else if (!ext_chunk_live(src, EXT_CHUNK_SET) || off != ext_chunk_next) r = VC_ERR_STATE;
    }
    if (r == VC_OK) {
        memcpy(bulk_param_buf + off, in, n);
        r = vc_run(src, false, e, VC_STORE_ALL_PARAMS_CHUNK, off, bulk_param_buf + off, n,
                   NULL, 0, NULL, NULL);
    }
    vc_record(src, false, VC_STORE_ALL_PARAMS_CHUNK, off, r);
    return (uint8_t)r;
}
#endif

// The GET handler replies in place: vc_bulk_usb_window() points c->out at the
// requested offset of the snapshot.
VcResult vc_bulk_chunk_get(VcCtx *c) {
#ifdef DSPI_RADIO
    if (ctrl_source_wireless(c->src)) return ext_chunk_get(c);
#endif
    uint16_t off = c->addr;
    if (off >= VC_BULK_PARAMS_LEN) return VC_ERR_ADDRESS;
    if (c->out != bulk_param_buf + off) return VC_ERR_BLOCKED;
    if (c->out_cap == 0) return VC_ERR_LENGTH;
    if (off == 0) {
        VcResult r = vc_chunk_open(true);
        if (r != VC_OK) return r;
        bulk_params_collect(&transient_region.bulk);
    } else if (!vc_chunk_live(true)) {
        return VC_ERR_STATE;   // no snapshot: restart at offset 0
    }
    usb_chunk_get_done = ((uint32_t)off + c->out_cap >= VC_BULK_PARAMS_LEN);
    vendor_bulk_touch(CTRL_SOURCE_USB);
    c->out_len = c->out_cap;
    return VC_OK;
}

// SETUP stage of a chunk SET: the payload then lands at bulk_param_buf + off.
static VcResult vc_chunk_set_begin(uint16_t off, uint16_t n) {
    if (off >= VC_BULK_PARAMS_LEN) return VC_ERR_ADDRESS;
    if ((uint32_t)off + n > VC_BULK_PARAMS_LEN) return VC_ERR_LENGTH;
    if (off == 0) {
        VcResult r = vc_chunk_open(false);
        if (r != VC_OK) return r;
    } else if (!vc_chunk_live(false) || off != usb_chunk_set_received) {
        return VC_ERR_STATE;   // out of order or session lost: restart at offset 0
    }
    vendor_bulk_touch(CTRL_SOURCE_USB);
    return VC_OK;
}

// DATA stage of a chunk SET. The final chunk hands the buffer to the main-loop apply.
VcResult vc_bulk_chunk_set(VcCtx *c) {
#ifdef DSPI_RADIO
    if (ctrl_source_wireless(c->src)) return ext_chunk_set(c);
#endif
    uint16_t off = c->addr;
    if (c->in != bulk_param_buf + off) return VC_ERR_BLOCKED;
    if (!vc_chunk_live(false) || off != usb_chunk_set_received) return VC_ERR_STATE;
    usb_chunk_set_received = (uint16_t)(off + c->in_len);
    vendor_bulk_touch(CTRL_SOURCE_USB);
    if (usb_chunk_set_received < VC_BULK_PARAMS_LEN) return VC_OK;
    usb_chunk_sessions_close();
    VcResult r = vc_bulk_params_check(bulk_param_buf);
    if (r != VC_OK) return r;
    bulk_params_pending = true;   // guards bulk_param_buf from here; the lock drops at ACK
    return VC_OK;
}

// The header checks bulk_params_apply() makes, so a mismatch fails the request.
VcResult vc_bulk_params_check(const uint8_t *buf) {
    const WireBulkParams *p = (const WireBulkParams *)buf;
#if PICO_RP2350
    if (p->header.platform_id != WIRE_PLATFORM_RP2350) return VC_ERR_VALUE;
#else
    if (p->header.platform_id != WIRE_PLATFORM_RP2040) return VC_ERR_VALUE;
#endif
    if (p->header.num_channels != NUM_CHANNELS ||
        p->header.num_input_channels != NUM_INPUT_CHANNELS ||
        p->header.num_output_channels != NUM_OUTPUT_CHANNELS ||
        p->header.format_version != WIRE_FORMAT_VERSION ||
        p->header.payload_length != sizeof(WireBulkParams))
        return VC_ERR_VALUE;
    return VC_OK;
}

// ---- USB stage hooks for VC_F_BULK commands (vc_usb.c) ----

VcResult vc_bulk_usb_setup(uint16_t id, bool is_get, uint16_t wValue, uint16_t wLength) {
    if (id == VC_STORE_ALL_PARAMS_CHUNK)
        return is_get ? VC_OK : vc_chunk_set_begin(wValue, wLength);   // a GET opens in its handler
    if (id == VC_STORE_ALL_PARAMS && !is_get && wLength != VC_BULK_PARAMS_LEN)
        return VC_ERR_LENGTH;
    return vc_bulk_usb_acquire(id == VC_STORE_ALL_PARAMS) ? VC_OK : VC_ERR_BUSY;
}

// Every other bulk reply ends below the analyser tail, so it never evicts it.
uint8_t *vc_bulk_usb_window(uint16_t id, uint16_t wValue, uint16_t wLength, uint16_t *cap) {
    if (id != VC_STORE_ALL_PARAMS_CHUNK) {
        *cap = (id == VC_STORE_ALL_PARAMS) ? vc_bulk_cap() : (uint16_t)TRANSIENT_RTA_OFFSET;
        return bulk_param_buf;
    }
    if (wValue >= VC_BULK_PARAMS_LEN) {
        *cap = 0;
        return bulk_param_buf;
    }
    uint16_t room = (uint16_t)(VC_BULK_PARAMS_LEN - wValue);
    *cap = wLength < room ? wLength : room;
    return bulk_param_buf + wValue;
}

// A refused chunk SET at SETUP keeps its session, so the host can resend the right offset.
void vc_bulk_usb_failed(uint16_t id, bool is_get, bool at_setup) {
    if (id == VC_STORE_ALL_PARAMS_CHUNK) {
        if (!is_get && at_setup) return;
        usb_chunk_sessions_close();
    }
    vc_bulk_usb_release();
}

void vc_bulk_usb_ack(uint16_t id, bool is_get) {
    if (id == VC_STORE_ALL_PARAMS_CHUNK) {
        if (is_get ? !usb_chunk_get_done : usb_chunk_set_open) return;   // session continues
        usb_chunk_sessions_close();
    }
    vc_bulk_usb_release();
}
