/*
 * preset_store.c: see preset_store.h.
 */
#include "preset_store.h"
#include "audio_input.h"
#include "audio_pipeline.h"      // output-ring stall bracket
#include "crc32.h"
#include "flash_records.h"
#include "flash_write.h"
#include "lg_sound_sync.h"
#include "notify.h"
#include "preset_import.h"
#include "save_policy.h"
#include "settings_records.h"
#include "sound_records.h"
#include "subharm.h"
#include "transient_region.h"
#include "usb_audio.h"
#include "vc_pins.h"
#include "wiring_record.h"

#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include <stddef.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Areas
// ---------------------------------------------------------------------------

#define AREA_MAGIC  0x44535034u      // "DSP4"

// The preset records follow (sound_records.h).
typedef struct {
    uint32_t magic;
    uint32_t crc;                    // over the rest of the header and the records
    uint16_t len;                    // of the records
    uint8_t  slot;
    uint8_t  reserved;
    uint32_t sequence;               // higher = saved later, over all presets
    char     name[PRESET_NAME_LEN];  // when it was saved, for rebuilding the list
} AreaHeader;
_Static_assert(sizeof(AreaHeader) == 48, "on-flash header");
#define CRC_START  offsetof(AreaHeader, len)

static uint32_t area_offset(uint8_t area) {
#if PICO_RP2350
    if (area > PRESET_SLOTS) return PRESET_TWELFTH_OFFSET;
#endif
    return area < PRESET_SLOTS ? SLOT_SECTOR_OFFSET(area) : PRESET_SPARE_OFFSET;
}
const void *preset_area(uint8_t area) { return flash_read_ptr(area_offset(area)); }

// The header of a whole preset in today's format, or NULL.
static const AreaHeader *area_header(uint8_t area) {
    const AreaHeader *h = preset_area(area);
    if (h->magic != AREA_MAGIC || h->slot >= PRESET_SLOTS || h->len > SLOT_BYTES - sizeof *h) return NULL;
    uint32_t crc = crc32_update(0, (const uint8_t *)h + CRC_START, sizeof *h - CRC_START + h->len);
    return crc == h->crc ? h : NULL;
}

static bool area_holds(uint8_t area, uint8_t slot) {
    if (area >= PRESET_AREAS) return false;
    const AreaHeader *h = area_header(area);
    return h ? h->slot == slot : preset_old_valid(preset_area(area), slot);
}

static uint32_t area_sequence(uint8_t area) {
    const AreaHeader *h = area < PRESET_AREAS ? area_header(area) : NULL;
    return h ? h->sequence : 0;      // 0 also for a preset of older firmware
}

static bool area_is_old(uint8_t area) { return ((const AreaHeader *)preset_area(area))->magic != AREA_MAGIC; }

// ---------------------------------------------------------------------------
// The list
// ---------------------------------------------------------------------------

static uint8_t s_active_slot;
static uint8_t s_previous_slot;      // slot + 1, 0 = none
static uint8_t s_recall;             // PRESET_RECALL_* of the live state
static bool    s_startup_wiring;     // the active preset's stored wiring is still to come

static PresetIndex *list(void) { return &device_settings.index; }
static bool occupied(uint8_t slot) { return (list()->slot_occupied >> slot) & 1u; }

static void list_changed(void) {
    save_policy_changed(REC_PRESET_INDEX);
    save_policy_changed(REC_PRESET_NAMES);
}

static void set_undo(uint8_t kind, uint8_t slot) {
    PresetIndex *ix = list();
    ix->undo_kind = kind;
    ix->undo_slot = slot;
    ix->undo_area = occupied(slot) ? ix->area[slot] : PRESET_NO_AREA;
    ix->undo_sequence = area_sequence(ix->undo_area);
    memcpy(ix->undo_name, device_settings.preset_names[slot], PRESET_NAME_LEN);
}

// The undo copy goes only when no other area is free.
static uint8_t free_area(void) {
    const PresetIndex *ix = list();
    uint32_t used = 0, undo = 0;
    for (uint8_t s = 0; s < PRESET_SLOTS; s++) if (occupied(s)) used |= 1u << ix->area[s];
    if (ix->undo_kind != PRESET_UNDO_NONE && ix->undo_area < PRESET_AREAS) undo = 1u << ix->undo_area;
#if PICO_RP2350
    used |= 1u << PRESET_AREA_WIPED;
#endif
    uint32_t free = ((1u << PRESET_AREAS) - 1u) & ~used;
    if (free & ~undo) free &= ~undo;
    return (uint8_t)__builtin_ctz(free);
}

static void set_active(uint8_t slot, bool chosen) {
    if (slot != s_active_slot) s_previous_slot = (uint8_t)(s_active_slot + 1);
    s_active_slot = slot;
    if (!chosen) return;
    list()->last_active_slot = slot;
    list()->previous_slot = s_previous_slot;
}

uint8_t preset_active(void) { return s_active_slot; }
uint8_t preset_get_previous(void) { return s_previous_slot ? (uint8_t)(s_previous_slot - 1) : 0xFF; }

// The slot is empty now.
static void slot_emptied(uint8_t slot) {
    PresetIndex *ix = list();
    ix->slot_occupied &= (uint16_t)~(1u << slot);
    if (ix->previous_slot == slot + 1) ix->previous_slot = 0;
    if (s_previous_slot == slot + 1) s_previous_slot = 0;
}

void preset_delete(uint8_t slot) {
    if (slot >= PRESET_SLOTS) return;
    const bool reload = occupied(slot) && slot == s_active_slot;
    if (occupied(slot)) set_undo(PRESET_UNDO_DELETE, slot);
    slot_emptied(slot);
    memset(device_settings.preset_names[slot], 0, PRESET_NAME_LEN);
    list_changed();
    if (reload) (void)preset_load(slot);
}

static bool undo_reloads(void) {
    const PresetIndex *ix = list();
    return ix->undo_kind != PRESET_UNDO_NONE && ix->undo_slot == s_active_slot &&
           area_holds(ix->undo_area, ix->undo_slot);
}

static void undo_in_list(void) {
    PresetIndex *ix = list();
    const uint8_t slot = ix->undo_slot;
    const bool into_empty = ix->undo_area == PRESET_NO_AREA, whole = area_holds(ix->undo_area, slot);
    if (into_empty) {
        slot_emptied(slot);
    } else if (whole) {
        ix->slot_occupied |= (uint16_t)(1u << slot);
        ix->area[slot] = ix->undo_area;
    }
    // A name given to a preset that stays occupied is not part of the save.
    if (into_empty || (whole && ix->undo_kind == PRESET_UNDO_DELETE))
        memcpy(device_settings.preset_names[slot], ix->undo_name, PRESET_NAME_LEN);
    ix->undo_kind = PRESET_UNDO_NONE;
}

void preset_undo(void) {
    const uint8_t slot = list()->undo_slot;
    const bool reload = undo_reloads();
    if (list()->undo_kind == PRESET_UNDO_NONE) return;
    undo_in_list();
    list_changed();
    if (reload) (void)preset_load(slot);
    else if (slot == s_active_slot && !occupied(slot)) save_policy_changed(REC_SOUND);   // it plays on, stored nowhere
}

// Boot. A power cut during a save can leave the copy for the undo overwritten.
static void undo_check(void) {
    PresetIndex *ix = list();
    if (ix->undo_kind == PRESET_UNDO_NONE || ix->undo_area == PRESET_NO_AREA) return;
    if (!area_holds(ix->undo_area, ix->undo_slot) || area_sequence(ix->undo_area) != ix->undo_sequence)
        ix->undo_kind = PRESET_UNDO_NONE;
}

// Boot, after a crash: wiring stored in a preset since the commit `sequence` can be the cause.
static void undo_crashed_save(uint32_t sequence) {
    const PresetIndex *ix = list();
    const uint8_t slot = ix->undo_slot;
    LogRecord before;
    if (ix->undo_kind != PRESET_UNDO_SAVE || !settings_log_before(REC_PRESET_INDEX, sequence, &before)) return;
    if (before.data) {
        const PresetIndex *was = before.data;
        if (((was->slot_occupied >> slot) & 1u) && was->area[slot] == ix->area[slot]) return;
    }
    undo_in_list();
    (void)settings_save(REC_BIT(REC_PRESET_INDEX) | REC_BIT(REC_PRESET_NAMES));
}

uint8_t preset_get_name(uint8_t slot, char *name_out) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;
    memcpy(name_out, device_settings.preset_names[slot], PRESET_NAME_LEN);
    return PRESET_OK;
}

uint8_t preset_set_name(uint8_t slot, const char *name) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;
    memset(device_settings.preset_names[slot], 0, PRESET_NAME_LEN);
    strncpy(device_settings.preset_names[slot], name, PRESET_NAME_LEN - 1);
    return PRESET_OK;
}

#if PICO_RP2350
// Boot. A preset or an undo copy in the area that the next firmware install erases moves out of it.
// The list follows the copy, so a power cut leaves the old place in use.
static void leave_wiped_area(void) {
    PresetIndex *ix = list();
    uint8_t slot = 0;
    while (slot < PRESET_SLOTS && !(occupied(slot) && ix->area[slot] == PRESET_AREA_WIPED)) slot++;
    const bool undo = ix->undo_kind != PRESET_UNDO_NONE && ix->undo_area == PRESET_AREA_WIPED;
    if (slot == PRESET_SLOTS && !undo) return;
    if (!settings_writable() || !flash_stage_held()) return;
    if (!area_holds(PRESET_AREA_WIPED, undo ? ix->undo_slot : slot)) return;

    const uint8_t area = free_area();
    PageWriter w = {.page = flash_stage_bytes, .offset = area_offset(area)};
    flash_write_begin();
    flash_write_erase(area_offset(area), SLOT_BYTES);
    page_put(&w, preset_area(PRESET_AREA_WIPED), SLOT_BYTES);
    page_flush(&w);
    flash_write_end();
    if (memcmp(preset_area(area), preset_area(PRESET_AREA_WIPED), SLOT_BYTES) != 0) return;
    if (slot < PRESET_SLOTS) ix->area[slot] = area;
    if (undo) ix->undo_area = area;
    (void)settings_save(REC_BIT(REC_PRESET_INDEX));
}
#endif

// The stored list is gone. The areas say which preset they hold; one not saved since the upgrade
// is still where older firmware put it, or where leave_wiped_area() did.
static void rebuild_list(void) {
    PresetIndex *ix = list();
    uint32_t newest[PRESET_SLOTS] = {0};
    uint16_t found = 0;
    for (uint8_t a = 0; a < PRESET_AREAS; a++) {
        const AreaHeader *h = area_header(a);
        if (!h || (((found >> h->slot) & 1u) && h->sequence < newest[h->slot])) continue;
        found |= (uint16_t)(1u << h->slot);
        newest[h->slot] = h->sequence;
        ix->area[h->slot] = a;
        (void)preset_set_name(h->slot, h->name);
    }
    if (!found && ix->slot_occupied) return;   // just imported from older firmware
    for (uint8_t s = 0; s < PRESET_SLOTS; s++) {
        if ((found >> s) & 1u) continue;
        for (uint8_t a = 0; a < PRESET_AREAS; a++) {
            if (!preset_old_valid(preset_area(a), s)) continue;
            found |= (uint16_t)(1u << s);
            ix->area[s] = a;
        }
    }
    if (!found) return;
    ix->slot_occupied = found;
    ix->undo_kind = PRESET_UNDO_NONE;
    save_policy_list_rebuilt();
}

// The empty list is stored first, so a power cut leaves no slot that points at nothing.
void presets_erase(void) {
    memset(device_settings.preset_names, 0, sizeof device_settings.preset_names);
    list()->slot_occupied = 0;
    list()->undo_kind = PRESET_UNDO_NONE;
    (void)settings_save(REC_BIT(REC_PRESET_INDEX) | REC_BIT(REC_PRESET_NAMES));
    for (uint8_t a = 0; a < PRESET_AREAS; a++) {
        watchdog_update();           // worn flash can take longer than its limit for all of them
        flash_write_begin();
        flash_write_erase(area_offset(a), SLOT_BYTES);
        flash_write_end();
    }
}

// ---------------------------------------------------------------------------
// Saving
// ---------------------------------------------------------------------------

// Record *i of what a save stores, from the live state in `b`.
static bool record_to_save(const WireBulkParams *b, const WiringRecord *wiring, unsigned *i, LogRecord *r) {
    while (*i < k_sound_record_count) {
        const SoundRecord *s = &k_sound_records[(*i)++];
        if (s->recall && !(s_recall & s->recall)) continue;
        *r = (LogRecord){s->tag, s->version, s->size,
                         s->tag == SND_WIRING ? (const void *)wiring : (const uint8_t *)b + s->offset};
        return true;
    }
    return false;
}

static bool write_area(uint8_t area, uint8_t slot) {
    uint32_t sequence = 0;
    for (uint8_t a = 0; a < PRESET_AREAS; a++) {
        const AreaHeader *h = area_header(a);
        if (h && h->sequence > sequence) sequence = h->sequence;
    }
    WiringRecord wiring;
    wiring_chosen(&wiring);

    AreaHeader h = {.magic = AREA_MAGIC, .slot = slot, .sequence = sequence + 1u};
    memcpy(h.name, device_settings.preset_names[slot], PRESET_NAME_LEN);
    LogRecord r;
    // Interrupts are masked from here to the end: none can change the image under the checksum.
    flash_write_begin();
    WireBulkParams *b = notify_image();
    bulk_params_collect(b);
    uint32_t len = 0;
    for (unsigned i = 0; record_to_save(b, &wiring, &i, &r);) len += record_bytes(r.len);
    const bool fits = len <= SLOT_BYTES - sizeof h;
    if (fits) {
        h.len = (uint16_t)len;
        h.crc = crc32_update(0, (const uint8_t *)&h + CRC_START, sizeof h - CRC_START);
        for (unsigned i = 0; record_to_save(b, &wiring, &i, &r);) h.crc = record_crc(h.crc, &r);
        PageWriter w = {.page = flash_stage_bytes, .offset = area_offset(area)};
        flash_write_erase(area_offset(area), SLOT_BYTES);
        page_put(&w, &h, sizeof h);
        for (unsigned i = 0; record_to_save(b, &wiring, &i, &r);) record_put(&w, &r);
        page_flush(&w);
    }
    flash_write_end();
    const AreaHeader *got = area_header(area);
    return fits && got && got->crc == h.crc;
}

uint8_t preset_save(uint8_t slot) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;
    if (!settings_writable() || !flash_stage_held()) return PRESET_ERR_FLASH_WRITE;
    PresetIndex *ix = list();
    // The stored list may still name an area that this save is about to reuse.
    if (save_policy_pending(REC_BIT(REC_PRESET_INDEX)) &&
        save_policy_write(REC_BIT(REC_PRESET_INDEX)) != PRESET_OK) return PRESET_ERR_FLASH_WRITE;

    const uint8_t area = free_area();
    if (area == ix->undo_area) ix->undo_kind = PRESET_UNDO_NONE;
    // Checking what is in flash takes longer than the output rings hold.
    output_rings_stall_begin();
    const bool written = write_area(area, slot) || write_area(area, slot);
    output_rings_stall_end();
    if (!written) return PRESET_ERR_FLASH_WRITE;

    set_undo(PRESET_UNDO_SAVE, slot);
    ix->area[slot] = area;
    ix->slot_occupied |= (uint16_t)(1u << slot);
    set_active(slot, true);
    save_policy_sound_clean();
    // With the names: while a hold is on, a discard would bring this preset's old name back.
    return save_policy_write(REC_BIT(REC_PRESET_INDEX) | REC_BIT(REC_PRESET_NAMES));
}

// ---------------------------------------------------------------------------
// Loading
// ---------------------------------------------------------------------------

static void read_records(const AreaHeader *h, WireBulkParams *out) {
    const uint8_t *base = (const uint8_t *)(h + 1);
    uint8_t have = 0;
    LogRecord r;
    for (uint32_t at = 0; record_next(base, &at, h->len, &r);) {
        for (unsigned i = 0; i < k_sound_record_count; i++) {
            const SoundRecord *s = &k_sound_records[i];
            if (s->tag != r.tag || s->version != r.version) continue;
            memcpy((uint8_t *)out + s->offset, r.data, r.len < s->size ? r.len : s->size);
            have |= s->recall;
        }
    }
    out->preset.recall &= have;      // an option counts only with what it stores
}

// The defaults, and what the preset in `area` holds over them.
static void read_preset(uint8_t slot, bool stored, WireBulkParams *out) {
    sound_defaults(out);
    wiring_device(&out->wiring.record);
    if (!stored) return;
    const uint8_t area = list()->area[slot];
    if (area_is_old(area)) {
        preset_old_read(preset_area(area), out);
        out->preset.recall = list()->old_recall[slot];
    } else {
        read_records(preset_area(area), out);
    }
    // An old preset always holds wiring.
    if (!(out->preset.recall & PRESET_RECALL_WIRING)) wiring_device(&out->wiring.record);
}

bool preset_loadable(uint8_t slot) { return !occupied(slot) || area_holds(list()->area[slot], slot); }

// Moves to the wiring `want`, the preset's own or the device's, and to the input `source` when the
// preset chose one.
static void use_wiring(const WiringRecord *want, bool own, uint8_t source, bool chosen) {
    const uint8_t now = input_source_change_pending ? pending_input_source : active_input_source;
    const bool stays = !own && !wiring_is_own();
    if (!chosen || !input_source_valid(source))
        source = stays || wiring_has_input(want, now) ? now : INPUT_SOURCE_USB;
    if (own) source = wiring_use_own(want, NULL, source);
    // Again for wiring that stays, when it has the chosen input switched off.
    else if (!stays || !input_source_selectable(source)) source = wiring_use_device(want, NULL, source, 0);
    input_source_settle(source, source == now ? INPUT_REQ_RESTATE : INPUT_REQ_HAND);
}

// What a reset clears besides the sound image.
static void monitoring_off(void) {
    subharm_config.solo = false;
    user_mute = false;
    uint8_t off = 0;
    notify_param_write(offsetof(WireBulkParams, user_volume.user_mute), sizeof off, &off);
}

uint8_t preset_load(uint8_t slot) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;
    if (!preset_loadable(slot)) return PRESET_ERR_CRC;
    const bool stored = occupied(slot);

    // Before the bracket: a control surface hears a preset change in it, and the pushes merge.
    notify_push_preset_loaded(slot);
    notify_begin_bulk(PARAM_SRC_PRESET);
    WireBulkParams *b = notify_image();
    read_preset(slot, stored, b);
    // Changes to single settings land in the image too, so what is needed later is taken now.
    const uint8_t recall = b->preset.recall, source = b->input.source;
    const float user_db = b->user_volume.user_volume_db, master_db = b->master_volume.master_volume_db;
    const WiringRecord wiring = b->wiring.record;
    if (!stored) monitoring_off();
    sound_apply(b);
    s_recall = recall;
    s_startup_wiring = false;
    use_wiring(&wiring, (recall & PRESET_RECALL_WIRING) != 0, source, (recall & PRESET_RECALL_INPUT) != 0);
    lg_sound_sync_on_preset_loaded();
    if (recall & PRESET_RECALL_USER_VOLUME) update_user_volume(user_db);
    if (recall & PRESET_RECALL_MASTER_VOLUME) update_master_volume(master_db);
    sound_state_replaced();
    set_active(slot, save_change_origin() != CHANGE_AUTOMATIC);
    save_policy_changed(REC_PRESET_INDEX);
    save_policy_sound_clean();
    notify_end_bulk();
    return PRESET_OK;
}

void sound_reset(void) {
    notify_begin_bulk(PARAM_SRC_FACTORY);
    WireBulkParams *b = notify_image();
    sound_defaults(b);
    monitoring_off();
    sound_apply(b);
    sound_state_replaced();
    save_policy_changed(REC_SOUND);  // again: a save queued before the reset has cleared it
    notify_end_bulk();
}

// ---------------------------------------------------------------------------
// Options
// ---------------------------------------------------------------------------

uint8_t preset_recall(void) { return s_recall; }

bool preset_set_recall(uint8_t recall) {
    if ((recall & PRESET_RECALL_WIRING) && !(s_recall & PRESET_RECALL_WIRING)) {
        if (wiring_changes_queued()) return false;
        wiring_make_own();
    }
    if (!(recall & PRESET_RECALL_WIRING)) s_startup_wiring = false;
    s_recall = recall;
    return true;
}

void preset_recall_applied(uint8_t recall) {
    s_recall = recall & PRESET_RECALL_ALL;
    s_startup_wiring = false;
}

bool preset_wiring_due(void) {
    if (wiring_changes_queued() || bulk_params_pending) return false;
    return s_startup_wiring || (wiring_is_own() && !(s_recall & PRESET_RECALL_WIRING));
}

void preset_wiring_settle(void) {
    notify_begin_bulk(PARAM_SRC_PRESET);
    WireBulkParams *b = notify_image();
    read_preset(s_active_slot, s_startup_wiring, b);
    const WiringRecord w = b->wiring.record;
    const uint8_t now = active_input_source, source = b->input.source;
    // The input in use stays unless this wiring has it switched off.
    use_wiring(&w, s_startup_wiring, wiring_has_input(&w, now) ? now : source, s_startup_wiring);
    s_startup_wiring = false;
    notify_end_bulk();
}

void preset_wiring_revert(void) {
    const uint8_t slot = s_active_slot;
    WireBulkParams *b = notify_image();
    read_preset(slot, occupied(slot) && preset_loadable(slot), b);
    const uint8_t stored = b->preset.recall & PRESET_RECALL_WIRING;
    s_recall = (uint8_t)((s_recall & ~PRESET_RECALL_WIRING) | stored);
    s_startup_wiring = stored != 0;
}

// ---------------------------------------------------------------------------
// Requests
// ---------------------------------------------------------------------------

static PresetRequest    s_requests[PRESET_SLOTS + 4];   // every preset deleted at once, and a few more
static volatile uint8_t s_request_count;

bool preset_request(PresetOp op, uint8_t slot) {
    const PresetRequest r = {.op = (uint8_t)op, .slot = slot, .by = (uint8_t)notify_get_source(),
                             .after_bulk = bulk_params_pending};
    uint32_t f = save_and_disable_interrupts();
    uint8_t n = s_request_count;
    // Only the last of several loads in a row counts: a knob can turn faster than presets load.
    if (n && op == PRESET_OP_LOAD && s_requests[n - 1].op == op && s_requests[n - 1].after_bulk == r.after_bulk) n--;
    const bool ok = n < sizeof s_requests / sizeof s_requests[0];
    if (ok) {
        s_requests[n] = r;
        s_request_count = (uint8_t)(n + 1);
    }
    restore_interrupts(f);
    return ok;
}

bool preset_request_replaces_state(void) {
    for (uint8_t i = 0; i < s_request_count; i++) if (s_requests[i].op != PRESET_OP_SAVE) return true;
    return false;
}

bool preset_requests_queued(void) { return s_request_count != 0; }

bool preset_request_replaces_sound(const PresetRequest *r) {
    switch (r->op) {
        case PRESET_OP_LOAD:   return preset_loadable(r->slot);
        case PRESET_OP_SAVE:   return false;
        case PRESET_OP_DELETE: return r->slot == s_active_slot && occupied(r->slot);
        case PRESET_OP_UNDO:   return undo_reloads();
        default:               return true;
    }
}

bool preset_request_writes(void) {
    for (uint8_t i = 0; i < s_request_count; i++) if (s_requests[i].op == PRESET_OP_SAVE) return true;
    return false;
}

bool preset_request_next(PresetRequest *r) {
    uint32_t f = save_and_disable_interrupts();
    bool any = s_request_count != 0;
    *r = s_requests[0];
    restore_interrupts(f);
    return any && !(r->after_bulk && bulk_params_pending) && !wiring_changes_queued() && !preset_wiring_due();
}

// A later load may have replaced the one that was seen.
void preset_request_take(PresetRequest *r) {
    uint32_t f = save_and_disable_interrupts();
    *r = s_requests[0];
    s_request_count--;
    memmove(&s_requests[0], &s_requests[1], s_request_count * sizeof s_requests[0]);
    restore_interrupts(f);
}

// A save cannot go first: it needs the buffer that the bulk SET is waiting in.
bool preset_request_before_bulk(void) {
    return s_request_count && !s_requests[0].after_bulk && s_requests[0].op != PRESET_OP_SAVE;
}

// ---------------------------------------------------------------------------
// Boot
// ---------------------------------------------------------------------------

// Everything the device owns but its wiring. Its pins and control interfaces come up in main.c.
static void apply_device_settings(void) {
    const StartupConfig *start = &device_settings.startup;
    settings_reapply(REC_LIMITER);
    settings_reapply(REC_LG_SOUND_SYNC);
    settings_reload(REC_AC3);
    settings_reload(REC_STATUS_LED);
    update_master_volume(start->volume_mode == STARTUP_VOLUME_FIXED ? start->volume_db
                                                                    : device_settings.master_volume_db);
    update_user_volume((float)device_settings.user_volume / 256.0f);
}

void preset_boot_load(void) {
    const uint32_t crashed = save_policy_boot();
    if (!settings_init(crashed)) rebuild_list();
    undo_check();
    if (crashed) undo_crashed_save(crashed);
#if PICO_RP2350
    leave_wiped_area();
#endif
    apply_device_settings();

    WiringRecord wiring;
    settings_get(REC_WIRING, &wiring);
    uint8_t source = wiring_use_device(&wiring, NULL, device_settings.input_source, PIN_VALIDATE_BOOT);
    if (source != active_input_source) input_source_queue(source, INPUT_REQ_HAND);

    const StartupConfig *start = &device_settings.startup;
    const uint8_t slot = start->preset_mode == PRESET_STARTUP_LAST_ACTIVE ? list()->last_active_slot
                                                                          : start->preset_slot;
    WireBulkParams *b = notify_image();
    read_preset(slot, occupied(slot) && preset_loadable(slot), b);
    s_recall = b->preset.recall;
    s_startup_wiring = (s_recall & PRESET_RECALL_WIRING) != 0;
    sound_apply(b);
    s_active_slot = slot;
    s_previous_slot = list()->previous_slot == slot + 1 ? 0 : list()->previous_slot;
}
