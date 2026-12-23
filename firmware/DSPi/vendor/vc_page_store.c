/*
 * vc_page_store.c: STORE page (0x02). Command set: vendor_command_overhaul_plan.md
 * section 5.2. Every write is queued for the main loop through a pending flag;
 * bulk transfers run under the vc_bulk.c lock.
 */

#include "vc_core.h"
#include "vc_internal.h"
#include "config.h"
#include "usb_audio.h"
#include "flash_storage.h"
#include "settings_records.h"
#include "bulk_params.h"
#include "notify.h"
#include "save_policy.h"
#include "hardware/sync.h"

_Static_assert(sizeof(WireBulkParams) == 6224, "STORE.ALL_PARAMS GET_LEN in pages/store.def");

static VcResult store_preset_save_set(VcCtx *c) {
    pending_preset_save_slot = (uint8_t)c->addr;
    preset_save_pending = true;
    __dmb();
    return VC_OK;
}

static VcResult store_preset_load_set(VcCtx *c) {
    pending_preset_load_slot = (uint8_t)c->addr;
    pending_preset_load_by = (uint8_t)notify_get_source();
    preset_load_pending = true;
    __dmb();
    return VC_OK;
}

static VcResult store_preset_delete_set(VcCtx *c) {
    preset_delete_mask |= (uint16_t)(1u << c->addr);
    __dmb();
    return VC_OK;
}

static VcResult store_preset_name_get(VcCtx *c) {
    char name[PRESET_NAME_LEN];
    if (preset_get_name((uint8_t)c->addr, name) != PRESET_OK) return VC_ERR_ADDRESS;
    memcpy(c->out, name, PRESET_NAME_LEN);
    return VC_OK;
}

static VcResult store_preset_name_set(VcCtx *c) {
    char name[PRESET_NAME_LEN] = {0};
    memcpy(name, c->in, c->in_len < PRESET_NAME_LEN - 1 ? c->in_len : PRESET_NAME_LEN - 1);
    return preset_set_name((uint8_t)c->addr, name) == PRESET_OK ? VC_OK : VC_ERR_ADDRESS;
}

static VcResult store_preset_active_get(VcCtx *c) {
    c->out[0] = preset_active();
    return VC_OK;
}

static VcResult store_directory_get(VcCtx *c) {
    vc_out_u16(c, 0, device_settings.index.slot_occupied);
    c->out[2] = device_settings.startup.preset_mode;
    c->out[3] = device_settings.startup.preset_slot;
    c->out[4] = preset_active();
    return VC_OK;
}

static VcResult store_startup_get(VcCtx *c) {
    c->out[0] = device_settings.startup.preset_mode;
    c->out[1] = device_settings.startup.preset_slot;
    return VC_OK;
}

static VcResult store_startup_set(VcCtx *c) {
    uint8_t mode = vc_in_u8(c, 0), slot = vc_in_u8(c, 1);
    if (mode > PRESET_STARTUP_LAST_ACTIVE || slot >= PRESET_SLOTS) return VC_ERR_VALUE;
    device_settings.startup.preset_mode = mode;
    device_settings.startup.preset_slot = slot;
    return VC_OK;
}

// ---- Saving ----

static VcResult store_save_policy_get(VcCtx *c) {
    memcpy(c->out, &device_settings.timing, sizeof(SaveTiming));
    return VC_OK;
}

static VcResult store_save_policy_set(VcCtx *c) {
    SaveTiming t = {.mode = vc_in_u8(c, 0), .seconds = vc_in_u8(c, 1)};
    if (t.mode > SAVE_WHEN_SILENT || t.seconds < 1 || t.seconds > 60) return VC_ERR_VALUE;
    device_settings.timing = t;
    return VC_OK;
}

static VcResult store_save_state_get(VcCtx *c) {
    save_policy_state((SaveState *)c->out);
    return VC_OK;
}

static VcResult store_save_now_set(VcCtx *c) {
    (void)c;
    return save_policy_save_now() ? VC_OK : VC_ERR_STATE;
}

static VcResult store_save_hold_set(VcCtx *c) {
    uint8_t op = vc_in_u8(c, 0);
    if (op > SAVE_HOLD_DISCARD) return VC_ERR_VALUE;
    save_policy_hold(op);
    return VC_OK;
}

static VcResult store_temporary_get(VcCtx *c) {
    save_policy_temporary((TemporaryState *)c->out);
    return VC_OK;
}

static VcResult store_temporary_set(VcCtx *c) {
    switch (vc_in_u8(c, 0)) {
        case 1: save_policy_temporary_keep(); return VC_OK;
        case 2: save_policy_temporary_undo(); return VC_OK;
        default: return VC_ERR_VALUE;
    }
}

static VcResult store_reset_sound_set(VcCtx *c) {
    (void)c;
    sound_reset_pending = true;
    return VC_OK;
}

// Reached only through the bulk paths (USB, UART, I2C), with the buffer under the bulk lock.
static VcResult store_all_params_get(VcCtx *c) {
    if (c->out != vc_bulk_buf()) return VC_ERR_BLOCKED;
    bulk_params_collect((WireBulkParams *)c->out);
    return VC_OK;
}

static VcResult store_all_params_set(VcCtx *c) {
    if (c->in != vc_bulk_buf()) return VC_ERR_BLOCKED;
    if (c->in_len != sizeof(WireBulkParams)) return VC_ERR_LENGTH;
    VcResult r = vc_bulk_params_check(c->in);
    if (r != VC_OK) return r;
    bulk_params_pending = true;   // guards bulk_param_buf from here; the lock drops at ACK
    return VC_OK;
}

static VcResult store_all_params_chunk_get(VcCtx *c) { return vc_bulk_chunk_get(c); }
static VcResult store_all_params_chunk_set(VcCtx *c) { return vc_bulk_chunk_set(c); }

#define VC_PAGE_DEF "pages/store.def"
#include "vc_page_table.inc"
