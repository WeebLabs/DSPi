/*
 * preset_import.c: see preset_import.h.
 *
 * A newer version appends blocks to the sequence in k_blocks. V45 removed the last output, so
 * older presets hold one more channel. New settings are records of the preset store.
 */
#include "preset_import.h"
#include "ac3_config.h"
#include "audio_input.h"
#include "crc32.h"
#include "dsp_pipeline.h"
#include "loudness.h"
#include "psybass.h"
#include "subharm.h"
#include "tube.h"
#include "upmix.h"
#include "usb_audio.h"
#include "vc_pins.h"

#include <stddef.h>
#include <string.h>

#define OLD_MAGIC  0x44535033u   // "DSP3"

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t slot;
    uint32_t crc;            // over the blocks
} OldHeader;

enum {
    P_EQ, P_BYPASS, P_DELAYS, P_UNUSED, P_LOUDNESS, P_CROSSFEED, P_MATRIX, P_OUTPUTS, P_PINS, P_NAMES,
    P_CLOCKS, P_LEVELLER, P_PREAMP, P_MASTER, P_INPUT, P_CROSSOVERS, P_I2S, P_I2S_PAIRS, P_ADAT,
    P_BLOCKS, P_LEVELLER_MASKS, P_LOUDNESS_MASK, P_CROSSFEED_MASK, P_CLOCK_MODE, P_CLOCK_PINS, P_QP,
    P_PSYBASS, P_ADAT_IN, P_UPMIX, P_SPDIF4, P_SUBHARM, P_SUBHARM_2, P_TUBE, P_LIMITER, P_UPMIX_2,
    P_SPATIAL, P_AC3, P_PWM, P_LINKS, P_TONE, P_COUNT
};
enum { ONE, PER_IN, PER_OUT, PER_CHANNEL, PER_CROSSPOINT, PER_SLOT };

// In flash order. `size` is one element.
static const struct { uint8_t since, count; uint16_t size; } k_blocks[P_COUNT] = {
    [P_EQ]             = {21, PER_CHANNEL, MAX_BANDS * 16},
    [P_BYPASS]         = {21, ONE, 8},           // unused f32, u8 bypass, 3 unused
    [P_DELAYS]         = {21, PER_CHANNEL, 4},
    [P_UNUSED]         = {21, ONE, 16},
    [P_LOUDNESS]       = {21, ONE, 12},          // u8 on, u8 treble off, 2 unused, f32 SPL, f32 %
    [P_CROSSFEED]      = {21, ONE, 12},          // WireCrossfeedParams, the mask unused
    [P_MATRIX]         = {21, PER_CROSSPOINT, sizeof(WireCrosspoint)},
    [P_OUTPUTS]        = {21, PER_OUT, sizeof(WireOutputChannel)},
    [P_PINS]           = {21, ONE, 8},
    [P_NAMES]          = {21, PER_CHANNEL, WIRE_NAME_LEN},
    [P_CLOCKS]         = {21, ONE, 8},           // u8 types[4], BCK, MCK, MCK on, multiplier
    [P_LEVELLER]       = {21, ONE, offsetof(WireLevellerConfig, detector_mask)},
    [P_PREAMP]         = {21, PER_IN, 4},
    [P_MASTER]         = {21, ONE, 4},
    [P_INPUT]          = {21, ONE, 4},           // u8 source, S/PDIF pin, LG Sound Sync, volume index
    [P_CROSSOVERS]     = {21, PER_CHANNEL, MAX_XOVER_BANDS * 16},
    [P_I2S]            = {21, ONE, 2},           // u8 pin, rate code
    [P_I2S_PAIRS]      = {22, ONE, 4},           // u8 channels, pins of pairs 1..3
    [P_ADAT]           = {23, ONE, 2},           // u8 on, pin
    [P_BLOCKS]         = {24, ONE, 3},           // u8 input_blocks (V41) or S/PDIF 2..4 mask, pins 2 and 3
    [P_LEVELLER_MASKS] = {25, ONE, 2},
    [P_LOUDNESS_MASK]  = {26, ONE, 2},
    [P_CROSSFEED_MASK] = {27, ONE, 1},
    [P_CLOCK_MODE]     = {28, ONE, 1},
    [P_CLOCK_PINS]     = {29, ONE, 2},           // u8 pin mode, slave BCK
    [P_QP]             = {30, PER_CHANNEL, MAX_BANDS * 2},
    [P_PSYBASS]        = {31, ONE, sizeof(WirePsybassParams)},
    [P_ADAT_IN]        = {32, ONE, 3},           // u8 pin, on, clock mode
    [P_UPMIX]          = {33, ONE, 44},          // profile 0 up to src_a
    [P_SPDIF4]         = {35, ONE, 1},
    [P_SUBHARM]        = {36, ONE, offsetof(WireSubharmParams, top_db)},
    [P_SUBHARM_2]      = {37, ONE, sizeof(WireSubharmParams) - offsetof(WireSubharmParams, top_db)},
    [P_TUBE]           = {38, ONE, sizeof(WireTubeParams)},
    [P_LIMITER]        = {39, PER_OUT, 10},      // all on, all groups, all thresholds, all releases
    [P_UPMIX_2]        = {42, ONE, 116},         // the rest of profile 0, then profile 1
    [P_SPATIAL]        = {43, ONE, sizeof(WireSpatialParams)},
    [P_AC3]            = {44, ONE, 3},
    [P_PWM]            = {45, PER_SLOT, 2},      // all right pins, then all levels
    [P_LINKS]          = {46, ONE, sizeof(WireLinkParams)},
    [P_TONE]           = {47, ONE, sizeof(WireToneParams)},
};
_Static_assert(sizeof(EqParamPacket) == 16 && offsetof(EqParamPacket, type) == 2 &&
               offsetof(WireBandParams, freq) == 4 && offsetof(EqParamPacket, freq) == 4 &&
               sizeof(WireUpmixProfile) == 80 && offsetof(WireUpmixProfile, src_a) == 44,
               "blocks copied unconverted changed layout");

typedef struct {
    const uint8_t *at[P_COUNT];     // NULL: newer than the preset
    uint32_t       bytes;
    uint16_t       version;
    uint8_t        outputs;         // held by the preset, NUM_OUTPUT_CHANNELS or one more
} OldPreset;

static bool find_blocks(const void *area, OldPreset *p) {
    const OldHeader *h = area;
    // V40 was a development branch that never shipped.
    if (h->magic != OLD_MAGIC || h->version < 21 || h->version > 47 || h->version == 40) return false;
    p->version = h->version;
    p->outputs = (uint8_t)(NUM_OUTPUT_CHANNELS + (h->version < 45));
    const uint8_t *q = (const uint8_t *)(h + 1);
    for (int b = 0; b < P_COUNT; b++) {
        p->at[b] = h->version >= k_blocks[b].since ? q : NULL;
        if (!p->at[b]) continue;
        const uint32_t counts[] = {[ONE] = 1, [PER_IN] = NUM_INPUT_CHANNELS, [PER_OUT] = p->outputs,
                                   [PER_CHANNEL] = (uint32_t)NUM_INPUT_CHANNELS + p->outputs,
                                   [PER_CROSSPOINT] = (uint32_t)NUM_INPUT_CHANNELS * p->outputs,
                                   [PER_SLOT] = NUM_PIN_OUTPUTS};
        q += k_blocks[b].size * counts[k_blocks[b].count];
    }
    p->bytes = (uint32_t)(q - (const uint8_t *)(h + 1));
    return true;
}

bool preset_old_valid(const void *area, uint8_t slot) {
    const OldHeader *h = area;
    OldPreset p;
    return find_blocks(area, &p) && h->slot == slot && crc32_update(0, h + 1, p.bytes) == h->crc;
}

static void band_read(WireBandParams *w, const uint8_t *packet, uint16_t qp) {
    memcpy(w, packet + 2, 2);                    // type, bypass
    memcpy(&w->freq, packet + 4, 12);
    memset(w->reserved, 0, sizeof w->reserved);
    if (w->type == FILTER_LINKWITZ_TRANSFORM) memcpy(w->reserved, &qp, 2);
}

// Outputs that no longer exist read as the default, so an old "all outputs" stays one.
static void mask_read(uint16_t *mask, uint16_t stored, uint16_t dflt, const OldPreset *p) {
    const uint16_t have = (uint16_t)((1u << NUM_OUTPUT_CHANNELS) - 1u);
    *mask = p->version < 45 ? (uint16_t)((stored & have) | (dflt & ~have)) : stored;
}

static void channels_read(const OldPreset *p, WireBulkParams *out) {
    for (int c = 0; c < NUM_CHANNELS; c++) {
        for (int b = 0; b < MAX_BANDS; b++) {
            uint16_t qp = 0;
            if (p->at[P_QP]) memcpy(&qp, p->at[P_QP] + (c * MAX_BANDS + b) * 2, 2);
            band_read(&out->eq[c][b], p->at[P_EQ] + (c * MAX_BANDS + b) * 16, qp);
        }
        for (int b = 0; b < MAX_XOVER_BANDS && c >= CH_OUT_1; b++)
            band_read(&out->crossovers[c - CH_OUT_1][b], p->at[P_CROSSOVERS] + (c * MAX_XOVER_BANDS + b) * 16, 0);
    }
    memcpy(out->channel_names.names, p->at[P_NAMES], NUM_CHANNELS * WIRE_NAME_LEN);
    memcpy(out->delays.delay_ms, p->at[P_DELAYS], NUM_CHANNELS * sizeof(float));
    memcpy(out->preamp.preamp_db, p->at[P_PREAMP], NUM_INPUT_CHANNELS * sizeof(float));
    memcpy(out->outputs, p->at[P_OUTPUTS], NUM_OUTPUT_CHANNELS * sizeof(WireOutputChannel));
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++)
        memcpy(out->crosspoints[i], p->at[P_MATRIX] + i * p->outputs * sizeof(WireCrosspoint),
               NUM_OUTPUT_CHANNELS * sizeof(WireCrosspoint));
}

#if PICO_RP2350
static void upmix_read(const OldPreset *p, WireBulkParams *out) {
    if (p->at[P_UPMIX]) memcpy(&out->upmix[0], p->at[P_UPMIX], offsetof(WireUpmixProfile, src_a));
    if (p->at[P_UPMIX_2]) {
        memcpy(&out->upmix[0].src_a, p->at[P_UPMIX_2], sizeof out->upmix - offsetof(WireUpmixProfile, src_a));
        for (int f = 0; f < WIRE_UPMIX_PROFILES; f++)
            for (int g = 0; g < 7 && p->version < 45; g++)
                out->upmix[f].routes[g].out_mask &= (uint16_t)~(1u << NUM_OUTPUT_CHANNELS);
        return;
    }
    // It played through matrix rows 0..4 (upmixer_spec.md 8.1), on or off: turned on later, it
    // must sound as it did.
    UpmixV1Crosspoint xp[5][NUM_OUTPUT_CHANNELS];
    uint16_t on = 0;
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        if (out->outputs[o].enabled) on |= (uint16_t)(1u << o);
        for (int r = 0; r < 5; r++) {
            const WireCrosspoint *w = &out->crosspoints[r][o];
            xp[r][o] = (UpmixV1Crosspoint){.enabled = w->enabled, .invert = w->phase_invert, .gain_db = w->gain_db};
        }
    }
    UpmixRoute routes[UPMIX_NUM_GEN];
    upmix_routes_from_v1(routes, xp, on);
    for (int g = 0; g < UPMIX_NUM_GEN; g++)
        out->upmix[0].routes[g] = (WireUpmixRoute){.out_mask = routes[g].out_mask, .trim_q1 = routes[g].trim_q1,
                                                   .flags = routes[g].flags};
}
#endif

static void effects_read(const OldPreset *p, WireBulkParams *out) {
    const uint8_t *l = p->at[P_LOUDNESS];
    out->loudness.enabled = l[0];
    out->loudness.treble = l[1] != 1;            // older presets wrote anything but 1 there
    memcpy(&out->loudness.ref_spl, l + 4, 8);
    uint16_t mask = out->loudness.output_mask;
    if (p->at[P_LOUDNESS_MASK]) memcpy(&mask, p->at[P_LOUDNESS_MASK], 2);
    mask_read(&mask, mask, LOUDNESS_DEFAULT_OUTPUT_MASK, p);
    out->loudness.output_mask = mask;

    uint8_t pairs = p->at[P_CROSSFEED_MASK] ? *p->at[P_CROSSFEED_MASK] : out->crossfeed.output_pair_mask;
    memcpy(&out->crossfeed, p->at[P_CROSSFEED], k_blocks[P_CROSSFEED].size);
    out->crossfeed.output_pair_mask = pairs;

    memcpy(&out->leveller, p->at[P_LEVELLER], k_blocks[P_LEVELLER].size);
    if (p->at[P_LEVELLER_MASKS]) memcpy(&out->leveller.detector_mask, p->at[P_LEVELLER_MASKS], 2);

#define MASKED(section, dflt)  do { uint16_t m = out->section.output_mask; mask_read(&m, m, dflt, p); \
                                    out->section.output_mask = m; } while (0)
    if (p->at[P_PSYBASS]) memcpy(&out->psybass, p->at[P_PSYBASS], sizeof out->psybass);
    MASKED(psybass, PSYBASS_DEFAULT_OUTPUT_MASK);
    if (p->at[P_SUBHARM]) memcpy(&out->subharm, p->at[P_SUBHARM], k_blocks[P_SUBHARM].size);
    if (p->at[P_SUBHARM_2]) memcpy(&out->subharm.top_db, p->at[P_SUBHARM_2], k_blocks[P_SUBHARM_2].size);
    MASKED(subharm, SUBHARM_DEFAULT_OUTPUT_MASK);
    if (p->at[P_TUBE]) memcpy(&out->tube, p->at[P_TUBE], sizeof out->tube);
    MASKED(tube, TUBE_DEFAULT_OUTPUT_MASK);
#undef MASKED
    if (p->at[P_SPATIAL]) memcpy(&out->spatial, p->at[P_SPATIAL], sizeof out->spatial);
    if (p->at[P_TONE]) memcpy(&out->tone, p->at[P_TONE], sizeof out->tone);
}

// Before links existed: IN1 and IN2 are linked when that changes nothing.
static bool stereo_inputs_match(const WireBulkParams *b) {
    return b->preamp.preamp_db[0] == b->preamp.preamp_db[1] && !memcmp(b->eq[0], b->eq[1], sizeof b->eq[0]);
}

void preset_old_read(const void *area, WireBulkParams *out) {
    OldPreset p;
    if (!find_blocks(area, &p)) return;
    channels_read(&p, out);
    out->bypass.bypass = p.at[P_BYPASS][4];
    effects_read(&p, out);
#if PICO_RP2350
    upmix_read(&p, out);
#endif
    if (p.at[P_LINKS]) {
        memcpy(&out->links, p.at[P_LINKS], sizeof out->links);
    } else {
        links_defaults(stereo_inputs_match(out));
        memcpy(out->links.entries, channel_links, sizeof channel_links);
    }

    const uint8_t *in = p.at[P_INPUT];
    memcpy(&out->master_volume.master_volume_db, p.at[P_MASTER], sizeof(float));
    out->input.source = in[0];
    out->lg_sound_sync.enabled = in[2] != 0;
    out->user_volume.user_volume_db = (float)(in[3] > CENTER_VOLUME_INDEX ? 0 : in[3] - CENTER_VOLUME_INDEX);
    if (p.at[P_AC3]) memcpy(&out->ac3, p.at[P_AC3], 3);
    for (int o = 0; o < NUM_OUTPUT_CHANNELS && p.at[P_LIMITER]; o++) {
        const uint8_t *l = p.at[P_LIMITER];
        LimiterOutputConfig c = {.enabled = l[o] != 0, .link_group = l[p.outputs + o]};
        memcpy(&c.threshold_db, l + 2 * p.outputs + 4 * o, sizeof(float));
        memcpy(&c.release_ms, l + 6 * p.outputs + 4 * o, sizeof(float));
        out->limiter.outputs[o] = c;
    }
    preset_old_wiring(area, &out->wiring.record);
}

// A pin of 0 was never set.
static void pin_read(uint8_t *pin, uint8_t stored) { if (stored) *pin = stored; }

void preset_old_wiring(const void *area, WiringRecord *w) {
    OldPreset p;
    if (!find_blocks(area, &p)) return;
    const uint8_t *b = p.at[P_CLOCKS];
    memset(w->output_pins, 0, sizeof w->output_pins);
    memcpy(w->output_pins, p.at[P_PINS], NUM_PIN_OUTPUTS);
    memcpy(w->output_types, b, NUM_PIN_OUTPUTS);
    w->i2s_bck_pin = b[4];
    w->i2s_mck_pin = b[5];
    w->i2s_mck_enabled = b[6] != 0;
    w->i2s_mck_multiplier = b[7] == 1;
    pin_read(&w->spdif_rx_pin, p.at[P_INPUT][1]);
    pin_read(&w->i2s_rx_pin, p.at[P_I2S][0]);
    w->i2s_input_rate_p1 = (uint8_t)(p.at[P_I2S][1] + 1);
    if ((b = p.at[P_I2S_PAIRS])) {
        pin_read(&w->i2s_input_channels, b[0]);
        for (int i = 0; i < 3; i++) pin_read(&w->i2s_rx_pin_ext[i], b[1 + i]);
    }
    if ((b = p.at[P_ADAT])) {
        w->adat_enabled = b[0] != 0;
        pin_read(&w->adat_pin, b[1]);
    }
    if ((b = p.at[P_BLOCKS])) {
        w->input_blocks = p.version >= 41 ? b[0] : input_blocks_from_legacy(b[0]);
        for (int i = 0; i < 2; i++) pin_read(&w->spdif_rx_pin_ext[i], b[1 + i]);
    }
    if ((b = p.at[P_CLOCK_MODE]) && b[0] <= 1) w->i2s_clock_mode = b[0];
    if ((b = p.at[P_CLOCK_PINS])) {
        if (b[0] <= 1) w->i2s_clock_pin_mode = b[0];
        pin_read(&w->i2s_bck_pin_slave, b[1]);
    }
    if ((b = p.at[P_ADAT_IN])) {
        if (b[0] != 0xFF) w->adat_input_pin = b[0];
        w->adat_input_enabled = b[1] != 0;
        if (b[2] <= 1) w->adat_input_clock_mode = b[2];
    }
    if ((b = p.at[P_SPDIF4])) pin_read(&w->spdif_rx_pin4, b[0]);
    b = p.at[P_PWM];
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
        w->output_pins_r[i] = b ? b[i] : pin_pwm_partner(w->output_pins[i], 0xFF);
        w->output_pwm_levels[i] = b ? b[NUM_PIN_OUTPUTS + i] : OUTPUT_PWM_LEVEL_DEFAULT;
        // Data from before PWM existed can never select it.
        if (!b && w->output_types[i] == OUTPUT_TYPE_PWM) w->output_types[i] = OUTPUT_TYPE_SPDIF;
    }
    wiring_check(w);
}
