/*
 * old_preset.h: the preset areas older firmware wrote, field by field, for formats V21 to V47.
 */
#pragma once

#define OLD_PRESET_FIELDS(OUTS, PINS) \
    uint32_t magic; uint16_t version; uint16_t slot_index; uint32_t crc32; \
    EqParamPacket filter_recipes[NUM_INPUT_CHANNELS + (OUTS)][12]; float preamp_db; uint8_t bypass; \
    uint8_t padding[3]; float delays_ms[NUM_INPUT_CHANNELS + (OUTS)]; float channel_gain_db[3]; \
    uint8_t channel_mute[3]; uint8_t padding2; uint8_t loudness_enabled; \
    uint8_t loudness_treble_off, padding3[2]; float loudness_ref_spl; float loudness_intensity_pct; \
    uint8_t crossfeed_enabled; uint8_t crossfeed_preset; uint8_t crossfeed_itd_enabled; uint8_t padding4; \
    float crossfeed_custom_fc; float crossfeed_custom_feed_db; \
    WireCrosspoint matrix_crosspoints[NUM_INPUT_CHANNELS][OUTS]; WireOutputChannel matrix_outputs[OUTS]; \
    uint8_t output_pins[PINS]; uint8_t pin_padding[8 - (PINS)]; \
    char channel_names[NUM_INPUT_CHANNELS + (OUTS)][32]; uint8_t output_types[4]; uint8_t i2s_bck_pin; \
    uint8_t i2s_mck_pin; uint8_t i2s_mck_enabled; uint8_t i2s_mck_multiplier; uint8_t leveller_enabled; \
    uint8_t leveller_speed; uint8_t leveller_lookahead; uint8_t leveller_padding; float leveller_amount; \
    float leveller_max_gain_db; float leveller_gate_threshold_db; \
    float preamp_db_per_ch[NUM_INPUT_CHANNELS]; float master_volume_db; uint8_t input_source; \
    uint8_t spdif_rx_pin; uint8_t lg_sound_sync_enabled; uint8_t user_vol_index; \
    EqParamPacket xover_recipes[NUM_INPUT_CHANNELS + (OUTS)][4]; uint8_t i2s_rx_pin; uint8_t i2s_input_rate; \
    uint8_t i2s_input_channels; uint8_t i2s_rx_pin_ext[3]; uint8_t adat_enabled; uint8_t adat_pin; \
    uint8_t input_blocks; uint8_t spdif_rx_pin_ext[2]; uint8_t leveller_detector_mask; \
    uint8_t leveller_apply_mask; uint16_t loudness_output_mask; uint8_t crossfeed_output_pair_mask; \
    uint8_t i2s_clock_mode; uint8_t i2s_clock_pin_mode; uint8_t i2s_bck_pin_slave; \
    uint16_t peq_qp_x512[NUM_INPUT_CHANNELS + (OUTS)][12]; uint8_t psybass_enabled; \
    uint8_t psybass_reserved; uint16_t psybass_output_mask; float psybass_cutoff_hz; \
    float psybass_harmonics_db; float psybass_drive_db; float psybass_character_pct; \
    float psybass_original_db; uint8_t adat_input_pin; uint8_t adat_input_enabled; \
    uint8_t adat_input_clock_mode; uint8_t upmix_enabled; uint8_t upmix_center_mode; \
    uint8_t upmix_surround_mode; int8_t upmix_presence_q1; float upmix_strength_pct; \
    float upmix_center_width_pct; float upmix_corr_threshold_pct; float upmix_attack_ms; \
    float upmix_release_ms; float upmix_detector_hpf_hz; float upmix_surround_delay_ms; \
    float upmix_surround_hpf_hz; float upmix_surround_lpf_hz; float upmix_decorr_pct; uint8_t spdif_rx_pin4; \
    uint8_t subharm_enabled; uint8_t subharm_reserved; uint16_t subharm_output_mask; float subharm_low_db; \
    float subharm_high_db; float subharm_boost_db; float subharm_top_db; float subharm_select_depth; \
    float subharm_select_hold_ms; float subharm_ceiling_db; uint8_t subharm_select_mode; \
    uint8_t subharm_link_pairs; uint8_t subharm_reserved2[2]; uint8_t tube_enabled; uint8_t tube_type; \
    uint8_t tube_rectifier; uint8_t tube_xfmr_enabled; uint16_t tube_output_mask; uint8_t tube_reserved[2]; \
    float tube_drive_db; float tube_bias_pct; float tube_asym_db; float tube_hardness_pct; \
    float tube_sag_pct; float tube_xfmr_damping; float tube_xfmr_res_hz; float tube_mix_pct; \
    float tube_trim_db; float tube_reserved_f; uint8_t limiter_enabled[OUTS]; \
    uint8_t limiter_link_group[OUTS]; float limiter_threshold_db[OUTS]; float limiter_release_ms[OUTS]; \
    uint8_t upmix_v2[116]; WireSpatialParams spatial; uint8_t ac3_enabled; uint8_t ac3_drc_mode; \
    uint8_t ac3_dialnorm_mode;

// Up to V44 there was one more output, and one more pin.
typedef struct __attribute__((packed)) {
    OLD_PRESET_FIELDS(NUM_OUTPUT_CHANNELS + 1, NUM_PIN_OUTPUTS + 1)
} OldPresetV44;
typedef struct __attribute__((packed)) {
    OLD_PRESET_FIELDS(NUM_OUTPUT_CHANNELS, NUM_PIN_OUTPUTS)
    uint8_t output_pins_r[NUM_PIN_OUTPUTS], output_pwm_levels[NUM_PIN_OUTPUTS];
    ChannelLink channel_links[MAX_CHANNEL_LINKS];
    WireToneParams tone;
} OldPresetV47;
_Static_assert(sizeof(OldPresetV44) == (PICO_RP2350 ? 6604 : 2836), "as it was");

// Where each version ended: the first field it did not have.
static size_t old_preset_bytes(uint8_t v) {
#define END(version, type, field)  if (v <= version) return offsetof(type, field)
    END(21, OldPresetV44, i2s_input_channels);
    END(22, OldPresetV44, adat_enabled);
    END(23, OldPresetV44, input_blocks);
    END(24, OldPresetV44, leveller_detector_mask);
    END(25, OldPresetV44, loudness_output_mask);
    END(26, OldPresetV44, crossfeed_output_pair_mask);
    END(27, OldPresetV44, i2s_clock_mode);
    END(28, OldPresetV44, i2s_clock_pin_mode);
    END(29, OldPresetV44, peq_qp_x512);
    END(30, OldPresetV44, psybass_enabled);
    END(31, OldPresetV44, adat_input_pin);
    END(32, OldPresetV44, upmix_enabled);
    END(34, OldPresetV44, spdif_rx_pin4);
    END(35, OldPresetV44, subharm_enabled);
    END(36, OldPresetV44, subharm_top_db);
    END(37, OldPresetV44, tube_enabled);
    END(38, OldPresetV44, limiter_enabled);
    END(41, OldPresetV44, upmix_v2);
    END(42, OldPresetV44, spatial);
    END(43, OldPresetV44, ac3_enabled);
#undef END
    if (v == 44) return sizeof(OldPresetV44);
    if (v == 45) return offsetof(OldPresetV47, channel_links);
    return v == 46 ? offsetof(OldPresetV47, tone) : sizeof(OldPresetV47);
}

// Finishes `slot` as version `v` stored it, at `area` in flash.
static void old_preset_store(void *preset, uint8_t v, uint8_t slot, void *area) {
    OldPresetV47 *p = preset;            // both start alike
    const size_t n = old_preset_bytes(v), head = offsetof(OldPresetV47, filter_recipes);
    p->magic = 0x44535033u;
    p->version = v;
    p->slot_index = slot;
    p->crc32 = crc32_update(0, (uint8_t *)preset + head, n - head);
    memset(area, 0xFF, SLOT_BYTES);
    memcpy(area, preset, n);
}
