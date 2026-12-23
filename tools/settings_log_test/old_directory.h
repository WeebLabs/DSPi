/*
 * old_directory.h: builds the directory sector older firmware wrote. Include after
 * sim_flash.h, sim_device.h and settings_import.c.
 */
#pragma once

// Header and blocks of versions 1..31, as each release stored them.
static const uint16_t k_dir_bytes[32] = {0, 340, 344, 360, 380, 383, 399, 531, 533, 789, 1301, 1433, 1436, 1437,
    1439, 1442, 1443, 1571, 2955, 3035, 3327, 3035, 3147, 3151, 3407, 3439, 3439, 3443, 3455, 3459, 3455, 3459};

typedef struct {
    DirIndex          index;
    float             volume;
    char              names[PRESET_SLOTS][PRESET_NAME_LEN];
    DacHwMuteConfig   dac;
    WiringRecord      wiring;          // the first bytes, as many as the version had
    UartCtrlConfig    uart;
    I2cCtrlConfig     i2c;
    CsFlashConfig_v1  cs_config_v1;    // V7 and V8
    CsFlashConfig_v2  cs_config;       // V9..V29
    char              cs_names[CS_MAX_BINDINGS][CS_NAME_LEN];
    CsIrConfig_v2     cs_ir;           // V11..V16 stored the first 8 commands
    CsGroupConfig_v1  cs_groups;
    CsMacroConfig_v1  cs_macros;
    CsDisplayFlash_v1 cs_display;
    CsFlashConfig     cs_config_v30;   // V30 and later
    CsIrConfig        cs_ir_v30;
    CsMacroConfig     cs_macros_v30;
    CsDisplayFlash    cs_display_v30;
    DirLimiter        limiter;
    DirSmall          latency, ac3;
    char              input_names[INPUT_SOURCE_NAME_SLOTS][INPUT_SOURCE_NAME_LEN];
    char              board_name[DEVICE_NAME_LEN];
    DirPwm            pwm;
    uint8_t           led[4], previous[4];
    CsAutoConfig      autos;           // V31, behind the directory
} OldDirectory;

// Puts `d` in flash as `version` stored it. False when the layout has the wrong length.
static bool old_directory_store(const OldDirectory *d, uint8_t version) {
    const bool v30 = version >= 30;
    const void *const src[B_COUNT] = {
        [B_INDEX] = &d->index, [B_VOLUME] = &d->volume, [B_NAMES] = d->names, [B_DAC] = &d->dac,
        [B_WIRING] = &d->wiring, [B_UART] = &d->uart, [B_I2C] = &d->i2c,
        [B_CS_CONFIG] = v30 ? (const void *)&d->cs_config_v30 : version < 9 ? (const void *)&d->cs_config_v1
                                                                          : (const void *)&d->cs_config,
        [B_CS_NAMES] = d->cs_names, [B_CS_IR] = v30 ? (const void *)&d->cs_ir_v30 : (const void *)&d->cs_ir,
        [B_CS_GROUPS] = &d->cs_groups,
        [B_CS_MACROS] = v30 ? (const void *)&d->cs_macros_v30 : (const void *)&d->cs_macros,
        [B_CS_DISPLAY] = v30 ? (const void *)&d->cs_display_v30 : (const void *)&d->cs_display,
        [B_LIMITER] = &d->limiter, [B_LATENCY] = &d->latency, [B_INPUT_NAMES] = d->input_names,
        [B_BOARD_NAME] = d->board_name, [B_AC3] = &d->ac3, [B_PWM] = &d->pwm, [B_LED] = d->led,
        [B_PREVIOUS] = d->previous,
    };
    uint8_t *dir = g_flash + OLD_DIR_OFFSET;
    memset(dir, 0xFF, FLASH_LAYOUT_SECTOR);
    size_t n = sizeof(DirHeader);
    for (unsigned i = 0; i < sizeof k_blocks / sizeof k_blocks[0]; i++) {
        if (version < k_blocks[i].first || version > k_blocks[i].last) continue;
        const void *p = src[k_blocks[i].block];
        if (p) memcpy(dir + n, p, k_blocks[i].size);
        else memset(dir + n, 0xA5, k_blocks[i].size);   // V20's aux table: must not be read as anything
        n += k_blocks[i].size;
    }
    DirHeader h = {.magic = DIR_MAGIC, .version = version, .crc = crc32_update(0, dir + sizeof h, n - sizeof h)};
    memcpy(dir, &h, sizeof h);
    if (version == 31) {
        uint32_t crc = crc32_update(0, &d->autos, sizeof d->autos);
        memcpy(dir + n, &d->autos, sizeof d->autos);
        memcpy(dir + n + sizeof d->autos, &crc, sizeof crc);
    }
    return n == k_dir_bytes[version];
}
