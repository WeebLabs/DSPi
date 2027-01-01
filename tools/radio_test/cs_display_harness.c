/*
 * cs_display_harness.c: the real display driver (control_surfaces_display.c, included whole) against an
 * emulated panel. The I2C bytes it sends are decoded into what the glass would show: HD44780 DDRAM behind a
 * PCF8574, or SSD1306 pixels read back into glyphs. Fake Bluetooth now playing text, track times, Wi-Fi state
 * and stream summaries.
 *
 *   cs_display_harness           sample frames of the now playing pages (16x2, 20x4, 128x64)
 *   cs_display_harness --check   assertions only: panel equals the driver's lines, rows step in phase, dim and off
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include "control_surfaces_display.c"

// ---- Fake world --------------------------------------------------------------------------------------------

static const char *g_np[3] = {"", "", ""};
static uint8_t g_seq = 1;
static uint32_t g_pos0 = CS_TEXT_UNKNOWN, g_len = CS_TEXT_UNKNOWN, g_t;   // g_t: harness ms
static uint8_t g_scroll;   // CsDisplayCfg.scroll_step the next setup() applies

const char *bt_audio_np_text(uint8_t f) { return f < 3 ? g_np[f] : ""; }
uint8_t bt_audio_np_seq(void) { return g_seq; }
uint8_t bt_audio_np_state(void) { return BT_AUDIO_NP_PLAYING; }
void bt_audio_np_progress(uint32_t *pos, uint32_t *len) {
    *pos = g_pos0 == CS_TEXT_UNKNOWN ? g_pos0 : g_pos0 + g_t;
    *len = g_len;
}

// Fake Wi-Fi lines (the network name over the state, and the address) and stream summaries.
static const char *g_wifi[3] = {"", "", ""};
static uint8_t g_wifi_seq = 1;
static float g_rssi = -100.0f;
static const char *g_stream = "";
static uint8_t g_stream_seq = 1;
static float g_bt_signal = -60.0f, g_kbps;
uint8_t cs_radio_text(uint8_t noun, uint8_t r, char *out, uint8_t cap) {
    if ((noun == CS_NOUN_WIFI_IP || noun == CS_NOUN_BT_STREAM || noun == CS_NOUN_AIRPLAY_STREAM) && !r) return 0u;
    if (noun == CS_NOUN_BT_STREAM || noun == CS_NOUN_AIRPLAY_STREAM) return cs_text_fold(g_stream, out, cap);
    return cs_text_fold(noun == CS_NOUN_WIFI_IP ? g_wifi[2] : g_wifi[r], out, cap);
}
uint8_t cs_radio_text_seq(uint8_t noun) {
    return noun == CS_NOUN_BT_STREAM || noun == CS_NOUN_AIRPLAY_STREAM ? g_stream_seq : g_wifi_seq;
}

// The firmware's Bluetooth and radio page rows of cs_noun_table and the other trigger nouns (CLIP,
// DAC_MUTE_TEST, PRESET_RELOAD, PRESET_SAVE), cut from control_surfaces_nouns.c by run.sh.
#define CS_BOOL_RO  CS_ACT_BIT(CS_ACT_IND_EQUALS)
#define CS_CONT_RO  (CS_ACT_BIT(CS_ACT_IND_ABOVE) | CS_ACT_BIT(CS_ACT_IND_LEVEL))
#define CS_BT_ACTS  CS_ACT_BIT(CS_ACT_TRIGGER)
#define CS_BT_RO    CS_BOOL_RO
#define CS_BT_TEXT  CS_NDF_DISPLAY
#define CS_BT_METER CS_CONT_RO
#define CS_RADIO_RW   (CS_ACT_BIT(CS_ACT_TOGGLE) | CS_ACT_BIT(CS_ACT_SET) | CS_ACT_BIT(CS_ACT_FOLLOW) | \
                       CS_ACT_BIT(CS_ACT_IND_EQUALS))
#define CS_AIRPLAY_RW CS_RADIO_RW
#define CS_RSSI_MIN  -100.0f
#define CS_RSSI_MAX  -20.0f
#define CS_AIRPLAY_TEXT   CS_NDF_DISPLAY
#define CS_AIRPLAY_METER  CS_CONT_RO
#define CS_BT_KBPS_MAX       1000
#define CS_AP_KBPS_MAX       2000
#define CS_BT_BUFFER_MAX_MS  500
#define Q8(x)  ((int16_t)((x) * 256 + ((x) >= 0 ? 0.5f : -0.5f)))
const CsNounDesc cs_noun_table[CS_NOUN_COUNT] = {
#include "cs_noun_rows.inc"
    // The one targeted row: page labels and channel lists.
    [CS_NOUN_OUTPUT_GAIN] = {CS_KIND_CONTINUOUS, 0, CS_ACT_BIT(CS_ACT_ADJUST) | CS_CONT_RO, Q8(-60), Q8(12),
                             CS_UNIT_DB, CS_TARGET_OUTPUT_CH, NUM_OUTPUT_CHANNELS, 0},
};
static float g_gain[NUM_OUTPUT_CHANNELS];

static float g_level = -60.0f;   // loudest input, dBFS; -60 is the meter floor
static bool g_suspended;         // the USB host sleeps
volatile uint8_t active_input_source = INPUT_SOURCE_USB;
bool tud_suspended(void) { return g_suspended; }

float cs_noun_get(uint8_t noun, uint8_t target, uint8_t index) {
    (void)index;
    if (noun == CS_NOUN_INPUT_LEVEL_MAX) return g_level;
    if (noun == CS_NOUN_OUTPUT_GAIN) return g_gain[target];
    if (noun == CS_NOUN_WIFI_RSSI) return g_rssi;
    if (noun == CS_NOUN_BT_SIGNAL) return g_bt_signal;
    if (noun == CS_NOUN_BT_BITRATE || noun == CS_NOUN_AIRPLAY_BITRATE) return g_kbps;
    uint32_t pos, len;
    bt_audio_np_progress(&pos, &len);
    if (noun != CS_NOUN_BT_PROGRESS || pos == CS_TEXT_UNKNOWN || len == CS_TEXT_UNKNOWN) return 0.0f;
    return (float)pos * 100.0f / (float)len;
}
bool cs_noun_span(uint8_t noun, float *lo, float *hi) {   // the percent and dB meters the radio rows need
    const CsNounDesc *nd = &cs_noun_table[noun];
    if (nd->kind != CS_KIND_CONTINUOUS || (nd->unit != CS_UNIT_PERCENT && nd->unit != CS_UNIT_DB)) return false;
    *lo = nd->min_q / 256.0f, *hi = nd->max_q / 256.0f;
    return *hi > *lo;
}
bool cs_unit_is_log(uint8_t unit) { (void)unit; return false; }
uint8_t cs_noun_validate_targets(uint8_t n, uint16_t t, uint8_t i) {
    (void)i;
    return (cs_noun_table[n].target_kind == CS_TARGET_NONE) == (t == 0) ? 0 : CS_STATUS_INVALID_TARGET;
}
bool control_surfaces_busy(void) { return false; }
const CsMacro *control_surfaces_get_macro(uint8_t i) { (void)i; return NULL; }
const char *control_surfaces_get_name(uint8_t i) { (void)i; return ""; }
static CsDisplayFlash g_stored;   // the blob in flash, all zero unless a check stores one
const void *settings_view(uint8_t tag) { (void)tag; return &g_stored; }
uint8_t preset_get_name(uint8_t s, char *n) { (void)s, (void)n; return 1; }
DeviceSettings device_settings;
void gpio_set_function(unsigned g, int f) { (void)g, (void)f; }
void gpio_pull_up(unsigned g) { (void)g; }

// ---- I2C capture and panel emulation -----------------------------------------------------------------------

#define NO_WORD 0xFFFFFFFFu
static i2c_hw_t g_hw = {NO_WORD, 0, 0, 0, 0};
static struct i2c_inst { int n; } g_i2c0, g_i2c1;
i2c_inst_t *const i2c0 = &g_i2c0, *const i2c1 = &g_i2c1;
i2c_hw_t *i2c_get_hw(i2c_inst_t *i) { (void)i; return &g_hw; }
unsigned i2c_init(i2c_inst_t *i, unsigned b) { (void)i; return b; }
void i2c_deinit(i2c_inst_t *i) { (void)i; }

static uint8_t g_ddram[128], g_ac;   // HD44780 and US2066
static uint8_t g_cg[64], g_cg_ac;    // CGRAM: 8 glyphs of 8 rows
static bool g_mode8 = true, g_half, g_cgram;
static uint8_t g_hi, g_prev = 0;
static uint8_t g_fb[8][132], g_page, g_col;   // SSD1306 / SH1106
static int g_ox_state;                        // 0 control byte next, 1 command, 2 command argument, 3 data
static bool g_lit;                            // display on
static uint8_t g_contrast, g_precharge, g_vcomh;
static uint32_t g_power_cmds;                 // contrast, precharge, VCOMH, on and off commands taken

// US2066 extended-set bytes land here as stray addresses before the clear; the CGRAM upload readdresses each glyph.
static void hd_byte(uint8_t b, bool rs) {
    if (!rs) {
        if (b & 0x80) g_ac = b & 0x7F, g_cgram = false;
        else if (b & 0x40) g_cg_ac = b & 0x3F, g_cgram = true;
        else if (b == 0x01) memset(g_ddram, ' ', sizeof g_ddram), g_ac = 0;
        return;
    }
    if (!g_cgram) g_ddram[g_ac++ & 0x7F] = b;
    else g_cg[g_cg_ac++ & 0x3F] = b;
}

static void panel_word(uint32_t w) {
    const DispModelDesc *m = &s_models[s_model];
    uint8_t b = (uint8_t)w;
    if (m->pcf) {
        if ((g_prev & PCF_EN) && !(b & PCF_EN)) {   // the falling enable latches a nibble
            uint8_t nib = b >> 4;
            bool rs = b & PCF_RS;
            if (g_mode8) {
                if (nib == 0x2) g_mode8 = false;
            } else if (!g_half) {
                g_hi = nib, g_half = true;
            } else {
                g_half = false;
                hd_byte((uint8_t)(g_hi << 4 | nib), rs);
            }
        }
        g_prev = b;
        return;
    }
    if (!m->graphic) {   // US2066: control byte 0x00 (command) or 0x40 (data), one byte, STOP
        if (g_ox_state == 0) g_ox_state = b == 0x40 ? 3 : 1;
        else hd_byte(b, g_ox_state == 3);
        if (w & TXW_STOP) g_ox_state = 0;
        return;
    }
    // Graphic: a transaction is a control byte, then command bytes or data bytes; STOP ends it.
    static uint8_t cmd;
    if (g_ox_state == 0) g_ox_state = b == 0x40 ? 3 : 1;
    else if (g_ox_state == 3) {
        if (g_col < 132) g_fb[g_page][g_col++] = b;
    } else if (g_ox_state == 2) {
        if (cmd == 0x81) g_contrast = b;
        else if (cmd == 0xD9) g_precharge = b;
        else if (cmd == 0xDB) g_vcomh = b;
    } else if (g_ox_state == 1) {
        cmd = b;
        g_power_cmds += b == 0x81 || b == 0xD9 || b == 0xDB || b == 0xAE || b == 0xAF;
        if ((b & 0xF0) == 0xB0) g_page = b & 7;
        else if (b < 0x10) g_col = (uint8_t)((g_col & 0xF0) | b);
        else if (b < 0x20) g_col = (uint8_t)((g_col & 0x0F) | (b & 0x0F) << 4);
        else if (b == 0xAE || b == 0xAF) g_lit = b == 0xAF;
        g_ox_state = 2;
    }
    if (w & TXW_STOP) g_ox_state = 0;
}

static uint32_t g_words;   // bus words the panel has taken
static uint32_t g_hash;    // over every word and the ms it went out
static uint32_t g_rate, g_tick_words;   // words the bus takes a tick, 0 = no limit
static void capture(void) {
    if (g_hw.data_cmd != NO_WORD) {
        panel_word(g_hw.data_cmd), g_words++, g_tick_words++;
        g_hash = (g_hash ^ g_hw.data_cmd ^ g_t << 12) * 16777619u;
    }
    g_hw.data_cmd = NO_WORD;
}
size_t i2c_get_write_available(i2c_inst_t *i) {
    (void)i;
    capture();   // the word written since the last call
    return g_rate && g_tick_words >= g_rate ? 0 : 16;
}

static void tick(void) {
    g_tick_words = 0;
    cs_display_tick();
    capture();
    g_t++;
}

// Glyph of 5 font columns, or '\0' when none matches; the meter's filled and outlined blocks read '#' and 'o'.
static char glyph(const uint8_t c[5]) {
    if (!memcmp(s_block_font[0], c, 5)) return '#';
    if (!memcmp(s_block_font[1], c, 5)) return 'o';
    for (int k = 0; k < 95; k++)
        if (!memcmp(s_font[k], c, 5)) return (char)(32 + k);
    return 0;
}

// Text row r of the panel as the glass shows it; CGRAM cells print as '#' (full), 1-4 (partial fifths) or 'o'
// (outlined block).
static void panel_row(uint8_t r, char *out, char *inv) {
    const DispModelDesc *m = &s_models[s_model];
    memset(inv, ' ', 22);
    if (!m->graphic) {
        for (uint8_t c = 0; c < m->cols; c++) {
            uint8_t ch = g_ddram[((m->pcf ? s_hd_rows[r] : s_us_rows[r]) + c) & 0x7F];
            out[c] = ch == DISP_BAR_SUBCOL ? '#' : ch == DISP_GLYPH_BOX ? 'o'
                   : ch >= 1 && ch < DISP_BAR_SUBCOL ? (char)('0' + ch) : (char)ch;
        }
        out[m->cols] = 0;
        return;
    }
    uint8_t off = m->graphic == 2 ? 2 : 0;
    bool large = s_view_large && (r == m->value_row || r == m->value_row + 1u);
    uint8_t pitch = large ? 10 : 6, n = large ? DISP_LARGE_COLS : DISP_MAX_COLS;
    if (large && r == m->value_row + 1u) { out[0] = 0; inv[0] = 0; return; }   // printed with its top half
    for (uint8_t c = 0; c < n; c++) {
        uint8_t g[5];
        bool hl = false;
        for (uint8_t x = 0; x < 5; x++) {
            uint8_t px = (uint8_t)(c * pitch + (large ? 2 * x : x));
            bool h = (r == m->value_row || (large && r == m->value_row + 1u)) && px < s_bar_px;   // the inverted run
            hl |= h;
            if (large) {
                uint8_t t = g_fb[r][px + off], b = g_fb[r + 1][px + off];
                if (h) t = (uint8_t)~t, b = (uint8_t)~b;
                uint8_t v = 0;
                for (int k = 0; k < 4; k++) v |= (uint8_t)(((t >> (2 * k)) & 1) << k | ((b >> (2 * k)) & 1) << (k + 4));
                g[x] = v;
            } else {
                g[x] = h ? (uint8_t)~g_fb[r][px + off] : g_fb[r][px + off];
            }
        }
        char ch = glyph(g);
        out[c] = ch ? ch : '%';
        inv[c] = hl ? '=' : ' ';
    }
    out[n] = 0;
    inv[n] = 0;
}

static void show(const char *title) {
    const DispModelDesc *m = &s_models[s_model];
    uint8_t w = m->graphic ? DISP_MAX_COLS : m->cols;
    printf("  %s\n  +", title);
    for (uint8_t i = 0; i < w; i++) putchar('-');
    printf("+\n");
    for (uint8_t r = 0; r < m->rows; r++) {
        char row[24], inv[24];
        panel_row(r, row, inv);
        if (m->graphic && s_view_large && r == m->value_row + 1u) continue;
        bool big = m->graphic && s_view_large && r == m->value_row;
        printf("  |%-*s|%s\n", w, row, big ? "  (large, 2 pages)" : "");
        if (m->graphic && strchr(inv, '=')) printf("  |%-*s|  (inverted bar run)\n", w, inv);
    }
    printf("  +");
    for (uint8_t i = 0; i < w; i++) putchar('-');
    printf("+\n");
}

// ---- Scenarios --------------------------------------------------------------------------------------------

static void setup(uint8_t model, uint8_t noun, uint8_t pflags, uint8_t cflags) {
    cs_display_detach();
    cs_display_reset();
    memset(g_ddram, ' ', sizeof g_ddram);
    memset(g_fb, 0, sizeof g_fb);
    memset(g_cg, 0, sizeof g_cg);
    g_mode8 = true, g_half = false, g_prev = 0, g_ox_state = 0;
    CsDisplayPage p = {noun, 0, 0, (uint8_t)(CS_DPAGE_ACTIVE | pflags), ""};
    uint8_t st = control_surfaces_apply_display_page(0, &p);
    if (st) { printf("page %u flags 0x%02x refused: status %u\n", noun, pflags, st); exit(1); }
    CsBinding b;
    memset(&b, 0, sizeof b);
    b.index = model;
    b.gpio[0] = 4, b.gpio[1] = 5;
    cs_display_attach(&b);
    CsDisplayCfg c = {CS_DMODE_FIXED, 0, 30, 20, 0, cflags, 100, g_scroll, 0};
    if (control_surfaces_apply_display_cfg(&c)) { printf("config refused\n"); exit(1); }
    g_t = 0;
    while (s_state != DSTATE_LIVE) tick();
    for (int i = 0; i < 200; i++) tick();   // the first render on the glass
    g_t = 0;
    s_txt_key = 0;   // the scroll clock starts with the harness clock
    s_render_now = true;
    tick();
    g_t = 0;
}

static void track(const char *t, const char *a, const char *al, uint32_t pos, uint32_t len) {
    g_np[0] = t, g_np[1] = a, g_np[2] = al;
    g_seq++;
    g_pos0 = pos, g_len = len;
}

static void run_to(uint32_t ms) { while (g_t < ms) tick(); }

// A page brought up on a track already playing, so no track change pop covers the first frames.
static void page(uint8_t model, uint8_t noun, uint8_t pflags, uint8_t cflags, const char *t, const char *a,
                 const char *al, uint32_t pos, uint32_t len) {
    track(t, a, al, pos, len);
    setup(model, noun, pflags, cflags);
}

static void frames(const char *what, const uint32_t *at, int n) {
    printf("\n%s\n", what);
    for (int i = 0; i < n; i++) {
        char t[48];
        run_to(at[i]);
        snprintf(t, sizeof t, "t = %u.%03u s", at[i] / 1000, at[i] % 1000);
        show(t);
    }
}

static const char *k_model_name[] = {"", "16x2 LCD (HD44780 + PCF8574)", "20x4 LCD (HD44780 + PCF8574)", "", "", "",
                                     "128x64 OLED (SSD1306)"};

#define QUEEN "Bohemian Rhapsody (Remastered 2011)", "Queen", "A Night at the Opera (2011 Remaster)"

static void signal_samples(void);

static void samples(void) {
    static const uint32_t t92[] = {0, 1990, 2050, 2400, 4100, 9000};
    static const uint32_t t93[] = {0, 1990, 2050, 5000, 9000, 12800};
    const uint8_t models[] = {CS_DISP_MODEL_LCD1602, CS_DISP_MODEL_LCD2004, CS_DISP_MODEL_SSD1306_128X64};
    char what[160];
    for (unsigned k = 0; k < 3; k++) {
        for (int bar = 0; bar < 2; bar++) {
            page(models[k], CS_NOUN_BT_NOW_PLAYING, bar ? CS_DPAGE_BAR : 0, 0, QUEEN, 83000, 355000);
            snprintf(what, sizeof what, "== 92 Now Playing, %s, %s", k_model_name[models[k]], bar ? "bar" : "no bar");
            frames(what, t92, 6);
        }
    }
    page(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_BT_NOW_PLAYING, CS_DPAGE_LARGE | CS_DPAGE_BAR, 0, QUEEN, 83000, 355000);
    frames("== 92 Now Playing, 128x64 OLED, LARGE and bar", t92, 2);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_NOW_PLAYING, CS_DPAGE_BAR, 0, "Echoes", "Pink Floyd", "Meddle",
         3600000 - 1500, 3700000);
    frames("== 92, 16x2, bar: an hour-long track (hours from the start, so the line keeps its shape)",
           (const uint32_t[]){0, 2500}, 2);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_NOW_PLAYING, CS_DPAGE_BAR, 0, QUEEN, 83000, 355000);
    cs_display_set_edit(true);
    frames("== 92, 16x2, bar, edit armed (read-only lock marker)", (const uint32_t[]){100}, 1);
    page(CS_DISP_MODEL_LCD2004, CS_NOUN_BT_NOW_PLAYING, CS_DPAGE_BAR, 0, QUEEN, 83000, 355000);
    cs_display_set_edit(true);
    frames("== 92, 20x4, bar, edit armed", (const uint32_t[]){100}, 1);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_NOW_PLAYING, 0, 0, "", "", "", CS_TEXT_UNKNOWN, CS_TEXT_UNKNOWN);
    frames("== 92, 16x2, no phone", (const uint32_t[]){0}, 1);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_NOW_PLAYING, 0, 0, "", "Daft Punk", "", 5000, CS_TEXT_UNKNOWN);
    frames("== 92, 16x2, artist only, no track length", (const uint32_t[]){0}, 1);

    for (unsigned k = 0; k < 3; k++) {
        bool oled = models[k] == CS_DISP_MODEL_SSD1306_128X64;
        page(models[k], CS_NOUN_BT_TRACK, oled ? CS_DPAGE_LARGE : 0, 0, QUEEN, 0, 355000);
        snprintf(what, sizeof what, "== 93 BT Track, %s%s: both lines scroll in phase", k_model_name[models[k]],
                 oled ? ", LARGE" : "");
        frames(what, t93, 6);
    }
    page(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_BT_TRACK, 0, 0, QUEEN, 0, 355000);
    frames("== 93 BT Track, 128x64 OLED, small font", (const uint32_t[]){0, 5000}, 2);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TRACK, 0, 0, "Get Lucky", "Daft Punk", "Get Lucky - Single", 0, 248000);
    frames("== 93, 16x2, a single (the album repeats the title, dropped)", (const uint32_t[]){0}, 1);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TRACK, 0, 0, "", "Daft Punk", "Random Access Memories", 0, 248000);
    frames("== 93, 16x2, no title (the label stands in)", (const uint32_t[]){0}, 1);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TRACK, 0, 0, "", "", "", 0, 248000);
    frames("== 93, 16x2, nothing", (const uint32_t[]){0}, 1);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TRACK, 0,
         CS_DALIGN_CENTRE << CS_DCFG_LABEL_ALIGN_SHIFT | CS_DALIGN_CENTRE << CS_DCFG_VALUE_ALIGN_SHIFT, "Hey Jude",
         "The Beatles", "", 0, 248000);
    cs_display_set_edit(true);
    frames("== 93, 16x2, both lines centred, edit armed", (const uint32_t[]){100}, 1);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TRACK, 0, CS_DALIGN_RIGHT << CS_DCFG_VALUE_ALIGN_SHIFT, QUEEN, 0, 248000);
    cs_display_set_edit(true);
    frames("== 93, 16x2, value right-aligned, edit armed, long text", (const uint32_t[]){100, 2500}, 2);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TITLE, 0, 0, QUEEN, 0, 248000);
    frames("== 87 BT Title, 16x2 (unchanged)", (const uint32_t[]){0, 2000, 8400}, 3);
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_PLAYING, 0, 0, QUEEN, 0, 248000);
    CsDisplayPage q = {CS_NOUN_BT_TRACK, 0, 0, CS_DPAGE_ACTIVE, ""};
    control_surfaces_apply_display_page(1, &q);
    track("Don't Stop Me Now", "Queen", "Jazz", 0, 209000);
    frames("== a new track pops the 93 page over the BT Playing page (2 s hold)", (const uint32_t[]){50, 300, 2500}, 3);
    signal_samples();
}

// ---- Checks -------------------------------------------------------------------------------------------------

static int g_fail, g_checks;
static void check(bool ok, const char *fmt, ...) {
    g_checks++;
    if (ok) return;
    va_list ap;
    va_start(ap, fmt);
    printf("FAIL: ");
    vprintf(fmt, ap);
    printf("\n");
    va_end(ap);
    g_fail++;
}

// Whenever no row is pending, the glass equals the driver's lines; over a long run no row stays pending for
// long and both rows of a two-line page change together.
static void check_run(uint8_t model, uint8_t noun, uint8_t pflags, const char *t, const char *a, const char *al) {
    setup(model, noun, pflags, 0);
    track(t, a, al, 0, 600000);
    const DispModelDesc *m = &s_models[model];
    char last[8][24] = {{0}};
    uint32_t settled = 0, changes = 0, both = 0, run = 0, worst_run = 0;
    for (uint32_t ms = 0; ms < 120000; ms++) {
        tick();
        if (s_dirty || s_row_cur != 0xFF) {
            run++;
            continue;
        }
        if (run > worst_run) worst_run = run;
        run = 0;
        settled++;
        char row[24], inv[24];
        int changed = 0;
        for (uint8_t r = 0; r < m->rows; r++) {
            panel_row(r, row, inv);
            if (strcmp(row, last[r])) changed |= 1 << r, strcpy(last[r], row);
        }
        bool lab = changed & (1 << m->label_row), val = changed & (1 << m->value_row);
        if (lab || val) {
            changes++;
            both += lab && val;
        }
        // The glass shows the driver's lines.
        if (!m->graphic) {
            panel_row(m->label_row, row, inv);
            check(!strncmp(row, s_label_out, m->cols) || (int)strlen(s_label_out) < m->cols,
                  "model %u noun %u at %u ms: label row \"%s\" vs \"%s\"", model, noun, ms, row, s_label_out);
        }
    }
    check(settled > 100000, "model %u noun %u: the rows settle (%u of 120000 ms idle)", model, noun, settled);
    check(changes > 100, "model %u noun %u: the text moves (%u changes)", model, noun, changes);
    if (noun == CS_NOUN_BT_TRACK) check(both > changes / 3, "model %u: both rows step together (%u of %u)", model, both, changes);
    check(worst_run < 50, "model %u noun %u: the longest busy stretch is %u ms", model, noun, worst_run);
    printf("  model %u noun %u flags 0x%02x: %u visible changes, %u with both rows; rows pending %u of 120000 ms, "
           "at most %u ms in a row (the FIFO drains at once: no bus timing)\n", model, noun, pflags, changes, both,
           120000 - settled, worst_run);
}

// Times the value row of a 16x2 title page changes on the glass over one round; returns the count.
static int step_times(uint32_t *at, int cap, uint32_t until) {
    char last[24] = "", row[24], inv[24];
    int n = 0;
    panel_row(s_models[CS_DISP_MODEL_LCD1602].value_row, last, inv);
    while (g_t < until && n < cap) {
        tick();
        if (s_dirty || s_row_cur != 0xFF) continue;
        panel_row(s_models[CS_DISP_MODEL_LCD1602].value_row, row, inv);
        if (strcmp(row, last)) strcpy(last, row), at[n++] = g_t;
    }
    return n;
}

// The step set in the config is the interval seen on the glass: the start held 2 s, then a column each step.
static void step_run(uint8_t scroll, uint32_t want) {
    g_scroll = scroll;
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TITLE, 0, 0, "Under Pressure (Remastered)", "Queen", "", 0, 200000);
    uint8_t span = s_txt_span;
    uint32_t at[64];
    int n = step_times(at, 64, CS_TEXT_HOLD_MS + (span - 1u) * want + CS_TEXT_END_MS + 10);
    bool ok = n == span + 1 && at[0] >= CS_TEXT_HOLD_MS && at[0] <= CS_TEXT_HOLD_MS + 2;
    for (int i = 1; ok && i < span; i++) ok = at[i] - at[i - 1] == want;
    ok = ok && n == span + 1 && at[n - 1] - at[n - 2] == CS_TEXT_END_MS;
    check(ok, "scroll byte %u: %d changes over %u columns, first at %u ms, then %u ms apart, %u ms to jump back", scroll,
          n, span, n ? at[0] : 0, n > 1 ? at[1] - at[0] : 0, n > 1 ? at[n - 1] - at[n - 2] : 0);
    printf("  scroll byte %3u: %u columns stepped %u ms apart on the glass, first at %u ms\n", scroll, span,
           n > 1 ? at[1] - at[0] : 0, n ? at[0] : 0);
    g_scroll = 0;
}

// Nouns that only fire a command are never pages; a trigger noun with a readable state stays one.
static void trigger_checks(void) {
    static const uint8_t refused[] = {CS_NOUN_DAC_MUTE_TEST, CS_NOUN_PRESET_RELOAD, CS_NOUN_PRESET_SAVE, CS_NOUN_BT_PLAY,
                                      CS_NOUN_BT_PAUSE, CS_NOUN_BT_STOP, CS_NOUN_BT_NEXT, CS_NOUN_BT_PREV,
                                      CS_NOUN_BT_PLAY_PAUSE};
    for (unsigned i = 0; i < sizeof refused; i++) {
        CsDisplayPage p = {refused[i], 0, 0, CS_DPAGE_ACTIVE, ""};
        check(cs_noun_table[refused[i]].actions == CS_ACT_BIT(CS_ACT_TRIGGER) &&
                  control_surfaces_apply_display_page(1, &p) == CS_STATUS_INVALID_PAGE,
              "trigger-only noun %u refused as a page", refused[i]);
    }
    int only = 0;
    for (uint8_t n = 0; n < CS_NOUN_COUNT; n++) only += cs_noun_table[n].actions == CS_ACT_BIT(CS_ACT_TRIGGER);
    check(only == (int)sizeof refused, "%d trigger-only nouns in the table, %u listed", only, (unsigned)sizeof refused);
    CsDisplayPage clip = {CS_NOUN_CLIP, 0, 0, CS_DPAGE_ACTIVE, ""};
    check(control_surfaces_apply_display_page(1, &clip) == 0, "CLIP (trigger and a state) taken as a page");

    // CYCLE_ALL never lands on a trigger-only noun.
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TITLE, 0, 0);
    CsDisplayCfg c = s_disp.cfg;
    c.mode = CS_DMODE_CYCLE_ALL, c.dwell = 10;
    check(control_surfaces_apply_display_cfg(&c) == 0, "CYCLE_ALL taken");
    bool seen_trig = false, seen_clip = false;
    for (uint32_t ms = 0; ms < (uint32_t)CS_NOUN_COUNT * 1000u + 2000u; ms++) {
        tick();
        seen_trig |= disp_trigger_only(&cs_noun_table[s_cycle_noun]);
        seen_clip |= s_cycle_noun == CS_NOUN_CLIP;
    }
    check(!seen_trig && seen_clip, "CYCLE_ALL skips trigger-only nouns (CLIP %s)", seen_clip ? "shown" : "missing");

    // A stored trigger page is dropped alone at load; the rest of the config survives and a dropped home
    // page falls back to the first page left.
    memset(&g_stored, 0, sizeof g_stored);
    g_stored.version = CS_DISPLAY_CONFIG_VERSION;
    g_stored.cfg = (CsDisplayCfg){CS_DMODE_FIXED, 1, 30, 20, 77, 0, 100, 60, 0};
    g_stored.pages[0] = (CsDisplayPage){CS_NOUN_PRESET_SAVE, 0, 0, CS_DPAGE_ACTIVE, ""};
    g_stored.pages[1] = (CsDisplayPage){CS_NOUN_BT_NEXT, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_LARGE, ""};
    g_stored.pages[2] = (CsDisplayPage){CS_NOUN_CLIP, 0, 0, CS_DPAGE_ACTIVE, ""};
    g_stored.pages[3] = (CsDisplayPage){CS_NOUN_BT_TITLE, 0, 0, CS_DPAGE_ACTIVE, ""};
    cs_display_detach();
    cs_display_reset();
    cs_display_load_stored();
    check(cs_display_page_mask() == 0x000C && !memcmp(&s_disp.pages[2], &g_stored.pages[2], sizeof(CsDisplayPage)) &&
              !memcmp(&s_disp.pages[3], &g_stored.pages[3], sizeof(CsDisplayPage)),
          "stored trigger pages dropped, the others kept (mask 0x%04x)", cs_display_page_mask());
    CsDisplayCfg want = g_stored.cfg;
    want.home_page = 2;
    check(!memcmp(&s_disp.cfg, &want, sizeof want), "the stored config survives, home page moved to the first left");
    check(s_cur_page == 2, "a dropped home page falls back to the first page left (page %u)", s_cur_page);
    CsBinding b;
    memset(&b, 0, sizeof b);
    b.index = CS_DISP_MODEL_LCD1602, b.gpio[0] = 4, b.gpio[1] = 5;
    cs_display_attach(&b);
    g_t = 0;
    while (s_state != DSTATE_LIVE && g_t < 5000) tick();
    run_to(g_t + 300);
    CsDisplayPage cur;
    check(cs_display_resolve_current(&cur) && cur.noun == CS_NOUN_CLIP && cs_display_current_page() == 2,
          "the display shows the fallback page after attach (page %u)", cs_display_current_page());
    g_stored.cfg.home_page = 3;
    cs_display_load_stored();
    check(s_cur_page == 3 && s_disp.cfg.home_page == 3, "a surviving home page is kept (page %u)", s_cur_page);
    // Every stored page dropped: home goes to 0, where attach seeds the default pages.
    memset(g_stored.pages, 0, sizeof g_stored.pages);
    g_stored.pages[5] = (CsDisplayPage){CS_NOUN_PRESET_RELOAD, 0, 0, CS_DPAGE_ACTIVE, ""};
    g_stored.cfg.home_page = 5;
    cs_display_detach();
    cs_display_load_stored();
    check(cs_display_page_mask() == 0 && s_disp.cfg.home_page == 0, "the only page dropped: home 0");
    memset(&g_stored, 0, sizeof g_stored);
}

static void step_checks(void) {
    step_run(0, CS_TEXT_STEP_MS);
    step_run(CS_DCFG_SCROLL_MIN, 100);
    step_run(60, 600);
    step_run(CS_DCFG_SCROLL_MAX, 2500);
    // Out of range or a dirty reserved byte is refused and leaves the config as it was.
    CsDisplayCfg c = s_disp.cfg;
    uint8_t was = c.scroll_step;
    static const uint8_t bad[] = {1, 9, 251, 255};
    for (unsigned i = 0; i < sizeof bad; i++) {
        c.scroll_step = bad[i];
        check(control_surfaces_apply_display_cfg(&c) == CS_STATUS_INVALID_VALUE && s_disp.cfg.scroll_step == was,
              "scroll byte %u refused", bad[i]);
    }
    c.scroll_step = 60, c.reserved = 1;
    check(control_surfaces_apply_display_cfg(&c) == CS_STATUS_INVALID_VALUE && s_disp.cfg.scroll_step == was,
          "reserved byte 11 still refused");
    c.reserved = 0;
    check(control_surfaces_apply_display_cfg(&c) == 0 && s_disp.cfg.scroll_step == 60, "scroll byte 60 taken");
    // A change mid-scroll restarts the line from its start on the new timeline.
    g_scroll = 0;
    page(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TITLE, 0, 0, "Under Pressure (Remastered)", "Queen", "", 0, 200000);
    run_to(CS_TEXT_HOLD_MS + 4 * CS_TEXT_STEP_MS + 10);
    uint32_t t0 = g_t, at[4];
    c = s_disp.cfg;
    c.scroll_step = CS_DCFG_SCROLL_MAX;
    control_surfaces_apply_display_cfg(&c);
    int n = step_times(at, 4, t0 + CS_TEXT_HOLD_MS + 2500 + 10);
    check(n == 3 && at[0] - t0 <= 40 && s_txt_off[1] == 2 && at[1] - t0 >= CS_TEXT_HOLD_MS &&
              at[1] - t0 <= CS_TEXT_HOLD_MS + 40 && at[2] - at[1] == 2500,
          "a step change mid-scroll: back to the start, held 2 s, then 2.5 s steps (%d changes, first %u ms after)", n,
          n ? at[0] - t0 : 0);
    // A stored blob with a byte out of range loads as the default; one in range loads as stored.
    g_stored.cfg.scroll_step = 7;
    cs_display_load_stored();
    check(s_disp.cfg.scroll_step == 0, "stored scroll byte 7 loads as 0");
    g_stored.cfg.scroll_step = 120;
    cs_display_load_stored();
    check(s_disp.cfg.scroll_step == 120, "stored scroll byte 120 loads as stored");
    memset(&g_stored, 0, sizeof g_stored);
}

static bool row_is(uint8_t r, const char *want) {
    char row[24], inv[24];
    panel_row(r, row, inv);
    size_t n = strlen(want);
    for (size_t i = n; row[i]; i++) if (row[i] != ' ') return false;
    return !strncmp(row, want, n);
}

static void wifi_checks(void) {
    g_wifi[0] = "HomeNet", g_wifi[1] = "-58 dBm ch 6", g_wifi[2] = "192.168.1.20";
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_WIFI_STATUS, 0, 0);
    run_to(300);
    check(row_is(0, "HomeNet") && row_is(1, "-58 dBm ch 6"), "94: the network name over its state");
    g_wifi[1] = "Joining", g_wifi_seq++;
    run_to(600);
    check(row_is(1, "Joining"), "94: a state change reaches the glass");
    g_wifi[0] = "";
    g_wifi_seq++;
    run_to(900);
    check(row_is(0, "Wi-Fi"), "94: no network stored keeps the noun label");
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_WIFI_IP, 0, 0);
    run_to(300);
    check(row_is(0, "IP Address") && row_is(1, "192.168.1.20"), "95: the label over the address");
    g_rssi = -100.0f;
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_WIFI_RSSI, 0, 0);
    run_to(300);
    check(row_is(1, "ooooo --"), "96: the not-joined floor reads --, five outlined blocks");
    g_rssi = -61.4f;
    run_to(600);
    check(row_is(1, "###oo -61 dBm"), "96: a reading shows whole dBm beside its blocks");
    CsDisplayPage p = {CS_NOUN_WIFI_RSSI, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_BAR, ""};
    check(control_surfaces_apply_display_page(1, &p) == 0, "96 with a bar: taken");
    p.noun = CS_NOUN_WIFI_STATUS;
    check(control_surfaces_apply_display_page(1, &p) == CS_STATUS_INVALID_PAGE, "94 with a bar: refused");
    // A name too long for the row scrolls; signal-only changes leave the seq, and so the scroll, alone.
    g_wifi[0] = "A very long network name for scroll", g_wifi[1] = "-58 dBm ch 6";
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_WIFI_STATUS, 0, 0);
    run_to(CS_TEXT_HOLD_MS + 5u * CS_TEXT_STEP_MS);
    uint8_t off = s_txt_off[0];
    g_wifi[1] = "-60 dBm ch 6";
    run_to(CS_TEXT_HOLD_MS + 5u * CS_TEXT_STEP_MS + 600u);
    check(off > 0 && s_txt_off[0] > off, "94: the long name scrolls on through a signal change (%u then %u)", off,
          s_txt_off[0]);
}

static void stream_checks(void) {
    g_stream = "SBC 328k 44.1k";
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_STREAM, 0, 0);
    run_to(300);
    check(row_is(0, "Bluetooth") && row_is(1, "SBC 328k 44.1k"), "101: the noun label over the stream summary");
    g_stream = "Connected", g_stream_seq++;
    run_to(600);
    check(row_is(1, "Connected"), "101: a state change reaches the glass");
    g_stream = "ALAC 912k 44.1k";
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_AIRPLAY_STREAM, 0, 0);
    run_to(300);
    check(row_is(0, "AirPlay") && row_is(1, "ALAC 912k 44.1k"), "105: the noun label over the stream summary");
    g_stream = "ALAC 905k 44.1k";
    run_to(600);
    check(row_is(1, "ALAC 905k 44.1k"), "105: a new bitrate reaches the glass without a seq change");
    CsDisplayPage p = {CS_NOUN_BT_STREAM, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_BAR, ""};
    check(control_surfaces_apply_display_page(1, &p) == CS_STATUS_INVALID_PAGE, "101 with a bar: refused");
    g_bt_signal = -100.0f;
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_SIGNAL, 0, 0);
    run_to(300);
    check(row_is(0, "BT Signal") && row_is(1, "ooooo --"), "103: no reading reads --");
    g_bt_signal = -58.0f;
    run_to(600);
    check(row_is(1, "####o -58 dBm"), "103: a reading in dBm");
    g_bt_signal = -99.0f;
    run_to(900);
    check(row_is(1, "#oooo -99 dBm"), "103: a reading held just above the floor is still a reading");
    p = (CsDisplayPage){CS_NOUN_BT_SIGNAL, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_BAR, ""};
    check(control_surfaces_apply_display_page(1, &p) == 0, "103 with a bar: taken");
    g_kbps = 0.0f;
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_BITRATE, 0, 0);
    run_to(300);
    check(row_is(0, "BT Bitrate") && row_is(1, "--"), "102: not streaming reads --");
    g_kbps = 328.003f;
    run_to(600);
    check(row_is(1, "328 kbps"), "102: whole kbit/s");
    g_kbps = 0.0f;
}

// The signal meter as it should read on a w-column line: the group (blocks '#'/'o', a space, the number in a
// field-wide slot) placed per align, the markers one blank clear of it as for any laid-out value.
static const char *meter_want(uint8_t w, uint8_t align, int lit, const char *num, uint8_t field, char marker) {
    static char out[24];
    uint8_t g = (uint8_t)(6 + field), off = align == CS_DALIGN_CENTRE ? (uint8_t)((w - g) / 2)
                                             : align == CS_DALIGN_RIGHT ? (uint8_t)(w - g) : 0;
    memset(out, ' ', w);
    for (int i = 0; i < 5; i++) out[off + i] = i < lit ? '#' : 'o';
    memcpy(out + off + 6, num, strlen(num));
    if (marker && align != CS_DALIGN_RIGHT) out[off + g + 1] = marker;
    if (marker && align != CS_DALIGN_LEFT) out[off - 2] = marker;
    out[w] = 0;
    return out;
}

static float *sig_var(uint8_t noun) { return noun == CS_NOUN_WIFI_RSSI ? &g_rssi : &g_bt_signal; }

// Row r of the panel equals want, trailing blanks included.
static bool row_eq(uint8_t r, const char *want) {
    char row[24], inv[24];
    panel_row(r, row, inv);
    return !strcmp(row, want);
}

static void signal_checks(void) {
    static const uint8_t nouns[] = {CS_NOUN_WIFI_RSSI, CS_NOUN_BT_SIGNAL};
    static const struct { float dbm; int lit; const char *num; } edges[] = {
        {-20, 5, "-20 dBm"}, {-50, 5, "-50 dBm"}, {-51, 4, "-51 dBm"}, {-58, 4, "-58 dBm"}, {-59, 3, "-59 dBm"},
        {-66, 3, "-66 dBm"}, {-67, 2, "-67 dBm"}, {-75, 2, "-75 dBm"}, {-76, 1, "-76 dBm"}, {-99, 1, "-99 dBm"},
        {-100, 0, "--"}, {-50.4f, 5, "-50 dBm"}, {-50.6f, 4, "-51 dBm"}, {-58.6f, 3, "-59 dBm"},
    };
    for (unsigned k = 0; k < 2; k++) {
        uint8_t noun = nouns[k];
        float *v = sig_var(noun);
        *v = -100.0f;
        setup(CS_DISP_MODEL_LCD1602, noun, 0, 0);
        for (unsigned i = 0; i < sizeof edges / sizeof edges[0]; i++) {
            *v = edges[i].dbm;
            run_to(g_t + 300);
            const char *want = meter_want(16, CS_DALIGN_LEFT, edges[i].lit, edges[i].num, 7, 0);
            check(row_eq(1, want), "noun %u at %.1f dBm: \"%s\" wanted", noun, (double)edges[i].dbm, want);
        }
    }
    check(!strcmp(meter_want(16, CS_DALIGN_CENTRE, 4, "-54 dBm", 7, 0), " ####o -54 dBm  "), "the centred 16x2 line");

    // Every alignment on 16, 20 and 21 columns; with no reading the blocks keep their columns and "--" follows
    // the space.
    static const struct { uint8_t model, w, row; } wid[] = {
        {CS_DISP_MODEL_LCD1602, 16, 1}, {CS_DISP_MODEL_CHAR_OLED_16X2, 16, 1}, {CS_DISP_MODEL_LCD2004, 20, 2},
        {CS_DISP_MODEL_CHAR_OLED_20X2, 20, 1}, {CS_DISP_MODEL_CHAR_OLED_20X4, 20, 2},
        {CS_DISP_MODEL_SSD1306_128X64, 21, 3}, {CS_DISP_MODEL_SSD1306_128X32, 21, 2},
        {CS_DISP_MODEL_SH1106_128X64, 21, 3},
    };
    for (unsigned i = 0; i < sizeof wid / sizeof wid[0]; i++) {
        for (uint8_t a = CS_DALIGN_LEFT; a <= CS_DALIGN_RIGHT; a++) {
            g_bt_signal = -58.0f;
            setup(wid[i].model, CS_NOUN_BT_SIGNAL, 0, (uint8_t)(a << CS_DCFG_VALUE_ALIGN_SHIFT));
            run_to(300);
            const char *want = meter_want(wid[i].w, a, 4, "-58 dBm", 7, 0);
            check(row_eq(wid[i].row, want), "model %u align %u: \"%s\" wanted", wid[i].model, a, want);
            char with[24], without[24], inv[24];
            panel_row(wid[i].row, with, inv);
            g_bt_signal = -100.0f;
            run_to(600);
            want = meter_want(wid[i].w, a, 0, "--", 7, 0);
            check(row_eq(wid[i].row, want), "model %u align %u, no reading: \"%s\" wanted", wid[i].model, a, want);
            panel_row(wid[i].row, without, inv);
            bool same = true;
            for (uint8_t c = 0; c < wid[i].w; c++)
                if ((with[c] == '#' || with[c] == 'o') != (without[c] == '#' || without[c] == 'o')) same = false;
            check(same && strchr(without, '-') && strchr(with, '-') && strchr(without, '-') - without == strchr(with, '-') - with, "model %u align %u: blocks and number start "
                  "where they were with a reading", wid[i].model, a);
            if (!s_models[wid[i].model].graphic) {
                // The outlined block is CGRAM code 6, uploaded with the bar cells; code 5 stays the solid cell.
                check(!memcmp(&g_cg[DISP_GLYPH_BOX * 8], s_cgram[DISP_GLYPH_BOX - 1], 8) &&
                          !memcmp(&g_cg[DISP_BAR_SUBCOL * 8], s_cgram[DISP_BAR_SUBCOL - 1], 8),
                      "model %u: CGRAM holds the solid cell at 5 and the outlined block at 6", wid[i].model);
            }
        }
    }

    // LARGE: 12 columns, the field tightened, every alignment the same full row.
    for (uint8_t a = CS_DALIGN_LEFT; a <= CS_DALIGN_RIGHT; a++) {
        g_bt_signal = -58.0f;
        setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_BT_SIGNAL, CS_DPAGE_LARGE, (uint8_t)(a << CS_DCFG_VALUE_ALIGN_SHIFT));
        run_to(300);
        check(row_eq(3, "####o -58dBm"), "LARGE align %u: the tightened group fills the row", a);
        g_bt_signal = -100.0f;
        run_to(600);
        check(row_eq(3, "ooooo --    "), "LARGE align %u, no reading", a);
    }

    // Too wide: a number wider than the field drops the blocks and is never truncated.
    g_bt_signal = -99.6f;   // rounds to -100
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_SIGNAL, 0, 0);
    run_to(300);
    check(row_is(1, "-100 dBm"), "a number wider than the field: the number alone");
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_BT_SIGNAL, CS_DPAGE_LARGE, 0);
    run_to(300);
    check(row_is(3, "-100 dBm"), "LARGE, the same: the number alone");

    // Edit armed: the lock where any laid-out value puts it. Centred on 16 columns needs the tightened field;
    // LARGE has no room for the group and the marker, so the number stands alone.
    static const struct { uint8_t model, pflags, align; const char *want; } ed[] = {
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_LEFT, "####o -58 dBm ! "},
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_CENTRE, "! ####o -58dBm !"},
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_RIGHT, " ! ####o -58 dBm"},
        {CS_DISP_MODEL_LCD2004, 0, CS_DALIGN_CENTRE, " ! ####o -58 dBm !  "},
        {CS_DISP_MODEL_SSD1306_128X64, CS_DPAGE_LARGE, CS_DALIGN_LEFT, "-58 dBm !   "},
    };
    for (unsigned i = 0; i < sizeof ed / sizeof ed[0]; i++) {
        g_bt_signal = -58.0f;
        setup(ed[i].model, CS_NOUN_BT_SIGNAL, ed[i].pflags, (uint8_t)(ed[i].align << CS_DCFG_VALUE_ALIGN_SHIFT));
        cs_display_set_edit(true);
        run_to(300);
        check(row_eq(s_models[ed[i].model].value_row, ed[i].want), "edit armed, model %u align %u: \"%s\" wanted",
              ed[i].model, ed[i].align, ed[i].want);
    }

    // A level bar is the meter: the number alone, as before.
    g_bt_signal = -58.0f;
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_SIGNAL, CS_DPAGE_BAR, CS_DALIGN_CENTRE << CS_DCFG_VALUE_ALIGN_SHIFT);
    run_to(300);
    check(row_is(0, "BT Signal -58dBm") && row_is(1, "########2"),
          "16x2 with a bar: the value folds into the label row, no blocks");
    setup(CS_DISP_MODEL_LCD2004, CS_NOUN_WIFI_RSSI, CS_DPAGE_BAR, 0);
    g_rssi = -58.0f;
    run_to(300);
    check(row_is(2, "-58 dBm") && row_is(3, "##########3"), "20x4 with a bar: the number alone over the bar");
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_BT_SIGNAL, CS_DPAGE_BAR, 0);
    run_to(300);
    check(row_is(3, "-58 dBm") && s_bar_px == 67, "128x64 with a bar: the number alone in the inverted run (%u px)",
          s_bar_px);

    // Only a change of the number or the blocks redraws.
    g_rssi = -58.0f;
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_WIFI_RSSI, 0, 0);
    run_to(300);
    uint32_t w0 = g_words;
    run_to(3000);
    check(g_words == w0, "a steady reading sends nothing (%u words)", g_words - w0);
    g_rssi = -57.0f;
    run_to(3300);
    check(g_words > w0 && row_is(1, "####o -57 dBm"), "a new number redraws");
    g_rssi = -100.0f, g_bt_signal = -100.0f;
}

static void signal_samples(void) {
    static const struct { uint8_t model, pflags, align; bool edit; const char *what; } s[] = {
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_LEFT, false, "16x2 LCD, left"},
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_CENTRE, false, "16x2 LCD, centred"},
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_RIGHT, false, "16x2 LCD, right"},
        {CS_DISP_MODEL_LCD2004, 0, CS_DALIGN_LEFT, false, "20x4 LCD, left"},
        {CS_DISP_MODEL_LCD2004, 0, CS_DALIGN_CENTRE, false, "20x4 LCD, centred"},
        {CS_DISP_MODEL_LCD2004, 0, CS_DALIGN_RIGHT, false, "20x4 LCD, right"},
        {CS_DISP_MODEL_SSD1306_128X64, 0, CS_DALIGN_LEFT, false, "128x64 OLED small font, left"},
        {CS_DISP_MODEL_SSD1306_128X64, 0, CS_DALIGN_CENTRE, false, "128x64 OLED small font, centred"},
        {CS_DISP_MODEL_SSD1306_128X64, 0, CS_DALIGN_RIGHT, false, "128x64 OLED small font, right"},
        {CS_DISP_MODEL_SSD1306_128X64, CS_DPAGE_LARGE, CS_DALIGN_CENTRE, false, "128x64 OLED, LARGE"},
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_LEFT, true, "16x2 LCD, left, edit armed"},
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_CENTRE, true, "16x2 LCD, centred, edit armed (tightened)"},
        {CS_DISP_MODEL_LCD1602, 0, CS_DALIGN_RIGHT, true, "16x2 LCD, right, edit armed"},
        {CS_DISP_MODEL_SSD1306_128X64, CS_DPAGE_LARGE, CS_DALIGN_LEFT, true, "LARGE, edit armed (number only)"},
        {CS_DISP_MODEL_LCD1602, CS_DPAGE_BAR, CS_DALIGN_CENTRE, false, "16x2 LCD, bar (number only)"},
    };
    for (unsigned i = 0; i < sizeof s / sizeof s[0]; i++) {
        g_bt_signal = -54.0f;
        setup(s[i].model, CS_NOUN_BT_SIGNAL, s[i].pflags, (uint8_t)(s[i].align << CS_DCFG_VALUE_ALIGN_SHIFT));
        if (s[i].edit) cs_display_set_edit(true);
        char what[96];
        snprintf(what, sizeof what, "== 103 BT Signal, %s ('#' filled, 'o' outlined)", s[i].what);
        frames(what, (const uint32_t[]){300}, 1);
        g_bt_signal = -100.0f;
        frames("   no reading", (const uint32_t[]){600}, 1);
    }
}

// Page labels and channel lists, on the glass.
static void label_checks(void) {
    setup(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_BITRATE, 0, 0);
    g_gain[0] = -3.0f, g_gain[1] = -12.5f, g_gain[2] = -20.0f;
    CsDisplayPage p = {CS_NOUN_OUTPUT_GAIN, 0, 0x6, CS_DPAGE_ACTIVE, ""};
    check(control_surfaces_apply_display_page(0, &p) == 0, "two channels: taken");
    run_to(300);
    check(row_is(0, "Out2,3 Gain") && row_is(1, "-12.5 dB"), "no label: channels and function, lowest channel's value");
    memset(p.label, 'x', sizeof p.label);   // no terminator
    strcpy(p.label, "Couch bass");
    p.label[CS_PAGE_LABEL_LEN - 1] = 'x';
    check(control_surfaces_apply_display_page(0, &p) == 0, "a label with bytes past its end: taken");
    const CsDisplayPage *q = control_surfaces_get_display_page(0);
    bool clean = true;
    for (size_t i = strlen("Couch bass"); i < CS_PAGE_LABEL_LEN; i++) clean &= q->label[i] == 0;
    check(clean, "and read back clean");
    run_to(g_t + 300);
    check(row_is(0, "Couch bass") && row_is(1, "-12.5 dB"), "the label replaces the automatic title");
    p.flags |= CS_DPAGE_BAR;
    control_surfaces_apply_display_page(0, &p);
    run_to(g_t + 300);
    check(row_is(0, "Couch ba -12.5dB"), "16x2 with a bar: the label shares the row, cut before the value");
    memset(p.label, 0, sizeof p.label);
    control_surfaces_apply_display_page(0, &p);
    run_to(g_t + 300);
    check(row_is(0, "2ch Gain -12.5dB"), "16x2 with a bar, no label: a count when the list does not fit");
    memset(p.label, 'y', sizeof p.label);
    control_surfaces_apply_display_page(0, &p);
    check(strlen(control_surfaces_get_display_page(0)->label) == CS_PAGE_LABEL_LEN - 1, "an unterminated label ends");

    // Pop-ups match on function, channels and band; the label plays no part.
    cs_display_note_adjust(CS_NOUN_OUTPUT_GAIN, 0x2, 0);
    check(!s_ov_active, "another channel list: no pop-up");
    cs_display_note_adjust(CS_NOUN_OUTPUT_GAIN, 0x6, 0);
    check(s_ov_active && s_ov_item.label[0] == 'y', "the same item pops the labelled page");

    // No channels: refused from a host, kept and idle from flash.
    p = (CsDisplayPage){CS_NOUN_OUTPUT_GAIN, 0, 0, CS_DPAGE_ACTIVE, "Waiting"};
    check(control_surfaces_apply_display_page(1, &p) == CS_STATUS_INVALID_TARGET, "no channels: refused");
    p.targets = 0x6, p.flags = CS_DPAGE_ACTIVE | 0x02;
    check(control_surfaces_apply_display_page(1, &p) == CS_STATUS_INVALID_PAGE, "page flag 0x02: refused");
    p = (CsDisplayPage){.label = "x"};
    check(control_surfaces_apply_display_page(1, &p) == CS_STATUS_INVALID_PAGE, "an empty page must be all zero");
    memset(&g_stored, 0, sizeof g_stored);
    g_stored.version = CS_DISPLAY_CONFIG_VERSION;
    g_stored.pages[0] = (CsDisplayPage){CS_NOUN_OUTPUT_GAIN, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_BAR, "Waiting"};
    cs_display_load_stored();
    s_render_now = true;
    s_ov_active = false;
    run_to(g_t + 300);
    check(row_is(0, "Waiting") && row_is(1, "--"), "a stored page with no channels shows -- under its label");
    memset(&g_stored, 0, sizeof g_stored);
}

// ---- Dim and off (CS.DISPLAY_POWER) ----

// What the glass shows, from the registers the panel was sent; -1 for a mixture.
static int glass(void) {
    if (!g_lit) return DPANEL_OFF;
    if (g_contrast == 0x01 && g_precharge == 0x11 && g_vcomh == 0x20) return DPANEL_DIM;
    return g_contrast == (s_disp.cfg.brightness ? s_disp.cfg.brightness : 0x7F) && g_precharge == 0xF1 &&
           g_vcomh == 0x40 ? DPANEL_ON : -1;
}

static uint8_t status_flags(void) {
    CsDisplayStatus st;
    control_surfaces_get_display_status(&st);
    return st.flags & 0x0Cu;
}

static uint8_t set_power(uint8_t dim, uint8_t off, uint8_t flags) {
    CsDisplayPower p = {dim, off, flags, 0};
    return control_surfaces_apply_display_power(&p);
}

// A panel showing one output gain in silence, with the host awake; g_t is 0 at the SET.
static void power_setup(uint8_t model, uint8_t dim, uint8_t off, uint8_t flags) {
    g_level = -60.0f, g_suspended = false, active_input_source = INPUT_SOURCE_USB;
    g_gain[0] = -10.0f;
    s_ms = 0;   // renders and polls fall in the same milliseconds every time
    setup(model, CS_NOUN_BT_BITRATE, 0, 0);
    CsDisplayPage p = {CS_NOUN_OUTPUT_GAIN, 0, 0x1, CS_DPAGE_ACTIVE, ""};
    control_surfaces_apply_display_page(0, &p);
    check(set_power(dim, off, flags) == 0, "power %u %u %u taken", dim, off, flags);
    g_t = 0;
}

static void run_for(uint32_t ms) { run_to(g_t + ms); }

static void expect(int want, const char *what) {
    static const uint8_t bits[] = {0, 4, 8};
    check(glass() == want && status_flags() == bits[want], "%s: panel state %d, status 0x%02x, want state %d", what, glass(),
          status_flags(), want);
}

// Runs for ms and tells whether the panel stayed in one state throughout.
static bool stays(int want, uint32_t ms) {
    bool ok = glass() == want;
    for (uint32_t end = g_t + ms; g_t < end;) tick(), ok &= glass() == want;
    return ok;
}

static const uint8_t k_oled = CS_DISP_MODEL_SSD1306_128X64;

static void power_default_checks(void) {
    // All zero: nothing but rows goes out, however long the silence and the host's sleep.
    power_setup(k_oled, 0, 0, 0);
    uint32_t cmds = g_power_cmds;
    g_suspended = true;
    run_for(40u * 60000u);
    check(g_power_cmds == cmds && glass() == DPANEL_ON && !status_flags(), "all zero: %u power commands", g_power_cmds - cmds);
    // A setting adds no traffic before it acts: the same words in the same milliseconds.
    uint32_t hash[2];
    for (int i = 0; i < 2; i++) {
        power_setup(k_oled, i ? 2 : 0, 0, i ? CS_DPWR_DIM_PLAYING : 0);
        g_hash = 0;
        for (int k = 0; k < 19; k++) g_gain[0] -= 1.0f, run_for(500);
        cs_display_note_adjust(CS_NOUN_OUTPUT_GAIN, 0x1, 0);
        run_for(5000);
        hash[i] = g_hash;
    }
    check(hash[0] == hash[1], "a setting that has not acted yet leaves the I2C stream as it was");
}

static void power_time_checks(void) {
    power_setup(k_oled, 3, 2, 0);
    check(stays(DPANEL_ON, 29990), "bright until 30 s");
    run_for(20);
    expect(DPANEL_DIM, "dim after 30 s");
    check(stays(DPANEL_DIM, 89970), "dim until 2 min");
    run_for(20);
    expect(DPANEL_OFF, "off after 2 min");
    // The dark panel keeps taking rows, and a control wakes it on the pop-up.
    g_gain[0] = -11.5f;
    s_poll_cache[0] = -11.5f;   // not a host change
    check(stays(DPANEL_OFF, 300) && row_is(3, "-11.5 dB"), "off, with the memory kept current");
    cs_display_note_adjust(CS_NOUN_OUTPUT_GAIN, 0x1, 0);
    run_for(3);
    expect(DPANEL_ON, "a control wakes it at once");
    check(s_ov_active, "and pops its page");
    check(stays(DPANEL_ON, 29980), "bright for another 30 s");
    run_for(30);
    expect(DPANEL_DIM, "then dim again");
    // The rest of what counts as use.
    cs_display_note_use();
    run_for(3);
    expect(DPANEL_ON, "a control at its end stop wakes it");
    run_for(30000);
    cs_display_select_page(0);
    run_for(3);
    expect(DPANEL_ON, "page selection wakes it");
    run_for(30000);
    cs_display_note_remote(CS_NOUN_OUTPUT_GAIN, 0x2, 0);   // no page for it
    run_for(3);
    expect(DPANEL_ON, "a phone's change wakes it");
    run_for(30000);
    set_power(3, 2, 0);
    run_for(3);
    expect(DPANEL_ON, "a changed setting wakes it");
    // A host's change of a page's item, with pop-ups on and off.
    for (int hold = 20; hold >= 0; hold -= 20) {
        CsDisplayCfg c = s_disp.cfg;
        c.overlay_hold = (uint16_t)hold, c.brightness = 0xC0;
        control_surfaces_apply_display_cfg(&c);
        run_for(30000);
        expect(DPANEL_DIM, "idle again");
        g_gain[0] -= 1.0f;
        run_for(DISP_POLL_DECIM + 50);
        expect(DPANEL_ON, hold ? "a host's change wakes it" : "a host's change wakes it with pop-ups off");
        check(g_contrast == 0xC0, "at the configured brightness");
    }
    // Off without a dim stage, and a dim stage longer than off.
    power_setup(k_oled, 0, 1, 0);
    check(stays(DPANEL_ON, 59990), "no dim stage: bright until 1 min");
    run_for(20);
    expect(DPANEL_OFF, "then off");
    power_setup(k_oled, 255, 1, 0);
    run_for(60010);
    expect(DPANEL_OFF, "off comes first when it is shorter");
    set_power(0, 0, 0);
    run_for(3);
    expect(DPANEL_ON, "all zero brings a dark panel back");
}

static void power_audio_checks(void) {
    power_setup(k_oled, 1, 1, 0);
    g_level = -59.5f;
    run_for(200);
    check(stays(DPANEL_ON, 300000), "audio just above the floor holds it bright");
    g_level = -60.0f;
    run_for(10200);
    expect(DPANEL_DIM, "dim 10 s after the audio ends");
    run_for(50000);
    expect(DPANEL_OFF, "off 1 min after the audio ends");
    g_level = -20.0f;
    run_for(DISP_POLL_DECIM + 3);
    expect(DPANEL_ON, "audio wakes it");
    // DIM_PLAYING: dim while it plays, never off, and a track gap is no new start.
    power_setup(k_oled, 2, 1, CS_DPWR_DIM_PLAYING);
    g_level = -20.0f;
    run_for(DISP_POLL_DECIM);   // the first audio
    check(stays(DPANEL_ON, 19800), "DIM_PLAYING: bright for 20 s from the start");
    run_for(300);
    check(stays(DPANEL_DIM, 600000), "then dim, and not off, for 10 min of music");
    g_level = -60.0f;
    check(stays(DPANEL_DIM, 9000), "a 9 s gap");
    g_level = -20.0f;
    check(stays(DPANEL_DIM, 60000), "does not wake it");
    CsDisplayPage p = {CS_NOUN_BT_TITLE, 0, 0, CS_DPAGE_ACTIVE, ""};
    control_surfaces_apply_display_page(1, &p);
    track("Next song", "Band", "Album", 0, 200000);
    check(stays(DPANEL_DIM, 1000) && s_ov_active, "nor does a new track title, which still pops");
    g_level = -60.0f;
    check(stays(DPANEL_DIM, 11000), "an 11 s silence");
    g_level = -20.0f;
    run_for(DISP_POLL_DECIM + 3);
    expect(DPANEL_ON, "ends in a new start, which wakes it");
    track("", "", "", CS_TEXT_UNKNOWN, CS_TEXT_UNKNOWN);
}

static void power_host_checks(void) {
    // Alone, without either time.
    power_setup(k_oled, 0, 0, CS_DPWR_HOST_SLEEP);
    check(stays(DPANEL_ON, 120000), "HOST_SLEEP: bright while the host is awake");
    g_suspended = true;
    check(stays(DPANEL_ON, 4990), "bright for 5 s of the host's sleep");
    run_for(20);
    expect(DPANEL_OFF, "then off");
    cs_display_note_use();
    run_for(3);
    expect(DPANEL_ON, "a control wakes it");
    run_for(5000);
    expect(DPANEL_OFF, "for 5 s");
    g_suspended = false;
    run_for(3);
    expect(DPANEL_ON, "the host's return wakes it");
    // Another input plays on without the host; switching to it wakes the panel.
    g_suspended = true;
    run_for(6000);
    expect(DPANEL_OFF, "off again");
    active_input_source = INPUT_SOURCE_SPDIF;
    run_for(3);
    expect(DPANEL_ON, "another input does not need the host");
    check(stays(DPANEL_ON, 60000), "and stays bright");
    // The wake restarts the other times.
    power_setup(k_oled, 1, 1, CS_DPWR_HOST_SLEEP);
    g_suspended = true;
    run_for(3600000);
    g_suspended = false;
    run_for(3);
    check(stays(DPANEL_ON, 9900), "after an hour's sleep: bright for the dim time");
    // Without the flag the host's sleep is nothing.
    power_setup(k_oled, 0, 0, 0);
    g_suspended = true;
    check(stays(DPANEL_ON, 60000), "no HOST_SLEEP: the host's sleep is ignored");
}

static void power_edit_checks(void) {
    power_setup(k_oled, 1, 1, CS_DPWR_DIM_PLAYING | CS_DPWR_HOST_SLEEP);
    CsDisplayCfg c = s_disp.cfg;
    c.edit_timeout = 0;
    control_surfaces_apply_display_cfg(&c);
    run_for(10100);
    expect(DPANEL_DIM, "dim before the edit");
    cs_display_set_edit(true);
    run_for(3);
    g_suspended = true;
    check(stays(DPANEL_ON, 200000), "an armed edit keeps it bright, the host asleep included");
    g_suspended = false;
    cs_display_set_edit(false);
    check(stays(DPANEL_ON, 9900), "bright for the dim time after it");
    run_for(200);
    expect(DPANEL_DIM, "then dim");
}

// A NAK: the driver drops the ring, waits out its retry and runs the init script again.
static void bus_fault(void) {
    g_hw.tx_abrt_source = 1;
    tick();
    g_hw.tx_abrt_source = 0;
    g_ox_state = 0;
    check(s_state == DSTATE_ERROR, "the NAK is a fault");
}

static void power_fault_checks(void) {
    power_setup(k_oled, 1, 1, 0);
    run_for(60100);
    bus_fault();
    memset(g_fb, 0, sizeof g_fb);
    check(stays(DPANEL_OFF, 3000) && s_state == DSTATE_LIVE, "a fault while off: re-initialised without lighting up");
    expect(DPANEL_OFF, "still off");
    cs_display_note_adjust(CS_NOUN_OUTPUT_GAIN, 0x1, 0);
    run_for(3);
    expect(DPANEL_ON, "a control wakes it");
    run_for(50);
    check(row_is(3, "-10.0 dB"), "with the page on it");
    run_for(10100);
    bus_fault();
    run_for(3000);
    expect(DPANEL_DIM, "a fault while dim: dim again");
    // A control used while the bus is down is not lost.
    run_for(50000);
    bus_fault();
    cs_display_note_adjust(CS_NOUN_OUTPUT_GAIN, 0x1, 0);
    run_for(2000);
    expect(DPANEL_ON, "a control used during the fault wakes it");

    // A new attach starts bright, whatever the last panel was told.
    power_setup(k_oled, 1, 1, 0);
    run_for(60100);
    expect(DPANEL_OFF, "off before the re-attach");
    power_setup(CS_DISP_MODEL_SH1106_128X64, 1, 1, 0);
    expect(DPANEL_ON, "another model starts bright");
    run_for(10100);
    expect(DPANEL_DIM, "and dims");
    cs_display_detach();
    check(!status_flags(), "no display: no flags");

    // A character panel stores the setting and ignores it.
    static const uint8_t k_chars[] = {CS_DISP_MODEL_LCD1602, CS_DISP_MODEL_CHAR_OLED_20X4};
    for (unsigned i = 0; i < sizeof k_chars; i++) {
        power_setup(k_chars[i], 1, 1, CS_DPWR_FLAGS_ALL);
        const CsDisplayFlash *f = control_surfaces_display_flash();
        run_for(300);   // the page itself
        uint32_t words = g_words;
        run_for(120000);
        check(g_words == words && !status_flags(), "model %u: no traffic, no flags", k_chars[i]);
        check(f->dim_after == 1 && f->off_after == 1 && f->power_flags == CS_DPWR_FLAGS_ALL, "and the setting kept");
    }
}

static void power_wrap_checks(void) {
    // 49.7 days idle: the ms clock and every elapsed time run out together.
    power_setup(k_oled, 1, 1, CS_DPWR_HOST_SLEEP);
    g_suspended = true;
    run_for(61000);
    s_ms = UINT32_MAX - 1000u;
    s_since_use = s_since_audio = s_host_asleep = UINT32_MAX - 1000u;
    check(stays(DPANEL_OFF, 90000) && s_ms < 100000u, "off across the ms clock's wrap");
    check(s_since_use == UINT32_MAX && s_since_audio == UINT32_MAX && s_host_asleep == UINT32_MAX, "the times saturate");
    cs_display_note_use();
    g_suspended = false;
    run_for(3);
    expect(DPANEL_ON, "and a control still wakes it");
    // Half the range, where a signed deadline would turn over.
    run_for(61000);
    s_ms = 0x80000000u - 500u;
    s_since_use = s_since_audio = 0x80000000u - 500u;
    check(stays(DPANEL_OFF, 2000), "off across half the range");
    // The longest times there are.
    power_setup(k_oled, 255, 255, 0);
    s_since_use = s_since_audio = 255u * 10000u - 100u;
    run_for(50);
    expect(DPANEL_ON, "bright until 42.5 min");
    run_for(100);
    expect(DPANEL_DIM, "dim after 42.5 min");
    s_since_use = s_since_audio = 255u * 60000u - 100u;
    run_for(50);
    expect(DPANEL_DIM, "dim until 255 min");
    run_for(100);
    expect(DPANEL_OFF, "off after 255 min");
}

// Rows and power commands competing for the bus, at the 16 words a tick of a full FIFO and on a slower one:
// nothing tears and waking is prompt.
static void power_bus_checks(void) {
    static const struct { uint8_t rate, limit_ms; } k_bus[] = {{16, 20}, {4, 60}};
    for (unsigned b = 0; b < sizeof k_bus / sizeof k_bus[0]; b++) {
        power_setup(k_oled, 1, 0, 0);
        CsDisplayPage p = {CS_NOUN_OUTPUT_GAIN, 0, 0x1, CS_DPAGE_ACTIVE | CS_DPAGE_LARGE, ""};
        control_surfaces_apply_display_page(0, &p);
        g_rate = k_bus[b].rate;
        uint32_t worst = 0;
        bool whole = true;
        for (uint32_t i = 0; i < 200; i++) {
            s_dirty = 0xFF;       // the whole panel to send
            run_for(i % 37);      // a different point in it each time
            s_since_use = s_since_audio = 10000u;
            uint32_t t0 = g_t;
            while (glass() != DPANEL_DIM && g_t - t0 < 1000) tick();
            uint32_t t1 = g_t;
            cs_display_note_use();
            while (glass() != DPANEL_ON && g_t - t1 < 1000) tick();
            if (t1 - t0 > worst) worst = t1 - t0;
            if (g_t - t1 > worst) worst = g_t - t1;
            run_for(400);
            whole &= row_is(3, "-10.0 dB") && !s_dirty;
        }
        g_rate = 0;
        check(whole, "%u words a tick: a full repaint broken into by dim and wake arrives whole", k_bus[b].rate);
        check(worst <= k_bus[b].limit_ms, "%u words a tick: the slowest change of state took %u ms", k_bus[b].rate, worst);
    }
}

static void power_setting_checks(void) {
    power_setup(k_oled, 3, 5, CS_DPWR_DIM_PLAYING);
    const CsDisplayFlash *f = control_surfaces_display_flash();
    static const CsDisplayPower bad[] = {{1, 1, 0x04, 0}, {1, 1, 0x80, 0}, {1, 1, 0, 1}, {1, 1, 0, 0x80}};
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++)
        check(control_surfaces_apply_display_power(&bad[i]) == CS_STATUS_INVALID_VALUE && f->dim_after == 3 &&
                  f->off_after == 5 && f->power_flags == CS_DPWR_DIM_PLAYING,
              "flags 0x%02x reserved 0x%02x: refused, setting unchanged", bad[i].flags, bad[i].reserved);
    // A host that writes back the config or a page it read leaves the setting alone.
    CsDisplayCfg c = f->cfg;
    CsDisplayPage p = f->pages[0];
    check(control_surfaces_apply_display_cfg(&c) == 0 && control_surfaces_apply_display_page(0, &p) == 0 &&
              f->dim_after == 3 && f->off_after == 5 && f->power_flags == CS_DPWR_DIM_PLAYING,
          "writing the config and a page back keeps it");
    // From flash: kept, unknown flag bits dropped, and an old record reads all zero.
    memset(&g_stored, 0, sizeof g_stored);
    g_stored.version = CS_DISPLAY_CONFIG_VERSION;
    g_stored.dim_after = 200, g_stored.off_after = 255, g_stored.power_flags = 0xFE;
    cs_display_load_stored();
    check(f->dim_after == 200 && f->off_after == 255 && f->power_flags == CS_DPWR_HOST_SLEEP, "a stored setting loads");
    memset(&g_stored, 0, sizeof g_stored);
    g_stored.version = CS_DISPLAY_CONFIG_VERSION;
    cs_display_load_stored();
    check(!f->dim_after && !f->off_after && !f->power_flags, "a record from before caps v31 loads as always on");
    memset(&g_stored, 0, sizeof g_stored);
}

static void power_checks(void) {
    int before = g_checks;
    power_default_checks();
    power_time_checks();
    power_audio_checks();
    power_host_checks();
    power_edit_checks();
    power_fault_checks();
    power_wrap_checks();
    power_bus_checks();
    power_setting_checks();
    printf("  dim and off: %d checks\n", g_checks - before);
}

static void checks(void) {
    const char *t = "Bohemian Rhapsody (Remastered 2011) and a much longer title here", *a = "Queen and the very long band name";
    const char *al = "A Night at the Opera (2011 Remaster) longer";
    check_run(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_TRACK, 0, t, a, al);
    check_run(CS_DISP_MODEL_LCD2004, CS_NOUN_BT_TRACK, 0, t, a, al);
    check_run(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_BT_TRACK, CS_DPAGE_LARGE, t, a, al);
    check_run(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_NOW_PLAYING, CS_DPAGE_BAR, t, a, al);
    check_run(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_BT_NOW_PLAYING, CS_DPAGE_BAR | CS_DPAGE_LARGE, t, a, al);
    // A bar on a text page without one is refused; the now playing page takes it.
    CsDisplayPage p = {CS_NOUN_BT_TRACK, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_BAR, ""};
    check(control_surfaces_apply_display_page(1, &p) == CS_STATUS_INVALID_PAGE, "93 with a bar: refused");
    p.noun = CS_NOUN_BT_TITLE;
    check(control_surfaces_apply_display_page(1, &p) == CS_STATUS_INVALID_PAGE, "87 with a bar: refused");
    p.noun = CS_NOUN_BT_NOW_PLAYING;
    check(control_surfaces_apply_display_page(1, &p) == 0, "92 with a bar: taken");
    // The pop picks 93, then 92, then 87, wherever configured.
    static const struct { uint8_t pages[3]; uint8_t want; } pops[] = {
        {{CS_NOUN_BT_TITLE, CS_NOUN_BT_NOW_PLAYING, CS_NOUN_BT_TRACK}, CS_NOUN_BT_TRACK},
        {{CS_NOUN_BT_TITLE, CS_NOUN_BT_NOW_PLAYING, CS_NOUN_BT_PROGRESS}, CS_NOUN_BT_NOW_PLAYING},
        {{CS_NOUN_BT_TITLE, CS_NOUN_BT_ARTIST, CS_NOUN_BT_PROGRESS}, CS_NOUN_BT_TITLE},
    };
    for (unsigned i = 0; i < sizeof pops / sizeof pops[0]; i++) {
        setup(CS_DISP_MODEL_LCD1602, CS_NOUN_BT_PLAYING, 0, 0);
        for (uint8_t k = 0; k < 3; k++) {
            CsDisplayPage q = {pops[i].pages[k], 0, 0, CS_DPAGE_ACTIVE, ""};
            control_surfaces_apply_display_page((uint8_t)(k + 1), &q);
        }
        static const char *const titles[] = {"Song A", "Song B", "Song C"};
        track(titles[i], "Band", "Album", 0, 200000);
        run_to(300);
        check(s_ov_active && s_ov_item.noun == pops[i].want, "pop %u: overlay %u, want %u", i, s_ov_item.noun, pops[i].want);
        g_seq++;   // same title: no pop
        s_ov_active = false;
        run_to(600);
        check(!s_ov_active, "pop %u: an unchanged title does not pop", i);
    }
    step_checks();
    trigger_checks();
    wifi_checks();
    stream_checks();
    signal_checks();
    label_checks();
    power_checks();
}

int main(int argc, char **argv) {
    if (argc > 1 && !strcmp(argv[1], "--check")) {
        checks();
        printf("cs_display_harness: %d checks, %d failed: %s\n", g_checks, g_fail, g_fail ? "FAIL" : "PASS");
        return g_fail != 0;
    }
    samples();
    return 0;
}
