/*
 * cs_display_harness.c: the real display driver (control_surfaces_display.c, included whole) against an
 * emulated panel. The I2C bytes it sends are decoded into what the glass would show: HD44780 DDRAM behind a
 * PCF8574, or SSD1306 pixels read back into glyphs. Fake Bluetooth now playing text, track times, Wi-Fi state
 * and stream summaries.
 *
 *   cs_display_harness                  sample frames of the now playing pages (16x2, 20x4, 128x64)
 *   cs_display_harness --check          assertions only: panel equals the driver's lines, rows step in phase
 *   cs_display_harness --overview DIR   the overview page in several states, a PBM picture of the glass each
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include "control_surfaces_display.c"
#include "cs_overview.c"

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

// Fake volumes, stream and meters of the overview page.
volatile AudioState audio_state = {.freq = 48000, .vol_mul = 0x8000};
volatile SystemStatusPacket global_status;
volatile uint8_t active_input_source = INPUT_SOURCE_USB;
volatile bool user_mute, loudness_enabled;
volatile float master_volume_db;
static uint8_t g_bits = 24;
static bool g_live = true;
uint8_t usb_audio_stream_bits(void) { return g_bits; }
bool pipeline_input_is_live(void) { return g_live; }

// The firmware's volume, Bluetooth and radio page rows of cs_noun_table and the other trigger nouns (CLIP,
// DAC_MUTE_TEST, PRESET_RELOAD, PRESET_SAVE), cut from control_surfaces_nouns.c by run.sh.
#define CS_CONT_RW  (CS_ACT_BIT(CS_ACT_ADJUST) | CS_ACT_BIT(CS_ACT_INC) | CS_ACT_BIT(CS_ACT_DEC) | CS_CONT_RO)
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

float cs_noun_get(uint8_t noun, uint8_t target, uint8_t index) {
    (void)index;
    if (noun == CS_NOUN_OUTPUT_GAIN) return g_gain[target];
    if (noun == CS_NOUN_USER_VOLUME) return (float)audio_state.volume / 256.0f;
    if (noun == CS_NOUN_MASTER_VOLUME) return master_volume_db < MASTER_VOL_MIN_DB ? MASTER_VOL_MIN_DB : master_volume_db;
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
static void (*g_row_done)(uint8_t row);       // told of each row that has reached a graphic panel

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
    } else if (g_ox_state == 1) {
        cmd = b;
        if ((b & 0xF0) == 0xB0) g_page = b & 7;
        else if (b < 0x10) g_col = (uint8_t)((g_col & 0xF0) | b);
        else if (b < 0x20) g_col = (uint8_t)((g_col & 0x0F) | (b & 0x0F) << 4);
    }
    (void)cmd;
    if ((w & TXW_STOP) && g_ox_state == 3 && g_row_done) g_row_done(g_page);
    if (w & TXW_STOP) g_ox_state = 0;
}

static uint32_t g_words;   // bus words the panel has taken
static void capture(void) {
    if (g_hw.data_cmd != NO_WORD) panel_word(g_hw.data_cmd), g_words++;
    g_hw.data_cmd = NO_WORD;
}
static unsigned g_bus, g_sent;   // words the bus takes a tick (0 = any number), and those of this tick
size_t i2c_get_write_available(i2c_inst_t *i) {
    (void)i;
    capture();   // the word written since the last call
    return !g_bus || g_sent++ < g_bus ? 16 : 0;
}

static void tick(void) {
    g_sent = 0;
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

// ---- Overview page (CS_DPAGE_OVERVIEW) ----

#define OVER     (CS_DPAGE_OVERVIEW | CS_DPAGE_BAR | CS_DPAGE_METERS)
#define OVER_Y(y) ((unsigned)(y) + s_scr_dy)

static bool lit(unsigned x, unsigned y) {   // a pixel of the glass, the picture's move taken out of x
    const unsigned col = x + s_scr_dx + (s_models[s_model].graphic == 2 ? 2u : 0u);
    return x + s_scr_dx < 128u && y < 64u && (g_fb[y >> 3][col] >> (y & 7) & 1);
}
static uint32_t glass_col(unsigned x, unsigned y, unsigned h) {
    uint32_t v = 0;
    for (unsigned k = 0; k < h; k++) v |= (uint32_t)lit(x, y + k) << k;
    return v;
}
// The top line as its 21 columns read, blanks trimmed.
static const char *top(void) {
    static char out[24];
    int n = 0;
    for (unsigned c = 0; c < TOP_CHARS; c++) {
        uint8_t g[5];
        for (unsigned k = 0; k < 5; k++) g[k] = (uint8_t)glass_col(c * CHAR_W + k, OVER_Y(Y_TOP), 8);
        char ch = glyph(g);
        out[c] = ch ? ch : '%';
        if (out[c] != ' ') n = (int)c + 1;
    }
    out[n] = 0;
    return out;
}
// The large line read back glyph by glyph; "dB" when the unit follows.
static const char *big(void) {
    static char out[24];
    int n = 0;
    for (unsigned x = 0; x < CS_OVERVIEW_SPAN && n < 20; x++) {
        if (!glass_col(x, OVER_Y(Y_NUMBER), OVERVIEW_NUMBER_H)) continue;
        const OverviewGlyph *hit = NULL;
        for (unsigned i = 0; i < sizeof overview_number / sizeof *overview_number && !hit; i++) {
            hit = &overview_number[i];
            for (unsigned k = 0; k < hit->w; k++)
                if (glass_col(x + k, OVER_Y(Y_NUMBER), OVERVIEW_NUMBER_H) != overview_number_cols[hit->at + k]) { hit = NULL; break; }
        }
        if (hit) {
            out[n++] = hit->c;
            x += hit->w - 1u;
            continue;
        }
        const unsigned uy = OVER_Y(Y_NUMBER + OVERVIEW_NUMBER_H - OVERVIEW_UNIT_H);
        for (unsigned i = 0; i < 2; i++) {
            bool same = true;
            for (unsigned k = 0; k < overview_unit[i].w; k++)
                same &= glass_col(x + k, uy, OVERVIEW_UNIT_H) == overview_unit_cols[overview_unit[i].at + k];
            if (!same) { out[n++] = '%'; break; }
            out[n++] = overview_unit[i].c;
            x += overview_unit[i].w + (i ? 0u : GLYPH_GAP);
        }
    }
    out[n] = 0;
    return out;
}
// Lit length of a bar h high at row y; -1 when it has gaps or ragged ends.
static int bar_len(unsigned y, unsigned h) {
    unsigned n = 0;
    while (n < CS_OVERVIEW_SPAN && glass_col(n, OVER_Y(y), h) == (1u << h) - 1u) n++;
    for (unsigned x = n; x < CS_OVERVIEW_SPAN; x++)
        if (glass_col(x, OVER_Y(y), h) == (1u << h) - 1u) return -1;
    return (int)n;
}
static int meter_len(uint8_t ch) { return bar_len(CS_OVERVIEW_METER_Y(ch), CS_OVERVIEW_METER_H); }

static void world(float master, float user) {
    master_volume_db = master, audio_state.volume = (int16_t)(user * 256.0f);
    audio_state.vol_mul = user <= -60.0f ? 0 : 0x8000, audio_state.freq = 48000, audio_state.mute = false;
    user_mute = loudness_enabled = false, active_input_source = INPUT_SOURCE_USB, g_bits = 24, g_live = true;
    global_status.clip_flags = 0, global_status.peaks[0] = global_status.peaks[1] = 0;
    s_clip_hold = 0;
}
// To the start of a minute of the driver's clock, so the picture does not move during a check.
static void fresh_minute(void) { do tick(); while (s_ms % 60000u != 1u); }
static uint16_t peak(float db) { return (uint16_t)(32767.0f * powf(10.0f, db / 20.0f)); }
// A tenth of a second: a change is on the glass and nothing is under way.
static void settle(void) { run_to(g_t + 100); }
static void over_is(const char *what, const char *line, const char *number) {
    settle();
    check(!strcmp(top(), line) && !strcmp(big(), number), "overview, %s: \"%s\" / \"%s\", want \"%s\" / \"%s\"", what,
          top(), big(), line, number);
}
static void over_cfg(uint8_t mode, uint16_t hold, uint8_t flags) {
    CsDisplayCfg c = {mode, 0, 10, hold, 0, flags, 100, 0, 0};
    check(control_surfaces_apply_display_cfg(&c) == 0, "overview config taken");
}

static void overview_content_checks(void) {
    world(-28.1f, 0.0f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    over_is("plain", "48 kHz 24-bit", "-28.1dB");
    check(bar_len(Y_BAR, BAR_H) == cs_overview_px(-28.1f) && cs_overview_px(-28.1f) == 66, "the volume bar is %d px",
          bar_len(Y_BAR, BAR_H));
    check(bar_len(Y_BAR + BAR_H / 2, 1) == CS_OVERVIEW_SPAN && !lit(66, OVER_Y(Y_BAR)), "a thin line to the end of the range");
    check(cs_overview_px(0.0f) == CS_OVERVIEW_SPAN && cs_overview_px(-60.0f) == 0 && cs_overview_px(-127.0f) == 0 &&
              cs_overview_px(3.0f) == CS_OVERVIEW_SPAN, "the bars run from -60 to 0 dB and stop there");
    // Every digit, the widest and the narrowest number.
    static const struct { float db; const char *want; } num[] = {
        {0.0f, "0.0dB"}, {-0.1f, "-0.1dB"}, {-1.0f, "-1.0dB"}, {-12.3f, "-12.3dB"}, {-45.6f, "-45.6dB"}, {-78.9f, "-78.9dB"},
        {-100.0f, "-100.0"}, {-127.0f, "-127.0"}, {-111.1f, "-111.1"}};
    for (unsigned i = 0; i < sizeof num / sizeof num[0]; i++) {
        master_volume_db = num[i].db;
        settle();
        check(!strcmp(big(), num[i].want), "overview at %.1f dB reads \"%s\"", (double)num[i].db, big());
    }
    // The states, and the format giving way to them.
    world(-28.1f, 0.0f);
    loudness_enabled = true;
    over_is("loudness", "48 kHz 24-bit    LOUD", "-28.1dB");
    audio_state.volume = -12 * 256;
    over_is("the user volume lowered", "48k/24   USER-12 LOUD", "-28.1dB");
    global_status.clip_flags = 1u << 9;
    over_is("clip as well", "    CLIP USER-12 LOUD", "-28.1dB");
    cs_display_set_edit(true);
    over_is("edit armed", "    CLIP USER-12 EDIT", "-28.1dB");
    cs_display_set_edit(false);
    world(-28.1f, -0.4f);
    over_is("-0.4 dB of the other is no news", "48 kHz 24-bit", "-28.1dB");
    audio_state.volume = -128;
    over_is("-0.5 dB is", "48 kHz 24-bit  USER-1", "-28.1dB");
    audio_state.freq = 44100, g_bits = 16, audio_state.volume = 0;
    over_is("44.1 kHz", "44.1 kHz 16-bit", "-28.1dB");
    audio_state.freq = 96000, g_bits = 0;
    over_is("no stream yet", "96 kHz", "-28.1dB");
    g_bits = 24, active_input_source = INPUT_SOURCE_SPDIF;
    over_is("another input shows the rate alone", "96 kHz", "-28.1dB");

    // Everything that silences the outputs, and nothing else.
    world(-28.1f, 0.0f);
    user_mute = true;
    over_is("user mute", "48 kHz 24-bit", "MUTED");
    user_mute = false, audio_state.mute = true;
    over_is("the host's mute", "48 kHz 24-bit", "MUTED");
    active_input_source = INPUT_SOURCE_SPDIF;
    over_is("the host's mute has no say over S/PDIF", "48 kHz", "-28.1dB");
    world(MASTER_VOL_MUTE_DB, 0.0f);
    over_is("master volume at its mute step", "48 kHz 24-bit", "MUTED");
    world(-28.1f, -60.0f);
    over_is("user volume at the bottom", "48 kHz 24-bit USER-60", "MUTED");

    // The User Volume page names the other one.
    world(-127.0f, -20.0f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_USER_VOLUME, OVER, 0);
    over_is("user volume page", "48k/24     MASTER-127", "-20.0dB");
    global_status.clip_flags = 1, loudness_enabled = true;
    cs_display_set_edit(true);
    over_is("all states at once: loudness goes first", " CLIP MASTER-127 EDIT", "-20.0dB");

    // A label in place of the format, cut when the states need the room; without BAR and METERS the rest stays dark.
    world(-28.1f, 0.0f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, CS_DPAGE_OVERVIEW, 0);
    CsDisplayPage p = {CS_NOUN_MASTER_VOLUME, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_OVERVIEW, "Living room hi-fi"};
    check(control_surfaces_apply_display_page(0, &p) == 0, "a labelled overview: taken");
    global_status.peaks[0] = global_status.peaks[1] = 32767;
    over_is("label", "Living room hi-fi", "-28.1dB");
    bool dark = true;
    for (unsigned x = 0; x < 128; x++) for (unsigned y = 45; y < 64; y++) dark &= !lit(x, y);
    check(dark, "no bar and no meters asked for: nothing below the number");
    loudness_enabled = true, global_status.clip_flags = 1;
    over_is("label and states", "Living room CLIP LOUD", "-28.1dB");
    p.flags |= CS_DPAGE_LARGE;
    control_surfaces_apply_display_page(0, &p);
    over_cfg(CS_DMODE_FIXED, 20, CS_DALIGN_RIGHT << CS_DCFG_LABEL_ALIGN_SHIFT | CS_DALIGN_RIGHT << CS_DCFG_VALUE_ALIGN_SHIFT);
    over_is("LARGE and the alignments change nothing", "Living room CLIP LOUD", "-28.1dB");
}

static void overview_meter_checks(void) {
    world(-28.1f, 0.0f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    fresh_minute();
    settle();
    check(meter_len(0) == 0 && meter_len(1) == 0, "silence: no level bars");
    global_status.peaks[0] = peak(-9.0f), global_status.peaks[1] = peak(-20.0f);
    settle();
    check(meter_len(0) == cs_overview_px(-9.0f) && meter_len(1) == cs_overview_px(-20.0f), "level bars %d and %d px",
          meter_len(0), meter_len(1));
    // Only their own rows are sent while the levels move, and they fall back evenly.
    memset(g_fb[0], 0xA5, sizeof g_fb[0] * 6);
    global_status.peaks[0] = 0;
    int last = meter_len(0), worst = 0;
    for (int i = 0; i < 2000; i++) {
        tick();
        if (s_row_cur != 0xFF || s_dirty) continue;
        const int now = meter_len(0);
        if (last - now > worst) worst = last - now;
        last = now;
    }
    check(last == 0 && worst > 0 && worst <= 6, "a level bar falls in small steps (%d px at most) to %d", worst, last);
    bool kept = true;
    for (int r = 0; r < 6; r++) for (int x = 0; x < 128; x++) kept &= g_fb[r][x] == 0xA5;
    check(kept, "a moving level sends no row above its own");
    // No block delivery: the peaks freeze, the bars do not.
    g_live = false;
    run_to(g_t + 2000);
    check(meter_len(1) == 0, "a source that stopped has no level");
    uint32_t w = g_words;
    run_to(g_t + 20000);
    check(g_words == w, "a still picture sends nothing (%u words)", g_words - w);
}

static void overview_clip_checks(void) {
    world(-28.1f, 0.0f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    global_status.clip_flags = 4;
    run_to(g_t + 40);
    global_status.clip_flags = 0;   // a host that clears the flag right after
    run_to(g_t + 2900);
    check(strstr(top(), "CLIP") != NULL, "a clip cleared at once still shows 2.9 s later");
    run_to(g_t + 300);
    check(!strstr(top(), "CLIP"), "and is gone at 3.2 s");
    global_status.clip_flags = 4;
    run_to(g_t + 10000);
    check(strstr(top(), "CLIP") != NULL, "a flag nobody clears stays");
}

static void overview_page_checks(void) {
    // Taken for the two volumes only, and METERS only with OVERVIEW.
    static const struct { uint8_t noun, flags, want; } rule[] = {
        {CS_NOUN_USER_VOLUME, CS_DPAGE_OVERVIEW, 0}, {CS_NOUN_MASTER_VOLUME, OVER | CS_DPAGE_LARGE, 0},
        {CS_NOUN_MASTER_VOLUME, CS_DPAGE_METERS, CS_STATUS_INVALID_PAGE},
        {CS_NOUN_MASTER_VOLUME, CS_DPAGE_METERS | CS_DPAGE_BAR | CS_DPAGE_LARGE, CS_STATUS_INVALID_PAGE},
        {CS_NOUN_WIFI_RSSI, CS_DPAGE_OVERVIEW, CS_STATUS_INVALID_PAGE},
        {CS_NOUN_CLIP, CS_DPAGE_OVERVIEW, CS_STATUS_INVALID_PAGE},
        {CS_NOUN_MASTER_VOLUME, 0x40, CS_STATUS_INVALID_PAGE}, {CS_NOUN_MASTER_VOLUME, 0x80, CS_STATUS_INVALID_PAGE},
        {CS_NOUN_MASTER_VOLUME, CS_DPAGE_OVERVIEW | 0x02, CS_STATUS_INVALID_PAGE}};
    for (unsigned i = 0; i < sizeof rule / sizeof rule[0]; i++) {
        CsDisplayPage p = {rule[i].noun, 0, 0, (uint8_t)(CS_DPAGE_ACTIVE | rule[i].flags), ""};
        const uint8_t st = control_surfaces_apply_display_page(1, &p);
        check(st == rule[i].want, "noun %u flags 0x%02x: status %u, want %u", rule[i].noun, rule[i].flags, st, rule[i].want);
    }

    // Every other model draws the page as if the flags were not there.
    static const uint8_t other[] = {CS_DISP_MODEL_LCD1602, CS_DISP_MODEL_LCD2004, CS_DISP_MODEL_CHAR_OLED_16X2,
                                    CS_DISP_MODEL_CHAR_OLED_20X2, CS_DISP_MODEL_CHAR_OLED_20X4, CS_DISP_MODEL_SSD1306_128X32};
    for (unsigned i = 0; i < sizeof other; i++) {
        static uint8_t ddram[2][128], fb[2][8][132];
        uint32_t words[2];
        for (int k = 0; k < 2; k++) {
            world(-28.1f, 0.0f);
            global_status.peaks[0] = 32767;
            setup(other[i], CS_NOUN_MASTER_VOLUME, (uint8_t)(CS_DPAGE_BAR | (k ? OVER : 0)), 0);
            words[k] = g_words;
            run_to(3000);
            words[k] = g_words - words[k];
            memcpy(ddram[k], g_ddram, sizeof g_ddram);
            memcpy(fb[k], g_fb, sizeof g_fb);
        }
        check(!memcmp(ddram[0], ddram[1], 128) && !memcmp(fb[0], fb[1], sizeof fb[0]) && words[0] == words[1] && !s_scr_on,
              "model %u: the plain page, flags or not", other[i]);
    }

    // The SH1106 has its picture 2 columns in.
    world(-28.1f, 0.0f);
    loudness_enabled = true;
    setup(CS_DISP_MODEL_SH1106_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    over_is("SH1106", "48 kHz 24-bit    LOUD", "-28.1dB");

    // A pop-up of the page's own volume looks the same; another item covers it and gives it back.
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    fresh_minute();
    settle();
    uint8_t was[8][132];
    memcpy(was, g_fb, sizeof was);
    uint32_t w = g_words;
    cs_display_note_adjust(CS_NOUN_MASTER_VOLUME, 0, 0);
    check(s_ov_active, "the volume pops its own page");
    run_to(g_t + 3000);
    check(!s_ov_active && g_words == w && !memcmp(was, g_fb, sizeof was), "and nothing moves on the glass (%u words)", g_words - w);
    over_cfg(CS_DMODE_FIXED, 20, CS_DCFG_OVERLAY_ANY);
    cs_display_note_adjust(CS_NOUN_CLIP, 0, 0);
    settle();
    check(s_ov_active && !s_scr_on && row_is(0, "Clip"), "another item pops a plain page over it");
    master_volume_db = -27.0f;
    cs_display_note_adjust(CS_NOUN_MASTER_VOLUME, 0, 0);
    over_is("a turn of the knob replaces that pop-up at once", "48 kHz 24-bit    LOUD", "-27.0dB");
    run_to(g_t + 3000);
    over_is("and the page is back", "48 kHz 24-bit    LOUD", "-27.0dB");

    // From another page the volume pops as the overview and leaves no trace.
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_CLIP, 0, 0);
    CsDisplayPage p = {CS_NOUN_MASTER_VOLUME, 0, 0, CS_DPAGE_ACTIVE | OVER, ""};
    control_surfaces_apply_display_page(1, &p);
    settle();
    memcpy(was, g_fb, sizeof was);
    cs_display_note_adjust(CS_NOUN_MASTER_VOLUME, 0, 0);
    over_is("popped over another page", "48 kHz 24-bit    LOUD", "-27.0dB");
    run_to(g_t + 3000);
    check(!s_scr_on && !memcmp(was, g_fb, sizeof was), "the page under the pop-up is back, pixel for pixel");
    // Shown again, the level bars start from what is heard now, not from where they were.
    global_status.peaks[0] = global_status.peaks[1] = 32767;
    cs_display_select_page(1);
    settle();
    cs_display_select_page(0);
    settle();
    global_status.peaks[0] = global_status.peaks[1] = 0;
    cs_display_select_page(1);
    settle();
    check(s_scr_on && meter_len(0) == 0, "no old level on the way back (%d px)", meter_len(0));
    // The dashboard rotation shows it in turn; the rotation over every function stays plain.
    over_cfg(CS_DMODE_CYCLE_SELECTED, 20, 0);
    bool over = false, plain = false;
    for (int i = 0; i < 4000; i++) {
        tick();
        over |= s_scr_on && cs_display_current_page() == 1 && !strcmp(big(), "-27.0dB");
        plain |= !s_scr_on && cs_display_current_page() == 0 && !s_dirty && row_is(0, "Clip");
    }
    check(over && plain, "the page rotation shows the overview and the other page in turn");
    over_cfg(CS_DMODE_CYCLE_ALL, 20, 0);
    settle();
    over = plain = false;
    for (unsigned i = 0; i < CS_NOUN_COUNT * 1000u + 2000u; i++) {
        tick();
        over |= s_scr_on;
        plain |= s_cycle_noun == CS_NOUN_MASTER_VOLUME && !s_dirty && row_is(0, "Max Volume");
    }
    check(!over && plain, "the rotation over every function shows the volume plainly");

    // Stored and loaded: the flags stay, and a record with METERS alone is dropped like any invalid page.
    memset(&g_stored, 0, sizeof g_stored);
    g_stored.version = CS_DISPLAY_CONFIG_VERSION;
    g_stored.pages[0] = p;
    g_stored.pages[1] = (CsDisplayPage){CS_NOUN_MASTER_VOLUME, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_METERS, ""};
    cs_display_load_stored();
    check(s_disp.pages[0].flags == (CS_DPAGE_ACTIVE | OVER) && cs_display_page_mask() == 1, "the flags survive a reload");
    memset(&g_stored, 0, sizeof g_stored);
}

// The rows picked to be sent, as they should arrive, oldest first.
static struct { uint8_t row, px[128]; } g_want[4];
static int g_wants, g_rows, g_torn;
static void row_arrived(uint8_t row) {
    g_rows++;
    g_torn += !g_wants || g_want[0].row != row || memcmp(g_want[0].px, g_fb[row], 128) != 0;
    if (g_wants) memmove(&g_want[0], &g_want[1], sizeof g_want[0] * (size_t)--g_wants);
}

static void overview_bus_checks(void) {
    // Each part of the picture takes a tick of its own, and no row starts before the last.
    world(-28.1f, 0.0f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    settle();
    master_volume_db = -33.3f;
    s_render_now = true;
    int parts = 0;
    bool held = true;
    tick();
    while (s_scr_left && parts < 10) {
        held &= s_row_cur == 0xFF && !strcmp(big(), "-28.1dB");
        parts++;
        tick();
    }
    check(parts == CS_OVERVIEW_PARTS - 1 && held, "drawn over %d ticks, the old picture on the glass until then", parts + 1);
    over_is("after them", "48 kHz 24-bit", "-33.3dB");

    // A slow bus with everything moving: every row that arrives belongs to one picture, never to two.
    static const unsigned bus[] = {16, 5};
    for (unsigned k = 0; k < 2; k++) {
        world(-28.1f, 0.0f);
        setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
        settle();
        g_bus = bus[k], g_wants = g_rows = g_torn = 0, g_row_done = row_arrived;
        uint8_t cur = 0xFF;
        for (int i = 0; i < 60000; i++) {
            if (i % 37 == 0) master_volume_db = -(float)(i % 600) / 10.0f;
            global_status.peaks[i & 1] = (uint16_t)(i * 7919u);
            tick();
            if (s_row_cur != cur && s_row_cur != 0xFF && g_wants < 4) {
                static uint8_t whole[CS_OVERVIEW_ROWS][CS_OVERVIEW_W];   // the picture drawn afresh, in one go
                for (uint8_t part = 0; part < CS_OVERVIEW_PARTS; part++)
                    cs_overview_draw(whole, &s_scr_view, s_font, s_scr_dx, s_scr_dy, part);
                g_want[g_wants].row = s_row_cur;
                for (int x = 0; x < 128; x++) {
                    uint8_t px = whole[s_row_cur][x];
                    for (uint8_t c = 0; c < 2; c++)
                        if (x >= s_scr_dx && x - s_scr_dx < s_scr_level[c]) px |= cs_overview_meter_mask(c, s_scr_dy, s_row_cur);
                    g_want[g_wants].px[x] = px;
                }
                g_wants++;
            }
            cur = s_row_cur;
        }
        check(g_rows > 1000 && !g_torn, "%u words a tick: %d rows, %d of them torn or of an unfinished picture", bus[k], g_rows, g_torn);
        g_row_done = NULL;
        g_bus = 0;
        global_status.peaks[0] = global_status.peaks[1] = 0;
        master_volume_db = -12.0f;
        run_to(g_t + 2000);
        check(!strcmp(big(), "-12.0dB") && meter_len(0) == 0, "and the last one is right");
    }

    // A fault in the middle of a row or of a drawing: the panel comes back with the current picture.
    for (int when = 0; when < 2; when++) {
        world(-28.1f, 0.0f);
        setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
        master_volume_db = -40.0f;
        g_bus = 5;
        s_render_now = true;
        for (int i = 0; i < 100 && (when ? s_scr_left != 2 : s_row_cur == 0xFF); i++) tick();
        g_hw.tx_abrt_source = 1;
        tick();
        g_hw.tx_abrt_source = 0;
        g_bus = 0;
        check(s_state == DSTATE_ERROR, "the fault is taken");
        memset(g_fb, 0xFF, sizeof g_fb);
        g_ox_state = 0;
        run_to(g_t + 1500);
        check(s_state == DSTATE_LIVE, "the driver is back");
        over_is(when ? "after a fault while drawing" : "after a fault in a row", "48 kHz 24-bit", "-40.0dB");
    }
}

static void overview_drift_checks(void) {
    // An hour: the picture goes round its loop, is whole at every place and never wider than the glass.
    world(-127.0f, 0.0f);
    global_status.peaks[0] = global_status.peaks[1] = 32767;
    loudness_enabled = true;
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    uint16_t seen = 0;
    for (int m = 0; m < 13; m++) {
        run_to(g_t + 60000);
        seen |= (uint16_t)(1u << (s_scr_dy * 4 + s_scr_dx));
        over_is("wherever it is", "48 kHz 24-bit    LOUD", "-127.0");
        check(meter_len(0) == CS_OVERVIEW_SPAN && meter_len(1) == CS_OVERVIEW_SPAN && bar_len(Y_BAR, BAR_H) == 0,
              "at %u,%u the level bars are whole (%d, %d)", s_scr_dx, s_scr_dy, meter_len(0), meter_len(1));
        unsigned edge = 0;
        for (unsigned y = 0; y < 64; y++) edge += lit(127u - s_scr_dx, y) && s_scr_dx != CS_OVERVIEW_DRIFT;
        check(!edge, "at %u,%u nothing is left at the right edge", s_scr_dx, s_scr_dy);
    }
    check(seen == 0xF99F, "12 places around the edge of a 4x4 square (0x%04x)", seen);
    // No number, state or format is wider than the line.
    for (int t = -1270; t <= 0; t++) {
        char n[12];
        snprintf(n, sizeof n, "%s%d.%d", t < 0 ? "-" : "", -t / 10, -t % 10);
        if (NUMBER(NULL, 0, 0, n) <= CS_OVERVIEW_SPAN) continue;
        check(false, "%s is %d px wide", n, NUMBER(NULL, 0, 0, n));
    }
    check(NUMBER(NULL, 0, 0, "MUTED") <= CS_OVERVIEW_SPAN, "MUTED is %d px wide", NUMBER(NULL, 0, 0, "MUTED"));
}

// The pages a display without any is given, the same at every boot.
static void seed_checks(void) {
    world(0.0f, -20.0f);
    for (uint8_t model = CS_DISP_MODEL_LCD1602; model < CS_DISP_MODEL_COUNT; model++) {
        const bool big_oled = model == CS_DISP_MODEL_SSD1306_128X64 || model == CS_DISP_MODEL_SH1106_128X64;
        const uint8_t want = CS_DPAGE_ACTIVE | CS_DPAGE_LARGE | (big_oled ? OVER : 0);
        for (int boot = 0; boot < 2; boot++) {
            cs_display_detach();
            cs_display_reset();
            cs_display_load_stored();
            CsBinding b;
            memset(&b, 0, sizeof b);
            b.index = model, b.gpio[0] = 4, b.gpio[1] = 5;
            cs_display_attach(&b);
            check(s_disp.pages[0].noun == CS_NOUN_USER_VOLUME && s_disp.pages[0].flags == want && cs_display_page_mask() == 0xF,
                  "model %u is seeded four pages, the first with flags 0x%02x (0x%02x)", model, want, s_disp.pages[0].flags);
            bool plain = true;
            for (int i = 1; i < 4; i++) plain &= s_disp.pages[i].flags == CS_DPAGE_ACTIVE;
            check(plain && disp_validate_page(&s_disp.pages[0]) == 0, "model %u: the other three plain", model);
        }
        if (!big_oled) continue;
        run_to(g_t + 3000);
        over_is("the seeded first page", "48 kHz 24-bit", "-20.0dB");
        check(bar_len(Y_BAR, BAR_H) == cs_overview_px(-20.0f), "with its volume bar");
    }
    // Saved pages are left alone.
    memset(&g_stored, 0, sizeof g_stored);
    g_stored.version = CS_DISPLAY_CONFIG_VERSION;
    g_stored.pages[0] = (CsDisplayPage){CS_NOUN_USER_VOLUME, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_LARGE, ""};
    cs_display_detach();
    cs_display_load_stored();
    CsBinding b;
    memset(&b, 0, sizeof b);
    b.index = CS_DISP_MODEL_SSD1306_128X64, b.gpio[0] = 4, b.gpio[1] = 5;
    cs_display_attach(&b);
    check(!memcmp(&s_disp.pages, &g_stored.pages, sizeof g_stored.pages), "saved pages stay as they are");
    memset(&g_stored, 0, sizeof g_stored);
}

static void overview_checks(void) {
    const int before = g_checks;
    overview_content_checks();
    overview_meter_checks();
    overview_clip_checks();
    overview_page_checks();
    overview_bus_checks();
    overview_drift_checks();
    seed_checks();
    world(0.0f, 0.0f);
    printf("  overview: %d checks\n", g_checks - before);
}

// The glass as a PBM picture, for documentation.
static void picture(const char *dir, const char *name) {
    char path[512];
    snprintf(path, sizeof path, "%s/%s.pbm", dir, name);
    FILE *f = fopen(path, "w");
    if (!f) { perror(path); exit(1); }
    fprintf(f, "P1\n128 64\n");
    for (unsigned y = 0; y < 64; y++) for (unsigned x = 0; x < 128; x++) fprintf(f, "%d%s", g_fb[y >> 3][x] >> (y & 7) & 1, x == 127 ? "\n" : " ");
    fclose(f);
}

static void overview_pictures(const char *dir) {
    world(-28.1f, 0.0f);
    loudness_enabled = true;
    global_status.peaks[0] = peak(-9.0f), global_status.peaks[1] = peak(-14.0f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    settle();
    picture(dir, "normal");
    user_mute = true;
    settle();
    picture(dir, "muted");
    user_mute = false, global_status.clip_flags = 1, audio_state.volume = -12 * 256;
    settle();
    picture(dir, "clip");
    world(-28.1f, 0.0f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_MASTER_VOLUME, OVER, 0);
    CsDisplayPage p = {CS_NOUN_MASTER_VOLUME, 0, 0, CS_DPAGE_ACTIVE | CS_DPAGE_OVERVIEW | CS_DPAGE_BAR, "Desk DAC"};
    control_surfaces_apply_display_page(0, &p);
    settle();
    picture(dir, "label");
    world(0.0f, -28.1f);
    setup(CS_DISP_MODEL_SSD1306_128X64, CS_NOUN_USER_VOLUME, CS_DPAGE_LARGE, 0);
    settle();
    picture(dir, "plain");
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
    overview_checks();
}

int main(int argc, char **argv) {
    if (argc > 1 && !strcmp(argv[1], "--check")) {
        checks();
        printf("cs_display_harness: %d checks, %d failed: %s\n", g_checks, g_fail, g_fail ? "FAIL" : "PASS");
        return g_fail != 0;
    }
    if (argc > 2 && !strcmp(argv[1], "--overview")) {
        overview_pictures(argv[2]);
        return 0;
    }
    samples();
    return 0;
}
