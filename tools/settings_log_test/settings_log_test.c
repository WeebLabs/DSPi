/*
 * settings_log_test.c: the settings log against a simulated flash. Power is cut in every
 * page program and sector erase; what is read back must be the whole old or whole new state.
 */
#include "sim_flash.h"
#include "settings_log.h"
#include "crc32.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); if (g_fail > 20) exit(1); } } while (0)

static uint8_t g_page[FLASH_LAYOUT_PAGE] __attribute__((aligned(4)));

typedef struct { uint16_t len; uint8_t version; uint8_t b[1200]; } Val;
typedef struct { Val v[SETTINGS_LOG_MAX_TAGS]; } Model;   // len 0 = never stored

static uint32_t g_rng = 1;
static uint32_t rnd(uint32_t n) { g_rng = g_rng * 1664525u + 1013904223u; return (g_rng >> 8) % n; }

static bool matches(const Model *m) {
    for (unsigned t = 1; t < SETTINGS_LOG_MAX_TAGS; t++) {
        uint16_t len; uint8_t ver;
        const void *p = settings_log_find((uint8_t)t, &len, &ver);
        if (!m->v[t].len) { if (p) return false; continue; }
        if (!p || len != m->v[t].len || ver != m->v[t].version || memcmp(p, m->v[t].b, len)) return false;
    }
    return true;
}

// Random new contents for a few tags of `m`, and the commit that stores them.
static unsigned change(Model *m, LogRecord *list, unsigned max_tags) {
    unsigned n = 1 + rnd(max_tags);
    for (unsigned i = 0; i < n; i++) {
        unsigned t = 1 + (rnd(4) ? rnd(19) : 40 + rnd(23));
        bool dup = false;
        for (unsigned k = 0; k < i; k++) dup |= list[k].tag == t;
        if (dup) { n = i; break; }
        Val *v = &m->v[t];
        v->len = (uint16_t)(1 + (rnd(8) ? rnd(60) : rnd(1100)));
        v->version = (uint8_t)rnd(4);
        for (unsigned k = 0; k < v->len; k++) v->b[k] = (uint8_t)rnd(256);
        list[i] = (LogRecord){(uint8_t)t, v->version, v->len, v->b};
    }
    return n;
}

static void fresh(uint8_t fill) {
    memset(g_flash, 0xFF, sizeof g_flash);
    memset(g_flash + SETTINGS_LOG_OFFSET, fill, 2 * SETTINGS_LOG_BANK_BYTES);
    sim_reboot();
    settings_log_mount();
}

static void basics(void) {
    fresh(0xFF);
    Model m = {0};
    CHECK(!settings_log_exists() && matches(&m), "blank flash holds nothing");
    CHECK(!settings_log_service(g_page) && g_ops == 0, "and needs no housekeeping");
    CHECK(settings_log_write(NULL, 0, g_page) && g_ops == 0, "an empty save writes nothing");
    LogRecord l[4];
    m.v[3] = (Val){5, 1, "hello"};
    l[0] = (LogRecord){3, 1, 5, m.v[3].b};
    CHECK(settings_log_write(l, 1, g_page) && settings_log_exists() && matches(&m), "first save");
    CHECK(g_erases == 0, "on blank flash it erases nothing");
    long ops = g_ops;
    memcpy(m.v[3].b, "world", 5);
    CHECK(settings_log_write(l, 1, g_page) && matches(&m), "the newer record wins");
    CHECK(g_ops - ops == 1, "a small save is one page");
    settings_log_mount();
    CHECK(matches(&m), "after a restart");
    CHECK(((uintptr_t)settings_log_find(3, NULL, NULL) & 3u) == 0, "records are word aligned");
    CHECK(!settings_log_find(200, NULL, NULL), "tag out of range");

    // A page that will not program: one retry on the next page, then a reported failure.
    Model old = m;
    g_bad_programs = 1;
    memcpy(m.v[3].b, "retry", 5);
    CHECK(settings_log_write(l, 1, g_page) && matches(&m), "one bad page is retried");
    settings_log_mount();
    CHECK(matches(&m), "and still there after a restart");
    old = m;
    g_bad_programs = 2;
    memcpy(m.v[3].b, "never", 5);
    CHECK(!settings_log_write(l, 1, g_page) && matches(&old), "two bad pages are reported, old value kept");
    g_bad_programs = 0;
    CHECK(settings_log_write(l, 1, g_page) && matches(&m), "the next save works");

    // One flipped bit in the last commit falls back to the one before.
    const uint8_t *p = settings_log_find(3, NULL, NULL);
    g_flash[p - g_flash] ^= 0x01;
    settings_log_mount();
    CHECK(matches(&old) , "a damaged commit is ignored");

    // Garbage where the log goes, as left by an old image.
    fresh(0x5A);
    CHECK(!settings_log_exists(), "garbage is not a log");
    CHECK(settings_log_write(l, 1, g_page) && matches(&m), "it is erased for the first save");
    int steps = 0;
    while (settings_log_service(g_page)) steps++;
    CHECK(steps == 16 && g_worst_window == 1, "the other bank goes one sector at a time (%d, %ld)", steps, g_worst_window);
    settings_log_mount();
    CHECK(matches(&m) && !settings_log_service(g_page), "then nothing is due");
}

// The end of a commit can look like blank flash: the next save must not go over it.
static void blank_tail(void) {
    fresh(0xFF);
    Model m = {0};
    m.v[5].len = 1000;
    memset(m.v[5].b, 0xFF, 1000);
    m.v[3] = (Val){5, 1, "hello"};
    LogRecord l[2] = {{3, 1, 5, m.v[3].b}, {5, 0, 1000, m.v[5].b}};
    CHECK(settings_log_write(l, 2, g_page) && matches(&m), "store");
    settings_log_mount();
    CHECK(matches(&m), "after a restart");
    m.v[7] = (Val){3, 1, "new"};
    l[0] = (LogRecord){7, 1, 3, m.v[7].b};
    CHECK(settings_log_write(l, 1, g_page) && matches(&m), "the next save");
    settings_log_mount();
    CHECK(matches(&m), "both are there after a restart");
}

// Long random runs with housekeeping, restarted now and then.
static void endurance(void) {
    fresh(0xFF);
    memset(g_sector_erases, 0, sizeof g_sector_erases);
    static Model m;
    memset(&m, 0, sizeof m);
    LogRecord l[8];
    for (int i = 0; i < 6000; i++) {
        unsigned n = change(&m, l, 4);
        CHECK(settings_log_write(l, n, g_page) && matches(&m), "save %d", i);
        if (rnd(3)) settings_log_service(g_page);     // it may also be starved of silence
        CHECK(matches(&m), "housekeeping after %d", i);
        if (!rnd(50)) { settings_log_mount(); CHECK(matches(&m), "restart after %d", i); }
    }
    // Volume-sized saves only: the wear figure in the spec.
    memset(g_sector_erases, 0, sizeof g_sector_erases);
    l[0] = (LogRecord){1, 1, 4, m.v[1].b};
    m.v[1].len = 4; m.v[1].version = 1;
    for (int i = 0; i < 20000; i++) { m.v[1].b[0] = (uint8_t)i; settings_log_write(l, 1, g_page); settings_log_service(g_page); }
    long worst = 0;
    for (unsigned s = 0; s < 32; s++) {
        long e = g_sector_erases[SETTINGS_LOG_OFFSET / FLASH_LAYOUT_SECTOR + s];
        if (e > worst) worst = e;
    }
    CHECK(matches(&m) && worst > 0, "after 20000 small saves");
    printf("  20000 one-page saves: %ld erases of the busiest sector, %ld saves per erase\n", worst, 20000 / worst);
    CHECK(20000 / worst >= 250, "wear");
}

// Cuts power in every operation of `count` saves with housekeeping, at several depths.
static void power_cuts(int start_saves, int count, uint8_t fill) {
    static Model before, now;
    static uint8_t image[2 * SETTINGS_LOG_BANK_BYTES];
    LogRecord l[8];
    fresh(fill);
    memset(&now, 0, sizeof now);
    for (int i = 0; i < start_saves; i++) {
        unsigned n = change(&now, l, 3);
        settings_log_write(l, n, g_page);
        settings_log_service(g_page);
    }
    static const uint32_t depth[] = {0, 1, 13, 16, 100, 255, 256, 2048, 4096};
    for (int i = 0; i < count; i++) {
        before = now;
        memcpy(image, g_flash + SETTINGS_LOG_OFFSET, sizeof image);
        bool existed = settings_log_exists();
        unsigned n = change(&now, l, 3);
        for (long cut = 0;; cut++) {
            bool done = false;
            for (unsigned d = 0; d < sizeof depth / sizeof depth[0]; d++) {
                memcpy(g_flash + SETTINGS_LOG_OFFSET, image, sizeof image);
                sim_reboot();
                settings_log_mount();
                CHECK(matches(&before) && settings_log_exists() == existed, "setup");
                g_cut = cut;
                g_cut_bytes = depth[d];
                volatile bool saved = false;
                if (!setjmp(g_power)) {
                    CHECK(settings_log_write(l, n, g_page), "save");
                    saved = true;
                    settings_log_service(g_page);
                    done = true;
                }
                sim_reboot();
                settings_log_mount();
                bool is_new = matches(&now), is_old = matches(&before);
                CHECK(is_new || (is_old && !saved), "save %d, cut %ld at %u: %s", i, cut, depth[d],
                      saved ? "a finished save was lost" : "mixed state");
                CHECK(is_new || settings_log_exists() == existed, "no half log");
                // The device must be able to go on from there.
                CHECK(settings_log_write(l, n, g_page) && matches(&now), "save again");
                while (settings_log_service(g_page)) {}
                settings_log_mount();
                CHECK(matches(&now), "and after housekeeping");
                if (done) break;
            }
            if (done) break;
        }
        // Continue from a clean run.
        memcpy(g_flash + SETTINGS_LOG_OFFSET, image, sizeof image);
        sim_reboot();
        settings_log_mount();
        settings_log_write(l, n, g_page);
        settings_log_service(g_page);
    }
}

// A record that grew, shrank or is unknown is the reader's business: the log keeps it as it is.
static void carries_unknown(void) {
    fresh(0xFF);
    static uint8_t big[1000];
    memset(big, 7, sizeof big);
    LogRecord l[2] = {{63, 9, 1000, big}, {1, 1, 1, big}};
    CHECK(settings_log_write(l, 2, g_page), "store");
    for (int i = 0; i < 600; i++) { settings_log_write(&l[1], 1, g_page); settings_log_service(g_page); }
    uint16_t len; uint8_t ver;
    const void *p = settings_log_find(63, &len, &ver);
    CHECK(p && len == 1000 && ver == 9 && !memcmp(p, big, 1000), "an unknown tag survives clean-up");
}

// The bank in use when both are whole, else -1. A header is its magic, then its generation.
static int newer_of_two(void) {
    uint32_t a[2], b[2];
    memcpy(a, g_flash + SETTINGS_LOG_OFFSET, sizeof a);
    memcpy(b, g_flash + SETTINGS_LOG_OFFSET + SETTINGS_LOG_BANK_BYTES, sizeof b);
    return a[0] != b[0] ? -1 : (int32_t)(b[1] - a[1]) > 0;
}

// Right after a switch both banks are whole. A cut in the erase must not bring back the older one.
static void erase_cuts(void) {
    static uint8_t image[2 * SETTINGS_LOG_BANK_BYTES];
    for (int bank = 0; bank < 2; bank++) {
        Model now = {0};
        LogRecord l[3];
        fresh(0xFF);
        do {
            unsigned n = change(&now, l, 3);
            settings_log_write(l, n, g_page);
        } while (newer_of_two() != bank);
        memcpy(image, g_flash + SETTINGS_LOG_OFFSET, sizeof image);
        for (long cut = 0; cut < 2 * SETTINGS_LOG_BANK_BYTES / FLASH_LAYOUT_SECTOR; cut++) {
            memcpy(g_flash + SETTINGS_LOG_OFFSET, image, sizeof image);
            settings_log_mount();
            g_cut = cut;
            g_cut_bytes = 0;
            if (!setjmp(g_power)) settings_log_erase();
            sim_reboot();
            settings_log_mount();
            CHECK(!settings_log_exists() || matches(&now), "bank %d, cut %ld: older settings", bank, cut);
        }
    }
}

int main(void) {
    CHECK(crc32_update(0, "123456789", 9) == 0xCBF43926u, "CRC-32 check value");
    CHECK(SETTINGS_LOG_OFFSET == (PICO_RP2350 ? 3964928 : 1912832), "log offset %d", SETTINGS_LOG_OFFSET);
    basics();
    carries_unknown();
    blank_tail();
    endurance();
    erase_cuts();
    power_cuts(0, 3, 0xFF);      // the first save, as in an upgrade
    power_cuts(0, 1, 0x5A);      // the same over garbage
    power_cuts(5, 6, 0xFF);
    for (int s = 1; s <= 4; s++) { g_rng = 77u * (unsigned)s; power_cuts(60, 70, 0xFF); }   // across clean-ups
    printf("settings_log_test (%s): %d checks, %d failed\n", PICO_RP2350 ? "RP2350" : "RP2040", g_checks, g_fail);
    return g_fail != 0;
}
