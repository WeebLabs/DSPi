/*
 * settings_log.c: see settings_log.h.
 *
 * Bank: page 0 holds the header, written last so an interrupted copy is ignored. Commits
 * follow, each starting on a page. The last valid record of a tag wins.
 */
#include "settings_log.h"
#include "crc32.h"
#include "flash_write.h"
#include "hardware/sync.h"

#include <string.h>

#define PAGE            FLASH_LAYOUT_PAGE
#define PAGES           (SETTINGS_LOG_BANK_BYTES / PAGE)
#define SECTORS         (SETTINGS_LOG_BANK_BYTES / FLASH_LAYOUT_SECTOR)
#define CLEANUP_PAGE    (PAGES * 3 / 4)
#define BANK_MAGIC      0x4B4E4244u   // "DBNK"
#define COMMIT_MAGIC    0x544D4344u   // "DCMT"

typedef struct {
    uint32_t magic;
    uint32_t generation;
    uint32_t crc;          // over the fields above
} BankHeader;

typedef struct {
    uint32_t magic;
    uint32_t sequence;
    uint16_t len;          // record bytes that follow
    uint16_t flags;        // zero
    uint32_t crc;          // over the fields above and the records
} CommitHeader;

typedef struct {
    uint8_t  tag;
    uint8_t  version;
    uint16_t len;          // without the padding to the next word
} RecordHeader;

_Static_assert(sizeof(BankHeader) == 12 && sizeof(CommitHeader) == 16 && sizeof(RecordHeader) == 4,
               "on-flash headers");
_Static_assert(SECTORS == 16 && SETTINGS_LOG_BANK_BYTES <= 65536, "16-bit sector mask and record offsets");

typedef struct {
    uint32_t sequence;
    uint32_t generation;
    uint16_t next_page;                      // first page to try, up to PAGES
    uint16_t spare_used;                     // bit per sector of the other bank that is not blank
    uint16_t at[SETTINGS_LOG_MAX_TAGS];      // RecordHeader offset in the active bank, 0 = none
    uint8_t  bank;
    bool     exists;
} LogState;
static LogState s_log;

static uint32_t bank_offset(uint8_t bank) { return SETTINGS_LOG_OFFSET + bank * (uint32_t)SETTINGS_LOG_BANK_BYTES; }
static const uint8_t *bank_ptr(uint8_t bank) { return flash_read_ptr(bank_offset(bank)); }
static uint32_t padded(uint32_t len) { return (len + 3u) & ~3u; }

static bool blank(const uint8_t *p, uint32_t len) {
    const uint32_t *w = (const uint32_t *)(const void *)p;
    for (uint32_t i = 0; i < len / 4u; i++)
        if (w[i] != 0xFFFFFFFFu) return false;
    return true;
}

static uint16_t used_sectors(uint8_t bank) {
    uint16_t m = 0;
    for (unsigned i = 0; i < SECTORS; i++)
        if (!blank(bank_ptr(bank) + i * FLASH_LAYOUT_SECTOR, FLASH_LAYOUT_SECTOR)) m |= (uint16_t)(1u << i);
    return m;
}

static bool header_valid(uint8_t bank) {
    const BankHeader *h = (const BankHeader *)(const void *)bank_ptr(bank);
    return h->magic == BANK_MAGIC && h->crc == crc32_update(0, h, offsetof(BankHeader, crc));
}

// Pages the valid commit at `page` takes, 0 when there is none.
static uint32_t commit_pages(uint8_t bank, uint32_t page) {
    const uint8_t *p = bank_ptr(bank) + page * PAGE;
    const CommitHeader *h = (const CommitHeader *)(const void *)p;
    if (h->magic != COMMIT_MAGIC) return 0;
    uint32_t bytes = sizeof *h + h->len;
    if (page * PAGE + bytes > SETTINGS_LOG_BANK_BYTES) return 0;
    uint32_t crc = crc32_update(0, h, offsetof(CommitHeader, crc));
    if (crc32_update(crc, p + sizeof *h, h->len) != h->crc) return 0;
    return (bytes + PAGE - 1u) / PAGE;
}

static void index_commit(LogState *s, uint32_t page) {
    const uint8_t *base = bank_ptr(s->bank);
    const CommitHeader *h = (const CommitHeader *)(const void *)(base + page * PAGE);
    uint32_t at = page * PAGE + sizeof *h, end = at + h->len;
    if ((int32_t)(h->sequence - s->sequence) > 0) s->sequence = h->sequence;
    while (at + sizeof(RecordHeader) <= end) {
        const RecordHeader *r = (const RecordHeader *)(const void *)(base + at);
        if (at + sizeof *r + r->len > end) return;
        if (r->tag && r->tag < SETTINGS_LOG_MAX_TAGS) s->at[r->tag] = (uint16_t)at;
        at += sizeof *r + padded(r->len);
    }
}

// Indexes every commit from `page` up to next_page.
static void index_from(LogState *s, uint32_t page) {
    while (page < s->next_page) {
        uint32_t n = commit_pages(s->bank, page);
        if (n) index_commit(s, page);
        page += n ? n : 1u;
    }
}

static void open_bank(uint8_t bank) {
    LogState s = {.sequence = s_log.sequence, .bank = bank, .exists = true, .next_page = PAGES};
    s.generation = ((const BankHeader *)(const void *)bank_ptr(bank))->generation;
    // Write only past the last used page: a torn commit is stepped over, never reused.
    while (s.next_page > 1 && blank(bank_ptr(bank) + (s.next_page - 1u) * PAGE, PAGE)) s.next_page--;
    index_from(&s, 1);
    s.spare_used = used_sectors(bank ^ 1u);
    // Control transports read records from interrupts, so the bank and its index change as one.
    uint32_t f = save_and_disable_interrupts();
    s_log = s;
    restore_interrupts(f);
}

void settings_log_mount(void) {
    memset(&s_log, 0, sizeof s_log);
    bool a = header_valid(0), b = header_valid(1);
    if (a && b) {
        uint32_t ga = ((const BankHeader *)(const void *)bank_ptr(0))->generation;
        uint32_t gb = ((const BankHeader *)(const void *)bank_ptr(1))->generation;
        open_bank((int32_t)(gb - ga) > 0);
    } else if (a || b) {
        open_bank(b);
    } else {
        s_log.bank = 1;   // the first write goes to the other bank, 0
        s_log.spare_used = used_sectors(0);
    }
}

bool settings_log_exists(void) { return s_log.exists; }

const void *settings_log_find(uint8_t tag, uint16_t *len, uint8_t *version) {
    if (tag >= SETTINGS_LOG_MAX_TAGS || !s_log.at[tag]) return NULL;
    const RecordHeader *r = (const RecordHeader *)(const void *)(bank_ptr(s_log.bank) + s_log.at[tag]);
    if (len) *len = r->len;
    if (version) *version = r->version;
    return r + 1;
}

uint32_t settings_log_sequence(void) { return s_log.sequence; }

bool settings_log_before(uint8_t tag, uint32_t sequence, LogRecord *r) {
    r->data = NULL;
    if (!s_log.exists) return false;
    bool known = s_log.generation == 1;      // nothing was ever cleaned up
    for (uint32_t page = 1; page < s_log.next_page;) {
        uint32_t n = commit_pages(s_log.bank, page);
        const uint8_t *base = bank_ptr(s_log.bank) + page * PAGE;
        const CommitHeader *h = (const CommitHeader *)(const void *)base;
        page += n ? n : 1u;
        if (!n || (int32_t)(h->sequence - sequence) >= 0) continue;
        known = true;
        for (uint32_t at = sizeof *h; at < sizeof *h + h->len;) {
            const RecordHeader *rh = (const RecordHeader *)(const void *)(base + at);
            if (rh->tag == tag) *r = (LogRecord){tag, rh->version, rh->len, rh + 1};
            at += sizeof *rh + padded(rh->len);
        }
    }
    return known;
}

// Record i of a commit: from `list`, or every stored record when there is none.
static bool record_at(const LogRecord *list, unsigned count, unsigned *i, LogRecord *r) {
    if (list) {
        if (*i >= count) return false;
        *r = list[(*i)++];
        return true;
    }
    while (*i < SETTINGS_LOG_MAX_TAGS) {
        r->tag = (uint8_t)(*i)++;
        r->data = settings_log_find(r->tag, &r->len, &r->version);
        if (r->data) return true;
    }
    return false;
}

typedef struct {
    uint8_t *page;
    uint32_t offset;       // in flash, of the page being filled
    uint32_t fill;
} PageWriter;

static void put(PageWriter *w, const void *data, uint32_t len) {
    const uint8_t *p = data;
    while (len) {
        uint32_t n = PAGE - w->fill;
        if (n > len) n = len;
        memcpy(w->page + w->fill, p, n);
        w->fill += n;
        p += n;
        len -= n;
        if (w->fill == PAGE) {
            flash_write_program(w->offset, w->page, PAGE);
            w->offset += PAGE;
            w->fill = 0;
        }
    }
}

// Appends one commit to `bank` and reads it back; one retry further on. *next moves past
// every page touched.
static bool append(uint8_t bank, uint16_t *next, const LogRecord *list, unsigned count, uint8_t *page) {
    static const uint8_t zero[4], ones[16] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                              0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    LogRecord r;
    uint32_t len = 0;
    for (unsigned i = 0; record_at(list, count, &i, &r);) len += sizeof(RecordHeader) + padded(r.len);
    uint32_t pages = (sizeof(CommitHeader) + len + PAGE - 1u) / PAGE;
    if (len > 0xFFFFu) return false;

    for (int attempt = 0; attempt < 2 && *next + pages <= PAGES; attempt++) {
        CommitHeader h = {.magic = COMMIT_MAGIC, .sequence = ++s_log.sequence, .len = (uint16_t)len};
        h.crc = crc32_update(0, &h, offsetof(CommitHeader, crc));
        for (unsigned i = 0; record_at(list, count, &i, &r);) {
            RecordHeader rh = {r.tag, r.version, r.len};
            h.crc = crc32_update(h.crc, &rh, sizeof rh);
            h.crc = crc32_update(h.crc, r.data, r.len);
            h.crc = crc32_update(h.crc, zero, padded(r.len) - r.len);
        }
        uint32_t at = *next;
        *next = (uint16_t)(at + pages);
        PageWriter w = {.page = page, .offset = bank_offset(bank) + at * PAGE};
        flash_write_begin();
        put(&w, &h, sizeof h);
        for (unsigned i = 0; record_at(list, count, &i, &r);) {
            RecordHeader rh = {r.tag, r.version, r.len};
            put(&w, &rh, sizeof rh);
            put(&w, r.data, r.len);
            put(&w, zero, padded(r.len) - r.len);
        }
        while (w.fill) put(&w, ones, PAGE - w.fill < sizeof ones ? PAGE - w.fill : sizeof ones);
        flash_write_end();
        const CommitHeader *got = (const CommitHeader *)(const void *)(bank_ptr(bank) + at * PAGE);
        if (commit_pages(bank, at) == pages && got->sequence == h.sequence && got->crc == h.crc) return true;
    }
    return false;
}

static bool erase_spare_sector(void) {
    unsigned i = (unsigned)__builtin_ctz(s_log.spare_used);
    uint32_t offset = bank_offset(s_log.bank ^ 1u) + i * FLASH_LAYOUT_SECTOR;
    flash_write_begin();
    flash_write_erase(offset, FLASH_LAYOUT_SECTOR);
    flash_write_end();
    if (!blank(flash_read_ptr(offset), FLASH_LAYOUT_SECTOR)) return false;
    s_log.spare_used &= (uint16_t)~(1u << i);
    return true;
}

// The current records, then `list`, into the blank spare bank, and its header last.
static bool fill_spare(const LogRecord *list, unsigned count, uint8_t *page) {
    uint8_t spare = s_log.bank ^ 1u;
    uint16_t next = 1;
    if (s_log.exists && !append(spare, &next, NULL, 0, page)) return false;
    if (count && !append(spare, &next, list, count, page)) return false;
    BankHeader h = {.magic = BANK_MAGIC, .generation = s_log.generation + 1u};
    h.crc = crc32_update(0, &h, offsetof(BankHeader, crc));
    memset(page, 0xFF, PAGE);
    memcpy(page, &h, sizeof h);
    flash_write_begin();
    flash_write_program(bank_offset(spare), page, PAGE);
    flash_write_end();
    return header_valid(spare);
}

// Moves to the other bank, with one retry. The old bank stays valid until the new header has
// been read back.
static bool switch_bank(const LogRecord *list, unsigned count, uint8_t *page) {
    uint8_t spare = s_log.bank ^ 1u;
    for (int attempt = 0; attempt < 2; attempt++) {
        while (s_log.spare_used)
            if (!erase_spare_sector()) return false;
        if (fill_spare(list, count, page)) {
            open_bank(spare);
            return true;
        }
        s_log.spare_used = used_sectors(spare);
    }
    return false;
}

bool settings_log_write(const LogRecord *list, unsigned count, uint8_t *page) {
    if (!count) return true;
    if (s_log.exists) {
        uint16_t next = s_log.next_page;
        bool ok = append(s_log.bank, &s_log.next_page, list, count, page);
        if (ok) {
            index_from(&s_log, next);
            return true;
        }
        if (s_log.next_page != next) return false;   // it fitted, and the flash refused it twice
    }
    return switch_bank(list, count, page);
}

bool settings_log_service(uint8_t *page) {
    if (!s_log.exists) return false;
    if (s_log.spare_used) return erase_spare_sector(), true;
    if (s_log.next_page < CLEANUP_PAGE) return false;
    return switch_bank(NULL, 0, page), true;
}
