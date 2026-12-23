/*
 * flash_records.c: see flash_records.h.
 */
#include "flash_records.h"
#include "crc32.h"
#include "flash_write.h"

#include <string.h>

#define PAGE  FLASH_LAYOUT_PAGE

typedef struct {
    uint8_t  tag;
    uint8_t  version;
    uint16_t len;          // without the padding to the next word
} RecordHeader;
_Static_assert(sizeof(RecordHeader) == 4, "on-flash header");

static const uint8_t k_zero[4];
static uint32_t padding(uint16_t len) { return (4u - len % 4u) % 4u; }

uint32_t record_bytes(uint16_t len) { return sizeof(RecordHeader) + len + padding(len); }

uint32_t record_crc(uint32_t crc, const LogRecord *r) {
    const RecordHeader h = {r->tag, r->version, r->len};
    crc = crc32_update(crc, &h, sizeof h);
    crc = crc32_update(crc, r->data, r->len);
    return crc32_update(crc, k_zero, padding(r->len));
}

bool record_next(const uint8_t *base, uint32_t *at, uint32_t end, LogRecord *r) {
    if (*at + sizeof(RecordHeader) > end) return false;
    const RecordHeader *h = (const RecordHeader *)(const void *)(base + *at);
    if (*at + sizeof *h + h->len > end) return false;
    *r = (LogRecord){h->tag, h->version, h->len, h + 1};
    *at += record_bytes(h->len);
    return true;
}

void page_put(PageWriter *w, const void *data, uint32_t len) {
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

void record_put(PageWriter *w, const LogRecord *r) {
    const RecordHeader h = {r->tag, r->version, r->len};
    page_put(w, &h, sizeof h);
    page_put(w, r->data, r->len);
    page_put(w, k_zero, padding(r->len));
}

void page_flush(PageWriter *w) {
    if (!w->fill) return;
    memset(w->page + w->fill, 0xFF, PAGE - w->fill);
    flash_write_program(w->offset, w->page, PAGE);
    w->offset += PAGE;
    w->fill = 0;
}
