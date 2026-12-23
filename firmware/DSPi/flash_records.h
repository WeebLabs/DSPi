/*
 * flash_records.h: tagged records in flash, the format shared by the settings log and the preset
 * areas: a 4-byte header, the bytes, and zeros up to the next word.
 */
#ifndef FLASH_RECORDS_H
#define FLASH_RECORDS_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t     tag;       // 0 is never used
    uint8_t     version;
    uint16_t    len;
    const void *data;      // RAM or flash
} LogRecord;

// Bytes one record of `len` takes.
uint32_t record_bytes(uint16_t len);
// Continues a checksum over the record as record_put() writes it.
uint32_t record_crc(uint32_t crc, const LogRecord *r);
// The record at `*at` within the `end` bytes from `base`, and moves `*at` past it. False at the
// end or at damage.
bool record_next(const uint8_t *base, uint32_t *at, uint32_t end, LogRecord *r);

// Writes a stream of bytes page by page. Inside flash_write_begin() and _end().
typedef struct {
    uint8_t *page;         // word-aligned work buffer of FLASH_LAYOUT_PAGE bytes
    uint32_t offset;       // in flash, of the page being filled
    uint32_t fill;
} PageWriter;
void page_put(PageWriter *w, const void *data, uint32_t len);
void record_put(PageWriter *w, const LogRecord *r);
void page_flush(PageWriter *w);   // the last page, padded with 0xFF

#endif // FLASH_RECORDS_H
