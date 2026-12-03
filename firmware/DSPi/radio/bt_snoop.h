/*
 * bt_snoop.h: bench HCI capture (DSPI_RADIO_BENCH) into a small linear RAM log, read by
 * DIAG.BT_SNOOP_READ and turned into a btsnoop file by tools/radio/bt_snoop_dump.py.
 */
#ifndef BT_SNOOP_H
#define BT_SNOOP_H

#include <stdint.h>

#define BT_SNOOP_BYTES   1024u
#define BT_SNOOP_KEEP    64u     // packet bytes kept per record; the original length is recorded

// Record: u8 dir << 7 | type, u8 kept bytes, u16 original length, u32 time us, kept bytes,
// padded to 4. The log restarts at every Bluetooth bring-up and stops when full.
typedef struct {
    uint16_t used;
    uint16_t dropped;
    uint8_t  log[BT_SNOOP_BYTES];
} BtSnoop;

void bt_snoop_clear(BtSnoop *s);
void bt_snoop_add(BtSnoop *s, uint8_t dir, uint8_t type, const uint8_t *p, uint16_t n, uint32_t now_us);

#endif // BT_SNOOP_H
