/*
 * bt_audio.h: Bluetooth audio sink glue (DSPI_RADIO builds): the arena lease that holds the host
 * (radio/bt_host.h), bonds in the radio record, the decode proof. No playout yet. Main loop only.
 * Design: "Bluetooth audio" in Documentation/current_architecture.md.
 */
#ifndef BT_AUDIO_H
#define BT_AUDIO_H

#include <stdbool.h>
#include <stdint.h>
#include "input_capture_arena.h"
#include "radio/radio_store.h"

struct RadioBoot;

// RADIO.BT_CONFIG bits, stored in the radio record (bt_cfg).
#define BT_CFG_ON           0x01u   // the audio sink host runs (it leases working memory)
#define BT_CFG_DISCOVERABLE 0x02u
#define BT_CFG_CONNECTABLE  0x04u
#define BT_CFG_MASK         0x07u

// RADIO.BT_AUDIO_STATUS flags.
enum { BT_AF_ON = 0x01, BT_AF_LEASED = 0x02, BT_AF_READY = 0x04, BT_AF_CONNECTED = 0x08, BT_AF_ENCRYPTED = 0x10,
       BT_AF_STREAMING = 0x20, BT_AF_NO_ARENA = 0x40, BT_AF_BOND_QUEUED = 0x80 };
#define BT_AUDIO_STATUS_LEN 168u

void bt_audio_init(struct RadioBoot *rb);
void bt_audio_config(uint8_t cfg);   // the stored bt_cfg, at init and after each settings write
void bt_audio_poll(void);            // each wireless pass while the radio is UP
// input_arena_claim() calls this first: a new owner whose buffers reach the lease ends it.
void bt_audio_arena_claim(InputArenaOwner owner);
bool bt_audio_leased(void);
// Settings write (wireless.c): moves a bond paired since the last write into the record.
void bt_audio_bond_apply(RadioStoreRec *n);
void bt_audio_status(uint8_t out[BT_AUDIO_STATUS_LEN]);

#endif // BT_AUDIO_H
