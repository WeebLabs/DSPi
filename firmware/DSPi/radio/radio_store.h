/*
 * radio_store.h: the radio settings record (one flash sector below the presets), layout v1,
 * CRC and the transforms the host commands apply (SDK-free). Credentials are never sent back.
 * Design: current_architecture.md "Wi-Fi join (Phase 2)".
 */
#ifndef RADIO_STORE_H
#define RADIO_STORE_H

#include <stdbool.h>
#include <stdint.h>
#include "wifi_join.h"

#define RADIO_STORE_MAGIC     0x44524144u   // "DRAD"
#define RADIO_STORE_VERSION   1u
#define RADIO_STORE_BONDS     8u
#define RADIO_STORE_BOND_LEN  26u
#define RADIO_STORE_CRC_FROM  12u           // the CRC covers [12, size)
#define RADIO_CTRL_UDP        0x01u         // ctrl_enable bits (Phase 4 and 8)
#define RADIO_CTRL_BLE        0x02u
#define RADIO_CTRL_OPEN       0x04u         // UDP control without the token check (open mode)
#define RADIO_WL_AUTO_AIRPLAY 0x01u         // wl_auto bits: a source's auto switch (Bluetooth's is in bt_cfg)
#define RADIO_WL_AUTO_VBAN    0x02u

// Layout v1. Fields are append-only; a newer firmware's longer record still reads as v1.
typedef struct {
    uint32_t  magic;
    uint16_t  version;
    uint16_t  size;          // record bytes, CRC included
    uint32_t  crc;
    WifiCreds wifi;
    uint8_t   reserved0[4];  // unused, zeros: holds the layout of records already saved on units
    uint8_t   wifi_enable;
    uint8_t   ctrl_enable;   // RADIO_CTRL_*: wireless control transports
    uint8_t   ble_addr[6];
    uint8_t   token[8];
    uint8_t   bonds[RADIO_STORE_BONDS][RADIO_STORE_BOND_LEN];
    uint16_t  ctrl_port;     // UDP control port, 0 = CTRL_WIRE_PORT_DEFAULT (Phase 4)
    uint8_t   airplay;       // 1: the AirPlay receiver is on (stage 4); older records read 0
    uint8_t   bt_cfg;        // Bluetooth audio: bt_audio.h BT_CFG_* bits; older records read 0 (off)
    uint8_t   bt_aac_off;    // 1: the Bluetooth AAC endpoint is hidden (RADIO.BT_AAC_CONFIG); older records read 0 (on)
    uint8_t   wl_auto;       // RADIO_WL_AUTO_*; older records read 0 (off). Not in `airplay`, which older firmware reads as nonzero = on
    uint8_t   vban;          // 1: the VBAN input is on; older records read 0 (off)
    uint8_t   vban_name[16]; // VBAN stream name the auto switch takes, NUL padded; older records read empty (none)
    uint8_t   bt_aptx_off;   // 1: the Bluetooth aptX HD endpoint is hidden (RADIO.BT_APTX_CONFIG); older records read 0 (on)
#ifdef DSPI_BT_SOURCE
    uint8_t   reserved[13];
    uint8_t   bt_src;        // RADIO_BT_SRC_*: older records read 0 (receive)
    uint8_t   bt_src_addr[6];   // the headphones to send to, HCI order; zeros none
#else
    uint8_t   reserved[20];
#endif
} RadioStoreRec;

#ifdef DSPI_BT_SOURCE
// At the record's end, away from the next field a later upstream version takes from reserved.
#define RADIO_BT_SRC_SEND     0x01u         // Bluetooth sends an output pair instead of being an input
#define RADIO_BT_SRC_PAIR(v)  (((v) >> 1) & 3u)   // the pair, 0 to 3
#define RADIO_BT_SRC_MASK     0x07u
#define RADIO_BOND_IS_HP      0x80u         // in a bond's key type byte: headphones we send to, not a phone
#endif

_Static_assert(sizeof(RadioStoreRec) == 384, "radio store layout v1 is frozen");
_Static_assert(sizeof(WifiCreds) == 100, "WifiCreds is part of the frozen layout");

void radio_store_defaults(RadioStoreRec *r);
void radio_store_seal(RadioStoreRec *r);                 // magic, version, size and CRC
// p points at avail bytes of the sector; NULL unless it holds a valid record (v1 or newer).
const RadioStoreRec *radio_store_view(const void *p, uint32_t avail);
// Copies the valid record at p into r, or fills r with defaults. Returns true when valid.
bool radio_store_load(RadioStoreRec *r, const void *p, uint32_t avail);

// Passphrase bytes as the host sends them: half 0 starts over, half 1 continues at byte 32.
// Returns false on a bad half, length or ordering.
bool radio_store_key_part(RadioStoreRec *r, uint8_t half, const uint8_t *p, uint8_t n);
// Turns staged settings into a storable network. key_new: a key was sent in this stage, so
// 64 hex digits become a PMK. Returns WIFI_R_NONE or WIFI_R_BAD_CONFIG; r is changed only on success.
uint8_t radio_store_finish(RadioStoreRec *r, uint8_t security, bool key_new);
// all false: forget the Wi-Fi network only; true: every radio setting back to defaults.
void radio_store_forget(RadioStoreRec *r, bool all);

// Bond slot bytes: address (HCI order), link key, key type, u16 sequence (0: empty slot), volume.
enum { RADIO_BOND_ADDR = 0, RADIO_BOND_KEY = 6, RADIO_BOND_TYPE = 22, RADIO_BOND_SEQ = 23, RADIO_BOND_VOL = 25 };
// Paired devices; the headphones the output sends to are not counted.
unsigned radio_store_bond_count(const RadioStoreRec *r);
// Stores a new pairing in the slot of the same address, else an empty slot, else the slot with the
// lowest sequence (the oldest pairing; a reconnect does not refresh it). Sets sequence and volume.
void radio_store_bond_put(RadioStoreRec *r, const uint8_t b[RADIO_STORE_BOND_LEN]);
#ifdef DSPI_BT_SOURCE
// Makes the bonded device addr the headphones to send to and marks its bond; without a bond nothing changes.
bool radio_store_src_choose(RadioStoreRec *r, const uint8_t addr[6]);
// Forgets the headphones addr: their bond and the choice. Every other bond stays.
void radio_store_src_forget(RadioStoreRec *r, const uint8_t addr[6]);
#endif
// Every bond slot back to zero, keys included, but for the headphones the output sends to. Returns true when the record changed.
bool radio_store_forget_bonds(RadioStoreRec *r);

#endif // RADIO_STORE_H
