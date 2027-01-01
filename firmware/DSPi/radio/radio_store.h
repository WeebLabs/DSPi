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
    uint8_t   reserved[20];
} RadioStoreRec;

_Static_assert(sizeof(RadioStoreRec) == 384, "radio store layout v1 is frozen");
_Static_assert(sizeof(WifiCreds) == 100, "WifiCreds is part of the frozen layout");

// The DSPi's own network, right behind the record in the same sector and written with it. A record of its own:
// older firmware reads past it, and rewriting its settings there only loses this part.
#define RADIO_AP_MAGIC        0x50414144u   // "DAAP"
#define RADIO_AP_AUTO         0x01u         // start when the home network is out of reach
#define RADIO_AP_OWN_KEY      0x02u         // the user typed the password: read back over USB only
typedef struct {
    uint32_t magic, crc;     // the CRC covers what follows
    uint8_t  flags;          // RADIO_AP_*
    uint8_t  name_len;       // 0: the name the DSPi has by itself
    uint8_t  key_len;        // 0: not set up
    uint8_t  reserved0;
    uint8_t  name[32];
    uint8_t  key[64];        // 8 to 63 printable characters, zero padded
    uint8_t  reserved[20];
} RadioApRec;
_Static_assert(sizeof(RadioApRec) == 128, "RadioApRec fills the second page");
#define RADIO_AP_OFF          sizeof(RadioStoreRec)

void radio_ap_load(RadioApRec *r, const void *sector);   // all zero when none is stored
void radio_ap_seal(RadioApRec *r);
bool radio_ap_name(RadioApRec *r, const uint8_t *p, uint8_t n);   // one 0 byte: the DSPi's own name again
bool radio_ap_key(RadioApRec *r, const uint8_t *p, uint8_t n);
void radio_ap_random_key(RadioApRec *r, const uint8_t rnd[12]);   // "abcd-efgh-jkmn", 60 bits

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
unsigned radio_store_bond_count(const RadioStoreRec *r);
// Stores a new pairing in the slot of the same address, else an empty slot, else the slot with the
// lowest sequence (the oldest pairing; a reconnect does not refresh it). Sets sequence and volume.
void radio_store_bond_put(RadioStoreRec *r, const uint8_t b[RADIO_STORE_BOND_LEN]);
// Every bond slot back to zero, keys included. Returns true when the record changed.
bool radio_store_forget_bonds(RadioStoreRec *r);

#endif // RADIO_STORE_H
