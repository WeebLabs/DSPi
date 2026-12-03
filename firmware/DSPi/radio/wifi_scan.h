/*
 * wifi_scan.h: one stepped escan with results kept in a caller-owned table (SDK-free).
 * Request and result layout: research_wifi.md 1.6; design: current_architecture.md, Wi-Fi scan.
 */
#ifndef WIFI_SCAN_H
#define WIFI_SCAN_H

#include <stdbool.h>
#include <stdint.h>
#include "radio_sdpcm.h"
#include "radio_svc.h"

#define WIFI_SCAN_RUN_US     8000000u    // a scan with no final event this long is ended
#define WIFI_SCAN_ENTRY_LEN  44u

// Security flags (WifiScanEntry.sec). Values reach hosts (RADIO.WIFI_SCAN_RESULTS): append only.
#define WIFI_SCAN_PRIVACY    0x01u   // capability privacy bit: some encryption, WEP when nothing else
#define WIFI_SCAN_WPA        0x02u   // WPA (vendor IE) with PSK
#define WIFI_SCAN_WPA2       0x04u   // RSN with a PSK AKM
#define WIFI_SCAN_WPA3       0x08u   // RSN with an SAE AKM
#define WIFI_SCAN_ENTERPRISE 0x10u   // an 802.1X AKM in RSN or WPA
#define WIFI_SCAN_CUT        0x20u   // the frame was cut before the IEs ended: flags may be missing
// Cipher flags (WifiScanEntry.cipher), RSN and WPA merged.
#define WIFI_SCAN_P_TKIP     0x01u   // pairwise
#define WIFI_SCAN_P_AES      0x02u
#define WIFI_SCAN_G_TKIP     0x04u   // group
#define WIFI_SCAN_G_AES      0x08u

// One BSS. Byte layout reaches hosts: 44 bytes, no padding.
typedef struct {
    uint8_t ssid_len;
    uint8_t ssid[32];
    uint8_t bssid[6];
    uint8_t channel;
    int8_t  rssi;            // strongest heard, dBm
    uint8_t sec;             // WIFI_SCAN_* security flags
    uint8_t cipher;          // WIFI_SCAN_P_* / _G_*
    uint8_t seen;            // results merged into this entry, saturating
} WifiScanEntry;
_Static_assert(sizeof(WifiScanEntry) == WIFI_SCAN_ENTRY_LEN, "scan entry layout reaches hosts");

// States. Values reach hosts (RADIO.WIFI_SCAN): append only.
enum { WIFI_SCAN_IDLE = 0, WIFI_SCAN_WAITING, WIFI_SCAN_RUNNING, WIFI_SCAN_DONE, WIFI_SCAN_FAILED };

typedef struct {
    WifiScanEntry *tab;      // NULL: no table, results are not kept
    const uint8_t *ssid;     // directed scan: length byte then 32 bytes, NULL or length 0 for all
    uint8_t  state;
    uint8_t  cap, n;
    bool     out;            // our escan ioctl is in flight
    uint16_t heard;          // result events parsed
    uint16_t dropped;        // results not kept: table full of stronger entries, or unreadable
    uint16_t sync_id;
    int32_t  status;         // final escan event status, or the ioctl error that failed the scan
    uint32_t t0_us;          // escan sent
    uint32_t ms;             // escan sent to final event
} WifiScan;

// New scan into tab[0..cap): waits for the ioctl engine (and the caller's go) before sending.
void wifi_scan_start(WifiScan *s, WifiScanEntry *tab, uint8_t cap, const uint8_t *ssid);
// Forget the table now. An escan already sent runs on in the radio; its results are ignored.
void wifi_scan_stop(WifiScan *s);
// The radio restarted: nothing is in flight any more.
void wifi_scan_radio_reset(WifiScan *s);
// One step: send the escan when go is true and the engine is idle, collect its answer, time out.
void wifi_scan_poll(WifiScan *s, RadioSvc *svc, bool go, uint32_t now_us);
// Event hook (RadioSvc.on_event chain): ESCAN_RESULT only.
void wifi_scan_event(WifiScan *s, const RadioEvent *ev, uint32_t now_us);
static inline bool wifi_scan_busy(const WifiScan *s) {
    return s->state == WIFI_SCAN_WAITING || s->state == WIFI_SCAN_RUNNING;
}
// Parses one escan result (event data) into e. Returns false when it is not a usable result.
bool wifi_scan_parse(const uint8_t *d, uint16_t n, uint32_t datalen, WifiScanEntry *e);

#endif // WIFI_SCAN_H
