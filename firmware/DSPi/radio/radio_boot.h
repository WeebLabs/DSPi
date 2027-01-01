/*
 * radio_boot.h: stepped, deadline-driven CYW43439 boot through WLC_UP (SDK-free).
 * Sequence: research_bus.md 1.3, 2.6, 3.4, 4.1 to 4.4, then research_wifi.md 1.3.
 * Design: "Wireless (radio) subsystem" in Documentation/current_architecture.md.
 */
#ifndef RADIO_BOOT_H
#define RADIO_BOOT_H

#include <stdbool.h>
#include <stdint.h>
#include "radio_bus.h"
#include "radio_svc.h"
#include "bt_ctl.h"
#include "net_ip.h"
#include "wifi_join.h"
#include "wifi_scan.h"
#ifdef DSPI_RADIO_AP
#include "wifi_ap.h"
#endif

// Work done by one radio_boot_poll() call stops once this much time has passed.
#define RADIO_BOOT_SLICE_US   60u
#define RADIO_CHIP_ID_43439   43439u
#define RADIO_VER_LEN         80u   // the 7.95.61 string is 73 bytes with its newline and NUL

typedef enum {
    RADIO_STATE_OFF = 0,
    RADIO_STATE_BOOTING,
    RADIO_STATE_UP,
    RADIO_STATE_ERROR,
} RadioState;

// Boot steps in order. Values reach hosts (RADIO.STATUS): append only.
#define RADIO_STEP_LIST(X)          \
    X(RADIO_STEP_NONE)              \
    X(RADIO_STEP_POWER_OFF)         \
    X(RADIO_STEP_POWER_ON)          \
    X(RADIO_STEP_TEST_POLL)         \
    X(RADIO_STEP_TEST_RW)           \
    X(RADIO_STEP_BUS_CONFIG)        \
    X(RADIO_STEP_ALP_REQ)           \
    X(RADIO_STEP_ALP_WAIT)          \
    X(RADIO_STEP_CHIP_ID)           \
    X(RADIO_STEP_CORES_DOWN)        \
    X(RADIO_STEP_UPLOAD_FW)         \
    X(RADIO_STEP_VERIFY_FW)         \
    X(RADIO_STEP_UPLOAD_NVRAM)      \
    X(RADIO_STEP_CORE_UP)           \
    X(RADIO_STEP_HT_WAIT)           \
    X(RADIO_STEP_F2_WAIT)           \
    X(RADIO_STEP_CLOCK_SETUP)       \
    X(RADIO_STEP_CLM)               \
    X(RADIO_STEP_CLM_STATUS)        \
    X(RADIO_STEP_COUNTRY)           \
    X(RADIO_STEP_TUNE)              \
    X(RADIO_STEP_EVENTS)            \
    X(RADIO_STEP_WLC_UP)            \
    X(RADIO_STEP_PM)                \
    X(RADIO_STEP_MAC)               \
    X(RADIO_STEP_VERSION)           \
    X(RADIO_STEP_GPIO)              \
    X(RADIO_STEP_UP)

// Error codes. Values reach hosts (RADIO.STATUS): append only. NO_RADIO is set only by the boot
// presence probe (wireless.c), with the state left OFF; no boot ever reports it.
#define RADIO_ERROR_LIST(X)         \
    X(RADIO_E_NONE)                 \
    X(RADIO_E_NO_PATTERN)           \
    X(RADIO_E_TEST_RW)              \
    X(RADIO_E_BUS_CONFIG)           \
    X(RADIO_E_F1_RW)                \
    X(RADIO_E_ALP_TIMEOUT)          \
    X(RADIO_E_CHIP_ID)              \
    X(RADIO_E_CORE_RESET)           \
    X(RADIO_E_UPLOAD)               \
    X(RADIO_E_CORE_UP)              \
    X(RADIO_E_HT_TIMEOUT)           \
    X(RADIO_E_F2_TIMEOUT)           \
    X(RADIO_E_IOCTL)                \
    X(RADIO_E_IOCTL_TIMEOUT)        \
    X(RADIO_E_CLM)                  \
    X(RADIO_E_BUS)                  \
    X(RADIO_E_NO_BLOB)              \
    X(RADIO_E_NO_RADIO)

#define RADIO_ENUM_ENTRY(n) n,
typedef enum { RADIO_STEP_LIST(RADIO_ENUM_ENTRY) RADIO_STEP_COUNT } RadioStep;
typedef enum { RADIO_ERROR_LIST(RADIO_ENUM_ENTRY) RADIO_ERROR_COUNT } RadioError;
#undef RADIO_ENUM_ENTRY

// Blobs as stored: firmware, CLM, NVRAM text (with its final NUL), Bluetooth patch.
typedef struct {
    const uint8_t *fw;    uint32_t fw_len;
    const uint8_t *clm;   uint32_t clm_len;
    const uint8_t *nvram; uint32_t nvram_len;
    const uint8_t *btfw;  uint32_t btfw_len;
} RadioBlobs;

// The one Wi-Fi country every unit asks for, with its CLM revision ("Wi-Fi country" in
// current_architecture.md). Never a code that enables channel 14.
#define RADIO_WIFI_COUNTRY     "DE"
#define RADIO_WIFI_COUNTRY_REV 0

#define RADIO_COUNTRY_FALLBACK 0x01u   // the radio refused the fixed country; XX is in use

// Bench upload check: chip RAM read back after the upload, before the core starts.
typedef struct {
    uint8_t  state;           // 0 never, 1 armed or running, 2 done
    uint8_t  match;
    uint32_t crc_blob;        // CRC-32 (IEEE) of the firmware padded to 4 bytes
    uint32_t crc_read;
    uint32_t first_mismatch;  // byte offset, 0xFFFFFFFF when none
    uint32_t bytes;
} RadioVerify;

typedef struct RadioBoot {
    RadioBus   bus;
    RadioSvc   svc;
    const RadioBlobs *blobs;
    uint8_t    state;          // RadioState
    uint8_t    step;           // RadioStep in progress
    uint8_t    sub;            // position inside the step
    uint8_t    error;          // RadioError of the last failure, kept across restarts
    uint8_t    error_step;     // step that failed
    int8_t     bus_err;        // bus result behind the last failure, 0 for a value check
    uint16_t   error_detail;   // failing sub-position << 8 | -bus_err (RADIO.STATUS)
    char       country[2];     // asked for at each boot: RADIO_WIFI_COUNTRY unless a bench try set another
    char       country_eff[2]; // as the radio reports it after the boot
    uint8_t    country_flags;  // RADIO_COUNTRY_*
    int8_t     country_status; // the radio's status when it refused country[], 0 when it accepted
    uint16_t   boots;          // boot attempts since reset
    uint16_t   ups;            // boots that reached UP
    int32_t    ioctl_status;   // CDC status of the failing ioctl
    uint32_t   t_power_us;     // power-on time of the current boot
    uint32_t   t_step_us;      // start of the current wait
    uint32_t   deadline_us;    // the current step fails past this
    uint32_t   offset;         // upload or verify progress in bytes
    uint32_t   boot_ms;        // power-on to UP of the last successful boot
    uint32_t   boot_ms_worst;
    uint32_t   boot_ms_best;
    uint32_t   up_since_us;
    uint32_t   worst_step_us;  // longest single radio_boot_poll() call while booting
    uint32_t   chip_id;        // chipcommon id register (low 16 bits = 43439)
    uint8_t    mac[6];
    char       ver[RADIO_VER_LEN];
#ifdef DSPI_RADIO_BENCH
    bool       verify_armed;   // next boot runs RADIO_STEP_VERIFY_FW
    uint32_t   crc;            // running CRC during the verify step
    RadioVerify verify;
    uint16_t   pass_us[3];     // last UP pass: service, Wi-Fi scan and join, Bluetooth
    int32_t    country_rev;    // revision sent with country[]
#endif
    WifiJoin   wifi;           // runs while UP; reset with the radio
    WifiScan   scan;           // table owned by the caller (wireless.c: transient region)
    BtCtl      bt;             // started when Wi-Fi reaches UP
    NetIf      net;            // IP over the station link; DHCP restarts on every join
#ifdef DSPI_RADIO_AP
    WifiAp     ap;             // our own network instead, while its state is WIFI_AP_UP
    NetDhcps   dhcps;
#endif
} RadioBoot;

// blobs must outlive rb.
void radio_boot_init(RadioBoot *rb, const RadioBusOps *ops, void *ctx, const RadioBlobs *blobs);
// Power-cycles and boots from scratch. verify arms the bench upload check (bench builds only).
void radio_boot_restart(RadioBoot *rb, bool verify);
// Powers the radio down and stays OFF.
void radio_boot_stop(RadioBoot *rb);
// The one per-pass entry: a boot slice while booting; once UP the service, one Wi-Fi join
// or scan step, one IP step, then one Bluetooth slice when time is left.
RadioState radio_boot_poll(RadioBoot *rb);
// One UP pass (state must be UP). The Wi-Fi share runs when hk is set or it is due; the rest is
// radio_boot_poll's. True when the service handed a frame up (hook, event or response): pass hk next time.
bool radio_boot_up_pass(RadioBoot *rb, bool hk);
// True when the Wi-Fi share of an UP pass could act at now.
bool radio_boot_wifi_due(const RadioBoot *rb, uint32_t now);
// True when UP with nothing in flight, nothing pending in the radio's last status word, and
// no join, scan or Bluetooth bring-up running: only timers and the IRQ line can make work.
bool radio_boot_idle(const RadioBoot *rb);
// When the next pass is owed, given a pass at now: now unless idle, else the first radio timer
// (interrupt backstop, Bluetooth ring check), at most hk_us out ("Wireless poll gate").
uint32_t radio_boot_poll_due(const RadioBoot *rb, uint32_t now, uint32_t hk_us);
// Milliseconds since UP, 0 unless UP. Wraps at 71.6 min: RADIO.STATUS uses wireless_radio_uptime_ms().
uint32_t radio_boot_uptime_ms(const RadioBoot *rb);

#endif // RADIO_BOOT_H
