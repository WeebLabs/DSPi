/*
 * fake_radio.h: software CYW43439 behind RadioBusOps for the host tests, with
 * simulated time, contract checks and fault injection. Not firmware code.
 */
#ifndef FAKE_RADIO_H
#define FAKE_RADIO_H

#include <stdbool.h>
#include <stdint.h>
#include "radio_bus.h"

#define FAKE_RAM_SIZE   0x80000u
#define FAKE_LOG_MAX    96
#define FAKE_LOG_DATA   64
#define FAKE_CLM_MAX    8192u
#define FAKE_CLM_CHUNKS 16
#define FAKE_BUF        2304u
#define FAKE_BT_PAGES   16      // 4 KB pages of Bluetooth patch memory, allocated on first touch
#define FAKE_BT_LOG     64      // host-to-Bluetooth records kept, oldest overwritten
#define FAKE_BT_KEEP    64      // bytes kept per logged record
#define FAKE_BT_MEM     0x19000000u

typedef struct {
    uint8_t type;
    uint16_t len;           // payload bytes as the record header declared them
    uint8_t data[FAKE_BT_KEEP];
} FakeBtRec;

// Facts of a Bluetooth patch as the fake's own parser reads it (research_bus.md 6.2).
typedef struct {
    bool ok;
    char ver[96];
    uint8_t declared;       // record count byte, terminator included
    uint16_t records, type0, type4;   // terminator excluded
    uint32_t data_bytes;
} FakeBtPatch;

#define FAKE_BSS_MAX    40
#define FAKE_ETH_MAX    1600
#define FAKE_IE_MAX     1200

// One access point the escan model reports.
typedef struct {
    uint8_t ssid_len, ssid[32], bssid[6], chan;
    int16_t rssi;
    uint16_t cap;           // capability; 0x0010 privacy
    uint16_t ie_len;
    uint8_t ies[FAKE_IE_MAX];
} FakeBss;

typedef struct FakeFrame {
    uint8_t *data;
    uint16_t len;
    double ready_us;
    struct FakeFrame *next;
} FakeFrame;

typedef struct {
    uint32_t cmd;
    bool set;
    uint8_t iface;
    char name[40];          // iovar name for WLC_GET_VAR and WLC_SET_VAR
    uint16_t len;           // value bytes (after the name for iovars)
    uint8_t data[FAKE_LOG_DATA];
} FakeIoctl;

typedef struct FakeRadio {
    double now;             // simulated microseconds

    // Timing model.
    double sck_mhz;         // bits per microsecond
    double op_us;           // CPU cost of each begin/tx/rx/end call
    double spin_us;         // cost of each busy() poll
    double f2_busy_us;      // extra per F2 segment of 64 bytes or more (async paths)
    double bus_ready_us, alp_delay_us, ht_delay_us, f2_delay_us, resp_delay_us;
    uint8_t credit_window;

    // Fault injection.
    bool no_pattern, no_alp, no_ht, no_f2, no_resp, hang_next_seg;
    const char *fail_iovar; // CDC error status on this iovar
    uint32_t fail_cmd;      // or on this ioctl number (0 none)
    int32_t fail_status;
    uint32_t clm_status;    // value returned by clmload_status
    const char *bad_country;   // the country iovar is refused (-2) for this code
    uint32_t chan_info;        // per_chan_info answer (WL_CHAN_* bits)
    double credit_stall_until;
    // Inbound flood beyond the host's drain rate, as measured on hardware: no new credit is
    // granted, and F2 stops taking frames once the host has spent the window it holds.
    bool credit_frozen;
    uint32_t corrupt_ram_at;   // byte flipped after upload, 0xFFFFFFFF none
    uint32_t force_status;  // ORed into the next status word only

    // Real-firmware behaviour seen on hardware (all on by default).
    bool pad_responses;     // short responses padded to 256 bytes in the SDPCM header
    bool startup_junk;      // two non-event frames on the event channel after F2 comes up
    bool pad_data;          // data frames under 256 bytes padded to 256 inside the SDPCM header

    // Device state.
    bool powered, attached, word32, status_en;
    double power_t;
    uint8_t f0[0x20];
    uint16_t int_status;
    uint32_t test_rw;
    uint8_t win[3], watermark, csr, pullup;
    bool alp_req, alp_avail;
    double alp_req_t;
    uint32_t wrap_io[2], wrap_rst[2];   // 0 WLAN ARM, 1 SOCSRAM
    uint32_t sram_bankx, sram_pda, sdio_intmask;
    uint32_t sdio_int;      // SDIO core interrupt status: bit 5 Bluetooth ring, bit 7 a Wi-Fi mailbox
    bool sram_was_reset;
    uint8_t *ram;
    bool fw_running, fw_image_ok;
    double fw_t0;
    uint8_t expect_seq, tx_seq, credit;
    bool country_set, wl_up;
    char country[2];        // as last set
    int32_t country_rev;
    uint8_t bssid[6];       // answers to WLC_GET_BSSID, GET_CHANNEL and GET_RSSI
    uint8_t channel;
    int32_t rssi;
    bool unassociated;      // GET_BSSID refused, as when not associated
    uint8_t ev_if;          // interface of the events queued (1: the DSPi's own network)
    uint8_t ev_addr[6];     // the device they are about; all 0: the radio itself
    uint32_t assoc;         // answers WLC_GET_ASSOCLIST: how many devices are in it
    uint8_t eth_if;         // interface of the last data frame the host sent
    bool stall_pending;
    bool zero_len_pending;
    FakeFrame *q;

    // Transaction in progress.
    bool in_txn, wr, rx_built, status_filled;
    bool seg_issued;        // a DMA segment was armed: busy() follows it, not the command word
    uint32_t fn, addr, len;
    uint32_t tx_total, rx_total, tx_done, rx_done, status_pos;
    double seg_end;
    uint8_t txbuf[FAKE_BUF], rxbuf[FAKE_BUF];
    uint32_t last_wire_cmd;

    // Records.
    FakeIoctl log[FAKE_LOG_MAX];
    int nlog;
    uint8_t clm[FAKE_CLM_MAX];
    uint32_t clm_len;
    uint16_t clm_flags[FAKE_CLM_CHUNKS], clm_chunk[FAKE_CLM_CHUNKS];
    int clm_chunks;
    const uint8_t *expect_fw;
    uint32_t expect_fw_len;
    uint8_t mac[6];
    const char *ver;
    uint32_t txns, aborts, win_writes, f2_reads, f2_writes, max_f1_len, events_sent;
    uint32_t f2_overreads;  // reads whose command length ran into the next queued frame

    // escan model: results for these BSSes, then a final event after escan_ms.
    FakeBss bss[FAKE_BSS_MAX];
    int nbss;
    uint32_t escan_final_status, escans, escan_ssid_len;
    double escan_ms;
    bool escan_no_final;    // results only, never the final event

    // Bluetooth timing model (hardware values by default).
    double bt_ready_us;         // last patch write to firmware ready
    double bt_awake_us;         // firmware ready to awake
    double bt_reset_resp_us, bt_resp_us;
    uint32_t bt_ring_base;      // what 0x18000D68 reads once the firmware is ready
    // Bluetooth fault injection.
    uint16_t bt_mute_op;        // no answer to this opcode (0 none)
    uint16_t bt_fail_op;        // answered with bt_fail_status (0 none)
    uint8_t bt_fail_status;
    uint32_t bt_hw_error_at;    // Hardware Error event when this command (1-based) arrives
    bool bt_ignore_bdaddr;      // 0xFC01 accepted but not applied
    bool bt_stall_h2b;          // doorbells do not consume the host-to-Bluetooth ring
    uint32_t bt_corrupt_b2h_at; // B2H in index made unaligned after this many events
    bool bt_no_fc;              // records reach the ring without raising the ring interrupt
    const uint8_t *expect_btfw; // the patch the firmware-ready check compares against
    uint32_t expect_btfw_len;
    // Bluetooth state.
    bool bt_woken, bt_patch_seen, bt_ready_checked, bt_fw_ready, bt_b2h_dead;
    double bt_last_patch_t, bt_ready_t;
    uint32_t bt_host_ctrl;
    FakeFrame *bq;              // events waiting for their latency, data[0] the packet type
    uint8_t bt_bdaddr[6];
    bool bt_bdaddr_set;
    uint32_t bt_page_base[FAKE_BT_PAGES];
    uint8_t *bt_page[FAKE_BT_PAGES];
    int bt_npages;
    // Bluetooth records.
    uint32_t bt_doorbells, bt_host_ctrl_writes, bt_patch_writes, bt_cmds, bt_events, bt_h2b_recs;
    uint32_t bt_b2h_in_reads;   // host reads of the B2H write index
    FakeBtRec bt_h2b[FAKE_BT_LOG];

    // Host data frames (Ethernet). The hook sees every frame; the last one is kept.
    void (*on_eth_tx)(struct FakeRadio *f, const uint8_t *eth, uint16_t n);
    void *user;
    uint32_t eth_tx_frames;
    uint16_t eth_last_len;
    uint8_t eth_last[FAKE_ETH_MAX];

    int violations;
    bool quiet;             // expected violations: count them, print nothing
    char first_violation[200];
} FakeRadio;

extern const RadioBusOps fake_ops;

void fake_init(FakeRadio *f);
void fake_free(FakeRadio *f);
void fake_advance(FakeRadio *f, double us);
// Powers on, attaches and waits out the bus-ready delay (bus unit tests).
void fake_bring_up(FakeRadio *f);
// Queues a frame for F2 read, ready now. The fake copies it.
void fake_queue_raw(FakeRadio *f, const uint8_t *frame, uint16_t len);
// Builds and queues an event frame (research_bus.md 5.4) with datalen bytes of data.
void fake_queue_event(FakeRadio *f, uint32_t type, uint16_t datalen);
// The same with status, reason and flags set (Wi-Fi join events, research_wifi.md 1.7).
void fake_queue_event_ex(FakeRadio *f, uint32_t type, uint32_t status, uint32_t reason, uint16_t flags);
void fake_queue_data(FakeRadio *f, uint16_t payload);
// Adds an access point to the escan model.
void fake_scan_add(FakeRadio *f, const char *ssid, const uint8_t bssid[6], uint8_t chan, int16_t rssi,
                   uint16_t cap, const uint8_t *ies, uint16_t ie_len);
void fake_queue_zero_len(FakeRadio *f);
// Queues an Ethernet frame on the data channel, ready now (padded as pad_data says).
void fake_queue_eth(FakeRadio *f, const uint8_t *eth, uint16_t n);
int  fake_find_ioctl(const FakeRadio *f, uint32_t cmd, const char *name);
int  fake_queue_len(const FakeRadio *f);   // F2 frames queued for the host, ready or not

// Parses a Bluetooth patch; run (may be NULL) gets each type 0 record at its full address.
bool fake_bt_parse(const uint8_t *p, uint32_t n, FakeBtPatch *info,
                   void (*run)(void *ctx, uint32_t addr, const uint8_t *d, uint32_t len), void *ctx);
// Patch bytes in Bluetooth memory that differ from expect_btfw, and touched bytes outside
// the patch that no longer hold their power-on value (a broken read-modify-write).
void fake_bt_patch_check(const FakeRadio *f, uint32_t *bad_patch, uint32_t *bad_other);
// Firmware ready and awake now, ring published, without a patch (ring unit tests).
void fake_bt_force_ready(FakeRadio *f);
// Queues one controller-to-host packet, delivered into the ring at the next tick.
void fake_bt_queue(FakeRadio *f, uint8_t type, const uint8_t *p, uint16_t n);
// Consumes the host-to-Bluetooth ring as a doorbell would (after bt_stall_h2b).
void fake_bt_kick(FakeRadio *f);
const FakeBtRec *fake_bt_h2b(const FakeRadio *f, uint32_t i);   // i-th record since power-on

#endif // FAKE_RADIO_H
