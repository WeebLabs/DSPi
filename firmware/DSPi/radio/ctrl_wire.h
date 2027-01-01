/*
 * ctrl_wire.h: UDP and BLE control framing (SDK-free). Token, rate limiter, SET dedupe, DISCOVER,
 * HELLO, open mode and the one network controller (the holder) shared by both transports. Wire format
 * and security model: current_architecture.md "UDP control transport (Phase 4)", "One network
 * controller" and "BLE control transport (Phase 8)".
 */
#ifndef CTRL_WIRE_H
#define CTRL_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Default UDP control port (plan decision D4). RADIO.CTRL_CONFIG can store another; clients probe this one.
#define CTRL_WIRE_PORT_DEFAULT  43715u

#define CTRL_WIRE_SYNC          0xA5u
#define CTRL_WIRE_VERSION       1u
#define CTRL_WIRE_REQ_HDR       20u
#define CTRL_WIRE_REPLY_HDR     8u
#define CTRL_WIRE_NOTIFY_HDR    6u
#define CTRL_WIRE_TOKEN_LEN     8u
#define CTRL_WIRE_CHUNK_MAX     512u      // largest STORE.ALL_PARAMS_CHUNK payload either way
#define CTRL_WIRE_SMALL_SET     64u       // VC_SET_MAX: copied off the packet buffer before dispatch
#define CTRL_WIRE_BLE_MSG       276u      // largest BLE message either way (BT_LE_MSG_MAX); GETs are sized to it
// DISCOVER reply payload. Fields are only appended, with CTRL_WIRE_VERSION unchanged: a host reads
// the fields it knows by offset and ignores the rest. The caller fills [0, 64); ctrl_wire the holder tail.
#define CTRL_WIRE_DISCOVER_LEN  97u
#define CTRL_WIRE_DISC_HOLDER   64u       // u8 flags, holder ID[8], holder name[24]
#define CTRL_WIRE_ID_LEN        8u        // client ID; all zero is an anonymous client
#define CTRL_WIRE_NAME_LEN      24u       // display name, UTF-8, NUL padded
#define CTRL_WIRE_HELLO_LEN     33u       // HELLO payload: ID, name, flags (bit 0 take control)
#define CTRL_WIRE_PEER_US       10000000u // the holder lapses 10 s after its last request
#define CTRL_WIRE_LIMIT_US      10000000u // bad-token window
#define CTRL_WIRE_LIMIT_BAD     8u        // bad tokens per source address per window
#define CTRL_WIRE_LIMIT_SLOTS   4u        // tracked addresses; the rest share one more bucket

enum { CW_SET = 0x01, CW_GET = 0x02, CW_DISCOVER = 0x10, CW_HELLO = 0x20, CW_BYE = 0x21,
       CW_NOTIFY = 0x40, CW_TAKEN = 0x41, CW_TELEM = 0x42, CW_REPLY = 0x80 };
// CtrlWire.out_wait: a BLE send that could not start (retry at wake_at), or what is in flight.
enum { CW_OW_NONE = 0, CW_OW_BLOCKED = 1, CW_OW_NOTIFY = 2, CW_OW_TAKEN = 3 };
enum { CW_TX_LOST = 0, CW_TX_BUSY = 1, CW_TX_SENT = 2 };
#define CTRL_WIRE_OUT_RETRY_US 10000u   // poll period while BLE output is blocked or in flight
#define CTRL_WIRE_ST_IN_USE     0x0Au     // another client holds control; the request did not run

// Telemetry push to the holder. Wire format: current_architecture.md "Telemetry push".
#define CTRL_WIRE_TELEM_HDR     13u       // A5 42, seq u16, length u16, time us u32, part, parts, epoch
#define CTRL_WIRE_TELEM_SEC_HDR 3u        // section id, payload length u16
#define CTRL_WIRE_TELEM_MIN_MS  33u
#define CTRL_WIRE_TELEM_MAX_MS  5000u
#define CTRL_WIRE_TELEM_BLE_MS  250u      // floor for a BLE holder: a refresh of up to 276 B is ~1.1 KB/s
#define CTRL_WIRE_TELEM_SUB_LEN 10u       // RADIO.TELEMETRY SET payload
#define CTRL_WIRE_TELEM_GET_LEN 24u       // RADIO.TELEMETRY GET reply
// Section ids. Each payload is byte for byte the reply of the GET (page << 8 | command) beside it.
enum { CW_TS_LEVELS = 1, CW_TS_RTA_BANDS = 2, CW_TS_RTA_STATUS = 3, CW_TS_LIMITER = 4, CW_TS_SUBHARM = 5,
       CW_TS_UPMIX = 6, CW_TS_SYSTEM = 7, CW_TS_SIGGEN = 8, CW_TS_LAST = 8 };
#define CW_TS_CMD_LEVELS        0x0910u   // MEAS.LEVELS
#define CW_TS_CMD_RTA_BANDS     0x0923u   // MEAS.RTA_BANDS, one section per channel, wValue = channel
#define CW_TS_CMD_RTA_STATUS    0x0925u   // MEAS.RTA_STATUS
#define CW_TS_CMD_LIMITER       0x0718u   // DYN.LIMITER_METERS
#define CW_TS_CMD_SUBHARM       0x082Fu   // FX.SUBHARM_METER
#define CW_TS_CMD_UPMIX         0x0881u   // FX.UPMIX_STATUS (RP2350 builds)
#define CW_TS_CMD_SYSTEM        0x0140u   // SYS.SYSTEM_STATUS
#define CW_TS_CMD_SIGGEN        0x0941u   // MEAS.SIGGEN_STATUS
#define CTRL_WIRE_TELEM_MASK    0x01FEu   // the section bits a subscription may name
// Why the last subscription ended (RADIO.TELEMETRY GET byte 1).
enum { CW_TE_NONE, CW_TE_UNSUB, CW_TE_BYE, CW_TE_HOLDER, CW_TE_LAPSE, CW_TE_CONFIG, CW_TE_TOKEN,
       CW_TE_RESTART, CW_TE_LINK };

// A BLE central is ip 0, port 0 and its address in mac (ctrl_wire_addr_ble()); UDP never carries those.
typedef struct {
    uint32_t ip;          // host order
    uint16_t port;
    uint8_t  mac[6];
} CtrlAddr;

static inline bool ctrl_wire_addr_ble(const CtrlAddr *a) { return !a->ip && !a->port; }

// Counters for RADIO.CTRL_STATUS, wrapping u16.
typedef struct {
    uint16_t rx;          // datagrams to the control port
    uint16_t ran;         // GET and SET requests handed to the dispatcher
    uint16_t malformed;   // bad sync, length or type, or a broadcast request other than DISCOVER
    uint16_t auth;        // wrong token (or none provisioned)
    uint16_t limited;     // bad tokens dropped without an AUTH reply: the source exceeded the rate
    uint16_t disabled;    // dropped or answered DISABLED while control is off
    uint16_t dedupe;      // repeated SETs answered from the saved status
    uint16_t busy;        // transient statuses returned
    uint16_t tx_lost;     // replies with no packet buffer or credit to go out in
    uint16_t notifies;    // notification datagrams sent
    uint16_t discovers;   // DISCOVER replies
    uint16_t worst_us;    // slowest dispatched request
    uint16_t worst_id;    // its command ID
} CtrlWireStats;

// Holder counters for RADIO.CTRL_HOLDER, wrapping u16.
typedef struct {
    uint16_t claims;      // control taken while free (HELLO, or a first GET or SET)
    uint16_t takeovers;   // HELLO with the take flag from another client
    uint16_t reclaims;    // the holder's ID from a new address or port
    uint16_t in_use;      // IN_USE answers
    uint16_t releases;    // BYE from the holder
    uint16_t lapses;      // 10 s without a request from the holder
    uint16_t taken_sent;  // control-taken notices sent
} CtrlHolderStats;

// The holder's telemetry subscription. Never stored; it ends with the holder.
typedef struct {
    uint16_t interval_ms; // 0: none
    uint16_t mask, rta_mask, slow_mask;
    uint8_t  slow_div, slow_n;
    uint8_t  next_item;   // part 2 starts here; 0 when no part 2 is owed
    uint8_t  end;         // CW_TE_* of the last subscription
    uint8_t  epoch;       // +1 on each start from unsubscribed; kept across the end
    bool     slow_now;    // this refresh carries the slow sections
    uint32_t due;         // next refresh
    uint16_t seq, sent, skipped, cut, worst_us, last_us;
} CtrlTelem;

typedef struct {
    // Configuration (ctrl_wire_config).
    const uint8_t *token; // CTRL_WIRE_TOKEN_LEN bytes, NULL when none is provisioned
    uint16_t port;
    bool     enabled;
    bool     open;        // open mode: the token is not checked
    bool     has_peer;    // control is held; the holder is also the notification peer
    bool     taken_owed;  // a control-taken notice is owed to taken_to
    bool     ble_on;      // BLE control on (enabled is UDP's); token and open mode are shared
    uint8_t  out_wait;    // CW_OW_*: BLE output the poll waits on before peeking again
    CtrlAddr peer;        // the holder's address, matched on IP and port
    uint32_t peer_until;
    uint8_t  holder_id[CTRL_WIRE_ID_LEN];
    uint8_t  holder_name[CTRL_WIRE_NAME_LEN];
    CtrlAddr taken_to;    // the holder a takeover displaced
    // Last SET that ran: a repeat with the same sequence from the same address is not run again.
    uint32_t ded_ip;
    uint16_t ded_port, ded_seq;
    uint8_t  ded_status;
    bool     ded_valid;
    uint8_t  lim_count[CTRL_WIRE_LIMIT_SLOTS + 1];
    uint32_t lim_ip[CTRL_WIRE_LIMIT_SLOTS];
    uint32_t lim_t0;      // start of the current fixed window
    CtrlWireStats st;
    CtrlHolderStats hst;
    // Appended so the RAM-resident request path keeps its field offsets.
    CtrlTelem tm;
    uint32_t wake_at;     // ctrl_radio_due() wakes the poll here; never later than peer_until while held
} CtrlWire;

// The dispatcher and the packet path, supplied by the caller (ctrl_radio.c, or the host test).
typedef struct {
    uint8_t (*get)(uint8_t bReq, uint16_t wValue, uint16_t wIndex, uint16_t wLength,
                   const uint8_t **resp, uint16_t *len);
    uint8_t (*set)(uint8_t bReq, uint16_t wValue, uint16_t wIndex, const uint8_t *p, uint16_t n);
    void (*get_done)(void);                        // the GET reply has been copied out
    void (*discover)(uint8_t out[CTRL_WIRE_DISCOVER_LEN]);
    void (*peer_active)(bool on);                  // notification consumer on or off
    uint16_t (*notify_peek)(uint8_t *out, uint16_t max);
    void (*notify_commit)(void);
    void (*session_reset)(void);                   // holder changed: drop chunked transfer state
    uint8_t *(*tx_buf)(void *ctx, uint16_t *cap);  // reply payload area, NULL when none is free
    bool (*tx_send)(void *ctx, const CtrlAddr *to, uint16_t len);
    uint32_t (*now_us)(void *ctx);
    // A telemetry section: the GET id (page << 8 | command) as the holder's own GET would run it,
    // without touching its transport's records. The reply stays valid until the next call.
    uint8_t (*peek)(uint16_t id, uint16_t wValue, const uint8_t **resp, uint16_t *len);
    // False when a section must be left out without reading it (section 2 while the analyser is not
    // running: its GET would re-arm an idle analyser). Asked before peek.
    bool (*telem_live)(uint8_t section);
    // BLE only (NULL for UDP: sent means delivered). mark: the message just sent is a notification or
    // notice to commit once its last fragment is out. Returns CW_TX_LOST, CW_TX_BUSY or CW_TX_SENT.
    uint8_t (*tx_track)(void *ctx, bool mark);
} CtrlWireOps;

void ctrl_wire_init(CtrlWire *w);
// UDP. Takes effect at once; a change of token or open mode drops the holder and the saved SET, and
// switching UDP off drops a UDP holder.
void ctrl_wire_config(CtrlWire *w, const CtrlWireOps *ops, bool enabled, bool open, uint16_t port,
                      const uint8_t *token);
void ctrl_wire_config_ble(CtrlWire *w, const CtrlWireOps *ops, bool on);   // off drops a BLE holder
// One datagram for the control port. d may lie in the buffer tx_buf() returns: the header and a
// small SET payload are copied out before anything is dispatched. bcast: sent to a broadcast address.
void ctrl_wire_rx(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from, bool bcast,
                  const uint8_t *d, uint16_t n);
// Holder lapse, and at most one datagram per call: the control-taken notice, a notification, telemetry.
// Each goes by its address's transport; a NULL ops (that transport down) sends nothing.
void ctrl_wire_poll2(CtrlWire *w, const CtrlWireOps *udp, void *uctx, const CtrlWireOps *ble, void *bctx);
static inline void ctrl_wire_poll(CtrlWire *w, const CtrlWireOps *ops, void *ctx) { ctrl_wire_poll2(w, ops, ctx, NULL, NULL); }
// Link or address lost, or a config change: the holder, any owed notice and telemetry are gone. why: CW_TE_*.
void ctrl_wire_drop_peer(CtrlWire *w, const CtrlWireOps *ops, uint8_t why);
// The same for one transport only: its holder and its owed control-taken notice.
void ctrl_wire_drop_xport(CtrlWire *w, const CtrlWireOps *ops, bool ble, uint8_t why);
// The same for one address: a connection that ended (a WebSocket of web_srv.h).
void ctrl_wire_drop_addr(CtrlWire *w, const CtrlWireOps *ops, const CtrlAddr *a, uint8_t why);
// The DISCOVER reply payload, for another way to ask (web_srv.h).
void ctrl_wire_discover(const CtrlWire *w, const CtrlWireOps *ops, void *ctx, uint8_t out[CTRL_WIRE_DISCOVER_LEN]);
// RADIO.TELEMETRY SET from the holder (p: CTRL_WIRE_TELEM_SUB_LEN bytes) and GET. Return VC result codes.
uint8_t ctrl_wire_telem_set(CtrlWire *w, uint32_t now, const uint8_t *p, uint16_t n);
uint16_t ctrl_wire_telem_cmd(uint8_t section);   // its GET id, 0 for an unknown section
void ctrl_wire_telem_get(const CtrlWire *w, uint8_t out[CTRL_WIRE_TELEM_GET_LEN]);

// Constant-time compare of n bytes.
bool ctrl_wire_token_eq(const uint8_t *a, const uint8_t *b, uint8_t n);

#endif // CTRL_WIRE_H
