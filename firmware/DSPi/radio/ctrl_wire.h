/*
 * ctrl_wire.h: UDP control framing (SDK-free). Token, rate limiter, SET dedupe, DISCOVER,
 * HELLO, open mode and the one network controller (the holder). Wire format and security model:
 * current_architecture.md "UDP control transport (Phase 4)" and "One network controller".
 */
#ifndef CTRL_WIRE_H
#define CTRL_WIRE_H

#include <stdbool.h>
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
       CW_NOTIFY = 0x40, CW_TAKEN = 0x41, CW_REPLY = 0x80 };
#define CTRL_WIRE_ST_IN_USE     0x0Au     // another client holds control; the request did not run

typedef struct {
    uint32_t ip;          // host order
    uint16_t port;
    uint8_t  mac[6];
} CtrlAddr;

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

typedef struct {
    // Configuration (ctrl_wire_config).
    const uint8_t *token; // CTRL_WIRE_TOKEN_LEN bytes, NULL when none is provisioned
    uint16_t port;
    bool     enabled;
    bool     open;        // open mode: the token is not checked
    bool     has_peer;    // control is held; the holder is also the notification peer
    bool     taken_owed;  // a control-taken notice is owed to taken_to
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
} CtrlWireOps;

void ctrl_wire_init(CtrlWire *w);
// Takes effect at once; a change of token or open mode, or a switch-off, drops the holder and the saved SET.
void ctrl_wire_config(CtrlWire *w, const CtrlWireOps *ops, bool enabled, bool open, uint16_t port,
                      const uint8_t *token);
// One datagram for the control port. d may lie in the buffer tx_buf() returns: the header and a
// small SET payload are copied out before anything is dispatched. bcast: sent to a broadcast address.
void ctrl_wire_rx(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from, bool bcast,
                  const uint8_t *d, uint16_t n);
// Holder lapse, and at most one datagram per call: the control-taken notice first, then notifications.
void ctrl_wire_poll(CtrlWire *w, const CtrlWireOps *ops, void *ctx);
// Link or address lost, or a config change: the holder and any owed notice are gone.
void ctrl_wire_drop_peer(CtrlWire *w, const CtrlWireOps *ops);

// Constant-time compare of n bytes.
bool ctrl_wire_token_eq(const uint8_t *a, const uint8_t *b, uint8_t n);

#endif // CTRL_WIRE_H
