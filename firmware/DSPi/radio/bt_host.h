/*
 * bt_host.h: Bluetooth Classic host above bt_ctl.c (SDK-free, no bus, no clock of its own):
 * HCI events and commands, one ACL link, L2CAP basic mode, SDP server, AVDTP SBC sink with delay
 * reporting, AVRCP absolute volume, transport commands and now playing.
 * Everything here lives in a lease; packets in through bt_host_rx(), out through bt_host_tx().
 * Design: current_architecture.md "Bluetooth audio"; plan: wifi_bluetooth/bluetooth_audio_subplan.md.
 */
#ifndef BT_HOST_H
#define BT_HOST_H

#include <stdbool.h>
#include <stdint.h>
#include "bt_gatt.h"
#include "wl_share.h"
#ifdef DSPI_BT_SOURCE
#include "bt_src.h"
#endif
#ifdef DSPI_BT_AAC
#include "aac_dec.h"
#include "rate_win.h"
#endif

#define BT_ACL_HDR          4u
#define BT_L2_HDR           4u
#define BT_CMDQ_BYTES       192u
#ifdef DSPI_BT_SOURCE
#define BT_ACLQ_BYTES       2100u    // media out in whole 1021 B ACL packets (acl_mtu is at most half of this)
#else
#define BT_ACLQ_BYTES       1200u    // one full-size ACL packet plus signalling replies
#endif
#define BT_ACL_CREDITS_MAX  3u       // decision B5: never more than three ACL packets out
#define BT_L2_CHANS         5u
#define BT_L2_REASM         1024u    // one L2CAP PDU of up to BT_L2_MTU_MEDIA, header included
#define BT_L2_MTU_SIG       672u     // SDP and AVDTP signalling
#define BT_L2_MTU_MEDIA     1000u
#define BT_SDP_SCRATCH      512u     // a whole SDP reply, before continuation slicing
#define BT_GAP_BINS         6u       // arrival gaps: under 10, 20, 50, 100, 200 ms, and longer
#define BT_HYP              7u       // hypothetical depths: 20, 40, 60, 100, 150, 200, 300 ms
#define BT_SBC_MAX_BITPOOL  53u
// Loss reports (current_architecture.md "Bluetooth loss concealment"): a count of lost frames or elements,
// or'd with BT_LOST_UNSURE when the level may have moved (0 | UNSURE: unknown, too long, or a jump).
#define BT_LOST_UNSURE      0x8000u
#define BT_LOST_MAX_SMP     16384u   // more lost audio than this (372 ms at 44.1 kHz) is a restart, not a gap to fill

#define BT_PSM_SDP          0x0001u
#define BT_PSM_AVDTP        0x0019u
#define BT_PSM_AVCTP        0x0017u

// Host states and errors. Values reach hosts (RADIO.BT_AUDIO_STATUS): append only.
enum { BT_HOST_IDLE = 0, BT_HOST_CONFIG, BT_HOST_READY };
enum { BT_HE_NONE = 0, BT_HE_CMD, BT_HE_KEY_SIZE, BT_HE_SECURITY, BT_HE_PAIRING, BT_HE_QUEUE, BT_HE_L2CAP,
       BT_HE_AVDTP, BT_HE_PAGE, BT_HE_AVRCP };
// AVDTP stream states (RADIO.BT_AUDIO_STATUS). Append only.
enum { BT_AV_IDLE = 0, BT_AV_CONFIGURED, BT_AV_OPEN, BT_AV_STREAMING };
#ifdef DSPI_BT_AAC
// AAC endpoint, SEID 2 (current_architecture.md "Bluetooth AAC stream"). Codec values reach hosts: append only.
enum { BT_CODEC_SBC = 0, BT_CODEC_AAC = 1, BT_CODEC_APTX_HD = 2, BT_CODEC_APTX = 3 };
#define BT_CODEC_IS_APTX(c) ((c) >= BT_CODEC_APTX_HD)   // aptX HD or plain aptX
enum { BT_AAC_BEGIN = 1, BT_AAC_GAP = 2, BT_AAC_ABORT = 4, BT_AAC_LOST = 8 };   // BtHostOps.media_aac flags
// BT_AAC_LOST, sent before the next element begins: need is a loss report (BT_LOST_UNSURE above).
#define BT_AAC_UNSURE       BT_LOST_UNSURE
#define BT_AAC_LOST_MAX     16u      // more lost elements than this is a restart, not a gap to fill
#define BT_AAC_HDR          24u      // element header bytes gathered before its size is known
#define BT_AAC_ELEM_MAX     1600u    // larger elements are refused (Apple VBR peaks at 1,386 B)
#define BT_AAC_MAX_BITRATE  256000u
#endif
#ifdef DSPI_BT_APTX
// aptX HD endpoint, SEID 3 (current_architecture.md "Bluetooth aptX HD stream"): whole 6-byte blocks after the RTP header.
// Plain aptX, SEID 4: whole 4-byte blocks and no RTP header at all ("Plain aptX stream").
#define BT_APTX_BLOCK       6u
#define BT_APTX_LO_BLOCK    4u
#define BT_APTX_GAP_US      250000u  // plain aptX: an arrival gap this long may hide a source queue flush
#endif
#define BT_RSSI_NONE        (-128)
#define BT_RSSI_EVERY       2u       // 2^20 us ticks between raw RSSI asks (2.1 s)
// Scan enable bits, as Write_Scan_Enable takes them.
#define BT_SCAN_INQUIRY     0x01u    // discoverable
#define BT_SCAN_PAGE        0x02u    // connectable
#define BT_SCAN_HELD        0x80u    // BtHost.scan only: a Wi-Fi stream holds the written scan at 0 (wl_share.h)

typedef struct {
    // Bond store (radio record). find copies the key and returns true; new records a fresh one.
    bool (*bond_find)(void *ctx, const uint8_t addr[6], uint8_t key[16]);
    void (*bond_new)(void *ctx, const uint8_t addr[6], const uint8_t key[16], uint8_t type);
    void (*name)(char out[32]);
    // Each in-order media packet while streaming: cnt SBC frames of flen bytes, header checked. frames
    // NULL (cnt 0), before the packet that revealed it: flen is a loss report (BT_LOST_UNSURE).
    void (*media)(void *ctx, const uint8_t *frames, uint16_t flen, uint8_t cnt);
    void *ctx;
    uint16_t did_product, did_version;   // Device ID record
    // Reconnect paging order: the i-th bonded address, false past the last. NULL: never pages.
    bool (*bond_at)(void *ctx, uint8_t i, uint8_t addr[6]);
    // AVRCP absolute volume, 0..127. vol_get returns known (<= 127) while it is still the DSPi's level,
    // so a phone's own value is never echoed back rounded; vol_set applies v and returns vol_get(v).
    // NULL: volume is fixed at 127 and the host never opens AVCTP itself.
    uint8_t (*vol_get)(void *ctx, uint8_t known);
    uint8_t (*vol_set)(void *ctx, uint8_t v);
    // Sink delay, arrival to output, in 0.1 ms (AVDTP delay reporting). NULL: delay reporting is not offered.
    uint16_t (*delay_get)(void *ctx);
#ifdef DSPI_BT_AAC
    // Each piece of an AAC stream's LATM elements, in order: BT_AAC_BEGIN starts one of need bytes.
    void (*media_aac)(void *ctx, const uint8_t *d, uint16_t n, uint16_t need, uint8_t flags);
    bool aac_off;                     // the AAC endpoint is hidden (RADIO.BT_AAC_CONFIG)
#endif
#ifdef DSPI_BT_APTX
    // Each in-order aptX HD or aptX packet's blocks (n bytes, whole blocks). d NULL, before the packet that
    // revealed it: lost is a count of lost blocks (BT_LOST_UNSURE above); plain aptX only ever sends unknown.
    void (*media_aptx)(void *ctx, const uint8_t *d, uint16_t n, uint16_t lost);
    bool aptx_off;                    // both aptX endpoints are hidden (RADIO.BT_APTX_CONFIG)
#endif
    // BLE control (bt_le.h). le_addr: the stored random static address, false while there is none.
    // le_msg: a whole control request sits in msg; a reply goes back through bt_le_msg_buf/_send.
    bool (*le_addr)(void *ctx, uint8_t addr[6]);
    void (*le_link)(void *ctx, bool up);
    void (*le_msg)(void *ctx, uint8_t *msg, uint16_t n);
    bool le_on;                       // advertise and accept one LE central (bt_le_enable())
    // Asked at each AVDTP Start: false refuses it with BAD_STATE and the stream stays open. NULL: always.
    bool (*start_ok)(void *ctx);
#ifdef DSPI_BT_SOURCE
    bool source;                      // the role: an A2DP source to headphones (bt_src.h) instead of a sink
    bool (*peer_ok)(void *ctx, const uint8_t addr[6]);   // whether this device may connect to us. NULL: any
#endif
#ifdef DSPI_BT_DUO
    bool id_src;                      // a sink that sets the controller up for both hosts (bt_duo.h) while only the
                                      // source is to be seen: class of device and EIR are a source's
    bool lead;                        // the DSPi sets the timing on this host's link (central), as it must on every
                                      // link while it sends to headphones: BtHost.lead follows it
#endif
} BtHostOps;

// The role belongs to the host, so two hosts could differ. Constant without the switch: the code vanishes.
#ifdef DSPI_BT_SOURCE
#define BT_IS_SRC(h)        ((h)->ops.source)
#else
#define BT_IS_SRC(h)        false
#endif
// What the set-up script tells the world we are. With two hosts (bt_duo.h) the sink's script speaks for both.
#ifdef DSPI_BT_DUO
#define BT_ID_SRC(h)        (BT_IS_SRC(h) || (h)->ops.id_src)
#define BT_SETUP_ONLY(h)    ((h)->ops.id_src)   // a sink host kept only to set the controller up: no link, no pairing
// The timing role (central) on the link of a host told to lead (BtHostOps.lead). A link the DSPi opened has it.
// One the other side opened is accepted asking for it, and asked for once more when it came up without. Held,
// the link's policy is written to 0: no role change, no sniff. A refusal leaves the link as it is.
#define BT_LEAD(h)          ((h)->ops.lead)
#define BT_LEAD_HELD        0x01u    // BtHost.lead: the DSPi is central
#define BT_LEAD_ASKED       0x02u    // Switch Role was sent, once a link
#define BT_LEAD_REFUSED     0x04u    // and refused
#define BT_LEAD_POLICY      0x08u    // policy 0 is written and confirmed
#define BT_LEAD_EARLY       0x10u    // a Role Change to central came for lead_addr before its link did
#define BT_LEAD_WRITE       0x20u    // the policy write is owed
#define BT_LEAD_ASK         0x40u    // Switch Role is owed
#define BT_WAITED_CALL      0x01u    // BtHost.waited: a call of the host's waits its turn (BT_INI_PAGE, not sent)
#define BT_WAITED_USER      0x02u    // the user's connect or search does
// The radio calls or searches for one host at a time (bt_duo_may_call()). A host that may not start waits in
// place and asks again at its tick. user: the user's own connect or search, which goes before the other host's.
#define BT_CALL_OK(h, user, bit) bt_host_may_call((h), (user), (bit))
// The other host's stream plays, and every call takes the radio from it for up to 3.2 s: the headphones are
// called less often, and of the stored phones only the most recently used one (the round ends after it).
#define BT_OTHER_PLAYS(h)   ((h)->duo && bt_duo_other_plays((h)->duo, (h)))
#define BT_ROUND_CUT(h, i)  ((i) && !BT_IS_SRC(h) && BT_OTHER_PLAYS(h))
#else
#define BT_LEAD(h)          false
#define BT_CALL_OK(h, user, bit) true
#define BT_OTHER_PLAYS(h)   false
#define BT_ROUND_CUT(h, i)  false
#define BT_ID_SRC(h)        BT_IS_SRC(h)
#define BT_SETUP_ONLY(h)    false
#endif

typedef struct {
    uint16_t lcid, rcid, psm, rmtu;   // rmtu: largest SDU the peer takes
    uint8_t  state;                   // BT_CH_*
    uint8_t  cfg;                     // BT_CFG_* bits
    uint8_t  ident;                   // of the peer's Connection Request, while its reply waits
    uint8_t  role;                    // BT_ROLE_*
} BtL2Chan;
enum { BT_CH_FREE = 0, BT_CH_SECURITY, BT_CH_CONFIG, BT_CH_OPEN, BT_CH_WAIT };   // WAIT: our request, ident ours
enum { BT_CFG_SENT = 1, BT_CFG_OURS_OK = 2, BT_CFG_THEIRS_OK = 4 };
enum { BT_ROLE_NONE = 0, BT_ROLE_SDP, BT_ROLE_AV_SIG, BT_ROLE_AV_MEDIA, BT_ROLE_AVCTP };

// Counters (RADIO.BT_AUDIO_STATUS, by index). Append only.
enum {
    BT_N_EVENTS = 0, BT_N_ACL_IN, BT_N_ACL_OUT, BT_N_CMDS, BT_N_CMD_FAILS, BT_N_CONNS, BT_N_CONN_REJECTS,
    BT_N_DISCONNECTS, BT_N_PAIRINGS, BT_N_KEY_FOUND, BT_N_KEY_MISSING, BT_N_PIN_REJECTS, BT_N_L2_CONNS,
    BT_N_L2_REJECTS, BT_N_SDP_REQS, BT_N_AV_SIGNALS, BT_N_AV_REJECTS, BT_N_REASM_DROPS, BT_N_QUEUE_FULL,
    BT_N_ACL_FRAGS_OUT, BT_N_COUNT
};

typedef struct {
    uint32_t packets, bytes, gaps, frames, frame_errs;
    uint32_t max_gap_us, worst_late_us;   // late: against the arrival line of SBC sample time
    uint16_t reorder, smallest, largest, starts;
    uint16_t hist[BT_GAP_BINS];
    uint16_t hyp_miss[BT_HYP], hyp_ev[BT_HYP];   // packets later than each depth; runs of them
    uint8_t  last_hdr[3];                        // SBC header bytes 1 to 3 of the newest frame
    uint8_t  resyncs;                            // sequence restarts taken inside a stream (saturates)
    uint16_t rtp_q8;                             // RTP ticks per audio sample, Q8, last in-order pair
    uint16_t seq_drops;                          // packets the sequence check discarded (old, or a jump on probation)
    uint32_t lost, lost_unsure;                  // SBC frames or AAC elements reported lost; reports unsure or unknown
#ifdef DSPI_BT_AAC
    uint32_t aac_elems, aac_hdr_errs;            // elements started; headers refused (malformed, other config, too long)
    uint32_t aac_skipped, aac_mark_mis;          // packets dropped as a lost element's rest; markers on an unfinished one
    RateWin  aac_rate;                           // payload bit/s over the last whole second
#endif
} BtMediaStats;

// AVRCP Target (current_architecture.md "AVRCP absolute volume"). One AVCTP channel.
typedef struct {
    uint8_t  ch;             // channel index + 1, 0 none
    uint8_t  vol;            // the absolute volume the phone last set or was told
    uint8_t  reg;            // BT_RC_REG | label of the phone's held volume registration
    uint8_t  flags;          // BT_RC_*
    uint8_t  frag;           // BT_RC_REG | label of a fragmented command being discarded
    uint8_t  frag_sub, frag_op;   // its AV/C subunit and opcode, for the NOT_IMPLEMENTED at its end
    uint8_t  pt;             // pass-through we send: next label (low 4 bits, < BT_RC_PT_LABELS), the phone's answer to the last press (high 4)
    uint16_t acc;            // labels still owed the ACCEPTED of a SetAbsoluteVolume (queue was full)
    uint16_t paused;         // BT_RC_PAUSED: ms.starts when the phone accepted our pause or stop
    uint32_t open_at;        // BT_RC_ARMED: when the host opens AVCTP itself if the phone has not
} BtAvrcp;
#define BT_RC_REG           0x10u
enum { BT_RC_INTERIM = 1, BT_RC_SET = 2, BT_RC_TRIED = 4, BT_RC_ARMED = 8, BT_RC_PAUSED = 16 };   // TRIED, ARMED: per link
#define BT_RC_OPEN_US       3000000u    // after the media channel opens; phones normally open AVCTP sooner
// Transport actions we send as AVRCP pass-through (RADIO.BT_REMOTE values). Append only.
enum { BT_PT_NONE = 0, BT_PT_PLAY, BT_PT_PAUSE, BT_PT_STOP, BT_PT_NEXT, BT_PT_PREV, BT_PT_TOGGLE, BT_PT_COUNT };
// Our AVCTP transaction labels: presses cycle below BT_RC_PT_LABELS, every other command has its own.
#define BT_RC_PT_LABELS     10u
enum { BT_RC_LBL_STATUS = 10, BT_RC_LBL_TRACK, BT_RC_LBL_PLAY, BT_RC_LBL_POS, BT_RC_LBL_ATTR, BT_RC_LBL_ABORT };

// AVRCP Controller now playing (current_architecture.md "AVRCP now playing"). Text is UTF-8, NUL terminated,
// cut at a character boundary; seq moves on every change of it and survives the clear when the link goes.
#define BT_NP_TITLE         64u
#define BT_NP_ARTIST        48u
#define BT_NP_ALBUM         48u
#define BT_NP_UNKNOWN       0xFFFFFFFFu   // len_ms, pos_ms: no value
typedef struct {
    uint32_t len_ms;         // track length: attribute 7, else GetPlayStatus
    uint32_t pos_ms;         // position at pos_us; it advances from there while BT_NP_RUN (bt_rc_np_pos())
    uint32_t pos_us;         // never more than BT_NP_ROLL_US behind while running, so readers never see a wrap
    uint16_t flags;          // BT_NP_*
    uint8_t  ps;             // play status as the phone last reported it (AVRCP 1.6 6.7.1), with BT_NP_PS_KNOWN
    uint8_t  seq;
    uint8_t  at;             // BT_NP_ATTR_OUT: when the request went, in 2^20 us units (wraps)
    uint8_t  pf;             // BT_NP_POS_* and friends
    uint8_t  pos_at;         // when the last GetPlayStatus went, in 2^20 us units (wraps)
    char     title[BT_NP_TITLE], artist[BT_NP_ARTIST], album[BT_NP_ALBUM];
} BtNowPlaying;
// pf: GetPlayStatus owed, out, out but asked before a change (its answer is dropped); RUN: the position
// advances; NOSUP: no position from this phone, so no periodic asks; LEN_ATTR: len_ms came from attribute 7.
// Periodic asks run only once the phone refuses the position event (BT_NP_EV(2, ...)).
enum { BT_NP_POS_OWED = 1, BT_NP_POS_OUT = 2, BT_NP_POS_STALE = 4, BT_NP_RUN = 8, BT_NP_NOSUP = 16, BT_NP_LEN_ATTR = 32 };
#define BT_NP_POS_EVERY     10u          // 2^20 us ticks between GetPlayStatus asks while playing (10.5 s)
#define BT_NP_POS_IVL_S     30u          // seconds; 3 packets each, about half the fallback asks (2 per 10.5 s)
#define BT_NP_ROLL_US       0x40000000u  // a running anchor older than this moves forward
// One nibble per event, as their labels run: track changed 0, play status 1, playback position 2.
enum { BT_NP_OWED = 1, BT_NP_OUT = 2, BT_NP_HELD = 4, BT_NP_OFF = 8 };   // OUT: sent, no INTERIM yet; OFF: refused
#define BT_NP_EV(e, bit)    ((uint16_t)((bit) << 4 * (e)))
#define BT_NP_EVENTS        3u
#define BT_NP_ATTR_OWED     0x1000u
#define BT_NP_ATTR_OUT      0x2000u
#define BT_NP_ABORT_OWED    0x4000u
#define BT_NP_PS_KNOWN      0x8000u
#define BT_NP_ATTR_WAIT     3u           // 2^20 us ticks an unanswered attribute request blocks the next

typedef struct {
    uint8_t  state;          // BT_AV_*
    uint8_t  int_seid;
    uint8_t  sbc[4];         // configured SBC information element
    uint8_t  sig, media;     // channel index + 1, 0 none
    // media tracking
    bool     seq_ok, timed;
    uint16_t seq;
    uint8_t  hyp_prev;       // bit per depth: the previous packet was late at that depth
    bool     seq_probe;      // seq is an out-of-window packet's: the next must follow it to be taken
    uint16_t smp_prev;       // samples in the previous in-order packet
    uint32_t pos, t0_us, last_us, ts_prev, floor_t, win_t;   // pos: samples since the anchor
    int32_t  late_min;       // the arrival line: slew limited, so a start-up burst cannot drag it down
    int32_t  win_min[2];     // earliest arrival in this and the previous second
    uint8_t  dr;             // BT_DR_*: delay reporting on this stream configuration
    uint8_t  dr_at;          // last report or look at the delay, in 2^20 us units (wraps; only spacing is read)
    uint16_t dr_sent;        // that report's delay, 0.1 ms
    // Lost frame or element count: RTP time against a step learned per stream, never read as samples.
    uint32_t step;           // RTP time per AAC element (Q8) or SBC frame (Q12); 0 until learned
    uint8_t  refused;        // SBC packets, or AAC elements at their header, refused since the last one taken
    uint8_t  rfrag;          // SBC: fragmented packets refused since the last one taken (at most a frame each)
    uint8_t  fpp;            // SBC: frames a packet this stream, fewest (low nibble) and most; 0 before the first
#ifdef DSPI_BT_AAC
    uint8_t  codec;          // BT_CODEC_* once configured
    uint8_t  aac[6];         // configured AAC information element
    uint8_t  pass;           // initiator: 2 looks for an aptX HD source, 3 configures plain aptX, 0 AAC, 1 SBC
    uint8_t  srcs[8];        // initiator pass 0: the sources the Discover listed, bit n = SEID n
    uint8_t  sbc_at;         // initiator pass 0: first source whose SBC suits us (| 0x80: it offered delay reporting), 0 none
    // AAC element reassembly: the size comes from the LATM header, never from markers or RTP time.
    uint8_t  hdr[BT_AAC_HDR];   // an element's start while its header spans packets
    uint8_t  hn;             // header bytes held
    bool     gap;            // flag the next element as following a discontinuity
    bool     skip;           // packets with RTP time ts_skip belong to an element already dropped
    bool     resync;         // after a loss: the next start may be a lost element's rest, so a refusal is a skip
    bool     smc_all;        // every element so far carried its StreamMuxConfig: after a loss, only such a start is believed
    uint16_t need, have;     // the element being passed on: its bytes, and those passed
    uint16_t tl;             // packets lost since the last element start, for the lateness line
    uint32_t ts_cur, ts_skip;   // RTP time of the open element (a frame's packets share it), of the skipped one
    // Lost element count (current_architecture.md "Bluetooth loss concealment"): RTP time is compared
    // against a learned per-element step, never read as samples, and bounded by the packets lost.
    uint32_t ts_el, ts_beg;  // estimated RTP time of the element starting, and of the last one begun
    bool     lpend;          // a loss since the last element began: the next begin reports the count
    bool     beg_ok;         // ts_beg holds an element of this stream
    bool     aborted;        // the last element begun was aborted
    bool     frag;           // an element of this stream spanned packets
    AacLatm  latm;           // the stream's in-band StreamMuxConfig, as last parsed
#endif
#ifdef DSPI_BT_APTX
    uint8_t  aptx;           // configured aptX or aptX HD rate and channel byte (0x22 44.1 kHz, 0x12 48 kHz, stereo)
    union {
        struct { uint8_t bpp_lo, bpp_hi; };   // aptX HD: fewest and most blocks a packet this stream; 0 before the first
        struct { uint8_t lo_at, lo_cfg; };    // initiator pass 2: first plain aptX source (as sbc_at) and our pick
    };
    uint8_t  aac_at;         // initiator pass 2: first source whose AAC suits us, as sbc_at
#endif
} BtAvdtp;

// BLE control link (bt_le.c; current_architecture.md "BLE control transport (Phase 8)"). One central.
#define BT_LE_MSG_MAX       276u     // a request (20 + 256) or a reply, notification or telemetry datagram
#define BT_LE_RSP           64u      // one ACL packet: an ATT response, LE signalling or SMP reply
enum { BT_LE_M_IDLE = 0, BT_LE_M_RX, BT_LE_M_REQ, BT_LE_M_TX };   // msg: gathering, to dispatch, sending
// bt_le_msg_track(): NONE untracked or lost (preempted, notifications off, link down), SENT all handed over.
enum { BT_LE_T_NONE = 0, BT_LE_T_BUSY, BT_LE_T_SENT };
// Advertising as last written: each bit set once its command completed.
enum { BT_LE_A_ADDR = 1, BT_LE_A_PARAMS = 2, BT_LE_A_DATA = 4, BT_LE_A_RSP = 8, BT_LE_A_ON = 16,
       BT_LE_A_SLOW = 32, BT_LE_A_FAIL = 64 };
enum { BT_LE_OWED_CMD = 1, BT_LE_OWED_ACL = 2 };
// Counters (RADIO.BLE_STATUS, by index). Append only.
enum { BT_LE_N_CONNS = 0, BT_LE_N_DISCONNECTS, BT_LE_N_REJECTS, BT_LE_N_ATT_IN, BT_LE_N_ATT_ERR, BT_LE_N_MSG_IN,
       BT_LE_N_MSG_OUT, BT_LE_N_FRAG_DROP, BT_LE_N_PREEMPT, BT_LE_N_RSP_DROP, BT_LE_N_NOTIFY_OFF, BT_LE_N_ADV_ERR,
       BT_LE_N_SMP, BT_LE_N_COUNT };   // NOTIFY_OFF: replies cut off and requests dropped unrun
typedef struct {
    uint16_t handle;
    uint16_t tx_max;         // LE ACL payload the controller takes (LE_Read_Buffer_Size)
    uint8_t  credits_max;    // 0: no LE buffers reported, so no LE traffic
    uint8_t  adv;            // BT_LE_A_*
    uint8_t  mst;            // BT_LE_M_*
    uint8_t  frag;           // next fragment index: expected in, or next out
    bool     disc_sent;      // our Disconnect for the link is out
    bool     kill_out;       // the Disconnect out is kill's
    bool     idle_drop;      // the central went idle (BT_LE_IDLE_US): our Disconnect is owed
    uint16_t kill;           // 0x8000 | a refused central's handle, owed a Disconnect; 0 none
    bool     wr_ok;          // the command write being gathered continues the message
    bool     wr_req;         // ... and is a Write Request, owed a Write Response
    bool     l2_stream;      // continuation fragments of the current PDU go to msg
    uint8_t  track;          // BT_LE_T_*: the message out is one ctrl_wire commits when it is all sent
    uint16_t l2_left;        // continuation bytes of the current L2CAP PDU still to come
    uint16_t mlen, moff;     // message bytes; RX: none read past mlen, TX: bytes sent
    uint16_t rsp_len;        // ACL packet waiting in rsp, 0 none
    uint8_t  wfh;            // fragment header of the write being gathered
    uint8_t  peer[7];        // address type, then the address
    uint16_t dl_tx;          // LE Data Length Change: max TX octets (0 before one)
    uint32_t frag_at;        // arrival of the last fragment taken into a request being gathered
    uint32_t req_at;         // the connection, or the last request handed to dispatch (now_us clock)
    BtGattConn att;
    uint16_t n[BT_LE_N_COUNT];
    uint8_t  rsp[BT_LE_RSP];
    uint8_t  msg[BT_LE_MSG_MAX];
} BtLe;

// Delay reporting (AVDTP 1.3 8.19; current_architecture.md "AVRCP transport commands and delay reporting").
enum { BT_DR_ON = 1, BT_DR_SENT = 2, BT_DR_ACK = 4, BT_DR_NAK = 8 };
#define BT_DR_LABEL         15u     // our Delay Report's transaction label; the reconnect's commands use 6 to 9
#define BT_DR_STEP          20u     // 2 ms: a smaller move from the last report is not sent
#define BT_DR_GAP           2u      // looks and reports at least two 2^20 us ticks (over 1 s) apart

// Small offsets for the fields bt_host_tx_due() and bt_ctl.c rx_gap() read from RAM: ops stays below them.
typedef struct BtHost {
    uint8_t  state, step;    // BT_HOST_*, config script step
    uint8_t  scan, scan_set; // wanted (with BT_SCAN_HELD) and last written Write_Scan_Enable (0xFF never)
    bool     waiting;        // a command is out
    uint8_t  cmd_credits, acl_credits, acl_credits_max;
    uint8_t  le_owed;        // BT_LE_OWED_*: LE work bt_host_tx() would send (bt_le.h)
    uint8_t  le_credits;     // LE ACL packets the controller still takes
    bool     le_conn;        // an LE central is connected (le.handle)
    bool     wait_le;        // the command out is bt_le_cmd()'s
    uint16_t wait_op, acl_mtu;   // acl_mtu: largest ACL payload the controller takes
    uint8_t  err;            // BT_HE_* of the last problem
    uint8_t  err_status;     // HCI status or protocol detail behind it
    uint16_t err_op;
    // The one ACL link.
    bool     connected, encrypted, auth_pending;
    bool     disc_sent;      // a Disconnect for this link is queued or out
    uint8_t  peer[6];        // least significant byte first, as HCI carries it
    uint8_t  key_size, disc_reason;
    uint16_t handle;
    uint16_t cmdq_len, aclq_len, alloc_at;   // alloc_at: queue offset of the PDU being built
    uint16_t n[BT_N_COUNT];
    BtL2Chan ch[BT_L2_CHANS];
    uint8_t  l2_ident;
    uint8_t  ini;            // reconnect: BT_INI(phase, arg); sits in what was padding
    uint16_t l2_next_cid;
    uint16_t reasm_len, reasm_want;   // bytes held, whole PDU length (header included)
    BtAvdtp  av;
    BtMediaStats ms;
    uint32_t now_us;         // arrival time of the packet being handled (bt_host_rx caller)
    uint32_t retry_at;       // when the bond in retry is paged again (bt_host_tick() clock)
    uint8_t  retry;          // BT_RETRY_* | bond index of a phone that may still hold the link we lost
    uint8_t  retry_left;     // seconds of the retry window left (BT_RETRY_*_S charged per retry)
    int8_t   rssi;           // the link's signal in dBm (vendor Read Raw RSSI 0xFC48); BT_RSSI_NONE none
    uint8_t  rssi_at;        // last raw RSSI ask sent, in 2^20 us units (wraps)
    BtAvrcp  rc;
    BtHostOps ops;
    uint8_t  cmdq[BT_CMDQ_BYTES];
    uint8_t  aclq[BT_ACLQ_BYTES];
    uint8_t  reasm[BT_L2_REASM];
    uint8_t  sdp[BT_SDP_SCRATCH];
    BtNowPlaying np;
    BtLe     le;
#ifdef DSPI_BT_DUO
    uint8_t  lead;           // BT_LEAD_*: the timing role on the link
    uint8_t  lead_addr[6];   // the device of BT_LEAD_EARLY
    struct BtDuo *duo;       // the splitter of two hosts (bt_duo.h). NULL: this host has the controller to itself
    uint16_t call_waits;     // calls and searches that had to wait for the other host's
    uint8_t  waited;         // BT_WAITED_*: one waits now
#endif
#ifdef DSPI_BT_SOURCE
    BtSrc    src;
#endif
} BtHost;

// Reconnect round and the initiator path after it (current_architecture.md "Bluetooth reconnect").
// AVDTP commands carry the phase as their transaction label.
enum { BT_INI_NONE = 0, BT_INI_PAGE, BT_INI_CANCEL, BT_INI_AUTH, BT_INI_NEXT, BT_INI_L2SIG, BT_INI_DISCOVER,
       BT_INI_CAPS, BT_INI_SETCONF, BT_INI_OPEN, BT_INI_L2MEDIA, BT_INI_WAIT,   // WAIT: for the retry tick
       BT_INI_START, BT_INI_SUSPEND, BT_INI_RECONF };   // source role: our Start, once the media channel is
                                                        // open; Suspend and Reconfigure for a new sample rate
#define BT_INI_SENT         0x08u    // the phase's packet is queued; clear: owed, sent when the queue takes it
#define BT_INI_ARG          0x07u    // PAGE, AUTH, NEXT: bond index; CANCEL: 1 when the incoming phone is the paged one
#define BT_INI(ph, arg)     ((uint8_t)((ph) << 4 | (arg)))
#define BT_INI_PH(v)        ((uint8_t)((v) >> 4))
#define BT_RETRY_ON         0x80u    // a bond in retry: paged again after the round, until it answers or runs out
#define BT_RETRY_OUT        0x40u    // the page out is that retry
#define BT_RETRY_QUIET      0x20u    // its last page timed out (a 0x0B elsewhere in the round takes the retry over)
// The window outlasts the phones' 20 to 32 s supervision timeouts (40.96 s ceiling). A timeout is
// charged its 3.2 s page too, so it gets 3 retries at most: bounded airtime when the phone is away.
#define BT_RETRY_WINDOW_S   40u
#define BT_RETRY_EXISTS_US  3000000u     // after 0x0B, which answers at once
#define BT_RETRY_EXISTS_S   3u
#define BT_RETRY_TIMEOUT_US 10000000u    // after a page timeout
#define BT_RETRY_TIMEOUT_S  13u

// Starts the configuration script. acl_len and acl_num as Read_Buffer_Size reported them; ops may be &h->ops.
void bt_host_init(BtHost *h, const BtHostOps *ops, uint8_t scan, uint16_t acl_len, uint16_t acl_num);
// Without BT_SCAN_PAGE wanted, a connection request that still arrives is rejected.
void bt_host_set_scan(BtHost *h, uint8_t scan);
#ifdef WL_SHARE_WIFI_STREAMS
// Write_Scan_Enable as sent. Inlined for bt_host_tx_due() in RAM.
static inline __attribute__((always_inline)) uint8_t bt_host_scan_out(const BtHost *h) {
    return wl_share_bt_scan_out(h->scan & (BT_SCAN_INQUIRY | BT_SCAN_PAGE), (h->scan & BT_SCAN_HELD) != 0);
}
// The written scan goes to 0 and a reconnect round stops; none starts while held. The wanted scan, the
// link and BLE stay as they are (bt_audio.c drops the link itself, wl_share_bt_drop()).
void bt_host_scan_hold(BtHost *h, bool on);
static inline __attribute__((always_inline)) bool bt_host_scan_held(const BtHost *h) { return (h->scan & BT_SCAN_HELD) != 0; }
#else
#define bt_host_scan_out(h) ((h)->scan)   // a macro keeps the RAM gate's code as it was
#endif
void bt_host_disconnect(BtHost *h);   // drops the link, if any, with one Disconnect until it is down
// The unit name changed: Write_Local_Name and the EIR go again through the command queue, if the
// controller already has them. Safe in any state; repeated calls before the sends coalesce.
void bt_host_rename(BtHost *h);
// The reconnect's clock: pages a bond in retry once its wait has passed; also how a local volume change
// and a moved sink delay reach the phone; also the BLE link's two timeouts. Call often (a 0.5 s jitter is fine).
void bt_host_tick(BtHost *h, uint32_t now_us);
// One HCI packet from the controller (event or ACL), received at now_us.
void bt_host_rx(BtHost *h, uint8_t type, const uint8_t *p, uint16_t n, uint32_t now_us);
// Next packet the credits allow: copied to out (cap bytes), its HCI type in *type. 0 when none.
uint16_t bt_host_tx(BtHost *h, uint8_t *out, uint16_t cap, uint8_t *type);
bool bt_host_tx_due(const BtHost *h);
// Queues the vendor Read Raw RSSI (0xFC48, dBm) for the phone's link once BT_RSSI_EVERY has passed, only while it is up and encrypted
// and nothing else waits for the command queue; the answer lands in rssi. Call often (0.5 s jitter is fine).
void bt_host_rssi_kick(BtHost *h, uint32_t now_us);

// Internal, between the bt_*.c files of the host.
bool bt_host_cmd(BtHost *h, uint16_t op, const uint8_t *p, uint8_t n);
#ifdef DSPI_BT_SOURCE
void bt_host_call(BtHost *h);         // pages the first bond once, when connectable and idle
void bt_host_round_stop(BtHost *h);   // ends a reconnect round, cancelling a page that is out
#endif
#ifdef DSPI_BT_DUO
// READY without a script of its own, for the second host on a controller the first has set up (bt_duo.c);
// the reconnect round starts as at a script's end.
void bt_host_ready(BtHost *h);
// Whether the host may start a call or search now; a refusal is noted in waited (bit) and counted once.
bool bt_host_may_call(BtHost *h, bool user, uint8_t bit);
void bt_host_call_lost(BtHost *h);   // the end of its call or search was never reported: as if nobody had answered
bool bt_duo_may_call(const struct BtDuo *d, const BtHost *h, bool user);   // bt_duo.c
bool bt_duo_other_plays(const struct BtDuo *d, const BtHost *h);
#endif
bool bt_host_secure(BtHost *h);   // true when the link is encrypted; else starts pairing
void bt_host_ini(BtHost *h, uint8_t ini);   // sets the reconnect phase and sends what it owes
uint8_t *bt_l2_alloc(BtHost *h, uint16_t cid, uint16_t n);   // payload space, NULL when full
void bt_l2_commit(BtHost *h, uint16_t n);                    // n <= the allocated length
void bt_l2_acl(BtHost *h, const uint8_t *p, uint16_t n);
void bt_l2_reset(BtHost *h);
void bt_l2_security(BtHost *h, bool ok);
void bt_l2_disconnect(BtHost *h, uint8_t idx);
int bt_l2_connect(BtHost *h, uint8_t role);   // our AVDTP or AVCTP Connection Request: 1 queued, 0 no room yet, -1 give up
void bt_sdp_rx(BtHost *h, uint8_t idx, const uint8_t *p, uint16_t n);
void bt_av_open(BtHost *h, uint8_t idx);
void bt_av_closed(BtHost *h, uint8_t idx);
void bt_av_rx(BtHost *h, uint8_t idx, const uint8_t *p, uint16_t n);
#ifdef DSPI_BT_APTX
void bt_av_media_drop(BtHost *h);   // L2CAP gave up a partial media PDU: a plain aptX stream lost bytes
#endif
void bt_av_reset(BtHost *h);
bool bt_av_send(BtHost *h);   // the AVDTP command of the reconnect phase; false when no room yet
void bt_av_kick(BtHost *h, uint32_t now_us);   // a delay report owed, or one the delay has moved away from
void bt_rc_open(BtHost *h, uint8_t idx);
void bt_rc_closed(BtHost *h, uint8_t idx);
void bt_rc_rx(BtHost *h, uint8_t idx, const uint8_t *p, uint16_t n);
void bt_rc_reset(BtHost *h);
void bt_rc_kick(BtHost *h, uint32_t now_us);   // owed replies, a local volume change, the AVCTP open fallback
// One BT_PT_* action as a pass-through press and release: 1 queued, 0 no queue room, -1 no AVCTP channel.
int bt_rc_pass(BtHost *h, uint8_t action);
// BT_PT_TOGGLE would send pause now: the phone's play status when it reports one, else a guess from the stream.
bool bt_rc_toggle_pauses(const BtHost *h);
// Track position at now_us (ms, clamped to a known length), BT_NP_UNKNOWN when the phone has given none.
uint32_t bt_rc_np_pos(const BtHost *h, uint32_t now_us);

// Absolute volume (0..127) and a level 0..top (0 silent, top 0 dB), linear in dB; each inverts the other.
uint8_t bt_rc_level(uint8_t vol, uint8_t top);
uint8_t bt_rc_vol(uint8_t level, uint8_t top);

#endif // BT_HOST_H
