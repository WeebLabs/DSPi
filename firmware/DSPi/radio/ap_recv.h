/*
 * ap_recv.h: AirPlay 1 receiver core (SDK-free, flash only): RTSP over net_tcp.c, sliced RSA for the
 * Apple-Response and the key unwrap, and the RTP jitter ring with resends that the playout (ap_play.h) takes from.
 * Design: "AirPlay receiver (stage 4)" and "AirPlay jitter ring (stage 5)" in current_architecture.md.
 */
#ifndef AP_RECV_H
#define AP_RECV_H

#include <stdbool.h>
#include <stdint.h>
#include "alac_dec.h"
#include "ap_aes.h"
#include "ap_rsa.h"
#include "net_tcp.h"
#include "rate_win.h"

#define AP_PORT_RTSP     5000u
#define AP_PORT_AUDIO    6000u
#define AP_PORT_CONTROL  6001u
#define AP_PORT_TIMING   6002u
#define AP_LINE_MAX      384u    // one header or SDP line (a=rsaaeskey is 356); also where a reply is built
#define AP_KEY_B64_MAX   352u    // a=rsaaeskey: 344 characters for RSA-2048
#define AP_CHAL_B64_MAX  32u     // Apple-Challenge: 24 characters for 16 bytes
#define AP_TX_BYTES      768u    // TCP send buffer: the longest reply (OPTIONS with Apple-Response) is about 560 B
#define AP_BIG_BYTES     1536u   // large-frame buffer lent to the radio service
#define AP_GAP_BINS      6u      // arrival gaps: under 10, 20, 50, 100, 200 ms, and longer
#define AP_FRAMES        352u    // frames per ALAC packet
#define AP_IDX           64u     // sequence index of the ring (a power of two)
#define AP_WORST_PAY     1416u   // largest ALAC payload: a 352-frame stereo (CPE) escape packet, frame count included
#define AP_SPAN_MIN      4108u   // the largest record: no record crosses both span ends of a two-span ring
#define AP_LAT_DEFAULT_MS 250u   // the latency a stream gets with lat_ms 0, when the ring holds it
#define AP_HYP           7u      // hypothetical depths: 40, 60, 100, 150, 200, 250, 300 ms
#define AP_FILL_BINS     8u      // ring fill in packets: 0, 1, 2, 3-4, 5-8, 9-16, 17-32, more
#define AP_RESENDS       4u      // resend ranges in flight
#define AP_STEP_CAP_US   250u    // a step's deadline at most this far out (the job runs only with a 300 us budget)
#define AP_STEP_OVER_US  100u    // steps_over counts steps past this (hosts read it as "past 100 us")
enum { AP_UNIT_DEC = 0, AP_UNIT_PLAY, AP_UNIT_INTAKE, AP_UNIT_N };   // kinds of job unit

// Session states. Values reach hosts (RADIO.AIRPLAY_STATUS): append only.
enum { AP_ST_IDLE = 0, AP_ST_CONNECTED, AP_ST_ANNOUNCED, AP_ST_SETUP, AP_ST_RECORD };
// Last error (RADIO.AIRPLAY_STATUS). Append only.
enum { AP_E_NONE = 0, AP_E_REQUEST, AP_E_METHOD, AP_E_STATE, AP_E_CHALLENGE, AP_E_KEY, AP_E_UNWRAP, AP_E_TX, AP_E_BUSY,
       AP_E_FORMAT };
// Background unit kinds, for the worst step of each (RADIO.AIRPLAY_STREAM). Append only.
enum { AP_U_RSA = 0, AP_U_BEGIN, AP_U_REPLY, AP_U_PLAY, AP_U_AES, AP_U_COUNT };

typedef struct {
    uint32_t packets, bytes, gaps;          // RTP on the audio port; gaps: sequence numbers never seen
    uint32_t max_gap_us;                    // longest time between two audio packets (pauses excluded)
    uint32_t worst_late_us;                 // worst arrival against the earliest-arrival line of RTP time
    uint16_t reorder, largest;              // reorder: a sequence number behind the newest
    uint16_t hist[AP_GAP_BINS];
    uint16_t control, timing, foreign;      // control-port and timing-port packets; datagrams from others
    uint16_t proofs_ok, proofs_bad;         // once a second: a decrypted ALAC header that looked right, or did not
} ApRtpStats;

typedef struct {
    uint32_t peer;                          // the connection's address, host order
    uint32_t sign_us, unwrap_us;            // wall time of the last RSA operation of each kind
    uint32_t connect_us;                    // first request of a connection to the RECORD reply
    uint32_t discarded;                     // body bytes read and dropped (cover art and the like)
    uint16_t requests, bad, sessions, flushes;
    int16_t  volume_cdb;                    // SET_PARAMETER volume in 0.01 dB (-14400 is mute)
    uint16_t job_worst_us;                  // longest ap_recv_step() so far
    uint8_t  state, err;
} ApInfo;

// Stream counters (summed into the cumulative copy at each session end). Append only: hosts read them by index.
enum {
    AP_S_ARRIVED = 0, AP_S_STORED, AP_S_PLAYED, AP_S_MISSED, AP_S_UNDERRUNS, AP_S_LATE, AP_S_DUP, AP_S_OVERFLOW,
    AP_S_STALE, AP_S_DEC_LATE, AP_S_DECRYPTED, AP_S_RS_REQ, AP_S_RS_ASKED, AP_S_RS_GOT, AP_S_RS_USEFUL, AP_S_SYNC,
    AP_S_STARTS, AP_S_FILL0,
    AP_S_HYP_MISS0 = AP_S_FILL0 + AP_FILL_BINS,
    AP_S_HYP_EV0 = AP_S_HYP_MISS0 + AP_HYP,
    AP_S_COUNT = AP_S_HYP_EV0 + AP_HYP
};
// Extremes: longest underrun (packets), ring bytes and packets, sync lead (us), sender latency (frames).
enum { AP_X_RUN = 0, AP_X_BYTES, AP_X_PKTS, AP_X_LEAD, AP_X_SLAT, AP_X_COUNT };
typedef struct {
    uint32_t n[AP_S_COUNT];
    int32_t  max[AP_X_COUNT], min[AP_X_COUNT];   // INT32_MIN and INT32_MAX while unseen
    int32_t  ppm_x100;                           // sender clock against the board's, 0.01 ppm
} ApStreamStats;

typedef struct {
    uint16_t first, count;
    uint32_t sent_us;
    uint8_t  tries;                         // 0 owed, 1 sent once, 2 sent twice
} ApResend;

// Jitter ring. Records (arrival order): ApRec then the payload, padded to 4 bytes.
typedef struct {
    bool     on, playing, locked, ppm_ref;
    bool     warm;                           // locked once since SETUP: a restart's misses count from its start
    bool     hold;                           // no stream, or within AP_HOLD_US of start_t: arrival statistics wait
    uint16_t cap, head, tail, used;          // byte ring over ApRecv.u, then ApRecv.u2
    uint16_t seam;                           // ring offset where the span at u ends (cap with no u2)
    uint16_t idx[AP_IDX];                    // record offset by sequence number mod AP_IDX
    uint64_t have, dec;                      // slots holding a record, and those decrypted
    uint16_t play_seq, newest;               // next slot due; newest sequence number stored or seen
    bool     newest_ok, flush_ok;
    uint16_t flush_seq;                      // after FLUSH: older packets are stale
    uint32_t play_ts;                        // RTP time of play_seq
    uint32_t lat_us;                         // fixed latency of this stream
    uint32_t map_t, map_ts;                  // anchor: board time and RTP time of the stream's first packet
    int32_t  base;                           // timeline: the arrival floor, rising at most 200 ppm
    uint32_t base_t;
    uint32_t fell_us;                        // the floor's falls while it settles, summed: jitter, not clock
    uint16_t proc, raw;                      // next record to take in, and how many wait
    int32_t  ref_base;                       // ppm reference
    uint32_t ref_t, last_rx, start_t;
    uint16_t run;                            // current underrun length (packets)
    bool     run_on;
    uint8_t  hyp_miss_prev;                  // bit per depth: the last retired packet was missed
    uint16_t hyp_seq;                        // oldest packet not yet judged at the hypothetical depths
    uint8_t  hyp[AP_IDX];                    // best lateness per packet, 2 ms units, 0xFF none
    uint16_t dec_seq, dec_blk;               // packet being decrypted and blocks done
    bool     dec_busy;
    uint8_t  dec_iv[16];
    uint32_t proof_due;
    uint16_t gen;                            // counts stream starts: a new timeline
    ApResend rs[AP_RESENDS];
    uint16_t rs_seq;                         // our resend request sequence number
} ApStream;

typedef struct {
    // Set by the owner before ap_recv_start().
    NetTcp        *tcp;
    const NetIf   *net;
    const ApRsaKey *key;
    uint32_t     (*now_us)(void);
    void         (*kick)(void);           // work for ap_recv_step() is waiting
    // Sends a datagram from AP_PORT_CONTROL to the peer; false while the radio cannot take it.
    bool         (*send_ctl)(const uint8_t *p, uint16_t n, uint32_t ip, uint16_t port, const uint8_t mac[6]);
    uint8_t       *u;                     // shared region: RSA scratch until RECORD, then the ring
    uint16_t       u_cap;
    uint8_t       *u2;                    // a second span the ring runs on into (4-byte aligned), NULL for none
    uint16_t       u2_cap;                // used when both spans hold AP_SPAN_MIN and the total fits 16 bits
    uint16_t       lat_ms;                // fixed latency of the next stream, 0 for the ring's own default
    struct ApPlay *play;                  // the playout the job runs units of, NULL for none
    // RTSP intake
    uint8_t  rq, method, rflags, rsa_op;
    uint16_t line_len, chal_len, key_len;
    uint32_t body_left, cseq, t_first;
    bool     conn_first;                    // t_first holds this connection's first request
    uint8_t  rpart;                         // reply built in parts, one per step
    uint16_t ctl_port;                      // the peer's control port (SETUP Transport)
    uint8_t  peer_mac[6];
    char     line[AP_LINE_MAX];
    char     chal[AP_CHAL_B64_MAX];
    uint8_t  iv[16], aes_key[16];
    bool     have_key, have_iv, key_ready;
    bool     sess_live;                     // sess counts a session not yet added to cum
    bool     alac_ok, vol_new;              // ANNOUNCE gave a configuration we decode; SET_PARAMETER a volume
    AlacConfig alac;                        // from the ANNOUNCE fmtp line
    // RTP (stage 4 statistics)
    uint16_t last_seq;
    bool     seq_valid, anchored;
    bool     refuse;                        // this request gets 453: another source streams
    uint8_t  refused;                       // requests refused so (saturates)
    uint32_t last_us, ts0, t_anchor, t_rsa0;
    int64_t  d_min;                         // earliest arrival minus RTP time since the anchor, us
    ApRtpStats rtp;
    RateWin  rate;                          // audio payload bit/s (RTP header excluded), last whole second
    ApInfo   info;
    uint16_t unit_worst[AP_U_COUNT];
    uint16_t est_us[3];                     // last cost of each kind of job unit (AP_UNIT_*)
    uint32_t job_us, steps;                 // background time and steps since the last clear
    uint32_t steps_over;                    // steps past AP_STEP_OVER_US
    uint32_t flush_rq;                      // FLUSH RTP-Info seq, with bit 31 set when given
    ApStream st;
    ApStreamStats sess, cum;                // this (or the last) session, and every earlier one
    // Crypto
    ApRsa    rsa;
    ApAes128 aes;
    // Buffers the owner hands on: TCP send buffer and the large-frame buffer.
    _Alignas(4) uint8_t tx[AP_TX_BYTES];
    _Alignas(4) uint8_t big[AP_BIG_BYTES];
} ApRecv;

// RSA scratch at ApRecv.u until RECORD: the key text, the 256-byte block and the work.
typedef struct {
    ApRsaWork work;
    ap_limb   io[AP_IO_LIMBS];
    char      keyb64[AP_KEY_B64_MAX];
} ApRsaScratch;

// Clears the session (not the owner's fields) and listens on AP_PORT_RTSP in TCP slot 0. u must be
// 4-byte aligned and at least sizeof(ApRsaScratch); what lies past the scratch need is ring.
void ap_recv_start(ApRecv *a);
// After ap_recv_start(): an open connection on AP_PORT_RTSP that another listener accepted (the doorman,
// ap_door.h) becomes the session, with head (n bytes it took) as the first bytes of its first request.
void ap_recv_adopt(ApRecv *a, const uint8_t *head, uint16_t n);
// Stops listening (aborting any connection). The struct may be reused once this returns.
void ap_recv_stop(ApRecv *a);
// NetIf UDP datagram (small or large frame). Returns false when the port is not AirPlay's.
bool ap_recv_udp(ApRecv *a, const NetUdpRx *u);
// Background work: RSA slices, replies, resend requests, decryption, playout units. True when none is left.
bool ap_recv_step(ApRecv *a, uint32_t deadline_us);
bool ap_recv_busy(const ApRecv *a);
// A stream is arriving (from its first packet until FLUSH, TEARDOWN or 5 s without audio).
bool ap_recv_playing(const ApRecv *a);
// Supplied by the owner: true while another source streams. ANNOUNCE, SETUP and RECORD then get 453
// Not Enough Bandwidth, asked once per request before any key work.
bool ap_recv_source_busy(void);
// Supplied by the owner: the sender set its volume, 0.01 dB (-14400 is mute). From the job, at the reply.
void ap_recv_volume(int16_t cdb);
// True when timed work (a packet due, a resend) is waiting at now: the owner then kicks the job.
bool ap_recv_due(const ApRecv *a, uint32_t now);
// False only when ap_recv_due() is false at every time: no session timers. For RAM poll gates.
static inline __attribute__((always_inline)) bool ap_recv_timed(const ApRecv *a) {
    if (a->st.raw || a->st.playing) return true;
    for (unsigned i = 0; i < AP_RESENDS; i++)
        if (a->st.rs[i].count) return true;
    return false;
}
// With ap_recv_timed(): now when ap_recv_due() is true at now, else the first time it turns true
// (a short look-again time when only spent resends wait, which no timer ends).
uint32_t ap_recv_next_us(const ApRecv *a, uint32_t now);
// Zeroes every counter, the cumulative ones included.
void ap_recv_clear(ApRecv *a);
// The most latency the ring holds in worst packets (a set latency is clamped to it), and the latency a
// stream gets with lat_ms 0: AP_LAT_DEFAULT_MS, or the most when the ring is shorter.
uint16_t ap_recv_max_ms(const ApRecv *a);
uint16_t ap_recv_default_ms(const ApRecv *a);
// Ring capacity in use (or that a stream would get): the span at u plus any usable span at u2.
uint16_t ap_recv_ring_bytes(const ApRecv *a);
// Packets in the ring now.
uint16_t ap_recv_ring_pkts(const ApRecv *a);

// ---- the playout's side (ap_play.c), job and main loop ----
// The packet due next, decrypted, copied to dst with ALAC_PAD zero bytes after it: its length, and its
// RTP time in ts. 0 when it is not ready; -1 when it was dropped, ending at or before RTP time min_ts.
int ap_recv_take(ApRecv *a, uint8_t *dst, uint16_t cap, uint32_t min_ts, uint32_t *ts);
// The packet due next plays as silence: it is given up, held or not.
void ap_recv_giveup(ApRecv *a);
// RTP time of the packet due next.
static inline uint32_t ap_recv_next_ts(const ApRecv *a) { return a->st.play_ts; }
bool ap_recv_ready(const ApRecv *a);   // the packet due next is held and decrypted
// The stream's timeline: board time RTP time ts is due, and the RTP time due at board time t.
uint32_t ap_recv_due_of(const ApRecv *a, uint32_t ts);
uint32_t ap_recv_ts_at(const ApRecv *a, uint32_t t);
// The session's statistics (cum false) or every session's, the live one included (cum true).
void ap_recv_stats(const ApRecv *a, bool cum, ApStreamStats *out);

#endif // AP_RECV_H
