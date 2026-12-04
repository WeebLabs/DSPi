/*
 * ap_recv.h: AirPlay 1 receiver core, stage 4 (SDK-free, flash only): RTSP session over net_tcp.c,
 * the Apple-Challenge signature and the AES key unwrap as sliced RSA work, and RTP arrival
 * statistics with a once-a-second proof of the key. No audio is decoded or played.
 * Design: "AirPlay receiver (stage 4)" in Documentation/current_architecture.md.
 */
#ifndef AP_RECV_H
#define AP_RECV_H

#include <stdbool.h>
#include <stdint.h>
#include "ap_aes.h"
#include "ap_rsa.h"
#include "net_tcp.h"

#define AP_PORT_RTSP     5000u
#define AP_PORT_AUDIO    6000u
#define AP_PORT_CONTROL  6001u
#define AP_PORT_TIMING   6002u
#define AP_LINE_MAX      512u    // one header or SDP line; also where a reply is built
#define AP_KEY_B64_MAX   352u    // a=rsaaeskey: 344 characters for RSA-2048
#define AP_CHAL_B64_MAX  32u     // Apple-Challenge: 24 characters for 16 bytes
#define AP_TX_BYTES      1024u   // TCP send buffer: the longest reply (OPTIONS with Apple-Response) is about 560 B
#define AP_BIG_BYTES     1536u   // large-frame buffer lent to the radio service
#define AP_GAP_BINS      6u      // arrival gaps: under 10, 20, 50, 100, 200 ms, and longer

// Session states. Values reach hosts (RADIO.AIRPLAY_STATUS): append only.
enum { AP_ST_IDLE = 0, AP_ST_CONNECTED, AP_ST_ANNOUNCED, AP_ST_SETUP, AP_ST_RECORD };
// Last error (RADIO.AIRPLAY_STATUS). Append only.
enum { AP_E_NONE = 0, AP_E_REQUEST, AP_E_METHOD, AP_E_STATE, AP_E_CHALLENGE, AP_E_KEY, AP_E_UNWRAP, AP_E_TX };

typedef struct {
    uint32_t packets, bytes, gaps;          // RTP on the audio port; gaps: sequence numbers never seen
    uint32_t max_gap_us;                    // longest time between two audio packets (pauses excluded)
    uint32_t worst_late_us;                 // worst arrival against the earliest-arrival line of RTP time
    uint16_t reorder, largest;              // reorder: a sequence number behind the newest
    uint16_t hist[AP_GAP_BINS];
    uint16_t control, timing, foreign;      // sync and timing packets (ignored); datagrams from others
    uint16_t proofs_ok, proofs_bad;         // decrypted ALAC headers that looked right, or did not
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

typedef struct {
    // Set by the owner before ap_recv_start().
    NetTcp        *tcp;
    const NetIf   *net;
    const ApRsaKey *key;
    uint32_t     (*now_us)(void);
    void         (*kick)(void);           // work for ap_recv_step() is waiting
    // RTSP intake
    uint8_t  rq, method, rflags, rsa_op;
    uint16_t line_len, chal_len, key_len;
    uint32_t body_left, cseq, t_first;
    bool     conn_first;                    // t_first holds this connection's first request
    char     line[AP_LINE_MAX];
    char     chal[AP_CHAL_B64_MAX];
    char     keyb64[AP_KEY_B64_MAX];
    uint8_t  iv[16], aes_key[16];
    bool     have_key, have_iv, key_ready, proof_owed;
    uint8_t  pad;
    // RTP
    uint16_t last_seq;
    bool     seq_valid, anchored;
    uint32_t last_us, ts0, t_anchor, t_rsa0, proof_due;
    int64_t  d_min;                         // earliest arrival minus RTP time since the anchor, us
    uint8_t  proof[16], proof_iv[16];
    ApRtpStats rtp;
    ApInfo   info;
    // Crypto
    ApRsa    rsa;
    ApAes128 aes;
    ap_limb  io[AP_IO_LIMBS];
    ApRsaWork work;
    // Buffers the owner hands on: TCP send buffer and the large-frame buffer.
    _Alignas(4) uint8_t tx[AP_TX_BYTES];
    _Alignas(4) uint8_t big[AP_BIG_BYTES];
} ApRecv;

// Clears the session (not the owner's fields) and listens on AP_PORT_RTSP in TCP slot 0.
void ap_recv_start(ApRecv *a);
// Stops listening (aborting any connection). The struct may be reused once this returns.
void ap_recv_stop(ApRecv *a);
// NetIf UDP datagram (small or large frame). Returns false when the port is not AirPlay's.
bool ap_recv_udp(ApRecv *a, const NetUdpRx *u);
// Background work: RSA slices, reply building, the key proof. Returns true when none is left.
bool ap_recv_step(ApRecv *a, uint32_t deadline_us);
bool ap_recv_busy(const ApRecv *a);

#endif // AP_RECV_H
