/*
 * ctrl_wire_test.c: UDP control framing against a stub dispatcher that records its calls.
 * Header parse, token reject, SET dedupe, BUSY retry, DISCOVER silence while disabled, the
 * reply cap for unauthenticated senders, the bad-token limiter, the peer and notifications,
 * open mode and the one network controller (claim, reclaim, IN_USE, takeover, BYE, lapse).
 */
#include <stdlib.h>
#include <string.h>

#include "ctrl_wire.h"
#include "test_util.h"

static uint32_t t_now;
static uint8_t  tx[600];
static uint16_t tx_len;
static int      tx_count;
static CtrlAddr tx_to;
static bool     tx_full;      // no packet buffer: tx_buf() returns NULL
static int      n_sets, n_gets, n_get_dones;
static uint8_t  set_status = 0x00;
static uint8_t  last_payload[600];
static uint16_t last_plen;
static uint8_t  reply_data[512];
static int      peer_on;
static uint8_t  note[8] = { 0x02, 0x01, 0x03, 0x04 };
static int      notes_pending, commits;
static int      resets;       // session_reset calls: the chunked transfer state was dropped

static uint8_t s_get(uint8_t bReq, uint16_t wValue, uint16_t wIndex, uint16_t wLength,
                     const uint8_t **resp, uint16_t *len) {
    (void)bReq; (void)wValue; (void)wIndex;
    n_gets++;
    for (unsigned i = 0; i < sizeof reply_data; i++) reply_data[i] = (uint8_t)i;
    *resp = reply_data;
    *len = wLength < 300 ? wLength : 300;
    return 0;
}
// STORE.ALL_PARAMS_CHUNK in miniature: offset 0 opens, a later offset must continue (else VC_ERR_STATE).
#define CHUNK_REQ   0x41u
#define ST_STATE    0x13u
static bool     chunk_open;
static uint16_t chunk_next;
static uint8_t s_set(uint8_t bReq, uint16_t wValue, uint16_t wIndex, const uint8_t *p, uint16_t n) {
    (void)wIndex;
    n_sets++;
    if (bReq == CHUNK_REQ) {
        if (wValue == 0) chunk_open = true;
        else if (!chunk_open || wValue != chunk_next) return ST_STATE;
        chunk_next = (uint16_t)(wValue + n);
    }
    memcpy(last_payload, p, n);
    last_plen = n;
    // A handler that reuses the packet buffer must not corrupt a small payload already copied out.
    memset(tx, 0xEE, sizeof tx);
    return set_status;
}
static void s_get_done(void) { n_get_dones++; }
// Placeholder serial, in the USB serial string's form: 16 upper-case hex characters, no NUL.
static const char SERIAL[] = "0123456789ABCDEF";
static void s_discover(uint8_t out[CTRL_WIRE_DISCOVER_LEN]) {
    memset(out, 0x5A, CTRL_WIRE_DISCOVER_LEN);
    memcpy(out + 48, SERIAL, 16);
}
static void s_peer(bool on) { peer_on += on ? 1 : -1; }
static uint16_t s_peek(uint8_t *out, uint16_t max) {
    if (!notes_pending || max < sizeof note) return 0;
    memcpy(out, note, sizeof note);
    return sizeof note;
}
static void s_commit(void) { notes_pending--; commits++; }
static void s_reset(void) { resets++; chunk_open = false; }
static uint8_t *s_tx_buf(void *ctx, uint16_t *cap) {
    (void)ctx;
    *cap = 572;
    return tx_full ? NULL : tx;
}
static bool s_tx_send(void *ctx, const CtrlAddr *to, uint16_t len) {
    (void)ctx;
    tx_len = len;
    tx_to = *to;
    tx_count++;
    return true;
}
static uint32_t s_now(void *ctx) { (void)ctx; return t_now; }

static const CtrlWireOps ops = { s_get, s_set, s_get_done, s_discover, s_peer, s_peek, s_commit, s_reset,
                                 s_tx_buf, s_tx_send, s_now };

static const uint8_t TOKEN[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
static const CtrlAddr A = { 0xC0A80105u, 50000, { 2, 0, 0, 0, 0, 1 } };
static const CtrlAddr B = { 0xC0A80106u, 50001, { 2, 0, 0, 0, 0, 2 } };

static uint16_t req(uint8_t *d, uint8_t type, uint16_t seq, const uint8_t *tok, uint8_t bReq,
                    uint16_t wv, uint16_t wi, uint16_t wl, const uint8_t *pl, uint16_t plen) {
    d[0] = 0xA5; d[1] = type; d[2] = (uint8_t)seq; d[3] = (uint8_t)(seq >> 8);
    memcpy(d + 4, tok ? tok : (const uint8_t[8]){ 0 }, 8);
    d[12] = bReq; d[13] = 0;
    d[14] = (uint8_t)wv; d[15] = (uint8_t)(wv >> 8);
    d[16] = (uint8_t)wi; d[17] = (uint8_t)(wi >> 8);
    d[18] = (uint8_t)wl; d[19] = (uint8_t)(wl >> 8);
    if (plen) memcpy(d + 20, pl, plen);
    return (uint16_t)(20 + plen);
}

// Sends one request in its own buffer, as the IP layer would (in place in tx: the worst case).
static int xsend(CtrlWire *w, const CtrlAddr *from, bool bcast, uint8_t type, uint16_t seq, const uint8_t *tok,
                uint16_t wl, const uint8_t *pl, uint16_t plen) {
    int before = tx_count;
    uint16_t n = req(tx, type, seq, tok, 0x14, 0x0007, 0x0102, wl, pl, plen);
    ctrl_wire_rx(w, &ops, NULL, from, bcast, tx, n);
    return tx_count - before;
}

static uint8_t rstatus(void) { return tx[4]; }
static uint16_t rlen(void) { return (uint16_t)(tx[6] | (tx[7] << 8)); }

static void fresh(CtrlWire *w, bool enabled, const uint8_t *tok) {
    ctrl_wire_init(w);
    ctrl_wire_config(w, &ops, enabled, false, 0, tok);
    n_sets = n_gets = n_get_dones = commits = resets = 0;
    set_status = 0;
    tx_full = false;
    peer_on = 0;
    notes_pending = 0;
    chunk_open = false;
}

static void test_parse_and_get(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    CHECK(w.port == CTRL_WIRE_PORT_DEFAULT, "port 0 means the default");
    CHECK(xsend(&w, &A, false, CW_GET, 0x1234, TOKEN, 16, NULL, 0) == 1, "GET answered");
    CHECK(tx[0] == 0xA5 && tx[1] == 0x82 && tx[2] == 0x34 && tx[3] == 0x12 && rstatus() == 0 && rlen() == 16 &&
          tx_len == 24, "GET reply header");
    CHECK(tx[8] == 0 && tx[8 + 15] == 15, "GET reply payload");
    CHECK(n_gets == 1 && n_get_dones == 1 && tx_to.ip == A.ip && tx_to.port == A.port && tx_to.mac[5] == 1,
          "GET dispatched once, reply to sender");
    // wLength 0 or above the chunk cap is capped at CTRL_WIRE_CHUNK_MAX.
    xsend(&w, &A, false, CW_GET, 2, TOKEN, 0, NULL, 0);
    CHECK(rlen() == 300, "GET wLength 0 capped by the stub only");
    // Malformed: short, bad sync, unknown type, broadcast GET, GET with a payload.
    int ran = n_gets;
    uint8_t d[64];
    uint16_t n = req(d, CW_GET, 3, TOKEN, 0x14, 0, 0, 0, NULL, 0);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, 19);
    d[0] = 0x5A;
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    d[0] = 0xA5; d[1] = 0x03;
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(n_gets == ran && w.st.malformed == 3, "short, bad sync and unknown type dropped silently");
    CHECK(xsend(&w, &A, true, CW_GET, 4, TOKEN, 8, NULL, 0) == 0 && n_gets == ran, "broadcast GET ignored");
    uint8_t one = 1;
    CHECK(xsend(&w, &A, false, CW_GET, 5, TOKEN, 1, &one, 1) == 1 && rstatus() == 0x07 && n_gets == ran,
          "GET with a payload is a frame error");
}

static void test_token(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    uint8_t bad[8];
    memcpy(bad, TOKEN, 8);
    bad[7] ^= 0x80;
    CHECK(xsend(&w, &A, false, CW_GET, 1, bad, 8, NULL, 0) == 1 && rstatus() == 0x08 && rlen() == 0 &&
          tx_len == 8 && n_gets == 0, "wrong token: AUTH, nothing run, 8-byte reply");
    CHECK(xsend(&w, &A, false, CW_SET, 2, NULL, 0, NULL, 0) == 1 && rstatus() == 0x08 && n_sets == 0,
          "zero token rejected");
    fresh(&w, true, NULL);
    CHECK(xsend(&w, &A, false, CW_GET, 1, NULL, 8, NULL, 0) == 1 && rstatus() == 0x08 && n_gets == 0,
          "no provisioned token: a zero token does not match");
    CHECK(ctrl_wire_token_eq(TOKEN, TOKEN, 8) && !ctrl_wire_token_eq(TOKEN, bad, 8), "compare");
}

static void test_disabled(void) {
    CtrlWire w;
    fresh(&w, false, TOKEN);
    CHECK(xsend(&w, &A, true, CW_DISCOVER, 1, NULL, 0, NULL, 0) == 0, "DISCOVER silent while disabled");
    CHECK(xsend(&w, &A, false, CW_GET, 2, NULL, 8, NULL, 0) == 0, "bad token silent while disabled");
    CHECK(xsend(&w, &A, false, CW_GET, 3, TOKEN, 8, NULL, 0) == 1 && rstatus() == 0x09 && n_gets == 0,
          "token holder learns DISABLED");
    ctrl_wire_config(&w, &ops, true, false, 0, TOKEN);
    CHECK(xsend(&w, &A, true, CW_DISCOVER, 4, NULL, 0, NULL, 0) == 1 && tx[1] == 0x90 && rlen() == 97 &&
          tx_len == CTRL_WIRE_REPLY_HDR + 97u, "DISCOVER answered while enabled, 97 B payload");
    // A host that knows only the 48 B layout reads the first 48 bytes: same fields at the same offsets.
    const uint8_t *p = tx + CTRL_WIRE_REPLY_HDR;
    CHECK(CTRL_WIRE_VERSION == 1u && p[0] == 1 && p[1] == 0x5A && p[7] == 3 &&
          (p[14] | p[15] << 8) == CTRL_WIRE_PORT_DEFAULT && p[16] == 0x5A && p[47] == 0x5A,
          "old host: wire version 1 and the 48 B fields unchanged");
    CHECK(memcmp(p + 48, SERIAL, 16) == 0, "new host: serial at 48, 16 ASCII characters");
    CHECK(p[64] == 0 && p[65] == 0 && p[96] == 0, "holder tail: not open, not held, zero ID and name");
}

static void test_reply_cap(void) {
    // Every reply an unauthenticated sender can cause is at most the DISCOVER size.
    CtrlWire w;
    fresh(&w, true, TOKEN);
    uint8_t bad[8] = { 9 };
    int max = 0;
    for (int t = 0; t < 4; t++) {
        uint8_t type = (const uint8_t[]){ CW_SET, CW_GET, CW_DISCOVER, CW_HELLO }[t];
        tx_len = 0;
        xsend(&w, &B, false, type, (uint16_t)t, bad, 0, NULL, 0);
        if (tx_len > max) max = tx_len;
    }
    CHECK(max == CTRL_WIRE_REPLY_HDR + CTRL_WIRE_DISCOVER_LEN, "unauthenticated replies capped at %d", max);
    CHECK(n_gets == 0 && n_sets == 0 && peer_on == 0, "nothing run, no peer");
}

static void test_dedupe_and_busy(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    uint8_t p[4] = { 1, 2, 3, 4 };
    xsend(&w, &A, false, CW_SET, 10, TOKEN, 4, p, 4);
    CHECK(n_sets == 1 && rstatus() == 0 && tx[1] == 0x81 && last_plen == 4 && last_payload[3] == 4,
          "SET ran, payload copied before the buffer was reused");
    xsend(&w, &A, false, CW_SET, 10, TOKEN, 4, p, 4);
    CHECK(n_sets == 1 && rstatus() == 0 && w.st.dedupe == 1, "repeated SET answered from the saved status");
    CHECK(xsend(&w, &B, false, CW_SET, 10, TOKEN, 4, p, 4) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE &&
          n_sets == 1 && w.st.dedupe == 1, "another client's SET is IN_USE, never a duplicate");
    xsend(&w, &A, false, CW_BYE, 9, TOKEN, 0, NULL, 0);
    xsend(&w, &B, false, CW_SET, 10, TOKEN, 4, p, 4);
    CHECK(n_sets == 2 && rstatus() == 0, "same sequence from another address runs once A has released");
    xsend(&w, &B, false, CW_BYE, 9, TOKEN, 0, NULL, 0);
    set_status = 0x16;
    xsend(&w, &A, false, CW_SET, 11, TOKEN, 4, p, 4);
    xsend(&w, &A, false, CW_SET, 11, TOKEN, 4, p, 4);
    CHECK(n_sets == 3 && rstatus() == 0x16, "a refusal is saved too");
    // BUSY is not saved: the retry with the same sequence runs.
    set_status = 0x01;
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    CHECK(n_sets == 4 && rstatus() == 0x01, "BUSY reported");
    set_status = 0x17;
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    set_status = 0;
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    CHECK(n_sets == 6 && rstatus() == 0, "BUSY retries run until done");
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    CHECK(n_sets == 6, "then deduplicated");
    // wLength must match the payload; a payload above the chunk cap is OVERSIZE.
    xsend(&w, &A, false, CW_SET, 13, TOKEN, 5, p, 4);
    CHECK(n_sets == 6 && rstatus() == 0x07, "length mismatch is a frame error");
    static uint8_t big[CTRL_WIRE_CHUNK_MAX + 1];
    uint8_t d[600];
    uint16_t n = req(d, CW_SET, 14, TOKEN, 0x41, 0, 0x0200, sizeof big, big, sizeof big);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(n_sets == 6 && rstatus() == 0x06, "oversize SET refused");
    // A large (chunk) payload is passed in place, not truncated.
    n = req(d, CW_SET, 15, TOKEN, 0x41, 0, 0x0200, 512, big, 512);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(n_sets == 7 && last_plen == 512, "512-byte chunk SET dispatched whole");
    // A switch-off and on forgets the saved SET.
    ctrl_wire_config(&w, &ops, false, false, 0, TOKEN);
    ctrl_wire_config(&w, &ops, true, false, 0, TOKEN);
    xsend(&w, &A, false, CW_SET, 12, TOKEN, 4, p, 4);
    CHECK(n_sets == 8, "config change clears the dedupe record");
    // No packet buffer: the SET still runs once, the reply is lost, the retry is deduplicated.
    tx_full = true;
    xsend(&w, &A, false, CW_SET, 20, TOKEN, 4, p, 4);
    tx_full = false;
    CHECK(n_sets == 9 && w.st.tx_lost == 1, "reply lost");
    xsend(&w, &A, false, CW_SET, 20, TOKEN, 4, p, 4);
    CHECK(n_sets == 9 && rstatus() == 0, "retry after a lost reply does not run twice");
}

static void test_limiter(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    t_now = 1000;
    uint8_t bad[8] = { 7 };
    int replies = 0;
    for (int i = 0; i < 20; i++) replies += xsend(&w, &A, false, CW_GET, (uint16_t)i, bad, 8, NULL, 0);
    CHECK(replies == CTRL_WIRE_LIMIT_BAD && w.st.limited == 20 - CTRL_WIRE_LIMIT_BAD, "8 bad tokens per window");
    CHECK(xsend(&w, &A, false, CW_GET, 99, TOKEN, 8, NULL, 0) == 1 && n_gets == 1 && rstatus() == 0,
          "valid token from a limited address served at once");
    uint8_t p[2] = { 1, 2 };
    CHECK(xsend(&w, &A, false, CW_SET, 98, TOKEN, 2, p, 2) == 1 && n_sets == 1 && rstatus() == 0,
          "valid SET from a limited address served");
    CHECK(xsend(&w, &A, false, CW_GET, 97, bad, 8, NULL, 0) == 0 && w.st.limited == 20 - CTRL_WIRE_LIMIT_BAD + 1,
          "a valid request does not reset the limit");
    xsend(&w, &A, false, CW_BYE, 96, TOKEN, 0, NULL, 0);
    CHECK(xsend(&w, &B, false, CW_GET, 100, TOKEN, 8, NULL, 0) == 1 && n_gets == 2, "other addresses unaffected");
    xsend(&w, &B, false, CW_BYE, 95, TOKEN, 0, NULL, 0);
    // Many spoofed addresses: four slots, then one shared bucket.
    int allowed = 0;
    for (uint32_t ip = 1; ip <= 40; ip++) {
        CtrlAddr x = A;
        x.ip = 0x0A000000u + ip;
        for (int k = 0; k < 4; k++) allowed += xsend(&w, &x, false, CW_GET, (uint16_t)k, bad, 8, NULL, 0);
    }
    CHECK(allowed <= (int)(CTRL_WIRE_LIMIT_SLOTS * CTRL_WIRE_LIMIT_BAD + CTRL_WIRE_LIMIT_BAD),
          "AUTH replies per window bounded (%d)", allowed);
    // Slots and shared bucket all saturated: a token holder in a slot, or in the bucket, still gets in.
    CHECK(xsend(&w, &A, false, CW_GET, 102, TOKEN, 8, NULL, 0) == 1 && n_gets == 3, "slot holder served");
    xsend(&w, &A, false, CW_BYE, 94, TOKEN, 0, NULL, 0);
    CtrlAddr c = B;
    c.ip = 0xC0A801F0u;
    CHECK(xsend(&w, &c, false, CW_GET, 103, bad, 8, NULL, 0) == 0, "bucket saturated: bad token from a new address muted");
    CHECK(xsend(&w, &c, false, CW_GET, 104, TOKEN, 8, NULL, 0) == 1 && n_gets == 4 && rstatus() == 0 &&
          tx_to.ip == c.ip, "valid token from a bucket address served");
    t_now += CTRL_WIRE_LIMIT_US;
    CHECK(xsend(&w, &A, false, CW_GET, 101, bad, 8, NULL, 0) == 1 && rstatus() == 0x08, "the next window answers AUTH again");
}

// While disabled a valid token still learns DISABLED after a bad burst; bad tokens stay silent.
static void test_limiter_disabled(void) {
    CtrlWire w;
    fresh(&w, false, TOKEN);
    t_now = 1000;
    uint8_t bad[8] = { 3 };
    int replies = 0;
    for (int i = 0; i < 20; i++) replies += xsend(&w, &A, false, CW_GET, (uint16_t)i, bad, 8, NULL, 0);
    CHECK(replies == 0, "bad tokens silent while disabled");
    CHECK(xsend(&w, &A, false, CW_GET, 50, TOKEN, 8, NULL, 0) == 1 && rstatus() == 0x09 && n_gets == 0,
          "token holder learns DISABLED after a bad burst");
}

static void test_peer(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    t_now = 5000000;
    notes_pending = 2;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(commits == 0, "no peer, no notification");
    CHECK(xsend(&w, &A, false, CW_HELLO, 1, TOKEN, 0, NULL, 0) == 1 && tx[1] == 0xA0 && rstatus() == 0 &&
          peer_on == 1 && w.has_peer, "HELLO registers the peer");
    int before = tx_count;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(tx_count == before + 1 && tx[0] == 0xA5 && tx[1] == 0x40 && tx[4] == 8 && tx[5] == 0 && tx_len == 14 &&
          tx[6] == 0x02 && tx_to.ip == A.ip && commits == 1, "one notification per poll, 6-byte header");
    tx_full = true;
    ctrl_wire_poll(&w, &ops, NULL);
    tx_full = false;
    CHECK(commits == 1, "no buffer: kept for the next poll");
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(commits == 2, "sent once the buffer is free");
    // A legacy HELLO from another address is refused while A holds; once A says BYE, B is the peer.
    xsend(&w, &B, false, CW_HELLO, 2, TOKEN, 0, NULL, 0);
    CHECK(rstatus() == CTRL_WIRE_ST_IN_USE && w.peer.ip == A.ip && peer_on == 1, "legacy HELLO from another client: IN_USE");
    xsend(&w, &A, false, CW_BYE, 3, TOKEN, 0, NULL, 0);
    xsend(&w, &B, false, CW_HELLO, 4, TOKEN, 0, NULL, 0);
    CHECK(rstatus() == 0 && w.peer.ip == B.ip && peer_on == 1, "after BYE the next HELLO claims with a fresh consumer");
    t_now += CTRL_WIRE_PEER_US - 1;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(w.has_peer, "alive just before 10 s");
    t_now += 1;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(!w.has_peer && peer_on == 0, "expires 10 s after its last request");
    // A bad-token HELLO registers nothing.
    uint8_t bad[8] = { 1 };
    xsend(&w, &A, false, CW_HELLO, 3, bad, 0, NULL, 0);
    CHECK(!w.has_peer && peer_on == 0, "bad HELLO ignored");
}

// ---- open mode and the one network controller ----

static const CtrlAddr C = { 0xC0A80107u, 50002, { 2, 0, 0, 0, 0, 3 } };

// HELLO payload: ID (every byte id), name, flags.
static uint16_t hello_pl(uint8_t *pl, uint8_t id, const char *name, bool take) {
    memset(pl, 0, CTRL_WIRE_HELLO_LEN);
    memset(pl, id, CTRL_WIRE_ID_LEN);
    memcpy(pl + CTRL_WIRE_ID_LEN, name, strlen(name));
    pl[CTRL_WIRE_ID_LEN + CTRL_WIRE_NAME_LEN] = take ? 1 : 0;
    return CTRL_WIRE_HELLO_LEN;
}

static int hello(CtrlWire *w, const CtrlAddr *from, uint16_t seq, const uint8_t *tok, uint8_t id, const char *name,
                 bool take) {
    uint8_t pl[CTRL_WIRE_HELLO_LEN];
    uint16_t n = hello_pl(pl, id, name, take);
    return xsend(w, from, false, CW_HELLO, seq, tok, n, pl, n);
}

static bool name_is(const uint8_t *p, const char *name) {
    uint8_t want[CTRL_WIRE_NAME_LEN] = { 0 };
    memcpy(want, name, strlen(name));
    return memcmp(p, want, sizeof want) == 0;
}

static void test_open_mode(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    ctrl_wire_config(&w, &ops, true, true, 0, TOKEN);
    uint8_t bad[8] = { 0x42 };
    CHECK(xsend(&w, &A, false, CW_GET, 1, NULL, 8, NULL, 0) == 1 && rstatus() == 0 && n_gets == 1,
          "open: zero token accepted");
    CHECK(xsend(&w, &A, false, CW_GET, 2, bad, 8, NULL, 0) == 1 && rstatus() == 0 && n_gets == 2,
          "open: any token accepted");
    for (int i = 0; i < 20; i++) xsend(&w, &A, false, CW_GET, (uint16_t)(10 + i), bad, 8, NULL, 0);
    CHECK(n_gets == 22 && w.st.auth == 0 && w.st.limited == 0, "open: the bad-token limiter does not apply");
    xsend(&w, &C, true, CW_DISCOVER, 3, NULL, 0, NULL, 0);
    CHECK((tx[CTRL_WIRE_REPLY_HDR + 64] & 3) == 3, "DISCOVER: open and held");
    CHECK(tx[CTRL_WIRE_REPLY_HDR + 7] == 2, "DISCOVER byte 7 in open mode: token not required, one provisioned");
    ctrl_wire_config(&w, &ops, true, false, 0, TOKEN);
    CHECK(!w.has_peer, "open mode change drops the holder");
    CHECK(xsend(&w, &A, false, CW_GET, 4, bad, 8, NULL, 0) == 1 && rstatus() == 0x08 && n_gets == 22,
          "open off: bad token gets AUTH again");
    CHECK(xsend(&w, &A, false, CW_GET, 5, NULL, 8, NULL, 0) == 1 && rstatus() == 0x08, "open off: zero token AUTH");
    xsend(&w, &C, true, CW_DISCOVER, 6, NULL, 0, NULL, 0);
    CHECK((tx[CTRL_WIRE_REPLY_HDR + 64] & 1) == 0 && tx[CTRL_WIRE_REPLY_HDR + 7] == 3,
          "DISCOVER: open bit clear, byte 7 back to token required and provisioned");
    // Open with no token provisioned; open while disabled is still invisible.
    ctrl_wire_config(&w, &ops, true, true, 0, NULL);
    CHECK(xsend(&w, &A, false, CW_GET, 7, NULL, 8, NULL, 0) == 1 && rstatus() == 0, "open with no token provisioned");
    xsend(&w, &C, true, CW_DISCOVER, 9, NULL, 0, NULL, 0);
    CHECK(tx[CTRL_WIRE_REPLY_HDR + 7] == 0, "DISCOVER byte 7, open with no token: neither bit");
    ctrl_wire_config(&w, &ops, false, true, 0, TOKEN);
    CHECK(xsend(&w, &A, false, CW_GET, 8, bad, 8, NULL, 0) == 0, "open but disabled: a bad token is still silent");
}

static void test_claim_and_reclaim(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    t_now = 1000;
    CHECK(hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false) == 1 && rstatus() == 0 && w.has_peer && peer_on == 1 &&
          w.hst.claims == 1 && name_is(w.holder_name, "Alpha") && w.holder_id[0] == 0x11, "HELLO claims when free");
    int r0 = resets;
    CHECK(hello(&w, &A, 2, TOKEN, 0x11, "Alpha", false) == 1 && rstatus() == 0 && resets == r0 && w.hst.claims == 1,
          "the holder's repeat HELLO keeps its transfer state");
    CtrlAddr a2 = A;
    a2.port = 50099;
    CHECK(hello(&w, &a2, 3, TOKEN, 0x11, "Alpha", false) == 1 && rstatus() == 0 && w.peer.port == 50099 &&
          w.hst.reclaims == 1 && !w.taken_owed && resets == r0 + 1 && peer_on == 1, "same ID from a new port reclaims");
    CHECK(xsend(&w, &A, false, CW_GET, 4, TOKEN, 8, NULL, 0) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE,
          "the old port is no longer the holder");
    // A zero ID never reclaims: an anonymous client is its address.
    fresh(&w, true, TOKEN);
    hello(&w, &A, 5, TOKEN, 0, "", false);
    CHECK(hello(&w, &B, 6, TOKEN, 0, "", false) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE && w.peer.ip == A.ip,
          "zero IDs do not match each other");
}

static void test_in_use(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false);
    uint8_t p[2] = { 1, 2 };
    CHECK(xsend(&w, &B, false, CW_GET, 2, TOKEN, 8, NULL, 0) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE && rlen() == 0 &&
          n_gets == 0, "other client's GET: IN_USE, not run");
    CHECK(xsend(&w, &B, false, CW_SET, 3, TOKEN, 2, p, 2) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE && n_sets == 0,
          "other client's SET: IN_USE, not run");
    CHECK(hello(&w, &B, 4, TOKEN, 0x22, "Bravo", false) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE &&
          rlen() == CTRL_WIRE_NAME_LEN && name_is(tx + CTRL_WIRE_REPLY_HDR, "Alpha"),
          "HELLO without take: IN_USE carrying the holder's name");
    CHECK(w.hst.in_use == 3 && w.peer.ip == A.ip && name_is(w.holder_name, "Alpha"), "holder unchanged");
    notes_pending = 1;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(commits == 1 && tx_to.ip == A.ip, "notifications go to the holder only");
    // A malformed HELLO payload is a frame error, and the payload bytes past 33 are ignored.
    uint8_t pl[40];
    CHECK(xsend(&w, &B, false, CW_HELLO, 5, TOKEN, 5, pl, 5) == 1 && rstatus() == 0x07, "short HELLO payload: frame error");
    hello_pl(pl, 0x11, "Alpha2", false);
    CHECK(xsend(&w, &A, false, CW_HELLO, 6, TOKEN, 40, pl, 40) == 1 && rstatus() == 0 && name_is(w.holder_name, "Alpha2"),
          "longer HELLO payload accepted; the holder may rename itself");
}

static int sent_to(const CtrlAddr *a, int *n) { return tx_to.ip == a->ip && tx_to.port == a->port ? ++*n : *n; }

static void test_takeover(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    t_now = 2000;
    hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false);
    int r0 = resets;
    CHECK(hello(&w, &B, 2, TOKEN, 0x22, "Bravo", true) == 1 && rstatus() == 0 && w.peer.ip == B.ip &&
          w.hst.takeovers == 1 && w.taken_owed && resets == r0 + 1 && peer_on == 1, "take: B holds at once");
    notes_pending = 3;
    int to_a = 0, before = tx_count;
    ctrl_wire_poll(&w, &ops, NULL);
    sent_to(&A, &to_a);
    CHECK(tx_count == before + 1 && to_a == 1 && tx[0] == 0xA5 && tx[1] == CW_TAKEN && tx[4] == 24 && tx[5] == 0 &&
          tx_len == 30 && name_is(tx + 6, "Bravo") && commits == 0, "one control-taken notice to A, carrying B's name");
    for (int i = 0; i < 4; i++) {
        ctrl_wire_poll(&w, &ops, NULL);
        sent_to(&A, &to_a);
    }
    CHECK(to_a == 1 && commits == 3 && w.hst.taken_sent == 1 && tx_to.ip == B.ip, "exactly one notice; notifications to B");
    CHECK(xsend(&w, &A, false, CW_GET, 3, TOKEN, 8, NULL, 0) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE && n_gets == 0,
          "the old holder's GET: IN_USE");
    CHECK(hello(&w, &A, 4, TOKEN, 0x11, "Alpha", false) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE &&
          name_is(tx + CTRL_WIRE_REPLY_HDR, "Bravo") && w.peer.ip == B.ip, "the old holder's HELLO: IN_USE, never restored");
    CHECK(xsend(&w, &A, false, CW_BYE, 5, TOKEN, 0, NULL, 0) == 1 && rstatus() == 0 && w.has_peer && w.peer.ip == B.ip &&
          w.hst.releases == 0, "BYE from a non-holder: answered, no effect");
    // BYE from the holder releases; A then claims without taking.
    r0 = resets;
    CHECK(xsend(&w, &B, false, CW_BYE, 6, TOKEN, 0, NULL, 0) == 1 && rstatus() == 0 && !w.has_peer && peer_on == 0 &&
          w.hst.releases == 1 && resets == r0 + 1, "BYE releases at once");
    CHECK(hello(&w, &A, 7, TOKEN, 0x11, "Alpha", false) == 1 && rstatus() == 0 && w.peer.ip == A.ip, "A reclaims after BYE");
}

static void test_double_takeover(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false);
    hello(&w, &B, 2, TOKEN, 0x22, "Bravo", true);
    int to_a = 0, to_b = 0;
    ctrl_wire_poll(&w, &ops, NULL);
    sent_to(&A, &to_a);
    hello(&w, &C, 3, TOKEN, 0x33, "Charlie", true);
    ctrl_wire_poll(&w, &ops, NULL);
    sent_to(&B, &to_b);
    CHECK(to_a == 1 && to_b == 1 && name_is(tx + 6, "Charlie") && w.peer.ip == C.ip && w.hst.takeovers == 2,
          "two takeovers: each displaced holder notified once");
    // Back to back with no poll between: the notice owed is the latest displaced holder's.
    fresh(&w, true, TOKEN);
    hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false);
    hello(&w, &B, 2, TOKEN, 0x22, "Bravo", true);
    hello(&w, &C, 3, TOKEN, 0x33, "Charlie", true);
    int before = tx_count;
    to_b = 0;
    ctrl_wire_poll(&w, &ops, NULL);
    sent_to(&B, &to_b);
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(tx_count == before + 1 && to_b == 1 && w.peer.ip == C.ip, "no poll between: B notified, A learns by IN_USE");
    CHECK(xsend(&w, &A, false, CW_GET, 4, TOKEN, 8, NULL, 0) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE, "A refused");
    // A notice still owed when the new holder leaves at once is still sent.
    fresh(&w, true, TOKEN);
    hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false);
    hello(&w, &B, 2, TOKEN, 0x22, "Bravo", true);
    xsend(&w, &B, false, CW_BYE, 3, TOKEN, 0, NULL, 0);
    to_a = 0;
    ctrl_wire_poll(&w, &ops, NULL);
    sent_to(&A, &to_a);
    CHECK(to_a == 1 && tx[1] == CW_TAKEN && !w.taken_owed, "owed notice survives a release");
    // Link loss drops an owed notice with the holder.
    hello(&w, &C, 4, TOKEN, 0x33, "Charlie", true);
    ctrl_wire_drop_peer(&w, &ops);
    CHECK(!w.has_peer && !w.taken_owed, "drop_peer clears the holder and any owed notice");
}

static void test_lapse_wrap(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    t_now = 0xFFFFFFFFu - 3000000u;   // the 10 s window crosses the 32-bit microsecond wrap
    hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false);
    t_now += CTRL_WIRE_PEER_US - 1;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(w.has_peer && t_now < 0x80000000u, "held just before 10 s, across the wrap");
    CHECK(xsend(&w, &B, false, CW_GET, 2, TOKEN, 8, NULL, 0) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE, "still in use");
    int r0 = resets;
    t_now += 1;
    ctrl_wire_poll(&w, &ops, NULL);
    CHECK(!w.has_peer && peer_on == 0 && w.hst.lapses == 1 && resets == r0 + 1, "lapses at 10 s, across the wrap");
    CHECK(xsend(&w, &B, false, CW_GET, 3, TOKEN, 8, NULL, 0) == 1 && rstatus() == 0 && w.peer.ip == B.ip, "B claims");
    // A request finds the lapse before the poll does.
    fresh(&w, true, TOKEN);
    t_now = 0xFFFFFFFFu - 1000u;
    hello(&w, &A, 4, TOKEN, 0x11, "Alpha", false);
    t_now += CTRL_WIRE_PEER_US;
    CHECK(hello(&w, &B, 5, TOKEN, 0x22, "Bravo", false) == 1 && rstatus() == 0 && w.peer.ip == B.ip &&
          w.hst.lapses == 1 && !w.taken_owed, "lapse seen by the next request; no notice");
    // Requests keep the holder: 30 s of traffic, a request every 9 s.
    for (int i = 0; i < 4; i++) {
        t_now += 9000000u;
        xsend(&w, &B, false, CW_GET, (uint16_t)(6 + i), TOKEN, 8, NULL, 0);
        ctrl_wire_poll(&w, &ops, NULL);
    }
    CHECK(w.has_peer && w.peer.ip == B.ip && w.hst.lapses == 1, "requests keep the holder alive");
}

static void test_chunk_takeover(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    static uint8_t blk[512];
    uint8_t d[600];
    uint16_t n = req(d, CW_SET, 1, TOKEN, CHUNK_REQ, 0, 0x0200, 512, blk, 512);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(rstatus() == 0 && chunk_open && w.peer.ip == A.ip && w.hst.claims == 1, "A's chunk 0 claims and opens");
    n = req(d, CW_SET, 2, TOKEN, CHUNK_REQ, 512, 0x0200, 512, blk, 512);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(rstatus() == 0 && chunk_next == 1024, "A continues");
    hello(&w, &B, 3, TOKEN, 0x22, "Bravo", true);
    CHECK(!chunk_open, "takeover discards the chunk session");
    int s0 = n_sets;
    n = req(d, CW_SET, 2, TOKEN, CHUNK_REQ, 512, 0x0200, 512, blk, 512);
    ctrl_wire_rx(&w, &ops, NULL, &A, false, d, n);
    CHECK(rstatus() == CTRL_WIRE_ST_IN_USE && n_sets == s0, "A's stale retransmit: IN_USE, not run");
    n = req(d, CW_SET, 4, TOKEN, CHUNK_REQ, 1024, 0x0200, 512, blk, 512);
    ctrl_wire_rx(&w, &ops, NULL, &B, false, d, n);
    CHECK(rstatus() == ST_STATE, "B cannot continue A's transfer");
    n = req(d, CW_SET, 5, TOKEN, CHUNK_REQ, 0, 0x0200, 512, blk, 512);
    ctrl_wire_rx(&w, &ops, NULL, &B, false, d, n);
    CHECK(rstatus() == 0 && chunk_open, "B starts its own at offset 0");
}

static void test_dedupe_holder_change(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    uint8_t p[2] = { 5, 6 };
    hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false);
    xsend(&w, &A, false, CW_SET, 50, TOKEN, 2, p, 2);
    xsend(&w, &A, false, CW_SET, 50, TOKEN, 2, p, 2);
    CHECK(n_sets == 1 && w.st.dedupe == 1, "repeat deduplicated while held");
    xsend(&w, &A, false, CW_BYE, 2, TOKEN, 0, NULL, 0);
    hello(&w, &A, 3, TOKEN, 0x11, "Alpha", false);
    xsend(&w, &A, false, CW_SET, 50, TOKEN, 2, p, 2);
    CHECK(n_sets == 2, "release forgets the saved SET: the same sequence runs for the next holder");
    hello(&w, &B, 4, TOKEN, 0x22, "Bravo", true);
    xsend(&w, &A, false, CW_SET, 50, TOKEN, 2, p, 2);
    CHECK(n_sets == 2 && rstatus() == CTRL_WIRE_ST_IN_USE && w.st.dedupe == 1,
          "old holder's retransmit after a takeover: IN_USE, not a dedupe answer");
    xsend(&w, &B, false, CW_SET, 50, TOKEN, 2, p, 2);
    CHECK(n_sets == 3, "the new holder's first SET runs");
}

static void test_legacy_and_discover(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    xsend(&w, &C, true, CW_DISCOVER, 1, NULL, 0, NULL, 0);
    uint8_t first[64];
    memcpy(first, tx + CTRL_WIRE_REPLY_HDR, 64);
    CHECK(xsend(&w, &A, false, CW_HELLO, 2, TOKEN, 0, NULL, 0) == 1 && rstatus() == 0 && rlen() == 0 && w.has_peer &&
          w.holder_id[0] == 0 && w.holder_name[0] == 0, "legacy HELLO claims as an anonymous client");
    xsend(&w, &C, true, CW_DISCOVER, 3, NULL, 0, NULL, 0);
    const uint8_t *p = tx + CTRL_WIRE_REPLY_HDR;
    CHECK(p[64] == 2 && p[65] == 0 && p[73] == 0, "DISCOVER: held by an anonymous client");
    CHECK(xsend(&w, &A, false, CW_GET, 4, TOKEN, 8, NULL, 0) == 1 && rstatus() == 0, "legacy client's GET served");
    xsend(&w, &A, false, CW_BYE, 5, TOKEN, 0, NULL, 0);
    hello(&w, &B, 6, TOKEN, 0x5C, "Studio Mac", false);
    xsend(&w, &C, true, CW_DISCOVER, 7, NULL, 0, NULL, 0);
    p = tx + CTRL_WIRE_REPLY_HDR;
    CHECK(rlen() == CTRL_WIRE_DISCOVER_LEN && memcmp(p, first, 64) == 0, "DISCOVER: first 64 bytes unchanged");
    CHECK(p[64] == 2 && p[65] == 0x5C && p[72] == 0x5C && name_is(p + 73, "Studio Mac"),
          "DISCOVER: flags at 64, ID at 65, name at 73");
    // A GET or SET with no HELLO while free claims anonymously.
    fresh(&w, true, TOKEN);
    CHECK(xsend(&w, &A, false, CW_GET, 8, TOKEN, 8, NULL, 0) == 1 && rstatus() == 0 && w.has_peer && peer_on == 1 &&
          w.hst.claims == 1, "first GET claims implicitly");
    CHECK(xsend(&w, &B, false, CW_GET, 9, TOKEN, 8, NULL, 0) == 1 && rstatus() == CTRL_WIRE_ST_IN_USE,
          "a second anonymous client is refused");
}

static void test_token_no_leak(void) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    hello(&w, &A, 1, TOKEN, 0x11, "Alpha", false);
    uint8_t bad[8] = { 0x99 };
    CHECK(hello(&w, &B, 2, bad, 0x22, "Bravo", true) == 1 && rstatus() == 0x08 && rlen() == 0 && tx_len == 8 &&
          w.peer.ip == A.ip && w.hst.takeovers == 0, "bad-token take: AUTH, no name, no takeover");
    CHECK(xsend(&w, &B, false, CW_GET, 3, bad, 8, NULL, 0) == 1 && rstatus() == 0x08 && w.hst.in_use == 0,
          "bad-token GET while held: AUTH, not IN_USE");
    CHECK(xsend(&w, &A, false, CW_BYE, 4, bad, 0, NULL, 0) == 1 && rstatus() == 0x08 && w.has_peer,
          "bad-token BYE from the holder's address: AUTH, still held");
}

// Random datagrams: never crash, never run anything without the token.
static void test_fuzz(long n, bool open) {
    CtrlWire w;
    fresh(&w, true, TOKEN);
    ctrl_wire_config(&w, &ops, true, open, 0, TOKEN);
    srand(7);
    uint8_t d[600];
    for (long i = 0; i < n; i++) {
        uint16_t len = (uint16_t)(rand() % 600);
        for (uint16_t k = 0; k < len; k++) d[k] = (uint8_t)rand();
        if (len > 1 && (i & 1)) d[0] = 0xA5;
        if (len > 12 && (i & 2)) memcpy(d + 4, (i & 4) ? TOKEN : (const uint8_t[8]){ 1 }, 8);
        CtrlAddr x = A;
        x.ip = (uint32_t)rand();
        t_now += (uint32_t)(rand() % 1000);
        bool tok = len >= 12 && memcmp(d + 4, TOKEN, 8) == 0;
        int g = n_gets, s = n_sets;
        ctrl_wire_rx(&w, &ops, NULL, &x, (i % 7) == 0, d, len);
        if (!open && !tok && (n_gets != g || n_sets != s)) {
            CHECK(0, "fuzz: ran without the token");
            break;
        }
        ctrl_wire_poll(&w, &ops, NULL);
    }
    CHECK(1, "fuzz finished");
}

int main(int argc, char **argv) {
    test_parse_and_get();
    test_token();
    test_disabled();
    test_reply_cap();
    test_dedupe_and_busy();
    test_limiter();
    test_limiter_disabled();
    test_peer();
    test_open_mode();
    test_claim_and_reclaim();
    test_in_use();
    test_takeover();
    test_double_takeover();
    test_lapse_wrap();
    test_chunk_takeover();
    test_dedupe_holder_change();
    test_legacy_and_discover();
    test_token_no_leak();
    long n = argc > 1 ? atol(argv[1]) : 200000;
    test_fuzz(n, false);
    test_fuzz(n / 4, true);
    return test_summary("ctrl_wire_test");
}
