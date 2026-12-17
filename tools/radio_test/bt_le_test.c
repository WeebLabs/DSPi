/*
 * bt_le_test.c: the LE half of the Bluetooth host (bt_le.c through bt_host.c) over scripted HCI traces:
 * advertising, one central, ATT, request and reply fragments under LE credits, refusals, the notification
 * gate on requests, the reassembly and idle timeouts, and a fuzz.
 */
#include <stdlib.h>
#include <string.h>

#include "bt_host.h"
#include "bt_hci.h"
#include "bt_le.h"
#include "ctrl_wire.h"
#include "test_util.h"

static BtHost g_h;
static uint8_t g_out[1100], g_type;
static uint16_t g_n;
static uint32_t g_now = 1000;
#define LEH 0x0040u        // the central's LE handle
#define BRH 0x000Bu        // a BR/EDR handle
static const uint8_t ADDR[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0xC6 };
static bool g_addr_ok = true;
static int g_up, g_down, g_msgs;
static void (*g_down_glue)(void);   // what ctrl_radio_ble_link(false) does, for the tests that need it
static uint16_t g_msg_len;
static char g_name[32] = "DSPi Kitchen";

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void name(char out[32]) { memcpy(out, g_name, 32); }
static bool le_addr(void *ctx, uint8_t a[6]) {
    (void)ctx;
    if (g_addr_ok) memcpy(a, ADDR, 6);
    return g_addr_ok;
}
static void le_link(void *ctx, bool up) {
    (void)ctx;
    if (up) g_up++;
    else g_down++;
    if (!up && g_down_glue) g_down_glue();
}
static void le_msg(void *ctx, uint8_t *m, uint16_t n) {
    (void)ctx;
    (void)m;
    g_msgs++;
    g_msg_len = n;
}

static bool tx(void) {
    g_n = bt_host_tx(&g_h, g_out, sizeof g_out, &g_type);
    return g_n != 0;
}

static void evt(uint8_t code, const uint8_t *p, uint8_t n) {
    uint8_t e[260];
    e[0] = code;
    e[1] = n;
    memcpy(e + 2, p, n);
    bt_host_rx(&g_h, BT_PKT_EVT, e, (uint16_t)(2u + n), g_now);
}

static void cc(uint16_t op, uint8_t status) {
    uint8_t p[4] = { 1 };
    wr16(p + 1, op);
    p[3] = status;
    evt(HCI_EVT_CMD_COMPLETE, p, 4);
}

// Answers every command the host sends until it sends nothing; the commands land in g_log.
static uint8_t g_log[32][40];
static int g_logn;
static void drain(uint8_t status) {
    g_logn = 0;
    for (int i = 0; i < 40 && tx(); i++) {
        CHECK(g_type == BT_PKT_CMD, "drain: only commands expected, got type %d", g_type);
        if (g_type != BT_PKT_CMD) return;
        if (g_logn < 32) memcpy(g_log[g_logn++], g_out, g_n < 40 ? g_n : 40);
        cc(rd16(g_out), status);
    }
}
static int logged(uint16_t op) {
    for (int i = 0; i < g_logn; i++)
        if (rd16(g_log[i]) == op) return i;
    return -1;
}

static void meta(const uint8_t *p, uint8_t n) { evt(0x3E, p, n); }

static void conn_complete(uint16_t handle, uint8_t role, uint8_t status) {
    uint8_t p[19] = { 0x01, status };
    wr16(p + 2, handle);
    p[4] = role;
    p[5] = 0x01;   // random address
    for (int i = 0; i < 6; i++) p[6 + i] = (uint8_t)(0xA0 + i);
    wr16(p + 12, 24);
    wr16(p + 16, 400);
    meta(p, sizeof p);
}

static void disc_complete(uint16_t handle) {
    uint8_t p[4] = { 0 };
    wr16(p + 1, handle);
    p[3] = 0x13;
    evt(0x05, p, 4);
}

static void nocp(uint16_t handle, uint16_t n) {
    uint8_t p[5] = { 1 };
    wr16(p + 1, handle);
    wr16(p + 3, n);
    evt(0x13, p, 5);
}

// The central: one L2CAP PDU on cid in ACL fragments of at most frag bytes (LE-U: first is PB 10 from the controller).
static void central_pdu(uint16_t cid, const uint8_t *pl, uint16_t n, uint16_t frag) {
    uint8_t pdu[600], acl[600];
    wr16(pdu, n);
    wr16(pdu + 2, cid);
    memcpy(pdu + 4, pl, n);
    uint16_t total = (uint16_t)(n + 4u);
    for (uint16_t off = 0; off < total; off = (uint16_t)(off + frag)) {
        uint16_t len = (uint16_t)(total - off < frag ? total - off : frag);
        wr16(acl, (uint16_t)(LEH | (off ? 0x1000u : 0x2000u)));
        wr16(acl + 2, len);
        memcpy(acl + 4, pdu + off, len);
        bt_host_rx(&g_h, BT_PKT_ACL, acl, (uint16_t)(4u + len), g_now);
    }
}
static void att(const uint8_t *q, uint16_t n) { central_pdu(4, q, n, 251); }

// The next packet the host sends: an LE ACL packet on cid, its payload at g_out + 8. The controller
// returns its credit at once unless a test is counting them.
static bool g_hold_credits;
static bool le_pkt(uint16_t cid) {
    if (!tx() || g_type != BT_PKT_ACL) return false;
    uint16_t hd = rd16(g_out), len = rd16(g_out + 2), l2 = rd16(g_out + 4);
    if (!g_hold_credits && (hd & 0x0FFFu) == LEH) nocp(LEH, 1);
    return (hd & 0x0FFFu) == LEH && (hd & 0x3000u) == 0 && len + 4u == g_n && l2 + 4u == len && rd16(g_out + 6) == cid;
}

static BtHostOps g_ops;
static void host_up(bool on) {
    memset(&g_ops, 0, sizeof g_ops);
    g_ops.name = name;
    g_ops.le_addr = le_addr;
    g_ops.le_link = le_link;
    g_ops.le_msg = le_msg;
    g_ops.le_on = on;
    memset(&g_h, 0, sizeof g_h);
    bt_host_init(&g_h, &g_ops, 0, 1021, 8);
    bt_le_init(&g_h, 251, 8);
    g_up = g_down = g_msgs = 0;
}

static void test_script_and_advertising(void) {
    host_up(false);
    drain(0);
    CHECK(g_h.state == BT_HOST_READY, "script ran to READY");
    int a = logged(0x0C6D), m = logged(0x2001), d = logged(0x2024);
    CHECK(a >= 0 && g_log[a][2] == 2 && g_log[a][3] == 1 && g_log[a][4] == 0, "Write_LE_Host_Support 01 00");
    CHECK(m >= 0 && g_log[m][2] == 8 && g_log[m][3] == 0x75 && g_log[m][4] == 0, "LE event mask 0x75");
    CHECK(d >= 0 && rd16(&g_log[d][3]) == 251 && rd16(&g_log[d][5]) == 2120, "suggested data length 251, 2120 us");
    CHECK(logged(0x2005) < 0 && logged(0x200A) < 0 && !bt_host_tx_due(&g_h), "BLE off: no advertising, nothing due");

    g_addr_ok = false;
    bt_le_enable(&g_h, true);
    CHECK(!bt_host_tx_due(&g_h), "no stored address: nothing to advertise from, nothing due");
    g_addr_ok = true;
    bt_le_sync(&g_h);
    drain(0);
    int r = logged(0x2005), p = logged(0x2006), ad = logged(0x2008), sr = logged(0x2009), en = logged(0x200A);
    CHECK(g_logn == 5 && r == 0 && p == 1 && ad == 2 && sr == 3 && en == 4, "address, parameters, data, scan response, enable");
    CHECK(g_log[r][2] == 6 && memcmp(&g_log[r][3], ADDR, 6) == 0, "the stored random static address");
    const uint8_t *pp = &g_log[p][3];
    CHECK(g_log[p][2] == 15 && rd16(pp) == BT_LE_ADV_FAST && rd16(pp + 2) == BT_LE_ADV_FAST && pp[4] == 0 && pp[5] == 1 &&
          pp[13] == 7 && pp[14] == 0, "ADV_IND every 152.5 ms from the random address on all channels");
    static const uint8_t want_ad[22] = { 21, 0x02, 0x01, 0x06, 0x11, 0x07, 0x24, 0xB7, 0x3E, 0x2A, 0xCB, 0x65,
                                         0xFE, 0xAC, 0x1B, 0x4B, 0xA2, 0x90, 0x4E, 0x93, 0xDD, 0xDC };
    CHECK(g_log[ad][2] == 32 && memcmp(&g_log[ad][3], want_ad, 22) == 0 && g_log[ad][25] == 0,
          "advertising data: flags 06 and the 128-bit service UUID");
    CHECK(g_log[sr][3] == 14 && g_log[sr][4] == 13 && g_log[sr][5] == 0x09 && memcmp(&g_log[sr][6], "DSPi Kitchen", 12) == 0,
          "scan response: the complete name");
    CHECK(g_log[en][3] == 1 && (g_h.le.adv & BT_LE_A_ON) && !bt_host_tx_due(&g_h), "advertising on, then idle");

    // A2DP streaming: off, slower parameters, on again; and back.
    g_h.av.state = BT_AV_STREAMING;
    bt_le_sync(&g_h);
    drain(0);
    CHECK(g_logn == 3 && rd16(g_log[0]) == 0x200A && g_log[0][3] == 0 && rd16(g_log[1]) == 0x2006 &&
          rd16(&g_log[1][3]) == BT_LE_ADV_SLOW && rd16(g_log[2]) == 0x200A && g_log[2][3] == 1, "streaming: 1022.5 ms");
    g_h.av.state = BT_AV_IDLE;
    bt_le_sync(&g_h);
    drain(0);
    CHECK(g_logn == 3 && rd16(&g_log[1][3]) == BT_LE_ADV_FAST, "stream over: back to 152.5 ms");

    // A long name is shortened at a character boundary.
    memcpy(g_name, "DSPi Wohnzimmer \xC3\xBC\xC3\xBC\xC3\xBC\xC3\xBC\xC3\xBC\xC3\xBC\xC3\xBC", 30);
    g_name[30] = g_name[31] = 0;
    bt_host_rename(&g_h);
    drain(0);
    int s2 = -1;
    for (int i = 0; i < g_logn; i++)
        if (rd16(g_log[i]) == 0x2009) s2 = i;
    CHECK(s2 >= 0 && g_log[s2][5] == 0x08 && g_log[s2][4] == 1 + 28, "rename: scan response again, shortened to 28 bytes");
    memcpy(g_name, "DSPi Kitchen", 13);
    memset(g_name + 13, 0, 19);

    // An advertising error halts advertising until something changes; switching off stops it.
    host_up(true);
    drain(0);
    g_h.le.adv &= (uint8_t)~BT_LE_A_RSP;
    bt_le_sync(&g_h);
    drain(0x12);
    CHECK((g_h.le.adv & BT_LE_A_FAIL) && g_h.le.n[BT_LE_N_ADV_ERR] == 1 && !bt_host_tx_due(&g_h), "an error halts it");
    bt_le_enable(&g_h, false);
    drain(0);
    CHECK(g_logn == 1 && rd16(g_log[0]) == 0x200A && g_log[0][3] == 0 && !(g_h.le.adv & BT_LE_A_ON), "off: advertising disabled");
}

static void connect_central(void) {
    host_up(true);
    drain(0);
    conn_complete(LEH, 1, 0);
    CHECK(g_h.le_conn && g_h.le.handle == LEH && g_up == 1 && !(g_h.le.adv & BT_LE_A_ON) && g_h.le_credits == 4,
          "central connected: link up, advertising over, four LE credits");
}

static void subscribe(uint16_t mtu) {
    uint8_t m[3] = { 0x02 };
    wr16(m + 1, mtu);
    att(m, 3);
    CHECK(le_pkt(4) && g_out[8] == 0x03 && rd16(g_out + 9) == BT_ATT_MTU_SERVER, "MTU response, PB 00 on the LE handle");
    static const uint8_t c[5] = { 0x12, 0x0F, 0x00, 0x01, 0x00 };
    att(c, 5);
    CHECK(le_pkt(4) && g_out[8] == 0x13 && g_n == 9, "CCCD Write Response");
}

static void test_connection(void) {
    connect_central();
    drain(0);
    CHECK(g_logn == 0, "no advertising while connected");
    // A second central (or a central role link) is refused.
    conn_complete(0x0041, 1, 0);
    drain(0);
    CHECK(g_logn == 1 && rd16(g_log[0]) == 0x0406 && rd16(&g_log[0][3]) == 0x0041 && g_log[0][5] == 0x13 &&
          g_h.le.handle == LEH && g_h.le.n[BT_LE_N_REJECTS] == 1, "second central: disconnected");
    // Its Disconnect failing with Unknown Connection touches neither link.
    g_h.connected = true;
    g_h.handle = BRH;
    conn_complete(0x0042, 1, 0);
    tx();
    cc(0x0406, 0x02);
    CHECK(g_h.connected && g_h.le_conn, "a refused central's failed Disconnect leaves both links");
    // LE meta: LTK request refused, parameter request accepted, data length recorded.
    uint8_t ltk[13] = { 0x05 };
    wr16(ltk + 1, LEH);
    meta(ltk, 13);
    drain(0);
    CHECK(g_logn == 1 && rd16(g_log[0]) == 0x201B && g_log[0][2] == 2 && rd16(&g_log[0][3]) == LEH, "LTK negative reply");
    uint8_t pr[11] = { 0x06 };
    wr16(pr + 1, LEH);
    wr16(pr + 3, 6);
    wr16(pr + 5, 12);
    wr16(pr + 7, 0);
    wr16(pr + 9, 500);
    meta(pr, 11);
    drain(0);
    CHECK(g_logn == 1 && rd16(g_log[0]) == 0x2020 && g_log[0][2] == 14 && memcmp(&g_log[0][3], pr + 1, 10) == 0 &&
          g_log[0][13] == 0, "parameter request accepted as asked");
    uint8_t dl[11] = { 0x07 };
    wr16(dl + 1, LEH);
    wr16(dl + 3, 251);
    meta(dl, 11);
    CHECK(g_h.le.dl_tx == 251, "data length change recorded");
    // An encryption change for the LE handle is not the BR/EDR link's.
    uint8_t ec[4] = { 0x06 };
    wr16(ec + 1, LEH);
    g_h.encrypted = true;
    evt(0x08, ec, 4);
    CHECK(g_h.encrypted, "LE encryption failure ignored by the BR/EDR security path");
    // Disconnection of the LE handle first, though a BR/EDR link exists.
    disc_complete(LEH);
    CHECK(!g_h.le_conn && g_h.connected && g_down == 1, "LE link down; the BR/EDR link stays");
    drain(0);
    CHECK(logged(0x200A) >= 0 && (g_h.le.adv & BT_LE_A_ON), "advertising again");
    // A stale BR/EDR handle equal to the LE one: the LE link's events win.
    g_h.connected = false;
    g_h.handle = LEH;
    conn_complete(LEH, 1, 0);
    nocp(LEH, 0);
    disc_complete(LEH);
    CHECK(!g_h.le_conn && g_down == 2, "stale BR/EDR handle: LE disconnect handled as LE");
    // BLE switched off while connected: our Disconnect, then the link goes.
    conn_complete(LEH, 1, 0);
    bt_le_enable(&g_h, false);
    drain(0);
    CHECK(g_logn == 1 && rd16(g_log[0]) == 0x0406 && rd16(&g_log[0][3]) == LEH && g_h.le.disc_sent, "off: our Disconnect");
    disc_complete(LEH);
    drain(0);
    CHECK(!g_h.le_conn && g_logn == 0, "down, and no advertising while off");
}

static void test_fixed_channels(void) {
    connect_central();
    static const uint8_t pair[7] = { 0x01, 0x03, 0x00, 0x01, 0x10, 0x07, 0x07 };
    central_pdu(6, pair, 7, 251);
    CHECK(le_pkt(6) && g_out[8] == 0x05 && g_out[9] == 0x05 && g_n == 10, "SMP: Pairing Failed, not supported");
    static const uint8_t pf[2] = { 0x05, 0x08 };
    central_pdu(6, pf, 2, 251);
    CHECK(!tx(), "SMP Pairing Failed is not answered");
    static const uint8_t coc[14] = { 0x14, 0x07, 10, 0, 0x80, 0x00, 0x40, 0x00, 0x00, 0x01, 0x17, 0x00, 0x05, 0x00 };
    central_pdu(5, coc, 14, 251);
    CHECK(le_pkt(5) && g_out[8] == 0x15 && g_out[9] == 0x07 && rd16(g_out + 10) == 10 && rd16(g_out + 20) == 0x0002,
          "LE credit based connection: refused, LE_PSM not supported");
    static const uint8_t cpu[12] = { 0x12, 0x09, 8, 0, 6, 0, 12, 0, 0, 0, 0xF4, 0x01 };
    central_pdu(5, cpu, 12, 251);
    CHECK(le_pkt(5) && g_out[8] == 0x01 && g_out[9] == 0x09 && rd16(g_out + 12) == 0, "other signalling: Command Reject");
    static const uint8_t rsp[6] = { 0x13, 0x02, 2, 0, 0, 0 };
    central_pdu(5, rsp, 6, 251);
    CHECK(!tx(), "a response is not answered");
    static const uint8_t other[4] = { 0x01, 0x02, 0x03, 0x04 };
    central_pdu(0x0040, other, 4, 251);
    CHECK(!tx(), "a dynamic channel: ignored");
}

// One request of n bytes in Write Command fragments of seg data bytes (MTU 23: 19).
static void send_request(const uint8_t *m, uint16_t n, uint16_t seg, bool write_req) {
    uint8_t w[260];
    uint8_t idx = 0;
    for (uint16_t off = 0; off < n || (!n && !off); off = (uint16_t)(off + seg), idx++) {
        uint16_t k = (uint16_t)(n - off < seg ? n - off : seg);
        w[0] = write_req ? 0x12 : 0x52;
        wr16(w + 1, BT_GATT_H_CMD);
        w[3] = (uint8_t)((off ? 0u : BT_FRAG_FIRST) | (off + k >= n ? BT_FRAG_LAST : 0u) | (idx & BT_FRAG_INDEX));
        memcpy(w + 4, m + off, k);
        att(w, (uint16_t)(4u + k));
        if (write_req) CHECK(le_pkt(4) && g_out[8] == 0x13, "Write Response per fragment");
        if (!n) break;
    }
}

static uint8_t g_rx[300];
static void reply_rx(uint16_t *got, bool *last) {
    // One notification: header, the fragment header byte, data.
    bool ok = g_out[8] == 0x1B && rd16(g_out + 9) == BT_GATT_H_RPL;
    CHECK(ok, "Handle Value Notification on the reply value");
    uint16_t k = (uint16_t)(rd16(g_out + 4) - 4u);
    if (!ok || *got + k > sizeof g_rx) return;
    memcpy(g_rx + *got, g_out + 12, k);
    *got = (uint16_t)(*got + k);
    *last = (g_out[11] & BT_FRAG_LAST) != 0;
}

static void test_messages(void) {
    connect_central();
    subscribe(23);
    CHECK(g_h.le.att.mtu == 23, "MTU stays 23 when the central asks 23");
    uint8_t m[276];
    for (unsigned i = 0; i < sizeof m; i++) m[i] = (uint8_t)(i * 7u + 1u);
    send_request(m, 100, 19, false);
    uint16_t n = 0;
    const uint8_t *got = bt_le_req(&g_h, &n);
    CHECK(g_msgs == 1 && g_msg_len == 100 && got && n == 100 && memcmp(got, m, 100) == 0, "100 bytes in six fragments");
    // A first fragment while the last request still waits for dispatch is dropped.
    send_request(m, 10, 19, false);
    CHECK(g_msgs == 1 && g_h.le.n[BT_LE_N_FRAG_DROP] == 1, "second request before dispatch: dropped");
    // The reply: 250 bytes at MTU 23 is 14 notifications of up to 19 data bytes, four credits at a time.
    uint16_t cap = 0;
    uint8_t *b = bt_le_msg_buf(&g_h, &cap);
    CHECK(b == got && cap == BT_LE_MSG_MAX, "the reply is built where the request was");
    for (unsigned i = 0; i < 250; i++) b[i] = (uint8_t)(i ^ 0x5A);
    CHECK(bt_le_msg_send(&g_h, 250), "reply queued");
    bt_le_req_done(&g_h);
    uint16_t have = 0;
    bool last = false;
    int pkts = 0;
    uint8_t want_idx = 0;
    g_hold_credits = true;
    while (!last && pkts < 40) {
        if (!le_pkt(4)) {
            CHECK(g_h.le_credits == 0, "only credits stop the reply (%u)", g_h.le_credits);
            nocp(LEH, 2);
            continue;
        }
        CHECK((g_out[11] & BT_FRAG_INDEX) == want_idx && ((g_out[11] & BT_FRAG_FIRST) != 0) == (pkts == 0), "fragment header");
        want_idx++;
        reply_rx(&have, &last);
        pkts++;
    }
    bool same = true;
    for (unsigned i = 0; i < 250; i++) same = same && g_rx[i] == (uint8_t)(i ^ 0x5A);
    CHECK(pkts == 14 && have == 250 && same && g_h.le.mst == BT_LE_M_IDLE && g_h.le.n[BT_LE_N_MSG_OUT] == 1,
          "250 bytes in 14 notifications, in order");
    nocp(LEH, 8);
    g_hold_credits = false;
    CHECK(g_h.le_credits == 4, "credits capped at four");
    // A request preempts a reply still draining.
    b = bt_le_msg_buf(&g_h, &cap);
    bt_le_msg_send(&g_h, 200);
    le_pkt(4);
    send_request(m, 30, 19, true);
    CHECK(g_h.le.n[BT_LE_N_PREEMPT] == 1 && g_msgs == 2 && g_h.le.mst == BT_LE_M_REQ && g_h.le.mlen == 30,
          "a new request preempts the draining reply (Write Requests answered)");
    CHECK(!tx(), "nothing more of the preempted reply");
    bt_le_req_done(&g_h);
    // Out of order: index 2 after 0 loses the message.
    uint8_t w[8] = { 0x52, 0x0C, 0x00, BT_FRAG_FIRST | 0, 1, 2, 3 };
    att(w, 7);
    w[3] = BT_FRAG_LAST | 2;
    att(w, 7);
    CHECK(g_msgs == 2 && g_h.le.mst == BT_LE_M_IDLE, "out-of-order fragment: message dropped");
    // Larger than any request: dropped.
    send_request(m, 276, 19, false);
    CHECK(g_msgs == 3 && g_msg_len == 276, "276 bytes is the largest request");
    bt_le_req_done(&g_h);
    uint8_t big[300];
    memset(big, 1, sizeof big);
    send_request(big, 290, 19, false);
    CHECK(g_msgs == 3 && g_h.le.mst == BT_LE_M_IDLE, "290 bytes: dropped");
    // Notifications switched off: a reply cannot start, and one in progress is dropped.
    static const uint8_t off[5] = { 0x12, 0x0F, 0x00, 0x00, 0x00 };
    bt_le_msg_buf(&g_h, &cap);
    bt_le_msg_send(&g_h, 100);
    att(off, 5);
    CHECK(le_pkt(4) && g_out[8] == 0x13, "CCCD off answered first");
    bool sent = tx();
    CHECK(!sent && g_h.le.mst == BT_LE_M_IDLE && g_h.le.n[BT_LE_N_NOTIFY_OFF] == 1, "reply dropped once notifications are off (%d %u %u)",
          sent, g_h.le.mst, g_h.le.n[BT_LE_N_NOTIFY_OFF]);
    CHECK(!bt_le_msg_send(&g_h, 10), "no reply without notifications");
    CHECK(!bt_host_tx_due(&g_h), "idle: nothing due");
}

// MTU 247 over a 27-byte data length: one Write Request spans ACL continuations.
static void test_continuations(void) {
    connect_central();
    subscribe(247);
    uint8_t m[276], w[260];
    for (unsigned i = 0; i < sizeof m; i++) m[i] = (uint8_t)(i + 3u);
    w[0] = 0x12;
    wr16(w + 1, BT_GATT_H_CMD);
    w[3] = BT_FRAG_FIRST | 0;
    memcpy(w + 4, m, 243);
    central_pdu(4, w, 247, 27);
    CHECK(le_pkt(4) && g_out[8] == 0x13, "Write Response once the whole PDU is in");
    CHECK(g_msgs == 0 && g_h.le.mst == BT_LE_M_RX && g_h.le.mlen == 243, "first 243 bytes gathered from 10 ACL packets");
    w[3] = BT_FRAG_LAST | 1;
    memcpy(w + 4, m + 243, 33);
    central_pdu(4, w, 37, 27);
    le_pkt(4);
    uint16_t n;
    const uint8_t *got = bt_le_req(&g_h, &n);
    CHECK(g_msgs == 1 && n == 276 && got && memcmp(got, m, 276) == 0, "276 bytes over two writes and 12 ACL packets");
    bt_le_req_done(&g_h);
    // Reply at MTU 247: 243 data bytes per notification.
    uint16_t cap;
    uint8_t *b = bt_le_msg_buf(&g_h, &cap);
    memcpy(b, m, 250);
    bt_le_msg_send(&g_h, 250);
    uint16_t have = 0;
    bool last = false;
    bool p1 = le_pkt(4);
    CHECK(p1 && g_n == 12 + 243, "first notification: 243 data bytes in one 255-byte ACL packet (%d %u %02x mtu %u)", p1, g_n,
          g_out[8], g_h.le.att.mtu);
    reply_rx(&have, &last);
    CHECK(le_pkt(4) && g_n == 12 + 7, "second: 7");
    reply_rx(&have, &last);
    CHECK(last && have == 250 && memcmp(g_rx, m, 250) == 0, "reply whole");
    // A new PDU cutting a continued one short drops the message it carried.
    central_pdu(4, w, 37, 27);   // a stray last fragment: nothing gathering
    le_pkt(4);
    w[3] = BT_FRAG_FIRST | 0;
    uint8_t acl[40];
    wr16(acl, LEH | 0x2000u);
    wr16(acl + 2, 27);
    wr16(acl + 4, 100);
    wr16(acl + 6, 4);
    memcpy(acl + 8, w, 23);
    bt_host_rx(&g_h, BT_PKT_ACL, acl, 31, g_now);
    CHECK(g_h.le.mst == BT_LE_M_RX && g_h.le.l2_left == 100 - 23, "a long write started");
    static const uint8_t rd[3] = { 0x0A, 0x03, 0x00 };
    att(rd, 3);
    CHECK(g_h.le.mst == BT_LE_M_IDLE && le_pkt(4) && g_out[8] == 0x0B, "cut short by the next PDU: dropped; the read answered");
}

// ---- notifications through ctrl_wire: popped only once the last fragment is out ----

static CtrlWire g_w;
static int g_pending, g_commits, g_utx;
static uint8_t g_ubuf[600];
static const uint8_t NOTE[60] = { 0x07, 0x00, 0x2A };   // a notification body, long enough for 4 fragments
static uint8_t w_get(uint8_t r, uint16_t v, uint16_t i, uint16_t l, const uint8_t **resp, uint16_t *len) {
    (void)r; (void)v; (void)i; (void)l;
    *resp = NOTE;
    *len = 0;
    return 0;
}
static int g_sets;
static uint8_t w_set(uint8_t r, uint16_t v, uint16_t i, const uint8_t *p, uint16_t n) {
    (void)r; (void)v; (void)i; (void)p; (void)n;
    g_sets++;
    return 0;
}
static void w_void(void) {}
static void w_disc(uint8_t out[CTRL_WIRE_DISCOVER_LEN]) { memset(out, 0, CTRL_WIRE_DISCOVER_LEN); }
static void w_peer(bool on) { (void)on; }
static uint16_t w_npeek(uint8_t *out, uint16_t max) {
    if (!g_pending || max < sizeof NOTE) return 0;
    memcpy(out, NOTE, sizeof NOTE);
    out[1] = (uint8_t)g_commits;   // which notification this is
    return sizeof NOTE;
}
static void w_commit(void) { g_pending--; g_commits++; }
static uint32_t w_now(void *ctx) { (void)ctx; return g_now; }
static uint8_t w_peek(uint16_t id, uint16_t v, const uint8_t **r, uint16_t *n) { (void)id; (void)v; (void)r; (void)n; return 1; }
static bool w_live(uint8_t s) { (void)s; return false; }
static uint8_t *b_buf(void *ctx, uint16_t *cap) { (void)ctx; return bt_le_msg_buf(&g_h, cap); }
static bool b_send(void *ctx, const CtrlAddr *to, uint16_t n) { (void)ctx; (void)to; return bt_le_msg_send(&g_h, n); }
static uint8_t b_track(void *ctx, bool mark) { (void)ctx; return bt_le_msg_track(&g_h, mark); }
static uint8_t *u_buf(void *ctx, uint16_t *cap) { (void)ctx; *cap = sizeof g_ubuf; return g_ubuf; }
static bool u_send(void *ctx, const CtrlAddr *to, uint16_t n) { (void)ctx; (void)to; (void)n; g_utx++; return true; }
static const CtrlWireOps k_b = { w_get, w_set, w_void, w_disc, w_peer, w_npeek, w_commit, w_void, b_buf, b_send, w_now,
                                 w_peek, w_live, b_track };
static const CtrlWireOps k_u = { w_get, w_set, w_void, w_disc, w_peer, w_npeek, w_commit, w_void, u_buf, u_send, w_now,
                                 w_peek, w_live, NULL };
static const CtrlAddr UDP_A = { 0xC0A80105u, 50000, { 2, 0, 0, 0, 0, 1 } };

// A 20-byte request header (open mode: zero token), then the payload.
static uint16_t wreq(uint8_t *d, uint8_t type, uint16_t seq, const uint8_t *pl, uint16_t n) {
    memset(d, 0, 20);
    d[0] = 0xA5;
    d[1] = type;
    wr16(d + 2, seq);
    d[12] = 0x14;
    wr16(d + 18, n);
    if (n) memcpy(d + 20, pl, n);
    return (uint16_t)(20u + n);
}
static uint16_t hello_payload(uint8_t *pl, uint8_t id, bool take) {
    memset(pl, 0, CTRL_WIRE_HELLO_LEN);
    pl[0] = id;
    memcpy(pl + 8, id == 0x22 ? "Phone" : "Mac", id == 0x22 ? 5 : 3);
    pl[32] = take ? 1 : 0;
    return CTRL_WIRE_HELLO_LEN;
}

// ctrl_radio.c ble_dispatch(): false when bt_le_req() had no request to hand over.
static bool ble_dispatch(void) {
    uint16_t len;
    const uint8_t *got = bt_le_req(&g_h, &len);
    if (!got) return false;
    CtrlAddr from = { 0, 0, { 0 } };
    memcpy(from.mac, g_h.le.peer + 1, 6);
    ctrl_wire_rx(&g_w, &k_b, NULL, &from, false, (uint8_t *)got, len);
    bt_le_req_done(&g_h);
    return true;
}

// A request from the central as ctrl_radio.c handles it: dispatched, then the reply sent whole.
static void central_req(uint8_t type, uint16_t seq, const uint8_t *pl, uint16_t n) {
    uint8_t m[80];
    uint16_t k = wreq(m, type, seq, pl, n);
    send_request(m, k, 19, false);
    CHECK(ble_dispatch(), "request gathered");
}

// Every notification packet the host has for the central, reassembled into g_rx; true when one ended.
static uint16_t g_got;
static bool drain_msg(int max_pkts, uint8_t *type) {
    bool last = false;
    g_got = 0;
    for (int i = 0; i < max_pkts && !last && le_pkt(4); i++) {
        if (i == 0) CHECK(g_out[11] & BT_FRAG_FIRST, "a whole message starts with its first fragment");
        reply_rx(&g_got, &last);
    }
    if (type) *type = g_got > 1 ? g_rx[1] : 0;
    return last;
}

static void ble_holder_up(void) {
    connect_central();
    subscribe(23);
    ctrl_wire_init(&g_w);
    ctrl_wire_config(&g_w, &k_u, true, true, 0, NULL);
    ctrl_wire_config_ble(&g_w, &k_b, true);
    uint8_t pl[CTRL_WIRE_HELLO_LEN];
    central_req(CW_HELLO, 1, pl, hello_payload(pl, 0x22, false));
    uint8_t t;
    CHECK(drain_msg(10, &t) && t == (CW_HELLO | CW_REPLY) && g_w.has_peer && ctrl_wire_addr_ble(&g_w.peer),
          "the central holds control");
    g_pending = g_commits = g_utx = 0;
}

static void test_notify_commit(void) {
    uint8_t t;
    // Completion: popped once, and only after the last fragment went out.
    ble_holder_up();
    g_pending = 1;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 0 && g_w.out_wait == CW_OW_NOTIFY, "queued over BLE: not popped yet");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 0, "still going out: not popped");
    CHECK(drain_msg(10, &t) && t == CW_NOTIFY && g_got == 6 + sizeof NOTE && g_commits == 0, "the whole notification sent");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 1 && g_pending == 0 && g_w.out_wait == CW_OW_NONE && g_w.st.notifies == 1, "popped exactly once");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 1 && !tx(), "and nothing more");

    // Preempted by a request mid-send: the reply goes first, then the notification again whole.
    g_pending = 1;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(le_pkt(4) && (g_out[11] & BT_FRAG_FIRST) && !(g_out[11] & BT_FRAG_LAST), "first fragment of the notification out");
    uint16_t pre0 = g_h.le.n[BT_LE_N_PREEMPT];
    central_req(CW_GET, 2, NULL, 0);
    CHECK(g_h.le.n[BT_LE_N_PREEMPT] == pre0 + 1 && g_commits == 1, "the request preempted it; nothing popped");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 1 && g_w.out_wait == CW_OW_BLOCKED, "the reply holds the buffer: the poll waits on its timer");
    CHECK(g_w.wake_at - g_now == CTRL_WIRE_OUT_RETRY_US, "retry in 10 ms, not every pass");
    CHECK(drain_msg(10, &t) && t == (CW_GET | CW_REPLY), "the reply goes out whole");
    g_now += CTRL_WIRE_OUT_RETRY_US;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_w.out_wait == CW_OW_NOTIFY && g_commits == 1, "the notification queued again");
    CHECK(drain_msg(10, &t) && t == CW_NOTIFY && g_got == 6 + sizeof NOTE && g_rx[7] == 1, "resent whole, the same one");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 2 && g_pending == 0, "popped once");

    // A request that lands after the notification finished but before the poll read it: still popped, not resent.
    g_pending = 1;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(drain_msg(10, &t) && t == CW_NOTIFY, "sent");
    central_req(CW_GET, 3, NULL, 0);
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 3 && g_pending == 0, "finished before the request: popped, not sent twice");
    CHECK(drain_msg(10, &t) && t == (CW_GET | CW_REPLY) && !tx(), "only the reply follows");

    // Notifications switched off mid-send: kept, and sent whole once they are back.
    g_pending = 1;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    le_pkt(4);
    static const uint8_t off[5] = { 0x12, 0x0F, 0x00, 0x00, 0x00 }, on[5] = { 0x12, 0x0F, 0x00, 0x01, 0x00 };
    att(off, 5);
    CHECK(le_pkt(4) && g_out[8] == 0x13 && !tx(), "CCCD off: the rest is dropped");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 3 && g_pending == 1 && g_w.out_wait == CW_OW_BLOCKED, "not popped; blocked on the timer");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(!tx(), "nothing sent before the timer");
    att(on, 5);
    le_pkt(4);
    g_now += CTRL_WIRE_OUT_RETRY_US;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(drain_msg(10, &t) && t == CW_NOTIFY && g_got == 6 + sizeof NOTE && g_rx[7] == 3, "CCCD on: resent whole");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 4 && g_pending == 0, "and popped once");

    // The link drops mid-send: kept for whoever holds control next, nothing left in flight.
    g_pending = 1;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    le_pkt(4);
    disc_complete(LEH);
    ctrl_wire_drop_xport(&g_w, &k_b, true, CW_TE_LINK);   // ctrl_radio_ble_link(false)
    CHECK(!g_w.has_peer && g_w.out_wait == CW_OW_NONE && g_commits == 4 && g_pending == 1, "link gone: not popped");
    ctrl_wire_poll2(&g_w, &k_u, NULL, NULL, NULL);
    CHECK(g_commits == 4, "no holder: nothing popped");
    drain(0);
    conn_complete(LEH, 1, 0);
    subscribe(23);
    uint8_t pl[CTRL_WIRE_HELLO_LEN];
    central_req(CW_HELLO, 4, pl, hello_payload(pl, 0x22, false));
    CHECK(drain_msg(10, &t) && g_w.has_peer, "the central back in control");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(drain_msg(10, &t) && t == CW_NOTIFY && g_rx[7] == 4, "the kept notification sent whole on the new link");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 5 && g_pending == 0, "popped once");

    // The holder changes mid-send: the old send is never committed; the new holder gets the notification.
    g_pending = 1;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    le_pkt(4);
    uint8_t m[80];
    uint16_t k = wreq(m, CW_HELLO, 9, pl, hello_payload(pl, 0x33, true));
    ctrl_wire_rx(&g_w, &k_u, NULL, &UDP_A, false, m, k);
    CHECK(g_w.peer.ip == UDP_A.ip && g_w.taken_owed && g_w.out_wait == CW_OW_NONE && g_utx == 1, "UDP takes over mid-send");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 5 && g_w.out_wait == CW_OW_BLOCKED, "the notice waits for the old message, nothing popped");
    bool end = false;
    for (int i = 0; i < 10 && !end && le_pkt(4); i++) end = (g_out[11] & BT_FRAG_LAST) != 0;
    CHECK(end, "the old message finishes on the BLE link");
    g_now += CTRL_WIRE_OUT_RETRY_US;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 5 && g_w.out_wait == CW_OW_TAKEN && g_w.taken_owed, "its end popped nothing; the notice is out");
    CHECK(drain_msg(10, &t) && t == CW_TAKEN, "control-taken notice sent whole");
    int u0 = g_utx;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(!g_w.taken_owed && g_w.hst.taken_sent == 1, "notice done once its last fragment went");
    CHECK(g_utx == u0 + 1 && g_commits == 6 && g_pending == 0 && g_w.out_wait == CW_OW_NONE,
          "then the UDP holder's notification: sent and popped at once, as before");

    // A control-taken notice preempted by the displaced central's own request: sent again whole.
    central_req(CW_HELLO, 5, pl, hello_payload(pl, 0x22, true));
    CHECK(drain_msg(10, &t) && ctrl_wire_addr_ble(&g_w.peer), "BLE takes control back");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(!g_w.taken_owed && g_utx == u0 + 2 && g_w.out_wait == CW_OW_NONE, "the notice to the UDP client: untracked, at once");
    k = wreq(m, CW_HELLO, 10, pl, hello_payload(pl, 0x33, true));
    ctrl_wire_rx(&g_w, &k_u, NULL, &UDP_A, false, m, k);
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_w.out_wait == CW_OW_TAKEN && le_pkt(4) && !(g_out[11] & BT_FRAG_LAST), "notice to the central under way");
    central_req(CW_GET, 6, NULL, 0);
    CHECK(drain_msg(10, &t) && t == (CW_GET | CW_REPLY) && g_rx[4] == CTRL_WIRE_ST_IN_USE, "its request answered IN_USE first");
    uint16_t sent0 = g_w.hst.taken_sent;
    g_now += CTRL_WIRE_OUT_RETRY_US;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_w.taken_owed && g_w.hst.taken_sent == sent0 && drain_msg(10, &t) && t == CW_TAKEN, "the notice resent whole");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(!g_w.taken_owed && g_w.hst.taken_sent == sent0 + 1, "and counted once");
}

// ---- requests need reply notifications; the reassembly timeout; the idle central ----

// One Write Command to the command value: fragment header fh, then k bytes of m from off.
static void frag_write(const uint8_t *m, uint16_t off, uint16_t k, uint8_t fh) {
    uint8_t w[260];
    w[0] = 0x52;
    wr16(w + 1, BT_GATT_H_CMD);
    w[3] = fh;
    memcpy(w + 4, m + off, k);
    att(w, (uint16_t)(4u + k));
}

static void tick_to(uint32_t t) {
    g_now = t;
    bt_host_tick(&g_h, g_now);
}

static const uint8_t CCCD_ON[5] = { 0x12, 0x0F, 0x00, 0x01, 0x00 }, CCCD_OFF[5] = { 0x12, 0x0F, 0x00, 0x00, 0x00 };

static void test_notify_gate(void) {
    uint8_t t, m[80];
    static const uint8_t val[2] = { 0x12, 0x34 };
    connect_central();
    ctrl_wire_init(&g_w);
    ctrl_wire_config(&g_w, &k_u, true, true, 0, NULL);
    ctrl_wire_config_ble(&g_w, &k_b, true);
    uint8_t mtu[3] = { 0x02 };
    wr16(mtu + 1, 247);
    att(mtu, 3);
    le_pkt(4);
    g_sets = 0;
    uint16_t lost0 = g_h.le.n[BT_LE_N_NOTIFY_OFF], in0 = g_h.le.n[BT_LE_N_MSG_IN];
    uint16_t k = wreq(m, CW_SET, 1, val, 2);
    send_request(m, k, 243, false);
    CHECK(g_h.le.mst == BT_LE_M_REQ && g_h.le.n[BT_LE_N_MSG_IN] == in0 + 1, "a SET before subscribing: complete");
    CHECK(!ble_dispatch() && g_sets == 0 && !g_w.has_peer && g_h.le.mst == BT_LE_M_IDLE &&
          g_h.le.n[BT_LE_N_NOTIFY_OFF] == lost0 + 1, "notifications off: dropped unrun, counted, claims nothing");
    CHECK(!tx() && !bt_host_tx_due(&g_h), "no reply and nothing due");

    att(CCCD_ON, 5);
    CHECK(le_pkt(4) && g_out[8] == 0x13, "subscribed");
    send_request(m, k, 243, false);   // the client's resend, same seq
    CHECK(ble_dispatch() && g_sets == 1 && g_w.has_peer, "subscribed: the same SET runs");
    CHECK(drain_msg(10, &t) && t == (CW_SET | CW_REPLY) && g_rx[4] == 0, "and is answered OK");

    // Notifications turned off after the request completed but before its dispatch: still not run.
    k = wreq(m, CW_SET, 2, val, 2);
    send_request(m, k, 243, false);
    att(CCCD_OFF, 5);
    le_pkt(4);
    CHECK(!ble_dispatch() && g_sets == 1 && g_h.le.n[BT_LE_N_NOTIFY_OFF] == lost0 + 2 && !tx(),
          "notifications off before dispatch: dropped unrun");
}

static void test_rx_timeout(void) {
    uint8_t t, m[80], pl[CTRL_WIRE_HELLO_LEN];
    ble_holder_up();   // MTU 23: 19 data bytes a fragment
    uint16_t k = wreq(m, CW_HELLO, 7, pl, hello_payload(pl, 0x22, false));   // 53 B: three fragments
    uint32_t t0 = g_now;
    frag_write(m, 0, 19, BT_FRAG_FIRST | 0);
    tick_to(t0 + 1900000u);
    frag_write(m, 19, 19, 1);
    tick_to(t0 + 1900000u + BT_LE_RX_TIMEOUT_US - 1u);
    CHECK(g_h.le.mst == BT_LE_M_RX && g_h.le.mlen == 38, "a fragment at 1.9 s keeps the request past 2 s from its first");
    frag_write(m, 38, (uint16_t)(k - 38u), BT_FRAG_LAST | 2);
    CHECK(ble_dispatch() && drain_msg(10, &t) && t == (CW_HELLO | CW_REPLY), "completed, dispatched and answered");

    // Abandoned after one fragment: discarded 2 s later, then the notification held back goes out.
    uint16_t drop0 = g_h.le.n[BT_LE_N_FRAG_DROP];
    t0 = g_now;
    frag_write(m, 0, 19, BT_FRAG_FIRST | 0);
    g_pending = 1;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_w.out_wait == CW_OW_BLOCKED && !tx(), "a half-gathered request holds output back");
    tick_to(t0 + BT_LE_RX_TIMEOUT_US - 1u);
    CHECK(g_h.le.mst == BT_LE_M_RX && g_h.le.n[BT_LE_N_FRAG_DROP] == drop0, "kept until 2 s");
    tick_to(t0 + BT_LE_RX_TIMEOUT_US);
    CHECK(g_h.le.mst == BT_LE_M_IDLE && !g_h.le.wr_ok && g_h.le.n[BT_LE_N_FRAG_DROP] == drop0 + 1 && g_h.le_conn,
          "2 s without a fragment: discarded and counted, link kept");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(drain_msg(10, &t) && t == CW_NOTIFY && g_got == 6 + sizeof NOTE, "the waiting notification goes out whole");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 1 && g_pending == 0, "and is popped once");
    frag_write(m, 19, 19, 1);
    CHECK(g_h.le.n[BT_LE_N_FRAG_DROP] == drop0 + 2 && g_h.le.mst == BT_LE_M_IDLE && !tx(), "its late fragment: dropped");

    // Timed out inside one long write (ACL continuations): the rest of it must not land in a reply built since.
    connect_central();
    subscribe(247);
    uint8_t w[247], acl[40];
    w[0] = 0x12;
    wr16(w + 1, BT_GATT_H_CMD);
    w[3] = BT_FRAG_FIRST | 0;
    memset(w + 4, 0xEE, 243);
    wr16(acl, LEH | 0x2000u);
    wr16(acl + 2, 27);
    wr16(acl + 4, 247);
    wr16(acl + 6, 4);
    memcpy(acl + 8, w, 23);
    bt_host_rx(&g_h, BT_PKT_ACL, acl, 31, g_now);
    tick_to(g_now + BT_LE_RX_TIMEOUT_US);
    uint16_t cap;
    uint8_t *b = bt_le_msg_buf(&g_h, &cap);
    CHECK(b && g_h.le.mst == BT_LE_M_IDLE && g_h.le.l2_left == 224, "discarded mid-write: msg free for output");
    if (!b) return;
    memset(b, 0x5A, 100);
    bt_le_msg_send(&g_h, 100);
    for (uint16_t off = 23; off < 247; off = (uint16_t)(off + 27)) {
        uint16_t len = (uint16_t)(247 - off < 27 ? 247 - off : 27);
        wr16(acl, LEH | 0x1000u);
        wr16(acl + 2, len);
        memcpy(acl + 4, w + off, len);
        bt_host_rx(&g_h, BT_PKT_ACL, acl, (uint16_t)(4u + len), g_now);
    }
    CHECK(le_pkt(4) && g_out[8] == 0x13, "its Write Response still owed and sent");
    bool same = drain_msg(10, NULL) && g_got == 100;
    for (unsigned i = 0; i < 100 && same; i++) same = g_rx[i] == 0x5A;
    CHECK(same && g_h.le.mst == BT_LE_M_IDLE, "the reply goes out untouched by the late continuation");
}

static void drop_holder_glue(void) { ctrl_wire_drop_xport(&g_w, &k_b, true, CW_TE_LINK); }

// Commands the host sends now, answered OK: true when they were exactly our Disconnect of the central.
static bool our_disconnect(void) {
    drain(0);
    return g_logn == 1 && rd16(g_log[0]) == 0x0406 && rd16(&g_log[0][3]) == LEH && g_log[0][5] == 0x13;
}

static void test_idle_disconnect(void) {
    uint8_t t, m[80], pl[CTRL_WIRE_HELLO_LEN];
    g_down_glue = drop_holder_glue;

    // A holder gone silent: kept at 29.9 s, dropped at 30 s; the link's end frees control and advertising resumes.
    ble_holder_up();
    uint32_t t0 = g_now;   // its HELLO
    tick_to(t0 + BT_LE_IDLE_US - 100000u);
    drain(0);
    CHECK(g_logn == 0 && g_h.le_conn && !g_h.le.idle_drop, "29.9 s after the last request: kept");
    tick_to(t0 + BT_LE_IDLE_US);
    CHECK(our_disconnect() && g_h.le.disc_sent, "30 s: our Disconnect, reason 0x13");
    tick_to(g_now + 500000u);
    drain(0);
    CHECK(g_logn == 0 && g_w.has_peer, "one Disconnect while it is out; control held until the link goes");
    disc_complete(LEH);
    CHECK(!g_h.le_conn && g_down == 1 && !g_w.has_peer && g_h.le.n[BT_LE_N_DISCONNECTS] == 1 && !g_h.le.idle_drop,
          "link down: the holder released through le_link(false)");
    drain(0);
    CHECK(logged(0x200A) >= 0 && (g_h.le.adv & BT_LE_A_ON), "advertising again");

    // HELLO every 3 s for 2 minutes, polled every 0.5 s: never dropped.
    ble_holder_up();
    t0 = g_now;
    bool kept = true;
    for (int i = 1; i <= 240 && kept; i++) {
        tick_to(t0 + (uint32_t)i * 500000u);
        if (i % 6 == 0) {
            central_req(CW_HELLO, (uint16_t)(100 + i), pl, hello_payload(pl, 0x22, false));
            kept = drain_msg(10, &t) && t == (CW_HELLO | CW_REPLY);
        }
        drain(0);
        kept = kept && g_logn == 0 && g_h.le_conn;
    }
    CHECK(kept && g_w.has_peer, "a HELLO every 3 s keeps the central for 120 s");

    // Subscribed, discovering, never a request: ATT traffic is not activity. A failed Disconnect is retried.
    connect_central();
    subscribe(23);
    t0 = g_now;   // the connection
    static const uint8_t rd[3] = { 0x0A, 0x03, 0x00 };
    for (uint32_t s = 5; s < 30; s += 5) {
        tick_to(t0 + s * 1000000u);
        att(rd, 3);
        le_pkt(4);
    }
    tick_to(t0 + BT_LE_IDLE_US - 1u);
    drain(0);
    CHECK(g_logn == 0 && g_h.le_conn, "reads every 5 s: kept until 30 s from the connection");
    tick_to(t0 + BT_LE_IDLE_US);
    CHECK(tx() && g_type == BT_PKT_CMD && rd16(g_out) == 0x0406 && rd16(g_out + 3) == LEH, "30 s from the connection: dropped");
    cc(0x0406, 0x0C);
    CHECK(!g_h.le.disc_sent && our_disconnect(), "a refused Disconnect goes again");
    disc_complete(LEH);
    CHECK(!g_h.le_conn && g_down == 1, "down");

    // Unsubscribed, sending a HELLO every 3 s: each dropped unrun, none counts, dropped at 30 s.
    connect_central();
    ctrl_wire_init(&g_w);
    ctrl_wire_config(&g_w, &k_u, true, true, 0, NULL);
    ctrl_wire_config_ble(&g_w, &k_b, true);
    t0 = g_now;
    uint16_t lost0 = g_h.le.n[BT_LE_N_NOTIFY_OFF];
    for (uint32_t s = 3; s < 30; s += 3) {
        tick_to(t0 + s * 1000000u);
        uint16_t k = wreq(m, CW_HELLO, (uint16_t)s, pl, hello_payload(pl, 0x22, false));
        send_request(m, k, 19, false);
        ble_dispatch();
    }
    CHECK(g_h.le.n[BT_LE_N_NOTIFY_OFF] == lost0 + 9 && !g_w.has_peer, "nine HELLOs without notifications: none ran");
    tick_to(t0 + BT_LE_IDLE_US);
    CHECK(our_disconnect(), "dropped 30 s after the connection");
    disc_complete(LEH);
    g_down_glue = NULL;
}

#ifdef WL_SHARE_WIFI_STREAMS
// bt_audio.c reach_sync() for BLE: the hold (Wi-Fi control on), then the classic and LE drops of one pass.
static WlHold g_wh;
static void hold_pass(bool playing, bool wifi_ctrl) {
    wl_share_hold_pass(&g_wh, playing, true, g_now);
    bool held = wl_share_hold_on(&g_wh, g_now);
    bt_host_scan_hold(&g_h, held);
    bt_le_hold(&g_h, wl_share_le_held(held, wifi_ctrl));
    if (wl_share_bt_drop(&g_wh, g_h.connected, false, g_h.disc_sent, g_now)) bt_host_disconnect(&g_h);
    if (wl_share_le_drop(&g_wh, g_h.le_conn, wifi_ctrl, g_h.le.disc_sent, g_now)) bt_le_hold_drop(&g_h);
}

// Every command the host sends now, answered OK; true when the Disconnect for handle (reason 0x13) is among them.
static bool sent_disc(uint16_t handle) {
    drain(0);
    for (int i = 0; i < g_logn; i++)
        if (rd16(g_log[i]) == 0x0406 && rd16(&g_log[i][3]) == handle && g_log[i][5] == 0x13) return true;
    return false;
}

// The Wi-Fi stream hold on the BLE side: advertising off and back exactly as configured, the central dropped
// (a failed Disconnect retried after 1 to 2 s), its control holder released for a Wi-Fi client, centrals
// refused under the hold, and BLE left alone while Wi-Fi control is off.
static void test_wifi_hold(void) {
    uint8_t t, m[80], pl[CTRL_WIRE_HELLO_LEN];
    memset(&g_wh, 0, sizeof g_wh);
    g_now = 10000000u;

    // Advertising only: one disable, nothing else; the configured state is untouched; back with one enable.
    host_up(true);
    drain(0);
    CHECK(g_h.le.adv & BT_LE_A_ON, "advertising");
    hold_pass(true, true);
    drain(0);
    CHECK(g_logn == 1 && rd16(g_log[0]) == 0x200A && g_log[0][3] == 0 && !(g_h.le.adv & BT_LE_A_ON) && g_h.ops.le_on &&
          (g_h.le.hold & BT_LE_H_ON), "held: advertising disabled, BLE control still configured on");
    for (int i = 0; i < 10; i++) {
        g_now += 400000u;
        hold_pass(i < 5, true);
    }
    drain(0);
    CHECK(g_logn == 0 && !(g_h.le.adv & BT_LE_A_ON), "held through the stream and its tail: nothing sent");
    bt_host_rename(&g_h);   // a rename under the hold: the scan response waits, advertising stays off
    drain(0);
    CHECK(logged(0x200A) < 0, "a rename under the hold: advertising stays off");
    g_now += WL_SHARE_HOLD_US;
    hold_pass(false, true);
    drain(0);
    CHECK(logged(0x200A) >= 0 && g_log[g_logn - 1][3] == 1 && (g_h.le.adv & BT_LE_A_ON) && !g_h.le.hold,
          "hold over: advertising enabled again (%d commands)", g_logn);

    // Configured off: nothing under the hold and nothing after it.
    host_up(false);
    drain(0);
    hold_pass(true, true);
    drain(0);
    CHECK(g_logn == 0, "BLE off, held: nothing");
    g_now += WL_SHARE_HOLD_US + 1000u;
    hold_pass(false, true);
    drain(0);
    CHECK(g_logn == 0 && !(g_h.le.adv & BT_LE_A_ON), "BLE off, hold over: advertising stays off");
    // Switched on under the hold: it starts once the hold ends.
    hold_pass(true, true);
    bt_le_enable(&g_h, true);
    drain(0);
    CHECK(logged(0x200A) < 0 && !(g_h.le.adv & BT_LE_A_ON), "switched on under the hold: not advertised yet");
    g_now += WL_SHARE_HOLD_US + 1000u;
    hold_pass(false, true);
    drain(0);
    CHECK(logged(0x200A) >= 0 && (g_h.le.adv & BT_LE_A_ON), "then advertised once the hold ends");

    // A central holding control, a classic link up too: both Disconnects in one pass, distinct handles.
    g_down_glue = drop_holder_glue;
    ble_holder_up();
    g_h.connected = true;
    g_h.handle = BRH;
    hold_pass(true, true);
    bool br = false, le = false;
    for (int i = 0; i < 8 && tx(); i++) {   // the LE Disconnect refused by the controller, the rest OK
        uint16_t op = rd16(g_out), hd = rd16(g_out + 3);
        CHECK(g_type == BT_PKT_CMD && (op != 0x0406 || g_out[5] == 0x13), "commands only, Disconnects with 0x13");
        br |= op == 0x0406 && hd == BRH;
        le |= op == 0x0406 && hd == LEH;
        cc(op, op == 0x0406 && hd == LEH ? 0x0C : 0);
    }
    CHECK(br && le && g_h.disc_sent && !g_h.le.disc_sent && g_h.le_conn, "one pass: classic and LE Disconnects; the LE one refused");
    CHECK(g_w.has_peer && ctrl_wire_addr_ble(&g_w.peer), "control held while the LE link is up");
    // No retry for 1 s at least, then one; the classic link is not touched again.
    g_now += 100000u;
    hold_pass(true, true);
    drain(0);
    CHECK(g_logn == 0, "a failed LE Disconnect: not again at once");
    for (int i = 0; i < 25 && !g_logn; i++) {
        g_now += 100000u;
        hold_pass(true, true);
        drain(0);
    }
    CHECK(g_logn == 1 && rd16(g_log[0]) == 0x0406 && rd16(&g_log[0][3]) == LEH, "retried 1 to 2 s later, LE only");
    // Mid-flight when the link goes: a half-gathered request and a notification going out.
    uint16_t k = wreq(m, CW_HELLO, 9, pl, hello_payload(pl, 0x22, false));
    frag_write(m, 0, 19, BT_FRAG_FIRST | 0);
    g_pending = 1;
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    (void)k;
    disc_complete(LEH);
    CHECK(!g_h.le_conn && g_down == 1 && !g_w.has_peer && g_w.out_wait == CW_OW_NONE && g_h.le.mst == BT_LE_M_IDLE &&
          g_commits == 0 && g_pending == 1 && !(g_h.le.hold & BT_LE_H_DROP),
          "link down: holder released, request discarded, the notification not popped");
    drain(0);
    CHECK(logged(0x200A) < 0, "no advertising after the drop while held");
    // A Wi-Fi client claims control at once, with no take.
    k = wreq(m, CW_HELLO, 1, pl, hello_payload(pl, 0x33, false));
    ctrl_wire_rx(&g_w, &k_u, NULL, &UDP_A, false, m, k);
    CHECK(g_w.has_peer && g_w.peer.ip == UDP_A.ip && !g_w.taken_owed, "a Wi-Fi client takes control at once");
    ctrl_wire_poll2(&g_w, &k_u, NULL, &k_b, NULL);
    CHECK(g_commits == 1 && g_pending == 0, "the waiting notification goes to it, popped once");
    // A central completing under the hold is refused at once and never reaches the holder.
    uint16_t rej = g_h.le.n[BT_LE_N_REJECTS];
    int up0 = g_up;
    conn_complete(LEH, 1, 0);
    CHECK(!g_h.le_conn && g_up == up0 && g_h.le.n[BT_LE_N_REJECTS] == rej + 1 && sent_disc(LEH),
          "a central under the hold: refused with 0x13, no link up");
    CHECK(g_w.has_peer && g_w.peer.ip == UDP_A.ip, "the Wi-Fi holder unaffected");
    // The hold over: advertising back, the Wi-Fi holder kept.
    g_h.connected = false;
    g_now += WL_SHARE_HOLD_US + 1000u;
    hold_pass(false, true);
    drain(0);
    CHECK(logged(0x200A) >= 0 && (g_h.le.adv & BT_LE_A_ON) && g_w.peer.ip == UDP_A.ip, "hold over: advertising back");

    // Wi-Fi control off: BLE is the only wireless control, so the hold leaves it alone.
    ble_holder_up();
    g_now += 1000000u;
    for (int i = 0; i < 20; i++) {
        g_now += 250000u;
        hold_pass(true, false);
    }
    drain(0);
    CHECK(g_logn == 0 && g_h.le_conn && g_w.has_peer && !g_h.le.hold, "Wi-Fi control off: the central and its control kept");
    central_req(CW_GET, 2, NULL, 0);
    CHECK(drain_msg(10, &t) && t == (CW_GET | CW_REPLY), "and it is answered");
    disc_complete(LEH);
    drain(0);
    CHECK(logged(0x200A) >= 0 && (g_h.le.adv & BT_LE_A_ON), "Wi-Fi control off: advertising through the stream");
    // Wi-Fi control switched on mid-stream: held from the next pass.
    hold_pass(true, true);
    drain(0);
    CHECK(logged(0x200A) >= 0 && !(g_h.le.adv & BT_LE_A_ON), "Wi-Fi control on mid-stream: advertising off");
    g_down_glue = NULL;
}
#endif

static void test_fuzz(long rounds) {
    srand(11);
    connect_central();
    subscribe(247);
    for (long i = 0; i < rounds; i++) {
        uint8_t p[300];
        uint16_t n = (uint16_t)(rand() % 64);
        for (uint16_t k = 0; k < n; k++) p[k] = (uint8_t)rand();
        int what = rand() % 10;
        if (what < 6) {
            if (n >= 4) {
                wr16(p, (uint16_t)(LEH | (rand() & 1 ? 0x2000u : 0x1000u)));
                wr16(p + 2, (uint16_t)(n - 4u));
                if (n >= 8 && (rand() & 1)) wr16(p + 6, (uint16_t)(4 + rand() % 3));
                if (n >= 9 && (rand() & 1)) p[8] = (uint8_t)(rand() & 1 ? 0x52 : 0x12);
                if (n >= 11 && (rand() & 1)) wr16(p + 9, BT_GATT_H_CMD);
            }
            bt_host_rx(&g_h, BT_PKT_ACL, p, n, g_now);
        } else if (what < 8) {
            p[0] = (uint8_t)(1 + rand() % 7);
            if (n > 3) wr16(p + 1, LEH);
            meta(p, (uint8_t)n);
            if (!g_h.le_conn) conn_complete(LEH, 1, 0);
        } else {
            for (int k = 0; k < 4 && tx(); k++)
                if (g_type == BT_PKT_CMD) cc(rd16(g_out), 0);
            nocp(LEH, 1);
            uint16_t cap, len;
            if (g_h.le.mst == BT_LE_M_REQ && bt_le_req(&g_h, &len)) {
                bt_le_req_done(&g_h);
                if (bt_le_msg_buf(&g_h, &cap)) bt_le_msg_send(&g_h, (uint16_t)(1 + rand() % BT_LE_MSG_MAX));
            }
            tick_to(g_now + (uint32_t)(rand() % 3000000));
            const BtLe *l = &g_h.le;
            if (g_h.le_conn && ((l->mst == BT_LE_M_RX && (int32_t)(g_now - l->frag_at) >= (int32_t)BT_LE_RX_TIMEOUT_US) ||
                                (!l->idle_drop && (int32_t)(g_now - l->req_at) >= (int32_t)BT_LE_IDLE_US))) {
                CHECK(0, "fuzz: a timeout missed at round %ld", i);
                break;
            }
            if (l->disc_sent) disc_complete(LEH);
        }
        if (g_h.le.rsp_len > BT_LE_RSP || g_h.le.mlen > BT_LE_MSG_MAX || g_h.le_credits > g_h.le.credits_max) {
            CHECK(0, "fuzz: state out of bounds at round %ld", i);
            break;
        }
    }
    CHECK(g_h.le.n[BT_LE_N_ATT_IN] > 0 && g_h.le.n[BT_LE_N_DISCONNECTS] > 0, "fuzz reached ATT and the idle drop");
}

int main(int argc, char **argv) {
    test_script_and_advertising();
    test_connection();
    test_fixed_channels();
    test_messages();
    test_continuations();
    test_notify_commit();
    test_notify_gate();
    test_rx_timeout();
    test_idle_disconnect();
#ifdef WL_SHARE_WIFI_STREAMS
    test_wifi_hold();
#endif
    test_fuzz(argc > 1 ? atol(argv[1]) : 100000);
    return test_summary("bt_le_test");
}
