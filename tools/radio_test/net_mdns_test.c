/*
 * net_mdns_test.c: mDNS and DNS-SD responder and IGMP (net_mdns.c), driven through radio_boot's
 * frame callbacks, plus a fuzz loop over malformed packets. research_wifi.md 5.7 and 5.8.
 *   net_mdns_test [fuzz packets]   (default 200,000)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fake_radio.h"
#include "net_mdns.h"
#include "net_test_util.h"
#include "radio_boot.h"
#include "test_util.h"

static FakeRadio F;
static RadioBoot RB;
static NetMdns M;

static const uint8_t MAC[6] = { 0x2C, 0xCF, 0x67, 0x9F, 0xA7, 0xE8 };
static const uint8_t PEER[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
static const uint8_t MCMAC[6] = { 0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB };
static const uint8_t ALLMAC[6] = { 0x01, 0x00, 0x5E, 0x00, 0x00, 0x01 };
// The firmware's split: a flash template ending in "sn=", and the USB serial (placeholder) appended.
#define TXT_HEAD "txtvers=1\nwire=1\nvc=1\nplat=rp2040\nfw=1.1.7-beta3\nsn="
#define SERIAL   "0123456789ABCDEF"
static const char TXT_T[] = TXT_HEAD;
static char SN[] = SERIAL;
static const char TXT[] = TXT_HEAD SERIAL;   // what goes on the wire
static const uint32_t IP = 0xC0A80120u;      // 192.168.1.32
static const uint32_t PEER_IP = 0xC0A8010Au; // 192.168.1.10
static const uint32_t GROUP = 0xE00000FBu;
static const uint16_t PORT = 43715;

static uint32_t T;   // test clock, us
static uint32_t g_gate_polls, g_gate_skips;
static uint8_t out[RADIO_PKT_BYTES];
static uint16_t out_len;

// ---- set-up and plumbing ----

static void set_time(uint32_t t) {
    T = t;
    F.now = t;
}

// Completes a queued mcast_list SET the way the radio would, after checking its bytes.
static void complete_ioctl(int32_t status, int expect_count) {
    RadioSvc *s = &RB.svc;
    CHECK(s->ioctl_state == RADIO_IOCTL_QUEUED, "an ioctl is queued (state %u)", s->ioctl_state);
    const uint8_t *p = radio_pkt + SDPCM_CTL_HDR_LEN;
    CHECK(memcmp(p, "mcast_list", 11) == 0, "the ioctl is mcast_list");
    CHECK(p[11] == expect_count && p[12] == 0 && p[13] == 0 && p[14] == 0, "list count %d (got %u)", expect_count, p[11]);
    if (expect_count == 2) {
        static const uint8_t want[12] = { 1, 0, 0x5E, 0, 0, 0xFB, 1, 0, 0x5E, 0, 0, 0x01 };
        CHECK(memcmp(p + 15, want, 12) == 0, "list holds 224.0.0.251 and 224.0.0.1");
    }
    s->ioctl_state = RADIO_IOCTL_DONE;
    s->ioctl_status = status;
}

static void setup(void) {
    if (F.ram) fake_free(&F);
    fake_init(&F);
    radio_boot_init(&RB, &fake_ops, &F, NULL);
    memcpy(RB.mac, MAC, 6);
    RB.svc.sdpcm.credit = 16;
    NetIf *n = &RB.net;
    n->link = true;
    n->ip = IP;
    n->dhcp.state = DHCP_BOUND;
    n->dhcp.addr = IP;
    n->dhcp.mask = 0xFFFFFF00u;
    net_mdns_init(&M, n, TXT_T, SN);
    set_time(1000000);
    net_mdns_config(&M, true, PORT, T);
}

// One poll; a frame sent is copied to out. Returns true when one was sent.
static bool poll_at(uint32_t t, bool busy) {
    set_time(t);
    RB.svc.tx_eth_len = 0;
    out_len = 0;
    // The poll gate's promise: a pass net_mdns_due() turns down would change and send nothing.
    bool due = net_mdns_due(&M, &RB.net, T);
    NetMdns m0;
    memcpy(&m0, &M, sizeof M);
    bool mc0 = RB.net.mc_on;
    uint8_t io0 = RB.svc.ioctl_state;
    net_mdns_poll(&M, &RB.net, &RB.svc, T, busy);
    g_gate_polls++;
    if (!due) {
        g_gate_skips++;
        CHECK(!memcmp(&m0, &M, sizeof M) && mc0 == RB.net.mc_on && io0 == RB.svc.ioctl_state && !RB.svc.tx_eth_len,
              "gate: a poll net_mdns_due() declined changed state or sent (state %u)", M.state);
    }
    if (!RB.svc.tx_eth_len) return false;
    out_len = (uint16_t)(RB.svc.tx_eth_len - RADIO_ETH_OFF);
    memcpy(out, radio_pkt + RADIO_ETH_OFF, out_len);
    RB.svc.tx_eth_len = 0;
    return true;
}

// Polls every ms until a frame goes out or limit_us passes.
static bool run_until_frame(uint32_t limit_us) {
    uint32_t end = T + limit_us;
    while ((int32_t)(T - end) < 0)
        if (poll_at(T + 1000, false)) return true;
    return false;
}

// Joins: mcast_list add ioctl, then probes start. Returns after the group is confirmed.
static void join(void) {
    poll_at(T, false);
    complete_ioctl(0, 2);
    poll_at(T + 1000, false);
    CHECK(RB.net.mc_on && M.state == MDNS_PROBE && M.igmp == 2, "joined: multicast on, probing, 2 reports owed");
}

static bool is_igmp(void) { return out_len >= 38 && out[23] == 2; }

// Runs probes and announcements to ON, collecting how many of each went out.
static void to_on(int *probes, int *announces, int *reports) {
    *probes = *announces = *reports = 0;
    for (int i = 0; i < 4000 && M.state != MDNS_ON; i++) {
        if (!poll_at(T + 1000, false)) continue;
        if (is_igmp()) (*reports)++;
        else if (out[42 + 2] == 0) (*probes)++;
        else (*announces)++;
    }
}

// As run_until_frame, skipping IGMP reports.
static bool run_until_mdns(uint32_t limit_us) {
    uint32_t end = T + limit_us;
    while ((int32_t)(T - end) < 0)
        if (poll_at(T + 1000, false) && !is_igmp()) return true;
    return false;
}

static void bring_up(void) {
    setup();
    join();
    int p, a, r;
    to_on(&p, &a, &r);
    // Let the announcements' one-second limit pass.
    for (int i = 0; i < 1200; i++) poll_at(T + 1000, false);
}

// mDNS frame to the group from a peer. Returns true when the filter took it.
static bool deliver_frame(uint8_t *f, uint16_t len) {
    uint16_t have = len < RADIO_ETH_MAX ? len : (uint16_t)RADIO_ETH_MAX;
    RadioSvc *s = &RB.svc;
    if (!s->eth_filter(s->ev_ctx, f, have < 14 ? have : 14, len)) return false;
    memcpy(radio_pkt + RADIO_ETH_OFF, f, have);
    s->tx_eth_len = 0;
    s->on_eth(s->ev_ctx, s, radio_pkt + RADIO_ETH_OFF, have, len);
    return true;
}

static bool deliver(const uint8_t *dns, uint16_t n, uint32_t src, uint16_t sport, const uint8_t smac[6]) {
    static uint8_t f[2048];
    memcpy(f + 42, dns, n);
    uint16_t len = t_udp(f, MCMAC, smac, src, GROUP, sport, 5353, n);
    return deliver_frame(f, len);
}

// ---- DNS message building (uncompressed unless asked) ----

typedef struct {
    uint8_t b[1500];
    uint16_t n;
} Msg;

static void m_hdr(Msg *m, uint16_t id, uint16_t flags, uint16_t qd, uint16_t an, uint16_t ns, uint16_t ar) {
    memset(m, 0, sizeof *m);
    t_put16(m->b, id);
    t_put16(m->b + 2, flags);
    t_put16(m->b + 4, qd);
    t_put16(m->b + 6, an);
    t_put16(m->b + 8, ns);
    t_put16(m->b + 10, ar);
    m->n = 12;
}

static void m_name(Msg *m, const char *dotted) {
    const char *p = dotted;
    while (*p) {
        const char *e = strchr(p, '.');
        size_t k = e ? (size_t)(e - p) : strlen(p);
        m->b[m->n++] = (uint8_t)k;
        memcpy(m->b + m->n, p, k);
        m->n = (uint16_t)(m->n + k);
        p += k;
        if (*p == '.') p++;
    }
    m->b[m->n++] = 0;
}

static void m_u16(Msg *m, uint16_t v) { t_put16(m->b + m->n, v); m->n += 2; }
static void m_u32(Msg *m, uint32_t v) { t_put32(m->b + m->n, v); m->n += 4; }

static void m_q(Msg *m, const char *name, uint16_t type, uint16_t cls) {
    m_name(m, name);
    m_u16(m, type);
    m_u16(m, cls);
}

// Record with rdata already encoded.
static void m_rr(Msg *m, const char *name, uint16_t type, uint16_t cls, uint32_t ttl, const uint8_t *rd, uint16_t rdlen) {
    m_name(m, name);
    m_u16(m, type);
    m_u16(m, cls);
    m_u32(m, ttl);
    m_u16(m, rdlen);
    memcpy(m->b + m->n, rd, rdlen);
    m->n = (uint16_t)(m->n + rdlen);
}

static uint16_t enc_name(uint8_t *o, const char *dotted) {
    Msg t;
    t.n = 0;
    m_name(&t, dotted);
    memcpy(o, t.b, t.n);
    return t.n;
}

static uint16_t enc_txt_of(uint8_t *o, const char *p) {
    uint16_t k = 0;
    while (*p) {
        const char *e = strchr(p, '\n');
        size_t len = e ? (size_t)(e - p) : strlen(p);
        o[k++] = (uint8_t)len;
        memcpy(o + k, p, len);
        k = (uint16_t)(k + len);
        p += len;
        if (*p) p++;
    }
    return k;
}

static uint16_t enc_txt(uint8_t *o) { return enc_txt_of(o, TXT); }

static bool query(const char *name, uint16_t type) {
    Msg m;
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    m_q(&m, name, type, 1);
    return deliver(m.b, m.n, PEER_IP, 5353, PEER);
}

// ---- independent decoder: checks every compression pointer and expands names ----

typedef struct {
    char name[256];
    uint16_t type, cls, rdlen, rd;
    uint32_t ttl;
    char rname[256];   // PTR target, SRV target, NSEC next name
} DRec;

typedef struct {
    const uint8_t *d;
    uint16_t n;
    bool label_at[1500];
    uint16_t id, flags, qd, an, ns, ar;
    DRec q[4];
    DRec r[16];
    int nr;
} Dec;

// Strict: a pointer must target the start of a label already read, before the pointer.
static bool d_name(Dec *x, uint16_t *off, char *outname, bool mark) {
    uint16_t p = *off;
    bool jumped = false;
    int hops = 0;
    size_t on = 0;
    outname[0] = 0;
    for (;;) {
        if (p >= x->n) return false;
        uint8_t c = x->d[p];
        if (c == 0) {
            if (!jumped) *off = (uint16_t)(p + 1);
            break;
        }
        if ((c & 0xC0) == 0xC0) {
            if (p + 1 >= x->n) return false;
            uint16_t t = (uint16_t)(((c & 0x3F) << 8) | x->d[p + 1]);
            if (t >= p || !x->label_at[t] || ++hops > 20) return false;
            if (!jumped) *off = (uint16_t)(p + 2);
            jumped = true;
            p = t;
            continue;
        }
        if (c > 63 || p + 1 + c > x->n) return false;
        if (mark && !jumped) x->label_at[p] = true;
        if (on) outname[on++] = '.';
        memcpy(outname + on, x->d + p + 1, c);
        on += c;
        outname[on] = 0;
        p = (uint16_t)(p + 1 + c);
    }
    return true;
}

static bool decode(Dec *x, const uint8_t *d, uint16_t n) {
    memset(x, 0, sizeof *x);
    x->d = d;
    x->n = n;
    if (n < 12) return false;
    x->id = t_get16(d);
    x->flags = t_get16(d + 2);
    x->qd = t_get16(d + 4);
    x->an = t_get16(d + 6);
    x->ns = t_get16(d + 8);
    x->ar = t_get16(d + 10);
    uint16_t off = 12;
    if (x->qd > 4 || x->an + x->ns + x->ar > 16) return false;
    for (int i = 0; i < x->qd; i++) {
        if (!d_name(x, &off, x->q[i].name, true) || off + 4 > n) return false;
        x->q[i].type = t_get16(d + off);
        x->q[i].cls = t_get16(d + off + 2);
        off += 4;
    }
    int total = x->an + x->ns + x->ar;
    for (int i = 0; i < total; i++) {
        DRec *r = &x->r[i];
        if (!d_name(x, &off, r->name, true) || off + 10 > n) return false;
        r->type = t_get16(d + off);
        r->cls = t_get16(d + off + 2);
        r->ttl = t_get32(d + off + 4);
        r->rdlen = t_get16(d + off + 8);
        r->rd = (uint16_t)(off + 10);
        if (r->rd + r->rdlen > n) return false;
        uint16_t ro = r->rd;
        if (r->type == 12 || r->type == 47) {
            if (!d_name(x, &ro, r->rname, true)) return false;
        } else if (r->type == 33) {
            ro = (uint16_t)(ro + 6);
            if (!d_name(x, &ro, r->rname, true)) return false;
        }
        off = (uint16_t)(r->rd + r->rdlen);
        x->nr++;
    }
    return off == n;
}

static const DRec *find(const Dec *x, int from, int to, const char *name, uint16_t type) {
    for (int i = from; i < to; i++)
        if (strcasecmp(x->r[i].name, name) == 0 && x->r[i].type == type) return &x->r[i];
    return NULL;
}

// The frame in out as an mDNS packet: multicast to the group, TTL 255, checksums good.
static bool out_mdns(Dec *x) {
    if (out_len < 42 + 12 || !t_udp_valid(out, out_len)) return false;
    bool mc = memcmp(out, MCMAC, 6) == 0 && t_get32(out + 30) == GROUP;
    if (out[22] != 255 || memcmp(out + 6, MAC, 6) != 0 || t_get32(out + 26) != IP || t_get16(out + 34) != 5353) return false;
    if (mc && t_get16(out + 36) != 5353) return false;
    return decode(x, out + 42, (uint16_t)(t_get16(out + 38) - 8));
}

// ---- tests ----

static void test_label(void) {
    NetMdns m;
    memset(&m, 0, sizeof m);
    char b[MDNS_LABEL_MAX];
    CHECK(net_mdns_label(&m, MAC, b) == 9 && strcmp(b, "dspi-a7e8") == 0, "label from the MAC: %s", b);
    m.suffix = 1;
    net_mdns_label(&m, MAC, b);
    CHECK(strcmp(b, "dspi-a7e8-2") == 0, "first rename: %s", b);
    m.suffix = 254;
    CHECK(net_mdns_label(&m, MAC, b) == 13 && strcmp(b, "dspi-a7e8-255") == 0, "largest suffix: %s", b);
}

// The first announcement, byte for byte (compression offsets worked out by hand).
static const uint8_t k_announce[] = {
    0x00, 0x00, 0x84, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00,
    // 12: dspi-a7e8.local A, flush, 120, 192.168.1.32
    9, 'd', 's', 'p', 'i', '-', 'a', '7', 'e', '8', 5, 'l', 'o', 'c', 'a', 'l', 0,
    0x00, 0x01, 0x80, 0x01, 0x00, 0x00, 0x00, 0x78, 0x00, 0x04, 0xC0, 0xA8, 0x01, 0x20,
    // 43: NSEC for the host: only A
    0xC0, 0x0C, 0x00, 0x2F, 0x80, 0x01, 0x00, 0x00, 0x00, 0x78, 0x00, 0x05, 0xC0, 0x0C, 0x00, 0x01, 0x40,
    // 60: _dspi._udp.local PTR, shared, 4500 -> DSPi-a7e8 (at 83)
    5, '_', 'd', 's', 'p', 'i', 4, '_', 'u', 'd', 'p', 0xC0, 0x16,
    0x00, 0x0C, 0x00, 0x01, 0x00, 0x00, 0x11, 0x94, 0x00, 0x0C,
    9, 'D', 'S', 'P', 'i', '-', 'a', '7', 'e', '8', 0xC0, 0x3C,
    // 95: SRV 0 0 43715 dspi-a7e8.local
    0xC0, 0x53, 0x00, 0x21, 0x80, 0x01, 0x00, 0x00, 0x00, 0x78, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0xAA, 0xC3, 0xC0, 0x0C,
    // 115: TXT, flush, 4500, 69 bytes
    0xC0, 0x53, 0x00, 0x10, 0x80, 0x01, 0x00, 0x00, 0x11, 0x94, 0x00, 0x45,
    9, 't', 'x', 't', 'v', 'e', 'r', 's', '=', '1', 6, 'w', 'i', 'r', 'e', '=', '1', 4, 'v', 'c', '=', '1',
    11, 'p', 'l', 'a', 't', '=', 'r', 'p', '2', '0', '4', '0',
    14, 'f', 'w', '=', '1', '.', '1', '.', '7', '-', 'b', 'e', 't', 'a', '3',
    19, 's', 'n', '=', '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'A', 'B', 'C', 'D', 'E', 'F',
    // NSEC for the instance: TXT and SRV
    0xC0, 0x53, 0x00, 0x2F, 0x80, 0x01, 0x00, 0x00, 0x00, 0x78, 0x00, 0x09, 0xC0, 0x53, 0x00, 0x05, 0x00, 0x00, 0x80, 0x00, 0x40,
    // _services._dns-sd._udp.local PTR -> _dspi._udp.local
    9, '_', 's', 'e', 'r', 'v', 'i', 'c', 'e', 's', 7, '_', 'd', 'n', 's', '-', 's', 'd', 0xC0, 0x42,
    0x00, 0x0C, 0x00, 0x01, 0x00, 0x00, 0x11, 0x94, 0x00, 0x02, 0xC0, 0x3C,
};

static void test_startup(void) {
    setup();
    CHECK(!RB.net.mc_on && M.state == MDNS_OFF, "nothing before the first poll");
    poll_at(T, false);
    CHECK(M.state == MDNS_JOIN && !RB.net.mc_on, "joining the group: no multicast taken yet");
    poll_at(T + 1000, false);
    CHECK(M.state == MDNS_JOIN, "waits for the list ioctl");
    complete_ioctl(-1, 2);
    poll_at(T + 1000, false);
    CHECK(M.state == MDNS_JOIN && RB.svc.ioctl_state == RADIO_IOCTL_IDLE, "a refused list is retried later, not now");
    poll_at(T + 500000, false);
    CHECK(RB.svc.ioctl_state == RADIO_IOCTL_IDLE, "no retry within 1 s");
    poll_at(T + 600000, false);
    complete_ioctl(0, 2);
    poll_at(T + 1000, false);
    CHECK(RB.net.mc_on && M.state == MDNS_PROBE, "group joined: probing");
    // Probes, reports and announcements on the wire, with their timing.
    uint32_t t_probe[3] = { 0 }, t_ann[2] = { 0 }, t_rep[2] = { 0 };
    int p = 0, a = 0, r = 0;
    bool golden = false, probes_ok = true, reports_ok = true, ann_ok = true;
    for (int i = 0; i < 4000 && M.state != MDNS_ON; i++) {
        if (!poll_at(T + 1000, false)) continue;
        if (is_igmp()) {
            // Router Alert, TTL 1, report for 224.0.0.251, checksum.
            const uint8_t *ip = out + 14;
            reports_ok &= memcmp(out, MCMAC, 6) == 0 && ip[0] == 0x46 && ip[8] == 1 && ip[20] == 0x94 &&
                          ip[21] == 4 && t_csum(ip, 24, 0) == 0 && t_get32(ip + 16) == GROUP && ip[24] == 0x16 &&
                          t_get32(ip + 28) == GROUP && t_csum(ip + 24, 8, 0) == 0;
            if (r < 2) t_rep[r] = T;
            r++;
            continue;
        }
        Dec x;
        bool ok = out_mdns(&x);
        if (x.flags == 0) {
            probes_ok &= ok && x.qd == 2 && x.ns == 3 && x.an == 0 && strcmp(x.q[0].name, "dspi-a7e8.local") == 0 &&
                         x.q[0].type == 255 && x.q[0].cls == 1 && strcasecmp(x.q[1].name, "dspi-a7e8._dspi._udp.local") == 0 &&
                         find(&x, 0, 3, "dspi-a7e8.local", 1) && find(&x, 0, 3, "DSPi-a7e8._dspi._udp.local", 33) &&
                         find(&x, 0, 3, "DSPi-a7e8._dspi._udp.local", 16) && (x.r[0].cls & 0x8000) == 0;
            if (p < 3) t_probe[p] = T;
            p++;
        } else {
            ann_ok &= ok && x.flags == 0x8400 && x.an == 7;
            if (a == 0) golden = out_len - 42u == sizeof k_announce && memcmp(out + 42, k_announce, sizeof k_announce) == 0;
            if (a < 2) t_ann[a] = T;
            a++;
        }
    }
    CHECK(p == 3 && probes_ok, "three probes, both names, A SRV TXT in authority (%d)", p);
    CHECK(t_probe[1] - t_probe[0] >= 250000 && t_probe[1] - t_probe[0] < 260000 &&
          t_probe[2] - t_probe[1] >= 250000 && t_probe[2] - t_probe[1] < 260000, "probes 250 ms apart");
    CHECK(a == 2 && ann_ok, "two announcements (%d)", a);
    CHECK(t_ann[0] - t_probe[2] >= 250000 && t_ann[1] - t_ann[0] >= 1000000 && t_ann[1] - t_ann[0] < 1010000,
          "announce 250 ms after the last probe, then 1 s apart");
    CHECK(golden, "first announcement matches the expected bytes");
    CHECK(r == 2 && reports_ok && t_rep[1] - t_rep[0] >= 1000000, "two IGMPv2 reports 1 s apart (%d)", r);
    CHECK(M.state == MDNS_ON && M.st.probes == 3 && M.st.responses == 2, "ON after the second announcement");
}

// Every pass busy (a long tail, a bus transfer): the list write is held, but 100 ms at most.
static void test_busy_join(void) {
    setup();
    poll_at(T, true);
    uint32_t t0 = T;
    while (RB.svc.ioctl_state == RADIO_IOCTL_IDLE && T - t0 < 1000000u) poll_at(T + 1000, true);
    CHECK(M.state == MDNS_JOIN && RB.svc.ioctl_state != RADIO_IOCTL_IDLE && T - t0 > 50000u && T - t0 <= 101000u,
          "busy passes hold the list write about 100 ms, not for good (%u us)", (unsigned)(T - t0));
    complete_ioctl(0, 2);
    poll_at(T + 1000, true);
    CHECK(RB.net.mc_on && M.state == MDNS_PROBE, "joined through busy passes");
}

// Switched on or off long after the last timer: the list ioctl goes out at once. The us clock
// wraps in 71.6 min, so a timer left behind reads as future for half of every wrap.
static void test_late_switch(void) {
    setup();
    net_mdns_config(&M, false, PORT, T);
    poll_at(T + 1000, false);
    set_time(T + 0x80000000u + 1000000u);
    net_mdns_config(&M, true, PORT, T);
    poll_at(T, false);
    poll_at(T + 1000, false);
    CHECK(RB.svc.ioctl_state == RADIO_IOCTL_QUEUED, "late enable: the group join is asked for at once");
    complete_ioctl(0, 2);
    poll_at(T + 1000, false);
    CHECK(M.state == MDNS_PROBE, "late enable: probing");

    bring_up();
    poll_at(T + 0x90000000u, false);   // about 40 min of quiet
    net_mdns_config(&M, false, PORT, T);
    poll_at(T + 1000, false);
    CHECK(M.state == MDNS_OFF, "late disable: goodbye sent");
    poll_at(T + 1000, false);
    CHECK(RB.svc.ioctl_state == RADIO_IOCTL_QUEUED, "late disable: the list clear is asked for at once");
    complete_ioctl(0, 0);
    poll_at(T + 1000, false);
}

static void test_browse(void) {
    bring_up();
    uint16_t r0 = M.st.responses;
    CHECK(query("_dspi._udp.local", 12), "PTR query taken");
    CHECK(M.pend == MR_PTR, "PTR owed");
    CHECK(!poll_at(T + 15000, false), "shared answer waits at least 20 ms");
    CHECK(run_until_frame(130000), "answered within 120 ms");
    Dec x;
    CHECK(out_mdns(&x) && x.flags == 0x8400 && x.an == 1 && x.ar == 5, "1 answer, 5 additional (an %u ar %u)", x.an, x.ar);
    const DRec *ptr = find(&x, 0, 1, "_dspi._udp.local", 12);
    CHECK(ptr && strcasecmp(ptr->rname, "dspi-a7e8._dspi._udp.local") == 0 && ptr->ttl == 4500 && ptr->cls == 1,
          "PTR to the instance, shared, 4500 s");
    const DRec *srv = find(&x, 1, 6, "dspi-a7e8._dspi._udp.local", 33);
    CHECK(srv && t_get16(out + 42 + srv->rd + 4) == PORT && strcasecmp(srv->rname, "dspi-a7e8.local") == 0 &&
          srv->ttl == 120 && srv->cls == 0x8001, "SRV: port 43715, target, flush");
    const DRec *a = find(&x, 1, 6, "dspi-a7e8.local", 1);
    CHECK(a && a->rdlen == 4 && t_get32(out + 42 + a->rd) == IP && a->cls == 0x8001, "A additional");
    const DRec *txt = find(&x, 1, 6, "dspi-a7e8._dspi._udp.local", 16);
    uint8_t tx[128];
    uint16_t tl = enc_txt(tx);
    CHECK(txt && txt->rdlen == tl && memcmp(out + 42 + txt->rd, tx, tl) == 0, "TXT additional, keys in order");
    CHECK(find(&x, 1, 6, "dspi-a7e8.local", 47) && find(&x, 1, 6, "dspi-a7e8._dspi._udp.local", 47), "both NSECs");
    CHECK(M.st.responses == r0 + 1 && M.st.answered >= 1 && M.pend == 0, "one response, nothing owed");

    // Services meta query.
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("_services._dns-sd._udp.local", 12);
    CHECK(run_until_frame(130000) && out_mdns(&x) && x.an == 1 && x.ar == 0, "meta query answered");
    CHECK(find(&x, 0, 1, "_services._dns-sd._udp.local", 12) &&
          strcasecmp(x.r[0].rname, "_dspi._udp.local") == 0, "meta PTR to _dspi._udp.local");
}

static void test_known_answer(void) {
    bring_up();
    uint8_t rd[64];
    uint16_t k = enc_name(rd, "DSPi-a7e8._dspi._udp.local");
    Msg m;
    m_hdr(&m, 0, 0, 1, 1, 0, 0);
    m_q(&m, "_dspi._udp.local", 12, 1);
    m_rr(&m, "_dspi._udp.local", 12, 1, 4500, rd, k);
    uint16_t kn = M.st.known;
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.pend == 0 && M.st.known == kn + 1, "known answer with full TTL: nothing owed");
    CHECK(!run_until_frame(200000), "and nothing sent");
    m_hdr(&m, 0, 0, 1, 1, 0, 0);
    m_q(&m, "_dspi._udp.local", 12, 1);
    m_rr(&m, "_dspi._udp.local", 12, 1, 2249, rd, k);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.pend == MR_PTR, "known answer under half its TTL: answered");
    run_until_frame(200000);
    // A known answer for a different instance does not suppress ours.
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    k = enc_name(rd, "other._dspi._udp.local");
    m_hdr(&m, 0, 0, 1, 1, 0, 0);
    m_q(&m, "_dspi._udp.local", 12, 1);
    m_rr(&m, "_dspi._udp.local", 12, 1, 4500, rd, k);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.pend == MR_PTR, "another instance in the known answers: still answered");
    run_until_frame(200000);
    // A with our address as a known answer.
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    uint8_t ip[4];
    t_put32(ip, IP);
    m_hdr(&m, 0, 0, 1, 1, 0, 0);
    m_q(&m, "dspi-a7e8.local", 1, 1);
    m_rr(&m, "dspi-a7e8.local", 1, 0x8001, 120, ip, 4);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.pend == 0, "A known answer suppresses the A answer");
}

static void test_host_queries(void) {
    bring_up();
    Dec x;
    CHECK(query("dspi-a7e8.local", 1) && M.pend == MR_A, "A query");
    CHECK(poll_at(T + 1000, false) && out_mdns(&x), "unique answer sent at once");
    CHECK(x.an == 1 && x.ar == 1 && find(&x, 0, 1, "dspi-a7e8.local", 1) && find(&x, 1, 2, "dspi-a7e8.local", 47),
          "A answer, NSEC additional");
    // Second A query within a second: held by the per-record limit.
    uint16_t lim = M.st.limited;
    query("DSPI-A7E8.LOCAL", 1);
    CHECK(!poll_at(T + 1000, false) && M.pend == MR_A && M.st.limited > lim, "held: one multicast per record per second");
    CHECK(run_until_frame(1100000) && out_mdns(&x) && x.an == 1, "sent once the second has passed");
    // AAAA: NSEC answer, A additional.
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("dspi-a7e8.local", 28);
    CHECK(poll_at(T + 1000, false) && out_mdns(&x) && x.an == 1 && find(&x, 0, 1, "dspi-a7e8.local", 47) &&
          find(&x, 1, 2, "dspi-a7e8.local", 1), "AAAA: NSEC answer, A additional");
    const DRec *ns = find(&x, 0, 1, "dspi-a7e8.local", 47);
    CHECK(ns && ns->rdlen == 5 && out[42 + ns->rd + 2] == 0 && out[42 + ns->rd + 3] == 1 && out[42 + ns->rd + 4] == 0x40,
          "NSEC bitmap: A only");
    // SRV and TXT.
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("DSPi-a7e8._dspi._udp.local", 33);
    CHECK(poll_at(T + 1000, false) && out_mdns(&x) && x.an == 1 && find(&x, 0, 1, "dspi-a7e8._dspi._udp.local", 33) &&
          find(&x, 1, 3, "dspi-a7e8.local", 1), "SRV with the A additional");
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("dspi-a7e8._dspi._udp.local", 16);
    CHECK(poll_at(T + 1000, false) && out_mdns(&x) && x.an == 1 && x.ar == 0 && find(&x, 0, 1, "dspi-a7e8._dspi._udp.local", 16),
          "TXT alone");
    // Names that are not ours.
    uint16_t ans = M.st.answered;
    query("dspi-a7e9.local", 1);
    query("dspi-a7e8.lan", 1);
    query("_http._tcp.local", 12);
    query("x.dspi-a7e8.local", 1);
    CHECK(M.st.answered == ans && M.pend == 0, "other names ignored");
    // Two questions, the second compressed against the first.
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    Msg m;
    m_hdr(&m, 0, 0, 2, 0, 0, 0);
    m_q(&m, "_dspi._udp.local", 12, 1);
    uint16_t at = m.n;
    m.b[m.n++] = 9;
    memcpy(m.b + m.n, "dspi-a7e8", 9);
    m.n += 9;
    m.b[m.n++] = 0xC0;
    m.b[m.n++] = 12 + 6 + 5;   // "local" inside the first name
    m_u16(&m, 1);
    m_u16(&m, 1);
    (void)at;
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.pend == (MR_PTR | MR_A), "compressed second question understood");
}

static void test_legacy(void) {
    bring_up();
    Msg m;
    m_hdr(&m, 0xBEEF, 0, 1, 0, 0, 0);
    m_q(&m, "dspi-a7e8.local", 1, 1);
    deliver(m.b, m.n, PEER_IP, 50123, PEER);
    CHECK(M.lg_ans == MR_A && M.pend == 0, "legacy query owed as unicast");
    CHECK(poll_at(T + 1000, false), "legacy reply sent");
    Dec x;
    CHECK(t_udp_valid(out, out_len) && memcmp(out, PEER, 6) == 0 && t_get32(out + 30) == PEER_IP &&
          t_get16(out + 36) == 50123 && t_get16(out + 34) == 5353 && out[22] == 255, "unicast to the querier's port");
    CHECK(decode(&x, out + 42, (uint16_t)(out_len - 42)) && x.id == 0xBEEF && x.qd == 1 &&
          strcmp(x.q[0].name, "dspi-a7e8.local") == 0 && x.q[0].type == 1, "id and question copied");
    const DRec *a = find(&x, 0, x.an, "dspi-a7e8.local", 1);
    CHECK(a && a->ttl == 10 && a->cls == 1, "TTL 10, no cache-flush bit");
    CHECK(M.st.legacy == 1, "counted");
    // A second legacy query while one is owed is dropped (the querier resends).
    deliver(m.b, m.n, PEER_IP, 50123, PEER);
    deliver(m.b, m.n, PEER_IP, 50124, PEER);
    CHECK(M.st.tx_lost >= 1 && M.lg_ans, "one owed at a time");
    // Legacy queries are not held by the multicast limit.
    CHECK(poll_at(T + 1000, false) && t_get16(out + 36) == 50123, "sent regardless of the limit");
}

static void test_conflicts(void) {
    // While probing: any response using our name renames.
    setup();
    join();
    CHECK(M.state == MDNS_PROBE, "probing");
    uint8_t ip[4];
    t_put32(ip, 0xC0A80163u);
    Msg m;
    m_hdr(&m, 0, 0x8400, 0, 1, 0, 0);
    m_rr(&m, "dspi-a7e8.local", 1, 0x8001, 120, ip, 4);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.suffix == 1 && M.state == MDNS_PROBE && M.count == 0 && M.st.conflicts == 1, "renamed to -2");
    Dec x;
    CHECK(run_until_mdns(300000) && out_mdns(&x) && strcmp(x.q[0].name, "dspi-a7e8-2.local") == 0, "probes carry the new name");
    // The old name in a response is now someone else's business.
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.suffix == 1, "old name ignored");
    // Simultaneous probe: their A sorts after ours, so we wait 1 s and probe again.
    m_hdr(&m, 0, 0, 1, 0, 1, 0);
    m_q(&m, "dspi-a7e8-2.local", 255, 1);
    t_put32(ip, 0xC0A801FEu);
    m_rr(&m, "dspi-a7e8-2.local", 1, 1, 120, ip, 4);
    uint32_t t0 = T;
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.count == 0 && M.due - t0 == 1000000u && M.suffix == 1, "lost the tie-break: probe again in 1 s");
    // Theirs sorts before ours: we keep going.
    poll_at(T + 1000, false);
    run_until_frame(1100000);
    uint8_t c0 = M.count;
    m_hdr(&m, 0, 0, 1, 0, 1, 0);
    m_q(&m, "dspi-a7e8-2.local", 255, 1);
    t_put32(ip, 0xC0A80102u);
    m_rr(&m, "dspi-a7e8-2.local", 1, 1, 120, ip, 4);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.count == c0 && M.state == MDNS_PROBE, "won the tie-break: carry on");
    // Our own packets looped back never conflict.
    m_hdr(&m, 0, 0x8400, 0, 1, 0, 0);
    t_put32(ip, 0xC0A80163u);
    m_rr(&m, "dspi-a7e8-2.local", 1, 0x8001, 120, ip, 4);
    deliver(m.b, m.n, IP, 5353, MAC);
    CHECK(M.suffix == 1, "own frame ignored");

    // Announced: different data for our A means probe again, same name.
    bring_up();
    uint16_t c = M.st.conflicts;
    m_hdr(&m, 0, 0x8400, 0, 1, 0, 0);
    t_put32(ip, IP);
    m_rr(&m, "dspi-a7e8.local", 1, 0x8001, 120, ip, 4);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.state == MDNS_ON && M.st.conflicts == c, "same data from another responder: no conflict");
    m_hdr(&m, 0, 0x8400, 0, 1, 0, 0);
    t_put32(ip, 0xC0A80163u);
    m_rr(&m, "dspi-a7e8.local", 1, 0x8001, 120, ip, 4);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.state == MDNS_PROBE && M.st.conflicts == c + 1 && M.suffix == 0, "contradicted: probing again, same name");
    // A response from a port other than 5353 is ignored.
    bring_up();
    deliver(m.b, m.n, PEER_IP, 5354, PEER);
    CHECK(M.state == MDNS_ON, "response from another port ignored");
    // Probe defence: a probe for our name while ON is answered at once, even inside the limit.
    query("dspi-a7e8.local", 1);
    poll_at(T + 1000, false);
    m_hdr(&m, 0, 0, 1, 0, 1, 0);
    m_q(&m, "dspi-a7e8.local", 255, 1);
    m_rr(&m, "dspi-a7e8.local", 1, 1, 120, ip, 4);
    uint32_t td = T;
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(run_until_frame(300000) && T - td >= 245000 && T - td < 300000, "defended 250 ms after the last A (%u us)", T - td);
    Dec y;
    CHECK(out_mdns(&y) && find(&y, 0, y.an, "dspi-a7e8.local", 1), "our A in the defence");
}

static void test_goodbye_and_states(void) {
    bring_up();
    net_mdns_config(&M, false, PORT, T);
    CHECK(poll_at(T + 1000, false), "goodbye sent at once");
    Dec x;
    CHECK(out_mdns(&x) && x.an == 5, "goodbye: 5 records");
    bool zero = true;
    for (int i = 0; i < x.an; i++) zero &= x.r[i].ttl == 0;
    CHECK(zero && find(&x, 0, 5, "_dspi._udp.local", 12) && find(&x, 0, 5, "dspi-a7e8.local", 1), "TTL 0 on PTR, SRV, TXT, A, meta");
    CHECK(M.state == MDNS_OFF && !RB.net.mc_on, "off: multicast no longer taken");
    poll_at(T + 1000, false);
    complete_ioctl(0, 0);
    poll_at(T + 1000, false);
    CHECK(!(M.mc & 0x01), "radio list cleared");
    uint16_t q = M.st.queries;
    CHECK(!query("dspi-a7e8.local", 1) && M.st.queries == q, "off: the filter drops mDNS");
    CHECK(!run_until_frame(100000), "nothing sent while off");

    // Off while still probing: nothing to withdraw.
    setup();
    join();
    net_mdns_config(&M, false, PORT, T);
    CHECK(!poll_at(T + 1000, false) && M.state == MDNS_OFF, "no goodbye for an unannounced name");

    // Link loss and return: probe again; the group is joined afresh.
    bring_up();
    RB.net.link = false;
    poll_at(T + 1000, false);
    CHECK(M.state == MDNS_OFF && !RB.net.mc_on, "link down: off");
    RB.net.link = true;
    poll_at(T + 1000, false);
    poll_at(T + 1000, false);
    complete_ioctl(0, 2);
    poll_at(T + 1000, false);
    CHECK(M.state == MDNS_PROBE, "link up: probing again");

    // New address while ON: probe and announce it.
    bring_up();
    RB.net.ip = 0xC0A80121u;
    RB.net.dhcp.addr = RB.net.ip;
    poll_at(T + 1000, false);
    CHECK(M.state == MDNS_PROBE && M.ip == 0xC0A80121u, "address change: probing");
    // New port: probe again and the SRV carries it.
    bring_up();
    net_mdns_config(&M, true, 50000, T);
    CHECK(M.state == MDNS_PROBE, "port change: probing");
    int p, a, r;
    to_on(&p, &a, &r);
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("dspi-a7e8._dspi._udp.local", 33);
    CHECK(poll_at(T + 1000, false) && out_mdns(&x), "SRV after the port change");
    const DRec *srv = find(&x, 0, 1, "dspi-a7e8._dspi._udp.local", 33);
    CHECK(srv && t_get16(out + 42 + srv->rd + 4) == 50000, "SRV port 50000");

    // Radio restart: list and state reset.
    net_mdns_radio_reset(&M);
    CHECK(M.state == MDNS_OFF && M.mc == 0, "radio restart resets");

    // Busy passes defer sends, but no longer than 100 ms past due.
    bring_up();
    query("dspi-a7e8.local", 1);
    CHECK(!poll_at(T + 1000, true), "busy pass: waits");
    uint32_t t0 = T;
    bool sent = false;
    while (!sent && T - t0 < 200000) sent = poll_at(T + 1000, true);
    CHECK(sent && T - t0 >= 99000 && T - t0 <= 102000, "overdue send goes out on a busy pass after 100 ms (%u us)", T - t0);
}

static void test_igmp(void) {
    bring_up();
    uint8_t f[128];
    // IGMPv2 general query to 224.0.0.1, max response 10 s.
    memset(f, 0, sizeof f);
    t_eth(f, ALLMAC, PEER, 0x0800);
    uint8_t *g = f + 14 + 24;
    g[0] = 0x11;
    g[1] = 100;
    t_put16(g + 2, t_csum(g, 8, 0));
    t_ipv4(f, 6, 32, 2, 0xC0A80101u, 0xE0000001u, 0);
    uint16_t iq = M.st.igmp_queries, rep = M.st.igmp_reports;
    CHECK(deliver_frame(f, 46) && M.st.igmp_queries == iq + 1 && M.igmp == 1, "general query: a report owed");
    uint32_t t0 = T;
    bool got = false;
    while (!got && T - t0 < 10100000) got = poll_at(T + 1000, false) && is_igmp();
    CHECK(got && T - t0 <= 10000000 && M.st.igmp_reports == rep + 1, "report within the 10 s max response (%u ms)", (T - t0) / 1000);
    // A query for another group is ignored; a bad checksum counts as malformed.
    t_put32(g + 4, 0xE0000002u);
    t_put16(g + 2, 0);
    t_put16(g + 2, t_csum(g, 8, 0));
    deliver_frame(f, 46);
    CHECK(M.igmp == 0, "other group: no report");
    g[1] = 99;
    uint16_t bad = M.st.malformed;
    deliver_frame(f, 46);
    CHECK(M.st.malformed == bad + 1, "bad IGMP checksum: malformed");
    // IGMPv3 query (12 bytes, max response code 0x8A floating point) gets a v2 report.
    memset(g, 0, 12);
    g[0] = 0x11;
    g[1] = 0x8A;
    t_put16(g + 2, t_csum(g, 12, 0));
    t_ipv4(f, 6, 36, 2, 0xC0A80101u, 0xE0000001u, 0);
    CHECK(deliver_frame(f, 50) && M.igmp == 1, "v3 query: a report owed");
    got = false;
    t0 = T;
    while (!got && T - t0 < 26000000) got = poll_at(T + 1000, false) && is_igmp();
    CHECK(got && out[14 + 24] == 0x16, "answered with a v2 report");
}

static void test_filter(void) {
    // Through radio_boot's callbacks: multicast only while discovery listens, unicast unchanged.
    setup();
    uint8_t f[200];
    Msg m;
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    m_q(&m, "dspi-a7e8.local", 1, 1);
    memcpy(f + 42, m.b, m.n);
    uint16_t len = t_udp(f, MCMAC, PEER, PEER_IP, GROUP, 5353, 5353, m.n);
    uint32_t d0 = RB.net.st.dropped;
    CHECK(!deliver_frame(f, len) && RB.net.st.dropped == d0 + 1, "before joining: multicast dropped at the filter");
    bring_up();
    CHECK(deliver_frame(f, len) && M.pend == MR_A, "joined: multicast reaches the responder");
    uint8_t e[100];
    len = t_echo(e, MAC, PEER, PEER_IP, IP, 1, 1, 8);
    RB.svc.tx_eth_len = 0;
    M.pend = 0;
    CHECK(deliver_frame(e, len) && RB.svc.tx_eth_len, "unicast ping still answered by net_ip");
    RB.svc.tx_eth_len = 0;
    // Multicast UDP to another port and a bad UDP checksum are dropped.
    len = t_udp(f, MCMAC, PEER, PEER_IP, GROUP, 5353, 5354, m.n);
    d0 = RB.net.st.dropped;
    deliver_frame(f, len);
    CHECK(RB.net.st.dropped == d0 + 1, "other port dropped");
    len = t_udp(f, MCMAC, PEER, PEER_IP, GROUP, 5353, 5353, m.n);
    f[40] ^= 0x55;
    d0 = RB.net.st.dropped;
    deliver_frame(f, len);
    CHECK(RB.net.st.dropped == d0 + 1 && M.pend == 0, "bad UDP checksum dropped");
}

// Malformed packets that also hold our label, so the relevance scan lets them reach the parser.
static void deliver_named(Msg *m) {
    memcpy(m->b + m->n, "\x09" "dspi-a7e8", 10);
    m->n += 10;
    deliver(m->b, m->n, PEER_IP, 5353, PEER);
}

static void test_malformed(void) {
    bring_up();
    Msg m;
    // A pointer loop in a packet that names nothing of ours is counted as a query and never parsed.
    uint16_t bad = M.st.malformed, q = M.st.queries;
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    m.b[m.n++] = 0xC0;
    m.b[m.n++] = 12;
    m_u16(&m, 1);
    m_u16(&m, 1);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.st.queries == q + 1 && M.st.malformed == bad, "unrelated packet: counted, not parsed");
    bad = M.st.malformed;
    // Pointer to itself.
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    m.b[m.n++] = 0xC0;
    m.b[m.n++] = 12;
    m_u16(&m, 1);
    m_u16(&m, 1);
    deliver_named(&m);
    // Two pointers pointing at each other.
    m_hdr(&m, 0, 0, 2, 0, 0, 0);
    m.b[m.n++] = 0xC0;
    m.b[m.n++] = 18;
    m_u16(&m, 1);
    m_u16(&m, 1);
    m.b[m.n++] = 0xC0;
    m.b[m.n++] = 12;
    m_u16(&m, 1);
    m_u16(&m, 1);
    deliver_named(&m);
    // A label that loops back through its own pointer.
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    m.b[m.n++] = 1;
    m.b[m.n++] = 'a';
    m.b[m.n++] = 0xC0;
    m.b[m.n++] = 12;
    m_u16(&m, 1);
    m_u16(&m, 1);
    deliver_named(&m);
    // Forward pointer, label past the end, reserved label type, name over 255 bytes.
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    m.b[m.n++] = 0xC0;
    m.b[m.n++] = 40;
    memset(m.b + m.n, 0, 40);
    m.n += 40;
    deliver_named(&m);
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    m.b[m.n++] = 60;
    m.b[m.n++] = 'a';
    deliver_named(&m);
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    m.b[m.n++] = 0x80;
    m.b[m.n++] = 0;
    m_u16(&m, 1);
    m_u16(&m, 1);
    deliver_named(&m);
    m_hdr(&m, 0, 0, 1, 0, 0, 0);
    for (int i = 0; i < 5; i++) {
        m.b[m.n++] = 60;
        memset(m.b + m.n, 'x', 60);
        m.n += 60;
    }
    m.b[m.n++] = 0;
    m_u16(&m, 1);
    m_u16(&m, 1);
    deliver_named(&m);
    // Counts far beyond the packet, a truncated record.
    m_hdr(&m, 0, 0, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF);
    m_q(&m, "dspi-a7e8.local", 1, 1);
    deliver_named(&m);
    m_hdr(&m, 0, 0x8400, 0, 1, 0, 0);
    m_name(&m, "dspi-a7e8.local");
    m_u16(&m, 1);
    deliver_named(&m);
    CHECK(M.st.malformed >= bad + 8, "malformed packets counted (%u)", M.st.malformed - bad);
    CHECK(M.state == MDNS_ON && M.suffix == 0, "and nothing changed");
    // Short DNS header.
    deliver(m.b, 5, PEER_IP, 5353, PEER);
    CHECK(M.state == MDNS_ON, "short packet ignored");
}

static void test_txt_limit(void) {
    static char big[200];
    memset(big, 'k', 126);
    big[126] = 0;
    setup();
    net_mdns_init(&M, &RB.net, big, NULL);
    net_mdns_config(&M, true, PORT, T);
    join();
    int p, a, r;
    to_on(&p, &a, &r);
    CHECK(M.state == MDNS_ON && a == 2, "largest TXT: announced");
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("_dspi._udp.local", 12);
    Dec x;
    CHECK(run_until_frame(130000) && out_mdns(&x) && out_len < RADIO_ETH_MAX, "largest response fits (%u B)", out_len);
    memset(big, 'k', 199);
    big[199] = 0;
    net_mdns_init(&M, &RB.net, big, NULL);
    CHECK(M.txt[0] == 0, "over-long TXT replaced by an empty one");
}

// The serial is appended at send time, and counts towards both TXT limits.
static void test_txt_tail(void) {
    bring_up();
    memcpy(SN, "FEDCBA9876543210", 16);    // changed after announcing: the next send reads it
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("dspi-a7e8._dspi._udp.local", 16);
    Dec x;
    CHECK(run_until_frame(130000) && out_mdns(&x), "TXT query answered");
    const DRec *txt = find(&x, 0, 1, "dspi-a7e8._dspi._udp.local", 16);
    uint8_t want[128];
    uint16_t tl = enc_txt_of(want, TXT_HEAD "FEDCBA9876543210");
    CHECK(txt && txt->rdlen == tl && tl == 69 && memcmp(out + 42 + txt->rd, want, tl) == 0,
          "sn= carries the serial read at send time (%u B)", tl);
    memcpy(SN, SERIAL, 16);

    static char head[200];
    memset(head, 'k', 150);
    head[150] = 0;
    net_mdns_init(&M, &RB.net, head, SN);
    CHECK(M.txt[0] == 0 && M.txt_tail == NULL, "template alone fits, with the tail too long: empty TXT");
    head[140] = 0;
    net_mdns_init(&M, &RB.net, head, SN);
    CHECK(M.txt == head && M.txt_tail == SN, "template and tail at %u B accepted", 141u + 16u);
    static char rt[200];
    memset(rt, 'r', MDNS_TXT_PAIR_MAX - 141 - 1);
    rt[MDNS_TXT_PAIR_MAX - 141 - 1] = 0;
    net_mdns_raop(&M, false, 5000, rt, NULL, T);
    CHECK(M.rtxt[0] == 0, "pair limit counts the tail: AirPlay TXT dropped");
}

// ---- AirPlay (_raop._tcp) ----

static const char RTXT[] = "txtvers=1\nch=2\ncn=0,1\net=0,1\nek=1\nmd=0\npw=false\nsm=false\nsr=44100\nss=16\nsv=false\n"
                           "tp=UDP\nvn=65537\nvs=105.1\nda=true\nsf=0x4\nfv=76400.10\nam=DSPi1,1";
static char g_name[33] = "Living Room", g_adv[32];   // the unit name, and the name advertised (airplay.c)
static int g_commits;
static void name_fn(char o[32], bool commit) {
    if (commit) {
        memcpy(g_adv, g_name, 32);
        g_commits++;
    }
    memcpy(o, g_adv, 32);
}
#define RINST "2CCF679FA7E8@Living Room._raop._tcp.local"

// Runs to ON after a configuration change, then lets the per-record limit pass.
static void settle(void) {
    int p, a, r;
    to_on(&p, &a, &r);
    for (int i = 0; i < 1200; i++) poll_at(T + 1000, false);
}

static void test_raop(void) {
    char lab[MDNS_RLABEL_MAX];
    setup();
    net_mdns_raop(&M, true, 5000, RTXT, name_fn, T);
    CHECK(net_mdns_raop_label(&M, MAC, lab) == 24 && strcmp(lab, "2CCF679FA7E8@Living Room") == 0, "raop label %s", lab);
    join();
    Dec x;
    CHECK(run_until_mdns(300000) && out_mdns(&x) && x.qd == 3 && x.ns == 5, "probe: 3 names, 5 authority (qd %u ns %u)",
          x.qd, x.ns);
    CHECK(strcasecmp(x.q[2].name, RINST) == 0 && x.q[2].type == 255, "probe asks for the AirPlay instance");
    int ann = 0;
    for (int i = 0; i < 4000 && M.state != MDNS_ON; i++) {
        if (!poll_at(T + 1000, false) || is_igmp() || out[44] == 0) continue;
        CHECK(out_mdns(&x) && x.an == 12, "announcement: all 12 records (%u, %u B)", x.an, out_len);
        ann++;
    }
    CHECK(ann == 2, "two announcements");
    const DRec *r = find(&x, 0, 12, "_raop._tcp.local", 12);
    CHECK(r && strcasecmp(r->rname, RINST) == 0, "RPTR to the instance");
    r = find(&x, 0, 12, RINST, 33);
    CHECK(r && t_get16(out + 42 + r->rd + 4) == 5000 && strcasecmp(r->rname, "dspi-a7e8.local") == 0, "RSRV port 5000");
    uint8_t tx[200];
    uint16_t tl = enc_txt_of(tx, RTXT);
    r = find(&x, 0, 12, RINST, 16);
    CHECK(r && r->rdlen == tl && memcmp(out + 42 + r->rd, tx, tl) == 0, "RTXT carries md=0 keys (%u B)", tl);
    CHECK(find(&x, 0, 12, RINST, 47) && find(&x, 0, 12, "_dspi._udp.local", 12), "RNSEC, DSPi records too");
    for (int i = 0; i < 1200; i++) poll_at(T + 1000, false);

    // Browse and resolve, case-insensitive.
    query("_raop._tcp.local", 12);
    CHECK(M.pend == MR_RPTR, "RPTR owed");
    CHECK(run_until_frame(130000) && out_mdns(&x) && x.an == 1 && x.ar == 5, "RPTR + 5 additional (an %u ar %u)", x.an, x.ar);
    CHECK(find(&x, 1, 6, RINST, 33) && find(&x, 1, 6, RINST, 16) && find(&x, 1, 6, "dspi-a7e8.local", 1),
          "additional: RSRV, RTXT, A");
    CHECK(!find(&x, 1, 6, "dspi-a7e8._dspi._udp.local", 33), "no DSPi records in an AirPlay answer");
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("2ccf679fa7e8@LIVING ROOM._RAOP._tcp.local", 33);
    CHECK(run_until_frame(10000) && out_mdns(&x) && find(&x, 0, x.an, RINST, 33), "SRV by any case, unique: no delay");
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    query("_services._dns-sd._udp.local", 12);
    CHECK(run_until_frame(130000) && out_mdns(&x) && x.an == 2, "meta: both services (%u)", x.an);

    // Not ours: another receiver's announcement and a query for its instance, even with a bad
    // checksum, are taken without parsing; a bad checksum on a query for us is dropped.
    for (int i = 0; i < 1100; i++) poll_at(T + 1000, false);
    uint8_t f[300];
    Msg o;
    m_hdr(&o, 0, 0x8400, 0, 1, 0, 0);
    m_rr(&o, "Other@Den._raop._tcp.local", 33, 0x8001, 120, (const uint8_t *)"\0\0\0\0\x13\x88\0", 7);
    memcpy(f + 42, o.b, o.n);
    uint16_t fl = t_udp(f, MCMAC, PEER, PEER_IP, GROUP, 5353, 5353, o.n);
    uint32_t d0 = RB.net.st.dropped, k0 = M.st.conflicts;
    CHECK(deliver_frame(f, fl) && M.st.conflicts == k0 && M.state == MDNS_ON, "other receiver's SRV: no conflict");
    m_hdr(&o, 0, 0, 1, 0, 0, 0);
    m_q(&o, "Other@Den._raop._tcp.local", 33, 1);
    memcpy(f + 42, o.b, o.n);
    fl = t_udp(f, MCMAC, PEER, PEER_IP, GROUP, 5353, 5353, o.n);
    f[40] ^= 0x55;   // the UDP checksum
    CHECK(deliver_frame(f, fl) && RB.net.st.dropped == d0 && M.pend == 0, "query for another instance: taken, unanswered");
    m_hdr(&o, 0, 0, 1, 0, 0, 0);
    m_q(&o, "_raop._tcp.local", 12, 1);
    memcpy(f + 42, o.b, o.n);
    fl = t_udp(f, MCMAC, PEER, PEER_IP, GROUP, 5353, 5353, o.n);
    f[40] ^= 0x55;   // the UDP checksum
    deliver_frame(f, fl);
    CHECK(RB.net.st.dropped == d0 + 1 && M.pend == 0, "bad checksum on our browse: dropped");

    // AirPlay off while UDP control stays on: goodbye for its records, the rest stays ON.
    uint16_t c0 = M.st.answered;
    net_mdns_raop(&M, false, 5000, RTXT, name_fn, T);
    CHECK(poll_at(T + 1000, false) && out_mdns(&x) && x.an == 4, "AirPlay goodbye: 4 records (%u)", x.an);
    bool zero = true;
    for (int i = 0; i < x.an; i++) zero &= x.r[i].ttl == 0 && strstr(x.r[i].name, "dspi-a7e8.local") == NULL;
    CHECK(zero && find(&x, 0, 4, "_raop._tcp.local", 12), "TTL 0, host records kept");
    CHECK(M.state == MDNS_ON, "DSPi stays announced");
    query("_raop._tcp.local", 12);
    CHECK(M.st.answered == c0 && M.pend == 0, "AirPlay no longer answered");
    // Back on: probe again for the AirPlay name.
    net_mdns_raop(&M, true, 5000, RTXT, name_fn, T);
    CHECK(M.state == MDNS_PROBE, "AirPlay on again: probing");
    settle();

    // AirPlay alone: the host name and _raop records only.
    setup();
    net_mdns_config(&M, false, PORT, T);
    net_mdns_raop(&M, true, 5000, RTXT, name_fn, T);
    join();
    CHECK(run_until_mdns(300000) && out_mdns(&x) && x.qd == 2 && x.ns == 3, "AirPlay alone: probe 2 names");
    ann = 0;
    for (int i = 0; i < 4000 && M.state != MDNS_ON; i++)
        if (poll_at(T + 1000, false) && !is_igmp() && out[44] && out_mdns(&x)) ann = x.an;
    CHECK(ann == 7 && !find(&x, 0, 7, "_dspi._udp.local", 12), "announce 7 records, no _dspi");
    for (int i = 0; i < 1200; i++) poll_at(T + 1000, false);
    c0 = M.st.answered;
    query("_dspi._udp.local", 12);
    CHECK(M.st.answered == c0, "_dspi not answered while UDP control is off");
    net_mdns_raop(&M, false, 5000, RTXT, name_fn, T);
    CHECK(poll_at(T + 1000, false) && out_mdns(&x) && x.an == 5 && M.state == MDNS_OFF, "last service off: full goodbye");

    // A name change renames the instance; a conflict on it renames with a suffix.
    setup();
    net_mdns_raop(&M, true, 5000, RTXT, name_fn, T);
    join();
    Msg m;
    uint8_t rd[8] = { 0, 0, 0, 0, 0x13, 0x88, 0, 0 };
    m_hdr(&m, 0, 0x8400, 0, 1, 0, 0);
    m_rr(&m, RINST, 33, 0x8001, 120, rd, 8);
    deliver(m.b, m.n, PEER_IP, 5353, PEER);
    CHECK(M.suffix == 1 && net_mdns_raop_label(&M, MAC, lab) && strcmp(lab, "2CCF679FA7E8@Living Room-2") == 0,
          "AirPlay name lost while probing: %s", lab);
    // Largest names and both TXTs at the pair limit: the full announcement fits the frame.
    static char big1[200], big2[200];
    memset(big1, 'a', MDNS_TXT_PAIR_MAX / 2 - 1);
    big1[MDNS_TXT_PAIR_MAX / 2 - 1] = 0;
    memset(big2, 'b', MDNS_TXT_PAIR_MAX - MDNS_TXT_PAIR_MAX / 2 - 1);
    big2[MDNS_TXT_PAIR_MAX - MDNS_TXT_PAIR_MAX / 2 - 1] = 0;
    memset(g_name, 'n', 32);
    setup();
    net_mdns_init(&M, &RB.net, big1, NULL);
    net_mdns_config(&M, true, PORT, T);
    net_mdns_raop(&M, true, 5000, big2, name_fn, T);
    M.suffix = 254;
    CHECK(M.rtxt == big2, "pair at the limit accepted");
    join();
    uint16_t most = 0;
    for (int i = 0; i < 4000 && M.state != MDNS_ON; i++)
        if (poll_at(T + 1000, false) && out_len > most) most = out_len;
    CHECK(M.state == MDNS_ON && most <= RADIO_ETH_MAX && out_mdns(&x) && x.an == 12, "largest announcement fits (%u B)", most);
    big2[MDNS_TXT_PAIR_MAX - MDNS_TXT_PAIR_MAX / 2 - 1] = 'b';
    big2[MDNS_TXT_PAIR_MAX - MDNS_TXT_PAIR_MAX / 2] = 0;
    net_mdns_raop(&M, true, 5000, big2, name_fn, T);
    CHECK(M.rtxt[0] == 0, "pair over the limit: AirPlay TXT dropped");
    memcpy(g_name, "Living Room", 12);
}

// A unit rename: goodbye (TTL 0) for the old instance under its old name, then probe and announce
// the new one; the host name and the _dspi instance keep theirs. Renames coalesce while the goodbye waits.
#define RINST2 "2CCF679FA7E8@Kitchen \xC3\xA9t\xC3\xA9._raop._tcp.local"
static void test_raop_rename(void) {
    char lab[MDNS_RLABEL_MAX];
    Dec x;
    setup();
    memcpy(g_name, "Living Room", 12);
    net_mdns_raop(&M, true, 5000, RTXT, name_fn, T);
    join();
    settle();
    CHECK(M.state == MDNS_ON, "rename: starts ON");

    // Two renames before the next pass: one goodbye under the advertised name, then the last name.
    memset(g_name, 0, sizeof g_name);
    strcpy(g_name, "Bedroom");
    net_mdns_raop_rename(&M, T);
    memset(g_name, 0, sizeof g_name);
    strcpy(g_name, "Kitchen \xC3\xA9t\xC3\xA9");
    net_mdns_raop_rename(&M, T);
    CHECK(net_mdns_raop_label(&M, MAC, lab) && strcmp(lab, "2CCF679FA7E8@Living Room") == 0,
          "rename: old name advertised until the goodbye (%s)", lab);
    CHECK(net_mdns_due(&M, &RB.net, T), "rename: the poll gate opens for the goodbye");
    uint16_t probes0 = M.st.probes;
    CHECK(poll_at(T + 1000, false) && out_mdns(&x) && x.an == 3, "rename goodbye: 3 records (%u)", x.an);
    bool ok = true;
    for (int i = 0; i < x.an; i++) ok &= x.r[i].ttl == 0;
    const DRec *r = find(&x, 0, 3, "_raop._tcp.local", 12);
    CHECK(ok && r && strcasecmp(r->rname, RINST) == 0, "rename goodbye: TTL 0, PTR to the old instance");
    CHECK(find(&x, 0, 3, RINST, 33) && find(&x, 0, 3, RINST, 16), "rename goodbye: old SRV and TXT");
    CHECK(!find(&x, 0, 3, "dspi-a7e8.local", 1) && !find(&x, 0, 3, "_dspi._udp.local", 12),
          "rename goodbye: host and DSPi records untouched");
    CHECK(M.state == MDNS_PROBE && !M.renaming, "rename: probing the new name");
    CHECK(net_mdns_raop_label(&M, MAC, lab) && strcmp(lab, "2CCF679FA7E8@Kitchen \xC3\xA9t\xC3\xA9") == 0,
          "rename: the last name, UTF-8 intact (%s)", lab);
    CHECK(run_until_mdns(300000) && out_mdns(&x) && x.qd == 3 && strcasecmp(x.q[2].name, RINST2) == 0,
          "rename: probe asks for the new instance");
    int ann = 0;
    for (int i = 0; i < 4000 && M.state != MDNS_ON; i++) {
        if (!poll_at(T + 1000, false) || is_igmp() || out[44] == 0) continue;
        CHECK(out_mdns(&x) && x.an == 12, "rename: announcement of all records");
        ann++;
    }
    r = find(&x, 0, 12, "_raop._tcp.local", 12);
    CHECK(ann == 2 && r && strcasecmp(r->rname, RINST2) == 0, "rename: two announcements of the new instance");
    CHECK(find(&x, 0, 12, "dspi-a7e8.local", 1) && find(&x, 0, 12, "DSPi-a7e8._dspi._udp.local", 33),
          "rename: host label and DSPi instance unchanged");
    CHECK(M.st.probes == probes0 + 3 && M.suffix == 0, "rename: three probes, no conflict suffix");

    // A rename while probing: no goodbye (nothing announced), the probe restarts under the new name.
    memset(g_name, 0, sizeof g_name);
    strcpy(g_name, "Den");
    net_mdns_raop(&M, false, 5000, RTXT, name_fn, T);
    poll_at(T + 1000, false);
    net_mdns_raop(&M, true, 5000, RTXT, name_fn, T);
    CHECK(M.state == MDNS_PROBE, "re-enabled: probing");
    memset(g_name, 0, sizeof g_name);
    strcpy(g_name, "Study");
    net_mdns_raop_rename(&M, T);
    CHECK(M.state == MDNS_PROBE && M.count == 0 && !M.bye && !M.renaming, "rename while probing: restart, no goodbye");
    CHECK(net_mdns_raop_label(&M, MAC, lab) && strcmp(lab, "2CCF679FA7E8@Study") == 0, "rename while probing: %s", lab);
    settle();

    // Cleared to empty: the fallback name; a goodbye for "Study" first.
    memset(g_name, 0, sizeof g_name);
    net_mdns_raop_rename(&M, T);
    CHECK(poll_at(T + 1000, false) && out_mdns(&x) && x.an == 3 &&
          find(&x, 0, 3, "2CCF679FA7E8@Study._raop._tcp.local", 33), "cleared: goodbye for the old instance");
    CHECK(net_mdns_raop_label(&M, MAC, lab) && strcmp(lab, "2CCF679FA7E8@DSPi") == 0, "cleared: fallback (%s)", lab);
    settle();

    // Link lost with a goodbye owed: nothing to withdraw any more, the new name is committed.
    strcpy(g_name, "Hall");
    net_mdns_raop_rename(&M, T);
    RB.net.link = false;
    poll_at(T + 1000, false);
    CHECK(!M.renaming && net_mdns_raop_label(&M, MAC, lab) && strcmp(lab, "2CCF679FA7E8@Hall") == 0,
          "link lost: committed (%s)", lab);
    RB.net.link = true;
    memset(g_name, 0, sizeof g_name);
    memcpy(g_name, "Living Room", 12);
}

// ---- fuzz ----

static uint32_t rs = 12345;
static uint32_t rnd32(void) {
    rs ^= rs << 13;
    rs ^= rs >> 17;
    rs ^= rs << 5;
    return rs;
}

static void fuzz_one(Msg *base, int mode) {
    Msg m = *base;
    switch (mode) {
    case 0:   // flip bytes
        for (int k = 1 + (int)(rnd32() % 6); k > 0; k--) m.b[rnd32() % m.n] ^= (uint8_t)(1u << (rnd32() % 8));
        break;
    case 1:   // truncate
        m.n = (uint16_t)(rnd32() % m.n);
        break;
    case 2:   // random pointers in place of bytes
        for (int k = 1 + (int)(rnd32() % 3); k > 0; k--) {
            uint16_t at = (uint16_t)(12 + rnd32() % (m.n > 13 ? m.n - 13 : 1));
            m.b[at] = (uint8_t)(0xC0 | (rnd32() & 1));
            m.b[at + 1] = (uint8_t)rnd32();
        }
        break;
    case 3:   // random counts
        for (int i = 4; i < 12; i++) m.b[i] = (uint8_t)rnd32();
        break;
    default:  // random body
        m.n = (uint16_t)(12 + rnd32() % 500);
        for (int i = 12; i < m.n; i++) m.b[i] = (uint8_t)rnd32();
        if (rnd32() & 1) memcpy(m.b + 12 + rnd32() % (m.n - 11), "\x09" "dspi-a7e8", 10);   // reach the parser
        break;
    }
    deliver(m.b, m.n, PEER_IP, (rnd32() & 7) ? 5353 : 40000, PEER);
}

static void fuzz(long n) {
    bring_up();
    net_mdns_raop(&M, true, 5000, RTXT, name_fn, T);
    settle();
    Msg base[8];
    uint8_t rd[64], ip[4];
    t_put32(ip, IP);
    uint16_t k = enc_name(rd, "DSPi-a7e8._dspi._udp.local");
    m_hdr(&base[0], 0, 0, 1, 0, 0, 0);
    m_q(&base[0], "_dspi._udp.local", 12, 1);
    m_hdr(&base[1], 0, 0, 2, 1, 0, 0);
    m_q(&base[1], "dspi-a7e8.local", 1, 1);
    m_q(&base[1], "dspi-a7e8._dspi._udp.local", 255, 1);
    m_rr(&base[1], "_dspi._udp.local", 12, 1, 4500, rd, k);
    m_hdr(&base[2], 0, 0x8400, 0, 2, 0, 0);
    m_rr(&base[2], "dspi-a7e8.local", 1, 0x8001, 120, ip, 4);
    m_rr(&base[2], "_dspi._udp.local", 12, 1, 4500, rd, k);
    m_hdr(&base[3], 0, 0, 1, 0, 1, 0);
    m_q(&base[3], "dspi-a7e8.local", 255, 1);
    m_rr(&base[3], "dspi-a7e8.local", 1, 1, 120, ip, 4);
    // Compressed: question names sharing "local".
    m_hdr(&base[4], 0, 0, 2, 0, 0, 0);
    m_q(&base[4], "_dspi._udp.local", 12, 1);
    m_q(&base[4], "_services._dns-sd._udp.local", 12, 1);
    m_hdr(&base[5], 0, 0, 1, 0, 0, 0);
    m_q(&base[5], "dspi-a7e8.local", 28, 1);
    m_hdr(&base[6], 0, 0, 2, 0, 0, 0);
    m_q(&base[6], "_raop._tcp.local", 12, 1);
    m_q(&base[6], RINST, 255, 1);
    m_hdr(&base[7], 0, 0x8400, 0, 1, 0, 0);
    m_rr(&base[7], RINST, 16, 0x8001, 4500, rd, 3);
    long frames = 0, bad = 0;
    for (long i = 0; i < n; i++) {
        fuzz_one(&base[rnd32() % 8], (int)(rnd32() % 5));
        // Every so often let the responder send, and check what it sends.
        if ((i & 63) == 0) {
            for (int j = 0; j < 30; j++) {
                if (!poll_at(T + 5000, false)) continue;
                frames++;
                Dec x;
                if (!is_igmp() && !out_mdns(&x)) bad++;
            }
            // Keep the responder in the ON state so the answer paths stay exercised.
            if (M.state != MDNS_ON) {
                M.suffix = 0;
                int p, a, r;
                to_on(&p, &a, &r);
            }
        }
    }
    CHECK(bad == 0, "fuzz: %ld frames sent, %ld malformed", frames, bad);
    printf("fuzz: %ld packets, %ld frames sent, malformed %u, conflicts %u, answered %u\n", n, frames, M.st.malformed,
           M.st.conflicts, M.st.answered);
}

int main(int argc, char **argv) {
    long n = argc > 1 ? atol(argv[1]) : 200000;
    test_label();
    test_startup();
    test_busy_join();
    test_late_switch();
    test_browse();
    test_known_answer();
    test_host_queries();
    test_legacy();
    test_conflicts();
    test_goodbye_and_states();
    test_igmp();
    test_filter();
    test_malformed();
    test_txt_limit();
    test_txt_tail();
    test_raop();
    test_raop_rename();
    fuzz(n);
    fake_free(&F);
    printf("gate: net_mdns_due() declined %u of %u polls, each a no-op\n", g_gate_skips, g_gate_polls);
    CHECK(g_gate_skips > 0 && g_gate_skips < g_gate_polls, "gate: both outcomes exercised");
    return test_summary("net_mdns_test");
}
