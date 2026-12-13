/*
 * net_mdns.c: mDNS and DNS-SD responder (RFC 6762, 6763) and IGMPv2 membership (RFC 2236), SDK-free.
 * Rules: research_wifi.md 5.7 and 5.8. Design and limits: current_architecture.md "Discovery (Phase 5)".
 */
#include "net_mdns.h"
#include "radio_name.h"
#include "radio_svc.h"
#include "radio_ram.h"

#include <string.h>

#define IP_UDP          17u
#define IP_IGMP         2u
#define IGMP_QUERY      0x11u
#define IGMP_REPORT_V2  0x16u
#define DNS_HDR         12u
#define T_A             1u
#define T_PTR           12u
#define T_TXT           16u
#define T_SRV           33u
#define T_NSEC          47u
#define T_ANY           255u
#define CLASS_IN        1u
#define CLASS_ANY       255u
#define CLASS_FLUSH     0x8000u
#define TTL_HOST        120u      // A, SRV, NSEC (RFC 6762 10)
#define TTL_SHARED      4500u     // PTR, TXT
#define TTL_LEGACY      10u       // RFC 6762 6.7

#define PROBE_GAP_US    250000u
#define ANNOUNCE_GAP_US 1000000u
#define REPORT_GAP_US   1000000u
#define RETRY_US        1000000u  // multicast list ioctl after a failure, and a held answer's next try
#define HOLD_US         20000u    // an answer held by the rate limit is tried again this much later
#define DEFER_MAX_US    100000u   // a send waits for a quiet pass at most this long past its time
#define LOSE_WAIT_US    1000000u  // a lost simultaneous probe waits this long (RFC 6762 8.2)
#define SLOW_WAIT_US    5000000u  // probe rounds after CONFLICT_SLOW renames (RFC 6762 8.1)
#define CONFLICT_SLOW   8u
#define LIMIT_UNITS     977u      // 1 s in (now >> 10) units: one multicast per record per second
#define DEFEND_UNITS    245u      // 250 ms: the floor when defending against a probe
#define RECORDS_MAX     48u       // records examined per packet; a 622 B frame holds fewer

enum { MC_MAY = 0x01, MC_OK = 0x02, MC_BUSY = 0x04, MC_ADD = 0x08, MC_DEFEND = 0x10, MC_RETRY = 0x20, MC_HELD = 0x40 };
enum { NM_NONE = 0, NM_HOST, NM_INST, NM_SVC, NM_META, NM_RINST, NM_RSVC, NM_UDP, NM_TCP, NM_LOCAL };
enum { L_OTHER = 0, L_ME, L_DSPI, L_UDP, L_LOCAL, L_SVCS, L_DNSSD, L_RME, L_RAOP, L_TCP };
#define PAT2(a, b)       ((a) << 4 | (b))
#define PAT3(a, b, c)    (PAT2(a, b) << 4 | (c))
#define PAT4(a, b, c, d) (PAT3(a, b, c) << 4 | (d))
#define HOST_RECS        (MR_A | MR_HNSEC)
#define DSPI_RECS        (MR_PTR | MR_SRV | MR_TXT | MR_INSEC | MR_META)
#define RAOP_RECS        (MR_RPTR | MR_RSRV | MR_RTXT | MR_RNSEC | MR_RMETA)
#define SHARED           (MR_PTR | MR_META | MR_RPTR | MR_RMETA)
#define TTL_LONG         (MR_PTR | MR_TXT | MR_META | MR_RPTR | MR_RTXT | MR_RMETA)
#define GOODBYE          (MR_A | MR_PTR | MR_SRV | MR_TXT | MR_META | MR_RPTR | MR_RSRV | MR_RTXT | MR_RMETA)
#define RAOP_NAMED       (MR_RPTR | MR_RSRV | MR_RTXT)   // the goodbye a rename owes the old instance

static const uint8_t k_group_mac[6] = { 0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB };
static const uint8_t k_rname[MDNS_RECORDS] = { NM_HOST, NM_HOST, NM_SVC, NM_INST, NM_INST, NM_INST, NM_META,
                                               NM_RSVC, NM_RINST, NM_RINST, NM_RINST, NM_META };
static const uint8_t k_rtype[MDNS_RECORDS] = { T_A, T_NSEC, T_PTR, T_SRV, T_TXT, T_NSEC, T_PTR,
                                               T_PTR, T_SRV, T_TXT, T_NSEC, T_PTR };

static bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }
static bool wanted(const NetMdns *m) { return m->want || m->want_raop; }

// Records of the services wanted now; the host name serves either.
static uint16_t active(const NetMdns *m) {
    return (uint16_t)((wanted(m) ? HOST_RECS : 0u) | (m->want ? DSPI_RECS : 0u) | (m->want_raop ? RAOP_RECS : 0u));
}

// RFC 1071 in flash: calling net_sum() would keep its RAM copy linked (current_architecture.md "RAM tiers").
static uint16_t csum(const uint8_t *p, uint32_t n, uint32_t acc) {
    for (; n >= 2; p += 2, n -= 2) acc += (uint32_t)((p[0] << 8) | p[1]);
    if (n) acc += (uint32_t)p[0] << 8;
    while (acc >> 16) acc = (acc & 0xFFFFu) + (acc >> 16);
    return (uint16_t)~acc;
}

static uint32_t ttl_of(unsigned i) { return (TTL_LONG >> i) & 1u ? TTL_SHARED : TTL_HOST; }

static uint32_t rnd(const NetIf *n, uint32_t now) {
    uint32_t x = now ^ ((uint32_t)n->mac[3] << 24 | (uint32_t)n->mac[4] << 16 | (uint32_t)n->mac[5] << 8) ^ n->ip_id;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

uint8_t net_mdns_label(const NetMdns *m, const uint8_t mac[6], char out[MDNS_LABEL_MAX]) {
    static const char hex[] = "0123456789abcdef";
    memcpy(out, "dspi-", 5);
    out[5] = hex[mac[4] >> 4];
    out[6] = hex[mac[4] & 15];
    out[7] = hex[mac[5] >> 4];
    out[8] = hex[mac[5] & 15];
    uint8_t k = 9;
    if (m->suffix) {
        unsigned v = m->suffix + 1u;
        out[k++] = '-';
        if (v >= 100) out[k++] = (char)('0' + v / 100);
        if (v >= 10) out[k++] = (char)('0' + v / 10 % 10);
        out[k++] = (char)('0' + v % 10);
    }
    out[k] = 0;
    return k;
}

#if defined(DSPI_MDNS_RAOP)
uint8_t net_mdns_raop_label(const NetMdns *m, const uint8_t mac[6], char out[MDNS_RLABEL_MAX]) {
    static const char hex[] = "0123456789ABCDEF";
    uint8_t k = 0;
    for (int i = 0; i < 6; i++) {
        out[k++] = hex[mac[i] >> 4];
        out[k++] = hex[mac[i] & 15];
    }
    out[k++] = '@';
    char name[32];
    memset(name, 0, sizeof name);
    if (m->rname) m->rname(name, false);
    uint8_t nl = radio_name_prep(name);
    memcpy(out + k, name, nl);
    k = (uint8_t)(k + nl);
    if (m->suffix) {
        unsigned v = m->suffix + 1u;
        out[k++] = '-';
        if (v >= 100) out[k++] = (char)('0' + v / 100);
        if (v >= 10) out[k++] = (char)('0' + v / 10 % 10);
        out[k++] = (char)('0' + v % 10);
    }
    out[k] = 0;
    return k;
}
#endif

// TXT items (t then tail, one stream) separated by '\n' as length-prefixed strings. An empty set is
// one zero byte (RFC 6763 6.1).
static uint8_t txt_put(const char *t, const char *tail, uint8_t *out) {
    uint8_t k = 0, at = 0;
    bool open = false;
    for (;;) {
        char c = *t ? *t++ : tail && *tail ? *tail++ : '\0';
        if (!c) break;
        if (c == '\n' && open) {
            open = false;
            continue;
        }
        if (!open) {
            at = k++;
            out[at] = 0;
            open = c != '\n';
            if (!open) continue;
        }
        out[at]++;
        out[k++] = (uint8_t)c;
    }
    if (!k) out[k++] = 0;
    return k;
}

static uint16_t txt_len(const char *t, const char *tail) {
    uint16_t k = 0, item = 0;
    for (;;) {
        char c = *t ? *t++ : tail && *tail ? *tail++ : '\0';
        if (!c) break;
        if (c == '\n') item = 0;
        else if (++item > 255u) return 0xFFFFu;
        k++;
    }
    return (uint16_t)(k + 1u);
}

// ---- receive: names and records ----

#if defined(DSPI_MDNS_RAOP)
#define RME_LEN(r) ((r)->rme_len)
#else
#define RME_LEN(r) 0   // no _raop._tcp: its labels are never ours, and the compares compile out
#endif

typedef struct {
    const uint8_t *d;
    uint16_t len;
    uint8_t  me_len, rme_len;   // rme_len 0 while _raop._tcp is not advertised
    char     me[MDNS_LABEL_MAX];
    char     rme[MDNS_RLABEL_MAX];   // lower case: received labels are folded before the compare
} Rd;

typedef struct {
    uint8_t  name;      // NM_*
    uint16_t type, cls, rd, rdlen;
    uint32_t ttl;
} Rr;

static bool lab_eq(const uint8_t *p, uint8_t n, const char *s, uint8_t sn) {
    if (n != sn) return false;
    for (uint8_t i = 0; i < n; i++) {
        uint8_t a = p[i];
        if (a >= 'A' && a <= 'Z') a = (uint8_t)(a + 32);
        if (a != (uint8_t)s[i]) return false;
    }
    return true;
}

static uint8_t lab_class(const Rd *r, const uint8_t *p, uint8_t n) {
    if (lab_eq(p, n, r->me, r->me_len)) return L_ME;
    if (lab_eq(p, n, "_dspi", 5)) return L_DSPI;
    if (lab_eq(p, n, "_udp", 4)) return L_UDP;
    if (lab_eq(p, n, "local", 5)) return L_LOCAL;
    if (lab_eq(p, n, "_services", 9)) return L_SVCS;
    if (lab_eq(p, n, "_dns-sd", 7)) return L_DNSSD;
    if (RME_LEN(r)) {
        if (lab_eq(p, n, r->rme, r->rme_len)) return L_RME;
        if (lab_eq(p, n, "_raop", 5)) return L_RAOP;
        if (lab_eq(p, n, "_tcp", 4)) return L_TCP;
    }
    return L_OTHER;
}

// The name at off: NM_* (NM_NONE when not ours), or -1 when malformed. *end is the offset after
// its in-place part. Pointers must point before every earlier hop, so a loop cannot form.
static int name_at(const Rd *r, uint16_t off, uint16_t *end) {
    uint16_t p = off, lim = off, total = 0, pat = 0;
    uint8_t labels = 0;
    bool known = true, jumped = false;
    for (;;) {
        if (p >= r->len) return -1;
        uint8_t c = r->d[p];
        if (c == 0) {
            if (!jumped) *end = (uint16_t)(p + 1u);
            break;
        }
        if ((c & 0xC0u) == 0xC0u) {
            if (p + 1u >= r->len) return -1;
            uint16_t t = (uint16_t)(((c & 0x3Fu) << 8) | r->d[p + 1]);
            if (t >= lim) return -1;
            if (!jumped) *end = (uint16_t)(p + 2u);
            jumped = true;
            lim = p = t;
            continue;
        }
        if (c & 0xC0u) return -1;
        total = (uint16_t)(total + c + 1u);
        if (total > 255u || p + 1u + c >= r->len) return -1;
        if (labels < 4) {
            uint8_t k = lab_class(r, r->d + p + 1, c);
            if (!k) known = false;
            pat = (uint16_t)(pat << 4 | k);
        }
        labels++;
        p = (uint16_t)(p + 1u + c);
    }
    if (!known || labels > 4) return NM_NONE;
    switch (pat) {
    case PAT2(L_ME, L_LOCAL):                  return NM_HOST;
    case PAT4(L_ME, L_DSPI, L_UDP, L_LOCAL):   return NM_INST;
    case PAT3(L_DSPI, L_UDP, L_LOCAL):         return NM_SVC;
    case PAT4(L_SVCS, L_DNSSD, L_UDP, L_LOCAL): return NM_META;
    case PAT4(L_RME, L_RAOP, L_TCP, L_LOCAL):  return NM_RINST;
    case PAT3(L_RAOP, L_TCP, L_LOCAL):         return NM_RSVC;
    default:                                   return NM_NONE;
    }
}

static bool rr_at(const Rd *r, uint16_t *off, Rr *x) {
    uint16_t e = 0;
    int nm = name_at(r, *off, &e);
    if (nm < 0 || e + 10u > r->len) return false;
    const uint8_t *h = r->d + e;
    x->name = (uint8_t)nm;
    x->type = net_be16(h);
    x->cls = net_be16(h + 2);
    x->ttl = net_be32(h + 4);
    x->rdlen = net_be16(h + 8);
    x->rd = (uint16_t)(e + 10u);
    if ((uint32_t)x->rd + x->rdlen > r->len) return false;
    *off = (uint16_t)(x->rd + x->rdlen);
    return true;
}

static bool txt_same(const char *txt, const char *tail, const Rd *r, const Rr *x) {
    uint8_t t[MDNS_TXT_MAX];
    uint8_t k = txt_put(txt, tail, t);
    return x->rdlen == k && memcmp(r->d + x->rd, t, k) == 0;
}

static uint16_t srv_same(const Rd *r, const Rr *x, uint16_t port, uint16_t bit) {
    uint16_t e;
    const uint8_t *d = r->d + x->rd;
    return x->rdlen >= 7 && net_be32(d) == 0 && net_be16(d + 4) == port &&
           name_at(r, (uint16_t)(x->rd + 6u), &e) == NM_HOST ? bit : 0;
}

// The record bit when x is identical to one of ours (name, type, class and data), else 0.
static uint16_t rec_same(const NetMdns *m, const NetIf *n, const Rd *r, const Rr *x) {
    if ((x->cls & 0x7FFFu) != CLASS_IN) return 0;
    const uint8_t *d = r->d + x->rd;
    uint16_t e;
    int to;
    switch (x->name) {
    case NM_HOST:
        return x->type == T_A && x->rdlen == 4 && net_be32(d) == n->ip ? MR_A : 0;
    case NM_SVC:
        return x->type == T_PTR && name_at(r, x->rd, &e) == NM_INST ? MR_PTR : 0;
    case NM_RSVC:
        return x->type == T_PTR && name_at(r, x->rd, &e) == NM_RINST ? MR_RPTR : 0;
    case NM_META:
        if (x->type != T_PTR) return 0;
        to = name_at(r, x->rd, &e);
        return to == NM_SVC ? MR_META : to == NM_RSVC ? MR_RMETA : 0;
    case NM_INST:
        if (x->type == T_SRV) return srv_same(r, x, m->port, MR_SRV);
        return x->type == T_TXT && txt_same(m->txt, m->txt_tail, r, x) ? MR_TXT : 0;
    case NM_RINST:
        if (x->type == T_SRV) return srv_same(r, x, m->rport, MR_RSRV);
        return x->type == T_TXT && txt_same(m->rtxt, NULL, r, x) ? MR_RTXT : 0;
    default:
        return 0;
    }
}

static uint16_t answer_bits(int nm, uint16_t type) {
    switch (nm) {
    case NM_HOST:  return type == T_A ? MR_A : type == T_ANY ? (MR_A | MR_HNSEC) : MR_HNSEC;
    case NM_INST:  return type == T_SRV ? MR_SRV : type == T_TXT ? MR_TXT : type == T_ANY ? (MR_SRV | MR_TXT) : MR_INSEC;
    case NM_RINST: return type == T_SRV ? MR_RSRV : type == T_TXT ? MR_RTXT : type == T_ANY ? (MR_RSRV | MR_RTXT) : MR_RNSEC;
    case NM_SVC:   return type == T_PTR || type == T_ANY ? MR_PTR : 0;
    case NM_RSVC:  return type == T_PTR || type == T_ANY ? MR_RPTR : 0;
    case NM_META:  return type == T_PTR || type == T_ANY ? (MR_META | MR_RMETA) : 0;
    default:       return 0;
    }
}

// Records a response carries beyond the answers (RFC 6763 12).
static uint16_t additional(uint16_t ans) {
    uint16_t a = 0;
    if (ans & MR_PTR) a |= MR_SRV | MR_TXT | MR_INSEC | MR_A | MR_HNSEC;
    if (ans & MR_RPTR) a |= MR_RSRV | MR_RTXT | MR_RNSEC | MR_A | MR_HNSEC;
    if (ans & (MR_SRV | MR_RSRV)) a |= MR_A | MR_HNSEC;
    if (ans & MR_A) a |= MR_HNSEC;
    if (ans & MR_HNSEC) a |= MR_A;
    return (uint16_t)(a & ~ans);
}

static void probe_again(NetMdns *m, const NetIf *n, uint32_t now, uint32_t wait) {
    m->state = MDNS_PROBE;
    m->count = 0;
    m->pend = 0;
    m->lg_ans = 0;
    m->recs = active(m);
    m->ip = n->ip;
    m->due = now + wait;
}

static void name_lost(NetMdns *m, const NetIf *n, uint32_t now) {
    if (m->suffix < 254u) m->suffix++;
    m->st.conflicts++;
    probe_again(m, n, now, m->suffix >= CONFLICT_SLOW ? SLOW_WAIT_US : rnd(n, now) % PROBE_GAP_US);
}

// (class, type, rdata) order of RFC 6762 8.2: >0 when theirs sorts after ours.
static int rr_cmp(const Rd *r, const Rr *x, uint16_t type, const uint8_t *rd, uint16_t rdlen) {
    uint16_t c = x->cls & 0x7FFFu;
    if (c != CLASS_IN) return c > CLASS_IN ? 1 : -1;
    if (x->type != type) return x->type > type ? 1 : -1;
    uint16_t k = x->rdlen < rdlen ? x->rdlen : rdlen;
    int d = memcmp(r->d + x->rd, rd, k);
    if (d) return d;
    return x->rdlen == rdlen ? 0 : x->rdlen > rdlen ? 1 : -1;
}

// A unique name of ours: 0 host, 1 control instance, 2 AirPlay instance, -1 not one (or not advertised).
static int unique_of(const NetMdns *m, uint8_t name) {
    if (name == NM_HOST) return 0;
    if (name == NM_INST && m->want) return 1;
    if (name == NM_RINST && m->want_raop) return 2;
    return -1;
}

// Another host probes for our name while we probe: the lexicographically later data wins. Our
// lowest record is A for the host name and TXT for each instance; theirs is the lowest of each.
static void tiebreak(NetMdns *m, const NetIf *n, const Rd *r, uint16_t off, uint16_t count, uint32_t now) {
    Rr best[3];
    bool have[3] = { false, false, false };
    memset(best, 0, sizeof best);
    for (uint16_t i = 0; i < count && i < RECORDS_MAX; i++) {
        Rr x;
        if (!rr_at(r, &off, &x)) {
            m->st.malformed++;
            return;
        }
        int k = unique_of(m, x.name);
        if (k < 0) continue;
        if (!have[k] || (x.cls & 0x7FFFu) < (best[k].cls & 0x7FFFu) ||
            ((x.cls & 0x7FFFu) == (best[k].cls & 0x7FFFu) && x.type < best[k].type)) {
            best[k] = x;
            have[k] = true;
        }
    }
    uint8_t a[4], t[MDNS_TXT_MAX];
    net_put32(a, n->ip);
    bool lose = have[0] && rr_cmp(r, &best[0], T_A, a, 4) > 0;
    for (int k = 1; k < 3 && !lose; k++) {
        if (!have[k]) continue;
        uint8_t tl = txt_put(k == 1 ? m->txt : m->rtxt, k == 1 ? m->txt_tail : NULL, t);
        lose = rr_cmp(r, &best[k], T_TXT, t, tl) > 0;
    }
    if (lose) probe_again(m, n, now, LOSE_WAIT_US);
}

#define CSUM_DONE 0xFFFFFFFFu   // a UDP checksum of zero: none to check

// ps: the UDP checksum's starting sum, checked once a question turns out to be ours. False when it fails.
static bool query(NetMdns *m, NetIf *n, const Rd *r, const NetUdpRx *u, const uint16_t c[4], uint32_t ps,
                  uint32_t now) {
    uint16_t off = DNS_HDR, e = 0, qt = 0, ans = 0, act = active(m);
    uint8_t qn = 0;
    bool probe = false;
    for (uint16_t i = 0; i < c[0] && i < RECORDS_MAX; i++) {
        int nm = name_at(r, off, &e);
        if (nm < 0 || e + 4u > r->len) {
            m->st.malformed++;
            return true;
        }
        uint16_t type = net_be16(r->d + e), cls = net_be16(r->d + e + 2) & 0x7FFFu;
        off = (uint16_t)(e + 4u);
        if (cls != CLASS_IN && cls != CLASS_ANY) continue;
        uint16_t b = (uint16_t)(answer_bits(nm, type) & act);
        if (b && !qn) {
            qn = (uint8_t)nm;
            qt = type;
        }
        ans |= b;
        if (type == T_ANY && c[2] && unique_of(m, (uint8_t)nm) >= 0) probe = true;
    }
    if (!ans && !probe) return true;
    if (ps != CSUM_DONE && csum(u->data - NET_UDP_HDR, (uint32_t)u->len + NET_UDP_HDR, ps) != 0) return false;
    // Known answers: a record the querier already holds with at least half its TTL left is not sent.
    for (uint16_t i = 0; i < c[1] && i < RECORDS_MAX; i++) {
        Rr x;
        if (!rr_at(r, &off, &x)) {
            m->st.malformed++;
            return true;
        }
        uint16_t b = rec_same(m, n, r, &x);
        if (b && x.ttl >= ttl_of((unsigned)__builtin_ctz(b)) / 2u) {
            if (ans & b) m->st.known++;
            ans = (uint16_t)(ans & ~b);
        }
    }
    if (probe && m->state == MDNS_PROBE) {
        tiebreak(m, n, r, off, c[2], now);
        return true;
    }
    if (!ans) return true;
    m->st.answered++;
    if (m->state != MDNS_ON) return true;
    if (u->sport != NET_PORT_MDNS) {
        // Legacy unicast (RFC 6762 6.7): one owed reply at a time; a newer query waits for a resend.
        if (m->lg_ans) {
            m->st.tx_lost++;
            return true;
        }
        m->lg_ans = ans;
        m->lg_qn = qn;
        m->lg_qt = qt;
        m->lg_ip = u->src;
        m->lg_port = u->sport;
        m->lg_id = net_be16(r->d);
        memcpy(m->lg_mac, u->smac, 6);
        return true;
    }
    // Shared answers wait 20 to 120 ms so several responders do not collide (RFC 6762 6).
    if (probe) {
        m->mc |= MC_DEFEND;
        m->due = now;
    } else if (!m->pend) {
        m->due = now + ((ans & SHARED) ? 20000u + rnd(n, now) % 100001u : 0u);
    }
    m->pend |= ans;
    return true;
}

// Another responder's records: any use of our name while probing, or different data for a record
// we own once announced (RFC 6762 9).
static void response(NetMdns *m, NetIf *n, const Rd *r, const uint16_t c[4], uint32_t now) {
    uint16_t off = DNS_HDR, e = 0;
    for (uint16_t i = 0; i < c[0] && i < RECORDS_MAX; i++) {
        if (name_at(r, off, &e) < 0 || e + 4u > r->len) {
            m->st.malformed++;
            return;
        }
        off = (uint16_t)(e + 4u);
    }
    uint32_t total = (uint32_t)c[1] + c[2] + c[3];
    for (uint32_t i = 0; i < total && i < RECORDS_MAX; i++) {
        Rr x;
        if (!rr_at(r, &off, &x)) {
            m->st.malformed++;
            return;
        }
        if (unique_of(m, x.name) < 0 || x.ttl == 0 || (x.cls & 0x7FFFu) != CLASS_IN) continue;
        if (m->state == MDNS_PROBE) {
            name_lost(m, n, now);
            return;
        }
        bool owned = x.name == NM_HOST ? x.type == T_A : (x.type == T_SRV || x.type == T_TXT);
        if (owned && !rec_same(m, n, r, &x)) {
            m->st.conflicts++;
            probe_again(m, n, now, rnd(n, now) % PROBE_GAP_US);
            return;
        }
    }
}

static bool igmp_rx(NetMdns *m, NetIf *n, const NetUdpRx *u, uint32_t now) {
    if (u->len < 8 || csum(u->data, u->len, 0) != 0) {
        m->st.malformed++;
        return false;
    }
    uint32_t g = net_be32(u->data + 4);
    if (u->data[0] != IGMP_QUERY || (g && g != MDNS_GROUP) || !(m->mc & MC_OK) || !wanted(m)) return true;
    m->st.igmp_queries++;
    // Max response time in tenths of a second: v1 sends 0 (10 s), v3 codes from 128 are floating point.
    uint32_t code = u->data[1];
    if (u->len >= 12 && code >= 128u) code = ((code & 0x0Fu) | 0x10u) << (((code >> 4) & 7u) + 3u);
    if (code == 0) code = 100;
    if (code > 250u) code = 250;
    uint32_t at = now + rnd(n, now) % (code * 100000u);
    if (!m->igmp || (int32_t)(at - m->igmp_due) < 0) m->igmp_due = at;
    if (!m->igmp) m->igmp = 1;
    return true;
}

// Any name of ours, compressed or not, holds our host label, "_dspi" or (AirPlay) "_raop" or its
// instance label literally; a meta query holds "_services". A response matters only for a unique
// name, so other AirPlay receivers' announcements are not parsed. Most traffic is not parsed.
static bool mentions_us(const Rd *r, bool query) {
    for (uint16_t i = DNS_HDR; i + 1u < r->len; i++) {
        uint8_t c = r->d[i];
        if ((c != r->me_len && c != 5u && c != 9u && (!RME_LEN(r) || c != r->rme_len)) || i + 1u + c > r->len)
            continue;
        const uint8_t *p = r->d + i + 1;
        if (lab_eq(p, c, r->me, r->me_len) || (RME_LEN(r) && lab_eq(p, c, r->rme, r->rme_len)))
            return true;
        if (query && (lab_eq(p, c, "_dspi", 5) || lab_eq(p, c, "_services", 9) ||
                      (RME_LEN(r) && lab_eq(p, c, "_raop", 5))))
            return true;
    }
    return false;
}

static void rd_labels(Rd *r, const NetMdns *m, const NetIf *n) {
    r->me_len = net_mdns_label(m, n->mac, r->me);
    r->rme_len = 0;
#if defined(DSPI_MDNS_RAOP)
    if (!m->want_raop) return;
    r->rme_len = net_mdns_raop_label(m, n->mac, r->rme);
    for (uint8_t i = 0; i < r->rme_len; i++)
        if (r->rme[i] >= 'A' && r->rme[i] <= 'Z') r->rme[i] = (char)(r->rme[i] + 32);
#endif
}

// p, ulen and ps: the UDP header, its length and pseudo-header sum, checked only once a packet concerns us.
static bool dns_rx(NetMdns *m, NetIf *n, const NetUdpRx *u, const uint8_t *p, uint16_t ulen, uint32_t ps,
                   uint32_t now) {
    if (m->state < MDNS_PROBE || m->state == MDNS_BYE) return false;
    if (u->len < DNS_HDR) {
        m->st.malformed++;
        return false;
    }
    Rd r;
    r.d = u->data;
    r.len = u->len;
    rd_labels(&r, m, n);
    uint16_t flags = net_be16(u->data + 2);
    const uint16_t c[4] = { net_be16(u->data + 4), net_be16(u->data + 6), net_be16(u->data + 8), net_be16(u->data + 10) };
    bool resp = (flags & 0x8000u) != 0;
    if (!resp) m->st.queries++;
    if (flags & 0x7800u) return true;   // opcode not QUERY: ignored (RFC 6762 18.3)
    if (resp && u->sport != NET_PORT_MDNS) return true;   // RFC 6762 6: ignored
    if (!mentions_us(&r, !resp)) return true;
    if (resp) {
        if (net_be16(p + 6) && csum(p, ulen, ps) != 0) return false;
        response(m, n, &r, c, now);
    } else {
        return query(m, n, &r, u, c, net_be16(p + 6) ? ps : CSUM_DONE, now);
    }
    return true;
}

// The checks net_eth_rx makes (RFC 1122 3.2.1.3 and 3.3.6), then mDNS or IGMP. True when taken.
static bool mcast_rx(NetMdns *m, NetIf *n, RadioSvc *s, const uint8_t *eth, uint16_t have, uint16_t len) {
    const uint8_t *ip = eth + NET_ETH_HDR;
    if (!n->link || !n->ip || have > len || have < NET_ETH_HDR + NET_IP_HDR || net_be16(eth + 12) != 0x0800u ||
        memcmp(eth + 6, n->mac, 6) == 0)   // our own frames, looped back by the access point
        return false;
    uint16_t ihl = (uint16_t)((ip[0] & 0x0Fu) * 4u), tot = net_be16(ip + 2);
    uint32_t src = net_be32(ip + 12), dst = net_be32(ip + 16);
    if ((ip[0] >> 4) != 4 || ihl < NET_IP_HDR || tot < ihl || tot > have - NET_ETH_HDR ||
        csum(ip, ihl, 0) != 0 || (net_be16(ip + 6) & 0x3FFFu) || (dst >> 28) != 0xEu ||
        src == n->ip || src == 0 || src >= 0xE0000000u)
        return false;
    NetUdpRx u = { src, dst, 0, 0, eth + 6, ip + ihl, (uint16_t)(tot - ihl), true };
    uint32_t now = radio_svc_now(s);
    if (ip[9] == IP_IGMP) return igmp_rx(m, n, &u, now);
    if (ip[9] != IP_UDP || dst != MDNS_GROUP || u.len < NET_UDP_HDR) return false;
    const uint8_t *p = u.data;
    uint16_t ulen = net_be16(p + 4);
    uint32_t ps = (src >> 16) + (src & 0xFFFFu) + (dst >> 16) + (dst & 0xFFFFu) + IP_UDP + ulen;
    if (ulen < NET_UDP_HDR || ulen > u.len || net_be16(p + 2) != NET_PORT_MDNS) return false;
    u.sport = net_be16(p);
    u.dport = NET_PORT_MDNS;
    u.data = p + NET_UDP_HDR;
    u.len = (uint16_t)(ulen - NET_UDP_HDR);
    return dns_rx(m, n, &u, p, ulen, ps, now);
}

void net_mdns_eth_rx(void *ctx, NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t len) {
#ifdef DSPI_RADIO_BENCH
    uint32_t t0 = radio_svc_now(s);
#endif
    if (!mcast_rx(ctx, n, s, eth, have, len)) n->st.dropped++;
#ifdef DSPI_RADIO_BENCH
    uint32_t us = radio_svc_now(s) - t0;
    NetBigProf *b = &net_big_prof;
    b->tag |= NET_TAG_MDNS;
    b->mdns_last = (uint16_t)(us > 0xFFFFu ? 0xFFFFu : us);
    if (b->mdns_last > b->mdns_worst) {
        b->mdns_worst = b->mdns_last;
        b->mdns_len = len;
    }
#endif
}

// ---- send ----

typedef struct {
    uint8_t *d;           // DNS message start
    uint16_t pos;
    uint16_t at[NM_LOCAL + 1];   // compression targets by name id, 0 when not yet written
    uint8_t  me_len, rme_len;
    char     me[MDNS_LABEL_MAX];
    char     rme[MDNS_RLABEL_MAX];
} Wr;

static void put_label(Wr *w, const char *s, uint8_t n) {
    w->d[w->pos++] = n;
    memcpy(w->d + w->pos, s, n);
    w->pos = (uint16_t)(w->pos + n);
}

static void put_name(Wr *w, uint8_t id) {
    for (;;) {
        if (w->at[id]) {
            w->d[w->pos++] = (uint8_t)(0xC0u | (w->at[id] >> 8));
            w->d[w->pos++] = (uint8_t)w->at[id];
            return;
        }
        w->at[id] = w->pos;
        switch (id) {
        case NM_LOCAL:
            put_label(w, "local", 5);
            w->d[w->pos++] = 0;
            return;
        case NM_UDP:  put_label(w, "_udp", 4); id = NM_LOCAL; break;
#if defined(DSPI_MDNS_RAOP)   // "_tcp" only ever follows "_raop"
        case NM_TCP:  put_label(w, "_tcp", 4); id = NM_LOCAL; break;
#endif
        case NM_SVC:  put_label(w, "_dspi", 5); id = NM_UDP; break;
#if defined(DSPI_MDNS_RAOP)
        case NM_RSVC: put_label(w, "_raop", 5); id = NM_TCP; break;
        case NM_RINST: put_label(w, w->rme, w->rme_len); id = NM_RSVC; break;
#endif
        case NM_META:
            put_label(w, "_services", 9);
            put_label(w, "_dns-sd", 7);
            id = NM_UDP;
            break;
        case NM_HOST: put_label(w, w->me, w->me_len); id = NM_LOCAL; break;
        default: {
            // Instance label: the host label shown as "DSPi-..." (names compare case-insensitively).
            char b[MDNS_LABEL_MAX];
            memcpy(b, w->me, w->me_len);
            b[0] = 'D';
            b[1] = 'S';
            b[2] = 'P';
            put_label(w, b, w->me_len);
            id = NM_SVC;
            break;
        }
        }
    }
}

static void put_bytes(Wr *w, const uint8_t *p, uint8_t n) {
    memcpy(w->d + w->pos, p, n);
    w->pos = (uint16_t)(w->pos + n);
}

// flush: set the cache-flush bit on unique records (multicast responses, not probes or legacy).
static void put_rr(Wr *w, const NetMdns *m, const NetIf *n, unsigned i, uint32_t ttl, bool flush) {
    static const uint8_t hnsec[3] = { 0, 1, 0x40 };                  // window 0: A
    static const uint8_t insec[7] = { 0, 5, 0, 0, 0x80, 0, 0x40 };   // window 0: TXT, SRV
    put_name(w, k_rname[i]);
    uint8_t *h = w->d + w->pos;
    net_put16(h, k_rtype[i]);
    net_put16(h + 2, (uint16_t)(CLASS_IN | (flush && !((SHARED >> i) & 1u) ? CLASS_FLUSH : 0u)));
    net_put32(h + 4, ttl);
    w->pos = (uint16_t)(w->pos + 10u);
    uint16_t rd = w->pos;
    switch (1u << i) {
#if defined(DSPI_MDNS_RAOP)   // without it no MR_R* bit is ever set
    case MR_RPTR:
        put_name(w, NM_RINST);
        break;
    case MR_RSRV:
        memset(w->d + w->pos, 0, 4);
        net_put16(w->d + w->pos + 4, m->rport);
        w->pos = (uint16_t)(w->pos + 6u);
        put_name(w, NM_HOST);
        break;
    case MR_RTXT:
        w->pos = (uint16_t)(w->pos + txt_put(m->rtxt, NULL, w->d + w->pos));
        break;
    case MR_RNSEC:
        put_name(w, NM_RINST);
        put_bytes(w, insec, sizeof insec);
        break;
    case MR_RMETA:
        put_name(w, NM_RSVC);
        break;
#endif
    case MR_A:
        net_put32(w->d + w->pos, n->ip);
        w->pos = (uint16_t)(w->pos + 4u);
        break;
    case MR_HNSEC:
        put_name(w, NM_HOST);
        put_bytes(w, hnsec, sizeof hnsec);
        break;
    case MR_PTR:
        put_name(w, NM_INST);
        break;
    case MR_SRV:
        memset(w->d + w->pos, 0, 4);
        net_put16(w->d + w->pos + 4, m->port);
        w->pos = (uint16_t)(w->pos + 6u);
        put_name(w, NM_HOST);
        break;
    case MR_TXT:
        w->pos = (uint16_t)(w->pos + txt_put(m->txt, m->txt_tail, w->d + w->pos));
        break;
    case MR_INSEC:
        put_name(w, NM_INST);
        put_bytes(w, insec, sizeof insec);
        break;
    default:
        put_name(w, NM_SVC);
        break;
    }
    net_put16(h + 8, (uint16_t)(w->pos - rd));
}

static void wr_start(Wr *w, const NetMdns *m, const NetIf *n, uint8_t *d, uint16_t id, uint16_t flags) {
    memset(w, 0, sizeof *w);
    w->d = d;
    w->me_len = net_mdns_label(m, n->mac, w->me);
#if defined(DSPI_MDNS_RAOP)
    w->rme_len = net_mdns_raop_label(m, n->mac, w->rme);   // goodbyes need it after AirPlay is off
#endif
    memset(d, 0, DNS_HDR);
    net_put16(d, id);
    net_put16(d + 2, flags);
    w->pos = DNS_HDR;
}

static uint16_t put_records(Wr *w, const NetMdns *m, const NetIf *n, uint16_t set, uint32_t ttl_cap, bool flush) {
    uint16_t k = 0;
    for (unsigned i = 0; i < MDNS_RECORDS; i++) {
        if (!((set >> i) & 1u)) continue;
        uint32_t t = ttl_of(i);
        put_rr(w, m, n, i, t < ttl_cap ? t : ttl_cap, flush);
        k++;
    }
    return k;
}

static void ip_eth(NetIf *n, uint8_t *eth, const uint8_t *dmac, uint32_t dst, uint8_t proto, uint8_t ttl,
                   uint8_t ihl, uint16_t tot) {
    memcpy(eth, dmac, 6);
    memcpy(eth + 6, n->mac, 6);
    net_put16(eth + 12, 0x0800u);
    uint8_t *ip = eth + NET_ETH_HDR;
    ip[0] = (uint8_t)(0x40u | (ihl / 4u));
    ip[1] = proto == IP_IGMP ? 0xC0u : 0u;
    net_put16(ip + 2, tot);
    net_put16(ip + 4, n->ip_id++);
    net_put16(ip + 6, 0x4000u);
    ip[8] = ttl;
    ip[9] = proto;
    ip[10] = ip[11] = 0;
    net_put32(ip + 12, n->ip);
    net_put32(ip + 16, dst);
    if (ihl > NET_IP_HDR) {
        ip[20] = 0x94;   // Router Alert (RFC 2113), required on IGMP
        ip[21] = 4;
        ip[22] = ip[23] = 0;
    }
    net_put16(ip + 10, csum(ip, ihl, 0));
}

// The DNS message is already at eth + NET_UDP_OFF. IP TTL 255 on every mDNS packet (RFC 6762 11).
static bool send_udp(NetIf *n, RadioSvc *s, uint8_t *eth, const uint8_t *dmac, uint32_t dst, uint16_t dport,
                     uint16_t plen) {
    uint8_t *u = eth + NET_ETH_HDR + NET_IP_HDR;
    uint16_t ulen = (uint16_t)(NET_UDP_HDR + plen);
    net_put16(u, NET_PORT_MDNS);
    net_put16(u + 2, dport);
    net_put16(u + 4, ulen);
    u[6] = u[7] = 0;
    uint32_t ps = (n->ip >> 16) + (n->ip & 0xFFFFu) + (dst >> 16) + (dst & 0xFFFFu) + IP_UDP + ulen;
    uint16_t c = csum(u, ulen, ps);
    net_put16(u + 6, c ? c : 0xFFFFu);
    ip_eth(n, eth, dmac, dst, IP_UDP, 255, NET_IP_HDR, (uint16_t)(NET_IP_HDR + ulen));
    return radio_eth_send(s, (uint16_t)(NET_UDP_OFF + plen)) == RADIO_OK;
}

static bool sent_ok(NetMdns *m, bool ok) {
    if (!ok) m->st.tx_lost++;
    return ok;
}

static bool send_igmp(NetMdns *m, NetIf *n, RadioSvc *s, uint8_t *eth) {
    uint8_t *g = eth + NET_ETH_HDR + NET_IP_HDR + 4;
    g[0] = IGMP_REPORT_V2;
    g[1] = 0;
    g[2] = g[3] = 0;
    net_put32(g + 4, MDNS_GROUP);
    net_put16(g + 2, csum(g, 8, 0));
    ip_eth(n, eth, k_group_mac, MDNS_GROUP, IP_IGMP, 1, NET_IP_HDR + 4, NET_IP_HDR + 4 + 8);
    if (!sent_ok(m, radio_eth_send(s, NET_ETH_HDR + NET_IP_HDR + 4 + 8) == RADIO_OK)) return false;
    m->st.igmp_reports++;
    return true;
}

static bool send_probe(NetMdns *m, NetIf *n, RadioSvc *s, uint8_t *eth) {
    Wr w;
    wr_start(&w, m, n, eth + NET_UDP_OFF, 0, 0);
    // Questions for each unique name, type ANY. No QU bit: only multicast reaches this responder.
    static const uint8_t ids[3] = { NM_HOST, NM_INST, NM_RINST };
    uint16_t q = 0;
    for (unsigned i = 0; i < 3; i++) {
        if (unique_of(m, ids[i]) < 0) continue;
        put_name(&w, ids[i]);
        net_put16(w.d + w.pos, T_ANY);
        net_put16(w.d + w.pos + 2, CLASS_IN);
        w.pos = (uint16_t)(w.pos + 4u);
        q++;
    }
    net_put16(w.d + 4, q);
    uint16_t auth = (uint16_t)((MR_A | MR_SRV | MR_TXT | MR_RSRV | MR_RTXT) & active(m));
    net_put16(w.d + 8, put_records(&w, m, n, auth, TTL_SHARED, false));
    if (!sent_ok(m, send_udp(n, s, eth, k_group_mac, MDNS_GROUP, NET_PORT_MDNS, w.pos))) return false;
    m->st.probes++;
    return true;
}

static bool send_response(NetMdns *m, NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t ans, uint16_t add, uint32_t ttl_cap) {
    Wr w;
    wr_start(&w, m, n, eth + NET_UDP_OFF, 0, 0x8400u);
    net_put16(w.d + 6, put_records(&w, m, n, ans, ttl_cap, true));
    net_put16(w.d + 10, put_records(&w, m, n, add, ttl_cap, true));
    if (!sent_ok(m, send_udp(n, s, eth, k_group_mac, MDNS_GROUP, NET_PORT_MDNS, w.pos))) return false;
    uint16_t now16 = (uint16_t)(radio_svc_now(s) >> 10);
    for (unsigned i = 0; i < MDNS_RECORDS; i++)
        if (((ans | add) >> i) & 1u) m->sent[i] = now16;
    m->st.responses++;
    return true;
}

static bool send_legacy(NetMdns *m, NetIf *n, RadioSvc *s, uint8_t *eth) {
    Wr w;
    wr_start(&w, m, n, eth + NET_UDP_OFF, m->lg_id, 0x8400u);
    put_name(&w, m->lg_qn);
    net_put16(w.d + w.pos, m->lg_qt);
    net_put16(w.d + w.pos + 2, CLASS_IN);
    w.pos = (uint16_t)(w.pos + 4u);
    net_put16(w.d + 4, 1);
    net_put16(w.d + 6, put_records(&w, m, n, m->lg_ans, TTL_LEGACY, false));
    net_put16(w.d + 10, put_records(&w, m, n, (uint16_t)(additional(m->lg_ans) & active(m)), TTL_LEGACY, false));
    m->lg_ans = 0;
    if (!sent_ok(m, send_udp(n, s, eth, m->lg_mac, m->lg_ip, m->lg_port, w.pos))) return false;
    m->st.legacy++;
    return true;
}

// Answers owed and allowed by the per-record limit; held ones are tried again shortly.
static bool send_owed(NetMdns *m, NetIf *n, RadioSvc *s, uint8_t *eth, uint32_t now) {
    uint16_t now16 = (uint16_t)(now >> 10);
    uint16_t floor = (m->mc & MC_DEFEND) ? DEFEND_UNITS : LIMIT_UNITS;
    uint16_t ok = 0;
    for (unsigned i = 0; i < MDNS_RECORDS; i++)
        if ((uint16_t)(now16 - m->sent[i]) >= floor) ok |= (uint16_t)(1u << i);
    uint16_t ans = m->pend & ok;
    if (ans != m->pend) {
        m->st.limited++;
        m->due = now + HOLD_US;
    }
    if (!ans) return false;
    m->pend = (uint16_t)(m->pend & ~ans);
    if (!m->pend) m->mc &= (uint8_t)~MC_DEFEND;
    return send_response(m, n, s, eth, ans, (uint16_t)(additional(ans) & ok & active(m)), TTL_SHARED);
}

// ---- control ----

void net_mdns_init(NetMdns *m, NetIf *n, const char *txt, const char *tail) {
    memset(m, 0, sizeof *m);
    bool fits = txt_len(txt, tail) <= MDNS_TXT_MAX;
    m->txt = fits ? txt : "";
    m->txt_tail = fits ? tail : NULL;
    n->on_mcast = net_mdns_eth_rx;
    n->mcast_ctx = m;
}

static void reprobe(NetMdns *m, uint32_t now) {
    m->state = MDNS_PROBE;
    m->count = 0;
    m->pend = 0;
    m->lg_ans = 0;
    m->recs = active(m);
    m->due = now;
}

// One service switched while the other stays: records it adds are probed and announced again, records
// it drops get a goodbye once announced. Both off is the BYE state in net_mdns_poll().
static void services_changed(NetMdns *m, uint16_t was, uint32_t now) {
    uint16_t now_set = active(m);
    if (m->state < MDNS_PROBE || m->state > MDNS_ON || !wanted(m) || now_set == was) return;
    if (m->state != MDNS_PROBE) m->bye |= (uint16_t)(was & ~now_set & GOODBYE);
    m->pend &= now_set;
    m->lg_ans &= now_set;
    if (now_set & ~was) reprobe(m, now);
    else m->recs = now_set;
}

static void rename_commit(NetMdns *m) {
    char b[32];
    m->renaming = 0;
    if (m->rname) m->rname(b, true);
}

// After the old instance's goodbye: the new name is probed and announced like any added record.
static void rename_done(NetMdns *m, uint32_t now) {
    if (!m->renaming) return;
    rename_commit(m);
    if (m->want_raop && m->state >= MDNS_PROBE && m->state <= MDNS_ON) reprobe(m, now);
}

#if defined(DSPI_MDNS_RAOP)
void net_mdns_raop_rename(NetMdns *m, uint32_t now) {
    if (m->want_raop && (m->state == MDNS_ANNOUNCE || m->state == MDNS_ON)) {
        m->bye |= RAOP_NAMED;
        m->renaming = 1;
        return;
    }
    if (m->renaming) return;   // the goodbye still owed commits whatever the name is by then
    rename_commit(m);
    if (m->want_raop && m->state == MDNS_PROBE) reprobe(m, now);   // probes carry the instance name
}
#endif

void net_mdns_config(NetMdns *m, bool want, uint16_t port, uint32_t now) {
    uint16_t was = active(m);
    m->want = want;
    services_changed(m, was, now);
    if (port == m->port) return;
    m->port = port;
    // A new SRV port while advertising: probe and announce again.
    if (m->state >= MDNS_PROBE && m->state <= MDNS_ON) reprobe(m, now);
}

#if defined(DSPI_MDNS_RAOP)
void net_mdns_raop(NetMdns *m, bool want, uint16_t port, const char *txt, MdnsNameFn name, uint32_t now) {
    uint16_t was = active(m);
    m->rtxt = txt && txt_len(txt, NULL) <= MDNS_TXT_MAX &&
              txt_len(txt, NULL) + txt_len(m->txt, m->txt_tail) <= MDNS_TXT_PAIR_MAX ? txt : "";
    m->rname = name;
    if (want && !m->want_raop && name && !m->renaming) {   // a goodbye still owed commits it instead
        char b[32];
        name(b, true);
    }
    m->want_raop = want;
    services_changed(m, was, now);
    if (port == m->rport) return;
    m->rport = port;
    if (m->want_raop && m->state >= MDNS_PROBE && m->state <= MDNS_ON) reprobe(m, now);
}
#endif

void net_mdns_radio_reset(NetMdns *m) {
    m->mc = 0;
    m->state = MDNS_OFF;
    m->pend = m->lg_ans = m->bye = 0;
    m->igmp = 0;
    if (m->renaming) rename_commit(m);
}

// The radio's multicast list: mDNS and all-hosts while wanted, empty otherwise (research_wifi.md 3.2).
static void mc_list(NetMdns *m, RadioSvc *s, uint32_t now, bool busy) {
    if (m->mc & MC_BUSY) {
        int r = radio_ioctl_poll(s, NULL, NULL);
        if (r == RADIO_PENDING) return;
        bool add = (m->mc & MC_ADD) != 0;
        m->mc &= (uint8_t)~(MC_BUSY | MC_ADD);
        if (r == RADIO_OK) m->mc = add ? (uint8_t)(m->mc | MC_OK) : (uint8_t)(m->mc & ~(MC_MAY | MC_OK));
        else {
            m->due = now + RETRY_US;
            m->mc |= MC_RETRY;
        }
        return;
    }
    bool add = wanted(m) && !(m->mc & MC_OK);
    bool clear = !wanted(m) && (m->mc & MC_MAY) && m->state <= MDNS_JOIN;   // after any goodbye
    // Only a refused list waits for due: any other due may be stale, and the us clock wraps.
    bool wait = (m->mc & MC_RETRY) && !after(now, m->due);
    if (!add && !clear) m->mc &= (uint8_t)~MC_HELD;
    if ((!add && !clear) || wait || !radio_ioctl_idle(s) || !radio_svc_spare_credit(s)) return;
    // Busy passes hold the write DEFER_MAX_US at most, timed from the first (due is free until it goes).
    if (busy && !(m->mc & MC_HELD)) {
        m->mc |= MC_HELD;
        m->due = now;
    }
    if (busy && !after(now, m->due + DEFER_MAX_US)) return;
    uint8_t v[16] = { 0 };
    if (add) {
        v[0] = 2;
        memcpy(v + 4, k_group_mac, 6);
        memcpy(v + 10, k_group_mac, 5);
        v[15] = 0x01;   // 224.0.0.1, where IGMP queries go
    }
    if (radio_iovar_set(s, "mcast_list", v, add ? 16u : 4u) != RADIO_OK) return;
    m->mc = (uint8_t)((m->mc & ~(MC_RETRY | MC_HELD)) | MC_BUSY | (add ? MC_ADD | MC_MAY : 0));
}

// Errs towards true: false means net_mdns_poll() would change and send nothing. Only the
// steady states (advertising, or off with nothing to withdraw) can be false.
bool RADIO_HOT_RAM(net_mdns_due)(const NetMdns *m, const NetIf *n, uint32_t now) {
    bool up = n->link && n->ip, want = wanted(m);
    if (m->mc & MC_BUSY) return true;
    if (m->state == MDNS_ON) {
        if (!up || !want || !(m->mc & MC_OK) || !n->mc_on || n->ip != m->ip || m->bye || m->lg_ans) return true;
        return (m->pend && after(now, m->due)) || (m->igmp && after(now, m->igmp_due));
    }
    return m->state != MDNS_OFF || (want && up) || (m->mc & (MC_OK | MC_MAY)) || n->mc_on || m->pend || m->lg_ans ||
           m->bye || m->igmp;
}

void net_mdns_poll(NetMdns *m, NetIf *n, RadioSvc *s, uint32_t now, bool busy) {
    bool up = n->link && n->ip;
    if (!up) m->mc &= (uint8_t)~(MC_OK | MC_RETRY | MC_HELD);
    if (up || (m->mc & MC_BUSY)) mc_list(m, s, now, busy);
    n->mc_on = wanted(m) && (m->mc & MC_OK);
    if (!up) {
        m->state = MDNS_OFF;   // a new link or address is probed afresh (RFC 6762 8.3)
        m->pend = m->lg_ans = m->bye = 0;
        m->igmp = 0;
        if (m->renaming) rename_commit(m);
        return;
    }
    switch (m->state) {
    case MDNS_OFF:
        if (wanted(m)) m->state = MDNS_JOIN;
        return;
    case MDNS_JOIN:
        if (!wanted(m)) m->state = MDNS_OFF;
        else if (m->mc & MC_OK) {
            probe_again(m, n, now, rnd(n, now) % PROBE_GAP_US);
            m->igmp = 2;
            m->igmp_due = now;
        }
        return;
    case MDNS_BYE:
        break;
    default:
        if (!wanted(m)) {
            // Nothing was announced while probing, so nothing to withdraw.
            m->state = m->state == MDNS_PROBE ? MDNS_OFF : MDNS_BYE;
            m->pend = m->lg_ans = 0;
            m->igmp = 0;
            m->bye = (uint16_t)((m->bye | m->recs) & GOODBYE);
            if (m->state == MDNS_OFF) {
                if (m->renaming) rename_commit(m);
                return;
            }
        } else if (n->ip != m->ip) {
            probe_again(m, n, now, 0);
        }
        break;
    }
    // One frame per pass. A send waits for a pass with no other work, unless it is overdue.
    uint8_t *eth = radio_eth_tx_buf(s);
    if (!eth) return;
    if (m->state == MDNS_BYE) {
        if (!busy && send_response(m, n, s, eth, m->bye, 0, 0)) {
            m->state = MDNS_OFF;
            m->bye = 0;
            rename_done(m, now);
        }
        return;
    }
    if (m->bye && !busy && m->state != MDNS_PROBE) {
        if (send_response(m, n, s, eth, m->bye, 0, 0)) {
            m->bye = 0;
            rename_done(m, now);
        }
        return;
    }
    bool timed = after(now, m->due) && (!busy || after(now, m->due + DEFER_MAX_US));
    if (m->state == MDNS_PROBE && timed) {
        if (m->count < 3) {
            if (send_probe(m, n, s, eth)) m->count++;
            m->due = now + PROBE_GAP_US;
            return;
        }
        m->state = MDNS_ANNOUNCE;
        m->count = 0;
    }
    if (m->state == MDNS_ANNOUNCE && timed) {
        if (send_response(m, n, s, eth, m->recs, 0, TTL_SHARED)) m->count++;
        m->due = now + ANNOUNCE_GAP_US;
        if (m->count >= 2) m->state = MDNS_ON;
        return;
    }
    if (m->state == MDNS_ON) {
        if (m->lg_ans && !busy) {
            send_legacy(m, n, s, eth);
            return;
        }
        if (m->pend && timed && send_owed(m, n, s, eth, now)) return;
    }
    if (m->igmp && after(now, m->igmp_due) && (!busy || after(now, m->igmp_due + DEFER_MAX_US))) {
        if (send_igmp(m, n, s, eth)) m->igmp--;
        m->igmp_due = now + REPORT_GAP_US;
    }
}
