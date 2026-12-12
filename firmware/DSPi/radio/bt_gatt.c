/*
 * bt_gatt.c: fixed GATT database and ATT server (see bt_gatt.h). PDUs and error codes: Core Vol 3
 * Part F 3.4; the table and the request set: research_bluetooth.md 7.2 and 7.3.
 */
#include "bt_gatt.h"

#include <string.h>

#define ATT_ERR             0x01u
#define ATT_MTU_REQ         0x02u
#define ATT_FIND_INFO       0x04u
#define ATT_FIND_TYPE       0x06u
#define ATT_READ_TYPE       0x08u
#define ATT_READ            0x0Au
#define ATT_READ_BLOB       0x0Cu
#define ATT_READ_GROUP      0x10u
#define ATT_WRITE_REQ       0x12u
#define ATT_WRITE_RSP       0x13u
#define ATT_CONFIRM         0x1Eu
#define ATT_WRITE_CMD       0x52u
#define ATT_CMD_FLAG        0x40u

#define E_HANDLE            0x01u
#define E_READ              0x02u
#define E_WRITE             0x03u
#define E_PDU               0x04u
#define E_UNSUPPORTED       0x06u
#define E_OFFSET            0x07u
#define E_NOT_FOUND         0x0Au
#define E_VALUE_LEN         0x0Du
#define E_GROUP             0x10u

#define UUID_PRIMARY        0x2800u
#define UUID_CHAR           0x2803u
#define UUID_CCCD           0x2902u

// dcdd934e-90a2-4b1b-acfe-65cb2a3eb724; the characteristics count on from it in the first field.
const uint8_t bt_gatt_uuid_svc[16] = { 0x24, 0xB7, 0x3E, 0x2A, 0xCB, 0x65, 0xFE, 0xAC,
                                       0x1B, 0x4B, 0xA2, 0x90, 0x4E, 0x93, 0xDD, 0xDC };
const uint8_t bt_gatt_uuid_cmd[16] = { 0x24, 0xB7, 0x3E, 0x2A, 0xCB, 0x65, 0xFE, 0xAC,
                                       0x1B, 0x4B, 0xA2, 0x90, 0x4F, 0x93, 0xDD, 0xDC };
const uint8_t bt_gatt_uuid_rpl[16] = { 0x24, 0xB7, 0x3E, 0x2A, 0xCB, 0x65, 0xFE, 0xAC,
                                       0x1B, 0x4B, 0xA2, 0x90, 0x50, 0x93, 0xDD, 0xDC };

// Attribute types by handle; 0 marks the two 128-bit characteristic values.
static const uint16_t k_type[BT_GATT_H_LAST + 1] = {
    0, UUID_PRIMARY, UUID_CHAR, 0x2A00, UUID_CHAR, 0x2A01, UUID_PRIMARY, UUID_CHAR, 0x2A05, UUID_CCCD,
    UUID_PRIMARY, UUID_CHAR, 0, UUID_CHAR, 0, UUID_CCCD,
};
// Characteristic declarations: properties, value handle, 16-bit UUID (0: the 128-bit one follows).
static const uint8_t k_char[5][5] = {
    { 0x02, 0x03, 0x00, 0x00, 0x2A }, { 0x02, 0x05, 0x00, 0x01, 0x2A }, { 0x20, 0x08, 0x00, 0x05, 0x2A },
    { 0x0C, 0x0C, 0x00, 0, 0 }, { 0x10, 0x0E, 0x00, 0, 0 },
};

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static const uint8_t *type128(uint16_t h) { return h == BT_GATT_H_CMD ? bt_gatt_uuid_cmd : bt_gatt_uuid_rpl; }

static uint16_t group_end(uint16_t h) {
    return h < BT_GATT_H_GATT ? BT_GATT_H_GATT - 1u : h < BT_GATT_H_SVC ? BT_GATT_H_SVC - 1u : BT_GATT_H_LAST;
}

// The value of h into out (32 bytes), or minus an ATT error when it cannot be read.
static int value(const BtGattConn *c, uint16_t h, const char *name, uint8_t nl, uint8_t *out) {
    switch (h) {
    case BT_GATT_H_GAP: wr16(out, 0x1800u); return 2;
    case BT_GATT_H_NAME: memcpy(out, name, nl); return nl;
    case BT_GATT_H_APPEAR: wr16(out, 0x0000u); return 2;   // unknown appearance
    case BT_GATT_H_GATT: wr16(out, 0x1801u); return 2;
    case BT_GATT_H_SVC: memcpy(out, bt_gatt_uuid_svc, 16); return 16;
    case BT_GATT_H_SC_CCCD: wr16(out, c->cccd & BT_GATT_CCCD_SC ? 2u : 0u); return 2;
    case BT_GATT_H_RPL_CCCD: wr16(out, c->cccd & BT_GATT_CCCD_NOTIFY ? 1u : 0u); return 2;
    case 2: case 4: case 7: case 11: case 13: {
        const uint8_t *d = k_char[h == 2 ? 0 : h == 4 ? 1 : h == 7 ? 2 : h == 11 ? 3 : 4];
        memcpy(out, d, 3);
        if (d[3] | d[4]) {
            memcpy(out + 3, d + 3, 2);
            return 5;
        }
        memcpy(out + 3, type128(rd16(d + 1)), 16);
        return 19;
    }
    default: return -(int)E_READ;   // Service Changed and the two vendor values are not readable
    }
}

static uint16_t err(uint8_t *rsp, uint8_t op, uint16_t h, uint8_t code) {
    rsp[0] = ATT_ERR;
    rsp[1] = op;
    wr16(rsp + 2, h);
    rsp[4] = code;
    return 5;
}

// Start and end handles of a ranged request, or an error response already built.
static bool range(const uint8_t *q, uint8_t *rsp, uint16_t *len, uint16_t *s, uint16_t *e) {
    *s = rd16(q + 1);
    *e = rd16(q + 3);
    if (*s && *s <= *e) return true;
    *len = err(rsp, q[0], *s, E_HANDLE);
    return false;
}

// type: a 2 or 16 byte UUID from a request; true when h's attribute type is it.
static bool type_is(uint16_t h, const uint8_t *type, uint16_t tl) {
    if (tl == 2) return k_type[h] && k_type[h] == rd16(type);
    if (tl != 16) return false;
    if (!k_type[h]) return memcmp(type, type128(h), 16) == 0;
    // A 16-bit type in Base UUID form: 0000xxxx-0000-1000-8000-00805F9B34FB.
    static const uint8_t base[12] = { 0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00 };
    return memcmp(type, base, 12) == 0 && rd16(type + 12) == k_type[h] && rd16(type + 14) == 0;
}

static uint16_t find_info(const uint8_t *q, uint8_t *rsp, uint16_t lim) {
    uint16_t s, e, len;
    if (!range(q, rsp, &len, &s, &e)) return len;
    len = 2;
    for (uint16_t h = s; h <= e && h <= BT_GATT_H_LAST; h++) {
        uint8_t fmt = k_type[h] ? 1u : 2u, sz = fmt == 1 ? 4u : 18u;
        if (len == 2) rsp[1] = fmt;
        else if (rsp[1] != fmt) break;
        if (len + sz > lim) break;
        wr16(rsp + len, h);
        if (fmt == 1) wr16(rsp + len + 2, k_type[h]);
        else memcpy(rsp + len + 2, type128(h), 16);
        len = (uint16_t)(len + sz);
    }
    if (len == 2) return err(rsp, q[0], s, E_NOT_FOUND);
    rsp[0] = (uint8_t)(ATT_FIND_INFO + 1u);
    return len;
}

// Primary services only, by UUID: what phones send to find one service.
static uint16_t find_type(const BtGattConn *c, const uint8_t *q, uint16_t n, uint8_t *rsp, uint16_t lim) {
    uint16_t s, e, len;
    if (n < 7) return err(rsp, q[0], 0, E_PDU);
    if (!range(q, rsp, &len, &s, &e)) return len;
    len = 1;
    if (rd16(q + 5) == UUID_PRIMARY) {
        for (uint16_t h = s; h <= e && h <= BT_GATT_H_LAST && len + 4u <= lim; h++) {
            if (k_type[h] != UUID_PRIMARY) continue;
            uint8_t v[32];
            int vl = value(c, h, NULL, 0, v);
            if (vl != (int)(n - 7u) || memcmp(v, q + 7, (size_t)vl) != 0) continue;
            wr16(rsp + len, h);
            wr16(rsp + len + 2, group_end(h));
            len = (uint16_t)(len + 4u);
        }
    }
    if (len == 1) return err(rsp, q[0], s, E_NOT_FOUND);
    rsp[0] = (uint8_t)(ATT_FIND_TYPE + 1u);
    return len;
}

// Read By Type and Read By Group Type: entries of one length, as many as fit.
static uint16_t read_by(const BtGattConn *c, const uint8_t *q, uint16_t n, const char *name, uint8_t nl,
                        uint8_t *rsp, uint16_t lim) {
    uint16_t s, e, len;
    bool group = q[0] == ATT_READ_GROUP;
    if (n != 7 && n != 21) return err(rsp, q[0], 0, E_PDU);
    if (!range(q, rsp, &len, &s, &e)) return len;
    uint16_t tl = (uint16_t)(n - 5u);
    if (group && !type_is(BT_GATT_H_GAP, q + 5, tl)) return err(rsp, q[0], s, E_GROUP);
    uint8_t hdr = group ? 4u : 2u;
    len = 2;
    for (uint16_t h = s; h <= e && h <= BT_GATT_H_LAST; h++) {
        if (!type_is(h, q + 5, tl)) continue;
        uint8_t v[32];
        int vl = value(c, h, name, nl, v);
        if (vl < 0) {
            if (len == 2) return err(rsp, q[0], h, (uint8_t)-vl);
            break;
        }
        uint16_t max = (uint16_t)((lim - 2u < 255u ? lim - 2u : 255u) - hdr);
        if ((uint16_t)vl > max) vl = max;
        if (len == 2) rsp[1] = (uint8_t)(hdr + vl);
        else if (rsp[1] != hdr + vl) break;
        if (len + hdr + vl > lim) break;
        wr16(rsp + len, h);
        if (group) wr16(rsp + len + 2, group_end(h));
        memcpy(rsp + len + hdr, v, (size_t)vl);
        len = (uint16_t)(len + hdr + vl);
        if (group) h = group_end(h);
    }
    if (len == 2) return err(rsp, q[0], s, E_NOT_FOUND);
    rsp[0] = (uint8_t)(q[0] + 1u);
    return len;
}

static uint16_t read(const BtGattConn *c, const uint8_t *q, uint16_t n, const char *name, uint8_t nl,
                     uint8_t *rsp, uint16_t lim) {
    bool blob = q[0] == ATT_READ_BLOB;
    if (n != (blob ? 5u : 3u)) return err(rsp, q[0], 0, E_PDU);
    uint16_t h = rd16(q + 1), off = blob ? rd16(q + 3) : 0u;
    if (!h || h > BT_GATT_H_LAST) return err(rsp, q[0], h, E_HANDLE);
    uint8_t v[32];
    int vl = value(c, h, name, nl, v);
    if (vl < 0) return err(rsp, q[0], h, (uint8_t)-vl);
    if (off > vl) return err(rsp, q[0], h, E_OFFSET);
    uint16_t k = (uint16_t)(vl - off);
    if (k > lim - 1u) k = (uint16_t)(lim - 1u);
    rsp[0] = (uint8_t)(q[0] + 1u);
    memcpy(rsp + 1, v + off, k);
    return (uint16_t)(1u + k);
}

static uint16_t write(BtGattConn *c, const uint8_t *q, uint16_t n, uint8_t *rsp, BtGattWrite *wr) {
    bool cmd = q[0] == ATT_WRITE_CMD;
    if (n < 3) return cmd ? 0u : err(rsp, q[0], 0, E_PDU);
    uint16_t h = rd16(q + 1), vl = (uint16_t)(n - 3u);
    uint8_t code = 0;
    if (h == BT_GATT_H_CMD) {
        wr->hit = true;
        wr->req = !cmd;
        wr->off = 3;
        return 0;
    }
    if (h == BT_GATT_H_SC_CCCD || h == BT_GATT_H_RPL_CCCD) {
        if (vl != 2) {
            code = E_VALUE_LEN;
        } else {
            uint8_t bit = h == BT_GATT_H_SC_CCCD ? BT_GATT_CCCD_SC : BT_GATT_CCCD_NOTIFY;
            uint16_t want = h == BT_GATT_H_SC_CCCD ? 2u : 1u;   // indicate, or notify
            if (rd16(q + 3) & want) c->cccd |= bit;
            else c->cccd &= (uint8_t)~bit;
        }
    } else {
        code = !h || h > BT_GATT_H_LAST ? E_HANDLE : E_WRITE;
    }
    if (cmd) return 0;
    if (code) return err(rsp, q[0], h, code);
    rsp[0] = ATT_WRITE_RSP;
    return 1;
}

bool bt_gatt_att_reads_name(const uint8_t *q, uint16_t n) {
    return n && (q[0] == ATT_READ_TYPE || q[0] == ATT_READ_GROUP || q[0] == ATT_READ || q[0] == ATT_READ_BLOB);
}

uint16_t bt_gatt_att(BtGattConn *c, const uint8_t *q, uint16_t n, const char *name, uint8_t nl,
                     uint8_t *rsp, uint16_t cap, BtGattWrite *wr) {
    wr->hit = false;
    if (!n) return 0;
    uint16_t lim = c->mtu < cap ? c->mtu : cap;
    switch (q[0]) {
    case ATT_MTU_REQ: {
        if (n != 3) return err(rsp, q[0], 0, E_PDU);
        uint16_t m = rd16(q + 1);
        m = m < BT_ATT_MTU_MIN ? BT_ATT_MTU_MIN : m > BT_ATT_MTU_SERVER ? BT_ATT_MTU_SERVER : m;
        c->mtu = m;
        rsp[0] = (uint8_t)(ATT_MTU_REQ + 1u);
        wr16(rsp + 1, BT_ATT_MTU_SERVER);
        return 3;
    }
    case ATT_FIND_INFO: return n == 5 ? find_info(q, rsp, lim) : err(rsp, q[0], 0, E_PDU);
    case ATT_FIND_TYPE: return find_type(c, q, n, rsp, lim);
    case ATT_READ_TYPE:
    case ATT_READ_GROUP: return read_by(c, q, n, name, nl, rsp, lim);
    case ATT_READ:
    case ATT_READ_BLOB: return read(c, q, n, name, nl, rsp, lim);
    case ATT_WRITE_REQ:
    case ATT_WRITE_CMD: return write(c, q, n, rsp, wr);
    case ATT_CONFIRM: return 0;
    default:
        // Unknown commands are ignored; so are a peer server's notifications and indications.
        if ((q[0] & ATT_CMD_FLAG) || q[0] == 0x1Bu || q[0] == 0x1Du || (q[0] & 1u)) return 0;
        return err(rsp, q[0], 0, E_UNSUPPORTED);
    }
}
