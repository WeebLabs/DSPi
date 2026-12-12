/*
 * bt_gatt_test.c: the fixed GATT database and ATT server (bt_gatt.c) as iOS and Android discover it,
 * MTU exchange, CCCD and command writes, every error code it sends, and a fuzz of arbitrary PDUs.
 */
#include <stdlib.h>
#include <string.h>

#include "bt_gatt.h"
#include "test_util.h"

static BtGattConn g_c;
static uint8_t g_r[300];
static uint16_t g_n;
static BtGattWrite g_wr;
static const char NAME[] = "DSPi Living Room";
#define NL ((uint8_t)(sizeof NAME - 1u))

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint16_t att(const uint8_t *q, uint16_t n) {
    memset(g_r, 0xEE, sizeof g_r);
    g_n = bt_gatt_att(&g_c, q, n, NAME, NL, g_r, 56, &g_wr);
    return g_n;
}

#define ATT(...)                                        \
    do {                                                \
        const uint8_t q_[] = { __VA_ARGS__ };           \
        att(q_, (uint16_t)sizeof q_);                   \
    } while (0)

static bool is_err(uint8_t op, uint16_t h, uint8_t code) {
    return g_n == 5 && g_r[0] == 0x01 && g_r[1] == op && rd16(g_r + 2) == h && g_r[4] == code;
}

static void fresh(void) {
    memset(&g_c, 0, sizeof g_c);
    g_c.mtu = BT_ATT_MTU_MIN;
}

// Primary services by group type, then characteristics per service, then descriptors: what iOS sends.
static void test_ios_discovery(void) {
    fresh();
    ATT(0x02, 0x0F, 0x02);   // Exchange MTU, client 527
    CHECK(g_n == 3 && g_r[0] == 0x03 && rd16(g_r + 1) == BT_ATT_MTU_SERVER && g_c.mtu == BT_ATT_MTU_SERVER,
          "MTU: server 247, agreed min(527, 247)");
    // Read By Group Type 0x0001-0xFFFF: the two 16-bit services in one response, the vendor one next.
    ATT(0x10, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x28);
    CHECK(g_n == 2 + 12 && g_r[0] == 0x11 && g_r[1] == 6 && rd16(g_r + 2) == 1 && rd16(g_r + 4) == 5 &&
          rd16(g_r + 6) == 0x1800 && rd16(g_r + 8) == 6 && rd16(g_r + 10) == 9 && rd16(g_r + 12) == 0x1801,
          "group: GAP 1-5 and GATT 6-9, 6-byte entries");
    ATT(0x10, 0x0A, 0x00, 0xFF, 0xFF, 0x00, 0x28);
    CHECK(g_n == 2 + 20 && g_r[1] == 20 && rd16(g_r + 2) == 0x0A && rd16(g_r + 4) == 0x0F &&
          memcmp(g_r + 6, bt_gatt_uuid_svc, 16) == 0, "group: vendor 10-15, 128-bit UUID");
    ATT(0x10, 0x10, 0x00, 0xFF, 0xFF, 0x00, 0x28);
    CHECK(is_err(0x10, 0x10, 0x0A), "group past the last: Attribute Not Found");
    // Characteristics of the vendor service.
    ATT(0x08, 0x0A, 0x00, 0x0F, 0x00, 0x03, 0x28);
    CHECK(g_n == 2 + 42 && g_r[0] == 0x09 && g_r[1] == 21 && rd16(g_r + 2) == 0x0B && g_r[4] == 0x0C &&
          rd16(g_r + 5) == BT_GATT_H_CMD && memcmp(g_r + 7, bt_gatt_uuid_cmd, 16) == 0,
          "command characteristic: write and write without response, value 0x000C");
    CHECK(rd16(g_r + 23) == 0x0D && g_r[25] == 0x10 && rd16(g_r + 26) == BT_GATT_H_RPL &&
          memcmp(g_r + 28, bt_gatt_uuid_rpl, 16) == 0, "reply characteristic in the same response: notify, value 0x000E");
    g_c.mtu = BT_ATT_MTU_MIN;
    ATT(0x08, 0x0C, 0x00, 0x0F, 0x00, 0x03, 0x28);
    CHECK(g_n == 2 + 21 && rd16(g_r + 2) == 0x0D, "MTU 23: one 21-byte entry per response");
    g_c.mtu = BT_ATT_MTU_SERVER;
    ATT(0x08, 0x0E, 0x00, 0x0F, 0x00, 0x03, 0x28);
    CHECK(is_err(0x08, 0x0E, 0x0A), "no more characteristics");
    // Descriptors after the reply value.
    ATT(0x04, 0x0F, 0x00, 0x0F, 0x00);
    CHECK(g_n == 6 && g_r[0] == 0x05 && g_r[1] == 1 && rd16(g_r + 2) == 0x0F && rd16(g_r + 4) == 0x2902, "CCCD at 0x000F");
    // Subscribe.
    ATT(0x12, 0x0F, 0x00, 0x01, 0x00);
    CHECK(g_n == 1 && g_r[0] == 0x13 && (g_c.cccd & BT_GATT_CCCD_NOTIFY), "CCCD write: notifications on");
    ATT(0x0A, 0x0F, 0x00);
    CHECK(g_n == 3 && g_r[0] == 0x0B && rd16(g_r + 1) == 1, "CCCD reads back 1");
    // GAP name and Service Changed's CCCD as iOS reads them.
    ATT(0x08, 0x01, 0x00, 0x05, 0x00, 0x00, 0x2A);
    CHECK(g_n == 2 + 2 + NL && g_r[1] == 2 + NL && rd16(g_r + 2) == 3 && memcmp(g_r + 4, NAME, NL) == 0,
          "Read By Type 0x2A00: the device name");
    ATT(0x12, 0x09, 0x00, 0x02, 0x00);
    CHECK(g_n == 1 && (g_c.cccd & BT_GATT_CCCD_SC), "Service Changed CCCD: indications on (stored only)");
}

// Android: MTU 517, Find By Type Value for the vendor service, characteristics across the whole table.
static void test_android_discovery(void) {
    fresh();
    ATT(0x02, 0x05, 0x02);
    CHECK(g_c.mtu == BT_ATT_MTU_SERVER, "MTU 517 agreed down to 247");
    uint8_t q[23] = { 0x06, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x28 };
    memcpy(q + 7, bt_gatt_uuid_svc, 16);
    att(q, sizeof q);
    CHECK(g_n == 5 && g_r[0] == 0x07 && rd16(g_r + 1) == 0x0A && rd16(g_r + 3) == 0x0F, "Find By Type Value: 10-15");
    uint8_t q2[9] = { 0x06, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x28, 0x01, 0x18 };
    att(q2, sizeof q2);
    CHECK(g_n == 5 && rd16(g_r + 1) == 6 && rd16(g_r + 3) == 9, "Find By Type Value: GATT 6-9");
    q[22] ^= 1;
    att(q, sizeof q);
    CHECK(is_err(0x06, 1, 0x0A), "an unknown service: not found");
    // Read By Type 0x2803 over the whole table: 16-bit entries first, a different length ends the response.
    ATT(0x08, 0x01, 0x00, 0xFF, 0xFF, 0x03, 0x28);
    CHECK(g_r[0] == 0x09 && g_r[1] == 7 && g_n == 2 + 3 * 7 && rd16(g_r + 2) == 2 && rd16(g_r + 9) == 4 &&
          rd16(g_r + 16) == 7 && g_r[18] == 0x20 && rd16(g_r + 19) == 8 && rd16(g_r + 21) == 0x2A05,
          "three 16-bit declarations, Service Changed indicate");
    // Find Information across a format change: 16-bit handles only, stopping before 0x000C.
    ATT(0x04, 0x0A, 0x00, 0x0F, 0x00);
    CHECK(g_r[1] == 1 && g_n == 2 + 2 * 4 && rd16(g_r + 2) == 0x0A && rd16(g_r + 6) == 0x0B, "info: 10, 11 then stop");
    ATT(0x04, 0x0C, 0x00, 0x0C, 0x00);
    CHECK(g_r[1] == 2 && g_n == 2 + 18 && rd16(g_r + 2) == 0x0C && memcmp(g_r + 4, bt_gatt_uuid_cmd, 16) == 0,
          "info: 0x000C as a 128-bit type");
    // Read By Type with a 128-bit type in Base UUID form matches the 16-bit attribute.
    uint8_t q3[21] = { 0x08, 0x01, 0x00, 0xFF, 0xFF, 0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
                       0x00, 0x10, 0x00, 0x00, 0x00, 0x2A, 0x00, 0x00 };
    att(q3, sizeof q3);
    CHECK(g_r[0] == 0x09 && rd16(g_r + 2) == 3, "0x2A00 in Base UUID form found");
    ATT(0x52, 0x0F, 0x00, 0x01, 0x00);
    CHECK(g_n == 0 && (g_c.cccd & BT_GATT_CCCD_NOTIFY), "CCCD by Write Command: no response, takes effect");
    ATT(0x52, 0x0F, 0x00, 0x00, 0x00);
    CHECK(!(g_c.cccd & BT_GATT_CCCD_NOTIFY), "and off again");
}

static void test_writes(void) {
    fresh();
    ATT(0x12, 0x0C, 0x00, 0xC0, 0xA5, 0x02);
    CHECK(g_n == 0 && g_wr.hit && g_wr.req && g_wr.off == 3, "command Write Request: handed over, response owed");
    ATT(0x52, 0x0C, 0x00, 0xC0);
    CHECK(g_n == 0 && g_wr.hit && !g_wr.req, "command Write Command: handed over, no response");
    ATT(0x12, 0x0E, 0x00, 0x01);
    CHECK(is_err(0x12, 0x0E, 0x03) && !g_wr.hit, "reply value: Write Not Permitted");
    ATT(0x12, 0x03, 0x00, 0x41);
    CHECK(is_err(0x12, 0x03, 0x03), "device name: Write Not Permitted");
    ATT(0x12, 0x10, 0x00, 0x01);
    CHECK(is_err(0x12, 0x10, 0x01), "past the table: Invalid Handle");
    ATT(0x12, 0x0F, 0x00, 0x01);
    CHECK(is_err(0x12, 0x0F, 0x0D), "CCCD of one byte: Invalid Attribute Value Length");
    ATT(0x52, 0x10, 0x00, 0x01);
    CHECK(g_n == 0, "Write Command errors are silent");
    ATT(0x12, 0x0C);
    CHECK(is_err(0x12, 0, 0x04) && !g_wr.hit, "truncated write: Invalid PDU");
}

static void test_errors(void) {
    fresh();
    ATT(0x0A, 0x0C, 0x00);
    CHECK(is_err(0x0A, 0x0C, 0x02), "command value: Read Not Permitted");
    ATT(0x0A, 0x08, 0x00);
    CHECK(is_err(0x0A, 0x08, 0x02), "Service Changed: Read Not Permitted");
    ATT(0x0A, 0x00, 0x00);
    CHECK(is_err(0x0A, 0x00, 0x01), "handle 0: Invalid Handle");
    ATT(0x04, 0x05, 0x00, 0x04, 0x00);
    CHECK(is_err(0x04, 0x05, 0x01), "start above end: Invalid Handle");
    ATT(0x10, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x28);
    CHECK(is_err(0x10, 0x01, 0x10), "group type 0x2801: Unsupported Group Type");
    ATT(0x08, 0x0A, 0x00, 0x0F, 0x00, 0x00, 0x00);
    CHECK(is_err(0x08, 0x0A, 0x0A), "an unknown type: not found");
    uint8_t rt[21] = { 0x08, 0x01, 0x00, 0xFF, 0xFF };
    memcpy(rt + 5, bt_gatt_uuid_cmd, 16);
    att(rt, sizeof rt);
    CHECK(is_err(0x08, 0x0C, 0x02), "Read By Type for the command value: Read Not Permitted at its handle");
    ATT(0x16, 0x0C, 0x00, 0x00, 0x00, 0x01);
    CHECK(is_err(0x16, 0, 0x06), "Prepare Write: Request Not Supported");
    ATT(0x18, 0x01);
    CHECK(is_err(0x18, 0, 0x06), "Execute Write: Request Not Supported");
    ATT(0x0E, 0x01, 0x00, 0x03, 0x00);
    CHECK(is_err(0x0E, 0, 0x06), "Read Multiple: Request Not Supported");
    ATT(0x1E);
    CHECK(g_n == 0, "Handle Value Confirmation: nothing");
    ATT(0x1B, 0x01, 0x00, 0x00);
    CHECK(g_n == 0, "a peer's notification: ignored");
    ATT(0xD2, 0x0C, 0x00);
    CHECK(g_n == 0 && !g_wr.hit, "Signed Write Command: ignored");
    ATT(0x03, 0x17, 0x00);
    CHECK(g_n == 0, "a response opcode: ignored");
    ATT(0x02, 0x10);
    CHECK(is_err(0x02, 0, 0x04), "short MTU request: Invalid PDU");
    ATT(0x02, 0x05, 0x00);
    CHECK(g_n == 3 && g_c.mtu == BT_ATT_MTU_MIN, "an MTU below 23 is taken as 23");
    // Read Blob of the name at MTU 23: 22 bytes, then the rest; an offset past the end is refused.
    ATT(0x0A, 0x03, 0x00);
    CHECK(g_n == 1 + NL && g_r[0] == 0x0B, "the 16-byte name fits MTU 23 whole");
    ATT(0x0C, 0x03, 0x00, 0x05, 0x00);
    CHECK(g_n == 1 + NL - 5 && g_r[0] == 0x0D && memcmp(g_r + 1, NAME + 5, NL - 5) == 0, "blob from offset 5");
    ATT(0x0C, 0x03, 0x00, 0x20, 0x00);
    CHECK(is_err(0x0C, 0x03, 0x07), "blob past the end: Invalid Offset");
    // At MTU 23 a 128-bit group entry is 20 bytes: one per response.
    ATT(0x10, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x28);
    CHECK(g_n == 14, "MTU 23: both 6-byte entries fit (14 of 23)");
}

// A long name at MTU 23 is cut to MTU - 1 by Read and by Read By Type.
static void test_long_name(void) {
    fresh();
    static const char longname[] = "A very long DSPi unit name here";   // 31 bytes
    BtGattWrite wr;
    uint8_t q[3] = { 0x0A, 0x03, 0x00 };
    uint16_t n = bt_gatt_att(&g_c, q, 3, longname, 31, g_r, 56, &wr);
    CHECK(n == 23 && memcmp(g_r + 1, longname, 22) == 0, "Read at MTU 23: 22 bytes");
    uint8_t b[5] = { 0x0C, 0x03, 0x00, 22, 0 };
    n = bt_gatt_att(&g_c, b, 5, longname, 31, g_r, 56, &wr);
    CHECK(n == 10 && memcmp(g_r + 1, longname + 22, 9) == 0, "Read Blob at 22: the last 9");
    uint8_t t[7] = { 0x08, 0x01, 0x00, 0x05, 0x00, 0x00, 0x2A };
    n = bt_gatt_att(&g_c, t, 7, longname, 31, g_r, 56, &wr);
    CHECK(n == 23 && g_r[1] == 21, "Read By Type at MTU 23: the entry cut to fit");
    g_c.mtu = BT_ATT_MTU_SERVER;
    n = bt_gatt_att(&g_c, q, 3, longname, 31, g_r, 56, &wr);
    CHECK(n == 32, "MTU 247: the whole name");
}

static void test_fuzz(long rounds) {
    srand(7);
    uint8_t q[64];
    long hits = 0;
    for (long i = 0; i < rounds; i++) {
        uint16_t n = (uint16_t)(rand() % 30);
        for (uint16_t k = 0; k < n; k++) q[k] = (uint8_t)rand();
        if (n && (rand() & 1)) q[0] = (uint8_t)((rand() % 0x1F) & ~1u);   // mostly requests
        if (n > 2 && (rand() & 1)) q[2] = 0;
        g_c.mtu = (uint16_t)(rand() & 1 ? BT_ATT_MTU_MIN : BT_ATT_MTU_SERVER);
        uint16_t cap = (uint16_t)(rand() & 1 ? 56 : 19);
        memset(g_r, 0xEE, sizeof g_r);
        // A PDU that does not read the name gets none: any use of it would fault.
        bool rn = bt_gatt_att_reads_name(q, n);
        uint16_t r = bt_gatt_att(&g_c, q, n, rn ? NAME : NULL, rn ? NL : 0xFFu, g_r, cap, &g_wr);
        if (r > cap || r > g_c.mtu || g_r[cap] != 0xEE) {
            CHECK(0, "fuzz: response past its cap (op %02x, n %u)", q[0], n);
            break;
        }
        hits += g_wr.hit;
    }
    CHECK(hits > 0, "fuzz reached the command value");
}

int main(int argc, char **argv) {
    test_ios_discovery();
    test_android_discovery();
    test_writes();
    test_errors();
    test_long_name();
    test_fuzz(argc > 1 ? atol(argv[1]) : 200000);
    return test_summary("bt_gatt_test");
}
