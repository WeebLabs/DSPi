/*
 * bt_hci_test.c: HCI init script and event parsing, fed the events a Pico W sent
 * (MAC 2c:cf:67:9f:a7:e8). No bus.
 */
#include <stdio.h>
#include <string.h>

#include "bt_hci.h"
#include "test_util.h"

static const uint8_t k_mac[6] = { 0x2c, 0xcf, 0x67, 0x9f, 0xa7, 0xe8 };

typedef struct {
    uint8_t cmd[12], ncmd;
    uint8_t evt[16], nevt;
} Exchange;

// Captured on hardware, in script order.
static const Exchange k_script[9] = {
    { { 0x03, 0x0c, 0x00 }, 3, { 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00 }, 6 },
    { { 0x01, 0x10, 0x00 }, 3, { 0x0e, 0x0c, 0x01, 0x01, 0x10, 0x00, 0x0b, 0x00, 0x00, 0x0b, 0x31, 0x01, 0x10, 0x23 }, 14 },
    { { 0x01, 0xfc, 0x06, 0xe9, 0xa7, 0x9f, 0x67, 0xcf, 0x2c }, 9, { 0x0e, 0x04, 0x01, 0x01, 0xfc, 0x00 }, 6 },
    { { 0x09, 0x10, 0x00 }, 3, { 0x0e, 0x0a, 0x01, 0x09, 0x10, 0x00, 0xe9, 0xa7, 0x9f, 0x67, 0xcf, 0x2c }, 12 },
    { { 0x03, 0x10, 0x00 }, 3, { 0x0e, 0x0c, 0x01, 0x03, 0x10, 0x00, 0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87 }, 14 },
    { { 0x05, 0x10, 0x00 }, 3, { 0x0e, 0x0b, 0x01, 0x05, 0x10, 0x00, 0xfd, 0x03, 0x40, 0x08, 0x00, 0x0a, 0x00 }, 13 },
    { { 0x02, 0x20, 0x00 }, 3, { 0x0e, 0x07, 0x01, 0x02, 0x20, 0x00, 0xfb, 0x00, 0x08 }, 9 },
    { { 0x03, 0x20, 0x00 }, 3, { 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00, 0xff, 0x40, 0x01, 0x0c, 0x00, 0x00, 0x00, 0x00 }, 14 },
    { { 0x1a, 0x0c, 0x01, 0x00 }, 4, { 0x0e, 0x04, 0x01, 0x1a, 0x0c, 0x00 }, 6 },
};

// Sends the next command and checks it against the capture. Returns false on a mismatch.
static bool send_step(BtHci *h, int i) {
    uint8_t buf[BT_CMD_MAX];
    uint16_t n = bt_hci_next(h, buf);
    bool ok = n == k_script[i].ncmd && memcmp(buf, k_script[i].cmd, n) == 0;
    CHECK(ok, "command %d bytes match the capture (length %u)", i, n);
    if (n) bt_hci_sent(h);
    uint8_t again[BT_CMD_MAX];
    CHECK(bt_hci_next(h, again) == 0, "command %d: nothing more while waiting", i);
    return ok;
}

static void run_to(BtHci *h, int last) {
    for (int i = 0; i < last; i++) {
        send_step(h, i);
        bt_hci_event(h, k_script[i].evt, k_script[i].nevt);
    }
}

static void test_script(void) {
    BtHci h;
    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    CHECK(h.state == BT_HCI_INIT && h.credits == 1, "script starts with one credit");
    static const uint8_t want[6] = { 0xe9, 0xa7, 0x9f, 0x67, 0xcf, 0x2c };
    CHECK(memcmp(h.bd_want, want, 6) == 0, "address wanted: MAC plus one, least significant byte first");
    run_to(&h, 9);
    BtInfo *in = &h.info;
    CHECK(h.state == BT_HCI_READY && h.error == BT_HCI_E_NONE, "script complete (state %u error %u)", h.state,
          h.error);
    CHECK(h.cmds == 9 && h.events == 9, "9 commands, 9 events (%u, %u)", h.cmds, h.events);
    CHECK(in->hci_ver == 11 && in->hci_rev == 0 && in->lmp_ver == 11, "HCI 11 rev 0, LMP 11");
    CHECK(in->manufacturer == 305 && in->lmp_subver == 0x2310, "manufacturer %u subversion 0x%04X",
          in->manufacturer, in->lmp_subver);
    static const uint8_t feat[8] = { 0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87 };
    static const uint8_t lefeat[8] = { 0xff, 0x40, 0x01, 0x0c, 0x00, 0x00, 0x00, 0x00 };
    CHECK(memcmp(in->features, feat, 8) == 0, "LMP features");
    CHECK(memcmp(in->le_features, lefeat, 8) == 0, "LE features");
    CHECK(in->acl_len == 1021 && in->acl_num == 8, "ACL 8 x %u", in->acl_len);
    CHECK(in->sco_len == 64 && in->sco_num == 10, "SCO %u x %u", in->sco_num, in->sco_len);
    CHECK(in->le_len == 251 && in->le_num == 8, "LE %u x %u", in->le_num, in->le_len);
    CHECK(memcmp(in->bd_addr, want, 6) == 0, "BD_ADDR read back");
    uint8_t buf[BT_CMD_MAX];
    CHECK(bt_hci_next(&h, buf) == 0, "nothing due once READY");
}

static void test_status_error(void) {
    BtHci h;
    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    run_to(&h, 5);
    send_step(&h, 5);
    uint8_t ev[13];
    memcpy(ev, k_script[5].evt, 13);
    ev[5] = 0x0C;
    bt_hci_event(&h, ev, 13);
    CHECK(h.state == BT_HCI_FAILED && h.error == BT_HCI_E_STATUS && h.hci_status == 0x0C && h.opcode == 0x1005,
          "nonzero status fails the script on its opcode");
    CHECK(h.step == 5 && !h.waiting, "stopped at the failing step");
}

static void test_bdaddr_mismatch(void) {
    BtHci h;
    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    run_to(&h, 3);
    send_step(&h, 3);
    static const uint8_t otp[12] = { 0x0e, 0x0a, 0x01, 0x09, 0x10, 0x00, 0xac, 0x1f, 0x12, 0xa2, 0x43, 0x43 };
    bt_hci_event(&h, otp, 12);
    CHECK(h.state == BT_HCI_FAILED && h.error == BT_HCI_E_BDADDR, "OTP default address fails the check");
    CHECK(h.info.bd_addr[0] == 0xac && h.info.bd_addr[5] == 0x43, "address read is kept for diagnosis");
}

static void test_hw_error(void) {
    BtHci h;
    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    run_to(&h, 2);
    send_step(&h, 2);
    static const uint8_t hw[3] = { 0x10, 0x01, 0x42 };
    bt_hci_event(&h, hw, 3);
    CHECK(h.state == BT_HCI_FAILED && h.error == BT_HCI_E_HW_ERROR && h.hw_error_code == 0x42 && h.hw_errors == 1,
          "Hardware Error fails the script");
    // A later start keeps the Hardware Error count; one after READY is counted only.
    bt_hci_start(&h, k_mac);
    CHECK(h.hw_errors == 1 && h.state == BT_HCI_INIT, "restart keeps the count");
    run_to(&h, 9);
    bt_hci_event(&h, hw, 3);
    CHECK(h.state == BT_HCI_READY && h.hw_errors == 2, "Hardware Error after READY counted, state kept");
}

static void test_cmd_status(void) {
    BtHci h;
    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    run_to(&h, 1);
    send_step(&h, 1);
    static const uint8_t cs[6] = { 0x0f, 0x04, 0x00, 0x01, 0x01, 0x10 };
    bt_hci_event(&h, cs, 6);
    CHECK(h.state == BT_HCI_FAILED && h.error == BT_HCI_E_SHORT, "Command Status for a script command fails");

    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    run_to(&h, 1);
    send_step(&h, 1);
    static const uint8_t cs_err[6] = { 0x0f, 0x04, 0x12, 0x01, 0x01, 0x10 };
    bt_hci_event(&h, cs_err, 6);
    CHECK(h.state == BT_HCI_FAILED && h.error == BT_HCI_E_STATUS && h.hci_status == 0x12,
          "Command Status with an error reports the status");
}

static void test_short(void) {
    BtHci h;
    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    run_to(&h, 1);
    send_step(&h, 1);
    static const uint8_t sh[10] = { 0x0e, 0x08, 0x01, 0x01, 0x10, 0x00, 0x0b, 0x00, 0x00, 0x0b };
    bt_hci_event(&h, sh, 10);
    CHECK(h.state == BT_HCI_FAILED && h.error == BT_HCI_E_SHORT, "short Read_Local_Version fails");

    // Truncated packets (length byte beyond the data) are ignored outright.
    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    send_step(&h, 0);
    bt_hci_event(&h, k_script[0].evt, 5);
    bt_hci_event(&h, k_script[0].evt, 1);
    CHECK(h.state == BT_HCI_INIT && h.waiting && h.step == 0, "truncated events ignored");
}

static void test_ignored(void) {
    BtHci h;
    memset(&h, 0, sizeof h);
    bt_hci_start(&h, k_mac);
    send_step(&h, 0);
    static const uint8_t other[6] = { 0x0e, 0x04, 0x01, 0x01, 0x10, 0x00 };   // not the opcode out
    static const uint8_t grant[5] = { 0x0e, 0x03, 0x01, 0x00, 0x00 };          // bare credit grant
    static const uint8_t unrelated[4] = { 0x13, 0x02, 0x00, 0x00 };            // other event code
    bt_hci_event(&h, other, 6);
    bt_hci_event(&h, grant, 5);
    bt_hci_event(&h, unrelated, 4);
    CHECK(h.state == BT_HCI_INIT && h.waiting && h.step == 0 && h.opcode == 0x0C03,
          "unrelated opcode, credit grant and other events ignored");
    CHECK(h.credits == 1 && h.events == 3, "credit grant applied, events counted");
    bt_hci_event(&h, k_script[0].evt, k_script[0].nevt);
    CHECK(h.step == 1 && !h.waiting, "the real answer still completes the step");

    // No credit: nothing is built even with a step due.
    static const uint8_t zero[5] = { 0x0e, 0x03, 0x00, 0x00, 0x00 };
    bt_hci_event(&h, zero, 5);
    uint8_t buf[BT_CMD_MAX];
    CHECK(bt_hci_next(&h, buf) == 0, "no command without a credit");
    bt_hci_event(&h, grant, 5);
    CHECK(bt_hci_next(&h, buf) == 3, "credit back, command built");
}

static void test_mac_wrap(void) {
    BtHci h;
    memset(&h, 0, sizeof h);
    static const uint8_t mac[6] = { 0x2c, 0xcf, 0x67, 0x9f, 0xa7, 0xff };
    bt_hci_start(&h, mac);
    static const uint8_t want[6] = { 0x00, 0xa7, 0x9f, 0x67, 0xcf, 0x2c };
    CHECK(memcmp(h.bd_want, want, 6) == 0, "last byte 0xFF wraps to 0x00 with no carry");
    run_to(&h, 2);
    uint8_t buf[BT_CMD_MAX];
    CHECK(bt_hci_next(&h, buf) == 9 && buf[3] == 0x00 && buf[4] == 0xa7, "0xFC01 carries the wrapped address");
}

int main(void) {
    test_script();
    test_status_error();
    test_bdaddr_mismatch();
    test_hw_error();
    test_cmd_status();
    test_short();
    test_ignored();
    test_mac_wrap();
    return test_summary("bt_hci_test");
}
