/*
 * bt_hci.c: HCI init script and event parsing (SDK-free).
 * Protocol: research_bluetooth.md 1.1 to 1.3. Opcodes: Core Vol 4 Part E 7.x.
 */
#include "bt_hci.h"

#include <string.h>

#define OP_RESET          0x0C03u
#define OP_READ_VERSION   0x1001u
#define OP_WRITE_BDADDR   0xFC01u    // CYW43439 vendor command, 6 bytes LSB first
#define OP_READ_BDADDR    0x1009u
#define OP_READ_FEATURES  0x1003u
#define OP_READ_BUFFER    0x1005u
#define OP_LE_BUFFER      0x2002u
#define OP_LE_FEATURES    0x2003u
#define OP_SCAN_ENABLE    0x0C1Au

// Trimmed from research_bluetooth.md 1.2 to what Phase 1 needs; scan stays off.
typedef struct { uint16_t opcode; uint8_t plen; uint8_t ret; } HciStep;
static const HciStep k_init[] = {
    { OP_RESET,         0, 0 },
    { OP_READ_VERSION,  0, 8 },
    { OP_WRITE_BDADDR,  6, 0 },
    { OP_READ_BDADDR,   0, 6 },
    { OP_READ_FEATURES, 0, 8 },
    { OP_READ_BUFFER,   0, 7 },
    { OP_LE_BUFFER,     0, 3 },
    { OP_LE_FEATURES,   0, 8 },
    { OP_SCAN_ENABLE,   1, 0 },
};
#define INIT_STEPS ((uint8_t)(sizeof k_init / sizeof k_init[0]))

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

void bt_hci_start(BtHci *h, const uint8_t mac[6]) {
    uint16_t hw = h->hw_errors;
    memset(h, 0, sizeof *h);
    h->hw_errors = hw;
    for (int i = 0; i < 6; i++) h->bd_want[i] = mac[5 - i];
    h->bd_want[0] = (uint8_t)(h->bd_want[0] + 1u);
    h->credits = 1;
    h->state = BT_HCI_INIT;
}

uint16_t bt_hci_next(BtHci *h, uint8_t *buf) {
    if (h->state != BT_HCI_INIT || h->waiting || h->credits == 0 || h->step >= INIT_STEPS) return 0;
    const HciStep *s = &k_init[h->step];
    buf[0] = (uint8_t)s->opcode;
    buf[1] = (uint8_t)(s->opcode >> 8);
    buf[2] = s->plen;
    if (s->opcode == OP_WRITE_BDADDR) memcpy(buf + 3, h->bd_want, 6);
    else if (s->plen) memset(buf + 3, 0, s->plen);
    h->opcode = s->opcode;
    return (uint16_t)(3u + s->plen);
}

void bt_hci_sent(BtHci *h) {
    h->waiting = true;
    h->credits = 0;
    h->cmds++;
}

static void fail(BtHci *h, uint8_t err) {
    h->state = BT_HCI_FAILED;
    h->error = err;
    h->waiting = false;
}

// Return parameters r (after the status byte), n bytes of them.
static void complete(BtHci *h, const HciStep *s, const uint8_t *r, uint16_t n) {
    BtInfo *in = &h->info;
    if (n < s->ret) {
        fail(h, BT_HCI_E_SHORT);
        return;
    }
    switch (s->opcode) {
    case OP_READ_VERSION:
        in->hci_ver = r[0];
        in->hci_rev = rd16(r + 1);
        in->lmp_ver = r[3];
        in->manufacturer = rd16(r + 4);
        in->lmp_subver = rd16(r + 6);
        break;
    case OP_READ_BDADDR:
        memcpy(in->bd_addr, r, 6);
        if (memcmp(r, h->bd_want, 6) != 0) {
            fail(h, BT_HCI_E_BDADDR);
            return;
        }
        break;
    case OP_READ_FEATURES: memcpy(in->features, r, 8); break;
    case OP_LE_FEATURES:   memcpy(in->le_features, r, 8); break;
    case OP_READ_BUFFER:
        in->acl_len = rd16(r);
        in->sco_len = r[2];
        in->acl_num = rd16(r + 3);
        in->sco_num = rd16(r + 5);
        break;
    case OP_LE_BUFFER:
        in->le_len = rd16(r);
        in->le_num = r[2];
        break;
    default:
        break;
    }
    h->waiting = false;
    if (++h->step >= INIT_STEPS) h->state = BT_HCI_READY;
}

void bt_hci_event(BtHci *h, const uint8_t *p, uint16_t len) {
    h->events++;
    if (len < 2 || (uint16_t)(p[1] + 2u) > len) return;
    uint8_t code = p[0], plen = p[1];
    const uint8_t *q = p + 2;
    if (code == HCI_EVT_HW_ERROR) {
        h->hw_errors++;
        h->hw_error_code = plen ? q[0] : 0;
        if (h->state == BT_HCI_INIT) fail(h, BT_HCI_E_HW_ERROR);
        return;
    }
    uint16_t op;
    uint8_t status;
    if (code == HCI_EVT_CMD_COMPLETE && plen >= 3) {
        h->credits = q[0];
        op = rd16(q + 1);
        status = plen >= 4 ? q[3] : 0;   // plen 3: a bare credit grant
    } else if (code == HCI_EVT_CMD_STATUS && plen >= 4) {
        status = q[0];
        h->credits = q[1];
        op = rd16(q + 2);
    } else {
        return;
    }
    // Opcode 0 only grants credits (a controller may send one after reset).
    if (h->state != BT_HCI_INIT || !h->waiting || op != h->opcode) return;
    if (status != 0) {
        h->hci_status = status;
        fail(h, BT_HCI_E_STATUS);
        return;
    }
    const HciStep *s = &k_init[h->step];
    if (code == HCI_EVT_CMD_STATUS || plen < 4) {
        fail(h, BT_HCI_E_SHORT);   // every script command answers with Command Complete
        return;
    }
    complete(h, s, q + 4, (uint16_t)(plen - 4u));
}
