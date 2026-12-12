/*
 * bt_gatt.h: the fixed GATT database and ATT server of the BLE control transport (SDK-free).
 * Handles, UUIDs and the fragment header: current_architecture.md "BLE control transport (Phase 8)".
 */
#ifndef BT_GATT_H
#define BT_GATT_H

#include <stdbool.h>
#include <stdint.h>

#define BT_ATT_MTU_MIN      23u
#define BT_ATT_MTU_SERVER   247u     // fills one 251-byte LE data PDU with its L2CAP header

// Fixed handles: a database that never changes needs no Service Changed indication.
enum {
    BT_GATT_H_GAP = 0x0001, BT_GATT_H_NAME = 0x0003, BT_GATT_H_APPEAR = 0x0005,
    BT_GATT_H_GATT = 0x0006, BT_GATT_H_SC = 0x0008, BT_GATT_H_SC_CCCD = 0x0009,
    BT_GATT_H_SVC = 0x000A, BT_GATT_H_CMD = 0x000C, BT_GATT_H_RPL = 0x000E, BT_GATT_H_RPL_CCCD = 0x000F,
    BT_GATT_H_LAST = 0x000F
};
#define BT_GATT_CCCD_NOTIFY 0x01u    // BtGattConn.cccd: replies may be notified
#define BT_GATT_CCCD_SC     0x02u    // Service Changed indications enabled (stored only)

// Little-endian, as ATT and advertising data carry them. Text forms are in the architecture doc.
extern const uint8_t bt_gatt_uuid_svc[16], bt_gatt_uuid_cmd[16], bt_gatt_uuid_rpl[16];

// Message fragment header, the first byte of every command write and reply notification.
#define BT_FRAG_FIRST       0x80u
#define BT_FRAG_LAST        0x40u
#define BT_FRAG_INDEX       0x3Fu    // counts 0, 1, 2 ... within a message, modulo 64

typedef struct {
    uint16_t mtu;            // ATT_MTU in use: 23 until an Exchange MTU
    uint8_t  cccd;           // BT_GATT_CCCD_*
} BtGattConn;

// A write to the command value: the caller collects it (it may continue in later ACL fragments).
typedef struct {
    bool     hit;
    bool     req;            // Write Request: a Write Response is owed once the whole value is in
    uint16_t off;            // value start in the PDU
} BtGattWrite;

// One ATT PDU (q, n bytes; only its first fragment when it spans several). Returns the response
// length built in rsp (at most cap), 0 for none. name: the GAP device name, nl bytes.
uint16_t bt_gatt_att(BtGattConn *c, const uint8_t *q, uint16_t n, const char *name, uint8_t nl,
                     uint8_t *rsp, uint16_t cap, BtGattWrite *wr);
// False when bt_gatt_att() cannot touch name for this PDU, so the caller may skip fetching it.
bool bt_gatt_att_reads_name(const uint8_t *q, uint16_t n);

#endif // BT_GATT_H
