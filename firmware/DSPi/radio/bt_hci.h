/*
 * bt_hci.h: HCI command and event layer for the CYW43439 Bluetooth controller (SDK-free).
 * Builds the init commands and parses their events; knows nothing of the bus or of time.
 * Protocol: research_bluetooth.md 1.1 to 1.3. Design: current_architecture.md, Wireless.
 */
#ifndef BT_HCI_H
#define BT_HCI_H

#include <stdbool.h>
#include <stdint.h>

// HCI packet types, also byte 3 of a shared-bus ring record header.
#define BT_PKT_CMD   1u
#define BT_PKT_ACL   2u
#define BT_PKT_SCO   3u
#define BT_PKT_EVT   4u

#define BT_CMD_MAX   16u    // largest command this layer builds (3 header + params)

#define HCI_EVT_CMD_COMPLETE  0x0Eu
#define HCI_EVT_CMD_STATUS    0x0Fu
#define HCI_EVT_HW_ERROR      0x10u

typedef enum {
    BT_HCI_IDLE = 0,
    BT_HCI_INIT,           // init script running
    BT_HCI_READY,          // script done
    BT_HCI_FAILED,
} BtHciState;

// Why the script stopped. Values reach hosts (RADIO.BT_STATUS detail): append only.
typedef enum {
    BT_HCI_E_NONE = 0,
    BT_HCI_E_STATUS,       // Command Complete or Status with a nonzero HCI status
    BT_HCI_E_BDADDR,       // Read_BD_ADDR did not return the address just written
    BT_HCI_E_HW_ERROR,     // Hardware Error event during the script
    BT_HCI_E_SHORT,        // Command Complete too short for its return parameters
} BtHciError;

// Controller facts from the init script. Multi-byte fields as the host reads them.
typedef struct {
    uint8_t  hci_ver, lmp_ver;
    uint16_t hci_rev, manufacturer, lmp_subver;
    uint8_t  bd_addr[6];       // as Read_BD_ADDR returns it: least significant byte first
    uint8_t  features[8];      // LMP features page 0
    uint8_t  le_features[8];
    uint16_t acl_len, acl_num, sco_num, le_len;
    uint8_t  sco_len, le_num;
} BtInfo;

typedef struct {
    uint8_t  state;            // BtHciState
    uint8_t  step;             // next init script entry
    uint8_t  error;            // BtHciError
    uint8_t  hci_status;       // HCI status behind BT_HCI_E_STATUS
    bool     waiting;          // a command is out, its Complete or Status not yet seen
    uint8_t  credits;          // Num_HCI_Command_Packets last granted
    uint8_t  hw_error_code;
    uint16_t opcode;           // opcode of the command out (or that failed)
    uint16_t hw_errors;        // Hardware Error events since start
    uint8_t  bd_want[6];       // address written with 0xFC01, least significant byte first
    uint32_t events, cmds;     // events received, commands sent
    BtInfo   info;
} BtHci;

// Starts the init script. mac is the Wi-Fi MAC as read (most significant byte first);
// the controller gets it plus one in the last byte (research_bluetooth.md 1.3).
void bt_hci_start(BtHci *h, const uint8_t mac[6]);
// Builds the next command (opcode, length, parameters) into buf, at least BT_CMD_MAX bytes.
// Returns its length, or 0 when nothing is due.
uint16_t bt_hci_next(BtHci *h, uint8_t *buf);
// The command returned by bt_hci_next() is on the wire.
void bt_hci_sent(BtHci *h);
// One event packet (code, length, parameters).
void bt_hci_event(BtHci *h, const uint8_t *p, uint16_t len);

#endif // BT_HCI_H
