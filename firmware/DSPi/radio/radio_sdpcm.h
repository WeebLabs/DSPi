/*
 * radio_sdpcm.h: SDPCM, CDC and BDC framing, credits and event parsing (SDK-free).
 * Protocol: Documentation/Features/wifi_bluetooth/research_bus.md section 5.
 * Every SDPCM, CDC and BDC field is little endian; event fields are big endian.
 */
#ifndef RADIO_SDPCM_H
#define RADIO_SDPCM_H

#include <stdbool.h>
#include <stdint.h>

#define SDPCM_HDR_LEN      12u
#define CDC_HDR_LEN        16u
#define BDC_HDR_LEN        4u
#define SDPCM_CTL_HDR_LEN  (SDPCM_HDR_LEN + CDC_HDR_LEN)    // 28
#define SDPCM_PEEK_LEN     32u    // header bytes read before a frame's destination is chosen
#define SDPCM_DATA_HDR_LEN (SDPCM_HDR_LEN + 2u + BDC_HDR_LEN)   // 18: Ethernet offset in a TX data frame

// Credits data frames leave for ioctls. Under an inbound flood the radio stops granting
// credit, so this reserve is all the control traffic that can still go out.
#define SDPCM_CTL_RESERVE  4u

#define SDPCM_CHAN_CONTROL 0u
#define SDPCM_CHAN_EVENT   1u
#define SDPCM_CHAN_DATA    2u

// Ioctl numbers used through Phase 0 (research_wifi.md 1.2).
#define WLC_UP             2u
#define WLC_SET_ANTDIV     64u
#define WLC_SET_PM         86u
#define WLC_SET_GMODE      110u
#define WLC_SET_BAND       142u
#define WLC_GET_VAR        262u
#define WLC_SET_VAR        263u

typedef struct {
    uint8_t tx_seq;        // sequence number of the next frame sent
    uint8_t credit;        // highest sequence the radio accepts
    uint8_t flow;          // nonzero: the radio asked the host to stop sending data
    uint8_t rx_seq;        // last received sequence
    uint8_t iface;         // of data frames sent: 0 the station, 1 our own network
    uint16_t ioctl_id;     // request id of the last ioctl built
    uint32_t credit_rejects;   // credit updates outside the sane window
} Sdpcm;

typedef struct {
    uint16_t len;          // frame length from the header
    uint8_t  chan;         // SDPCM_CHAN_*
    uint8_t  hdr_len;      // offset of the payload header (CDC or BDC)
    uint8_t  seq;
    bool     credit_only;  // exactly 12 bytes: a credit update and nothing else
} SdpcmRx;

typedef struct {
    uint32_t cmd;
    uint32_t len;          // payload length
    uint16_t flags;        // bit 1 SET, bits 15:12 interface
    uint16_t id;
    int32_t  status;       // nonzero in a response means error
} CdcHdr;

typedef struct {
    uint32_t type;         // event number (research_bus.md 5.4)
    uint32_t status;
    uint32_t reason;
    uint32_t auth;
    uint32_t datalen;
    uint16_t flags;
    uint8_t  addr[6];
    uint8_t  ifidx;
    uint8_t  bsscfg;
    uint16_t data_len;     // event data bytes present (may be fewer than datalen in a cut frame)
    const uint8_t *data;   // event data in radio_pkt: valid only inside the event callback
} RadioEvent;

void sdpcm_init(Sdpcm *s);                    // credit 1, sequence 0 (research_bus.md 5.1)
// Control may use every credit; data only those above SDPCM_CTL_RESERVE, and not under flow control.
bool sdpcm_can_send(const Sdpcm *s, bool data);
// Writes the 28-byte SDPCM + CDC header of an ioctl whose payload is payload_len bytes.
// Consumes a sequence number and a request id. Returns the frame length (unpadded).
uint16_t sdpcm_build_ioctl(Sdpcm *s, uint8_t hdr[SDPCM_CTL_HDR_LEN], uint32_t cmd,
                           bool set, uint8_t iface, uint16_t payload_len);
// Writes the 18-byte SDPCM, pad and BDC header of a station data frame carrying eth_len
// Ethernet bytes. Consumes a sequence number. Returns the frame length (unpadded).
uint16_t sdpcm_build_data(Sdpcm *s, uint8_t hdr[SDPCM_DATA_HDR_LEN], uint16_t eth_len);
// Parses an SDPCM header from at least SDPCM_HDR_LEN bytes and applies its credit and
// flow control. Returns RADIO_OK or RADIO_ERR_FRAME (length check or a short frame).
int  sdpcm_parse(Sdpcm *s, const uint8_t *buf, uint16_t avail, SdpcmRx *rx);
int  cdc_parse(const uint8_t *buf, uint16_t avail, CdcHdr *cdc);
// BDC header: offset of the payload after it, RADIO_ERR_FRAME when it runs past avail.
int  bdc_payload_offset(const uint8_t *bdc, uint16_t avail);
// Event frame starting at the Ethernet header (after BDC). Checks ethertype and OUI.
int  radio_event_parse(const uint8_t *eth, uint16_t avail, RadioEvent *ev);

#endif // RADIO_SDPCM_H
