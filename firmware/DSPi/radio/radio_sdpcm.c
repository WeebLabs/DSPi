/*
 * radio_sdpcm.c: SDPCM, CDC and BDC framing, credits and event parsing (SDK-free).
 * Protocol: Documentation/Features/wifi_bluetooth/research_bus.md section 5.
 */
#include "radio_sdpcm.h"
#include "radio_bus.h"

#include <string.h>

#define CREDIT_MAX_STEP 0x40u   // a credit further ahead of tx_seq than this is corrupt
#define CREDIT_WINDOW   0x80u
#define EVENT_MIN_LEN   72u
#define ETHERTYPE_BRCM  0x886Cu

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

void sdpcm_init(Sdpcm *s) {
    memset(s, 0, sizeof *s);
    s->credit = 1;
}

bool sdpcm_can_send(const Sdpcm *s, bool data) {
    uint8_t room = (uint8_t)(s->credit - s->tx_seq);
    if (room == 0 || room >= CREDIT_WINDOW) return false;
    return !data || (s->flow == 0 && room > SDPCM_CTL_RESERVE);
}

uint16_t sdpcm_build_ioctl(Sdpcm *s, uint8_t hdr[SDPCM_CTL_HDR_LEN], uint32_t cmd,
                           bool set, uint8_t iface, uint16_t payload_len) {
    uint16_t len = (uint16_t)(SDPCM_CTL_HDR_LEN + payload_len);
    memset(hdr, 0, SDPCM_CTL_HDR_LEN);
    wr16(hdr + 0, len);
    wr16(hdr + 2, (uint16_t)~len);
    hdr[4] = s->tx_seq++;
    hdr[5] = SDPCM_CHAN_CONTROL;
    hdr[7] = SDPCM_HDR_LEN;
    uint8_t *cdc = hdr + SDPCM_HDR_LEN;
    s->ioctl_id++;
    wr32(cdc + 0, cmd);
    wr32(cdc + 4, payload_len);
    wr16(cdc + 8, (uint16_t)((set ? 0x0002u : 0u) | ((uint16_t)(iface & 0xFu) << 12)));
    wr16(cdc + 10, s->ioctl_id);
    return len;
}

uint16_t sdpcm_build_data(Sdpcm *s, uint8_t hdr[SDPCM_DATA_HDR_LEN], uint16_t eth_len) {
    uint16_t len = (uint16_t)(SDPCM_DATA_HDR_LEN + eth_len);
    memset(hdr, 0, SDPCM_DATA_HDR_LEN);
    wr16(hdr + 0, len);
    wr16(hdr + 2, (uint16_t)~len);
    hdr[4] = s->tx_seq++;
    hdr[5] = SDPCM_CHAN_DATA;
    hdr[7] = SDPCM_HDR_LEN + 2u;
    hdr[SDPCM_HDR_LEN + 2u] = 0x20;   // BDC version 2, priority 0, offset 0
    hdr[SDPCM_HDR_LEN + 4u] = s->iface;
    return len;
}

int sdpcm_parse(Sdpcm *s, const uint8_t *buf, uint16_t avail, SdpcmRx *rx) {
    if (avail < SDPCM_HDR_LEN) return RADIO_ERR_FRAME;
    uint16_t len = rd16(buf);
    if ((uint16_t)(len ^ rd16(buf + 2)) != 0xFFFFu || len < SDPCM_HDR_LEN) return RADIO_ERR_FRAME;
    uint8_t hdr_len = buf[7];
    bool credit_only = (len == SDPCM_HDR_LEN);
    if (!credit_only && (hdr_len < SDPCM_HDR_LEN || hdr_len > len)) return RADIO_ERR_FRAME;
    rx->len = len;
    rx->seq = buf[4];
    rx->chan = buf[5] & 0x0Fu;
    rx->hdr_len = hdr_len;
    rx->credit_only = credit_only;
    if (rx->chan < 3) {
        uint8_t credit = buf[9];
        if ((uint8_t)(credit - s->tx_seq) <= CREDIT_MAX_STEP) s->credit = credit;
        else s->credit_rejects++;
        s->flow = buf[8];
    }
    s->rx_seq = rx->seq;
    return RADIO_OK;
}

int cdc_parse(const uint8_t *buf, uint16_t avail, CdcHdr *cdc) {
    if (avail < CDC_HDR_LEN) return RADIO_ERR_FRAME;
    cdc->cmd = rd32(buf);
    cdc->len = rd32(buf + 4) & 0xFFFFu;
    cdc->flags = rd16(buf + 8);
    cdc->id = rd16(buf + 10);
    cdc->status = (int32_t)rd32(buf + 12);
    return RADIO_OK;
}

int bdc_payload_offset(const uint8_t *bdc, uint16_t avail) {
    if (avail < BDC_HDR_LEN) return RADIO_ERR_FRAME;
    int off = (int)BDC_HDR_LEN + 4 * (int)bdc[3];
    return off > (int)avail ? RADIO_ERR_FRAME : off;
}

int radio_event_parse(const uint8_t *eth, uint16_t avail, RadioEvent *ev) {
    if (avail < EVENT_MIN_LEN) return RADIO_ERR_FRAME;
    if (be16(eth + 12) != ETHERTYPE_BRCM) return RADIO_ERR_FRAME;
    if (eth[19] != 0x00 || eth[20] != 0x10 || eth[21] != 0x18) return RADIO_ERR_FRAME;
    ev->flags = be16(eth + 26);
    ev->type = be32(eth + 28);
    ev->status = be32(eth + 32);
    ev->reason = be32(eth + 36);
    ev->auth = be32(eth + 40);
    ev->datalen = be32(eth + 44);
    memcpy(ev->addr, eth + 48, 6);
    ev->ifidx = eth[70];
    ev->bsscfg = eth[71];
    uint32_t have = (uint32_t)avail - EVENT_MIN_LEN;
    ev->data = eth + EVENT_MIN_LEN;
    ev->data_len = (uint16_t)(ev->datalen < have ? ev->datalen : have);
    return RADIO_OK;
}
