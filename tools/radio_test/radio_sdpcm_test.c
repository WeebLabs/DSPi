/*
 * radio_sdpcm_test.c: SDPCM, CDC, BDC and event framing against research_bus.md 5.
 */
#include <stdio.h>
#include <string.h>

#include "radio_bus.h"
#include "radio_sdpcm.h"
#include "test_util.h"

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

// A 12-byte SDPCM header with the given credit and flow bytes.
static void mk_hdr(uint8_t *h, uint16_t len, uint8_t seq, uint8_t chan, uint8_t flow, uint8_t credit) {
    memset(h, 0, 12);
    put16(h, len);
    put16(h + 2, (uint16_t)~len);
    h[4] = seq;
    h[5] = chan;
    h[7] = 12;
    h[8] = flow;
    h[9] = credit;
}

static void test_build(void) {
    Sdpcm s;
    sdpcm_init(&s);
    CHECK(s.credit == 1 && s.tx_seq == 0, "init: credit 1, seq 0");
    CHECK(sdpcm_can_send(&s, false), "can send seq 0 under credit 1");
    uint8_t h[SDPCM_CTL_HDR_LEN];
    uint16_t len = sdpcm_build_ioctl(&s, h, WLC_SET_VAR, true, 1, 20);
    CHECK(len == 48, "frame length = 28 + payload");
    CHECK(h[0] == 48 && h[1] == 0 && h[2] == (uint8_t)~48 && h[3] == 0xFF, "length and complement");
    CHECK(h[4] == 0 && h[5] == SDPCM_CHAN_CONTROL && h[7] == 12, "seq 0, control channel, header 12");
    CHECK(h[12] == 263 % 256 && h[13] == 1 && h[14] == 0 && h[15] == 0, "CDC cmd little endian");
    CHECK(h[16] == 20 && h[17] == 0, "CDC length = payload");
    uint16_t flags = (uint16_t)(h[20] | (h[21] << 8));
    CHECK(flags == (0x0002 | (1u << 12)), "CDC flags SET + interface 1");
    CHECK(h[22] == 1 && h[23] == 0 && s.ioctl_id == 1, "request id 1");
    CHECK(h[24] == 0 && h[25] == 0 && h[26] == 0 && h[27] == 0, "status zero");
    CHECK(s.tx_seq == 1 && !sdpcm_can_send(&s, false), "seq consumed; credit 1 blocks seq 1");
    sdpcm_build_ioctl(&s, h, WLC_GET_VAR, false, 0, 4);
    uint16_t f2 = (uint16_t)(h[20] | (h[21] << 8));
    CHECK(f2 == 0 && h[22] == 2, "GET flags 0, id 2");

    CdcHdr c;
    CHECK(cdc_parse(h + 12, 16, &c) == RADIO_OK && c.cmd == WLC_GET_VAR && c.len == 4 && c.id == 2 &&
          c.status == 0, "cdc_parse round trip");
    CHECK(cdc_parse(h + 12, 15, &c) == RADIO_ERR_FRAME, "cdc_parse short");
}

static void test_parse_credit(void) {
    Sdpcm s;
    sdpcm_init(&s);
    uint8_t h[12];
    SdpcmRx rx;
    mk_hdr(h, 40, 7, SDPCM_CHAN_CONTROL, 0, 8);
    CHECK(sdpcm_parse(&s, h, 12, &rx) == RADIO_OK && rx.len == 40 && rx.seq == 7 && rx.hdr_len == 12 &&
          !rx.credit_only, "parse a control header");
    CHECK(s.credit == 8 && s.rx_seq == 7, "credit 8 accepted");
    h[2] ^= 1;
    CHECK(sdpcm_parse(&s, h, 12, &rx) == RADIO_ERR_FRAME, "bad complement rejected");
    mk_hdr(h, 11, 0, 0, 0, 8);
    CHECK(sdpcm_parse(&s, h, 12, &rx) == RADIO_ERR_FRAME, "length under 12 rejected");
    mk_hdr(h, 40, 0, 0, 0, 8);
    CHECK(sdpcm_parse(&s, h, 11, &rx) == RADIO_ERR_FRAME, "short buffer rejected");
    mk_hdr(h, 12, 1, 0, 0, 9);
    CHECK(sdpcm_parse(&s, h, 12, &rx) == RADIO_OK && rx.credit_only && s.credit == 9, "credit-only frame");
    mk_hdr(h, 40, 0, 0, 0, 0x41);
    uint32_t rej = s.credit_rejects;
    CHECK(sdpcm_parse(&s, h, 12, &rx) == RADIO_OK && s.credit == 9 && s.credit_rejects == rej + 1,
          "credit 0x41 ahead of seq rejected");
    mk_hdr(h, 40, 0, 0, 0, 0x40);
    CHECK(sdpcm_parse(&s, h, 12, &rx) == RADIO_OK && s.credit == 0x40, "credit 0x40 ahead accepted");
    mk_hdr(h, 40, 0, 0, 0, 0x30);
    CHECK(sdpcm_parse(&s, h, 12, &rx) == RADIO_OK && s.credit == 0x30, "lower credit inside the window accepted");

    // Wrap: sequence near 255, credit wrapping past 0.
    s.tx_seq = 250;
    s.credit = 251;
    mk_hdr(h, 40, 0, 0, 0, 4);
    CHECK(sdpcm_parse(&s, h, 12, &rx) == RADIO_OK && s.credit == 4, "credit 4 accepted at seq 250 (wrap)");
    uint8_t buf[SDPCM_CTL_HDR_LEN];
    int sent = 0;
    while (sdpcm_can_send(&s, false) && sent < 300) {
        sdpcm_build_ioctl(&s, buf, WLC_UP, true, 0, 0);
        sent++;
    }
    CHECK(sent == 10 && s.tx_seq == 4, "sent 250..255, 0..3 then stopped at credit");
    CHECK(buf[4] == 3, "last frame carried seq 3 after the wrap");

    // Window rule: credit - seq must stay below 0x80.
    s.tx_seq = 0;
    s.credit = 0x80;
    CHECK(!sdpcm_can_send(&s, false), "credit 0x80 ahead is outside the send window");
    s.credit = 0x7F;
    CHECK(sdpcm_can_send(&s, false), "credit 0x7F ahead is inside");
}

static void test_flow(void) {
    Sdpcm s;
    sdpcm_init(&s);
    uint8_t h[12];
    SdpcmRx rx;
    mk_hdr(h, 40, 0, SDPCM_CHAN_EVENT, 1, 5);
    sdpcm_parse(&s, h, 12, &rx);
    CHECK(s.flow == 1, "flow byte stored");
    CHECK(sdpcm_can_send(&s, false) && !sdpcm_can_send(&s, true), "flow stops data, not control");
    mk_hdr(h, 40, 0, SDPCM_CHAN_DATA, 0, 5);
    sdpcm_parse(&s, h, 12, &rx);
    CHECK(sdpcm_can_send(&s, true), "flow cleared resumes data");
    mk_hdr(h, 40, 0, 3, 1, 0x20);
    sdpcm_parse(&s, h, 12, &rx);
    CHECK(s.flow == 0 && s.credit == 5, "channel 3 carries no credit or flow");
}

static void test_ioctl_match(void) {
    // Two requests; a response is matched by the CDC id of the latest one.
    Sdpcm s;
    sdpcm_init(&s);
    uint8_t h[SDPCM_CTL_HDR_LEN];
    sdpcm_build_ioctl(&s, h, WLC_UP, true, 0, 0);
    uint8_t resp[16] = { 0 };
    resp[0] = 2;
    resp[10] = 1;
    CdcHdr c;
    cdc_parse(resp, 16, &c);
    CHECK(c.id == s.ioctl_id, "response id matches request");
    sdpcm_build_ioctl(&s, h, WLC_UP, true, 0, 0);
    CHECK(c.id != s.ioctl_id, "stale response id no longer matches");
    resp[12] = 0xE9; resp[13] = 0xFF; resp[14] = 0xFF; resp[15] = 0xFF;
    cdc_parse(resp, 16, &c);
    CHECK(c.status == -23, "negative CDC status");
}

static void test_event(void) {
    // Hand-built event frame body: BDC, Ethernet header, Broadcom event (research_bus.md 5.4).
    uint8_t f[4 + 4 + 72 + 8];
    memset(f, 0, sizeof f);
    f[0] = 0x20;
    f[3] = 1;                         // one word of BDC data before the payload
    uint8_t *e = f + 8;
    memset(e, 0xFF, 6);
    e[12] = 0x88; e[13] = 0x6C;
    e[14] = 0x80; e[15] = 0x01;
    e[19] = 0x00; e[20] = 0x10; e[21] = 0x18;
    e[26] = 0x00; e[27] = 0x01;       // flags 1
    e[28] = 0x00; e[29] = 0x00; e[30] = 0x00; e[31] = 0x10;   // type 16 LINK
    e[35] = 0x05;                     // status 5
    e[39] = 0x08;                     // reason 8
    e[43] = 0x03;                     // auth 3
    e[47] = 0x08;                     // datalen 8
    for (int i = 0; i < 6; i++) e[48 + i] = (uint8_t)(0xA0 + i);
    e[70] = 1;
    e[71] = 2;
    int off = bdc_payload_offset(f, sizeof f);
    CHECK(off == 8, "BDC data offset in words");
    CHECK(bdc_payload_offset(f, 7) == RADIO_ERR_FRAME, "BDC offset past avail rejected");
    RadioEvent ev;
    CHECK(radio_event_parse(f + off, (uint16_t)(sizeof f - (size_t)off), &ev) == RADIO_OK, "event parses");
    CHECK(ev.type == 16 && ev.status == 5 && ev.reason == 8 && ev.auth == 3 && ev.datalen == 8 &&
          ev.flags == 1 && ev.addr[0] == 0xA0 && ev.addr[5] == 0xA5 && ev.ifidx == 1 && ev.bsscfg == 2,
          "event fields big endian");
    e[13] = 0x6D;
    CHECK(radio_event_parse(e, 80, &ev) == RADIO_ERR_FRAME, "wrong ethertype rejected");
    e[13] = 0x6C;
    e[21] = 0x19;
    CHECK(radio_event_parse(e, 80, &ev) == RADIO_ERR_FRAME, "wrong OUI rejected");
    e[21] = 0x18;
    CHECK(radio_event_parse(e, 71, &ev) == RADIO_ERR_FRAME, "short event rejected");
}

// Data frame header: SDPCM 14 (two pad bytes), BDC version 2 for the station, Ethernet at 18.
static void test_build_data(void) {
    Sdpcm s;
    sdpcm_init(&s);
    s.tx_seq = 9;
    uint8_t h[SDPCM_DATA_HDR_LEN];
    memset(h, 0xEE, sizeof h);
    uint16_t len = sdpcm_build_data(&s, h, 60);
    static const uint8_t want[18] = { 78, 0, 0xB1, 0xFF, 9, 2, 0, 14, 0, 0, 0, 0, 0, 0, 0x20, 0, 0, 0 };
    CHECK(len == 78 && memcmp(h, want, 18) == 0, "data header bytes");
    CHECK(s.tx_seq == 10 && s.ioctl_id == 0, "data frame takes a sequence number, no request id");
    SdpcmRx rx;
    CHECK(sdpcm_parse(&s, h, 18, &rx) == RADIO_OK && rx.chan == SDPCM_CHAN_DATA && rx.hdr_len == 14 && rx.len == 78,
          "our own data header parses back");
}

int main(void) {
    test_build();
    test_build_data();
    test_parse_credit();
    test_flow();
    test_ioctl_match();
    test_event();
    return test_summary("radio_sdpcm_test");
}
