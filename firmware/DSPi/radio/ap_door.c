/*
 * ap_door.c: see ap_door.h.
 */
#include "ap_door.h"

#include <string.h>

uint16_t ap_door_peek(ApDoor *d, const uint8_t *p, uint16_t n) {
    uint16_t k = (uint16_t)(AP_DOOR_PEEK_N - d->n);
    if (n < k) k = n;
    memcpy(d->buf + d->n, p, k);
    d->n = (uint8_t)(d->n + k);
    return k;
}

bool ap_door_peek_ok(const ApDoor *d) {
    return d->n == AP_DOOR_PEEK_N && (!memcmp(d->buf, "OPTIONS ", 8) || !memcmp(d->buf, "ANNOUNCE", 8));
}

static bool scan_byte(ApDoor *d, uint8_t c) {
    if (c == '\r') return false;
    if (c == '\n') {
        if (d->bol) return true;
        d->bol = true;
        d->m = 0;
        return false;
    }
    d->bol = false;
    if (d->m < 5) {
        uint8_t l = c >= 'A' && c <= 'Z' ? (uint8_t)(c + 32) : c;
        d->m = l == (uint8_t)"cseq:"[d->m] ? (uint8_t)(d->m + 1u) : 0xFFu;
        if (d->m == 5) d->cseq = AP_DOOR_CSEQ_NONE;
    } else if (d->m == 5) {
        if (c >= '0' && c <= '9' && (d->cseq == AP_DOOR_CSEQ_NONE || d->cseq < 100000000u))
            d->cseq = (d->cseq == AP_DOOR_CSEQ_NONE ? 0u : d->cseq * 10u) + (uint32_t)(c - '0');
        else if (c != ' ' || d->cseq != AP_DOOR_CSEQ_NONE)
            d->m = 0xFFu;
    }
    return false;
}

bool ap_door_refuse(ApDoor *d) {
    d->st = AP_DOOR_REFUSE;
    d->m = 0xFFu;
    d->bol = false;
    d->cseq = AP_DOOR_CSEQ_NONE;
    uint8_t n = d->n;
    d->n = 0;
    for (uint8_t i = 0; i < n; i++)
        if (scan_byte(d, d->buf[i])) return true;
    return false;
}

bool ap_door_scan(ApDoor *d, const uint8_t *p, uint16_t n) {
    for (uint16_t i = 0; i < n; i++)
        if (scan_byte(d, p[i])) return true;
    return false;
}

static uint16_t put(ApDoor *d, uint16_t at, const char *s) {
    size_t k = strlen(s);
    memcpy(d->buf + at, s, k);
    return (uint16_t)(at + k);
}

uint16_t ap_door_reply(ApDoor *d) {
    uint16_t at = put(d, 0, "RTSP/1.0 453 Not Enough Bandwidth\r\n");
    if (d->cseq != AP_DOOR_CSEQ_NONE) {
        char v[16];
        int k = 0;
        uint32_t x = d->cseq;
        do {
            v[k++] = (char)('0' + x % 10u);
            x /= 10u;
        } while (x);
        at = put(d, at, "CSeq: ");
        while (k) d->buf[at++] = (uint8_t)v[--k];
        at = put(d, at, "\r\n");
    }
    return put(d, at, "Server: AirTunes/105.1\r\nConnection: close\r\n\r\n");
}
