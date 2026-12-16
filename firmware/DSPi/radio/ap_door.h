/*
 * ap_door.h: AirPlay's doorman while AirPlay is not the input (SDK-free, flash only). It peeks at the
 * first request, then either hands the connection to the receiver once the input switch gives it the
 * arena, or answers RTSP 453 and closes. Design: wireless_sources_spec.md section 6.
 */
#ifndef AP_DOOR_H
#define AP_DOOR_H

#include <stdbool.h>
#include <stdint.h>

#define AP_DOOR_PEEK_N   8u          // the window a SYN-ACK offers: a method name and its space
#define AP_DOOR_BUF      104u       // the peeked bytes, then the 453 reply (98 B at most)
#define AP_DOOR_PEEK_US  5000000u   // a connection that sends no request in this long is reset
#define AP_DOOR_WAIT_US  3000000u   // a requested switch not adopted in this long is refused
#define AP_DOOR_CSEQ_NONE 0xFFFFFFFFu

// States. OFF: not listening. IDLE: listening. PEEK: connected, reading the first bytes. WAIT: the
// switch is requested, window shut. REFUSE: reading the request to its blank line. SHUT: 453 sent.
enum { AP_DOOR_OFF = 0, AP_DOOR_IDLE, AP_DOOR_PEEK, AP_DOOR_WAIT, AP_DOOR_REFUSE, AP_DOOR_SHUT };

typedef struct {
    uint8_t  st, n;         // state; bytes peeked
    uint8_t  m;             // REFUSE: "cseq:" matched so far, 5 the value, 0xFF not this line
    bool     bol;           // REFUSE: nothing yet on this line
    uint32_t cseq;
    uint32_t until;         // PEEK or WAIT deadline
    _Alignas(4) uint8_t buf[AP_DOOR_BUF];
} ApDoor;

// PEEK: takes what fits the peek. Returns the bytes taken.
uint16_t ap_door_peek(ApDoor *d, const uint8_t *p, uint16_t n);
// The peek is full and opens a request a sender starts a session with (OPTIONS or ANNOUNCE).
bool ap_door_peek_ok(const ApDoor *d);
// To REFUSE: the peeked bytes are read as the start of the request. True when they end its head.
bool ap_door_refuse(ApDoor *d);
// REFUSE: reads the request head. True once its blank line is in; the bytes after it are not read.
bool ap_door_scan(ApDoor *d, const uint8_t *p, uint16_t n);
// The 453 reply, built into buf: its length.
uint16_t ap_door_reply(ApDoor *d);

#endif // AP_DOOR_H
