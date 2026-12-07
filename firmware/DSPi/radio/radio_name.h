/*
 * radio_name.h: the unit name as radio fields carry it (Bluetooth name and EIR, AirPlay instance).
 * Which names follow a rename, and how: current_architecture.md "Radio names follow the unit name".
 */
#ifndef RADIO_NAME_H
#define RADIO_NAME_H

#include <stdint.h>
#include <string.h>

// In place: at most 31 bytes, cut before a UTF-8 character the end would split, and "DSPi" when
// that leaves nothing. Returns the length. Every radio field holds 31 bytes, so this is the only cut.
static inline uint8_t radio_name_prep(char n[32]) {
    n[31] = 0;
    uint8_t len = (uint8_t)strlen(n);
    if (len) {
        uint8_t i = (uint8_t)(len - 1u);
        while (i && ((uint8_t)n[i] & 0xC0u) == 0x80u) i--;
        uint8_t c = (uint8_t)n[i];
        uint8_t need = c >= 0xF0u ? 4u : c >= 0xE0u ? 3u : c >= 0xC0u ? 2u : 1u;
        if ((uint8_t)(len - i) < need) len = i;
        memset(n + len, 0, 32u - len);
    }
    if (!len) {
        memcpy(n, "DSPi", 5);
        len = 4;
    }
    return len;
}

#endif // RADIO_NAME_H
