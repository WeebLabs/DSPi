/*
 * Host stand-in for firmware/DSPi/radio/codec_ovl.c (DSPI_CODEC_OVL tests): copies nothing, but a load
 * takes CODEC_OVL_FAKE_CHUNKS calls and restarts on another id, as the real one does.
 */
#include "codec_ovl.h"

#ifndef CODEC_OVL_FAKE_CHUNKS
#define CODEC_OVL_FAKE_CHUNKS 5
#endif

volatile uint8_t codec_ovl_have;
static uint8_t s_want, s_done;

bool codec_ovl_fetch(uint8_t id) {
    if (s_want != id) {
        codec_ovl_have = CODEC_OVL_NONE;
        s_want = id;
        s_done = 0;
    }
    if (s_done >= CODEC_OVL_FAKE_CHUNKS) return false;
    if (++s_done == CODEC_OVL_FAKE_CHUNKS) codec_ovl_have = id;
    return true;
}

void codec_ovl_drop(void) {
    codec_ovl_have = CODEC_OVL_NONE;
    s_want = CODEC_OVL_NONE;
}
