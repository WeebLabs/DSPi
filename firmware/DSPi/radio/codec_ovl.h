/*
 * codec_ovl.h: the SBC and AAC decoders' RAM code, linked to run at the capture arena's tail and copied
 * there from flash while that codec's stream plays. Layout and rules: current_architecture.md "Codec code overlays".
 */
#ifndef CODEC_OVL_H
#define CODEC_OVL_H

#include <stdbool.h>
#include <stdint.h>

enum { CODEC_OVL_NONE = 0, CODEC_OVL_SBC = 1, CODEC_OVL_AAC = 2 };

#define CODEC_OVL_TAIL    4960u   // arena tail the Bluetooth span leaves (bt_audio.c BT_SEL_END); memmap's 4960
#define CODEC_OVL_AAC_TAB 2080u   // AAC tables' offset in codec_dec: the AAC overlay runs on to here; memmap's 2080

#if DSPI_CODEC_OVL
extern volatile uint8_t codec_ovl_have;   // the overlay loaded and runnable, CODEC_OVL_NONE while copying
// One chunk of id's copy, which starts over when another overlay is wanted. Only the playout whose codec
// owns the region calls it. True: a chunk was copied.
bool codec_ovl_fetch(uint8_t id);
void codec_ovl_drop(void);   // the region is about to be written by something else
static inline bool codec_ovl_ready(uint8_t id) { return codec_ovl_have == id; }
#else
static inline bool codec_ovl_ready(uint8_t id) { (void)id; return true; }
static inline bool codec_ovl_fetch(uint8_t id) { (void)id; return false; }
static inline void codec_ovl_drop(void) {}
#endif

#endif
