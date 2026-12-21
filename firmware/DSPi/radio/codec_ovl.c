/*
 * codec_ovl.c: see codec_ovl.h. Main loop only, like every playout call that reaches it.
 */
#include "codec_ovl.h"

#include <string.h>
#include "pico.h"
#include "hardware/regs/addressmap.h"
#include "input_capture_arena.h"

#define CHUNK 1024u   // bytes a fetch copies, as the AAC table copy

extern uint8_t __ovl_sbc_start__[], __ovl_sbc_end__[], __ovl_sbc_lma__[];
extern uint8_t __ovl_aac_start__[], __ovl_aac_end__[], __ovl_aac_lma__[];
extern uint8_t __codec_ovl_tail_end__[], __codec_ovl_host__[], __codec_ovl_host_end__[];

// Beside codec_dec in .bss_aligned (memmap): in .bss they would move every buffer after them off its alignment.
#define STATE __attribute__((section(".bss.codec_ovl_state")))
volatile uint8_t codec_ovl_have STATE;
static uint8_t s_want STATE;
static uint16_t s_done STATE;

bool codec_ovl_fetch(uint8_t id) {
    uint8_t *dst = id == CODEC_OVL_AAC ? __ovl_aac_start__ : __ovl_sbc_start__;
    const uint8_t *src = id == CODEC_OVL_AAC ? __ovl_aac_lma__ : __ovl_sbc_lma__;
    uint32_t len = (uint32_t)((id == CODEC_OVL_AAC ? __ovl_aac_end__ : __ovl_sbc_end__) - dst);
    if (s_want != id) {
        codec_ovl_have = CODEC_OVL_NONE;
        s_want = id;
        s_done = 0;
        // The linker script and the C layout must agree, or the copy would land on live data.
        uint8_t *tail = (uint8_t *)&input_capture_arena + sizeof(InputCaptureArena) - CODEC_OVL_TAIL;
        uint8_t *lim = id == CODEC_OVL_AAC ? __codec_ovl_host__ + CODEC_OVL_AAC_TAB : tail + CODEC_OVL_TAIL;
        if (dst != tail || dst + len > lim || __codec_ovl_tail_end__ != tail + CODEC_OVL_TAIL ||
            __codec_ovl_host__ < __codec_ovl_tail_end__ || __codec_ovl_host_end__ < __codec_ovl_host__ + CODEC_OVL_AAC_TAB)
            panic("codec overlay layout");
    }
    if (s_done >= len) return false;
    uint32_t k = len - s_done < CHUNK ? len - s_done : CHUNK;
    // Through the uncached alias, as the AAC tables: the copy would otherwise evict the hot set.
    memcpy(dst + s_done, src - XIP_BASE + XIP_NOCACHE_NOALLOC_BASE + s_done, k);
    s_done = (uint16_t)(s_done + k);
    if (s_done == len) {
        __asm volatile ("dsb\n\tisb" ::: "memory");   // the copy must be visible to instruction fetch
        codec_ovl_have = id;
    }
    return true;
}

void codec_ovl_drop(void) {
    codec_ovl_have = CODEC_OVL_NONE;
    s_want = CODEC_OVL_NONE;
}
