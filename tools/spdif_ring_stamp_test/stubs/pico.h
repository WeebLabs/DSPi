// The little of the Pico SDK that audio_spdif.c needs: one PIO block and its DMA channels, as
// plain memory the test can read and move.
#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#define section(name) unused   // the RAM section has no meaning on a host
typedef unsigned int uint;
#define panic(...) abort()
#define tight_loop_contents() ((void)0)
#define PIO_INSTRUCTION_COUNT 32u
#define NUM_PIOS 2

typedef struct { uint32_t ctrl, txf[4]; } pio_hw_t;
typedef pio_hw_t *PIO;
typedef struct { const uint16_t *instructions; uint8_t length; int8_t origin; } pio_program_t;
extern pio_hw_t g_pio[2];
#define pio0 (&g_pio[0])
#define pio1 (&g_pio[1])
extern uint32_t g_now_us;
extern int g_sm_pin[4];         // where each state machine drives
extern unsigned g_gpio_calls;   // every GPIO register access
static inline uint32_t time_us_32(void) { return g_now_us; }
static inline uint32_t save_and_disable_interrupts(void) { return 0; }
static inline void restore_interrupts(uint32_t f) { (void)f; }
static inline void __mem_fence_release(void) {}

static inline uint pio_get_index(PIO p) { return (uint)(p - g_pio); }
static inline uint pio_get_funcsel(PIO p) { return 6u + pio_get_index(p); }
static inline uint pio_get_dreq(PIO p, uint sm, bool tx) { (void)p, (void)tx; return sm; }
static inline int  pio_add_program_at_offset(PIO p, const pio_program_t *g, uint o) { (void)p, (void)g; return (int)o; }
static inline void pio_remove_program(PIO p, const pio_program_t *g, uint o) { (void)p, (void)g, (void)o; }
static inline void pio_sm_claim(PIO p, uint sm) { (void)p, (void)sm; }
static inline void pio_sm_unclaim(PIO p, uint sm) { (void)p, (void)sm; }
static inline void pio_sm_clear_fifos(PIO p, uint sm) { (void)p, (void)sm; }
static inline void pio_sm_restart(PIO p, uint sm) { (void)p, (void)sm; }
static inline void pio_sm_exec(PIO p, uint sm, uint i) { (void)p, (void)sm, (void)i; }
static inline uint pio_encode_jmp(uint a) { return a; }
static inline void pio_sm_set_pins(PIO p, uint sm, uint v) { (void)p, (void)sm, (void)v; }
static inline void pio_sm_set_clkdiv_int_frac(PIO p, uint sm, uint i, uint f) { (void)p, (void)sm, (void)i, (void)f; }
static inline void pio_enable_sm_mask_in_sync(PIO p, uint32_t m) { p->ctrl |= m; }
static inline void pio_sm_set_enabled(PIO p, uint sm, bool on) { if (on) p->ctrl |= 1u << sm; else p->ctrl &= ~(1u << sm); }

// GPIO 0 to 29 only: anything else would be a register that does not exist.
typedef int gpio_function_t;
#define GPIO_FUNC_NULL 31
#define GPIO_IN 0
static inline void gpio_touch(uint g) { assert(g < 30); g_gpio_calls++; }
static inline void pio_gpio_init(PIO p, uint g) { (void)p; gpio_touch(g); }
static inline gpio_function_t gpio_get_function(uint g) { gpio_touch(g); return 6; }
static inline void gpio_set_function(uint g, gpio_function_t f) { (void)f; gpio_touch(g); }
static inline void gpio_set_dir(uint g, bool out) { (void)out; gpio_touch(g); }

typedef struct { uint32_t read_addr, transfer_count, ctrl_trig, al1_ctrl, al1_transfer_count_trig; } dma_channel_hw_t;
typedef struct { dma_channel_hw_t ch[16]; uint32_t abort; } dma_hw_t;
extern dma_hw_t g_dma;
#define dma_hw (&g_dma)
#define DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB 11
#define DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS 0x7800u
#define DMA_CH0_CTRL_TRIG_BUSY_BITS 0x1000000u
#define DMA_SIZE_32 2
typedef struct { int unused; } dma_channel_config;
static inline dma_channel_hw_t *dma_channel_hw_addr(uint c) { return &g_dma.ch[c]; }
static inline void hw_write_masked(uint32_t *a, uint32_t v, uint32_t m) { *a = (*a & ~m) | (v & m); }
static inline dma_channel_config dma_channel_get_default_config(uint c) { (void)c; return (dma_channel_config){0}; }
#define channel_config_set_transfer_data_size(c, v) ((void)(c), (void)(v))
#define channel_config_set_read_increment(c, v) ((void)(c), (void)(v))
#define channel_config_set_write_increment(c, v) ((void)(c), (void)(v))
#define channel_config_set_ring(c, w, b) ((void)(c), (void)(w), (void)(b))
#define channel_config_set_dreq(c, v) ((void)(c), (void)(v))
#define channel_config_set_high_priority(c, v) ((void)(c), (void)(v))
#define channel_config_set_chain_to(c, v) ((void)(c), (void)(v))
#define dma_channel_configure(ch, c, w, r, n, go) ((void)(ch), (void)(c), (void)(w), (void)(r), (void)(n), (void)(go))
#define dma_channel_set_config(ch, c, go) ((void)(ch), (void)(c), (void)(go))
#define dma_channel_set_write_addr(ch, a, go) ((void)(ch), (void)(a), (void)(go))
#define dma_channel_set_trans_count(ch, n, go) ((void)(ch), (void)(n), (void)(go))
#define dma_encode_endless_transfer_count() 0xF0000001u
static inline void dma_channel_set_read_addr(uint c, const volatile void *a, bool go) { (void)go; g_dma.ch[c].read_addr = (uint32_t)(uintptr_t)a; }
static inline void dma_channel_abort(uint c) { (void)c; }
static inline void dma_channel_claim(uint c) { (void)c; }
static inline void dma_channel_unclaim(uint c) { (void)c; }
