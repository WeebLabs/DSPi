// Fake RP2040/RP2350 registers for the pico_audio_pwm_multi host harness (harness.c implements them).
// Register reads and writes that need a side effect go through member-name macros at the end of
// this file: t->timerawl becomes t->timerawl_arr[fake_timer_read()], so the hook runs before the load.
#ifndef FAKE_HW_H
#define FAKE_HW_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>

typedef unsigned int uint;
typedef volatile uint32_t io_rw_32;

#ifndef PICO_RP2350
#define PICO_RP2350 0
#endif

#if PICO_RP2350
#define NUM_BANK0_GPIOS 48u
#define NUM_PWM_SLICES 12u
#define DREQ_PWM_WRAP0 32u
#else
#define NUM_BANK0_GPIOS 30u
#define NUM_PWM_SLICES 8u
#define DREQ_PWM_WRAP0 24u
#endif
#define NUM_DMA_CHANNELS 16u
#define NUM_FAKE_ALARMS 4u
#define NUM_FAKE_IRQS 8u
#define PICO_DEFAULT_IRQ_PRIORITY 0x80u
#define FAKE_SYS_HZ 307200000u

#define __not_in_flash_func(f) f
#define __force_inline inline
#define __dmb() fake_dmb()
static inline void fake_dmb(void) { __atomic_signal_fence(__ATOMIC_SEQ_CST); }

void tight_loop_contents(void);
uint32_t save_and_disable_interrupts(void);
void restore_interrupts(uint32_t status);

static inline void hw_set_bits(io_rw_32 *addr, uint32_t mask) { *addr |= mask; }
static inline void hw_clear_bits(io_rw_32 *addr, uint32_t mask) { *addr &= ~mask; }
static inline void hw_write_masked(io_rw_32 *addr, uint32_t values, uint32_t mask) {
    *addr = (*addr & ~mask) | (values & mask);
}

// ---------------------------------------------------------------- clocks
enum clock_index { clk_sys = 5 };
uint32_t clock_get_hz(enum clock_index clk);

// ---------------------------------------------------------------- PWM
typedef struct {
    io_rw_32 csr, div, ctr, cc, top;
} pwm_slice_hw_t;
typedef struct {
    pwm_slice_hw_t slice[NUM_PWM_SLICES];
    io_rw_32 en;
} pwm_hw_t;
extern pwm_hw_t fake_pwm_hw;
#define pwm_hw (&fake_pwm_hw)

#define PWM_CH0_CSR_PH_CORRECT_BITS 0x2u
enum { PWM_CHAN_A = 0, PWM_CHAN_B = 1 };
typedef struct {
    uint32_t csr, div, top;
} pwm_config;

static inline pwm_config pwm_get_default_config(void) {
    pwm_config c = {0, 1u << 4, 0xFFFFu};
    return c;
}
static inline void pwm_config_set_phase_correct(pwm_config *c, bool on) {
    c->csr = on ? (c->csr | PWM_CH0_CSR_PH_CORRECT_BITS) : (c->csr & ~PWM_CH0_CSR_PH_CORRECT_BITS);
}
static inline void pwm_config_set_clkdiv_int(pwm_config *c, uint div) { c->div = div << 4; }
static inline void pwm_config_set_wrap(pwm_config *c, uint16_t wrap) { c->top = wrap; }
void pwm_init(uint slice, pwm_config *c, bool start);
static inline void pwm_set_wrap(uint slice, uint16_t wrap) { fake_pwm_hw.slice[slice].top = wrap; }
static inline uint pwm_gpio_to_slice_num(uint gpio) { return (gpio >> 1) % NUM_PWM_SLICES; }
static inline uint pwm_gpio_to_channel(uint gpio) { return gpio & 1u; }
static inline uint pwm_get_dreq(uint slice) { return DREQ_PWM_WRAP0 + slice; }

// ---------------------------------------------------------------- GPIO
typedef enum gpio_function {
    GPIO_FUNC_PWM = 4,
    GPIO_FUNC_SIO = 5,
    GPIO_FUNC_NULL = 0x1f,
} gpio_function_t;
enum gpio_override { GPIO_OVERRIDE_NORMAL = 0, GPIO_OVERRIDE_INVERT = 1, GPIO_OVERRIDE_LOW = 2, GPIO_OVERRIDE_HIGH = 3 };
#define GPIO_IN false
#define GPIO_OUT true
void gpio_set_function(uint gpio, gpio_function_t fn);
gpio_function_t gpio_get_function(uint gpio);
void gpio_disable_pulls(uint gpio);
void gpio_set_oeover(uint gpio, uint value);
void gpio_set_outover(uint gpio, uint value);
void gpio_set_dir(uint gpio, bool out);

// ---------------------------------------------------------------- DMA
typedef struct {
    io_rw_32 read_addr, write_addr, transfer_count;
    io_rw_32 ctrl_trig_arr[1];
    io_rw_32 al1_ctrl, al1_read_addr, al1_write_addr, al1_transfer_count_trig;
} dma_channel_hw_t;
typedef struct {
    dma_channel_hw_t ch[NUM_DMA_CHANNELS];
    io_rw_32 abort;
} dma_hw_t;
extern dma_hw_t fake_dma_hw;
#define dma_hw (&fake_dma_hw)

typedef struct {
    io_rw_32 dbg_ctdreq, dbg_tcr;
} dma_debug_channel_hw_t;
typedef struct {
    dma_debug_channel_hw_t ch[NUM_DMA_CHANNELS];
} dma_debug_hw_t;
extern dma_debug_hw_t fake_dma_debug_hw;
#define dma_debug_hw (&fake_dma_debug_hw)

// CTRL layout follows RP2040 (EN 0, HIGH_PRIORITY 1, DATA_SIZE 2, INCR_READ 4, INCR_WRITE 5,
// RING_SIZE 6, RING_SEL 10, CHAIN_TO 11, TREQ_SEL 15, BUSY 24) on both fake platforms.
#define DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB 11u
#define DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS 0x00007800u
#define DMA_CH0_CTRL_TRIG_BUSY_BITS 0x01000000u
#define DREQ_FORCE 0x3fu
enum dma_channel_transfer_size { DMA_SIZE_8 = 0, DMA_SIZE_16 = 1, DMA_SIZE_32 = 2 };
typedef struct {
    uint32_t ctrl;
} dma_channel_config;

static inline dma_channel_config dma_channel_get_default_config(uint ch) {
    dma_channel_config c = {1u | (DMA_SIZE_32 << 2) | (1u << 4) | (ch << 11) | (DREQ_FORCE << 15)};
    return c;
}
static inline void channel_config_set_transfer_data_size(dma_channel_config *c, enum dma_channel_transfer_size s) {
    c->ctrl = (c->ctrl & ~(3u << 2)) | ((uint32_t)s << 2);
}
static inline void channel_config_set_read_increment(dma_channel_config *c, bool on) {
    c->ctrl = on ? (c->ctrl | (1u << 4)) : (c->ctrl & ~(1u << 4));
}
static inline void channel_config_set_write_increment(dma_channel_config *c, bool on) {
    c->ctrl = on ? (c->ctrl | (1u << 5)) : (c->ctrl & ~(1u << 5));
}
static inline void channel_config_set_ring(dma_channel_config *c, bool write, uint size_bits) {
    c->ctrl = (c->ctrl & ~(0x1Fu << 6)) | ((size_bits & 0xFu) << 6) | ((write ? 1u : 0u) << 10);
}
static inline void channel_config_set_dreq(dma_channel_config *c, uint dreq) {
    c->ctrl = (c->ctrl & ~(0x3Fu << 15)) | ((dreq & 0x3Fu) << 15);
}
static inline void channel_config_set_chain_to(dma_channel_config *c, uint ch) {
    c->ctrl = (c->ctrl & ~DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS) | ((ch & 0xFu) << 11);
}
static inline void channel_config_set_high_priority(dma_channel_config *c, bool on) {
    c->ctrl = on ? (c->ctrl | 2u) : (c->ctrl & ~2u);
}
static inline uint32_t dma_encode_endless_transfer_count(void) { return 0xFu << 28; }

void dma_channel_set_config(uint ch, const dma_channel_config *c, bool trigger);
void dma_channel_set_write_addr(uint ch, volatile void *addr, bool trigger);
void dma_channel_set_read_addr(uint ch, const volatile void *addr, bool trigger);
void dma_channel_set_trans_count(uint ch, uint32_t count, bool trigger);
void dma_channel_configure(uint ch, const dma_channel_config *c, volatile void *write_addr,
                           const volatile void *read_addr, uint count, bool trigger);
void dma_channel_abort(uint ch);
void dma_channel_claim(uint ch);
void dma_channel_unclaim(uint ch);
dma_channel_hw_t *dma_channel_hw_addr(uint ch);

// ---------------------------------------------------------------- IRQ
typedef void (*irq_handler_t)(void);
void irq_set_exclusive_handler(uint num, irq_handler_t handler);
void irq_remove_handler(uint num, irq_handler_t handler);
void irq_set_priority(uint num, uint8_t prio);
void irq_set_enabled(uint num, bool enabled);
void irq_clear(uint num);

// ---------------------------------------------------------------- timer
typedef struct {
    io_rw_32 alarm_arr[1][NUM_FAKE_ALARMS];
    io_rw_32 armed_arr[1];
    io_rw_32 timerawl_arr[1];
    io_rw_32 intr_arr[1];
    io_rw_32 inte;
} timer_hw_t;
extern timer_hw_t fake_timer_hw;
#define PICO_DEFAULT_TIMER_INSTANCE() (&fake_timer_hw)
int hardware_alarm_claim_unused(bool required);
uint hardware_alarm_get_irq_num(uint alarm_num);
void hardware_alarm_unclaim(uint alarm_num);
uint32_t time_us_32(void);
uint64_t time_us_64(void);

// ---------------------------------------------------------------- SysTick
typedef struct {
    io_rw_32 csr, rvr, cvr, calib;
} systick_hw_t;
extern systick_hw_t fake_systick_hw;
#define systick_hw (&fake_systick_hw)
#define M33_SYST_CSR_ENABLE_BITS 1u
#define M33_SYST_CSR_CLKSOURCE_BITS 4u
#define M0PLUS_SYST_CSR_ENABLE_BITS 1u
#define M0PLUS_SYST_CSR_CLKSOURCE_BITS 4u

// ---------------------------------------------------------------- access hooks
enum { FAKE_TOUCH_ALARM = 1, FAKE_TOUCH_ARMED = 2, FAKE_TOUCH_INTR = 3 };
int fake_timer_touch(int what);
int fake_timer_read(void);
int fake_dma_ctrl_read(void);
#define alarm alarm_arr[fake_timer_touch(FAKE_TOUCH_ALARM)]
#define armed armed_arr[fake_timer_touch(FAKE_TOUCH_ARMED)]
#define intr intr_arr[fake_timer_touch(FAKE_TOUCH_INTR)]
#define timerawl timerawl_arr[fake_timer_read()]
#define ctrl_trig ctrl_trig_arr[fake_dma_ctrl_read()]

#endif
