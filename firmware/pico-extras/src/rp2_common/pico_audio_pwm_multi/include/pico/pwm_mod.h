/*
 * PWM output modulator: stereo S24 frames in, packed phase-correct compare words out.
 * Design, quality levels and delay: Documentation/Features/pwm_output_plan.md.
 */
#ifndef _PICO_PWM_MOD_H
#define _PICO_PWM_MOD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PWM_FIFO_WORDS 512u     // pulse FIFO length; power of two for DMA ring mode
#define PWM_MOD_K_MAX 16u
#define PWM_MOD_TOP_MAX 1024u   // compare values are Q20 inside int32, with 2x headroom
#define PWM_MOD_DEPTH 0.97      // full-scale duty swing; the rest is room for the shaped error
// High's correction is proven free of int32 overflow only inside these (tools/pwm_model/test_overflow.py).
#define PWM_MOD_HIGH_K_MIN 1u
#define PWM_MOD_HIGH_TOP_MIN 16u
#define PWM_MOD_HIGH_TOP_MAX 1000u

typedef enum { PWM_LEVEL_LOW = 0, PWM_LEVEL_MEDIUM = 1, PWM_LEVEL_HIGH = 2 } pwm_level_t;

// Per-channel state. Zero (pwm_mod_reset) is the silent idle state.
typedef struct {
    int32_t hist[9];
    uint32_t z[4];
    uint32_t i1, i2, i3, i4;
    int32_t e1, e2, e3;
    int32_t c1, c2;   // High: cubes of the next and last pulse's low fraction, minus the idle cube
} pwm_mod_ch_t;

// c[0..4] prefilter taps, c[5] right shift. Filled by pwm_mod_config only.
typedef struct {
    int32_t c[6];
    uint32_t k;
    uint32_t top;
    uint8_t level;
} pwm_mod_cfg_t;

// Setup time only (uses double). False on k outside 1..16, top outside 2..PWM_MOD_TOP_MAX, High
// outside the PWM_MOD_HIGH_* limits, a bad level, or prefilter products that would not fit in 32 bits.
bool pwm_mod_config(pwm_mod_cfg_t *cfg, pwm_level_t level, uint32_t k, uint32_t top);
void pwm_mod_reset(pwm_mod_ch_t *ch);
// Both halves floor(top/2); the modulator's idle output for digital silence, at every level.
uint32_t pwm_mod_silence_word(uint32_t top);
// Whole frames the pump reads the ring ahead of the FIFO frame it writes. A residual of
// pwm_mod_delay_residual_halfpulses(level, k) half pulses is left over (always >= 0).
uint32_t pwm_mod_delay_frames(pwm_level_t level);
uint32_t pwm_mod_delay_residual_halfpulses(pwm_level_t level, uint32_t k);

// Modulates n frames from ring (2 int32 words per frame, frame index wrapped by ring_frame_mask)
// into n*cfg->k words of fifo starting at fifo_word, wrapped mod PWM_FIFO_WORDS. ch[0] takes ring
// word 0 (left); swap false puts it in the low half of each FIFO word, true in the high half.
void pwm_mod_run(const pwm_mod_cfg_t *cfg, pwm_mod_ch_t ch[2], const int32_t *ring, uint32_t ring_frame_mask,
                 uint32_t ring_frame, bool swap, uint32_t *fifo, uint32_t fifo_word, uint32_t n);

#ifdef __cplusplus
}
#endif

#endif
