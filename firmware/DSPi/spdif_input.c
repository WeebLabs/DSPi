/*
 * spdif_input.c — S/PDIF receiver integration for DSPi
 *
 * Integrates the pico_spdif_rx library into the DSPi audio pipeline.
 * Handles:
 *   - RX lifecycle (start/stop tied to input source switching)
 *   - Audio extraction: FIFO → decode → preamp → buf_l/buf_r → process_input_block
 *   - Clock servo: PI controller adjusting output PIO dividers
 *   - Lock/unlock event handling with mute transitions
 *   - Rate change detection
 */

#include "spdif_input.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "input_capture_arena.h"
#include "config.h"
#include "dsp_pipeline.h"
#include "usb_audio.h"
#include "spdif_rx.h"

#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "pico/stdlib.h"
#include "pico/audio_spdif.h"
#include "pico/audio_i2s_multi.h"
#include "adat_output.h"
#include "input_servo.h"
// The detector's rare path is called from the RAM-pinned poll, so it must
// live in RAM too (check_ram_placement.py check B).
#define IEC61937_COLD_ATTR DSP_TIME_CRITICAL __attribute__((noinline))
#include "iec61937.h"
#include "notify.h"
#if PICO_RP2350
#include "codec_stream.h"
#include "ac3_config.h"
#include "decode_floor.h"
#include "dts_prof.h"
#endif

#include <stdio.h>
#include <string.h>
#include <math.h>

// ============================================================================
// CONFIGURATION
// ============================================================================

// Clock servo: rate-based + proportional fill trim (mirrors USB feedback controller).
// The divider math and PIO/MCK writes live in input_servo.c (shared with the
// ADAT input's slave clock mode); this module owns lock gating, rate limiting
// (INPUT_SERVO_TICK_US), and the library's rate measurement.

// Rate = decoded blocks between two IRQ-timestamped anchors (spdif_rx_get_block_ref);
// the library's samp_freq_actual carries 100+ ppm of IRQ jitter. Outputs only start
// after spdif_input_seed_servo() has stepped the VCXO from a window of at least
// SERVO_LONG_MIN_US, so the servo never runs on a shorter one. See "Clock Servo".
#define SERVO_LONG_MIN_US   500000ull   // min anchor span (~10 ppm at 5 us IRQ jitter)
#define SERVO_LONG_HALF_US  8000000ull  // anchor rotation half-period

// ============================================================================
// STATE
// ============================================================================

static volatile SpdifInputState spdif_state = SPDIF_INPUT_INACTIVE;

// GPIO the RX library was started on.  Recorded at start so stop() releases
// the right pad even if the live pin config changed while running (the RX
// library's teardown does not reset the GPIO function itself).
static uint8_t spdif_active_data_pin = 0xFF;

// Flags set by DMA IRQ callbacks (minimal ISR work — main loop handles)
static volatile bool spdif_rx_stable_flag = false;
static volatile bool spdif_rx_lost_flag = false;
static volatile uint32_t spdif_rx_detected_rate = 0;

// Statistics
static uint8_t spdif_lock_count = 0;
static uint8_t spdif_loss_count = 0;

// Clock servo state
static uint32_t servo_tick_last_us = 0;
// Set by spdif_input_suspend(): the VCXO keeps its trim until the next start or stop.
static bool     spdif_trim_held = false;
static bool     spdif_restarting = false;   // spdif_input_restarting()
static uint32_t spdif_restart_us = 0;
static uint64_t servo_long_us[2];       // dual-anchor timestamps
static uint32_t servo_long_blocks[2];   // dual-anchor decoded-block counts
static bool     servo_long_valid = false;
static float    servo_hz_long = 0.0f;   // count-based long-window rate
#if DSPI_CLOCK_DIAG
static uint32_t servo_long_span_ms = 0; // last long-window anchor span (ms)
#endif

// After lock, let the FIFO build before reading it. Timed rather than counted
// in polls: the poll runs at every main-loop delivery point.
#define LOCK_DEBOUNCE_US  2000u
static uint32_t lock_time_us = 0;
static bool     lock_debounced = false;

// IEC 61937 bitstream detection.  bs_non_audio mirrors channel-status byte 0
// bit 1; bs_muted is what the poll last applied; bs_reported_* is the last
// state pushed as NOTIFY_EVT_SPDIF_FORMAT, so a change is pushed exactly once.
static Iec61937Detector bs_det;
static bool bs_non_audio = false;
static bool bs_muted = false;            // raw PCM masked (bitstream or non-audio bit)
static uint8_t bs_reported_format = IEC61937_FORMAT_PCM;
static bool bs_reported_muted = false;
static bool bs_reported_decoding = false;

#if PICO_RP2350
// AC-3 and DTS core decode: one decoder union in BSS; the frame slots, the
// DTS ADPCM history and the two decoded block buffers live in the arena's
// S/PDIF member (codec_stream.h).  Resets and the heavy decoder init run in
// the flash service, so the RAM-resident poll only raises a flag.
volatile bool spdif_decode_active = false;
#if DSPI_CODEC_OVL
// Right behind the capture arena (memmap .bss.codec_ovl_host): the AAC code overlay runs on into its head.
static CodecDecoder codec_dec __attribute__((section(".bss.codec_ovl_host")));
#else
static CodecDecoder codec_dec;
#endif
static CodecStream codec_stream;
static bool codec_reset_pending = false;
static bool codec_was_decoding = false;
static uint32_t decode_busy_us = 0;      // decode time in the current 1 s window
static uint32_t decode_window_start_us = 0;
// Added into cpu0_load by the RAM pipeline; 0 whenever nothing decodes.
volatile uint8_t spdif_decode_cpu_pct = 0;
static bool decode_floor_want = false;   // decode_floor.h; the main loop applies it
#endif

#if PICO_RP2350 && defined(DSPI_CODEC_OWNER)
// codec_dec's user (codec_owner.h). S/PDIF holds it from its first decode until the receiver stops.
static uint8_t codec_dec_tag = CODEC_OWNER_NONE;
_Static_assert(CODEC_OWNER_AC3 == CODEC_AC3 && CODEC_OWNER_DTS == CODEC_DTS, "owner tags pass codec ids through");

CodecDecoder *codec_dec_claim(uint8_t owner) {
    if (!codec_owner_may_claim(codec_dec_tag, owner))
        panic("codec_dec busy: owner %d, claim %d", (int)codec_dec_tag, (int)owner);
    codec_dec_tag = owner;
    return &codec_dec;
}

CodecDecoder *codec_dec_try_claim(uint8_t owner) {
    return codec_owner_may_claim(codec_dec_tag, owner) ? codec_dec_claim(owner) : NULL;
}

void codec_dec_release(uint8_t owner) {
    if (codec_dec_tag == owner) codec_dec_tag = CODEC_OWNER_NONE;
}

uint8_t codec_dec_owner(void) { return codec_dec_tag; }
#endif

static void bs_reset(void) {
    iec61937_reset(&bs_det);
    bs_non_audio = false;
    bs_muted = false;
#if PICO_RP2350
    spdif_decode_active = false;
    // Lock loss and stop can leave no packet to republish the meter without it.
    if (spdif_decode_cpu_pct) global_status.cpu0_load = 0;
    spdif_decode_cpu_pct = 0;
    codec_reset_pending = true;
#endif
}

// Flash-resident on purpose: the poll is a RAM-pinned hot root and may not
// call the library's channel-status copy or the notify push.  The poll
// consumes bs_non_audio one iteration late, which is harmless.
static uint8_t bs_flags(void) {
    return (bs_non_audio ? SPDIF_BS_FLAG_NON_AUDIO : 0) |
           (bs_det.pc_error ? SPDIF_BS_FLAG_PC_ERROR : 0) |
           (spdif_decode_active ? SPDIF_BS_FLAG_DECODING : 0);
}

void spdif_input_bitstream_service(void) {
    if (spdif_state == SPDIF_INPUT_LOCKED) {
        uint8_t cs0;
        spdif_rx_get_c_bits(&cs0, 1, 0);
        bs_non_audio = (cs0 & 0x02u) != 0;
    } else {
        bs_non_audio = false;
    }

#if PICO_RP2350
    if (codec_reset_pending) {
        codec_reset_pending = false;
        codec_stream_reset(&codec_stream);
        decode_busy_us = 0;
        spdif_decode_cpu_pct = 0;
        decode_window_start_us = time_us_32();
    }
    // Decode while enabled and a decodable stream is live.  Reset when
    // decoding stops (the hold outlasts the last frame's playback) or a
    // stream ends while disabled, so stale slots never meet fresh anchors.
    // The settings reach each decoder as its next frame begins.
    codec_stream.drc_mode = ac3_config.drc_mode;
    codec_stream.dialnorm_apply = (ac3_config.dialnorm_mode == AC3_DIALNORM_APPLY);
    codec_stream.carrier_hz = spdif_state == SPDIF_INPUT_LOCKED ? spdif_rx_detected_rate : 0;
    bool decoding = ac3_config.enabled && codec_stream.active && bs_det.hold != 0 &&
                    codec_stream.live != CODEC_NONE;
    if ((codec_was_decoding && !decoding) ||
        (!decoding && codec_stream.active && bs_det.hold == 0)) {
        codec_stream_reset(&codec_stream);
    }
    codec_was_decoding = decoding;
    spdif_decode_active = decoding;
    DecodeFloorIn fin = {
        .enabled = ac3_config.enabled != 0,
        .live = codec_stream.live != CODEC_NONE,
        .holding = bs_det.hold != 0,
        .cd_pending = bs_det.cd == DTSCD_PENDING,
    };
    decode_floor_want = decode_floor_step(decode_floor_want, &fin);
    uint32_t now = time_us_32();
    if (decoding) {
        // Most passes find nothing due: those skip the call and add nothing to the meter.
        uint32_t end = now;
#if defined(DSPI_CODEC_OWNER)
        codec_dec_claim(codec_stream.live);   // live is CODEC_AC3 or CODEC_DTS while decoding
#endif
        if (!codec_stream_idle(&codec_stream)) {
            DTS_PROF_IRQ_HOOK(1);
            DTS_PROF_XIP_CLEAR();
            DTS_PROF_XIP_T(DTS_PROF_XIP_DUE);
            DTS_PROF_T(t_due);
            int blocks = codec_stream_decode_due(&codec_stream);
            DTS_PROF_ADD(blocks ? DTS_PROF_DECODE_DUE : DTS_PROF_DECODE_IDLE, t_due, (uint32_t)blocks);
            DTS_PROF_XIP_ADD(DTS_PROF_XIP_DUE);
            DTS_PROF_IRQ_HOOK(0);
            (void)blocks;
            end = time_us_32();
            decode_busy_us += end - now;
            DTS_PROF_METER(end - now);
        }
        if (end - decode_window_start_us >= 1000000u) {
            uint32_t pct = decode_busy_us / 10000u;
            spdif_decode_cpu_pct = (uint8_t)(pct > 100u ? 100u : pct);
            decode_busy_us = 0;
            decode_window_start_us = end;
        }
    } else {
        // Nothing decodes: the core 0 meter must not keep a stale share.
        decode_busy_us = 0;
        spdif_decode_cpu_pct = 0;
        decode_window_start_us = now;
    }
#endif

    bool muted = bs_muted && !spdif_decode_active;
    uint8_t format = bs_muted ? bs_det.format : IEC61937_FORMAT_PCM;
    if (bs_muted && format == IEC61937_FORMAT_PCM) format = IEC61937_FORMAT_OTHER;
    if (format == bs_reported_format && muted == bs_reported_muted &&
        spdif_decode_active == bs_reported_decoding) return;
    bs_reported_format = format;
    bs_reported_muted = muted;
    bs_reported_decoding = spdif_decode_active;
    notify_push_spdif_format(format, bs_det.data_type, muted ? 1 : 0, bs_flags());
}

// ============================================================================
// RATE MAPPING
// ============================================================================

static uint32_t spdif_freq_to_hz(spdif_rx_samp_freq_t freq) {
    switch (freq) {
        case SAMP_FREQ_44100:  return 44100;
        case SAMP_FREQ_48000:  return 48000;
        case SAMP_FREQ_88200:  return 88200;
        case SAMP_FREQ_96000:  return 96000;
        case SAMP_FREQ_176400: return 176400;
        case SAMP_FREQ_192000: return 192000;
        default:               return 0;
    }
}

// Check if a detected rate is supported by DSPi
static bool is_supported_rate(uint32_t rate_hz) {
    return (rate_hz == 44100 || rate_hz == 48000 || rate_hz == 96000);
}

// ============================================================================
// CALLBACKS (called from DMA IRQ — must be minimal)
// ============================================================================

static volatile uint32_t dbg_stable_count = 0;
static volatile uint32_t dbg_lost_count = 0;
static volatile spdif_rx_samp_freq_t dbg_last_freq = SAMP_FREQ_NONE;

static void __not_in_flash_func(on_stable_callback)(spdif_rx_samp_freq_t freq) {
    dbg_stable_count++;
    dbg_last_freq = freq;
    spdif_rx_detected_rate = spdif_freq_to_hz(freq);
    __dmb();
    spdif_rx_stable_flag = true;
}

static void __not_in_flash_func(on_lost_stable_callback)(void) {
    dbg_lost_count++;
    spdif_rx_lost_flag = true;
}

// ============================================================================
// CLOCK SERVO HELPERS
// ============================================================================


// Re-anchor the long-window rate measurement. Call when lock is (re)acquired;
// the library republishes the {count, time} pair every block IRQ.
static void servo_meas_arm(void) {
    uint32_t blocks;
    uint64_t t_us;
    spdif_rx_get_block_ref(&blocks, &t_us);
    servo_long_us[0] = servo_long_us[1] = t_us;
    servo_long_blocks[0] = servo_long_blocks[1] = blocks;
    servo_long_valid = false;
    servo_hz_long = 0.0f;
}

// Rate over [anchor 0, newest block]; false until the span reaches SERVO_LONG_MIN_US.
static bool servo_meas_long(float *hz) {
    uint32_t blocks;
    uint64_t t_us;
    spdif_rx_get_block_ref(&blocks, &t_us);
    uint64_t span = t_us - servo_long_us[0];
#if DSPI_CLOCK_DIAG
    servo_long_span_ms = (uint32_t)(span / 1000u);
#endif
    if (span < SERVO_LONG_MIN_US) return false;
    *hz = (float)(blocks - servo_long_blocks[0]) * (float)(SPDIF_BLOCK_SIZE / 2) *
          1e6f / (float)span;
    return true;
}

// ============================================================================
// PUBLIC API
// ============================================================================

void spdif_input_init(void) {
    spdif_state = SPDIF_INPUT_INACTIVE;
    // The receiver's DMA IRQ must preempt its own decode-timeout alarm
    // (default priority); see _spdif_rx_common_end.
    irq_set_priority(DMA_IRQ_0 + PICO_SPDIF_RX_DMA_IRQ, PICO_HIGHEST_IRQ_PRIORITY);
}

void spdif_input_start(void) {
    // Guard against double-start (would panic on resource re-claim)
    if (spdif_state != SPDIF_INPUT_INACTIVE) return;

    // The library's FIFO is in the shared input-capture arena.
    input_arena_claim(INPUT_ARENA_SPDIF);

    // PIO SM assignment:
    //   RP2040: PIO1 SM2
    //   RP2350: PIO2 SM0 (dedicated PIO block)
#if PICO_RP2350
    const uint rx_pio_sm = 0;
#else
    const uint rx_pio_sm = 2;
#endif

    // Run on the GPIO of whichever SPDIF input (1/2/3) is the active source
    spdif_active_data_pin = spdif_rx_active_pin();

    spdif_rx_config_t cfg = {
        .data_pin = spdif_active_data_pin,
        .pio_sm = rx_pio_sm,
        .dma_channel0 = PICO_SPDIF_RX_DMA_CH0,
        .dma_channel1 = PICO_SPDIF_RX_DMA_CH1,
        .alarm_pool = alarm_pool_get_default(),
        .flags = SPDIF_RX_FLAGS_ALL,
    };

    // Set callbacks BEFORE start — the library can fire on_stable from DMA
    // IRQ during spdif_rx_start() if a source is connected and locks fast.
    spdif_rx_set_callback_on_stable(on_stable_callback);
    spdif_rx_set_callback_on_lost_stable(on_lost_stable_callback);

    spdif_rx_start(&cfg);

    spdif_state = SPDIF_INPUT_ACQUIRING;
    spdif_lock_count = 0;
    spdif_loss_count = 0;
    spdif_rx_stable_flag = false;
    spdif_rx_lost_flag = false;
    spdif_rx_detected_rate = 0;
    servo_tick_last_us = time_us_32();
    servo_long_valid = false;  // real re-anchor happens at lock (servo_meas_arm)
    // A resume after spdif_input_suspend() keeps the trim; the lock seed replaces it.
    if (!spdif_trim_held) input_servo_reset();
    spdif_trim_held = false;
    lock_debounced = false;
#if PICO_RP2350
    codec_stream_init(&codec_stream, input_capture_arena.spdif.codec_frames,
                      input_capture_arena.spdif.codec_blocks, &codec_dec,
                      &input_capture_arena.spdif.dts_adpcm);
#endif
    bs_reset();

    printf("SPDIF RX: started on GPIO %u\n", spdif_active_data_pin);
}

static void spdif_input_halt(void) {
    spdif_rx_end();
    // The library's teardown leaves the pad muxed to PIO input; reset it
    // so a pin/input switch actually frees the old GPIO (mirrors
    // i2s_input_stop).
    if (spdif_active_data_pin != 0xFF) {
        gpio_set_function(spdif_active_data_pin, GPIO_FUNC_NULL);
        gpio_set_dir(spdif_active_data_pin, GPIO_IN);
        spdif_active_data_pin = 0xFF;
    }
    spdif_state = SPDIF_INPUT_INACTIVE;
    spdif_rx_detected_rate = 0;
    // The main loop stops servicing this input once it is switched away or
    // suspended, so clear any reported mute here.
    bs_reset();
    spdif_input_bitstream_service();
#if PICO_RP2350 && defined(DSPI_CODEC_OWNER)
    codec_dec_release(CODEC_OWNER_AC3);
    codec_dec_release(CODEC_OWNER_DTS);
#endif
    input_arena_release(INPUT_ARENA_SPDIF);
    printf("SPDIF RX: stopped\n");
}

void spdif_input_stop(void) {
    bool active = (spdif_state != SPDIF_INPUT_INACTIVE);
    if (active) spdif_input_halt();
    // Also parks a trim an earlier suspend held, so leaving S/PDIF always ends at nominal.
    if (active || spdif_trim_held) input_servo_reset();
    spdif_trim_held = false;
    spdif_restarting = false;
}

void spdif_input_suspend(void) {
    if (spdif_state == SPDIF_INPUT_INACTIVE) return;
    spdif_input_halt();
    spdif_trim_held = true;
    spdif_restart_us = time_us_32();
    spdif_restarting = true;
}

// The settle time covers two of the longest gaps between DTS bursts (4096 frames).
#define SPDIF_RESTART_SETTLE_US  200000u
#define SPDIF_RESTART_LIMIT_US  3000000u

bool spdif_input_restarting(void) {
    if (!spdif_restarting) return false;
    uint32_t now = time_us_32();
    if (now - spdif_restart_us >= SPDIF_RESTART_LIMIT_US ||
        (spdif_state == SPDIF_INPUT_LOCKED && now - lock_time_us >= SPDIF_RESTART_SETTLE_US))
        spdif_restarting = false;
    return spdif_restarting;
}

SpdifInputState spdif_input_get_state(void) {
    return spdif_state;
}

uint32_t spdif_input_get_sample_rate(void) {
    return spdif_rx_detected_rate;
}

bool spdif_input_check_rate_change(void) {
    uint32_t rate = spdif_rx_detected_rate;
    if (rate == 0 || !is_supported_rate(rate)) return false;
    if (rate != audio_state.freq) {
        // Signal rate change to main loop (same mechanism as USB rate change)
        pending_rate = rate;
        __dmb();
        rate_change_pending = true;
        return true;
    }
    return false;
}

// ============================================================================
// MAIN-LOOP POLL (called every iteration when SPDIF is active input)
// ============================================================================

// Discarded words still pass the detector and advance the decoder's carrier
// position, so a burst mask, a capture and the frame anchors stay continuous.
static void bs_skip_words(const uint32_t *buf, uint32_t n) {
    for (uint32_t i = 0; i + 1 < n; i += 2) {
#if PICO_RP2350
        codec_stream_feed(&codec_stream, &bs_det, buf[i], codec_stream.pos);
        codec_stream_feed(&codec_stream, &bs_det, buf[i + 1], codec_stream.pos);
        codec_stream_skip(&codec_stream, 1);
#else
        iec61937_feed(&bs_det, buf[i]);
        iec61937_feed(&bs_det, buf[i + 1]);
#endif
    }
}

void spdif_input_discard_queued(void) {
    if (spdif_state != SPDIF_INPUT_LOCKED) return;
    uint32_t left = spdif_rx_get_fifo_count_live() & ~1u;
    uint32_t *buf;
    while (left) {   // at most two reads: the FIFO wraps once
        uint32_t n = spdif_rx_read_fifo_live(&buf, left);
        if (n == 0) break;
        bs_skip_words(buf, n);
        left -= n;
    }
}

DSP_TIME_CRITICAL
uint32_t spdif_input_poll(void) {
    if (spdif_state == SPDIF_INPUT_INACTIVE)
        return 0;

    // --- Handle lock loss event ---
    if (spdif_rx_lost_flag) {
        spdif_rx_lost_flag = false;
        if (spdif_loss_count < 255) spdif_loss_count++;
        spdif_state = SPDIF_INPUT_RELOCKING;
        spdif_rx_detected_rate = 0;
        servo_tick_last_us = time_us_32();
        lock_debounced = false;
        bs_reset();
        // Muting is handled by the main loop (sets preset_loading flag)
        return 0;
    }

    // --- Handle lock acquisition event ---
    if (spdif_rx_stable_flag) {
        spdif_rx_stable_flag = false;

        // Stable-then-lost between polls leaves both flags set, and the lost
        // branch above runs first; do not re-enter LOCKED on a dead receiver.
        if (spdif_rx_get_state() != SPDIF_RX_STATE_STABLE) {
            spdif_state = SPDIF_INPUT_RELOCKING;
            return 0;
        }
        if (spdif_lock_count < 255) spdif_lock_count++;

        // Read the rate from the library, not the IRQ-written copy: a
        // lost-then-stable pair between polls has just zeroed that copy, and
        // a 0 here would hold RELOCKING until the next loss.
        uint32_t rate = spdif_freq_to_hz(spdif_rx_get_samp_freq());
        spdif_rx_detected_rate = rate;
        if (rate == 0 || !is_supported_rate(rate)) {
            // Unsupported rate — stay in relocking, output muted
            spdif_state = SPDIF_INPUT_RELOCKING;
            return 0;
        }

        // Prepare for locked state
        spdif_state = SPDIF_INPUT_LOCKED;
        servo_tick_last_us = time_us_32();
        servo_meas_arm();
        lock_time_us = time_us_32();
        lock_debounced = false;
        bs_reset();

        // Rate change will be handled by main loop via spdif_input_check_rate_change()
        return 0;
    }

    // --- Only process audio when locked ---
    if (spdif_state != SPDIF_INPUT_LOCKED)
        return 0;

    if (!lock_debounced) {
        if (time_us_32() - lock_time_us < LOCK_DEBOUNCE_US) return 0;
        lock_debounced = true;
    }

    // --- Read FIFO and feed pipeline ---
    // Live-tail read (ADAT-ring style): count and consume the words the
    // in-flight DMA block transfer has already written, not just completed
    // blocks. Block-granular release (384 subframes = 4 consumer buffers in
    // one poll, every 4 ms at 48 kHz) made the consumer fill sawtooth across
    // 4 buffers at block rate even with a perfectly stable servo; word-
    // granular delivery moves the fill smoothly like the ADAT DMA ring does.
    uint32_t fifo_count = spdif_rx_get_fifo_count_live();

    // Batch per the latency option (process_input_block() has a fixed per-call
    // cost: sliver-sized calls measured 54% CPU0 at 48 kHz, against 9% at 1 ms),
    // and at most one block per call; see producer_block_bounds().
    uint32_t min_frames, max_frames = producer_block_bounds(&min_frames);
    if (max_frames == 0 || fifo_count < min_frames * 2u)
        return 0;
    uint32_t max_subframes = max_frames * 2u;
    uint32_t need = fifo_count;
    if (need > max_subframes) need = max_subframes;
    need &= ~1u;  // Round down to stereo pairs

    // IEC 61937 burst or channel-status non-audio bit: zero-fill, because a
    // bitstream played as PCM is full-scale noise on every output.  The mute
    // is a mask on the raw word, not a branch, so -O3 cannot unswitch the
    // loop into two copies of RAM text.
    const uint32_t na_mask = bs_non_audio ? 0u : 0xFFFFFFFFu;

    uint32_t got = 0;
    uint32_t sample_idx = 0;
#if PICO_RP2350
    // Apply preamp and fill buf_l/buf_r (codec_stream_rx); main-loop only, so
    // the decode flag holds for the whole poll.
    const float preamp_l = global_preamp_linear[0];
    const float preamp_r = global_preamp_linear[1];
    const bool decoding = spdif_decode_active;
    const uint32_t pos_base = codec_stream.pos;   // carrier frame index of sample 0
    DTS_PROF_T(t_cap);

    while (got < need) {
        uint32_t *buf;
        uint32_t n = spdif_rx_read_fifo_live(&buf, need - got);
        if (n == 0) break;  // Underrun or wrap boundary
        sample_idx = codec_stream_rx(&codec_stream, &bs_det, buf, n, pos_base, sample_idx,
                                     buf_l, buf_r, preamp_l, preamp_r, na_mask, decoding);
        got += n;
    }

    // Decoded AC-3 or DTS replaces the masked carrier samples: L/R in
    // buf_l/buf_r, C LFE Ls Rs in the extended rows, each with its own input
    // preamp.  The read position advances either way so anchors stay valid.
    if (decoding) {
        DTS_PROF_ADD(DTS_PROF_CAPTURE, t_cap, sample_idx);
        DTS_PROF_T(t_drain);
        float *const dst[DECODE_CH_COUNT] = { buf_l, buf_r, buf_in_ext[0], buf_in_ext[1],
                                              buf_in_ext[2], buf_in_ext[3] };
        float gain[DECODE_CH_COUNT];
        for (int ch = 0; ch < DECODE_CH_COUNT; ch++) gain[ch] = global_preamp_linear[ch];
        codec_stream_drain(&codec_stream, sample_idx, dst, gain);
        DTS_PROF_ADD(DTS_PROF_DRAIN, t_drain, sample_idx);
    } else {
        codec_stream_skip(&codec_stream, sample_idx);
    }
#else
    // Apply preamp and fill buf_l/buf_r
    int32_t preamp_l = global_preamp_mul[0];
    int32_t preamp_r = global_preamp_mul[1];

    while (got < need) {
        uint32_t *buf;
        uint32_t n = spdif_rx_read_fifo_live(&buf, need - got);
        if (n == 0) break;  // Underrun or wrap boundary

        for (uint32_t i = 0; i + 1 < n; i += 2) {
            bool was_holding = bs_det.hold != 0;
            iec61937_feed(&bs_det, buf[i]);
            bool holding = iec61937_feed(&bs_det, buf[i + 1]);
            uint32_t keep = holding ? 0u : na_mask;
            // A preamble or DTS CD sync that straddles two frames leaves its
            // first word in the frame already converted; zero that one too.
            if (__builtin_expect(holding && !was_holding, 0) && sample_idx > 0) {
                buf_l[sample_idx - 1] = 0;
                buf_r[sample_idx - 1] = 0;
            }

            // Extract 24-bit signed audio from SPDIF word format:
            // bits[27:4] = 24-bit audio, bits[31:28] = VUCP
            // Shift left 4 to sign-extend into int32 full-scale
            int32_t raw_l = (int32_t)(((buf[i]     & 0x0FFFFFF0u) << 4) & keep);
            int32_t raw_r = (int32_t)(((buf[i + 1] & 0x0FFFFFF0u) << 4) & keep);

            // Q28: int32 full-scale >> 2 -> Q28, then apply preamp.
            // Matches the RP2040 USB 24-bit path (net 24-bit sample << 6),
            // so the later Q28 -> int24 output shift preserves unity gain.
            int32_t q28_l = raw_l >> 2;
            int32_t q28_r = raw_r >> 2;
            buf_l[sample_idx] = fast_mul_q28(q28_l, preamp_l);
            buf_r[sample_idx] = fast_mul_q28(q28_r, preamp_r);
            sample_idx++;
        }
        got += n;
    }
#endif

    if (sample_idx > 0) {
        process_input_block(sample_idx);
    }

    bs_muted = (bs_det.hold != 0) || bs_non_audio;

    return sample_idx;
}

// ============================================================================
// CLOCK SERVO
// ============================================================================

// Runs from flash (XIP): Core 0 main loop only, never from an IRQ, Core 1 or a flash window.
void spdif_input_update_clock_servo(void) {
    if (spdif_state != SPDIF_INPUT_LOCKED)
        return;

    // Hold off until the deferred rate change has landed: the servo's ppm
    // feed-forward is computed against the nominal divider for the CURRENT
    // pipeline rate, which is wrong until it matches the detected rate.
    if (spdif_rx_detected_rate == 0 || spdif_rx_detected_rate != audio_state.freq)
        return;

    // Signal-loss pending but not yet processed by the poll (the flag is set
    // from IRQ, so it can land between this iteration's poll and servo
    // calls). The newest decoded blocks may then be partial or corrupt and
    // the FIFO is draining; skip rather than servo on either. The poll drops
    // lock on the next iteration.
    if (spdif_rx_lost_flag) return;

    // Rate-limit: crystal drift is slow (ppm), no need to run every iteration.
    if (!input_servo_tick_due(&servo_tick_last_us)) return;

    // Dual-anchor rotation (adat_input.c pattern). A lock drop re-arms the
    // anchors, so counts never span a library block_count reset.
    uint32_t blocks;
    uint64_t t_us;
    spdif_rx_get_block_ref(&blocks, &t_us);
    if (t_us - servo_long_us[1] >= SERVO_LONG_HALF_US) {
        servo_long_us[0] = servo_long_us[1];
        servo_long_blocks[0] = servo_long_blocks[1];
        servo_long_us[1] = t_us;
        servo_long_blocks[1] = blocks;
    }
    float hz;
    if (!servo_meas_long(&hz)) return;
    servo_hz_long = hz;
    servo_long_valid = true;

    // Servo terms and VCXO actuation are shared (input_servo.c).
    input_servo_apply(servo_hz_long, 0);
}

bool spdif_input_seed_ready(void) {
    float hz;
    return spdif_state == SPDIF_INPUT_LOCKED && !spdif_rx_lost_flag &&
           spdif_rx_detected_rate != 0 && servo_meas_long(&hz);
}

void spdif_input_seed_servo(void) {
    float hz;
    if (!spdif_input_seed_ready() || !servo_meas_long(&hz)) return;
    if (!input_servo_seed(hz, spdif_rx_detected_rate)) return;
    servo_hz_long = hz;
    servo_long_valid = true;
}

uint32_t spdif_input_measured_rate_mhz(void) {
    if (spdif_state != SPDIF_INPUT_LOCKED || !servo_long_valid) return 0;
    return (uint32_t)((double)servo_hz_long * 1000.0 + 0.5);
}

// ============================================================================
// STATUS QUERIES
// ============================================================================

void spdif_input_get_status(SpdifRxStatusPacket *out) {
    memset(out, 0, sizeof(*out));
    out->state = (uint8_t)spdif_state;
    out->input_source = active_input_source;
    out->lock_count = spdif_lock_count;
    out->loss_count = spdif_loss_count;
    out->sample_rate = spdif_rx_detected_rate;

    if (spdif_state != SPDIF_INPUT_INACTIVE) {
        out->parity_errors = spdif_rx_get_parity_err_count();
        // Live count: with live-tail consumption the completed-block count
        // reads ~0 permanently, which would make this stat meaningless. Only
        // probe the DMA while LOCKED; during acquisition the channels may be
        // running the library's capture phase into a different buffer and the
        // in-flight probe would report garbage.
        uint32_t fifo_count = (spdif_state == SPDIF_INPUT_LOCKED)
                                  ? spdif_rx_get_fifo_count_live()
                                  : spdif_rx_get_fifo_count();
        out->fifo_fill_pct = (uint16_t)((fifo_count * 100u) / SPDIF_RX_FIFO_SIZE);
    }

    // DEBUG: pack diagnostic info into reserved + sample_rate fields.
    // Byte 14 (low): library internal state (0=NO_SIGNAL, 1=WAITING_STABLE, 2=STABLE)
    // Byte 15 (high): bits [7:4]=stable_cb count (0-15), bits [3:0]=lost_cb count (0-15)
    {
        spdif_rx_state_t lib_state = spdif_rx_get_state();
        uint8_t lo = (uint8_t)lib_state;
        uint8_t hi = ((dbg_stable_count & 0xF) << 4) | (dbg_lost_count & 0xF);
        out->reserved = (uint16_t)lo | ((uint16_t)hi << 8);
    }
    // When not locked, report the library's detected frequency in sample_rate
    // (overrides the 0 from spdif_rx_detected_rate when we haven't processed on_stable)
    if (spdif_state != SPDIF_INPUT_LOCKED) {
        spdif_rx_samp_freq_t lib_freq = spdif_rx_get_samp_freq();
        out->sample_rate = (uint32_t)lib_freq;  // raw enum value (44100/48000/96000 or 0)
    }
}

void spdif_input_get_channel_status(uint8_t *out_24_bytes) {
    if (spdif_state != SPDIF_INPUT_INACTIVE) {
        spdif_rx_get_c_bits(out_24_bytes, 24, 0);
    } else {
        memset(out_24_bytes, 0, 24);
    }
}

bool spdif_input_decode_floor(void) {
#if PICO_RP2350
    return decode_floor_want;
#else
    return false;
#endif
}

void spdif_input_get_bitstream_status(SpdifBitstreamStatus *out) {
    memset(out, 0, sizeof(*out));
    out->format       = bs_reported_format;
    out->data_type    = bs_det.data_type;
    out->muted        = bs_reported_muted ? 1 : 0;
    out->flags        = bs_flags();
    out->burst_length = bs_det.pd;
    out->burst_period = bs_det.period;
    out->burst_count  = bs_det.burst_count;
#if PICO_RP2350
    // The decoder union holds whichever codec ran last; none after a reset or while AAC or AirPlay holds it.
    out->decode_cpu_pct = spdif_decode_cpu_pct;
#if defined(DSPI_CODEC_OWNER)
    switch (codec_dec_tag >= CODEC_OWNER_AAC ? CODEC_NONE : codec_stream_codec(&codec_stream)) {
#else
    switch (codec_stream_codec(&codec_stream)) {
#endif
    case CODEC_AC3:
        out->dialnorm    = codec_dec.ac3.state.dialnorm;
        out->acmod_flags = (uint8_t)(codec_dec.ac3.flags & (A52_CHANNEL_MASK | A52_LFE));
        break;
    case CODEC_DTS:
        out->dialnorm    = codec_dec.dts.dng_db;
        out->acmod_flags = dts_decoder_acmod_flags(&codec_dec.dts);
        break;
    default:
        break;
    }
    out->late_blocks = (uint8_t)(codec_stream.blocks_late > 255 ? 255 : codec_stream.blocks_late);
#endif
}

#if DSPI_CLOCK_DIAG
void spdif_input_get_servo_diag(SpdifServoDiag *out) {
    out->hz_long    = servo_hz_long;
    out->which_long = servo_long_valid;
    out->span_ms    = servo_long_span_ms;
}
#endif
