/*
 * spdif_input.h — S/PDIF receiver integration for DSPi
 *
 * State machine, audio extraction, clock servo, and status query
 * functions for the pico_spdif_rx library integration.
 */

#ifndef SPDIF_INPUT_H
#define SPDIF_INPUT_H

#include <stdint.h>
#include <stdbool.h>

// SPDIF RX input state machine
typedef enum {
    SPDIF_INPUT_INACTIVE   = 0,   // RX hardware stopped (not selected as input)
    SPDIF_INPUT_ACQUIRING  = 1,   // Waiting for initial signal lock
    SPDIF_INPUT_LOCKED     = 2,   // Receiving and processing audio
    SPDIF_INPUT_RELOCKING  = 3,   // Signal lost, waiting for re-lock
} SpdifInputState;

// SPDIF RX status packet (returned by REQ_GET_SPDIF_RX_STATUS, 16 bytes)
typedef struct __attribute__((packed)) {
    uint8_t  state;              // SpdifInputState enum
    uint8_t  input_source;       // Current active InputSource enum
    uint8_t  lock_count;         // Number of successful locks since activation
    uint8_t  loss_count;         // Number of lock losses since activation
    uint32_t sample_rate;        // Detected sample rate in Hz (0 if not locked)
    uint32_t parity_errors;      // Cumulative parity error count
    uint16_t fifo_fill_pct;      // RX FIFO fill percentage (0-100)
    uint16_t reserved;
} SpdifRxStatusPacket;           // 16 bytes

// Initialize SPDIF RX subsystem (called once at boot, no HW claimed)
void spdif_input_init(void);

// Start SPDIF RX hardware (called when switching to SPDIF input)
void spdif_input_start(void);

// Stop SPDIF RX hardware (called when switching away from SPDIF input)
void spdif_input_stop(void);

// Main-loop poll: check lock/unlock events, read FIFO, feed pipeline.
// Returns number of stereo samples processed (0 if no data).
uint32_t spdif_input_poll(void);

// Clock servo: trim the soft VCXO to track the SPDIF input clock.
// Called from main loop after spdif_input_poll().
void spdif_input_update_clock_servo(void);

// Get current SPDIF input state
SpdifInputState spdif_input_get_state(void);

// Get detected sample rate (0 if not locked)
uint32_t spdif_input_get_sample_rate(void);

// Get status packet for vendor command response (0xE2)
void spdif_input_get_status(SpdifRxStatusPacket *out);

// Get IEC 60958 channel status bytes for vendor command response (0xE3)
// out must point to at least 24 bytes
void spdif_input_get_channel_status(uint8_t *out_24_bytes);

// IEC 61937 bitstream status (REQ_GET_SPDIF_BITSTREAM_STATUS 0xCF, 16 bytes).
// A detected burst, a raw DTS CD sync or the channel-status non-audio bit
// zero-fills the input so a bitstream never plays as full-scale noise; see
// iec61937.h.
#define SPDIF_BS_FLAG_NON_AUDIO   0x01   // channel status byte 0 bit 1 set
#define SPDIF_BS_FLAG_PC_ERROR    0x02   // last burst's Pc error flag set
#define SPDIF_BS_FLAG_DECODING    0x04   // AC-3 or DTS decode feeds inputs 0-5 (RP2350)
typedef struct __attribute__((packed)) {
    uint8_t  format;        // IEC61937_FORMAT_* (0 = PCM)
    uint8_t  data_type;     // Pc bits 4:0 of the last burst, 0xFF = none (also raw DTS CD)
    uint8_t  muted;         // 1 while the input is zero-filled (bitstream, not decoding)
    uint8_t  flags;         // SPDIF_BS_FLAG_*
    uint16_t burst_length;  // Pd of the last burst (bits, AC-3 and DTS core alike); DTS CD 16384
    uint16_t burst_period;  // frames between the last two preambles or DTS CD syncs (0 = unknown)
    uint32_t burst_count;   // preambles and confirmed DTS CD syncs seen since the last lock
    uint8_t  decode_cpu_pct;// AC-3 or DTS decode busy time, percent of one core (1 s window)
    uint8_t  dialnorm;      // AC-3 dialnorm field (0-31, means -dialnorm dB; 0 = -31);
                            // DTS: dialogue normalisation attenuation in dB (0-31)
    uint8_t  acmod_flags;   // a52 output flags: channel mode | 0x10 when LFE present (DTS too)
    uint8_t  late_blocks;   // blocks decoded after their slot, either codec (saturating)
} SpdifBitstreamStatus;     // 16 bytes

void spdif_input_get_bitstream_status(SpdifBitstreamStatus *out);

// True while decoded AC-3 or DTS feeds the pipeline (six inputs).  Read from
// the RAM-resident pipeline, so it is a plain variable, not a function.
#if PICO_RP2350
extern volatile bool spdif_decode_active;
#else
#define spdif_decode_active false
#endif

// Main-loop service after spdif_input_poll(): samples the non-audio bit and
// pushes NOTIFY_EVT_SPDIF_FORMAT on change.  Flash-resident; see the .c.
void spdif_input_bitstream_service(void);

// Called by main loop when lock event fires and rate differs from current
// Returns true if rate change was needed
bool spdif_input_check_rate_change(void);

#include "config.h"
#if DSPI_CLOCK_DIAG
// Rate-estimator internals for the CLKDIAG dump (no getter existed for the
// servo statics).  which_long is true when the long-window count-based rate
// is in use, false while the IIR bridge estimate covers the first ~1 s.
typedef struct {
    float    hz_long;      // count-based long-window rate estimate
    float    hz_smooth;    // IIR bridge estimate
    bool     which_long;   // true = hz_long applied, false = hz_smooth
    uint32_t span_ms;      // long-window anchor span in ms
} SpdifServoDiag;

void spdif_input_get_servo_diag(SpdifServoDiag *out);
#endif // DSPI_CLOCK_DIAG

#endif // SPDIF_INPUT_H
