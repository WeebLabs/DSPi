/*
 * input_capture_arena.h; shared storage for the input capture buffers.
 *
 * The SPDIF RX FIFO, the I2S RX rings, the ADAT RX ring and the USB packet
 * ring's slots are mutually exclusive (one input source runs at a time), so
 * they overlay one arena.
 * See Documentation/current_architecture.md "Input Capture Arena" for the
 * ownership invariant and the per-platform sizes.
 */

#ifndef INPUT_CAPTURE_ARENA_H
#define INPUT_CAPTURE_ARENA_H

#include <stdint.h>
#include "pico.h"
#include "usb_audio_ring.h"

// Geometry mirrors the owning modules' own ring constants; each module
// static-asserts its constants against these, so a size change there breaks
// the build instead of silently truncating a member.
#if PICO_RP2350
#define INPUT_ARENA_ALIGN        8192u
#define INPUT_ARENA_ADAT_WORDS   2048u
#define INPUT_ARENA_I2S_PAIRS    4u
#define INPUT_ARENA_I2S_WORDS    2048u
#else
#define INPUT_ARENA_ALIGN        4096u
#define INPUT_ARENA_I2S_PAIRS    1u
#define INPUT_ARENA_I2S_WORDS    1024u
#if defined(DSPI_RADIO)
// Radio builds: one more alignment step for the Bluetooth playout ring (200 ms) and the AirPlay ring.
#define INPUT_ARENA_WIRELESS_BYTES 16384u
#endif
#endif
#define INPUT_ARENA_SPDIF_WORDS  3072u
#if PICO_RP2350
// AC-3 and DTS decode (codec_stream.c static-asserts these against its own
// sizes): two frame slots sized for AC-3 at 44.1 kHz with the bit reader's
// 4-byte slack, the DTS ADPCM history (5 x 32 x 4 floats), and two planar
// decoded blocks of six 256-sample rows that the decoders write in place.
#define INPUT_ARENA_CODEC_FRAME_BYTES   2792u
#define INPUT_ARENA_CODEC_BLOCKS        2u
#define INPUT_ARENA_CODEC_BLOCK_ROWS    6u
#define INPUT_ARENA_CODEC_BLOCK_SAMPLES 256u
#endif

// S/PDIF member: the receiver FIFO first (it carries the DMA alignment),
// then, on RP2350, the decoders' buffers, which only exist while the S/PDIF
// receiver owns the arena.  32,720 B on RP2350, within the I2S member.
typedef struct {
    uint32_t fifo[INPUT_ARENA_SPDIF_WORDS];
#if PICO_RP2350
    uint8_t  codec_frames[2][INPUT_ARENA_CODEC_FRAME_BYTES] __attribute__((aligned(4)));
    float    dts_adpcm[5][32][4];
    float    codec_blocks[INPUT_ARENA_CODEC_BLOCKS][INPUT_ARENA_CODEC_BLOCK_ROWS]
                         [INPUT_ARENA_CODEC_BLOCK_SAMPLES];
#endif
} InputArenaSpdif;
#if PICO_RP2350
// The decoder buffers must not grow the arena past the I2S member.
_Static_assert(sizeof(InputArenaSpdif) <= 32768u, "S/PDIF arena member over 32 KB");
#endif

// Alignment is the largest DMA write-wrap requirement of any member.  Each
// I2S row is its own wrap region, so row bytes == arena alignment is what
// keeps every row self-aligned; do not shrink a row without re-checking it.
typedef union {
#if PICO_RP2350
    uint32_t adat_ring[INPUT_ARENA_ADAT_WORDS];
#endif
    uint32_t i2s_ring[INPUT_ARENA_I2S_PAIRS][INPUT_ARENA_I2S_WORDS];
    InputArenaSpdif spdif;
    usb_audio_slot_t usb_slots[USB_RING_SLOTS];
#ifdef INPUT_ARENA_WIRELESS_BYTES
    uint8_t wireless[INPUT_ARENA_WIRELESS_BYTES];   // sizes the arena only; the leases index it by offset
#endif
} __attribute__((aligned(INPUT_ARENA_ALIGN))) InputCaptureArena;
_Static_assert(sizeof(((InputCaptureArena *)0)->usb_slots) <= sizeof(InputArenaSpdif),
               "USB ring slots must not grow the arena");
#ifdef INPUT_ARENA_WIRELESS_BYTES
_Static_assert(sizeof(InputCaptureArena) == INPUT_ARENA_WIRELESS_BYTES, "radio arena size");
#endif

extern InputCaptureArena input_capture_arena;

typedef enum {
    INPUT_ARENA_FREE = 0,
    INPUT_ARENA_SPDIF,
    INPUT_ARENA_I2S,
    INPUT_ARENA_ADAT,
    INPUT_ARENA_USB,
    INPUT_ARENA_WIRELESS,   // Bluetooth playout (bt_audio.c) while Bluetooth is the input
} InputArenaOwner;

// Claim panics unless the arena is free or already held by the same owner:
// two live receivers would write the same bytes.  Release by a non-owner is
// a no-op.  USB owns it exactly while it is the active source (boot included).
void input_arena_claim(InputArenaOwner owner);
void input_arena_release(InputArenaOwner owner);
InputArenaOwner input_arena_get_owner(void);

#endif // INPUT_CAPTURE_ARENA_H
