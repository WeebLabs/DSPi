/*
 * dts_prof.h: per-stage DWT cycle accounting of the DTS core decode and its
 * stream layer (DSPI_AC3_BENCH builds, RP2350).  Read through DIAG.DTS_PROF;
 * without the bench option every macro is empty and the decoder is unchanged.
 */
#ifndef DTS_PROF_H
#define DTS_PROF_H

#include <stdint.h>

// Stage numbers are the wValue of DIAG.DTS_PROF; keep the host tool in step.
enum {
    DTS_PROF_STREAM_CHECK,   // header validated against the burst (frame info)
    DTS_PROF_FRAME_HEADER,   // dts_decoder_frame_begin: frame and audio coding headers
    DTS_PROF_SUBFRAME_HDR,   // side information: allocation, scale factors, VQ, LFE bytes
    DTS_PROF_EXT_HUFF,       // subband samples, Huffman (units: subbands)
    DTS_PROF_EXT_BLOCK,      // subband samples, block code
    DTS_PROF_EXT_RAW,        // subband samples, abits > 7 fixed width
    DTS_PROF_EXT_ZERO,       // abits 0
    DTS_PROF_DEQUANT,        // step size times scale factor (units: subbands)
    DTS_PROF_ADPCM,          // inverse ADPCM (units: predicted subbands)
    DTS_PROF_VQ,             // high-frequency VQ (units: VQ subbands)
    DTS_PROF_DSYNC,          // DSYNC check
    DTS_PROF_JOINT,          // joint intensity copies (units: subbands)
    DTS_PROF_PRED_HIST,      // ADPCM history backup
    DTS_PROF_QMF_PAIR,       // QMF input pairing (units: 32-sample steps)
    DTS_PROF_QMF_DCT,        // QMF cosine modulation: DCT-IV and DCT-III
    DTS_PROF_QMF_HIST,       // QMF history store
    DTS_PROF_QMF_FIR,        // QMF 512-tap FIR
    DTS_PROF_LFE,            // LFE interpolation
    DTS_PROF_SUBFRAME_FTR,   // subframe footer
    DTS_PROF_SUMDIFF,        // sum/difference butterflies
    DTS_PROF_OUTPUT,         // unused rows zeroed, output gain
    DTS_PROF_BLOCK,          // dts_decoder_block, inclusive
    DTS_PROF_DECODE_DUE,     // codec_stream_decode_due calls that decoded (units: blocks)
    DTS_PROF_DECODE_IDLE,    // codec_stream_decode_due calls that decoded nothing
    DTS_PROF_DRAIN,          // codec_stream_drain (units: frames)
    DTS_PROF_CAPTURE,        // poll's receive loop while decoding: detector, capture, masked PCM
    AC3_PROF_CHECK,          // stream layer: byte order fix and syncinfo
    AC3_PROF_CRC,            // a52_crc over the frame
    AC3_PROF_FRAME,          // ac3_decoder_frame_begin: a52_frame, DRC and dialnorm setup
    AC3_PROF_SIDE,           // block side info up to the exponents (blksw, dynrng, coupling, rematrix flags)
    AC3_PROF_EXP,            // parse_exponents (units: exponent sets)
    AC3_PROF_BA_PARAMS,      // bit allocation and delta fields, skip field
    AC3_PROF_BITALLOC,       // a52_bit_allocate (units: calls)
    AC3_PROF_DMIX_COEFF,     // a52_downmix_coeff
    AC3_PROF_MANT,           // coeff_get, full-bandwidth channels (units: channels)
    AC3_PROF_CPL,            // coeff_get_coupling
    AC3_PROF_ZERO,           // zero fill above each channel's end mantissa
    AC3_PROF_REMAT,          // rematrixing (2/0 only)
    AC3_PROF_LFE,            // LFE mantissas, zero fill and IMDCT
    AC3_PROF_IMDCT,          // full-bandwidth IMDCTs and a52_downmix (units: transforms)
    AC3_PROF_IMDCT_PRE,      // nested in LFE and IMDCT: 512-point pre-twiddle (units: transforms)
    AC3_PROF_IMDCT_FFT,      // nested: 128-point complex IFFT
    AC3_PROF_IMDCT_POST,     // nested: post-twiddle, window, overlap-add
    AC3_PROF_IMDCT_256,      // nested: whole 256-point transform (transient blocks)
    AC3_PROF_BLOCK,          // ac3_decoder_block, inclusive
    AC3_PROF_ROWMAP,         // stream layer: channel row map after each block
    DTS_PROF_STAGES
};

#if defined(DSPI_AC3_BENCH) && PICO_RP2350

#include "hardware/structs/m33.h"
#include "hardware/structs/xip.h"

// min and max are of single accumulations (one block, one channel's steps, one call).
typedef struct {
    uint64_t cycles;
    uint32_t calls;
    uint32_t units;
    uint32_t min;
    uint32_t max;
    uint64_t irq;                 // handler cycles inside (AC-3 laps and windows only)
    uint32_t xacc, xhit;          // XIP cache deltas inside (AC-3 laps only)
} DtsProfStage;

// XIP cache counter deltas over three windows; both cores and DMA count.
enum { DTS_PROF_XIP_BEGIN, DTS_PROF_XIP_BLOCK, DTS_PROF_XIP_DUE, DTS_PROF_XIP_WINDOWS };

typedef struct {
    DtsProfStage st[DTS_PROF_STAGES];
    uint32_t xip_acc[DTS_PROF_XIP_WINDOWS];
    uint32_t xip_hit[DTS_PROF_XIP_WINDOWS];
    uint32_t meter_busy_us;       // what decode_cpu_pct summed over the same span
    // DTS bench only, passes after the first: frame cycles, frames, and the sum
    // over frame indexes of each one's fastest pass (an interrupt-free bound).
    uint64_t bench_frame_cycles;
    uint32_t bench_frames;
    uint32_t bench_min_sum;
    uint64_t irq_cyc;             // handler cycles inside decode windows (outermost only)
    uint32_t irq_n;
    uint32_t vec_cyc[16 + 52];    // per exception number, inclusive of nesting
    uint32_t vec_n[16 + 52];
} DtsProf;

extern DtsProf dts_prof;          // live and bench decodes add here
extern DtsProf dts_prof_bench;    // copy taken at the end of a DTS bench run

void dts_prof_reset(void);

// Handler time: while hooked, core 0's VTOR points at a table of timing
// trampolines; nothing may install a handler in between (see dts_prof.c).
extern volatile uint32_t dts_prof_irq_total;
void dts_prof_irq_hook(int on);

typedef struct { uint32_t t, irq, xa, xh; } DtsProfMark;
extern DtsProfMark ac3_prof_m, ac3_prof_mi;
void ac3_prof_mark(DtsProfMark *m);
void ac3_prof_lap(DtsProfMark *m, int s, uint32_t n);

static inline __attribute__((always_inline)) uint32_t dts_prof_now(void) {
    return m33_hw->dwt_cyccnt;
}

static inline __attribute__((always_inline)) void dts_prof_add(int s, uint32_t cyc, uint32_t n) {
    DtsProfStage *p = &dts_prof.st[s];
    p->cycles += cyc;
    p->calls++;
    p->units += n;
    if (cyc < p->min) p->min = cyc;
    if (cyc > p->max) p->max = cyc;
}

// The counters saturate, so only an outermost window clears them.
static inline __attribute__((always_inline)) void dts_prof_xip_clear(void) {
    xip_ctrl_hw->ctr_acc = 0;
    xip_ctrl_hw->ctr_hit = 0;
}

#define DTS_PROF_T(t)            uint32_t t = dts_prof_now()
#define DTS_PROF_ADD(s, t, n)    dts_prof_add((s), dts_prof_now() - (t), (n))
// Local accumulation for per-subband stages, flushed once per block.
#define DTS_PROF_LOCAL           uint32_t _dpc[DTS_PROF_STAGES] = { 0 }, _dpn[DTS_PROF_STAGES] = { 0 }; \
                                 uint32_t _dpt = dts_prof_now()
#define DTS_PROF_MARK()          (_dpt = dts_prof_now())
#define DTS_PROF_LAP(s, n)       do { uint32_t _x = dts_prof_now(); _dpc[s] += _x - _dpt; \
                                      _dpn[s] += (n); _dpt = _x; } while (0)
#define DTS_PROF_FLUSH_ALL()     do { for (int _s = 0; _s < DTS_PROF_STAGES; _s++) \
                                          if (_dpn[_s] || _dpc[_s]) dts_prof_add(_s, _dpc[_s], _dpn[_s]); \
                                 } while (0)
#define DTS_PROF_XIP_T(w)        uint32_t _xa##w = xip_ctrl_hw->ctr_acc, _xh##w = xip_ctrl_hw->ctr_hit
#define DTS_PROF_XIP_ADD(w)      do { dts_prof.xip_acc[w] += xip_ctrl_hw->ctr_acc - _xa##w; \
                                      dts_prof.xip_hit[w] += xip_ctrl_hw->ctr_hit - _xh##w; } while (0)
#define DTS_PROF_XIP_CLEAR()     dts_prof_xip_clear()
#define DTS_PROF_METER(us)       (dts_prof.meter_busy_us += (us))
#define DTS_PROF_IRQ_HOOK(on)    dts_prof_irq_hook(on)
// AC-3 laps: an out-of-line RAM call, so flash-resident callers grow little.
#define AC3_PROF_MARK()          ac3_prof_mark(&ac3_prof_m)
#define AC3_PROF_LAP(s, n)       ac3_prof_lap(&ac3_prof_m, (s), (n))
#define AC3_PROF_IMARK()         ac3_prof_mark(&ac3_prof_mi)
#define AC3_PROF_ILAP(s, n)      ac3_prof_lap(&ac3_prof_mi, (s), (n))
#define AC3_PROF_VMARK(v)        DtsProfMark v; ac3_prof_mark(&v)
#define AC3_PROF_VLAP(v, s, n)   ac3_prof_lap(&v, (s), (n))

#else

#define DTS_PROF_T(t)            do { } while (0)
#define DTS_PROF_ADD(s, t, n)    do { } while (0)
#define DTS_PROF_LOCAL           do { } while (0)
#define DTS_PROF_MARK()          do { } while (0)
#define DTS_PROF_LAP(s, n)       do { } while (0)
#define DTS_PROF_FLUSH_ALL()     do { } while (0)
#define DTS_PROF_XIP_T(w)        do { } while (0)
#define DTS_PROF_XIP_ADD(w)      do { } while (0)
#define DTS_PROF_XIP_CLEAR()     do { } while (0)
#define DTS_PROF_METER(us)       do { } while (0)
#define DTS_PROF_IRQ_HOOK(on)    do { } while (0)
#define AC3_PROF_MARK()          do { } while (0)
#define AC3_PROF_LAP(s, n)       do { } while (0)
#define AC3_PROF_IMARK()         do { } while (0)
#define AC3_PROF_ILAP(s, n)      do { } while (0)
#define AC3_PROF_VMARK(v)        do { } while (0)
#define AC3_PROF_VLAP(v, s, n)   do { } while (0)

#endif

#endif // DTS_PROF_H
