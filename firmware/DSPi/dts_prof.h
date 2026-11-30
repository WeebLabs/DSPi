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
} DtsProf;

extern DtsProf dts_prof;          // live and bench decodes add here
extern DtsProf dts_prof_bench;    // copy taken at the end of a DTS bench run

void dts_prof_reset(void);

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

#endif

#endif // DTS_PROF_H
