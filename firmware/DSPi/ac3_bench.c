/*
 * ac3_bench.c; on-device AC-3 and DTS core decode bench.  See ac3_bench.h.
 */

#include "ac3_bench.h"
#include "codec_stream.h"   // CodecDecoder, the union the firmware decodes with
#include "ac3_bench_frames.h"
#include "dts_bench_frames.h"
#include "dts_prof.h"
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include <string.h>

static Ac3BenchResult result;
static volatile uint32_t requested_passes = 0;
static volatile uint8_t requested_codec = 0;

// Frames are copied out of flash first: in production the deframer hands
// the decoder a RAM buffer, and XIP reads would distort the timing.
static uint8_t frame_buf[AC3_MAX_FRAME_BYTES + 4] __attribute__((aligned(4)));
static CodecDecoder dec;
static DtsAdpcmHistory dts_adpcm;   // the firmware keeps this in the capture arena
static DecodeBlock bench_block __attribute__((aligned(16)));

_Static_assert(DTS_MAX_FRAME_BYTES <= AC3_MAX_FRAME_BYTES, "frame_buf holds either codec");

static uint32_t fnv1a(uint32_t h, const void *p, size_t n) {
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h;
}

void ac3_bench_request(uint32_t passes, uint8_t codec) {
    requested_codec = codec;
    requested_passes = passes ? passes : 10;
    result.state = 1;
}

void ac3_bench_get(Ac3BenchResult *out) {
    memcpy(out, &result, sizeof(*out));
}

// A live run waits here for the stream layer's next CRC-checked frame.
static volatile uint8_t grab_want, grab_have;
static uint32_t grab_len;

void ac3_bench_grab(const uint8_t *buf, uint32_t len) {
    if (!grab_want || len > sizeof(frame_buf)) return;
    memcpy(frame_buf, buf, len);
    grab_len = len;
    grab_want = 0;
    grab_have = 1;
}

void ac3_bench_service(void) {
    uint32_t passes = requested_passes;
    if (!passes) return;
    bool live = requested_codec == AC3_BENCH_CODEC_AC3_LIVE;
    if (live && !grab_have) { grab_want = 1; return; }
    requested_passes = 0;
    grab_have = 0;
    bool dts = requested_codec == AC3_BENCH_CODEC_DTS;

    memset(&result, 0, sizeof(result));
    result.state = 1;
    result.codec = requested_codec;
    result.blocks_per_frame = dts ? DTS_BLOCKS_PER_FRAME : AC3_BLOCKS_PER_FRAME;
    result.frame_samples = dts ? DTS_FRAME_SAMPLES : AC3_FRAME_SAMPLES;
    // 1 = kernels, 2 = kernels + block parser (AC-3) or header parsers (DTS)
    result.ram_hot = dts ? DSPI_DTS_RAM_HOT : DSPI_AC3_RAM_HOT;
    result.frame_count = live ? 1 : dts ? DTS_BENCH_FRAME_COUNT : AC3_BENCH_FRAME_COUNT;
    result.passes = passes;
    result.expected = live ? 0 : dts ? DTS_BENCH_CHECKSUM : AC3_BENCH_CHECKSUM;
    result.sys_clk_hz = clock_get_hz(clk_sys);
    result.min_frame_us = 0xFFFFFFFFu;

    // The checksum covers the interleaved DSPi-ordered output exactly as
    // tools/ac3_test/ac3_test.c and tools/dts_test/dts_test.c compute it, one
    // pass only (decoder history makes later passes differ from the host's).
    static float inter[DECODE_BLOCK_SAMPLES * DECODE_CH_COUNT];
    uint32_t sum = 2166136261u;
    static uint32_t frame_min[16];
    _Static_assert(DTS_BENCH_FRAME_COUNT <= 16 && AC3_BENCH_FRAME_COUNT <= 16, "frame_min");
    dts_prof_reset();
    for (int f = 0; f < 16; f++) frame_min[f] = 0xFFFFFFFFu;

    uint32_t t_run0 = time_us_32();
    for (uint32_t p = 0; p < passes; p++) {
        if (dts) dts_decoder_init(&dec.dts, &dts_adpcm);
        else ac3_decoder_init(&dec.ac3);
        const uint8_t *src = dts ? dts_bench_frames : ac3_bench_frames;
        bool checksum_pass = (p == 0);
        for (int f = 0; f < result.frame_count; f++) {
            if (!live) {
                uint32_t len = dts ? dts_bench_frame_len[f] : ac3_bench_frame_len[f];
                memcpy(frame_buf, src, len);
                src += len;
            }

            DTS_PROF_IRQ_HOOK(1);
            DTS_PROF_XIP_CLEAR();
            uint32_t c0 = dts_prof_now();
            uint32_t t0 = time_us_32();
            int bad;
            if (dts) {
                DtsFrameInfo info;   // the stream layer validates the header first
                DTS_PROF_T(t_check);
                bad = dts_decoder_frame_info(frame_buf, &info) == 0;
                DTS_PROF_ADD(DTS_PROF_STREAM_CHECK, t_check, 1);
                bad = bad || dts_decoder_frame_begin(&dec.dts, frame_buf);
            } else {
                AC3_PROF_VMARK(m);
                bad = ac3_decoder_frame_begin(&dec.ac3, frame_buf);
                AC3_PROF_VLAP(m, AC3_PROF_FRAME, 1);
            }
            if (bad) { DTS_PROF_IRQ_HOOK(0); result.errors++; continue; }
            uint32_t t1 = time_us_32();
            result.header_us += t1 - t0;
            for (int b = 0; b < result.blocks_per_frame; b++) {
                uint32_t tb = time_us_32();
                AC3_PROF_VMARK(mb);
                int err = dts ? dts_decoder_block(&dec.dts, &bench_block)
                              : ac3_decoder_block(&dec.ac3, &bench_block);
                if (!dts) AC3_PROF_VLAP(mb, AC3_PROF_BLOCK, 1);
                if (err) { result.errors++; break; }
                result.block_us += time_us_32() - tb;
                if (checksum_pass && !live) {
                    for (int ch = 0; ch < DECODE_CH_COUNT; ch++) {
                        int row = dts ? dts_decoder_channel_row(&dec.dts, ch)
                                      : ac3_decoder_channel_row(&dec.ac3, ch);
                        for (int i = 0; i < DECODE_BLOCK_SAMPLES; i++)
                            inter[i * DECODE_CH_COUNT + ch] = row < 0 ? 0.0f : bench_block[row][i];
                    }
                    sum = fnv1a(sum, inter, sizeof(inter));
                }
            }
            uint32_t frame_us = time_us_32() - t0;
            uint32_t frame_cyc = dts_prof_now() - c0;
            DTS_PROF_IRQ_HOOK(0);
            if (p > 0) {
                dts_prof.bench_frame_cycles += frame_cyc;
                dts_prof.bench_frames++;
                if (frame_cyc < frame_min[f]) frame_min[f] = frame_cyc;
            }
            if (frame_us < result.min_frame_us) result.min_frame_us = frame_us;
            if (frame_us > result.max_frame_us) result.max_frame_us = frame_us;
        }
    }
    result.total_us = time_us_32() - t_run0;
    for (int f = 0; f < 16; f++)
        if (frame_min[f] != 0xFFFFFFFFu) dts_prof.bench_min_sum += frame_min[f];
    dts_prof_bench = dts_prof;
    result.checksum = sum;
    result.checksum_ok = (sum == result.expected) ? 1 : 0;
    result.state = 2;
}
