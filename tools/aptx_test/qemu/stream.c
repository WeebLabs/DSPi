// Shared by the host generator and the QEMU target: decodes the records of in.bin and emits the PCM.
// Record: u8 hd, u8 chunk (0 block API, else stream API in chunks of that many bytes), u32 LE length, bytes.
#include "aptx_dec.h"

#include <stddef.h>
#include <stdint.h>

void emit(const void *p, size_t n);

static AptxDec g_dec;
static int32_t g_pcm[2 * 64 * APTX_PAIRS];
// The decoder runs from copies, as in the product: the M33 kernel and tables moved away from their link address.
static uint32_t g_code[4960 / 4];
static uint64_t g_tab[(272 + 624 * 16) / 8];

void run_record(unsigned hd, unsigned chunk, const uint8_t *b, size_t len) {
    unsigned nc, nt;
    aptx_dec_init(&g_dec, hd != 0);
    aptx_dec_place_sizes(hd != 0, &nc, &nt);
    if (nc > sizeof g_code || nt > sizeof g_tab) return;   // the missing record fails the byte compare
    aptx_dec_place(&g_dec, g_code, g_tab);
    if (!chunk) {
        unsigned bs = hd ? APTX_HD_BLOCK : APTX_BLOCK;
        for (size_t i = 0; i + bs <= len; i += bs) {
            aptx_dec_block(&g_dec, b + i, g_pcm);
            emit(g_pcm, APTX_PAIRS * 8);
        }
    } else {
        for (size_t i = 0; i < len;) {
            unsigned c = len - i < chunk ? (unsigned)(len - i) : chunk, used;
            unsigned pairs = aptx_dec_stream(&g_dec, b + i, c, g_pcm, 64 * APTX_PAIRS, &used);
            emit(g_pcm, pairs * 8u);
            i += used;
        }
    }
    emit(&g_dec.st, sizeof g_dec.st);
}

void run_stream(const uint8_t *in, size_t n) {
    size_t p = 0;
    while (p + 6 <= n) {
        size_t len = (size_t)in[p + 2] | (size_t)in[p + 3] << 8 | (size_t)in[p + 4] << 16 | (size_t)in[p + 5] << 24;
        run_record(in[p], in[p + 1], in + p + 6, len);
        p += 6 + len;
    }
}
