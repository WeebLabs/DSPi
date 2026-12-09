// Decodes a record stream (op, little-endian length, frame) and emits every result. Built on the
// host for the C path and under QEMU for the kernels; op bit 0 resets, bit 1 is PCM16, bit 2 skips block 0.
#include "sbc_dec.h"

#include <stddef.h>
#include <stdint.h>

void emit(const void *p, size_t n);

static SbcDec g_d;

void run_stream(const uint8_t *in, size_t n) {
    for (size_t pos = 0; pos + 3 <= n;) {
        uint8_t op = in[pos];
        uint16_t len = (uint16_t)(in[pos + 1] | (in[pos + 2] << 8));
        const uint8_t *fr = in + pos + 3;
        pos += 3u + len;
        if (op & 1) sbc_dec_reset(&g_d);
        int32_t r = sbc_dec_begin(&g_d, fr, len);
        emit(&r, 4);
        if (r < 0) continue;
        if (op & 4) sbc_dec_skip_block(&g_d);
        if (op & 2) {
            int16_t lr[16];
            while (sbc_dec_block16(&g_d, lr)) emit(lr, 4u * g_d.h.subbands);
        } else {
            int32_t a[8], b[8];
            while (sbc_dec_block(&g_d, a, b)) {
                emit(a, 4u * g_d.h.subbands);
                if (g_d.h.channels == 2) emit(b, 4u * g_d.h.subbands);
            }
        }
    }
}
