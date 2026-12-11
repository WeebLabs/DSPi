// Shared by the host and QEMU sides of m33_check.sh: decodes the records gen.c wrote, emitting each
// frame's result and PCM. Records go through a small ring so the bit reader wraps mid-frame, and output
// runs vary in length so the kernels start mid-block and leave tails.
#include <stddef.h>
#include <stdint.h>

#include "aac_dec.h"

void emit(const void *p, size_t n);

static AacDec s_dec;
static int16_t s_pcm[2 * AAC_FRAME];
static uint8_t s_ring[4096];

void run_stream(const uint8_t *in, size_t n)
{
    static const unsigned runs[] = { 1, 3, 5, 17, 64, 100, 128, 256, 1024 };
    uint32_t seed = 1;
    size_t at = 0;
    uint32_t wp = 0;
    while (at + 4 <= n) {
        unsigned sfi = in[at], chans = in[at + 1], len = in[at + 2] | (unsigned)in[at + 3] << 8;
        at += 4;
        if (len == 0) {   // a new stream
            aac_dec_init(&s_dec, &aac_tables_rom, (uint8_t)sfi, (uint8_t)chans);
            continue;
        }
        if (at + len > n)
            break;
        AacBits b;
        if (len <= sizeof s_ring) {
            for (unsigned i = 0; i < len; i++)
                s_ring[(wp + i) % sizeof s_ring] = in[at + i];
            aac_bits_init(&b, s_ring, sizeof s_ring, wp, len);
            wp = (wp + len + (seed >> 16 & 7u)) % sizeof s_ring;
        } else {
            aac_bits_init(&b, in + at, len, 0, len);
        }
        at += len;
        int32_t r = aac_dec_begin(&s_dec, &b);
        while (r >= 0 && (r = aac_dec_step(&s_dec)) > 0) {
        }
        emit(&r, sizeof r);
        if (r != 0)
            continue;
        for (unsigned pos = 0; pos < AAC_FRAME;) {
            seed = seed * 1103515245u + 12345u;
            unsigned got = aac_dec_output(&s_dec, s_pcm + 2 * pos, runs[(seed >> 16) % 9u]);
            if (!got)
                break;
            pos += got;
        }
        emit(s_pcm, sizeof s_pcm);
    }
}
