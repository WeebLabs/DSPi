/*
 * handover_test.c: the CodecDecoder union handed between the S/PDIF AC-3 and DTS decoders and the
 * Bluetooth AAC tables, in both directions (bluetooth_aac_plan.md 4.4, Phase 2 hand-over gate).
 * Each decode after a hand-over must equal the same decode from a clean union, bit for bit.
 *   handover_test <bench.ac3> <ac3 .sum> <bench.dts> <dts .sum> <ADTS .aac>
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "codec_stream.h"
#include "radio/aac_dec.h"

static int failures;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

typedef struct { uint8_t *data; size_t len; } Blob;

static Blob slurp(const char *path)
{
    Blob b = { 0 };
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    fseek(f, 0, SEEK_END);
    b.len = (size_t)ftell(f);
    fseek(f, 0, SEEK_SET);
    b.data = calloc(1, b.len + 16);
    if (fread(b.data, 1, b.len, f) != b.len) exit(2);
    fclose(f);
    return b;
}

static uint32_t sum_file(const char *path)
{
    Blob b = slurp(path);
    uint32_t v = (uint32_t)strtoul((const char *)b.data, NULL, 16);
    free(b.data);
    return v;
}

static uint32_t fnv1a(uint32_t h, const void *p, size_t n)
{
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h;
}

static CodecDecoder u;            // codec_dec as spdif_input.c holds it
static DtsAdpcmHistory adpcm;
static uint8_t owner = CODEC_OWNER_NONE;   // spdif_input.c codec_dec_tag, with its claim rule

static bool claim(uint8_t want) { if (!codec_owner_may_claim(owner, want)) return false; owner = want; return true; }
static void release(uint8_t who) { if (owner == who) owner = CODEC_OWNER_NONE; }

// The S/PDIF path as codec_stream.c runs it: a codec change or a stream init clears dec_codec,
// and the next frame initialises its decoder. Checksum as ac3_bench.c and the .sum files compute it.
static uint32_t spdif_decode(const Blob *v, int codec)
{
    static CodecStream cs;
    static uint8_t frames[CODEC_STREAM_SLOTS][CODEC_STREAM_FRAME_BYTES];
    static DecodeBlock blocks[CODEC_STREAM_BLOCKS], blk;
    static uint8_t buf[CODEC_STREAM_FRAME_BYTES + 8];
    static float inter[DECODE_BLOCK_SAMPLES * DECODE_CH_COUNT];
    codec_stream_init(&cs, frames, blocks, &u, &adpcm);
    CHECK(cs.dec_codec == CODEC_NONE, "a stream start must leave the decoder to be initialised");
    CHECK(claim((uint8_t)codec), "S/PDIF claim %d refused while owner %u", codec, owner);
    if (codec == CODEC_AC3) ac3_decoder_init(&u.ac3);
    else dts_decoder_init(&u.dts, &adpcm);
    uint32_t h = 2166136261u;
    size_t pos = 0;
    while (pos + 16 <= v->len) {
        int n, flags, sr, br;
        DtsFrameInfo fi;
        n = codec == CODEC_AC3 ? ac3_decoder_frame_info(v->data + pos, &flags, &sr, &br) : dts_decoder_frame_info(v->data + pos, &fi);
        if (n <= 0 || pos + (size_t)n > v->len || (size_t)n > sizeof buf) break;
        memset(buf, 0, sizeof buf);
        memcpy(buf, v->data + pos, (size_t)n);
        pos += (size_t)n;
        int bad = codec == CODEC_AC3 ? ac3_decoder_frame_begin(&u.ac3, buf) : dts_decoder_frame_begin(&u.dts, buf);
        CHECK(!bad, "codec %d frame begin failed", codec);
        if (bad) break;
        int bpf = codec == CODEC_AC3 ? AC3_BLOCKS_PER_FRAME : DTS_BLOCKS_PER_FRAME;
        for (int b = 0; b < bpf; b++) {
            int err = codec == CODEC_AC3 ? ac3_decoder_block(&u.ac3, (Ac3Block *)&blk) : dts_decoder_block(&u.dts, (DtsBlock *)&blk);
            CHECK(!err, "codec %d block failed", codec);
            for (int ch = 0; ch < DECODE_CH_COUNT; ch++) {
                int row = codec == CODEC_AC3 ? ac3_decoder_channel_row(&u.ac3, ch) : dts_decoder_channel_row(&u.dts, ch);
                for (int i = 0; i < DECODE_BLOCK_SAMPLES; i++)
                    inter[i * DECODE_CH_COUNT + ch] = row < 0 ? 0.0f : blk[row][i];
            }
            h = fnv1a(h, inter, sizeof inter);
        }
    }
    release(CODEC_OWNER_AC3);   // spdif_input.c stop releases both
    release(CODEC_OWNER_DTS);
    return h;
}

// The Bluetooth path: tables copied into the union at stream start (bt_aac_setup), then the frames
// decoded stepwise and output in 64-pair runs as the playout does. t is NULL for the union.
static uint32_t aac_decode(const Blob *v, const AacTables *t)
{
    static AacDec d;
    static int16_t pcm[2 * AAC_FRAME];
    if (!t) {
        CHECK(claim(CODEC_OWNER_AAC), "AAC claim refused while owner %u", owner);
        memcpy(&u.aac, &aac_tables_rom, sizeof u.aac);
        t = &u.aac;
    }
    const uint8_t *p = v->data;
    unsigned sfi = (p[2] >> 2) & 15u, chans = ((p[2] & 1u) << 2) | (p[3] >> 6);
    aac_dec_init(&d, t, (uint8_t)sfi, (uint8_t)chans);
    uint32_t h = 2166136261u;
    unsigned frames = 0;
    for (size_t pos = 0; pos + 7 <= v->len;) {
        unsigned hdr = (p[pos + 1] & 1u) ? 7u : 9u;
        unsigned flen = ((p[pos + 3] & 3u) << 11) | ((unsigned)p[pos + 4] << 3) | (p[pos + 5] >> 5);
        if (p[pos] != 0xFF || flen <= hdr || pos + flen > v->len) break;
        AacBits b;
        aac_bits_init(&b, p + pos + hdr, flen - hdr, 0, flen - hdr);
        int r = aac_dec_begin(&d, &b);
        while (r >= 0 && (r = aac_dec_step(&d)) > 0) {
        }
        CHECK(r == 0, "AAC frame %u failed (%d)", frames, r);
        for (unsigned k = 0; k < AAC_FRAME; k += 64)
            aac_dec_output(&d, pcm + 2 * k, 64);
        h = fnv1a(h, pcm, sizeof pcm);
        frames++;
        pos += flen;
    }
    CHECK(frames > 100, "AAC vector decoded only %u frames", frames);
    if (t == &u.aac) release(CODEC_OWNER_AAC);
    return h;
}

int main(int argc, char **argv)
{
    if (argc != 6) {
        fprintf(stderr, "usage: %s bench.ac3 ac3.sum bench.dts dts.sum vector.aac\n", argv[0]);
        return 2;
    }
    Blob ac3 = slurp(argv[1]), dts = slurp(argv[3]), aac = slurp(argv[5]);
    uint32_t ac3_want = sum_file(argv[2]), dts_want = sum_file(argv[4]);
    static AacTables own;
    memcpy(&own, &aac_tables_rom, sizeof own);
    uint32_t aac_want = aac_decode(&aac, &own);

    // Clean union first: the references must be the committed device checksums.
    CHECK(spdif_decode(&ac3, CODEC_AC3) == ac3_want, "AC-3 from a clean union");
    memset(&u, 0, sizeof u);
    CHECK(spdif_decode(&dts, CODEC_DTS) == dts_want, "DTS from a clean union");

    // S/PDIF to Bluetooth: the AAC tables over whatever AC-3 or DTS left.
    CHECK(aac_decode(&aac, NULL) == aac_want, "AAC after DTS");
    CHECK(spdif_decode(&ac3, CODEC_AC3) == ac3_want, "AC-3 after AAC");
    CHECK(aac_decode(&aac, NULL) == aac_want, "AAC after AC-3");
    CHECK(spdif_decode(&dts, CODEC_DTS) == dts_want, "DTS after AAC");
    CHECK(spdif_decode(&dts, CODEC_DTS) == dts_want, "DTS after DTS");

    // DTS caches its filter tables behind a loaded flag inside the union: a stale flag over the AAC
    // tables would skip the reload, so the flags are forced to each value before the next DTS start.
    for (uint8_t q = 0; q <= 2; q++) {
        for (uint8_t l = 0; l <= 2; l++) {
            aac_decode(&aac, NULL);
            u.dts.state.qmf_fir_loaded = q;
            u.dts.state.lfe_fir_loaded = l;
            CHECK(spdif_decode(&dts, CODEC_DTS) == dts_want, "DTS after AAC with loaded flags %u %u", q, l);
        }
    }
    memset(&u, 0xA5, sizeof u);
    CHECK(spdif_decode(&ac3, CODEC_AC3) == ac3_want, "AC-3 from a filled union");
    memset(&u, 0xA5, sizeof u);
    CHECK(aac_decode(&aac, NULL) == aac_want, "AAC from a filled union");

    // The owner rule at the hand-over points: no cross-claim while either holds it.
    owner = CODEC_OWNER_NONE;
    CHECK(claim(CODEC_OWNER_DTS) && !claim(CODEC_OWNER_AAC), "AAC refused while DTS holds the union");
    release(CODEC_OWNER_AC3);
    release(CODEC_OWNER_DTS);
    CHECK(claim(CODEC_OWNER_AAC) && !claim(CODEC_OWNER_AC3) && !claim(CODEC_OWNER_DTS), "AC-3 and DTS refused while AAC holds it");
    release(CODEC_OWNER_AAC);
    CHECK(owner == CODEC_OWNER_NONE, "released");

    printf("codec_dec hand-over: AC-3 0x%08x, DTS 0x%08x, AAC 0x%08x, each equal after every hand-over: %s\n",
           ac3_want, dts_want, aac_want, failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
