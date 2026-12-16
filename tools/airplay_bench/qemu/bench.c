#include <stdint.h>
#include <string.h>
#include "alac_dec.h"
#include "ap_aes.h"
void sh_puts(const char *s);
#define CVR (*(volatile uint32_t *)0xE000E018)
static uint32_t acc_last;
static inline uint32_t tick(void) { return CVR; }
static inline uint32_t since(uint32_t t0) { return (t0 - CVR) & 0xFFFFFFu; }
static char *put_u(char *o, uint32_t v) { char b[12]; int n = 0; do { b[n++] = (char)('0' + v % 10); v /= 10; } while (v); while (n) *o++ = b[--n]; return o; }
static void pr(const char *tag, const uint32_t *v, int n, const char *const *names) {
    char line[400], *o = line; while (*tag) *o++ = *tag++;
    for (int i = 0; i < n; i++) { *o++ = ' '; for (const char *q = names[i]; *q;) *o++ = *q++; *o++ = '='; o = put_u(o, v[i]); }
    *o++ = '\n'; *o = 0; sh_puts(line);
}
extern const uint8_t tone_bin[], tone_end[], mus_ap_bin[], mus_ap_end[], loud_ap_bin[], loud_ap_end[], loud_ff_bin[], loud_ff_end[];
static int32_t U[352], V[352];
static uint8_t pkt[1600];
static int16_t tmp[64][2];
static AlacDec d;
static ApAes128 key;
static volatile uint32_t sink;
static uint32_t hsh;

enum { T_BEGIN, T_RICE, T_P31, T_PRED, T_OUT, T_AES1, T_AESN, T_N };
static void run(const char *name, const uint8_t *b, const uint8_t *e) {
    AlacConfig c = { 352, 16, 40, 10, 14, 2 };
    alac_dec_init(&d, &c, U, V);
    uint32_t t[T_N] = {0}, units[T_N] = {0}, npk = 0, bytes = 0, ord = 0, mixed = 0, mode = 0, steps = 0;
    while (b + 2 <= e) {
        uint16_t len = (uint16_t)(b[0] | b[1] << 8); b += 2;
        memcpy(pkt, b, len); memset(pkt + len, 0, 8); b += len;
        npk++; bytes += len;
        uint32_t t0 = tick();
        if (alac_dec_begin(&d, pkt, len)) { sh_puts("begin fail\n"); return; }
        t[T_BEGIN] += since(t0);
        ord += d.cp[0].num + d.cp[1].num; mixed += d.mixres != 0; mode += d.cp[0].mode + d.cp[1].mode;
        for (;;) {
            unsigned ph = d.phase;  // 0 rice, 1 pred31, 2 pred, 3 esc
            unsigned k = ph == 0 ? T_RICE : ph == 1 ? T_P31 : T_PRED;
            t0 = tick();
            int r = alac_dec_step(&d);
            t[k] += since(t0); units[k]++; steps++;
            if (r < 0) { sh_puts("step fail\n"); return; }
            if (r == 0) break;
        }
        for (int o = 0; o < 352; o += 64) {
            t0 = tick();
            alac_dec_output(&d, tmp, 64);
            t[T_OUT] += since(t0); units[T_OUT]++;
            for (int q = 0; q < 64; q++) hsh = (hsh ^ (uint16_t)tmp[q][0] ^ ((uint32_t)(uint16_t)tmp[q][1] << 16)) * 16777619u;
        }
        uint8_t iv[16] = {1,2,3};
        uint16_t blocks = len / 16u;
        t0 = tick();
        for (uint16_t i = 0; i < blocks; i++) ap_aes128_cbc_dec(&key, iv, pkt + 16u * i, 1);
        t[T_AES1] += since(t0); units[T_AES1] += blocks;
        t0 = tick();
        ap_aes128_cbc_dec(&key, iv, pkt, blocks);
        t[T_AESN] += since(t0);
    }
    static const char *const nm[] = { "begin", "rice", "pred31", "pred", "out", "aes_1blk", "aes_pkt" };
    // per packet, in ticks x 100
    uint32_t pp[T_N]; for (int i = 0; i < T_N; i++) pp[i] = (uint32_t)((uint64_t)t[i] * 100u / npk);
    char hdr[64]; char *o = hdr; for (const char *q = name; *q;) *o++ = *q++; *o = 0;
    pr(hdr, pp, T_N, nm);
    pr("  hash", &hsh, 1, (const char *const[]){"h"}); hsh = 0;
    uint32_t meta[6] = { npk, bytes / npk, ord * 10 / (2 * npk), mixed, mode, steps * 10 / npk };
    static const char *const mn[] = { "pkts", "bytes", "order_x10", "mixed_pkts", "modesum", "steps_x10" };
    pr("  meta", meta, 6, mn);
    static const char *const un[] = { "begin", "rice_u", "p31_u", "pred_u", "out_u", "aes_blocks", "-" };
    uint32_t uu[T_N]; for (int i = 0; i < T_N; i++) uu[i] = units[i] * 10 / npk;
    pr("  units_x10", uu, T_N, un);
}
int main(void) {
    *(volatile uint32_t *)0xE000E014 = 0xFFFFFF; *(volatile uint32_t *)0xE000E018 = 0; *(volatile uint32_t *)0xE000E010 = 5;
    // calibrate: 4,000,000 instructions
    uint32_t t0 = tick();
    __asm__ volatile("ldr r0, =2000000\n1: subs r0, #1\n bne 1b\n" ::: "r0", "cc");
    uint32_t cal = since(t0); pr("cal ticks per 4M instr", &cal, 1, (const char *const[]){"t"});
    uint8_t k[16] = { 0x2b,0x7e,0x15,0x16,0x28,0xae,0xd2,0xa6,0xab,0xf7,0x15,0x88,0x09,0xcf,0x4f,0x3c };
    ap_aes128_dec_key(&key, k);
    run("tone", tone_bin, tone_end);
    run("mus_apple", mus_ap_bin, mus_ap_end);
    run("loud_apple", loud_ap_bin, loud_ap_end);
    run("loud_ffmpeg", loud_ff_bin, loud_ff_end);
    return 0;
}
