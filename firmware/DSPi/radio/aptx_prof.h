/*
 * aptx_prof.h: stage laps of the C aptX decoder under APTX_PROF, read by tools/aptx_test/icount.sh
 * (QEMU timer) or DWT CYCCNT by default. Empty everywhere else; the M33 assembly path has none.
 */
#ifndef APTX_PROF_H
#define APTX_PROF_H

#include <stdint.h>

// icount.sh prints the stages in this order.
enum { APTX_PROF_UNPACK, APTX_PROF_INVQ, APTX_PROF_SIGNW, APTX_PROF_PRED, APTX_PROF_QMF, APTX_PROF_STAGES };

#if defined(APTX_PROF) && APTX_PROF
extern uint32_t aptx_prof_cur[APTX_PROF_STAGES], aptx_prof_mark;
#ifndef APTX_PROF_NOW
#define APTX_PROF_NOW() (*(volatile uint32_t *)0xE0001004u)   // DWT_CYCCNT
#endif
#define APTX_PROF_MARK() (aptx_prof_mark = APTX_PROF_NOW())
#define APTX_PROF_LAP(k) do { uint32_t t_ = APTX_PROF_NOW(); aptx_prof_cur[k] += t_ - aptx_prof_mark; \
                              aptx_prof_mark = t_; } while (0)
#else
#define APTX_PROF_MARK() ((void)0)
#define APTX_PROF_LAP(k) ((void)0)
#endif

#endif // APTX_PROF_H
