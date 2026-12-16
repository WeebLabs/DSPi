// The C decoder for m33_check.sh, its order-4 predictor included (ALAC_NO_ASM), under c_ names.
#define ALAC_NO_ASM 1
#include "alac_dec.c"

void c_pred4(int32_t *o, AlacChan *cp, unsigned cb, uint32_t j, uint32_t j1) { pred4(o, cp, cb, j, j1); }
