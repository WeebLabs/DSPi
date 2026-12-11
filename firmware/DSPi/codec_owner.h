/*
 * codec_owner.h: who may use the CodecDecoder union (codec_stream.h). SDK-free, so the host
 * tests check the rule. Claim points and the panic: bluetooth_aac_plan.md section 4.4.
 */
#ifndef CODEC_OWNER_H
#define CODEC_OWNER_H

#include <stdbool.h>
#include <stdint.h>

// AC-3 and DTS match CODEC_AC3 and CODEC_DTS (static-asserted where both are visible).
enum { CODEC_OWNER_NONE = 0, CODEC_OWNER_AC3 = 1, CODEC_OWNER_DTS = 2, CODEC_OWNER_AAC = 3 };

// AC-3 and DTS pass the union between them inside the S/PDIF codec stream. AAC takes it only
// when free and nothing else may take it from AAC: either overwrite would corrupt a live decode.
static inline bool codec_owner_may_claim(uint8_t cur, uint8_t want)
{
    if (want == CODEC_OWNER_NONE || want > CODEC_OWNER_AAC)
        return false;
    if (cur == CODEC_OWNER_NONE || cur == want)
        return true;
    return cur != CODEC_OWNER_AAC && want != CODEC_OWNER_AAC;
}

#endif // CODEC_OWNER_H
