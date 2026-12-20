/*
 * codec_owner.h: who may use the CodecDecoder union (codec_stream.h). SDK-free, so the host
 * tests check the rule. Claim points and the panic: bluetooth_aac_plan.md section 4.4.
 */
#ifndef CODEC_OWNER_H
#define CODEC_OWNER_H

#include <stdbool.h>
#include <stdint.h>

// AC-3 and DTS match CODEC_AC3 and CODEC_DTS (static-asserted where both are visible).
// AIRPLAY: the block is lent to the Wi-Fi input's ring (AirPlay's or VBAN's) while one is the input.
// APTX: the Bluetooth aptX HD decoder's state and tables, DSPI_BT_APTX builds only.
enum { CODEC_OWNER_NONE = 0, CODEC_OWNER_AC3 = 1, CODEC_OWNER_DTS = 2, CODEC_OWNER_AAC = 3, CODEC_OWNER_AIRPLAY = 4,
       CODEC_OWNER_APTX = 5 };
#ifdef DSPI_BT_APTX
#define CODEC_OWNER_LAST CODEC_OWNER_APTX
#else
#define CODEC_OWNER_LAST CODEC_OWNER_AIRPLAY
#endif

// AC-3 and DTS pass the union between them inside the S/PDIF codec stream. AAC, AirPlay and aptX take it
// only when free and nothing else may take it from them: any overwrite would corrupt live data.
static inline bool codec_owner_may_claim(uint8_t cur, uint8_t want)
{
    if (want == CODEC_OWNER_NONE || want > CODEC_OWNER_LAST)
        return false;
    if (cur == CODEC_OWNER_NONE || cur == want)
        return true;
    return cur < CODEC_OWNER_AAC && want < CODEC_OWNER_AAC;
}

#endif // CODEC_OWNER_H
