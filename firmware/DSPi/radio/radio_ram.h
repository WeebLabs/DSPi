/*
 * radio_ram.h: RAM placement for the UDP request path (SDK-free, so the host tests build it).
 * Rationale and measured cost: current_architecture.md "RAM tiers".
 */
#ifndef RADIO_RAM_H
#define RADIO_RAM_H

// Radio builds only. Same section scheme as __not_in_flash_func; plain builds stay byte-identical.
// RADIO_HOT_RAM: the per-poll gate, link step and decode slice set ("Radio hot path in RAM").
// RADIO_SBC_RAM: the SBC decoder's set, in the SBC code overlay where there is one (radio/codec_ovl.h).
#if DSPI_RADIO
#define RADIO_UDP_RAM(fn) __attribute__((section(".time_critical." #fn))) fn
#if DSPI_CODEC_OVL
#define RADIO_SBC_RAM(name) __attribute__((section(".ovl_sbc." #name))) name
#else
#define RADIO_SBC_RAM(name) __attribute__((section(".time_critical." #name))) name
#endif
#define RADIO_HOT_RAM(fn) __attribute__((section(".time_critical." #fn))) fn
#else
#define RADIO_UDP_RAM(fn) fn
#define RADIO_SBC_RAM(name) name
#define RADIO_HOT_RAM(fn) fn
#endif
// Keeps a cold helper out of a RAM-placed caller (it would otherwise be inlined into RAM).
#define RADIO_COLD __attribute__((noinline))

// AirPlay RP2350 builds: the job's hot flash functions linked as one run in key order, caller first,
// so no two of them share an XIP cache set ("AirPlay hot flash run"). Flash, not RAM.
#if DSPI_RADIO_AIRPLAY && PICO_RP2350
#define AP_HOT_FLASH(key) __attribute__((section(".text.ap_hot." #key), aligned(8)))
#else
#define AP_HOT_FLASH(key)
#endif

#endif
