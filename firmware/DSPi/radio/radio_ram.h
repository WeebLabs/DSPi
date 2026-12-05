/*
 * radio_ram.h: RAM placement for the UDP request path (SDK-free, so the host tests build it).
 * Rationale and measured cost: current_architecture.md "RAM tiers".
 */
#ifndef RADIO_RAM_H
#define RADIO_RAM_H

// Radio builds only. Same section scheme as __not_in_flash_func; plain builds stay byte-identical.
#if DSPI_RADIO
#define RADIO_UDP_RAM(fn) __attribute__((section(".time_critical." #fn))) fn
#define RADIO_SBC_RAM(name) __attribute__((section(".time_critical." #name))) name
#else
#define RADIO_UDP_RAM(fn) fn
#define RADIO_SBC_RAM(name) name
#endif

#endif
