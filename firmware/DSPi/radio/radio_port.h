/*
 * radio_port.h: Pico W / Pico 2 W radio pins, PIO and DMA resources, blob symbols.
 * Resource choices: "Wireless (radio) subsystem" in Documentation/current_architecture.md.
 */
#ifndef RADIO_PORT_H
#define RADIO_PORT_H

#include <stdint.h>
#include "radio_boot.h"

#define RADIO_PIN_REG_ON   23u    // WL_REG_ON
#define RADIO_PIN_DATA     24u    // data in, data out and host IRQ on one wire
#define RADIO_PIN_CS       25u
#define RADIO_PIN_CLK      29u

// PIO1 SM0 with the program at fixed offset 0, so first-fit receiver loads stay contiguous.
#define RADIO_PIO          pio1
#define RADIO_PIO_SM       0u
#define RADIO_PIO_OFFSET   0u
#define RADIO_PIO_CLKDIV   4u     // 307.2 MHz / (2 * 4) = 38.4 MHz SPI clock

#if PICO_RP2350
#define RADIO_DMA_CH       4u
#else
#define RADIO_DMA_CH       2u
#endif

// Blobs embedded by radio_blob.S from the build directory; the table itself is in flash.
const RadioBlobs *radio_port_blobs(void);

#endif // RADIO_PORT_H
