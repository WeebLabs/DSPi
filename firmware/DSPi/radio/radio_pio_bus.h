/*
 * radio_pio_bus.h: RadioBusOps on PIO1 SM0 and one DMA channel (radio_port.h).
 */
#ifndef RADIO_PIO_BUS_H
#define RADIO_PIO_BUS_H

#include "radio_bus.h"

extern const RadioBusOps radio_pio_ops;

// Loads the program at offset 0 and claims the SM; leaves the radio unpowered. Call
// before anything else loads a PIO1 program.
void radio_pio_bus_claim_pio(void);
// Claims the fixed DMA channel. Call after usb_sound_card_init().
void radio_pio_bus_claim_dma(void);

#endif // RADIO_PIO_BUS_H
