# CYW43439 Radio Bus and Boot: Research Note

*Written 2026-12-03. Discovery research for `Documentation/Features/wifi_bluetooth_plan.md`. Nothing here is implemented or bench-tested.*

## 0. How to read this note

This is a protocol specification for a from-scratch driver of the Infineon CYW43439 radio on the Pico W (RP2040) and Pico 2 W (RP2350). It describes behaviour in plain words. It does not reproduce reference source code.

Every figure carries one of three tags.

- **[M]** measured by this research, with the script named.
- **[S: source]** taken from a named source.
- **[E]** estimated, not measured and not stated by any source.

Source keys used below.

| Key | Source |
|---|---|
| DS | Infineon CYW43439 datasheet, document 002-30348 Rev. \*B (2021-03-22), sections 4.2 (gSPI), 12.5, 18.3, 19 |
| CYD | `georgerobotics/cyw43-driver` at commit `dd75682`, the commit the local SDK pins (`firmware/pico-sdk/lib/cyw43-driver`, not checked out locally). Files `src/cyw43_ll.c`, `src/cyw43_spi.h`, `src/cyw43_ll.h`, `firmware/` |
| SDK | `firmware/pico-sdk/src/rp2_common/pico_cyw43_driver/` (SDK 2.2.0): `cyw43_bus_pio_spi.pio`, `cyw43_bus_pio_spi.c`, `cyw43_driver.c`, `cybt_shared_bus/*.c`, and `src/boards/include/boards/pico_w.h` |
| EMB | Embassy `cyw43` 0.7.0 and `cyw43-pio` at commit `1b2965a`: `cyw43/src/{spi,runner,chip,bluetooth,consts,control,structs}.rs`, `cyw43-pio/src/lib.rs`, `cyw43-firmware/` |
| DSPi | This repository, `firmware/DSPi/main.c` and `Documentation/current_architecture.md` |

Where CYD and EMB disagree, both are given. Downloads used for this note live only in the session scratchpad and are not part of the repo.

## 1. Pins and power-on

### 1.1 Pin map

| RP GPIO | Radio signal | Notes | Source |
|---|---|---|---|
| 23 | WL_REG_ON | Output. High powers the regulators and releases WLAN reset | S: SDK `pico_w.h`, DS 19.1 |
| 24 | gSPI data in, data out and host IRQ, all on one wire | Bidirectional. Pull-down, Schmitt trigger on, PIO input synchroniser bypassed | S: SDK `cyw43_bus_pio_spi.c` |
| 25 | gSPI chip select | Plain SIO output, active low, idle high | S: SDK |
| 29 | gSPI clock | PIO side-set. 12 mA drive, fast slew | S: SDK, EMB |

The same pins serve the same roles on the Pico 2 W [S: SDK `pico2_w.h`].

### 1.2 Things that move off the RP2040 pins

| Pico function | Pico pin | Pico W location | Source |
|---|---|---|---|
| On-board LED | GPIO 25 | Radio GPIO 0 (WL_GPIO0) | S: SDK `pico_w.h` |
| SMPS power-save control | GPIO 23 | Radio GPIO 1. High forces PWM mode | S: SDK `pico_w.h` |
| VBUS sense | GPIO 24 | Radio GPIO 2 | S: SDK `pico_w.h` |
| VSYS/3 ADC | GPIO 29 (ADC3) | Still GPIO 29, but it is now also the radio clock. Only usable while the bus is idle and the pad is handed to the ADC | S: SDK `pico_w.h` (`CYW43_USES_VSYS_PIN`) |

Radio GPIOs are reachable only after the Wi-Fi firmware runs. They are driven with the iovar `gpioout`, whose payload is two little-endian u32 values, a bit mask then a value. They are read with the iovar `ccgpioin`, which returns a u32 [S: CYD]. So an LED heartbeat on a W costs one ioctl round trip per toggle.

### 1.3 Power-on sequence

1. Drive GPIO 25 (CS) high. Drive GPIO 24 low as a plain output. Drive GPIO 23 low [S: SDK, EMB].
2. Hold WL_REG_ON low for at least 10 ms. The datasheet asks for 10 ms between toggles so the internal buck regulator discharges [S: DS 19.1]. Both reference drivers use 20 ms [S: CYD, EMB].
3. Drive WL_REG_ON high. Keep GPIO 24 low across this edge. The chip samples its host-interface strap a few ms after power-on reset, and gSPI mode is selected by a low strap [S: DS 12.5, table 17]. EMB states the data pin must be held low across the pulse. That the Pico W board routes the strap to the GPIO 24 net is an inference [E].
4. Wait. The datasheet says the device answers F0 reads within 50 ms of internal reset release, and elsewhere asks for 150 ms before host access [S: DS 4.2.3, 19.1]. Both references wait 250 ms [S: SDK `cyw43_spi_reset`, EMB]. Recommended: wait 50 ms, then poll the test register (2.6) every 1 ms with a 500 ms timeout.
5. Hand GPIO 24 and 29 to the PIO and continue with bus configuration (2.6).

**DSPi conflict.** `core0_init()` in `firmware/DSPi/main.c` drives GPIO 23 high at boot, which on the Pico is the SMPS pin. On a W this powers the radio with the strap pin uncontrolled. `main()` and `core0_init()` also drive GPIO 25 as the LED. A W build must remove both [S: DSPi `main.c`].

### 1.4 Host-wake behaviour of the data pin

When CS is high and the PIO has released the pin (pin direction input), the radio drives GPIO 24 as its interrupt line. With interrupt polarity set high (the default), a pending interrupt holds the line high until the host clears its cause [S: DS table 6, CYD]. The SDK waits 100 ns after raising CS before trusting the level, and it uses a level-high GPIO interrupt that it disables in the handler until the poll completes [S: SDK `cyw43_driver.c`, `cyw43_bus_pio_spi.c`].

The line means nothing while CS is low. A poller must only sample it between transactions.

## 2. gSPI framing

### 2.1 Command word

Every transaction starts with one 32-bit command word [S: DS figure 12].

| Bits | Field | Values |
|---|---|---|
| 31 | Direction | 0 read, 1 write |
| 30 | Address mode | 0 fixed, 1 incrementing. Both references always use 1 |
| 29:28 | Function | 0 bus registers (F0), 1 backplane (F1), 2 WLAN DMA channel (F2), 3 second DMA channel (F3, unused on this chip) |
| 27:11 | Address | 17 bits |
| 10:0 | Length in bytes | 11 bits. Zero means 2048 |

CS stays low for the whole transaction, command, data and status [S: DS 18.3 note 58]. One command per CS assertion.

Maximum payload per function [S: DS table 6 and figure 12].

| Function | Max per transaction |
|---|---|
| F0 | 4 bytes (registers) |
| F1 | 64 bytes (F1 info register default 0x40) |
| F2 | 2048 bytes (F2 info register default 0x800). CYD caps at 2040 |

### 2.2 Word mode before and after configuration

At power-on the bus runs 16-bit words, little endian [S: DS table 6, register 0x0000 defaults]. Each 16-bit word goes MSB first. A 32-bit value therefore goes on the wire as its low half-word first, each half MSB first. In practice the host rotates the 32-bit command and data words by 16 bits before sending, and rotates read data back [S: CYD, EMB].

After writing the bus control register with 32-bit word length, each 32-bit word goes MSB first, bit 31 first.

Two endianness choices work.

- **Little endian (EMB).** Endian bit clear. Words held in RP memory as normal little-endian u32 are shifted out MSB first with no byte swap. A byte stream in memory therefore crosses the wire as bytes 3, 2, 1, 0 of each word, and the radio stores it in the original order. This needs no DMA byte swap. Recommended.
- **Big endian (CYD and SDK).** Endian bit set, and the DMA byte-swap option on in both directions. The resulting byte stream is equivalent.

Payload lengths are padded to a multiple of 4 bytes in both modes.

### 2.3 Bus registers (F0)

All from DS table 6 and CYD `cyw43_spi.h`, cross-checked against EMB `consts.rs`.

| Addr | Size | Register | Fields |
|---|---|---|---|
| 0x0000 | 8 | Bus control | bit 0 word length (1 = 32-bit), bit 1 big endian, bit 2 clock phase, bit 3 clock polarity, bit 4 high-speed mode (default 1), bit 5 interrupt polarity high (default 1), bit 7 wake-up WLAN |
| 0x0001 | 8 | Response delay (bus-wide) | Both references write 4 here. Not documented in DS table 6 |
| 0x0002 | 8 | Status enable | bit 0 status enable (default 1), bit 1 interrupt with status, bit 2 response delay applies to all functions, bit 3 packet length in words, bit 5 command error check, bit 6 data error check |
| 0x0004 | 16 | Interrupt status, write 1 to clear | bit 0 data unavailable, 1 F2/F3 FIFO read underflow, 2 F2/F3 FIFO write overflow, 3 command error, 4 data error, 5 F2 packet available, 6 F3 packet available, 7 F1 overflow, 8..12 misc, 13 F1 interrupt, 14 F2 interrupt, 15 F3 interrupt |
| 0x0006 | 16 | Interrupt enable | Same bit map. Default 0xE0E7 |
| 0x0008 | 32 | Status | See 2.5 |
| 0x000C | 16 | F1 info | bit 0 enabled, bit 1 ready, bits 13:2 max packet (0x40) |
| 0x000E | 16 | F2 info | bit 0 enabled, bit 1 ready, bits 15:2 max packet (0x800) |
| 0x0014 | 32 | Test, read only | Reads 0xFEEDBEAD |
| 0x0018 | 32 | Test, read/write | Scratch |
| 0x001C..0x001F | 8 each | Per-function response delay, F0..F3 | Bytes of delay before read data. 0x1D (F1) defaults to 4 |

The bus-control register is written as one 32-bit word at address 0, so it also sets 0x0001 and 0x0002 in the same write [S: CYD].

### 2.4 Response delay and padding

Only F1 (backplane) reads need padding. Both references set register 0x1D to 16, so the radio sends 16 filler bytes after the command before F1 read data [S: CYD `CYW43_BACKPLANE_READ_PAD_LEN_BYTES`, EMB `F1_RESPONSE_DELAY_BYTES`]. The host clocks and discards them. F0 and F2 reads have no padding. Writes never have padding.

One F1 read of 64 bytes therefore costs 4 (command) + 16 (pad) + 64 (data) bytes of clocks, plus 4 more if status is on [E, from the above].

### 2.5 Status word

If status enable is set, the radio appends a 32-bit status word after the data of every transaction, read or write. The host must turn the bus around and clock it in, even after a write [S: DS figure 14].

| Bits | Meaning | Source |
|---|---|---|
| 0 | Requested data not available | S: DS table 5 |
| 1 | F2/F3 FIFO underflow on this read | S: DS |
| 2 | FIFO overflow on this write | S: DS |
| 3 | F2 interrupt | S: DS |
| 4 | F3 interrupt | S: CYD |
| 5 | F2 RX ready, the radio can accept an F2 write | S: DS |
| 6 | F3 RX ready | S: CYD |
| 7 | Host command or data error | S: CYD |
| 8 | F2 packet available | S: DS |
| 19:9 | F2 packet length in bytes | S: DS |
| 20 | F3 packet available | S: CYD |
| 31:21 | F3 packet length | S: CYD |

CYD clears status enable and reads register 0x0008 when it needs status. EMB sets status enable and caches the status from the last transaction, which saves a register read before every F2 read. Recommended: status enabled (EMB). The cost is 32 extra clocks per transaction [E].

### 2.6 Bus bring-up

1. Poll F0 0x14 in 16-bit swapped mode until it reads 0xFEEDBEAD [S: DS 4.2.3].
2. Optional. Write 0x12345678 to F0 0x18 and read it back, still swapped [S: EMB].
3. Write F0 0x0000 as a swapped 32-bit word with: 32-bit word length, high-speed mode, interrupt polarity high, wake-up, byte 1 = 0x04, byte 2 = status enable (0x01) plus interrupt-with-status (0x02). EMB uses exactly this, little endian. CYD uses big endian and no status enable [S: EMB, CYD].
4. From here use normal 32-bit words. Read F0 0x14 again and expect 0xFEEDBEAD [S: EMB].
5. Write 16 to F0 0x1D [S: CYD, EMB].
6. Write 0x99 (data unavailable, command error, data error, F1 overflow) to F0 0x04 to clear stale errors [S: CYD, EMB].
7. Write F0 0x06 with 0x00BE (FIFO underflow, FIFO overflow, command error, data error, F2 packet available, F1 overflow). Add 0x2000 (F1 interrupt) if Bluetooth will run [S: CYD, EMB].

### 2.7 Maximum SPI clock and the divider for DSPi

The datasheet limit is 50 MHz (minimum clock period 20.8 ns), with 5 ns setup and hold on both directions and at least 7.86 ns from CS low to the first rising edge [S: DS table 42]. It states no minimum clock frequency and no maximum time high or low in absolute terms.

The PIO programs below spend two PIO cycles per bit, so SPI clock = sys_clk / (2 × divider) [S: SDK, EMB]. Use an integer divider. A fractional divider mixes long and short cycles, and the short ones exceed the target rate [S: EMB comment].

| sys_clk | Divider | SPI clock | Note |
|---|---|---|---|
| 307.2 MHz (RP2040 and RP2350 today) | 3 | 51.2 MHz | Over the limit |
| 307.2 MHz | **4** | **38.4 MHz** | Recommended |
| 384 MHz | 4 | 48.0 MHz | 4 % margin only |
| 384 MHz | **5** | **38.4 MHz** | Recommended |
| 480 MHz | 5 | 48.0 MHz | 4 % margin only |
| 480 MHz | **6** | **40.0 MHz** | Recommended |

DSPi runs 307.2 MHz on both platforms [S: DSPi `main.c` `core0_init()`]. The 384 and 480 MHz options come from the selectable-clock work, which is not on this branch. The reference default is 2 at the SDK default clocks, which gives 31 to 37.5 MHz [S: SDK, EMB]. 38.4 to 40 MHz sits just above that, so it is close to proven ground but not identical [E].

The soft VCXO trims sys_clk by a few ppm. That moves the SPI clock by the same ppm, which does not matter.

### 2.8 Clock edges and the PIO program

DS table 6 says high-speed mode (the default, kept set by both references) makes the radio sample and output on the rising edge. DS 18.3 says the device always samples on the rising edge. So the host must change its data on the falling edge, and the radio launches each read bit on a rising edge [S: DS].

The SDK ships four variants of one program and selects `spi_gap01_sample0` for high CPU speeds [S: SDK `cyw43_bus_pio_spi.c`]. EMB picks between equivalent variants by PIO clock and found that the "high speed" variant is needed at 75 to 100 MHz PIO clock [S: EMB `cyw43-pio`]. DSPi's recommended rates give 76.8 to 80 MHz PIO clock, which lands in that band.

The program behaviour, in words.

1. **Write loop.** Output one bit with the clock low, then raise the clock while decrementing X. Repeat until X runs out. The radio samples each bit on the rising edge.
2. **Turnaround.** With the clock low, switch the data pin to input. Then one clock-high cycle that samples nothing. This gives the radio a rising edge to launch the first read bit.
3. **Read loop.** Sample one bit with the clock low (half a period after the radio launched it), then raise the clock while decrementing Y. Repeat until Y runs out.

That is 6 instructions with one side-set bit for the clock [S: SDK]. EMB adds two more (wait for the data line high, then raise a PIO IRQ) so it can sleep on the radio's interrupt [S: EMB]. A polled DSPi driver does not need them.

Configuration [S: SDK, EMB].

- One state machine. Out, in and set pins all GPIO 24. Side-set pin GPIO 29.
- Shift left (MSB first) for both directions, autopull and autopush at 32 bits.
- X is loaded with (bits to write − 1) and Y with (bits to read − 1) by forced instructions before each transaction. For a write with status on, Y = 31 so the status word is read.
- After each transaction, leave the data pin as input with the PIO output latch at 0, so the next turn-on drives low.

**Resources.** One state machine and 6 instruction slots [S: SDK]. On the RP2040 there is no PIO2. PIO1 SM0 and SM1 are free since 2026-12-02, and PIO1 program memory is shared with the S/PDIF and I2S receive programs, so the fit must be checked [S: DSPi `current_architecture.md`]. On the RP2350, PIO2 is free per the plan.

**DMA.** The references use two channels, TX and RX [S: SDK, EMB]. One channel is enough [E]. The command word can be pushed by the CPU into the 4-word TX FIFO. A write then needs one TX DMA run, and a read needs one RX DMA run. Mixed cases can reuse the same channel, because the PIO stalls safely while it is re-armed (2.9).

### 2.9 Pausing the clock mid-packet

The plan's header-first read depends on this. The answer is yes, with one caveat.

- When autopush finds the RX FIFO full, or autopull finds the TX FIFO empty, the state machine stalls. Side-set takes effect even on a stalled instruction, so the clock is held at a fixed level [S: RP2040 and RP2350 datasheets, PIO side-set and autopush behaviour; not re-read for this note].
- The radio only moves its output on a clock edge, and the clock does not move during the stall. So whether the PIO samples at the start or the end of a stalled `in`, it reads the same bit [E, from the edge rules in 2.8].
- The datasheet gives no minimum clock frequency and no absolute limit on clock high or low time [S: DS table 42]. A clocked SPI slave of this kind is normally fully static, but the datasheet does not say so explicitly [E].
- The reference already runs this way whenever DMA falls behind the PIO, and EMB reads the status word with a separate DMA run after the data, which can stall the PIO between the two [S: EMB `cyw43-pio`].

**Caveat.** This has not been verified on hardware with a long pause. Phase 0 should pause mid-F2-read for 1 ms and 50 ms and check the frame.

**Recommended read flow for F2.**

1. Push the command. Arm DMA for the first 16 to 24 bytes into a small header buffer.
2. When that DMA finishes, the PIO fills its 4-word RX FIFO and stalls with CS still low.
3. Parse the SDPCM and BDC headers (5.1, 5.2) and decide the destination.
4. Re-arm the same channel for the rest of the frame, either straight to the destination or to a fixed sink address with no write increment, which discards bytes with no buffer.

A second option is two separate F2 read commands, header then remainder. The SDIO path of CYD does split F2 reads this way [S: CYD `cyw43_ll.c` SDIO poll]. No reference does it over gSPI, so it is unverified there [E]. The single-transaction stall is preferred.

## 3. Backplane access (F1)

### 3.1 Window

The radio's internal AXI/AMBA backplane is 32-bit. F1 exposes a 32 KB window of it [S: CYD, EMB].

| F1 addr | Register | Content |
|---|---|---|
| 0x1000A | Window low | Backplane address bits 15..8 (only bit 15 matters at 32 KB granularity) |
| 0x1000B | Window mid | Address bits 23..16 |
| 0x1000C | Window high | Address bits 31..24 |

To access backplane address A, set the window to A with its low 15 bits cleared, then issue F1 at address `(A & 0x7FFF) | 0x8000`. Bit 15 (0x8000) selects 32-bit access, and CYD sets it on every SPI backplane access [S: CYD `SBSDIO_SB_ACCESS_2_4B_FLAG`, EMB]. Cache the window and write only the bytes that changed. A transfer must not cross a 32 KB window boundary. Keep backplane addresses 4-byte aligned [S: EMB].

CYD restores the window to 0x18000000 after every single-register access. That is unnecessary with a cache [E].

### 3.2 Other F1 registers

All [S: CYD, EMB `consts.rs`].

| F1 addr | Register | Use |
|---|---|---|
| 0x10008 | F2 watermark | 0x10 written and read back during bring-up as a liveness check. 0x20 after boot |
| 0x1000D | Frame control | bit 0 terminates the current F2 read frame, used to discard a bad frame |
| 0x1000E | Chip clock CSR | bit 0 force ALP, 1 force HT, 3 ALP request, 4 HT request, 5 force HW clock request off, 6 ALP available, 7 HT available |
| 0x1000F | Pull-up | Write 0 to clear pad pulls after boot |
| 0x1001E | Wake-up control | bit 1 wake till HT available |
| 0x1001F | Sleep CSR | bit 0 keep SDIO on (KSO), bit 1 device on |

### 3.3 Backplane addresses for the 43439

All [S: CYD, EMB `lib.rs`, `consts.rs`].

| Address | Block |
|---|---|
| 0x00000000 | Start of chip RAM (512 KB). Firmware loads here |
| 0x18000000 | Chipcommon. A 16-bit read gives the chip ID, 43439 (0xA9AF) [S: EMB] |
| 0x18000C7C | BT control register (read). Bluetooth status, see 6 |
| 0x18000D68 | WLAN RAM base register (read). Base of the Bluetooth rings |
| 0x18000D6C | Host control register (write). Bluetooth doorbell and wake |
| 0x18002000 | SDIO device core. +0x20 interrupt status, +0x24 host interrupt mask, +0x34 function interrupt mask, +0x40 mailbox to radio |
| 0x18003000 | WLAN ARM Cortex-M3 core |
| 0x18004000 | SOCSRAM core. +0x10 bank index, +0x44 bank power-down |
| 0x18103000 | WLAN ARM core wrapper (core + 0x100000) |
| 0x18104000 | SOCSRAM core wrapper |
| 0x19000000 | Bluetooth core memory base, the patch load base |

Wrapper offsets: +0x408 IO control (bit 0 clock enable, bit 1 force gated clock, bit 5 CPU halt), +0x800 reset control (bit 0 in reset), +0x804 reset status (0 = idle).

### 3.4 Chip clock

1. Write 0x08 (ALP request) to F1 0x1000E [S: CYD, EMB].
2. Optional check: write 0x10 to F1 0x10008 and read it back [S: EMB, CYD with Bluetooth].
3. Poll F1 0x1000E for bit 6 (ALP available). Timeout 10 to 100 ms [S: CYD 10 × 1 ms, EMB 100 ms].
4. Write 0 to F1 0x1000E to clear the request [S: CYD, EMB].

HT (the PLL clock) comes up by itself once the WLAN CPU starts the firmware, in about 29 ms [S: CYD comment]. After boot, request it with 0x10 and poll bit 7.

### 3.5 Core disable and reset

**Disable** a core (WLAN ARM or SOCSRAM) [S: EMB `chip.rs`; CYD only checks the reset bit].

1. Read reset control twice. If bit 0 is set, the core is already in reset. Stop.
2. Write 0 to IO control (or 0x20 to keep the CPU halted). Read it back. Wait 1 ms.
3. Write 1 to reset control. Wait 1 ms.

**Reset** a core (bring it out of reset) [S: CYD, EMB].

1. Disable it as above.
2. Write 0x03 (force gated clock + clock enable) to IO control. Read it back.
3. Write 0 to reset control. Wait 1 ms.
4. Write 0x01 (clock enable) to IO control. Read it back. Wait 1 ms.

**Check up.** IO control masked with 0x03 must equal 0x01, and reset control bit 0 must be clear [S: CYD, EMB].

## 4. Firmware boot

### 4.1 Sequence

Times are reference waits, not minimums.

1. Bus bring-up (2.6) and ALP clock (3.4).
2. Read the chip ID (expect 43439) [S: EMB].
3. Disable the WLAN ARM core. Disable the SOCSRAM core, then reset it [S: CYD, EMB].
4. Write 3 to 0x18004010 and 0 to 0x18004044. This turns off a RAM bank remap on 4343x parts [S: CYD, EMB].
5. Upload the Wi-Fi firmware to backplane address 0, in F1 writes of at most 64 bytes, never crossing a 32 KB window. Pad the length to a multiple of 4. 231,077 bytes become 231,080 [S: CYD, EMB; padding arithmetic E].
6. Upload NVRAM at the top of RAM (4.2), then write the length token.
7. Reset the WLAN ARM core and check it is up [S: CYD, EMB].
8. Poll F1 0x1000E for bit 7 (HT available). Timeout about 1 s [S: CYD 1000 × 1 ms, EMB 500 ms].
9. Write the SDIO core host interrupt mask, 0x18002024. CYD and EMB write 0xF0 (the software mailbox bits). With Bluetooth both then overwrite it with 0x20 (the flow-control-change bit that Bluetooth uses) [S: CYD, EMB]. Whether Wi-Fi still interrupts correctly with only 0x20 is not examined here. It works in both references.
10. Write F0 0x06. EMB rewrites it to 0x0020 (F2 packet available), plus 0x2000 with Bluetooth [S: EMB]. CYD leaves the 2.6 value.
11. Write 0x20 to F1 0x10008 (F2 watermark) [S: CYD, EMB].
12. Poll status (F0 0x08) for bit 5 (F2 RX ready). Timeout 1 s [S: CYD, EMB].
13. Write 0 to F1 0x1000F, read it back, then request HT (write 0x10 to F1 0x1000E) and wait for bit 7 [S: EMB]. CYD instead runs a keep-SDIO-on and wake-up configuration (wake till HT, F0 0xF0 = 0x08, force HT, keep SDIO on). EMB comments that this is only needed if the bus is put to sleep. With no bus sleep, the EMB path is enough.
14. Clear F0 0x04 if bit 0 (data unavailable) is set. Both references see it at this point and treat it as harmless [S: CYD, EMB].
15. Download the CLM (4.3) and set the required iovars (4.4).

Upload time at 38.4 MHz: 3,611 chunks of 64 bytes, each about 15 µs of clocks plus software overhead, for roughly 60 to 100 ms [E].

Whole boot, power-on to Wi-Fi ready: 20 + 250 (reset) + about 80 (upload) + 30 (HT) + about 100 (CLM, country) + 150 to 450 (Bluetooth patch) ms, so 0.6 to 1 s [E, from reference delays]. DSPi cannot block its main loop that long. The boot must be a state machine that does a bounded slice of work per main-loop pass.

### 4.2 NVRAM

- Content: a series of NUL-terminated `key=value` ASCII strings ending with a double NUL. The Pico W file is 743 bytes including the final NUL [M, parsed from CYD `wifi_nvram_43439.h`]. EMB ships the same text as 742 bytes [S: EMB `nvram_rp2040.bin`].
- Pad to a multiple of 4. 743 becomes 744 [E, arithmetic].
- Place it so it ends 4 bytes below the top of the 512 KB RAM: address 0x80000 − 4 − 744 = 0x7FD14 [S: CYD, EMB placement rule; address E].
- Write the length token at 0x7FFFC. The token is the length in 32-bit words in the low 16 bits, and its bitwise complement in the high 16 bits. For 744 bytes (186 words) that is 0xFF4500BA [S: rule from CYD, EMB; value E].
- Key settings include `xtalfreq=37400`, `boardflags=0x00404001`, `ccode=ALL`, `btc_mode=1`, a placeholder `macaddr=00:A0:50:b5:59:5e` [S: CYD]. The real MAC is in the radio's OTP and is read back with the `cur_etheraddr` iovar [S: CYD].

### 4.3 CLM blob

The firmware is built without its country and power table ("noclminc", "clm_min" in its feature string [M, `strings` on the blob]), so the CLM must be downloaded or the radio has no usable channels [E, from the feature string].

Download format [S: CYD, EMB].

- Ioctl WLC_SET_VAR (263) with the payload `clmload\0` followed by a 12-byte header and a data chunk.
- Header, little endian: u16 flag, u16 type = 2 (CLM), u32 chunk length, u32 CRC = 0.
- Flag: 0x1000 (handler version 1) always, plus 0x0002 on the first chunk and 0x0004 on the last.
- CYD uses 1024-byte chunks and pads the ioctl to 8 bytes. The Pico W CLM is 984 bytes [S: CYD], so it is one chunk. With a 512-byte control buffer it needs two or three chunks.
- Then read the iovar `clmload_status` (u32). Zero means success.

### 4.4 Post-boot iovars

| Step | CYD | EMB | Needed? |
|---|---|---|---|
| CLM download | Yes | Yes | Required [E, 4.3] |
| `bus:txglom` = 0 | Yes, twice | Yes, twice | Required unless the host parses glommed (multi-frame) F2 reads [E] |
| `apsta` = 1 | Yes, twice | Once. A second write "crashes" per its comment | Required for access-point mode beside station mode. Set once [S: EMB comment; need E] |
| `cur_etheraddr` GET | Yes | Yes | Needed to learn the OTP MAC |
| `country` (20 bytes: 4-byte code, i32 revision, 4-byte code) | Yes, then 50 ms wait | Yes, then 100 ms wait | Required for the right channel set and power [E] |
| WLC_SET_ANTDIV (64) = 0 | Yes | Yes | Selects the chip antenna. Keep [E] |
| `ampdu_ba_wsize` = 8, `ampdu_mpdu` = 4 | Yes | Yes | Throttles aggregation to what a small host can absorb. Keep [E] |
| `ampdu_rx_factor` = 0 | Yes | No. "Crashes" per comment | Skip |
| 150 ms minimum since start | Yes | No | CYD says host-wake interrupts misbehave in bus-sleep mode without it. Not needed without bus sleep [S: CYD comment; need E] |
| `bsscfg:event_msgs` | Yes, 19 mask bytes | Yes, 24 mask bytes | Required to receive the events the stack needs (5.5) |
| WLC_UP (2) | Yes | Yes | Required |
| WLC_SET_GMODE (110) = 1, WLC_SET_BAND (142) = 0 | No | Yes | Optional |
| WLC_SET_PM (86) | Applied later by the SDK arch layer | Optional | For audio, choose PM off (0) or PM2 with a short sleep return. Measure [E] |

## 5. SDPCM and BDC

All multi-byte SDPCM, CDC and BDC fields are little endian. Event message fields are big endian [S: CYD, EMB].

### 5.1 SDPCM header (12 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | Frame length, including this header |
| 2 | 2 | Bitwise complement of the length |
| 4 | 1 | Sequence number (host TX increments it per frame) |
| 5 | 1 | Low 4 bits: channel (0 control, 1 event, 2 data). High bits: flags |
| 6 | 1 | Next length (0) |
| 7 | 1 | Header length: offset from frame start to the payload header |
| 8 | 1 | Wireless flow control (RX). Nonzero means the radio wants the host to stop sending data |
| 9 | 1 | Bus data credit (RX). Highest sequence number the host may send |
| 10 | 2 | Reserved |

On TX, header length is 12 for control and 14 for data. Data frames carry 2 bytes of padding before the BDC header [S: CYD, EMB].

On RX, reject a frame if the length check fails or the length is under 12. A frame of exactly 12 bytes is a credit-only update [S: CYD].

**Credits** [S: CYD, EMB]. Every received frame with channel below 3 carries a new credit. Accept it only if it is ahead of the last one by a sane amount (CYD: at most 20, EMB: at most 0x40). The host may send while its next sequence number is not equal to the credit, and (EMB) while credit minus sequence, mod 256, is below 0x80. CYD starts with credit = 1 and sequence = 0. Also stop sending data while the flow-control byte is nonzero.

Before every F2 write, the status word must show F2 RX ready (bit 5) [S: CYD].

### 5.2 BDC header (4 bytes, data and event channels)

| Offset | Field |
|---|---|
| 0 | Flags. TX uses 0x20 (BDC version 2) |
| 1 | Priority (0) |
| 2 | Flags 2: interface index (0 station, 1 access point) |
| 3 | Data offset in 32-bit words. The payload starts at BDC header + 4 + 4 × offset |

The Ethernet frame follows. For TX the frame starts at offset 12 + 2 + 4 = 18 [S: CYD, EMB].

### 5.3 Ioctl and iovar requests (control channel)

A control frame is the SDPCM header, then a 16-byte CDC header, then the payload [S: CYD, EMB].

| Offset | Size | CDC field |
|---|---|---|
| 0 | 4 | Command (WLC_* number) |
| 4 | 4 | Length. CYD puts the payload length in the low 16 bits |
| 8 | 2 | Flags: bit 1 set = SET (0 = GET), bits 15:12 interface index |
| 10 | 2 | Request ID, incremented per request |
| 12 | 4 | Status. Zero on request. Nonzero in a response means error |

An iovar is ioctl WLC_GET_VAR (262) or WLC_SET_VAR (263) whose payload is the NUL-terminated variable name followed by its value. For a GET, the buffer must be as long as the expected answer. The response overwrites it from offset 0 with the value [S: CYD].

The response arrives on channel 0 with the same CDC layout. Match it by request ID. Ignore responses with another ID [S: CYD]. Reference timeout 1 s [S: SDK `CYW43_IOCTL_TIMEOUT_US`].

Only one ioctl is in flight at a time in both references.

### 5.4 Async event frames (channel 1)

After the BDC header the payload is an Ethernet-shaped frame [S: CYD, EMB `structs.rs`].

| Offset | Size | Field |
|---|---|---|
| 0 | 14 | Ethernet header. Ethertype 0x886C |
| 14 | 2 | Subtype, BE (0x8001) |
| 16 | 2 | Length, BE |
| 18 | 1 | Version |
| 19 | 3 | OUI 00 10 18 (Broadcom). Check it |
| 22 | 2 | User subtype, BE |
| 24 | 2 | Event message version, BE |
| 26 | 2 | Flags, BE |
| 28 | 4 | Event type, BE |
| 32 | 4 | Status, BE |
| 36 | 4 | Reason, BE |
| 40 | 4 | Auth type, BE |
| 44 | 4 | Data length, BE |
| 48 | 6 | Peer address |
| 54 | 16 | Interface name |
| 70 | 1 | Interface index |
| 71 | 1 | BSS config index |
| 72 | n | Event data |

Useful event numbers: 0 SET_SSID, 1 JOIN, 3 AUTH, 5 DEAUTH, 6 DEAUTH_IND, 7 ASSOC, 11 DISASSOC, 12 DISASSOC_IND, 16 LINK, 46 PSK_SUP, 69 ESCAN_RESULT [S: CYD `cyw43_ll.h`].

Frames that fail the ethertype check do occur under heavy traffic and are harmless [S: CYD comment].

ESCAN_RESULT events carry a scan record of 100 bytes or more plus information elements [S: CYD]. They can exceed a 512-byte buffer. The driver should keep only the fields it needs and discard the tail through the sink (2.9).

### 5.5 Event mask

Iovar `bsscfg:event_msgs`. Payload: u32 BSS config index (0), then a bit mask where bit n of byte n/8 enables event n [S: CYD, EMB]. CYD sends 19 bytes (152 events), EMB 24. Both enable everything and then clear noisy events. CYD clears 19, 20, 40, 44, 54, 71. EMB clears RADIO, IF, the probe events and ROAM. A minimal driver can enable only the events in 5.4 [E].

## 6. Bluetooth on the shared bus

### 6.1 Firmware dependency

Bluetooth needs a different Wi-Fi blob. The Bluetooth-capable build uses `wb43439A0_7_95_49_00_combined.h` (231,077 bytes), the plain build `w43439A0_7_95_49_00_combined.h` (224,190 bytes) [S: SDK `cyw43_configport.h`, CYD]. The `wb` blob's feature string ends in `-nvd-btsdio` and reports version 7.95.61, despite the file name [M, `strings`]. The plain blob is 7.95.49 [M].

"btsdio" is the bridge that carries HCI over the host bus. Its presence only in the Bluetooth build is strong evidence that the Wi-Fi firmware must be loaded and running for Bluetooth to work on gSPI [E]. Both references always boot Wi-Fi first and set up Bluetooth after F2 is ready [S: CYD `cyw43_ensure_bt_up`, EMB `runner.rs`]. No source shows Bluetooth without the Wi-Fi firmware. **Treat Bluetooth without Wi-Fi as unsupported.** The plan's statement that a Bluetooth-only build needs the whole blob agrees.

EMB's `43439A0.bin` is byte-identical to the `wb` blob [M, `cmp`].

### 6.2 Patch format

`cyw43_btfw_43439.h`, 6,970 bytes [S: CYD]. Version string `CYW4343A2_001.003.016.0065.0000_Generic_SDIO_37MHz_wlbga_BU_RPI_dl_signed` [M]. EMB ships an older 6,164-byte patch, `.0031` [M]. CYD's history names a Data Length Extension fix in the newer one [S: CYD git log].

Layout [S: CYD `firmware/README.md`; parsed M].

1. One byte: version string length including its NUL. Then the string.
2. One byte: record count (35 declared, 34 records plus the terminator) [M].
3. Records, each: count (1 byte), address (2 bytes, big endian), type (1 byte), then count data bytes.
4. Type 4 sets the upper 16 address bits from its 2 data bytes (big endian). Type 0 is data at upper:address. A record with count 0 ends the list. Types 2 and 5 (segment and linear addresses) are handled by the references but do not occur in this file [M: 4 type-4 records, 30 type-0 records, 6,746 data bytes].

### 6.3 Patch load and Bluetooth start

All [S: SDK `cybt_shared_bus*.c`, EMB `bluetooth.rs`] unless marked.

1. Wi-Fi boot complete, with 0x2000 enabled in F0 0x06 and 0x20 in the SDIO host interrupt mask (4.1).
2. Write 3 to backplane 0x19640894 (Bluetooth-to-WLAN power-up wake). EMB then waits 2 ms.
3. For each data record, write the bytes to 0x19000000 + address. Make every write 4-byte aligned in start and length by reading the neighbouring word and merging (read-modify-write). The SDK also splits writes at 4 KB boundaries. F1 writes are 64 bytes at most.
4. Wait 150 ms (SDK), then poll BT control 0x18000C7C for bit 24 (firmware ready) every 1 ms, up to 300 polls.
5. Read the ring base from 0x18000D68. EMB asserts it is nonzero.
6. Write 0 to the four ring index words at base + 0x2000, 0x2004, 0x2008, 0x200C.
7. Poll BT control for bit 8 (Bluetooth awake), up to 300 ms.
8. Set host control bit 24 (host software ready), then toggle host control bit 1 (data valid).
9. The Bluetooth address may be unset in OTP. The SDK sends the vendor HCI command opcode 0xFC01 with a 6-byte address, using the Wi-Fi MAC with its last byte plus one [S: SDK `btstack_chipset_cyw43.c`, `btstack_hci_transport_cyw43.c`].

**Host control is write-only in practice.** Both references keep a host-side copy and never read 0x18000D6C [S: SDK, EMB]. The SDK also checks for register corruption "if both wifi and bluetooth are fully utilised" and panics when it sees it [S: SDK comment in `cybt_shared_bus_driver.c`]. That is an open risk (10).

### 6.4 HCI rings

Both rings live in radio RAM at the base read in 6.3 [S: SDK, EMB].

| Offset from base | Content |
|---|---|
| 0x0000 to 0x0FFF | Host-to-Bluetooth ring, 4,096 bytes |
| 0x1000 to 0x1FFF | Bluetooth-to-host ring, 4,096 bytes |
| 0x2000 | H2B in: host write index |
| 0x2004 | H2B out: Bluetooth read index |
| 0x2008 | B2H in: Bluetooth write index |
| 0x200C | B2H out: host read index |

Indexes are byte offsets below 4,096.

**Record format.** A 4-byte header, then the payload, padded to a multiple of 4. Header bytes 0 to 2 are the payload length, little endian, not counting the header or the packet-type byte. Header byte 3 is the HCI packet type: 1 command, 2 ACL, 3 SCO, 4 event [S: SDK, EMB]. Records may wrap at the ring end. Everything is 4-aligned, so a header never splits.

**Host to Bluetooth.**

1. Wake: set host control bit 17 and poll BT control bit 8 until set.
2. Read H2B out. Free space is (out − (in + 4)) mod 4096. The 4-byte gap keeps full distinct from empty.
3. Write the record at base + in, splitting at the ring end, in F1 writes of at most 64 bytes.
4. Write the new in index to base + 0x2000.
5. Toggle host control bit 1 (data valid). It is a doorbell: each toggle is an event, not a level.

**Bluetooth to host.**

1. The radio sets bit 5 (0x20) of the SDIO core interrupt status (0x18002020). With F1 interrupts enabled in F0 0x06, this raises the host IRQ line.
2. Read 0x18002020. If bit 5 is set, write 0x20 back to clear it.
3. Read B2H in. Available bytes are (in − host out) mod 4096.
4. Read the 4-byte header, then the padded payload, splitting at the ring end, in F1 reads of at most 64 bytes.
5. Write the new out index to base + 0x200C. Toggle host control bit 1.
6. Repeat until empty.

EMB reads one header then leaves the record in the ring if its own queue is full. The ring is the backpressure.

**Bus cost.** All Bluetooth data moves through F1 at 64 bytes per transaction, each with 16 bytes of padding and its own command. At 38.4 MHz one 64-byte F1 read takes about 18 µs of clocks [E]. LDAC at 990 kbps is about 124 KB/s of payload, so about 1,940 such reads per second, or 3.5 % of the bus, before index reads and doorbells [E]. If the CPU busy-waits on each DMA run, that is the order of the Core 0 cost too. Wi-Fi data uses F2 at up to 2,048 bytes per transaction and is far cheaper per byte.

## 7. The blobs

### 7.1 Files

| File | Content | Size | Source |
|---|---|---|---|
| `wb43439A0_7_95_49_00_combined.h` | Wi-Fi firmware with btsdio (7.95.61), padded to a 512-byte boundary, then the CLM | Firmware 231,077 B, CLM 984 B, array 232,408 B | S: CYD `CYW43_WIFI_FW_LEN`, `CYW43_CLM_LEN`; array M |
| `w43439A0_7_95_49_00_combined.h` | Wi-Fi only firmware (7.95.49) plus the same CLM | Firmware 224,190 B, CLM 984 B | S: CYD |
| `cyw43_btfw_43439.h` | Bluetooth patch, record format (6.2) | 6,970 B | S: CYD |
| `wifi_nvram_43439.h` | NVRAM text | 743 B | M |

"Combined" means firmware, zero padding up to the next 512-byte boundary, then the CLM [S: CYD `firmware/README.md`]. The SDK can also place the combined blob in its own flash partition on the RP2350 [S: SDK `wifi_firmware.S`, `cyw43_driver.c`]. A from-scratch driver can store the three pieces separately.

CYD checks the firmware is valid by looking for a "Version: " string in the last 800 bytes [S: CYD]. The version line names the build features: idsup (on-chip WPA supplicant), idauth (on-chip authenticator for AP mode), sae (WPA3), aoe (ARP offload), pktfilter, keepalive, btcx (Bluetooth coexistence), clm_min [M, `strings`].

Flash for a Bluetooth build is therefore 231,077 + 984 + 6,970 + 743 = 239,774 bytes raw [E, arithmetic]. The plan counts only the 231 KB.

### 7.2 Licences

**The blobs.** EMB redistributes the same files (Wi-Fi blob byte-identical, CLM and Bluetooth patch from the same source) under the Infineon Permissive Binary License 1.0 [S: EMB `cyw43-firmware/README.md`, `LICENSE-permissive-binary-license-1.0.txt`]. In plain terms it allows the following.

- Redistribution in binary form **without modification** is allowed.
- The copyright notice and disclaimer must be reproduced in documentation or other materials shipped with the product.
- No reverse engineering, decompilation or disassembly, except where law permits.
- If the blob ships inside an SDK, a `DEPENDENCIES` file must go with it.
- No use of the holder's name to endorse the product.
- A royalty-free patent licence covers the blob itself, not combinations, and "No hardware is licensed hereunder." It ends for anyone who sues claiming the blob infringes.

It does not tie the blob to Raspberry Pi silicon. The plan's statement that "its licence terms tie it to Raspberry Pi hardware" mixes up the blob licence with the driver licence below.

Two points need a legal read [E].

- Storing the blob compressed and inflating it to identical bytes at run time is probably not a "modification" of the binary, but the licence does not say so.
- The NVRAM file carries a Broadcom copyright header in CYD [S: CYD `wifi_nvram_43439.h`]. It is board configuration data, not under the binary licence's terms by any statement found.

**cyw43-driver code.** Dual licence [S: CYD `LICENSE`, `LICENSE.RP`].

- George Robotics licence: redistribution allowed only "solely for personal benefit and not for any commercial purpose".
- Raspberry Pi licence: use and redistribution only with RP2040 or another Raspberry Pi semiconductor device.

A DSPi product on RP2040 or RP2350 could use the RP licence, but this plan links none of it. A from-scratch driver written from the datasheet, from protocol descriptions such as this note, and from the MIT/Apache-licensed Embassy crate takes on no obligation from cyw43-driver, provided no code is copied [E, not legal advice]. The SDK glue files (`cyw43_bus_pio_spi.*`, `cybt_shared_bus*`) are BSD-3-Clause [S: SDK file headers]. Embassy `cyw43` is MIT or Apache-2.0 [S: EMB `Cargo.toml`].

## 8. Compression of the real blobs (measured)

Script: `blobcomp.py` and `bcj.py`, kept in the session scratchpad (`/private/tmp/claude-501/-Users-weeblabs--claude-spares-spare-n7dZKJ/57dfc92b-862b-40de-bef4-f318a5e00a66/scratchpad/scripts/`, not durable), run with `python3 -I`. It extracts the raw bytes from the CYD `.h` arrays using the length macros, then compresses them. Deflate figures use zlib level 9 with a raw stream and the window set by `wbits`. "LZSS" is a heatshrink-style bit stream: a 1-bit flag, then either an 8-bit literal or a window index plus length field, greedy matching with one-step lazy lookahead and a 512-deep hash chain. "LZ4 format" is the LZ4 block format size with the match window limited as shown. Both LZ encoders are this script's own, so a tuned encoder could gain a few percent [E].

### 8.1 Bluetooth-capable Wi-Fi firmware, 231,077 bytes [M]

| Method | Window | Compressed | Ratio |
|---|---|---|---|
| Deflate | 512 B | 157,892 | 68.3 % |
| Deflate | 1 KB | 153,265 | 66.3 % |
| Deflate | 2 KB | 150,376 | 65.1 % |
| Deflate | 4 KB | 148,486 | 64.3 % |
| Deflate | 32 KB | 145,795 | 63.1 % |
| zlib level 9 (32 KB, with header) | 32 KB | 145,692 | 63.0 % |
| bzip2 -9 | n/a | 150,687 | 65.2 % |
| xz -9e (reference only) | 8 MB | 127,248 | 55.1 % |
| LZSS, 4-bit length | 1 KB | 177,639 | 76.9 % |
| LZSS, 4-bit length | 2 KB | 174,412 | 75.5 % |
| LZSS, 3-bit length | 4 KB | 172,595 | 74.7 % |
| LZSS, 4-bit length | 4 KB | 172,144 | 74.5 % |
| LZSS, 6-bit length | 4 KB | 176,313 | 76.3 % |
| LZ4 format | 1 KB | 184,808 | 80.0 % |
| LZ4 format | 2 KB | 181,831 | 78.7 % |
| LZ4 format | 4 KB | 179,049 | 77.5 % |
| LZ4 format | 64 KB | 170,994 | 74.0 % |

A Thumb branch filter (rewriting BL offsets as absolute addresses before compressing, undone in about 20 lines on decode) helps a little [M].

| Method, after Thumb filter | Compressed | Gain |
|---|---|---|
| Deflate, 4 KB window | 146,723 | 1.2 % |
| Deflate, 32 KB window | 143,798 | 1.4 % |
| LZSS, 4 KB, 4-bit length | 170,110 | 1.2 % |

### 8.2 Other blobs [M]

| Blob | Raw | Deflate 4 KB | LZSS 4 KB, 4-bit | LZ4 format 4 KB |
|---|---|---|---|---|
| Wi-Fi only firmware | 224,190 | 142,859 (63.7 %) | 165,807 (74.0 %) | 172,659 (77.0 %) |
| CLM | 984 | 458 (46.5 %) | 527 (53.6 %) | 581 (59.0 %) |
| Bluetooth patch | 6,970 | 4,926 (70.7 %) | 5,826 (83.6 %) | 5,674 (81.4 %) |

The Wi-Fi firmware is 13.6 % zero bytes (31,363 of 231,077) [M].

### 8.3 Decompressor cost

All [E] unless marked. The window has to be host RAM: the output streams to the radio over the bus, and reading back already-sent bytes over F1 would cost one padded transaction per match.

| Decoder | Code (Thumb) | RAM during boot | Bluetooth Wi-Fi blob |
|---|---|---|---|
| LZ4 block, window W | 0.2 to 0.3 KB | W | 179 KB at W = 4 KB |
| LZSS (heatshrink-style), window W | 0.3 to 0.5 KB | W + about 20 B | 172 KB at W = 4 KB |
| Inflate (tinf or uzlib class), window W | 1.5 to 2.5 KB | W + about 1.3 KB of Huffman tables | 148 KB at W = 4 KB |
| xz / LZMA | 5 KB or more | 15 KB or more plus window | 127 KB. Too big for this budget |

The boot-time RAM can be borrowed from the input capture arena or any transient region, because boot happens before any wireless audio claims it.

**Conclusion.** Only inflate (Huffman coding) reaches the plan's 150 KB. A sub-1 KB decoder gives about 172 KB, 22 KB more flash. With a 4 KB window, inflate costs about 5.3 KB of transient RAM and about 2 KB of code. The trade is about 24 KB of flash saved for about 1.5 KB more code.

## 9. Minimum-footprint design recommendations

### 9.1 Permanent RAM for the bus layer [E]

| Item | Bytes |
|---|---|
| Window cache, sequence, credit, flow flag, ioctl ID, cached status, state-machine state | 24 |
| Bluetooth: ring base, host write index, host read index, host control copy | 16 |
| RX header scratch (SDPCM + BDC + slack) | 24 |
| TX header scratch (SDPCM + pad + BDC, or SDPCM + CDC) | 28 |
| DMA sink word for discarded bytes and F1 padding | 4 |
| **Total** | **about 100** |

This needs no full-frame buffer. TX sends the header scratch and then the payload from where it already is, as two DMA runs inside one transaction (the PIO stalls between them if needed). RX uses the stall method in 2.9. The 512-byte control buffer in the plan sits on top of this.

### 9.2 Polling versus interrupt

Poll. Between transactions, the main loop samples GPIO 24 with CS high and the pin released. A high level means "read F0 0x04". This costs one GPIO read per pass and no interrupt handler. The GPIO interrupt approach of the SDK only helps a sleeping CPU, which DSPi never is [E].

### 9.3 What must run with interrupts masked

Nothing [E]. A transaction can be interrupted at any point, because the PIO holds the clock still and the radio waits (2.9). CS must stay low and the PIO and DMA state must stay untouched until the transaction ends. Running every bus access from the Core 0 main loop gives that for free.

The flash-write blackout (about 45 ms) also comes from the main loop, so it can never start mid-transaction. Bus code runs from flash and cannot run during the erase anyway, unless it is RAM-pinned.

### 9.4 Behaviour across 45 ms with no polling

- **Wi-Fi.** Received frames wait in radio RAM and the F2 FIFO. The IRQ line stays high until serviced. No credit or ioctl state is lost. An ioctl in flight simply waits, well inside the 1 s timeout [E, from 5.1 and 5.3].
- **Bluetooth.** The Bluetooth-to-host ring holds 4,096 bytes [S: SDK, EMB]. At 990 kbps that is about 33 ms of LDAC payload before HCI and L2CAP headers, and about 100 ms of SBC at 328 kbps [E]. What the controller does after the ring fills (buffer internally, or hold the phone through baseband flow control) is not documented in any source found. **LDAC at 990 kbps across a 45 ms blackout may overflow.** The plan's "radio holds roughly another 24 ms" has no source.

### 9.5 Driver shape

- One boot state machine, stepped from the main loop with a bounded time slice per step (4.1).
- One service function: sample the IRQ pin; if high, read F0 0x04, clear what was seen, drain F2 frames while the status word says one is pending, then drain the Bluetooth ring if SDIO interrupt bit 5 was set.
- One TX path for control and data frames, gated on credit and F2 RX ready.
- No bus sleep and no KSO handling. The radio stays awake. Add power saving only if it is wanted later.

## 10. Where the plan is wrong or optimistic

1. **PIO2 on the Pico W.** Section 3 of the plan says one state machine on PIO2. The RP2040 has no PIO2. The Pico W must use PIO1 SM0 or SM1, and PIO1 program memory is shared with the receive programs, so the fit of 6 more instructions is unconfirmed [S: DSPi architecture doc].
2. **Two DMA channels.** One is enough with the design in 2.8. The references use two.
3. **150 KB compressed.** Measured: 148.5 KB needs inflate with a 4 KB window, about 2 KB of code and about 5.3 KB of transient RAM. Simple LZ decoders give 172 to 179 KB (8).
4. **Flash omissions.** The plan counts the 231 KB firmware only. The CLM (984 B), Bluetooth patch (6,970 B) and NVRAM (743 B) add about 8.7 KB raw, about 6 KB compressed [M, E].
5. **Blob licence.** The plan says the blob licence ties it to Raspberry Pi hardware. The blob licence is the Infineon Permissive Binary License, which does not. The Raspberry Pi tie belongs to the cyw43-driver code licence, which this plan does not use (7.2). The unmodified-binary clause does bear on storing it compressed.
6. **Bluetooth buffering during the blackout.** "The radio holds roughly another 24 ms" is unsourced. The known buffer is a 4 KB ring, about 33 ms at 990 kbps (9.4).
7. **Pins.** Beyond the LED, DSPi drives GPIO 23 high at boot, which on a W powers the radio uncontrolled. GPIO 24 and 29 also lose their Pico roles (VBUS sense, VSYS ADC), and VBUS sense moves to radio GPIO 2 (1.2, 1.3).
8. **Bus driver 3 KB.** Plausible for the bus, boot and SDPCM layers. Add the decompressor (0.3 to 2.5 KB) and the Bluetooth ring transport (estimated 0.5 KB) [E].
9. **Bluetooth bus cost.** The plan treats Bluetooth as riding the bus for free. All Bluetooth traffic goes through 64-byte F1 transactions, about 3.5 % of the bus at LDAC 990 kbps, and Core 0 time of the same order if DMA waits are busy-waits (6.4).
10. **Boot time.** Radio start takes 0.6 to 1 s of reference delays, so it must be non-blocking (4.1). The plan does not mention it.
11. **ARP offload (open question 3).** The firmware build string includes `aoe`, `pktfilter` and `keepalive`, so ARP offload is compiled in [M]. The iovars to configure it were not researched.
12. **Bluetooth needs the Wi-Fi firmware.** The plan is right. The `-btsdio` feature in the Bluetooth build is the evidence (6.1).

## 11. Open risks for Phase 0

- Clock pause mid-F2-read is reasoned, not tested (2.9).
- 38.4 to 40 MHz is slightly faster than the reference default. The sample point and pad drive must be checked with the chosen program at the DSPi clock.
- The SDK reports Bluetooth register corruption under full Wi-Fi plus Bluetooth load and panics on it (6.3). A minimal driver inherits whatever causes it.
- Bluetooth behaviour when the 4 KB ring stays full for 45 ms is unknown (9.4).
- The SDIO host interrupt mask ends as 0x20 with Bluetooth in both references (4.1 step 9). Why Wi-Fi interrupts still work then is not understood.
- PIO1 instruction space and DMA channel availability on the RP2040 build.
- Legal read of compressed blob storage and of the NVRAM file's status (7.2).
