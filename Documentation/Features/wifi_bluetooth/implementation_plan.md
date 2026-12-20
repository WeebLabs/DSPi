# Wi-Fi and Bluetooth: Implementation Plan

*Status: plan only, nothing implemented. Written 2026-12-03 on branch `wifi-bluetooth` (027648b). Synthesises `../wifi_bluetooth_plan.md` (the evaluation) and the five research notes in this folder. Where this plan and the evaluation disagree, this plan wins.*

## 1. Summary

Wireless support is built as a separate firmware variant, `DSPI_RADIO`, for the Pico W (RP2040) and Pico 2 W (RP2350). The host stack is written from scratch from the research notes. No cyw43-driver, BTstack, lwIP or mbedTLS code is linked or copied.

Every phase is brought up and hardware-tested on the user's RP2040 Pico W first. The RP2350 radio build must compile at every phase and is hardware-tested when a Pico 2 W is on the bench. Features the RP2040 cannot carry (AirPlay 1, LDAC, AAC) are RP2350-only and come last.

The order front-loads risk. A no-firmware AirPlay pacing capture runs in parallel from day one, because its answer decides whether AirPlay survives. Phase 0 proves the bus, including the untested clock-pause property the whole driver design depends on. Phase 1 brings up the Bluetooth controller on the shared bus before any Wi-Fi stack is built on top of that bus, because the shared-bus register-corruption report and the controller feature masks (3 Mbps EDR, LE data length) are the cheapest unknowns to retire early.

The RAM picture holds. Permanent RAM is about 1.5 KB estimated against a 2 KB target, including the 640-byte packet buffer. The arena shares stay at 19 KB on RP2350 and the full 12 KB on RP2040. Flash is larger than the evaluation said, about 285 KB on RP2040 and about 370 KB on RP2350, because the blob ships uncompressed at first and AAC is bigger than estimated. Both fit with room to spare.

## 2. Revised budgets

Tags: **[M]** measured (by research or from a build product), **[S]** sourced from a named document or the code, **[E]** estimated.

### 2.1 Permanent RAM (`.bss`, outside the arena)

The same code runs on both platforms, so the figures are shared.

| Item | Bytes | Tag | Basis |
|---|---|---|---|
| Bus layer state, header scratch, DMA sink word | 100 | E | research_bus.md 9.1 |
| Radio packet buffer (Ethernet RX and TX, HCI events, ATT writes, UDP and BLE control) | 640 | S | Lead decision. Sized by a 618-byte DHCP reply on the wire (research_wifi.md 5.3) |
| Wi-Fi join and link state | 40 | E | research_wifi.md 1.8, 1.9 |
| IP core (control peer 16, DHCP client 44, mDNS 30, IGMP 4, dedupe 4) | 100 | E | research_wifi.md 5.10 |
| TCP, four connections, plus HTTP parser | 210 | E | research_wifi.md 6.3, 7.3 |
| DHCP server lease | 10 | E | research_wifi.md 5.5 |
| Bluetooth HCI, security, L2CAP channels, 128-byte signalling buffer, reconnect, LE state | 320 | E | research_bluetooth.md 9.1, with the 260-byte event buffer folded into the packet buffer (section 4, item 6) |
| Control transports, notify consumers, token rate limiter | 40 | E | This plan |
| Pending bond record (deferred flash write) | 26 | E | research_bluetooth.md 2.3 |
| **Total** | **about 1,490** | E | Target 2,048. The evaluation's 2 KB holds with margin |

Later optional automatic switching adds about 0.5 KB (evaluation 5.2). Free RAM today is 96,204 B on RP2040 and 154,144 B on RP2350 [M, research_integration.md 7.2]. `.data` must not grow: nothing radio-side is RAM-pinned unless a measurement forces it.

### 2.2 Arena share (inside `input_capture_arena`, wireless audio only)

Arena sizes are 12,288 B on RP2040 and 32,768 B on RP2350 [S, `input_capture_arena.h`]. The RP2350 share stays at 19 KB (19,456 B). Protocol state is 0.1 KB, not the evaluation's 0.5 KB [E, research_bluetooth.md 9.1]. Depths use the reference decoder state unless marked "floor".

| Mode | Platform | Decoder state | Ring | Depth at max bitrate | Tag |
|---|---|---|---|---|---|
| SBC, 328 kbps | RP2040 | 1.5 KB (floor 0.75) | 10.6 KB | 259 ms | S + E (research_codecs_airplay.md 3) |
| aptX, 352.8 kbps | RP2040 | 4.4 KB | 7.7 KB | 175 ms | S (FFmpeg layout, research_codecs_airplay.md 4) |
| aptX HD, 576 kbps | RP2040 | 4.4 KB | 7.7 KB | 107 ms, at the limit | S + E |
| SBC | RP2350 | 1.5 KB | 17.8 KB | 434 ms | E |
| aptX HD | RP2350 | 4.4 KB | 14.9 KB | 207 ms | E |
| LDAC, 990 kbps | RP2350 | 6.2 KB (floor 3) | 13.1 KB | 106 ms | E (research_codecs_airplay.md 5) |
| AAC LC, 320 kbps | RP2350 | 13.5 KB floor, 17.5 KB plain | 5.8 KB or 1.8 KB | 145 ms or 45 ms | E (research_codecs_airplay.md 6) |
| AirPlay 1, ALAC 850 kbps | RP2350 | 4.2 KB plus RAOP state | about 15 KB | about 141 ms | S + E (research_codecs_airplay.md 7, 9) |

If AAC cannot reach its 13.5 KB floor, its share grows to about 22 KB (17.5 KB state plus 100 ms of ring). The arena itself does not grow, so permanent RAM is unaffected.

Boot needs no transient RAM while the blob is uncompressed. The optional compression phase needs about 5.3 KB during boot, borrowed from the transient region through the bulk lock (section 4, item 11).

### 2.3 Flash

| Piece | RP2040 | RP2350 | Tag |
|---|---|---|---|
| Wi-Fi firmware with btsdio (`wb43439A0`) | 231,077 B | same | S (SDK macro `CYW43_WIFI_FW_LEN`, checked on this machine) |
| CLM | 984 B | same | S |
| Bluetooth patch | 6,970 B | same | S |
| NVRAM | 743 B | same | M (research_bus.md 4.2) |
| **Blob total, uncompressed** | **239,774 B** | same | M |
| Bus, boot, SDPCM | 4 KB | 4 KB | E |
| Wi-Fi join, IP core, DHCP, IGMP, mDNS | 8 KB | 8 KB | E |
| UDP and BLE control framing | 1.5 KB | 1.5 KB | E |
| TCP, DHCP server, DNS catch-all, HTTP portal and page | 8 KB | 8 KB | E |
| Bluetooth core (HCI, security, L2CAP, SDP, AVDTP, media) | 9 KB | 9 KB | E (research_bluetooth.md 9.1) |
| AVRCP volume | 1 KB | 1 KB | E |
| BLE advertising and GATT | 2 KB | 2 KB | E |
| SBC, aptX and aptX HD decoders | 7 KB | 7 KB | E |
| LDAC decoder, purpose-built | n/a | 15 KB | E |
| AAC LC decoder | n/a | 45 to 60 KB | E |
| AirPlay 1 (RTSP, RSA, AES, ALAC) | n/a | 13 to 17 KB | E |
| **Total added** | **about 285 KB** | **about 370 KB** | E |
| Radio settings sector (data, below the preset region) | 4 KB | 4 KB | This plan |

Today's images are 316,968 B (RP2040) and 489,476 B (RP2350) [M]. The radio builds land near 600 KB of 2 MB and 860 KB of 4 MB.

### 2.4 CPU targets

| Quantity | Target | Why |
|---|---|---|
| `wireless_poll()` worst case per main-loop pass | 100 us | Control must stay usable under USB input at the 0.67 ms latency option, whose delivery gap is 333 us (research_integration.md 4.3) |
| `wireless_poll()` typical idle pass | 10 us | One GPIO 24 sample plus a deadline check |
| Bluetooth decode on RP2040, worst codec | Measured go or no-go per codec | aptX is estimated at 30 to 60 MHz on the M0+ (research_codecs_airplay.md 4). No RP2040 loop figure exists yet, so Phase 0 measures one |

## 3. Corrections to the evaluation

Every place research showed `wifi_bluetooth_plan.md` wrong or optimistic. The source note and section follow each item.

1. **Blob flash.** The evaluation counted 231 KB. The CLM, Bluetooth patch and NVRAM add 8.7 KB, for 239,774 B raw (research_bus.md 7.1).
2. **150 KB compressed.** Only inflate reaches it (148.5 KB for the main blob with a 4 KB window), at about 2 KB of code and 5.3 KB of transient RAM. Simple LZ decoders give 172 to 179 KB (research_bus.md 8).
3. **Blob licence.** It is the Infineon Permissive Binary License. It does not tie the blob to Raspberry Pi hardware. It allows redistribution "without modification", which is what makes compression a licence question. The Raspberry Pi and non-commercial terms belong to the cyw43-driver code (research_bus.md 7.2).
4. **PIO2.** The RP2040 has no PIO2, and on RP2350 the 8-channel I2S input takes all of PIO2. Use PIO1 SM0 on both (research_integration.md 3.1).
5. **Two DMA channels.** One is enough (research_bus.md 2.8).
6. **Selectable system clock.** Not on this branch. The SPI divider is a constant 4, giving 38.4 MHz at 307.2 MHz. The 384 and 480 MHz divider table applies only if the `overclock` branch merges (research_integration.md 7.3, research_bus.md 2.7).
7. **Existing pin writes.** `core0_init()` drives GPIO 23 high and the main loop toggles GPIO 25. On a W board these power the radio uncontrolled and corrupt chip select. The SMPS mode pin moves to radio GPIO 1, the LED to radio GPIO 0 and VBUS sense to radio GPIO 2 (research_integration.md 3.4, research_bus.md 1.2).
8. **`is_pin_in_use()`.** It does not exist. The pin claim layer is `vendor/vc_pins.c`. GPIO 23 to 25 are already rejected. GPIO 29 is valid on RP2350 today and must be rejected on radio builds (research_integration.md 3.4, 3.5).
9. **Boot time.** Radio boot is 0.6 to 1 s of reference delays, plus 400 to 500 ms of Wi-Fi setup waits, plus a join of seconds. All of it must be stepped from the main loop (research_bus.md 4.1, research_wifi.md 1.3).
10. **512-byte control buffer.** A legal DHCP reply is 618 bytes on the wire. The buffer is 640 bytes, and the bus driver must discard larger frames without buffering them (research_wifi.md 5.3, 10 item 2).
11. **Dispatcher limits.** Non-bulk SETs are capped at 64 bytes and GET replies at 256, whatever the datagram size. SSID plus passphrase exceeds one SET, so credentials take several commands (research_integration.md 1.2, `VC_SET_MAX`).
12. **Bulk chunking.** `STORE.ALL_PARAMS_CHUNK` is USB-only and its session state is keyed to USB. Wireless transports need new non-USB chunk sessions (research_integration.md 1.4, research_wifi.md 8.7).
13. **Input servo.** It regulates on output ring fill and a measured rate. A compressed jitter ring needs a new fill-slope estimator that feeds `input_servo_apply()`. Only the actuator is reused (research_integration.md 2.6).
14. **Input source enum.** `input_source_is_spdif()` treats every source above `SPDIF2` as S/PDIF, a `_Static_assert` ties `INPUT_SOURCE_MAX` to the S/PDIF count, and the name table has one spare slot for two new sources (research_integration.md 2.4).
15. **Flash-write bracket.** It has per-source branches the evaluation did not mention. Also, any DMA reading flash stalls during the blackout, so no bus transfer may be in flight when a flash write starts (research_integration.md 2.4 item 8, 4.3).
16. **Latency options.** A wireless source would be offered 0.67 and 1 ms. They must be barred (research_integration.md 2.4 item 9).
17. **Bluetooth buffering across the blackout.** The "24 ms in the radio" is unsourced. The only documented buffer is the 4 KB ring, about 33 ms at LDAC 990 kbps and about 57 ms at aptX HD (research_bus.md 9.4).
18. **Bluetooth bus cost.** All Bluetooth traffic crosses 64-byte F1 transactions, about 3.5 % of the bus at LDAC 990 kbps (research_bus.md 6.4).
19. **SDP.** Five records, not one, and the server must match UUIDs, filter attributes and support continuation (research_bluetooth.md 4).
20. **Pairing.** The host answers four events on first pairing, not two. LE pairing crypto runs in the host, not the controller (research_bluetooth.md 2.1, 3.6).
21. **Acceptor only.** The sink must initiate DELAYREPORT and must page the last bonded phone, or every reboot and input switch needs the user to tap the phone (research_bluetooth.md 5.8, 8.3).
22. **LDAC 990 kbps.** It also needs 3 Mbps EDR (3-DH5) and a media MTU of at least 1005 (research_bluetooth.md 5.6).
23. **iPhone codecs.** From iOS 27 iPhones also offer AAC-ELD, which needs delay reporting. Out of scope, noted for later (research_bluetooth.md 5.5).
24. **Bluetooth flash split.** Core about 9 KB, AVRCP about 1 KB. The total of about 11 KB matches (research_bluetooth.md 9.1).
25. **AAC.** 13 KB of state needs a 16-bit overlap and staged spectrum storage. Otherwise 15.5 to 17.5 KB. Flash is 45 to 60 KB, not 35. Helix uses 20.6 KB, not "about 25" (research_codecs_airplay.md 6).
26. **aptX state.** 4.4 KB for the reference layout, floor about 2.9 KB (research_codecs_airplay.md 4).
27. **SBC state.** 1.5 KB is conservative. Floor about 0.75 KB (research_codecs_airplay.md 3).
28. **LDAC.** 20 KB flash holds only for a purpose-built 128-sample decoder. The only open decoder is archived and has known bugs, so captures from real phones are needed (research_codecs_airplay.md 5).
29. **AirPlay early play.** Unverified. No capture shows whether Apple senders pace in real time or burst 2 s (research_codecs_airplay.md 8).
30. **AirPlay cost.** Two RSA-1024 private operations per session, not one, about 0.4 s each on an M0+. AES adds about 17 MHz on the RP2040. Apple has broken AirPlay 1 twice in 18 months. A receiver without RSA is not safe to rely on (research_codecs_airplay.md 8).
31. **AirPlay on RP2040.** "Marginal" is too kind. A 75 ms ring is under the 100 ms target, and AES plus RSA load the M0+ heavily. RP2350 only (research_codecs_airplay.md 9, 10).
32. **LDAC on RP2040.** RAM, not CPU, is the binding limit there (research_codecs_airplay.md 5, 10). Moot under the lead's RP2350-only decision.
33. **mDNS.** Needs an IGMP report, an `mcast_list` entry and goodbye packets (research_wifi.md 5.7, 5.8).
34. **Power save.** The SDK default PM2 adds 100 ms class latency and delays multicast. Use PM0 (research_wifi.md 4).
35. **ARP.** Offload iovars are unconfirmed and offload does not run in AP mode. The host answers ARP. No ARP cache is needed, but notifications need a stored peer MAC refreshed on receive (research_wifi.md 3.4, 5.2).
36. **Setup network.** Needs captive-portal behaviour for four OS families, RST on closed ports, DNS NODATA answers and DHCP option 6. AP and station concurrency is a policy choice, not a chip limit (research_wifi.md 2.3, 5.6, 7).
37. **TCP.** A one-segment window collides with delayed ACKs. Send two segments. Evict idle speculative connections (research_wifi.md 6.5, 6.6).
38. **Security.** The token belongs in the header from day one, with a command allow-list, write-only secrets and a reply cap for unauthenticated peers (research_wifi.md 9).
39. **BLE.** Console on Android must force `TRANSPORT_LE`. Advertise from a random static address (research_bluetooth.md 7.5).
40. **Credentials storage.** A dedicated radio sector, not the preset directory (research_integration.md 5.4).
41. **Qualification.** A from-scratch host means PTS testing of every host layer and profile, not just a listing (research_bluetooth.md 10.3).
42. **Flash total.** About 370 KB on RP2350 with everything, not 250 KB (section 2.3).

## 4. Research conflicts and how this plan resolves them

1. **PIO block.** research_bus.md 2.8 assumes PIO2 is free on RP2350. research_integration.md 3.1 shows the 8-channel I2S input uses all of PIO2. PIO1 SM0 on both platforms, per the lead.
2. **DMA count.** research_integration.md 3.2 sizes two channels (RP2040 2 and 3, RP2350 4 and 9). research_bus.md 2.8 shows one suffices. One channel, per the lead: **channel 2 on RP2040, channel 4 on RP2350**. Both stay clear of the wirecap pools.
3. **PIO program offset.** The SDK allocator works down from the top (`find_offset_for_program()` in `hardware_pio/pio.c`, checked). The radio program loads first at **fixed offset 0**, so the receivers' first-fit loads stay contiguous at the top. Worst case is the 24-instruction checked I2S slave program plus 6, 30 of 32 (research_integration.md 3.1).
4. **Bluetooth buffering.** research_bus.md 9.4 calls the evaluation's 24 ms unsourced. research_bluetooth.md 11 calls it consistent with three 1024-byte host buffers. Host_Buffer_Size declares host-side buffers, and this design streams from the bus ring into the jitter ring without them. So the only buffer known to exist on the radio side is the 4 KB ring. Plan on 33 ms at LDAC 990 kbps and measure the rest in Phase 12.
5. **Transaction model.** research_bus.md 9.3 lets a transaction be interrupted at any point. research_integration.md 4.3 forbids flash-reading DMA during the blackout. Resolution: transfers are asynchronous (CPU never busy-waits on a 2 KB F2 read, about 430 us), and `flash_program_staged()` calls `wireless_flash_quiesce()`, which waits for the in-flight transfer (bounded under 0.5 ms) and holds new ones until resume.
6. **Shared buffer ownership.** research_bluetooth.md 9.1 says the ATT buffer can share the control buffer only with an ownership rule. The rule here: the bus service reads at most one packet per pass into the 640-byte buffer and fully consumes it (dispatch and reply sent) before the next read. HCI events use the same buffer. L2CAP signalling keeps its own 128 bytes because its fragments can straddle other packets.
7. **Blob location.** research_integration.md 6.4 names a copy under `~/Documents/Codex/...`. research_wifi.md uses `/Users/weeblabs/.pico-sdk/sdk/2.2.0/lib/cyw43-driver/firmware`, which this plan confirmed holds both Wi-Fi blobs, the Bluetooth patch and `wifi_nvram_43439.h`. That is the default for `DSPI_RADIO_FW_DIR`.
8. **Which Wi-Fi blob.** Use the Bluetooth-capable `wb43439A0` from Phase 0 (research_bus.md 6.1), so Bluetooth never needs a blob change.
9. **Control enable storage.** research_integration.md 1.5 suggests `xport.def` and the directory. This plan keeps every radio setting in the radio sector, so the preset directory is untouched until the Phase 6 name-table decision. The enable commands still carry `VC_F_SET_USB_ONLY`.
10. **Token width.** research_wifi.md 8.2 uses 4 bytes. This plan uses **8 bytes** plus bad-token rate limiting, since the header is fixed from day one and a 32-bit token over UDP is within brute-force reach. The header grows from 16 to 20 bytes.
11. **Boot-time scratch for compression.** research_bus.md 8.3 suggests borrowing the arena. USB owns the arena from boot (research_integration.md 2.3), so the optional decompressor borrows the transient region through the bulk lock instead.

## 5. Architecture and modules

### 5.1 Layering

```
  vendor dispatcher  <- ctrl_wire (UDP, BLE)      input pipeline <- wl_source <- wl_jitter <- codecs
          ^                    ^                                        ^
     net_* (IP, DHCP, mDNS, TCP, HTTP)          bt_avdtp, bt_a2dp_media, bt_avrcp, bt_gatt
          ^                                                ^
     wifi_join, radio_sdpcm (ioctl, events, data)    bt_l2cap, bt_sdp, bt_sec, bt_le, bt_hci
          ^                                                ^
     radio_svc (IRQ line, F2 drain, BT ring drain, TX arbitration)     bt_ring
          ^
     radio_boot, radio_bus (gSPI framing)  over  RadioBusOps
          ^
     radio_pio_bus (PIO1 SM0, one DMA channel), radio_port (GPIO 23/25, time, blob symbols)
```

### 5.2 New source files

All under `firmware/DSPi/radio/` unless noted. "Free" means SDK-free and built into a host test under `tools/radio_test/`.

| File | SDK-free | Responsibility | Phase |
|---|---|---|---|
| `radio_gspi.pio` | no | 6-instruction half-duplex SPI program, written from research_bus.md 2.8 | 0 |
| `radio_pio_bus.c/.h` | no | PIO1 SM0 setup, divider, DMA channel, async transfer start and poll, IRQ line sample. Implements `RadioBusOps` | 0 |
| `radio_port.c/.h` | no | WL_REG_ON and CS GPIOs, `time_us_64` deadlines, blob symbol lookup, flash quiesce hooks | 0 |
| `radio_blob.S` | no | `.incbin` of the four extracted blob files into `.rodata` (flash) | 0 |
| `radio_bus.c/.h` | free | Command word, F0, F1, F2 helpers, 16-bit swap mode, backplane window cache, cached status word | 0 |
| `radio_boot.c/.h` | free | Stepped boot state machine through `WLC_UP`, PM0, MAC, version, GPIO setup. Bluetooth patch load and start from Phase 1 | 0, 1 |
| `radio_sdpcm.c/.h` | free | SDPCM, BDC and CDC framing, credits, flow control, ioctl request and response matching, event frame parse | 0 |
| `radio_svc.c/.h` | free | Per-pass service. IRQ check, one F2 frame or one BT record per pass, dispatch by channel, TX arbitration | 0, 1 |
| `wireless.c/.h` (in `firmware/DSPi/`) | no | Top level. `wireless_init()`, `wireless_poll()`, `wireless_flash_quiesce()` and `_resume()`, LED heartbeat | 0 |
| `vendor/vc_page_radio.c`, `vendor/pages/radio.def` | no | RADIO page 0x0D, built only with `DSPI_RADIO` | 0 onward |
| `radio_store.c/.h` | layout and CRC free | Radio settings sector. Layout v1, CRC, deferred write through `flash_program_staged()` | 2 |
| `wifi_join.c/.h` | free | Join, result decision, reconnect and back-off, wrong-passphrase rule | 2 |
| `net_ip.c/.h` | free | Ethernet, IPv4, ARP, ICMP echo, UDP, checksums, frame templates | 3 |
| `net_dhcp.c/.h` | free | DHCP client | 3 |
| `ctrl_wire.c/.h` | free | Shared UDP and BLE control framing. Token, sequence dedupe, DISCOVER, HELLO, reply cap, chunk relay | 4 |
| `ctrl_radio.c/.h` | no | Glue from `ctrl_wire` to `ctrl_dispatch_get/set`, notify consumers, bulk sessions | 4 |
| `net_mdns.c/.h` | free | mDNS and DNS-SD responder, IGMP, probe, announce, goodbye | 5 |
| `bt_ring.c/.h` | free | HCI over the shared-bus rings. Indices, wrap, record headers, doorbells | 1 |
| `bt_hci.c/.h` | free | Init sequence, command credits, event dispatch, ACL credits, host completed packets | 1 |
| `bt_snoop.c/.h` | free | btsnoop records into a bench-only RAM ring for Wireshark | 1 |
| `bt_sec.c/.h` | free | SSP Just Works replies, bond table, key size check, deferred bond writes | 6 |
| `bt_l2cap.c/.h` | free | BR/EDR signalling, configuration, PSM registry, reassembly, LE fixed channels | 6 |
| `bt_sdp.c/.h` | free | Constant records, UUID match, attribute filter, offset continuation | 6 |
| `bt_avdtp.c/.h` | free | SEP table, signalling state machine, RECONFIGURE, DELAYREPORT, reconnect initiator | 6 |
| `bt_a2dp_media.c/.h` | free | RTP and per-codec payload headers into the jitter ring | 6 |
| `wl_jitter.c/.h` | free | Compressed byte ring with commit and rewind, fill-slope rate estimator | 6 |
| `wl_source.c/.h` (in `firmware/DSPi/`) | no | Input source glue. Switch branches, producer poll, flash bracket, servo feed | 6 |
| `codec/sbc_dec.c/.h` | free | Fixed-point SBC decoder, all modes | 6 |
| `bt_avrcp.c/.h` | free | AVCTP framing, absolute volume PDUs, notification state, volume curve | 7 |
| `bt_le.c/.h`, `bt_gatt.c/.h` | free | Advertising, LE connection state, SMP refusal, constant GATT database, ATT PDUs | 8 |
| `codec/aptx_dec.c/.h` | free | aptX and aptX HD decoder | 9 |
| `net_tcp.c/.h`, `net_dhcps.c/.h`, `net_dns.c/.h`, `net_http.c/.h` | free | Minimal TCP, single-lease DHCP server, catch-all DNS, streaming HTTP parser and portal | 10 |
| `raop_rtsp.c`, `raop_rtp.c`, `crypto_rsa.c`, `crypto_aes.c`, `codec/alac_dec.c` | free | AirPlay 1 receiver pieces | 11 |
| `codec/ldac_dec.c/.h` | free | 128-sample LDAC decoder | 12 |
| `codec/aac_dec.c/.h`, `codec/latm.c` | free | AAC LC decoder and LATM parser | 13 |

Host tests live in `tools/radio_test/`, one `*_test.c` per module, built by `tools/radio_test/run.sh` with `cc -Wall -fsanitize=address,undefined` against the firmware sources, following `tools/ac3_test/run.sh` and `tools/ac3_test/stream_test.c`. A fake radio (`fake_radio.c`) implements `RadioBusOps` with a register file, a backplane RAM, scripted ioctl replies and a simulated Bluetooth ring. Hardware scripts live in `tools/radio/` and reuse `tools/dspi_test/device.py` (pyusb, run with `/Users/weeblabs/venv/bin/python`).

### 5.3 Interfaces between modules

- **`RadioBusOps`** (radio_bus.h). `start(cmd, tx_ptr, tx_len, rx_ptr, rx_len)`, `busy()`, `rearm_rx(ptr, len, discard)`, `irq_line()`, `now_us()`. The only boundary between SDK-free code and hardware.
- **`RadioRx`** (radio_svc.h). A received packet as a cursor. `peek(n)` returns header bytes already in the buffer. `read(dst, n)` streams the remainder to a destination, which may be the jitter ring. `discard()` drains to the sink word. Upper layers never see a full-frame copy.
- **`radio_tx(hdr, hdr_len, payload, payload_len)`**. Gather send in one transaction. The payload may live in flash (templates, the portal page) or RAM.
- **Upward callbacks** from `radio_svc`. `radio_on_event()` to `wifi_join`, `radio_on_eth()` to `net_ip`, `radio_on_hci(type, RadioRx*)` to `bt_hci`.
- **Control**. `ctrl_wire_on_request(src, peer, RadioRx*)` returns a reply descriptor. `ctrl_radio.c` maps it to `ctrl_dispatch_get/set()` with `CTRL_SOURCE_UDP` or `CTRL_SOURCE_BLE`.
- **Jitter ring**. `wl_ring_begin()`, `wl_ring_append()`, `wl_ring_commit()`, `wl_ring_abort()`, `wl_ring_read()`, `wl_ring_fill_bytes()`, `wl_rate_tick(now) -> actual_freq`.
- **Decoders**. `int xxx_decode(state, const uint8_t *in, size_t n, int32_t *l, int32_t *r, size_t *frames)`, output Q31. `wl_source.c` converts to Q28 on RP2040 and float on RP2350 with the preamp, as the existing polls do (research_integration.md 2.5).

### 5.4 Existing files touched, by phase

| File | Phases | Change |
|---|---|---|
| `firmware/DSPi/CMakeLists.txt` | 0, 9, 11 to 13 | `DSPI_RADIO`, `DSPI_RADIO_FW_DIR`, `DSPI_RADIO_BENCH`, per-codec options, blob extraction, radio sources |
| `firmware/DSPi/main.c` | 0, 4, 6 | GPIO 23 and 25 sites (lines 1981, 2012, 2463 to 2464, 4136 to 4140) under `#if !DSPI_RADIO`. DMA claim, init order, `wireless_poll()` in `LP_TRANSPORTS`. Source switch branches, `stop_foreign_input_receivers()`, `pipeline_service_producer()`, handshakes, servos, flash bracket |
| `firmware/DSPi/vendor/vc_pins.c` | 0 | Reject GPIO 29 on RP2350 radio builds. Optional `PIN_FN_RADIO` claims |
| `firmware/DSPi/flash_storage.c` | 0, 2 | Quiesce hook in `flash_program_staged()`. `RADIO_SECTOR_OFFSET` below `PRESET_BASE_OFFSET` |
| `firmware/DSPi/loop_prof.h` | 0 | `LP_WIRELESS` section, `BG_RADIO_*` job ids |
| `firmware/DSPi/vendor/vc_ctrl.h`, `vc_core.h`, `vc_core.c` | 4 | `CTRL_SOURCE_UDP` 4 and `CTRL_SOURCE_BLE` 5, `VC_NUM_SOURCES`, `VC_F_WIRED_ONLY` check beside line 134 |
| `firmware/DSPi/notify.h`, `notify.c` | 2, 4 | `NOTIFY_EVT_RADIO`, `PARAM_SRC_UDP` 10, `PARAM_SRC_BLE` 11, `NOTIFY_CONSUMER_UDP` and `_BLE` |
| `firmware/DSPi/vendor/vc_bulk.c` | 4 | Chunk sessions keyed by owner, not USB |
| `firmware/DSPi/vendor/pages/*.def` | 4 | Tag bootloader, pin and clock SETs with `VC_F_WIRED_ONLY` |
| `firmware/DSPi/audio_input.h`, `audio_input.c`, `input_capture_arena.h`, `input_source_names.h`, `control_surfaces_nouns.c` | 6 | Source enum rework, arena member and owner, names |
| `firmware/DSPi/output_latency.c`, `input_servo.c`, `audio_pipeline.c` | 6 | Latency bar, estimator input, channel count check |
| `firmware/DSPi/usb_audio.c` | 7 | Local volume change hook for AVRCP CHANGED |
| `scripts/check_ram_placement.py` | 0 | Recognise `-radio` build paths, skip baseline compare, keep `.data` budget |
| `scripts/gen_vendor_protocol.py` | 0 | Accept `#ifdef DSPI_RADIO` blocks in `radio.def` |
| `Documentation/current_architecture.md` | every phase | See section 8.1 |

## 6. Conventions for every phase

**Build directories.** Configure once, then build with `--clean-first` as CLAUDE.md requires.

```
cmake -S firmware -B build-rp2040-radio -DPICO_BOARD=pico_w  -DPICO_PLATFORM=rp2040       -DDSPI_RADIO=ON
cmake -S firmware -B build-rp2350-radio -DPICO_BOARD=pico2_w -DPICO_PLATFORM=rp2350-arm-s -DDSPI_RADIO=ON
```

Bench variants add `-DDSPI_RADIO_BENCH=ON`, and `-DDSPI_LOOPBACK=ON` or `-DDSPI_LOOP_PROF=ON`, in directories such as `build-rp2040-radio-loopback` and `build-rp2040-radio-loopprof`. Every phase builds all four of `build-rp2040`, `build-rp2350`, `build-rp2040-radio` and `build-rp2350-radio`. The SDK may warn that the cyw43-driver submodule is not initialised when a W board is selected. That is expected and harmless.

**Bench rig.** The user's Pico W on USB to the Mac. Before flashing, snapshot the live configuration and restore it after reboot (project rule). Close DSPi Console before running scripts. Audio continuity checks use the radio plus loopback build and the existing loopback capture (`tools/dspi_test/test_harness.md`), run with `/opt/homebrew/bin/python3.14`, waiting for the device after each flash. A 2.4 GHz Wi-Fi network is needed from Phase 2. Phones are needed from Phase 6.

**Standard measurements** recorded in the phase's architecture-doc section.

- `arm-none-eabi-size` of all four ELFs, and `.bss` and `.text` deltas against the plain builds.
- `nm --size-sort` of radio symbols, summed per module.
- `python3 scripts/check_ram_placement.py` on all four ELFs, with `.data` unchanged.
- From a radio plus loop-prof build, the `LP_WIRELESS` worst time and the quiet-pass time, read with the `DIAG.LOOP_PROF_*` commands.

**Standard exit gates** apply to every phase in addition to its own. Host tests pass under ASan and UBSan. Both radio builds compile with no new warnings. The plain builds are byte-identical, or differ only by shared refactors listed in the phase. `tools/dspi_test` default run on the radio build passes with the same count as the plain baseline. `current_architecture.md` is updated. Nothing is committed without an explicit instruction from the user.

## 7. Phases

### Phase E: AirPlay pacing experiment (parallel, no firmware)

**Goal.** Decide whether AirPlay 1 stays in scope, before any AirPlay code exists (lead decision 9, research_codecs_airplay.md 8).

**Scope.** Capture real Apple sender sessions against an AirPlay 1 receiver on the Mac. Measure how far ahead of real time the audio arrives. Also confirm current iOS still lists an AirPlay 1 receiver.

**Files.** `tools/airplay_probe/raop_pacing.py` (stdlib only, reads a pcap). `tools/airplay_probe/README.md` with the procedure.

**Work items.**
1. Write `raop_pacing.py`. Parse pcap, select RTP audio (payload type 0x60, marker 0xE0) from the sender, and compute the lead L(t) = (RTP samples received by t) / 44100 minus (t minus t0). Report max L, the lead after 3 s, the steady packet rate, arrival jitter, and behaviour after FLUSH and resume.
2. Write the README procedure below.

**Host tests.** Run the script on a synthetic pcap generated by a small helper (paced and burst cases) and check it reports both correctly.

**Hardware test.** No DSPi involved.
1. The user installs an AirPlay 1 (classic) build of shairport-sync on the Mac and Wireshark or tcpdump. This is a download the user performs.
2. Start shairport-sync. Run `sudo tcpdump -i en0 -w raop_ios.pcap host <iphone-ip>`.
3. On the iPhone (current iOS), pick the receiver, play 60 s of music, pause 10 s, resume, skip a track, stop. Repeat from the Mac Music app into `raop_mac.pcap` if a second Mac is available.
4. Run `python3 -I tools/airplay_probe/raop_pacing.py raop_ios.pcap`.

**Pass criteria.** AirPlay stays in scope if max L stays at or below 100 ms after the first 100 ms of every session, on every sender tested. The receiver must also appear in the iPhone's AirPlay list. If L reaches seconds, AirPlay is dropped or re-scoped (decision D6).

**Measure.** Max L, steady rate, iOS and macOS versions, whether the receiver is listed.

**Risks.** The homebrew shairport-sync may be built with AirPlay 2, which changes the protocol. A capture on one iOS version says nothing about the next.

**Exit criteria.** A recorded verdict in this file's Phase 11 entry, with the numbers.

### Phase 0: Build variant, pins, bus driver and non-blocking radio boot

**Goal.** A Pico W build that powers the radio, uploads the firmware without stalling audio, reads back its version and MAC, and blinks the LED through the radio. The bus design assumption (clock pause mid-transfer) is proven.

**Scope.** Build plumbing, pin fixes, PIO and DMA bus, gSPI framing, SDPCM control channel, boot through `WLC_UP` and PM0, a diagnostic page, and measurement hooks. No Wi-Fi join and no Bluetooth.

**Files.** New: `radio_gspi.pio`, `radio_pio_bus.c`, `radio_port.c`, `radio_blob.S`, `radio_bus.c`, `radio_boot.c`, `radio_sdpcm.c`, `radio_svc.c`, `wireless.c`, `vc_page_radio.c`, `pages/radio.def`, `tools/radio_blob/extract_blob.py`, `tools/radio/radio_status.py`, `tools/radio/compare_plain_build.sh`, `tools/radio_test/`. Touched: `CMakeLists.txt`, `main.c`, `vc_pins.c`, `flash_storage.c`, `loop_prof.h`, `scripts/check_ram_placement.py`, `scripts/gen_vendor_protocol.py`.

**Work items.**
1. CMake. `option(DSPI_RADIO ... OFF)` in the existing pattern (research_integration.md 6.7). `DSPI_RADIO_FW_DIR` cache path defaulting to the SDK copy in section 4 item 7. `FATAL_ERROR` if `DSPI_RADIO` is on without `pico_w` or `pico2_w`, or together with `DSPI_WIRECAP`. Add `DSPI_RADIO_BENCH`.
2. Blob extraction. `extract_blob.py` reads the four `.h` arrays using their length macros and writes `fw.bin`, `clm.bin`, `btfw.bin`, `nvram.bin` into the build directory. A custom command runs it. CMake pins the SHA-256 of each file and fails on a mismatch, so a different SDK copy cannot slip in. `radio_blob.S` embeds them with `.incbin` into `.rodata`, never the RAM pull list. Nothing blob-derived is committed.
3. Pin fixes, all under `#if !DSPI_RADIO` so plain builds do not change. The four `main.c` sites, and GPIO 29 rejection in `is_valid_gpio_pin()` on RP2350 radio builds. Add `PIN_FN_RADIO` claims for 23, 24, 25 and 29 in `add_ctrl_claims()` so `SYS.PIN_CLAIMS` shows them (append-only value, Console follow-up).
4. `compare_plain_build.sh`. Builds `build-rp2040` and `build-rp2350` with and without the change, then diffs section sizes and `objdump -d`, ignoring the build-info strings.
5. `radio_gspi.pio`. Six instructions, side-set clock, written from research_bus.md 2.8. Loaded first in `core0_init()` at fixed offset 0 on PIO1, SM0 claimed, integer divider 4.
6. DMA. Claim channel 2 (RP2040) or 4 (RP2350) at a fixed number in `core0_init()` after `usb_sound_card_init()`, beside the soft VCXO claims.
7. `radio_pio_bus.c`. Asynchronous transfers. A transfer starts, the main loop continues, the next pass checks completion. Header-first reads stall the PIO with CS low across passes (research_bus.md 2.9). Little-endian 32-bit mode with status enabled (research_bus.md 2.2, 2.5).
8. `radio_bus.c`. Command words, F0, F1 and F2 helpers, the 16-bit swapped bring-up mode, the window cache.
9. `radio_sdpcm.c`. SDPCM, CDC and BDC framing, credits, flow control, one ioctl in flight, request id matching, event frame parse (research_bus.md 5).
10. `radio_boot.c`. One step per pass, every wait a deadline, every step with a timeout and an error code. Sequence per research_bus.md 1.3, 2.6, 3.4, 4.1 to 4.4, then research_wifi.md 1.3 steps 1 to 10. Country `XX`. Event mask from research_wifi.md 1.5. `WLC_SET_PM` 0. `cur_etheraddr` and the `ver` iovar. Then `gpioout` to set radio GPIO 1 high (SMPS PWM mode) and drive the LED on radio GPIO 0. The CLM goes in two chunks to fit the 640-byte buffer.
11. `wireless.c`. `wireless_init()` at the end of `core0_init()`, after `preset_boot_load()` and `notify_init()`. `wireless_poll()` in `LP_TRANSPORTS` beside `uart_ctrl_poll()`. `wireless_flash_quiesce()` and `_resume()` called from `flash_program_staged()`. LED heartbeat at 1 Hz once up, fast blink on boot error.
12. RADIO page (0x0D), built only with `DSPI_RADIO`. `STATUS` 0x10 GET (boot state, last error, failing step, boot ms, chip id, MAC, flags). `FW_VERSION` 0x11 GET (radio `ver` string, 64 bytes). `BUS_STATS` 0x12 GET (transfers, F2 frames in and out, status errors, credit stalls, worst service us, worst boot step us). `RESTART` 0x13 SET, `VC_F_USB_ONLY`, power-cycles and re-boots the radio.
13. Bench DIAG commands under `DSPI_RADIO_BENCH`. `RADIO_BUS_PAUSE` 0x70 SET holds an F1 or F2 read stalled for N ms across passes, then checks the result. `RADIO_UPLOAD_VERIFY` 0x71 SET reads chip RAM back and compares a CRC with the blob.
14. Measurement hooks. `LP_WIRELESS` in `loop_prof.h`. `check_ram_placement.py` detects `-radio` paths like the loopback variant and skips the baseline comparison. `gen_vendor_protocol.py` accepts the `#ifdef` blocks and the registry JSON is regenerated.
15. `radio_status.py`. Prints status, version, MAC and bus stats. Options `--watch`, `--restart N`, `--pause-test`, `--verify`, `--flash-stress`.

**Host tests.** `radio_bus_test.c` checks command word encoding against research_bus.md 2.1, swap mode, window cache writes only changed bytes, and that no transfer crosses a 32 KB window. `radio_sdpcm_test.c` checks header build and parse, the length complement, credit acceptance and wrap, flow-control stop, ioctl id matching, and the event parse with a known frame. `radio_boot_test.c` runs the boot machine against `fake_radio.c` to `UP`, and through each injected failure (no 0xFEEDBEAD, ALP timeout, HT timeout, F2 never ready, ioctl error) to the right error code. It also checks that no step exceeds a modelled time budget.

**Hardware test (RP2040 Pico W).** Flash `build-rp2040-radio-bench` (radio plus bench).
1. `radio_status.py`. Pass: state `UP`, chip 43439, version string contains `7.95.61`, MAC with a Raspberry Pi OUI, boot 0.6 to 1.5 s, zero errors.
2. Watch the on-board LED. Pass: 1 Hz blink.
3. `radio_status.py --restart 100`. Pass: 100 of 100 reach `UP`, worst boot recorded.
4. `radio_status.py --pause-test`. 100 runs each of a 1, 10 and 50 ms stall mid F1 and mid F2 read. Pass: zero mismatches, test register reads 0xFEEDBEAD after each.
5. `radio_status.py --verify`. Pass: CRC match.
6. `radio_status.py --flash-stress`. Writes `SYS.DEVICE_NAME` at random moments during 50 radio restarts, then restores the name. Pass: every boot reaches `UP`, no watchdog reset (uptime continuous), no hard fault.
7. PIO1 coexistence. With the radio up, switch the input to I2S in external-clock mode, then S/PDIF, then USB, 20 times (no source needed). Pass: no PIO allocation panic, radio stays `UP`, bus stats keep counting.
8. Audio. On `build-rp2040-radio-loopback`, play a sine over USB while `--restart 50` runs, and run the loopback continuity check. Pass: zero discontinuities.
9. `python3 -m tools.dspi_test.run` on the radio build. Pass: same count as the plain baseline, apart from tests that assign GPIO 29 on RP2350.

**Measure and record.** Boot time distribution. `.bss` delta (target under 300 B). `.text` delta (blob 239,774 B plus code). `.data` delta 0. RP2040 quiet-pass time with and without radio (the first RP2040 figure on record). `LP_WIRELESS` worst during boot and idle. Worst boot step. PIO1 instruction map in the worst receiver state.

**Risks.** The clock pause fails at 50 ms (fall back to two F2 commands, research_bus.md 2.9). 38.4 MHz misbehaves with this program variant (try the alternative sample point, then divider 5). The NVRAM strap inference is wrong (research_bus.md 1.3 step 3).

**Exit criteria.** All nine tests pass. RP2350 radio build compiles. `compare_plain_build.sh` shows no difference beyond build info.

### Phase 1: Bluetooth controller bring-up on the shared bus

**Goal.** The Bluetooth controller runs beside idle Wi-Fi, answers HCI, and reports its feature masks. Wireshark reads a full HCI trace.

**Scope.** Patch load, Bluetooth start, ring transport, HCI init to scan disabled, btsnoop capture. No pairing, no profiles.

**Files.** New: `bt_ring.c`, `bt_hci.c`, `bt_snoop.c`, `tools/radio/bt_snoop_dump.py`. Touched: `radio_boot.c`, `radio_svc.c`, `radio.def`.

**Work items.**
1. Patch record parser in `radio_boot.c` (research_bus.md 6.2), with read-modify-write alignment and 64-byte F1 writes (6.3).
2. Bluetooth start sequence (research_bus.md 6.3 steps 2 to 8), with F1 interrupt enable and the 0x20 host mask (4.1 steps 9 and 10).
3. `bt_ring.c` per research_bus.md 6.4. Host control kept as a write-only shadow.
4. `radio_svc.c` drains one Bluetooth record per pass when SDIO interrupt bit 5 is set, and interleaves fairly with F2.
5. `bt_hci.c` init per research_bluetooth.md 1.2 steps 1 to 24, ending with `Write_Scan_Enable` 0x00. BD_ADDR is the Wi-Fi MAC plus one via 0xFC01 (1.3). ACL credits capped at 3 (1.5).
6. `bt_snoop.c`, bench only. A 4 KB RAM ring of btsnoop records, read through `DIAG.BT_SNOOP_READ` 0x72. `bt_snoop_dump.py` writes a `.btsnoop` file.
7. `RADIO.BT_STATUS` 0x50 GET (state, BD_ADDR, HCI and LMP versions, 8-byte feature mask, LE feature mask, ACL and LE buffer sizes, hardware error count). Bench `DIAG.BT_SCAN_FORCE` 0x73 SET sets scan enable directly.

**Host tests.** `bt_ring_test.c` with records that wrap at 4,096, a full ring, the 4-byte gap rule and doorbell toggles. `radio_boot_test.c` parses the real patch file (34 records, 4 type-4 and 30 type-0, 6,746 data bytes, research_bus.md 6.2). `bt_hci_test.c` runs the init sequence against scripted Command Complete events, including a Hardware Error.

**Hardware test.**
1. `radio_status.py --bt`. Pass: BD_ADDR equals MAC plus one, HCI init complete. Record EDR 2M and 3M, 3-slot and 5-slot EDR, LE, SSP, LE data length extension and LE 2M PHY bits.
2. `radio_status.py --restart 100 --bt`. Pass: 100 of 100.
3. `bt_snoop_dump.py out.btsnoop`, open in Wireshark. Pass: every init command and its Command Complete decode.
4. `DIAG.BT_SCAN_FORCE 3`. Pass: an iPhone and an Android phone list `DSPi-xxxx` with an audio icon (pairing fails, expected).
5. Soak 30 minutes with inquiry scan on and Wi-Fi idle, with `--flash-stress` running. Pass: zero Hardware Error events, zero ring index faults, radio and controller both up.

**Measure.** Bluetooth start time, `.bss` and `.text` deltas, `LP_WIRELESS` worst with the ring active.

**Risks.** The SDK's reported host-control corruption under load (research_bus.md 6.3). No 3 Mbps EDR, which would cap LDAC at 660 kbps.

**Exit criteria.** Five tests pass. Feature masks recorded in the architecture doc and in Phase 12's risk list.

### Phase 2: Wi-Fi join from USB-supplied credentials

**Goal.** Console (or a script) sends credentials over USB. The device stores them, joins, reports link state, rejoins after loss, and reports a wrong passphrase.

**Scope.** Radio settings sector, credential commands, join state machine, link status, notification. No IP.

**Files.** New: `radio_store.c`, `wifi_join.c`, `tools/radio/wifi_setup.py`. Touched: `flash_storage.c`, `notify.h`, `notify.c`, `radio.def`, `vc_page_radio.c`.

**Work items.**
1. `radio_store.c`. Sector at `RADIO_SECTOR_OFFSET = PRESET_BASE_OFFSET - 4096` with a `_Static_assert` that it clears the preset region and the image. Layout v1 holds magic, version, CRC, SSID (32), passphrase or PMK (64), passphrase kind, country (4), Wi-Fi enable, control enables, token (8), bonds (8 × 26), BLE static address (6), and reserved space. Writes are deferred to the main loop and go through `flash_program_staged()`, so each is a normal full completion. Factory reset behaviour per decision D2.
2. RADIO commands. `WIFI_SSID` 0x20 GET and SET (SET `VC_F_USB_ONLY`). `WIFI_PASSPHRASE` 0x21 SET only, `VC_F_USB_ONLY`, two 32-byte halves by `wValue`, never readable on any transport. `WIFI_COUNTRY` 0x22. `WIFI_COMMIT` 0x23 SET (store and join). `WIFI_FORGET` 0x24 SET. `WIFI_STATUS` 0x25 GET (state, fail reason, attempts, RSSI, channel, BSSID). `WIFI_ENABLE` 0x26.
3. 64 hex characters are converted to a 32-byte PMK and sent with flags 0 (research_wifi.md 1.6 notes).
4. `wifi_join.c`. Join order per research_wifi.md 1.6, outcome rules per 1.8, wrong-passphrase rule after three consecutive handshake timeouts or reason-2 deauths, reconnect with 1 s to 30 s back-off per 1.9. Auto-join at boot from stored credentials. The join holds while a flash write is pending.
5. `NOTIFY_EVT_RADIO` with a push and a `notify_peek_next_for` case (project gotcha). Payload carries Wi-Fi state and reason.

**Host tests.** `wifi_join_test.c` checks the exact ioctl sequence for open, WPA2, WPA3-only and mixed. Scripted event sequences produce success, not found, three wrong-passphrase attempts, link loss and back-off. `radio_store_test.c` checks layout size, CRC, corruption fallback and version bump handling.

**Hardware test.**
1. `wifi_setup.py --ssid <name> --country GB` (passphrase read with `getpass`, never on the command line). Pass: `WIFI_STATUS` shows joined, RSSI between -30 and -80 dBm, channel. The router's client list shows the MAC from Phase 0.
2. Wrong passphrase. Pass: `AUTH_FAILED` within 60 s and retries stop.
3. Power-cycle the router. Pass: rejoin within 60 s of the AP returning.
4. Reboot DSPi. Pass: joined within 10 s of boot, no USB action.
5. Repeat test 1 on an open guest network and, if the router offers it, WPA3.
6. A USB GET of `WIFI_PASSPHRASE`. Pass: refused with a direction error.
7. Audio continuity (loopback build) during 20 join and forget cycles. Pass: zero discontinuities apart from the expected fade at each commit, and the inter-slot alignment check from `tools/dspi_test` passes.

**Measure.** Join time (open and WPA2), `.bss` and `.text` deltas, `LP_WIRELESS` worst during join.

**Risks.** Wrong-passphrase signatures differ between routers. The minimal CLM may reject some country codes (research_wifi.md 1.4).

**Exit criteria.** Seven tests pass. Country codes that fail are listed in the architecture doc.

### Phase 3: Minimal IP stack

**Goal.** The device holds a DHCP lease, answers ARP and ping, and survives a noisy network with audio intact.

**Scope.** Ethernet, IPv4, ARP, ICMP echo, UDP, DHCP client. No control traffic yet.

**Files.** New: `net_ip.c`, `net_dhcp.c`. Touched: `radio_svc.c`, `radio.def`.

**Work items.**
1. Frame RX through `RadioRx`. Peek the Ethernet and IP headers, dispatch, discard anything else or oversized through the sink.
2. IPv4 receive checks and send rules per research_wifi.md 5.1. Drop fragments.
3. ARP replies, probe defence and gratuitous announce, no ARP cache (5.2). Store the router MAC from the DHCP ACK frame.
4. ICMP echo reply.
5. UDP with checksums (5.3).
6. DHCP client per 5.4, with a short parameter list, broadcast flag, ARP probe of the offered address, T1 and T2 renewal and restart on every link up.
7. `RADIO.NET_STATUS` 0x30 GET (IP, mask, router, server, lease left, frames in, dropped, discarded oversize, ARP replies, echoes).

**Host tests.** `net_ip_test.c` checks RFC 1071 checksum vectors, the ARP reply bytes, fragment drop, and malformed headers. A fuzz loop feeds one million random frames under ASan and UBSan. `net_dhcp_test.c` checks DISCOVER and REQUEST encodings, OFFER and ACK parsing with options past the 640-byte buffer, NAK, renewal timing and xid mismatch.

**Hardware test.**
1. `radio_status.py --net`. Pass: lease held, address matches the router's list.
2. `ping -c 1000 -i 0.05 <ip>` from the Mac. Pass: loss at or below 1 %, median RTT under 10 ms.
3. `sudo ping -f -c 20000 <ip>` while USB audio plays on the loopback build. Pass: zero audio discontinuities, `LP_WIRELESS` worst under 100 us.
4. Leave running across a lease renewal (shorten the lease on the router if possible). Pass: renewal without an address change.
5. Unplug the router's uplink only, then the router. Pass: lease recovers after link up.

**Measure.** Frames per second at ping flood, `LP_WIRELESS` worst and mean under flood, `.bss` and `.text` deltas.

**Risks.** The firmware may not pad short frames (research_wifi.md 5.1). Unwanted broadcast load on busy networks.

**Exit criteria.** Five tests pass.

### Phase 4: UDP control transport with security

**Goal.** Every vendor command reachable over USB is reachable over UDP, except the wired-only set, behind an enable switch and a token.

**Scope.** New control sources, `ctrl_wire` framing, allow-list flag, chunked bulk off USB, notifications to a registered peer.

**Files.** New: `ctrl_wire.c`, `ctrl_radio.c`, `tools/radio/udp_ctrl.py`, a UDP transport in `tools/dspi_test/device.py`. Touched: `vc_ctrl.h`, `vc_core.h`, `vc_core.c`, `notify.h`, `notify.c`, `vc_bulk.c`, page `.def` files, `radio.def`.

**Work items.**
1. `CTRL_SOURCE_UDP` 4 and `CTRL_SOURCE_BLE` 5, with `VC_NUM_SOURCES`, the bulk owner and the reboot mask following (research_integration.md 1.2).
2. `VC_F_WIRED_ONLY`, refused for UDP and BLE in `vc_check()` beside line 134. It expands to 0 on non-radio builds so plain command tables stay identical. Tag `SYS.ENTER_BOOTLOADER`, every pin SET, the clock page, `XPORT.*` SETs and factory reset per decision D8. Radio credentials, enables, token and pairing already carry `VC_F_USB_ONLY`. *Superseded 2026-12-10 (owner decision):* only `SYS.ENTER_BOOTLOADER` keeps `VC_F_WIRED_ONLY`; the USB-only flags are unchanged (current_architecture.md "Wired-only commands").
3. `ctrl_wire.c`. Header per research_wifi.md 8.2 with an 8-byte token (section 4 item 10). Reply per 8.3. New status codes `0x08 AUTH` and `0x09 DISABLED`. Dedupe on `(last_seq, last_status)` (8.6). DISCOVER answered only while enabled. HELLO registers the notification peer, which expires after 10 s (8.8). Unauthenticated replies are capped at the DISCOVER size. Bad tokens are rate-limited to 8 per 10 s per source address, constant-time compare.
4. `RADIO.CTRL_CONFIG` 0x40 (UDP and BLE enables, port), `VC_F_SET_USB_ONLY`. `RADIO.CTRL_TOKEN` 0x41 SET only, `VC_F_USB_ONLY`. `RADIO.CTRL_STATUS` 0x42 GET (peer, counters, rejects by reason).
5. Chunk sessions in `vc_bulk.c` keyed by owner, with the external 500 ms stale rule and one session at a time. `vc_bulk_ext_check()` admits the chunk command for the radio sources. `vendor_is_bulk_set()` stays table-free. This is a shared refactor. USB behaviour must not change.
6. `NOTIFY_CONSUMER_UDP`, active while a peer is registered, pushed only when no reply is pending, one packet per datagram (research_wifi.md 8.4, 8.8).
7. `ParamSource` tags `PARAM_SRC_UDP` and `PARAM_SRC_BLE`, and cases in `vc_param_src()`.
8. A UDP transport in `tools/dspi_test/device.py`, so the existing suite runs over Wi-Fi.

**Host tests.** `ctrl_wire_test.c` checks header parse, token reject, dedupe of a repeated SET, BUSY retry, DISCOVER silence while disabled, the reply cap, and the rate limiter. A stub dispatcher records calls.

**Hardware test.**
1. With control disabled, `udp_ctrl.py discover`. Pass: no reply.
2. Enable and set the token over USB with `udp_ctrl.py provision`. Pass: DISCOVER answers. A request with a wrong token gets `AUTH`.
3. `python3 -m tools.dspi_test.run --transport udp --host <ip>`. Pass: same pass count as USB, and every wired-only command reports blocked.
4. `udp_ctrl.py soak --n 10000` of random GET and SET pairs with 10 % of replies dropped by the client. Pass: zero mismatches, zero duplicate executions.
5. `STORE.ALL_PARAMS` read in chunks over UDP and over USB. Pass: identical bytes. A chunked SET round trip leaves the state unchanged.
6. Change volume over USB while a UDP peer is registered. Pass: the event arrives within 50 ms. The peer expires 10 s after its last HELLO.
7. Run Console on USB and the UDP soak together. Pass: BUSY retries only, no errors, audio continuous.

**Measure.** Round-trip latency median and 99th percentile, bulk transfer time, `LP_WIRELESS` worst under soak.

**Risks.** Chunk session refactor regresses USB. The port choice (D4).

**Exit criteria.** Seven tests pass. USB bulk tests in `tools/dspi_test` pass on both plain builds after the shared refactor.

### Phase 5: Discovery and the Console Wi-Fi transport

**Goal.** Console finds the device by name with no address typed, on networks with and without multicast.

**Scope.** mDNS and DNS-SD responder with IGMP. DISCOVER broadcast already exists from Phase 4.

**Files.** New: `net_mdns.c`. Touched: `net_ip.c`, `radio_boot.c` (`mcast_list`), `radio.def`.

**Work items.**
1. Add `01:00:5e:00:00:fb` to `mcast_list` and send IGMP reports, answering general queries (research_wifi.md 5.7, 5.8).
2. Responder for `<host>.local` A (with NSEC for AAAA), `_dspi._udp` PTR, SRV and TXT, and the services meta query, with additional records (5.7 table).
3. Probe and announce, conflict renaming, goodbye on disable, known-answer suppression, legacy unicast replies, per-record rate limit.
4. Host name from the MAC suffix. Advertise only while Wi-Fi control is enabled.
5. `RADIO.NET_STATUS` gains the mDNS name and counters.

**Host tests.** `net_mdns_test.c` compares each response to expected bytes, checks compression pointers, the known-answer rule, the legacy port case and conflict handling.

**Hardware test.**
1. `dns-sd -B _dspi._udp` and `dns-sd -L <instance> _dspi._udp`. Pass: one instance, port and TXT correct.
2. `ping dspi-xxxx.local`. Pass: resolves and answers.
3. Disable control over USB. Pass: the instance disappears from the browse within 2 s.
4. Leave browsing for 30 minutes. Pass: still resolvable at the end.

**Measure.** Response latency, `.text` delta.

**Risks.** IGMP snooping on the user's AP. Console's Wi-Fi transport is a separate project.

**Exit criteria.** Four tests pass. Console Wi-Fi transport work is handed off (section 8.5).

### Phase 6: Bluetooth audio with SBC

**Goal.** A phone pairs, streams SBC, and DSPi plays it cleanly with the servo tracking the phone's clock. Bonded phones reconnect without user action.

**Scope.** Input source integration, jitter ring and estimator, pairing, L2CAP, SDP (three records), AVDTP with one SBC endpoint, delay report, reconnect, SBC decoder. AVRCP comes in Phase 7.

**Files.** New: `bt_sec.c`, `bt_l2cap.c`, `bt_sdp.c`, `bt_avdtp.c`, `bt_a2dp_media.c`, `wl_jitter.c`, `wl_source.c`, `codec/sbc_dec.c`, `tools/radio/bt_audio_check.py`. Touched: `audio_input.h`, `audio_input.c`, `input_capture_arena.h`, `input_source_names.h`, `control_surfaces_nouns.c`, `main.c`, `output_latency.c`, `input_servo.c`, `radio_store.c`, `radio.def`.

**Work items.**
1. Source enum rework, a shared refactor. Bound `input_source_is_spdif()` by `INPUT_SOURCE_SPDIF4`. Make `INPUT_SOURCE_MAX` a separate constant. Reserve `INPUT_SOURCE_BLUETOOTH` 7 and `INPUT_SOURCE_AIRPLAY` 8 in every build, but extend the valid range only on radio builds. Follow through `VC_A_SOURCE`, `input_source_valid()` and the Control Surfaces noun size (research_integration.md 2.4). Names per decision D3.
2. Arena member `wireless` and owner `INPUT_ARENA_WIRELESS`, with the static asserts.
3. `wl_jitter.c`. Byte ring with commit and rewind. The estimator turns long-term fill slope into `actual_freq` for `input_servo_apply(actual_freq, -1)`, and seeds with `input_servo_seed()` at lock (research_integration.md 2.6).
4. `wl_source.c`. Switch handler branches (stop foreign, start, stop, default names, `perform_rate_change()` from the negotiated rate). Completion goes through the source's own prefill handshake, never a shortcut past `complete_pipeline_reset()` (hard constraint). The producer poll lives in `pipeline_service_producer()`, and `radio_svc` also runs inside the flash bracket's spin loops so the 4 KB ring drains during fades. During the blackout itself nothing runs and the radio holds data. Bar the 0.67 and 1 ms latency options. Apply the decode floor if a slice exceeds the background budget.
5. `bt_sec.c`. Four-event Just Works responder (research_bluetooth.md 2.1), key size check with disconnect below 7 bytes, bonded reconnection (2.2). Bonds go to the radio sector. A key arriving while streaming waits in the 26-byte pending record until the stream is suspended or closed, so the flash completion does not interrupt playback.
6. `bt_l2cap.c` per research_bluetooth.md 3.2 to 3.4. Media MTU 1005.
7. `bt_sdp.c` with the SDP server, A2DP sink and Device ID records (4.4), filtering and continuation (4.7). The two AVRCP records follow in Phase 7 with a ServiceDatabaseState bump.
8. `bt_avdtp.c` with one SBC SEP, every signal in 5.7, RECONFIGURE, and DELAYREPORT (5.8) carrying ring target plus pipeline latency.
9. `bt_a2dp_media.c`. RTP plus SBC header straight into the ring as fragments arrive (5.9).
10. `codec/sbc_dec.c`. Fixed point, 16-bit coefficients and 32-bit accumulation, all four channel modes, both subband counts, all block counts (research_codecs_airplay.md 3). One implementation for both platforms.
11. Scan policy. 0x00 when Bluetooth is not the selected input, 0x02 when it is, 0x03 during a 120 s pairing window opened by `RADIO.BT_PAIR` 0x51 (`VC_F_USB_ONLY`).
12. Reconnect. On selecting Bluetooth, or booting with it selected, page the most recent bond, with collision handling (research_bluetooth.md 8.3).
13. Second-phone policy per decision D5.
14. `RADIO.BT_STREAM_STATS` 0x54 GET (connection, codec, rate, bitrate, ring fill ms, overflows, underruns, servo ppm, decode us per frame). `RADIO.BT_BONDS` 0x52 GET (addresses only). `RADIO.BT_FORGET` 0x53 SET (`VC_F_USB_ONLY`). `RADIO.BT_ENABLE` 0x55.
15. Bench `DIAG.CODEC_BENCH_RUN` 0x74 and `_RESULT` 0x75. Decode embedded frames and report cycles, like `DIAG.AC3_BENCH_*`.
16. `bt_audio_check.py`. Captures the loopback stream with sounddevice, finds the test tone, counts discontinuities, and logs `BT_STREAM_STATS` once a second.

**Host tests.** `bt_l2cap_test.c` covers configuration in both orders, unknown options, the info requests and PSM rejects. `bt_sdp_test.c` covers Android-style and iOS-style searches, attribute ranges and continuation, against the byte strings in research_bluetooth.md 4.4. `bt_avdtp_test.c` covers discover to start, suspend, reconfigure, abort at each state and link loss. `bt_sec_test.c` covers first pairing, bonded reconnect and a key arriving while streaming. `bt_a2dp_media_test.c` covers SBC packets split across ACL fragments, padding and CSRC handling. `sbc_dec_test.c` decodes vectors made with ffmpeg's SBC encoder across every mode and compares with ffmpeg's decoder output (SNR above 90 dB). `wl_jitter_test.c` simulates a phone clock at plus and minus 200 ppm with bursty arrival and 45 ms gaps, and checks convergence within 30 s and fill held within plus or minus 20 ms.

**Hardware test.** Radio plus loopback build. An Android phone, an iPhone if available, a Mac, and a Linux PC with PipeWire if available. Each phone plays a 1 kHz sine file and then music.
1. Open the pairing window with `radio_status.py --bt-pair`, pair from the phone. Pass: paired, bond listed, survives a DSPi reboot.
2. `bt_audio_check.py --minutes 10` per phone. Pass: zero discontinuities, servo converged within 30 s, ring fill within target plus or minus 20 ms.
3. Pause and resume 20 times. Pass: audio resumes every time.
4. Reboot DSPi with Bluetooth selected. Pass: the phone reconnects within 10 s with no tap.
5. Switch inputs USB to Bluetooth to USB 20 times. Pass: no fault, and the inter-slot alignment check passes after each switch.
6. Write `SYS.DEVICE_NAME` during streaming 10 times. Pass: one fade and restart each time, zero ring overflows, alignment check passes.
7. The Mac streams at 48 kHz and the phone at 44.1 kHz. Pass: both rates play.
8. Walk out of range until the link drops, then return. Pass: reconnect without re-pairing.

**Measure.** SBC decode cycles per frame on RP2040 and percent of Core 0, `LP_WIRELESS` and producer worst, arena bytes used, `.bss` and `.text` deltas, ring depth at the default target.

**Risks.** Phone-specific quirks (research_bluetooth.md 8). The estimator interacting badly with the servo. The Raspberry Pi OUI in Android's interop table (8.2).

**Exit criteria.** Eight tests pass on at least an Android phone and an iPhone, or the missing device is recorded as an open test debt. Plain builds pass `tools/dspi_test` after the enum refactor.

### Phase 7: Phone volume via AVRCP absolute volume

**Goal.** Phone volume buttons drive DSPi's user volume, and DSPi volume changes move the phone's slider.

**Files.** New: `bt_avrcp.c`. Touched: `bt_sdp.c`, `bt_l2cap.c` (PSM 0x0017), `usb_audio.c`, `radio_store.c`, `radio.def`.

**Work items.**
1. Add the AVRCP Target (Category 2) and Controller records, and bump ServiceDatabaseState (research_bluetooth.md 4.2, 4.4).
2. `bt_avrcp.c` with the command set in research_bluetooth.md 6.4, always replying (6.5).
3. Volume curve from 0..127 to dB, -60 dB at 1, 0 dB at 127, 0 mutes (6.6), routed to `update_user_volume()`.
4. Local volume changes from USB, Console, IR or a control surface send CHANGED on the pending registration.
5. Last volume stored per bond and returned in the first INTERIM.

**Host tests.** `bt_avrcp_test.c` checks every exchange in 6.4 byte for byte, unknown PDU rejects, fragmented command discard, and the curve.

**Hardware test.**
1. Phone volume buttons, Android and iPhone. Pass: `ROUTE` user volume over USB follows each step.
2. Set user volume over USB. Pass: the phone slider moves.
3. Phone at 50 %. Pass: loopback level matches the mapped dB once, not twice (the phone sends full scale).
4. An iPhone bonded under Phase 6 firmware. Pass: absolute volume works after flashing Phase 7 without forgetting the device.

**Measure.** `.text` delta, round-trip time of a volume step.

**Risks.** Android interop table, missing CT record version handling.

**Exit criteria.** Four tests pass.

### Phase 8: BLE control transport

**Goal.** Console controls the device over BLE, including during Bluetooth audio and Wi-Fi control.

**Files.** New: `bt_le.c`, `bt_gatt.c`, `tools/radio/ble_ctrl.py`. Touched: `bt_hci.c`, `bt_l2cap.c`, `ctrl_radio.c`, `notify.h`, `radio.def`.

**Work items.**
1. Random static address generated once and stored in the radio sector (research_bluetooth.md 7.5).
2. Advertising per 7.1, only while BLE control is enabled. Longer interval while streaming.
3. The GATT database in 7.2 with Service Changed from the first release. ATT PDUs in 7.3, server MTU 247.
4. SMP refused, LTK requests refused (3.6).
5. `CTRL_SOURCE_BLE` through `ctrl_wire.c`, same header and token as UDP. Chunk sessions as for UDP. `NOTIFY_CONSUMER_BLE` delivered as notifications.

**Host tests.** `bt_gatt_test.c` covers discovery sequences from iOS and Android, MTU exchange, writes, CCCD, and error codes. `bt_le_test.c` covers advertising data bytes.

**Hardware test.** The user installs `bleak` into `/Users/weeblabs/venv` (a download the user performs).
1. Enable BLE control over USB. Pass: nRF Connect or LightBlue lists the service. With BLE disabled it is absent.
2. `python3 -m tools.dspi_test.run --transport ble`. Pass: same results as UDP.
3. 1,000 BLE round trips while SBC streams and a UDP soak runs. Pass: zero audio discontinuities, zero errors, median round trip under 100 ms.

**Measure.** BLE round-trip latency alone and during streaming, `.text` delta.

**Risks.** Coexistence of BLE, A2DP and Wi-Fi on one antenna. Android picking BR/EDR transport (Console must force LE).

**Exit criteria.** Three tests pass. The Console BLE transport is handed off.

**Status (2026-12-12).** Built, host-tested, and run on hardware on RP2040 only (Pico W, one macOS central through `bleak`, results in `bench_results/ble_ctrl_2026-12-12`). Hardware test 1 passed on that central (advertising, the address, 3 of 3 toggles and a reboot); no phone app was used. Test 2 matched the UDP run apart from one timing-sensitive analyser test. Test 3 ran as 1,000-operation soaks (0 errors, 0 resends, 60 ms median) without SBC streaming, so its coexistence half is still owed, as are RP2350 and any phone. Later the same day three client traps were closed, and all three passed on the same unit on 2026-12-13 (`bench_results/ble_traps_2026-12-13`): a request is not run while reply notifications are off, a half-gathered request is dropped after 2 s, and a central with no request for 30 s is disconnected. Both platforms build clean, and `bt_gatt_test`, `bt_le_test` and the cross-transport holder cases in `ctrl_wire_test` pass in `tools/radio_test/run.sh`. Design and costs: `current_architecture.md` "BLE control transport (Phase 8)". Wire contract: `Documentation/Features/ble_control_spec.md`.

Changes from the plan above:

- One holder of control is shared by UDP and BLE (owner decision 2026-12-12). Both transports run at once, and takeover, reclaim and the control-taken notice work across them.
- There is no `NOTIFY_CONSUMER_BLE`. The one network notify consumer serves whichever transport holds control. `notify.h` and `bt_l2cap.c` are untouched, and `bt_hci.c` needed nothing: the LE script steps live in `bt_host.c`.
- A request is dispatched from the radio poll, not from the receive path.
- Messages are capped at 276 B. A GET reply over BLE carries at most 268 B, so `STORE.ALL_PARAMS_CHUNK` goes in 256 B chunks.
- Telemetry to a BLE holder has a 250 ms floor and one 276 B message per part.
- New status command `RADIO.BLE_STATUS` (0x0D48).

**Console contract (BLE transport).** It is a carrier for the existing UDP control protocol, with nothing new to parse.

1. Scan for the 128-bit service UUID `dcdd934e-90a2-4b1b-acfe-65cb2a3eb724` in the advertising data. The scan response carries the unit name. On Android, connect with `TRANSPORT_LE`.
2. Exchange MTU (the server offers 247), discover the service, and write 0x0001 to the CCCD of the reply characteristic `dcdd9350-90a2-4b1b-acfe-65cb2a3eb724` (notify), with a Write Request, before the first request. A request that would be dispatched while that bit is clear is dropped unrun and unanswered.
3. Send every request to the command characteristic `dcdd934f-90a2-4b1b-acfe-65cb2a3eb724`, preferably with write without response. A request is exactly the UDP datagram: the 20 B header with the token, then the payload. Split it into fragments of at most MTU - 4 bytes. Put one header byte before each fragment: 0x80 marks the first fragment, 0x40 the last, and bits 0 to 5 hold the index mod 64. A request that fits in one write uses 0xC0. Send the fragments back to back: a request with no new fragment for 2 s is discarded, and until then nothing comes back from the device.
4. Reassemble notifications the same way. Each finished message is exactly a UDP datagram from the device: a reply (8 B header), a notification (`A5 40`), a control-taken notice (`A5 41`) or a telemetry push (`A5 42`). Drop a message with a gap in the index.
5. Keep at most one request outstanding. Resend on timeout with the same sequence number (about 1 s, since the link layer already retransmits). SET dedupe makes a resend safe. A new request cancels any message the device is still sending: the client sees fragments without a LAST and must discard them, never parse a partial message. A cancelled notification (`A5 40`) or control-taken notice (`A5 41`) is not lost. The device sends it again whole after the reply to the request, so the client simply drops the partial copy. A cancelled telemetry push (`A5 42`) is not resent; the next refresh replaces it.
6. A message is at most 276 B either way. GET `wLength` up to 268 is answered whole. Move `STORE.ALL_PARAMS` in chunks of 256.
7. HELLO with the client ID and name first, as over UDP. Control is shared with Wi-Fi clients: `IN_USE` names the holder, the take flag takes control, and the same client ID on the other transport reclaims silently. Send a request (HELLO works) at least every 10 s to keep control. A disconnect releases it. The device disconnects a central that has sent no request for 30 s (ATT traffic and requests dropped for want of notifications do not count), so a Console that stays connected keeps its 3 s HELLO running and reconnects after an unexpected disconnect.
8. DISCOVER (type 0x10, zero token) works over BLE and returns the same 97 B as over UDP. Holder flags bit 2 (byte 64, value 4) means the holder is on BLE.
9. BLE control is off by default. It is switched on over USB with `RADIO.CTRL_CONFIG` bit 1 (0x02). GET flags value 16 means BLE is live. Open mode and the token are shared with UDP. The link is unencrypted, so the token is visible to a sniffer in range.
10. For telemetry, a BLE holder may subscribe with an interval of at least 250 ms. A smaller interval is raised to 250.

### Phase 9: aptX and aptX HD

**Goal.** Android phones and Linux sources stream aptX and aptX HD. RP2040 inclusion is decided by measured CPU.

**Files.** New: `codec/aptx_dec.c`. Touched: `bt_avdtp.c` (SEPs 3 and 4), `bt_a2dp_media.c`, `wl_source.c`, `CMakeLists.txt` (`DSPI_BT_APTX`).

**Work items.**
1. `aptx_dec.c` with parity sync, circular buffers (research_codecs_airplay.md 4).
2. Device cycle bench through `DIAG.CODEC_BENCH_*` on RP2040 before any integration. Go or no-go per decision D11.
3. SEPs and capability elements per research_bluetooth.md 5.5. aptX has no RTP header, aptX HD has one (5.9).
4. All SEPs marked in use once one is configured (5.4).

**Host tests.** Vectors from ffmpeg's aptX and aptX HD encoders, bit-exact against ffmpeg's decoder. Sync recovery after dropped bytes.

**Hardware test.** Android developer options force each codec. Linux PipeWire if available. Repeat Phase 6 tests 2, 3, 6 and 7 for each codec. Pass as in Phase 6.

**Measure.** Cycles per sample per codec on RP2040, percent of Core 0 at the heaviest DSP preset, arena use.

**Risks.** aptX at 30 to 60 MHz on the M0+ may not fit beside the Q28 pipeline. aptX HD ring at 107 ms is at the limit.

**Exit criteria.** Tests pass on RP2040 for each codec that passes the CPU gate. Failed gates are recorded and the codec becomes RP2350-only.

**Result (2026-12-19, aptX HD wired into the sink; host-tested only).** Details: `current_architecture.md` "Bluetooth aptX HD stream".
- Scope: aptX HD only, RP2350 radio builds (`DSPI_BT_APTX`, default ON with `DSPI_BT_AAC`). Plain aptX and RP2040 are not built. SEID 3 offers 44.1 and 48 kHz stereo. The initiator prefers aptX HD, then AAC, then SBC. `RADIO.BT_APTX_CONFIG` (0x0D5A) switches the endpoint off and `RADIO.BT_APTX_STATUS` (0x0D5B) reports it.
- Memory: no new buffer. Kernel 4,536 B in the arena tail, tables 10,256 B and state 3,300 B in `codec_dec`, a 25,480 B record ring (326 ms at 48 kHz, from the layout) and a 2,048 B int32 stage in the Bluetooth span. `.data` +48 B, `.bss` +12 B. Shipping RP2040 and aptX-off RP2350 images byte-identical.
- Loss: lost blocks counted from RTP time and played as silence, then a decoder restart with a 768-block mute and a 1,024-block ramp, lengths from host convergence measurements [M]. Misalignment is caught by sync parity within 8 blocks.
- Host: `bt_host_test` (aptX build, 109,026 checks), `bt_aptx_test` (24-bit pull bit-exact after the start ramp at both rates, loss, misalignment), `bt_play_test` identical lines, `tools/aptx_test/run.sh` ALL PASS.
- Not done: no hardware run (the injector needs a board with no radio, the bench unit has one), no Android phone or Linux source. CPU about 12 % of core 0 at 48 kHz [E].

### Phase 10: Setup network (provisioning with no computer)

**Goal.** A phone joins the device's own network, a captive page appears, credentials are entered, and the device joins the home network.

**Files.** New: `net_tcp.c`, `net_dhcps.c`, `net_dns.c`, `net_http.c`, portal page constant. Touched: `wifi_join.c`, `radio_boot.c`, `radio.def`, Control Surfaces action list for a start gesture.

**Work items.**
1. AP recipe per research_wifi.md 2.2 (`apsta` stays 1 from boot). AP and station never run together (policy). Open or WPA2 per decision D9. Channel 1, 6 or 11.
2. Single-lease DHCP server (5.5), catch-all DNS (5.6), RST on closed ports.
3. Minimal TCP per 6.1 to 6.6. Four slots, MSS 400, two-segment send window, idle eviction.
4. Streaming HTTP parser and redirect rules (7.2, 7.3). POST form, percent decoding in place.
5. Submit stores credentials through `radio_store` and starts a join. The AP stops after success or after 5 minutes.
6. Start by `RADIO.SETUP_AP` 0x60 (USB) or a Control Surfaces gesture. `RADIO.SETUP_AP_STATUS` 0x61.

**Host tests.** `net_tcp_test.c` covers handshake, retransmit, duplicate SYN, out-of-order drop, zero window, FIN with data and RST. `net_http_test.c` splits requests at every byte boundary. `net_dns_test.c` checks A, AAAA and HTTPS NODATA, and case echo. `net_dhcps_test.c` covers lease and release.

**Hardware test.** Start the setup network. Pass for each of an iPhone, an Android phone, a Mac and a Windows PC if available: the captive page opens within 10 s, submit leads to a home-network join within 30 s, the AP disappears. A 3 KB page loads in under 1 s. Audio stays continuous throughout.

**Measure.** Page load time per OS, `.bss` and `.text` deltas.

**Risks.** iOS pop-up behaviour (research_wifi.md 7.2). Open AP sends the passphrase in the clear.

**Exit criteria.** Tests pass on at least iPhone, Android and Mac.

### Phase 11: AirPlay 1 (RP2350 only, gated on Phase E)

**Goal.** An iPhone or Mac plays music to DSPi over AirPlay 1.

**Gate.** Phase E passed. Otherwise this phase is replaced by decision D6.

**Phase E verdict (2026-12-03): PASS on one iPhone.** Measured with `tools/airplay_probe/raop_stub.py` on the Mac, sender user agent `AirPlay/980.77.1`, two sessions (49 s and 12 s).

- The receiver was listed and connected as a classic AirPlay 1 receiver.
- Audio arrives at playing speed: 125.28 packets/s, max lead 27.6 ms, no gaps, no reordering, no resend requests.
- Arrivals fell behind real time by about 0.2 s once (a 181 ms gap 2 s into the first session). The jitter buffer has to cover that.
- Audio payloads are 44 to 1,424 B (mean 837 to 958 B). The 640 B radio packet buffer cannot hold them.
- The key blob (`rsaaeskey`) is 256 B: the AirPort Express key is RSA-2048, not RSA-1024 as research_codecs_airplay.md 8 assumed.
- The session ran with no timing replies from the sender, which supports "no timing exchange".
- Pause sends FLUSH then TEARDOWN, and resume opens a new session with a new ANNOUNCE, so the key unwrap runs on every resume.
- The first run connected over IPv6 link-local because the Mac advertises both families. A second run against an IPv4-only advertisement (`raop_stub.py --ipv4-only`, 68 s) also passed: the iPhone connected over IPv4, 125.30 packets/s, max lead 25.1 ms, no gaps, largest arrival gap 155 ms, arrivals up to 128 ms behind real time, payloads up to 1,303 B.

**Scope.** Compiled only on RP2350 radio builds (`DSPI_RADIO_AIRPLAY`, unavailable on RP2040). The RP2040 radio build must still compile with it excluded. Hardware testing waits for a Pico 2 W.

**Files.** New: `raop_rtsp.c`, `raop_rtp.c`, `crypto_rsa.c`, `crypto_aes.c`, `codec/alac_dec.c`. Touched: `net_mdns.c`, `net_tcp.c`, `wl_source.c`, `radio.def`.

**Work items.**
1. `_raop._tcp` advertised only while AirPlay is the selected input, with a goodbye on deselect (research_wifi.md 5.7 item 6). TXT `et=0,1` (research_codecs_airplay.md 8).
2. RTSP per research_codecs_airplay.md 8, on TCP with minute-scale idle timeouts.
3. RSA-1024 with CRT as a `BgJob` in bounded steps, for the Apple-Response and the key unwrap.
4. AES-128-CBC with the trailing partial block left clear.
5. RTP audio and resend requests on the control port. No timing exchange.
6. ALAC decoder writing straight into the input block.
7. `SET_PARAMETER` volume to `update_user_volume()`. `RADIO.AIRPLAY_STATUS` 0x70.

**Host tests.** RSA against vectors made with the Mac's `openssl`. AES against FIPS-197. ALAC against ffmpeg's ALAC encoder output. RTSP parsing against the Phase E captures.

**Hardware test (Pico 2 W).** Ten minutes from iPhone and Mac with `bt_audio_check.py --source airplay`. Pass: zero discontinuities, session start under 1 s, receiver disappears from the AirPlay list within 2 s of deselecting.

**Measure.** RSA time per operation, AES and ALAC CPU, ring depth.

**Risks.** Apple breaks AirPlay 1 in an OS update (research_codecs_airplay.md 8).

**Exit criteria.** Tests pass on a Pico 2 W, or the phase is parked with hardware debt recorded.

### Phase 12: LDAC (RP2350 only)

**Goal.** Android phones stream LDAC at 330, 660 and 990 kbps.

**Files.** New: `codec/ldac_dec.c`. Touched: `bt_avdtp.c` (SEP 5), `bt_a2dp_media.c`, `CMakeLists.txt` (`DSPI_BT_LDAC`).

**Work items.**
1. A 128-sample decoder at about 3 KB of state with a 1 KB table set (research_codecs_airplay.md 5).
2. Vectors from the AOSP libldac encoder built on the host, plus Android captures from the btsnoop tool.
3. SEP and element per research_bluetooth.md 5.5. Media MTU 1005 needs 3-DH5 (Phase 1 feature bits).
4. Measure ring overflow across flash writes at 990 kbps. If it overflows, defer non-urgent flash writes until the stream suspends (persistence is delayed, alignment is untouched).

**Host tests.** Bit-exact against libldacdec where both agree. Investigate disagreements against captures. Mid/side handling settled from captures.

**Hardware test (Pico 2 W).** Android developer options force each LDAC rate. Phase 6 tests 2 and 6 at each rate. Pass as Phase 6, with zero overflows at 990 kbps across 10 flash writes.

**Risks.** No 3 Mbps EDR on this controller. The reference decoder's bugs.

**Exit criteria.** Tests pass at all three rates, or 990 kbps is recorded as unsupported with the reason.

### Phase 13: AAC (RP2350 only)

**Goal.** iPhones use AAC instead of SBC.

**Files.** New: `codec/aac_dec.c`, `codec/latm.c`. Touched: `bt_avdtp.c` (SEP 2), `bt_a2dp_media.c`, `CMakeLists.txt` (`DSPI_BT_AAC`).

**Work items.**
1. LATM parser handling audioMuxVersion 0 and 1 (research_bluetooth.md 5.9).
2. AAC LC decoder with 16-bit overlap and staged spectra to reach 13.5 KB (research_codecs_airplay.md 6). A float IMDCT on the FPU.
3. Capability advertising a 320 kbps maximum (research_bluetooth.md 5.5).
4. Arena share raised to about 22 KB if the floor is missed.

**Host tests.** Vectors from ffmpeg's AAC encoder in LATM, plus iPhone and Android captures. SNR against ffmpeg's decoder above 80 dB.

**Hardware test (Pico 2 W).** iPhone, Mac and Android forcing AAC. Phase 6 tests 2, 6 and 7. Pass as Phase 6.

**Risks.** Decoder state over budget. Android LATM framing differences.

**Exit criteria.** Tests pass on iPhone and Android.

### Phase 14: Optional work

Each item is independent and needs a go from the user.

- **Blob compression.** Blocked on decision D1. Inflate with a 4 KB window, scratch from the transient region under a `BULK_OWNER_RADIO_BOOT` lock, Thumb branch filter (research_bus.md 8). Saves about 88 KB of flash.
- **Control web page** (evaluation 4.4). Needs Phase 10's TCP.
- **Automatic switching** (evaluation 5.2). About 0.5 KB permanent RAM.
- **BLE pairing.** Host-side LE crypto (research_bluetooth.md 3.6).
- **AAC-ELD** for iOS 27 (research_bluetooth.md 5.5).
- **Keep-alive and packet filters** if bench tests show idle disconnects or broadcast load (research_wifi.md 3.4).

## 8. Cross-cutting requirements

### 8.1 Architecture doc updates (CLAUDE.md)

Never replace `Documentation/current_architecture.md`. Add and update with timestamps.

- Phase 0 adds a "Wireless (radio) subsystem" section. It covers the build variant, pins, PIO1 SM0 at offset 0, the DMA channel, the boot state machine, the transfer model and the flash quiesce. It also updates the PIO and DMA tables, the pins section, Memory Layout (radio `.bss`, blob in flash), the Vendor Command Reference (RADIO page and DIAG 0x70 to 0x75), the RP2040 vs RP2350 Comparison table (DMA channel, divider, feature split), and the first RP2040 quiet-pass figure. It also corrects the stale `pin_used_by_fixed_peripheral()` name in the control interfaces section.
- Phase 1 records the controller feature masks.
- Phase 2 adds the radio sector to Memory Layout and the flash layout.
- Phase 4 updates External Control Interfaces with the new sources, the allow-list flag and the non-USB chunk sessions.
- Phase 6 updates the input source model, arena owners, servo estimator and flash bracket sections.
- Every later phase adds its subsystem and its measured numbers.

### 8.2 Both-platform builds

Every phase builds the plain and radio builds of both platforms with `--clean-first`. A phase that does not compile on RP2350 is not finished, even though its hardware test is RP2040-only.

### 8.3 `.data` budget and RAM placement

`.data` headroom is 4,208 B on RP2040 and 2,224 B on RP2350 [M, research_integration.md 6.6]. Radio code stays in flash. Nothing reachable from an ISR, Core 1 or the flash window may live in flash, and the radio design has no ISR. Any decoder loop pinned to RAM after measurement goes through `check_ram_placement.py` tables and a logged budget raise.

### 8.4 Flash-write blackout

Rules for every phase. `flash_program_staged()` quiesces the bus before the blackout. No bus transfer, blob read or CLM read spans a flash write. Radio service runs during the flash bracket's fades but not during the blackout. Every radio settings write is a normal full completion, so inter-slot alignment is preserved by the existing path. Writes that can wait (bonds, settings changed during streaming) are deferred to a quiet moment. They are never shortened to avoid the fade. Phase 0 test 6, Phase 1 test 5 and Phase 6 test 6 are the regression checks.

### 8.5 DSPi Console follow-up per phase

| Phase | Console work |
|---|---|
| 0 | Show radio status, version and MAC when the RADIO page is present in `SYS.PAGE_LIST`. Show `PIN_FN_RADIO` claims |
| 2 | Wi-Fi settings panel. SSID, passphrase entry (write-only), status (the country is fixed in the firmware since 2026-12-17; the Console's country control is being removed) |
| 4 | Enable switch, token generation and storage in the keychain, provisioning over USB |
| 5 | Wi-Fi transport. Browse `_dspi._udp`, DISCOVER fallback, chunked bulk, notifications, reconnect |
| 6 | Bluetooth input source, pairing window, bond list and forget, stream stats |
| 7 | Volume UI reflects phone changes (already via notifications) |
| 8 | BLE transport. Android build forces `TRANSPORT_LE` |
| 9, 12, 13 | Codec shown in stream stats |
| 10 | Setup network start and status |
| 11 | AirPlay input source |

Console gates radio features on the RADIO page being present, not on `SYS.PLATFORM`.

### 8.6 ESP32 front-panel client check

The client does strict exact-length checks on scalar replies. Rules for this plan.

- `SYS.PLATFORM` keeps its 7 bytes. Radio presence is signalled by the RADIO page only.
- Phase 0 grows `SYS.PAGE_LIST` (variable length) and `SYS.PIN_CLAIMS` on radio builds. Check the client tolerates both.
- Phase 4 adds `VC_F_WIRED_ONLY`. It is 0 on plain builds, so plain replies are unchanged.
- Phase 6 extends the valid `INPUT.SOURCE` range and possibly the source name table on radio builds. Check the client's handling of source values 7 and 8.
- Before any release that includes a radio phase, run the client's sync against both a plain and a radio build.

### 8.7 Licensing notes carried by every release

The blob licence notice must ship in product documentation (research_bus.md 7.2). No cyw43-driver, BTstack, lwIP, mbedTLS, Helix or libldacdec code is copied. Reference decoders are used only on the host to make or check vectors. Codec build options (`DSPI_BT_APTX`, `DSPI_BT_LDAC`, `DSPI_BT_AAC`, `DSPI_RADIO_AIRPLAY`) let a product ship only what it is licensed for.

## 9. Open decisions for the user

| # | Decision | Recommendation | Blocks |
|---|---|---|---|
| D1 | May the blob be stored compressed? The licence permits redistribution "without modification". Also, the NVRAM file carries a Broadcom notice with no stated terms | Ship uncompressed until a legal read says compressed storage that inflates to identical bytes is allowed. Flash is not short | Phase 14 compression. NVRAM affects any distributed build |
| D2 | What factory reset does to the radio sector | Keep Wi-Fi credentials and bonds (losing bonds strands iPhones). Turn wireless control off. A separate "forget all radio settings" command clears everything. *Superseded 2026-12-10:* factory reset leaves every radio setting alone; `RADIO.WIFI_FORGET` scope 1 (USB only) clears them | Phase 2 |
| D3 | Source names for Bluetooth and AirPlay | Grow the name table to 10 slots in one directory bump (V28 to V29) in Phase 6, covering both sources | Phase 6 |
| D4 | UDP control port | Pick an unassigned port after an IANA registry check, publish it in the mDNS SRV record, and keep DISCOVER on the same port | Phase 4 |
| D5 | Second phone while one is connected | Refuse the second ACL with reason 0x0D while a phone is connected | Phase 6 |
| D6 | AirPlay if Phase E shows bursting | Drop AirPlay. A ring large enough for a 2 s burst would need about 200 KB | Phase 11 |
| D7 | Device ID vendor id | Use USB-IF VID 0x2E8B with source 0x0002 only if the product owner holds it, otherwise the owner's Bluetooth SIG company id | Phase 6 release (bench work can proceed) |
| D8 | Factory reset and preset delete over wireless | Mark factory reset wired-only, since it can sever the link. Allow preset save and load. *Superseded 2026-12-10:* factory reset is allowed over Wi-Fi and no longer touches the radio | Phase 4 |
| D9 | Setup network security | WPA2 with a per-device passphrase shown in Console, with an open network only as an explicit opt-in. A DIY board has no label, so if no-computer setup must work out of the box, choose open with the 5-minute window | Phase 10 |
| D10 | Test devices available | Confirm which of iPhone, Android phone, second Mac, Windows PC and Linux PC are on hand, so Phase 6 onward has a fixed test matrix | Phase 6 |
| D11 | RP2040 codec CPU gate | Include a codec on RP2040 only if Core 0 keeps at least 15 % headroom with the heaviest DSP preset while decoding | Phase 9 |
| D12 | Release defaults for licensed codecs | Bench builds enable all codecs. Release defaults are the product owner's call | Releases including Phases 9, 12, 13 |

## 10. Phase summary

| Phase | Platform tested | Depends on | Retires |
|---|---|---|---|
| E | none (Mac) | nothing | AirPlay pacing and availability |
| 0 | RP2040 | nothing | Bus clock pause, boot timing, PIO1 fit, flash interlock |
| 1 | RP2040 | 0 | Shared-bus Bluetooth, controller features |
| 2 | RP2040 | 0 | Join and credential handling |
| 3 | RP2040 | 2 | IP under load beside audio |
| 4 | RP2040 | 3 | Wireless control and its security |
| 5 | RP2040 | 4 | Discovery |
| 6 | RP2040 | 1, 2 (sector) | Bluetooth stack against real phones, servo estimator |
| 7 | RP2040 | 6 | Absolute volume interop |
| 8 | RP2040 | 1, 4 | BLE control and coexistence |
| 9 | RP2040 (gated) | 6 | M0+ aptX CPU |
| 10 | RP2040 | 3 | TCP and captive portal |
| 11 | RP2350 | E, 5, 10 | AirPlay |
| 12 | RP2350 | 6, 1 features | LDAC and blackout overflow |
| 13 | RP2350 | 6 | AAC state |
| 14 | either | as listed | Optional items |

Parallel tracks are possible because the decoders and protocol modules are SDK-free. SBC and aptX decoders can be written and host-tested from Phase 1 onward. LDAC and AAC host prototypes can start any time, which retires their state estimates before a Pico 2 W is on the bench.
