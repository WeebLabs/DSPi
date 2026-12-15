# Wi-Fi and Bluetooth on the Pico 2 W: Minimal From-Scratch Plan

*Status: evaluation and plan only, nothing implemented. Written 2026-12-03.*

## 1. Summary

DSPi can gain Wi-Fi control, Bluetooth audio input, Bluetooth control and AirPlay 1 on the Pico 2 W with a host stack written from scratch. The radio chip (Infineon CYW43439) does the heavy work itself, including Wi-Fi encryption and handshakes and Bluetooth pairing cryptography. That leaves the host with small, simple protocols.

The whole feature set fits in about **21 KB of RAM at peak**. About 2 KB of that is new permanent RAM. The other 19 KB sits in the existing 32 KB input capture arena, which is free whenever a wireless source is the active input.

The 21 KB peak is sized so that every requested codec fits with at least 100 ms of buffer, AAC and LDAC at its highest bitrate included. Those two are the items that set the figure. Section 6 gives the numbers.

The cost that cannot be designed away is flash. The radio needs a 231 KB firmware blob, which compresses to roughly 150 KB.

**Every size in this document is an estimate made without building anything.** Phase 0 exists to replace the largest ones with measurements.

## 2. Requirements and verdicts

| Requirement | Verdict | RAM effect |
|---|---|---|
| Join Wi-Fi with credentials from DSPi Console over USB | Yes | None |
| Device broadcasts its own network for setup | Yes | None. It shares state with station mode (4.2) |
| Control device parameters over Wi-Fi from Console | Yes | Inside the 2 KB permanent figure |
| Control web page | Possible, not recommended first | About 0.3 KB permanent, 20 to 40 KB flash |
| Bluetooth audio, SBC | Yes | Fits |
| Bluetooth audio, aptX | Yes | Fits |
| Bluetooth audio, aptX HD | Yes | Fits |
| Bluetooth audio, LDAC | Yes, at 330, 660 and 990 kbps | Fits. 990 kbps sets the peak (6.3) |
| Bluetooth audio, AAC | Yes | Fits, on the least certain estimate in the plan (6.4) |
| Phone volume buttons drive DSPi volume | Yes | About 0.2 KB of arena, none permanent (6.1) |
| Control over Bluetooth, concurrent with audio | Yes, as Bluetooth Low Energy | About 0.5 KB, inside the 2 KB permanent figure |
| AirPlay 1 audio | Yes, music only | Fits (7) |
| Automatic switching to a phone on play | Optional, deferred | About 0.5 KB permanent (5.2) |

## 3. Hardware floor

These costs apply to every option.

- **Radio blob.** 231 KB of flash, roughly 150 KB with streaming decompression at radio start-up. Bluetooth rides on the Wi-Fi firmware's bus, so a Bluetooth-only build still needs all of it.
- **Bus driver.** About 3 KB of code. A PIO program drives the half-duplex SPI link, and the driver uploads the blob, frames packets and issues radio commands.
- **Pins.** GPIO 23 (power), 24 (data), 25 (chip select) and 29 (clock) are fixed. The heartbeat LED on GPIO 25 is compiled out on W builds, and `is_pin_in_use()` must reject all four pins.
- **Peripherals.** One state machine on PIO2 and two DMA channels. PIO0 is full and must not be used.
- **SPI clock.** The radio's limit is 50 MHz. The PIO divider must follow the selectable system clock so the SPI clock stays under that at 307.2, 384 and 480 MHz.
- **Servicing.** The driver is polled from the Core 0 main loop, outside interrupt context. Nothing is polled during the 45 ms flash-write blackout. Audio is not expected to play through it: the output is faded down before the write and back up after it, and the stream recovers cleanly afterwards.

The Pico 2 W (RP2350) is the target of this plan. Section 13 covers what a Pico W (RP2040) build could carry.

## 4. Wi-Fi

### 4.1 Network stack

The radio performs WPA2 and WPA3 authentication internally. The host passes it the network name and passphrase and then exchanges plain Ethernet frames. The host stack is these pieces.

- IPv4 and UDP.
- A DHCP client.
- An mDNS responder, so Console finds the device by name.
- A minimal TCP for AirPlay's control channel and the setup page. It serves a few connections, advertises a tiny window and keeps under 100 bytes of state per connection.

There is no ARP cache. The device always replies to the hardware address a request came from, and the radio answers ARP itself if the blob supports that offload. There is no TLS anywhere.

### 4.2 Joining a network

Three paths are planned, and none adds RAM.

1. **Console over USB.** The user types the network name and passphrase into Console, which sends them as vendor commands. The device stores them in flash. This is the primary path.
2. **Setup network.** The device starts its own access point. A phone that joins it is given an address by a single-lease DHCP server and is shown a one-page form served from flash. Submitting the form stores the credentials and the device switches to joining the real network. Access-point mode and station mode never run together, so the DHCP server, DNS catch-all and form handler share memory with the station-mode state. The page is a constant in flash, so sending it needs no buffer.
3. **Console over Bluetooth.** Once Bluetooth control exists (section 8), the same vendor commands as path 1 work over it.

The setup network should start only on an explicit user action, such as a button gesture, and stop after a few minutes. An unconfigured device that broadcasts an open network permanently is a nuisance and a small security exposure. An open setup network also sends the home passphrase unencrypted over the air for the moment the form is submitted. Paths 1 and 3 do not have that weakness.

### 4.3 Control

Control is a new transport on the existing shared vendor dispatcher, beside USB, UART and I2C. Each UDP datagram carries one paged vendor command with a sequence number, and the reply returns to the sender. Notifications are pushed to the most recent Console session.

The control buffer is 512 bytes, not a full 1.5 KB Ethernet frame. Larger transfers such as bulk parameters are chunked by offset through the existing transient region, so they need no new buffer. The bus driver reads each packet's header first and then sends the payload straight to its destination, which is what removes the need for a full-frame buffer.

### 4.4 Web page

A control page is possible. The page would be a compressed constant in flash, and its script would send vendor commands to a small HTTP endpoint. The RAM cost is about 0.3 KB, for the extra TCP connections a browser opens in parallel. The larger costs are 20 to 40 KB of flash and a second user interface to design and maintain alongside Console.

The recommendation is to ship UDP control for Console first and treat the web page as an optional later phase. Nothing in the first design blocks it.

### 4.5 Security

Wi-Fi control is unauthenticated, so anyone on the same network can change settings. The plan follows the existing rule for control interfaces. The Wi-Fi control switch can only be changed over USB, and it is off by default. A shared token checked on every datagram is a cheap later addition if that proves too weak.

## 5. RAM budget

The budget is two numbers.

| Region | Budget | Holds |
|---|---|---|
| Permanent | 2 KB | Bus driver state, 512-byte control buffer, IP and DHCP state, TCP connections, Bluetooth link and control state |
| Arena share | 19 KB | Protocol state for the active audio mode, its decoder, and the jitter ring |
| **Peak** | **21 KB** | |

Permanent RAM must be outside the arena because control has to work while S/PDIF, I2S or ADAT owns it. The RP2350 build has about 154 KB of free RAM today, so 2 KB is a small draw on it.

The arena is 32,768 bytes on RP2350. Wireless audio becomes one more owner under the existing `input_arena_claim()` rule, exclusive with every other input.

The jitter ring holds compressed audio and is decoded just in time, the same way the AC-3 and DTS stream layer works. The ring is sized in bytes and takes whatever the decoder leaves of the 19 KB. Its depth in milliseconds therefore depends on the codec's bitrate. The design target is at least 100 ms, which covers phone burstiness, radio retries and the 45 ms flash blackout. The 19 KB share is the smallest that meets that target for every codec. LDAC at 990 kbps is the case that sets it.

The share leaves about 13 KB of the arena unused during wireless playback. That is the margin if a decoder estimate proves low.

### 5.1 Input selection

Bluetooth and AirPlay are ordinary selectable input sources, chosen the same way as S/PDIF, I2S or ADAT. Selecting one runs the existing deferred switch handler. The previous input stops and releases the arena, and the wireless source claims it. A phone can stream only while its source is the selected input.

The audio endpoints are visible only while their source is selected.

- **AirPlay.** The device advertises its AirPlay service only while AirPlay is the selected input. Under any other input it does not appear in an Apple device's AirPlay list.
- **Bluetooth audio.** The device is discoverable and accepts a phone's audio connection only while Bluetooth is the selected input.

Control is separate. The radio stays on under every input, and Wi-Fi control and Bluetooth control remain available throughout.

This is the model the 2 KB permanent figure assumes.

### 5.2 Optional later: automatic switching

*Not part of the first implementation. To be considered once the manual model is proven.*

With automatic switching, a phone that starts playing takes over the input by itself. A paired phone could stay connected while USB or another source is selected, and pressing play would queue a switch to Bluetooth through `pending_input_source`, the same path a manual selection uses. An AirPlay session starting would do the same for AirPlay. When the phone disconnects, the device would return to the previous input. Pausing would not switch back, since users pause and resume constantly.

The cost is small but it is not zero.

- **RAM.** About 0.5 KB more permanent RAM. The Bluetooth session state for a connected but idle phone has to live outside the arena, because another input owns the arena until the switch. The jitter ring and decoder are still claimed only at the switch, so the arena share is unchanged.
- **Start of playback.** The arena changes hands after the phone has begun sending, so the first fraction of a second of audio is dropped or held back in the radio.
- **Policy.** It needs a device-global setting, and rules for which inputs a phone is allowed to interrupt. A phone taking over from an S/PDIF source mid-film is not always wanted.

## 6. Bluetooth audio

### 6.1 Stack

The device is an A2DP sink that accepts one phone at a time. The host needs these layers.

- HCI, carried over the shared radio bus.
- L2CAP in basic mode.
- An SDP server that returns one constant record.
- AVDTP as the accepting side only.
- Pairing in "Just Works" mode. The radio does the cryptography. The host answers two events and stores the link key in flash.

Rate matching uses the existing input servo and soft VCXO, so there is no resampler. Bluetooth becomes a new input source, and inter-slot output alignment is untouched because nothing changes downstream of the input.

All codecs are advertised at 44.1 and 48 kHz only. Offering 96 kHz would double the LDAC decoder state.

**Phone volume.** The phone's volume buttons drive DSPi's user volume through AVRCP absolute volume, routed to `update_user_volume()`. The phone then sends audio at full scale, so no resolution is lost at low volume. Without this the buttons still work, but the phone attenuates the audio itself before sending it. The cost is about 3 KB of flash and about 0.2 KB of arena while Bluetooth is the input, so it adds no permanent RAM.

Play, pause and track skip sent from the device to the phone are not required and are left out. They share the AVRCP layer, so they are a cheap later addition.

### 6.2 Codec fit

The table shows how deep the jitter ring can be for each codec inside the 19 KB arena share. Protocol state takes 0.5 KB in every row.

| Codec | Bitrate | Decoder state | Ring | Ring depth | Fits |
|---|---|---|---|---|---|
| SBC | 328 kbps | 1.5 KB | 17 KB | 415 ms | Yes |
| aptX | 352 kbps | 4 KB | 14.5 KB | 330 ms | Yes |
| aptX HD | 576 kbps | 4 KB | 14.5 KB | 201 ms | Yes |
| LDAC | 330 kbps | 6 KB | 12.5 KB | 303 ms | Yes |
| LDAC | 660 kbps | 6 KB | 12.5 KB | 152 ms | Yes |
| LDAC | 990 kbps | 6 KB | 12.5 KB | 101 ms | Yes, at the limit |
| AAC | 256 kbps | 13 KB | 5.5 KB | 172 ms | Yes |
| AAC | 320 kbps | 13 KB | 5.5 KB | 138 ms | Yes |

Only one codec is active at a time, so the cost is the largest one offered, not the sum. The depths are capacities, not latency. The servo holds the ring near a fixed fill target, so a low-bitrate codec does not play later than a high-bitrate one.

### 6.3 LDAC bitrate

A sink cannot limit the LDAC bitrate. The phone chooses 330, 660 or 990 kbps, and most Android phones default to an adaptive mode that moves between them with link quality. The device therefore has to accept 990 kbps when a phone sends it.

The 19 KB arena share is sized for this case. A 990 kbps stream gets 101 ms of ring, and the radio holds roughly another 24 ms in its own flow-control buffers. The 45 ms flash blackout is not a sizing case: audio is faded out across a flash write, not carried through it (CLAUDE.md, "Flash Write Blackout").

### 6.4 AAC

AAC is the awkward one. Its decoder works on 1024-sample frames and needs spectrum and overlap storage for both channels. The 13 KB figure assumes a decoder written for minimum state, and it is the least certain number in this document. Common embedded decoders use about 25 KB. At 13 KB the ring has 5.5 KB, which is 138 ms at the highest bitrate phones send. If the decoder cannot be brought under about 15 KB, AAC needs a larger arena share. A 25 KB decoder with a 100 ms ring needs about 30 KB, which still fits the 32 KB arena but leaves almost no margin.

AAC matters for one reason. iPhones offer only SBC and AAC, so without AAC every iPhone uses SBC. With aptX and LDAC, only Android phones and Macs see a benefit.

### 6.5 Why 21 KB

*Decided 2026-12-03.*

A 17 KB peak was considered first. It holds SBC, aptX, aptX HD and LDAC up to 660 kbps, but it leaves LDAC at 990 kbps with a 69 ms ring and has no room for AAC. The 21 KB peak fits everything in the table with at least 100 ms of ring.

The extra 4 KB comes from the arena, which is not in use for anything else during wireless playback. Permanent RAM stays at 2 KB under either figure.

AAC is the last codec implemented, because its decoder is the largest single piece of work and the least certain estimate.

## 7. AirPlay 1

Only the original AirPlay protocol is feasible. AirPlay 2 needs HomeKit pairing, FairPlay and an AAC decoder with large buffers, which is far outside this budget.

AirPlay 1 adds these pieces on top of the Wi-Fi stack.

- RTSP over the minimal TCP, with service advertisement through mDNS.
- One RSA-1024 operation per session to unwrap the audio key. Its scratch memory is borrowed from the jitter ring, which is still empty at that point.
- AES-128 decryption of each audio packet.
- An ALAC decoder that writes straight into the pipeline's input block.

The arena share is about 4 KB of state and a ring of up to 15 KB, which is 141 ms at ALAC's typical bitrate.

There are three limits to accept.

- **Music only.** The phone sends audio about 2 seconds before it wants it played. Holding 2 seconds needs roughly 200 KB, so the device plays audio as it arrives. Video on the phone then lags the sound by 2 seconds.
- **No multi-room.** Early playback also breaks sync with other AirPlay speakers.
- **Unlicensed.** Receivers rely on the extracted AirPort Express key. Apple still sends to them but could stop in any OS update.

## 8. Bluetooth control

Control over Bluetooth uses Bluetooth Low Energy, not classic Bluetooth. iPhone apps cannot open classic serial links without Apple's accessory programme, and BLE works from Console on macOS, iOS and Android alike.

The device advertises one service with two characteristics. One accepts vendor commands and the other notifies replies and device notifications. It is a third new transport on the shared vendor dispatcher and reuses the 512-byte control buffer. Commands longer than one BLE packet are chunked.

The RAM cost is about 0.5 KB of permanent state. The radio runs classic Bluetooth and BLE together, so control works during Bluetooth audio. It also works during AirPlay, although Wi-Fi control is already available then.

Encryption is the open question. An unencrypted link lets anyone in radio range send commands. BLE pairing adds about 3 to 4 KB of code and little RAM, but its "Just Works" mode does not stop an active attacker either. The plan starts unencrypted, behind a USB-only enable switch that is off by default, the same policy as Wi-Fi control.

## 9. Flash budget

These are order-of-magnitude figures.

| Piece | Flash |
|---|---|
| Radio blob, compressed | about 150 KB |
| Bus driver | 3 KB |
| Wi-Fi stack and UDP control | 5 KB |
| Minimal TCP | 4 KB |
| Setup network and form | 3 KB |
| Bluetooth core (HCI, L2CAP, SDP, AVDTP, pairing) | 7 KB |
| BLE control | 3 KB |
| Phone volume (AVRCP) | 3 KB |
| SBC decoder | 5 KB |
| aptX and aptX HD decoder | 3 KB |
| LDAC decoder and tables | 20 KB |
| AAC decoder and tables | 35 KB |
| AirPlay 1 (RTSP, RSA, AES, ALAC) | 13 KB |
| **Total** | **about 250 KB** |

Without AAC and LDAC the code is about 50 KB. All of it runs from flash, so none of it counts against the RAM-pinned `.data` budget unless profiling shows a decoder loop needs pinning.

## 10. Licensing and risk

- **Phone compatibility.** This is the largest risk. Much of an established Bluetooth stack's size is handling the quirks of individual phones. A minimal stack will work with the phones it is tested against and may fail with others. Expect a long test tail across iOS, Android, Windows and macOS.
- **Bluetooth qualification.** A product sold with Bluetooth may need a Bluetooth SIG listing. A from-scratch stack has no pre-qualified host component to lean on.
- **aptX and aptX HD.** Open decoders exist and the core patents have aged out. Advertising the codec to phones uses Qualcomm's identifier and trademark without a licence.
- **LDAC.** Sony published only the encoder. The decoder must be written from reverse-engineered references, and sinks are meant to be certified by Sony.
- **AAC.** A patent licensing pool still operates for AAC.
- **AirPlay 1.** See section 7.
- **Radio blob.** Its licence terms tie it to Raspberry Pi hardware and must be checked for third-party boards.

The licensing items are a product-maker's exposure, not a firmware task. A build option per codec keeps a product able to ship only what it is licensed for.

## 11. Open questions

1. **Automatic switching.** Optional and deferred. See 5.2 for the design and its cost.
2. **CPU cost.** No decoder has been measured on the device. LDAC and AAC are transform codecs and need a float inverse MDCT. Phase 0 must measure each against the Core 0 budget at every system clock.
3. **Radio offloads.** ARP offload and broadcast filtering depend on what the blob supports.
4. **Coexistence.** Wi-Fi and Bluetooth share one radio and one antenna. Control traffic beside A2DP should be fine. BLE control beside AirPlay needs a bench check.
5. **Blob compression ratio.** The 150 KB figure is a guess until a compressor is run on the real blob.

## 12. Phases

| Phase | Work | Proves |
|---|---|---|
| 0 | Bus driver, blob upload, radio boot. Host-side decoder prototypes with RAM and cycle counts | The floor, and the two riskiest estimates (AAC and LDAC state) |
| 1 | Join from Console over USB, UDP control transport, mDNS | Wi-Fi control end to end |
| 2 | Bluetooth core and SBC sink as a new input source, phone volume | The Bluetooth stack against real phones |
| 3 | BLE control transport | Control concurrent with audio |
| 4 | aptX, aptX HD, LDAC | Codec negotiation and the shared ring |
| 5 | Setup network and form | Provisioning with no computer |
| 6 | AirPlay 1 | TCP, RTSP and ALAC |
| 7 | AAC, optional web page | The AAC decoder state estimate on the device |
| Later, optional | Automatic switching to Bluetooth or AirPlay on play (5.2) | Standby state outside the arena |

Each phase needs matching DSPi Console work, and the ESP32 front panel client must be checked for any change to existing scalar replies before release.

## 13. RP2040 (Pico W)

*Added 2026-12-03. Estimates only, like the rest of this document.*

A Pico W build can carry part of the feature set with no growth of its arena. Control and the three lighter Bluetooth codecs fit. LDAC, AAC and AirPlay do not.

The permanent cost is the same 2 KB as on RP2350. The RP2040 arena is 12,288 bytes, against the 19 KB share this plan uses on RP2350. The table shows what each mode gets inside 12 KB, with 0.5 KB of protocol state in every Bluetooth row.

| Feature | Decoder state | Ring | Ring depth | Fits |
|---|---|---|---|---|
| Wi-Fi join, Wi-Fi control, Bluetooth control | n/a | n/a | n/a | Yes, permanent RAM only |
| SBC | 1.5 KB | 10 KB | 244 ms | Yes |
| aptX | 4 KB | 7.5 KB | 170 ms | Yes |
| aptX HD | 4 KB | 7.5 KB | 104 ms | Yes, at the limit |
| AirPlay 1 | 4 KB | 8 KB | 75 ms | Marginal, below the 100 ms target |
| LDAC, 990 kbps | 6 KB | 5.5 KB | 44 ms | No |
| AAC | 13 KB | none | none | No, the decoder alone exceeds the arena |

**RAM is not the real limit.** Growing the RP2040 arena by about 8 KB would fit every mode, for roughly 10 KB of new RAM in total, and the RP2040 build has about 96 KB free. The limit is the processor. LDAC and AAC are transform codecs and the RP2040 has no floating-point unit. Both would need fixed-point decoders written for it, and both would likely cost too much CPU beside the Q28 pipeline.

**Recommended RP2040 scope.** Wi-Fi control, Bluetooth control, the setup network, and Bluetooth audio with SBC, aptX and aptX HD. AirPlay 1 is decided after measurement. Its ALAC decoder is integer arithmetic and should be affordable, but the ring is shallow, and the one RSA operation per session will be slow without a hardware long multiply.

**Checks before committing to an RP2040 build.**

- **Flash.** The Pico W has 2 MB. The compressed radio blob plus this scope's code is about 185 KB, or about 200 KB with AirPlay.
- **Peripherals.** Phase 0 must confirm a free PIO state machine with room for the SPI program, and two free DMA channels.
- **CPU.** Each decoder must be measured against the Core 0 budget, as on RP2350.
