# BLE Control Transport

*Last updated: 2026-12-17 (BLE control stops while a Wi-Fi audio stream plays, in AirPlay builds with Wi-Fi control on: section 4.5)*
*Status: implemented. Hardware-tested on RP2040 (Pico W) with one macOS central only. That includes the request notification gate (7.5), the 2 s reassembly timeout (9.4) and the 30 s idle disconnect (4.4), run on 2026-12-13. See section 15.*
*Platforms: radio builds, RP2040 (Pico W) and RP2350 (Pico 2 W)*

## TL;DR

A DSPi with a radio can be controlled over Bluetooth Low Energy with exactly the same messages a client sends to it over Wi-Fi. Every BLE message is byte for byte a Wi-Fi control datagram, with the same request header and token, the same reply header, and the same HELLO, BYE, DISCOVER, notification, control-taken and telemetry messages. Only the carrier changes.

The device advertises one custom GATT service. A client writes each request to a "command" characteristic and receives everything from the device (replies, notifications, telemetry) as notifications on a "reply" characteristic. Because a message can be longer than one BLE write or notification, every write and every notification starts with one header byte that marks the first fragment, the last fragment and a running index. The client splits requests into fragments and joins the device's fragments back into messages.

In practice a client turns BLE control on over USB, scans for the service UUID, connects, asks for a large MTU and subscribes to the reply characteristic. From then on it talks to the device exactly as a Wi-Fi client would, one request at a time. A round trip takes about 60 ms on the tested link. Messages are capped at 276 bytes, so a GET returns at most 268 bytes and a SET carries at most 256. Ordinary commands all fit. Only the bulk parameter block needs chunking, in 256-byte pieces. The link is not encrypted, so the token is visible to anyone sniffing nearby.

The device runs a request only while the client is subscribed to replies, so nothing ever changes without an answer. It gives up on a half-sent request after 2 s, and it disconnects a client that has sent no request for 30 s, so a forgotten connection cannot lock other clients out.

BLE and Wi-Fi share one "holder of control". A BLE client and a Wi-Fi client follow the same take-over rules as two Wi-Fi clients do. Disconnecting releases control.

---

## 1. What this document covers and what it does not

This is the wire contract for a BLE central (CoreBluetooth on macOS or iOS, Android, bleak, an ESP32 or similar). It specifies everything a central needs that is specific to BLE. That covers enabling, advertising, the GATT database, ATT behaviour, security, framing, ordering, and every place BLE differs from UDP.

The control protocol carried inside the messages is not repeated here. Where this document says "identical to UDP", the UDP text is the specification. Read these first.

| Topic | Where it is specified |
|---|---|
| Request header (20 B), reply header (8 B), message types, sizes over UDP, resend rules | DSPi Link protocol spec, section 9.1.2 "Wi-Fi device link", paragraphs "The UDP protocol in brief" and "Requests, resends and timeouts". Also `Documentation/current_architecture.md` "UDP control transport (Phase 4)" |
| Status codes | DSPi Link protocol spec, section 8.1 "Status codes" |
| Token, open mode, DISCOVER payload (97 B), security rules | `current_architecture.md` "UDP control transport (Phase 4)" and "One network controller" |
| HELLO payload, holder rules, `IN_USE`, control-taken notice, BYE | `current_architecture.md` "One network controller" |
| Notification packets | `Documentation/Features/notification_protocol_v2_spec.md` |
| Telemetry subscription and push layout | `current_architecture.md` "Telemetry push" |
| The command set | `Documentation/commands.md` and `Documentation/protocol/dspi_commands.json` |
| Bulk parameter chunking | `Documentation/Features/bulk_params_chunking.md`, plus section 13 below |

The DSPi Link spec is in the separate DSPi-Link repository (`spec/dspi_link_protocol_spec.md`). Its section 9.1.2 predates BLE and says the telemetry SET is refused off Wi-Fi. Over BLE it is allowed (section 12).

All multi-byte integers are little-endian unless a table says otherwise.

**BLE is optional for every client.** The device never asks a client to use BLE and never limits Wi-Fi, USB, UART or I2C control because BLE control is on. A client with no Bluetooth radio loses nothing. A client that has both Wi-Fi and BLE and wants to move between them should take control on the new transport first, with HELLO and the same client ID (section 11), and only then drop the old one. If the BLE link fails it takes control back over Wi-Fi the same way.

---

## 2. Enabling BLE control

BLE control is **off by default**. It is switched on and off only from USB, with `RADIO.CTRL_CONFIG` (0x0D40). Its SET is refused on every other transport with `VC_ERR_BLOCKED` (0x16).

**`RADIO.CTRL_CONFIG` SET, 4 B.**

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Enable bits: 0x01 UDP (Wi-Fi) control, 0x02 BLE control, 0x04 open mode. Any other bit is `VC_ERR_VALUE` |
| 1 | 1 | Must be 0, else `VC_ERR_VALUE` |
| 2 | 2 | UDP port, 0 for the default 43715, else 1024 or above |

The SET replaces all three bits and the port. To change only the BLE bit, read the GET first and write back the other bits and the stored port. The SET is deferred: `OK` means the change is queued for a settings flash write, and `VC_ERR_BUSY` means another radio settings write is in progress, so retry after about 100 ms.

**`RADIO.CTRL_CONFIG` GET, 8 B.** Byte 0 is the stored enable bits. Byte 1 is flags (1 token provisioned, 2 write queued, 4 UDP live, 8 open mode live, 16 BLE live). Bytes 2-3 are the stored port, 4-5 the port in use, 6 the queued bits, 7 zero. Flag 16 is the reliable test that BLE control is running.

**Rules.**

- No reboot or restart is needed. BLE follows the stored setting as soon as the settings write finishes. On the bench, advertising started 0.25 s after the SET and stopped 0.09 s after the SET that cleared the bit.
- The BLE bit is independent of the UDP bit. BLE works with Wi-Fi control off, with Wi-Fi disabled and with Wi-Fi not joined. (The code has no dependency on Wi-Fi. Every hardware run so far had Wi-Fi joined.)
- Open mode (0x04) and the token are shared by UDP and BLE. In open mode the device does not check the token on either transport. In token mode every BLE GET, SET, HELLO and BYE must carry the 8-byte token, exactly as over UDP. The token is set only over USB with `RADIO.CTRL_TOKEN` (0x0D41). Open mode is on by default.
- Clearing the BLE bit disconnects a connected central (HCI reason 0x13) and frees control if that central held it. If the Bluetooth audio sink is also off, the device additionally stops its Bluetooth host and re-initialises the controller.
- The bit is only usable on a unit with a radio. On a board without one, every RADIO SET is `VC_ERR_UNSUPPORTED`.

**Persistence.**

| Event | Effect on BLE control |
|---|---|
| Reboot, firmware update | Setting, token and BLE address kept |
| `STORE.FACTORY_RESET` | Radio settings are not touched: BLE stays as it was |
| `RADIO.WIFI_FORGET` scope 0 (Wi-Fi network) or 2 (Bluetooth pairings) | BLE setting and address kept |
| `RADIO.WIFI_FORGET` scope 1 (every radio setting) | BLE off, open mode on, token removed, BLE address erased. The next enable creates a new address |

---

## 3. Advertising and discovery

### 3.1 When the device advertises

The device advertises only while all of these hold. BLE control is on, the Bluetooth host is running, and no central is connected. **Advertising stops while a central is connected** and resumes after it disconnects. There is therefore never more than one central, and while it stays connected no other client can find the device. A central that sends no request for 30 s is disconnected (section 4.4). In AirPlay builds the device also stops advertising while a Wi-Fi audio stream plays, if Wi-Fi control is on (section 4.5).

### 3.2 Advertising parameters

| Parameter | Value |
|---|---|
| PDU type | ADV_IND: connectable and scannable undirected |
| Own address | Random static (section 3.4) |
| Channels | 37, 38 and 39 |
| Interval | 152.5 ms (244 units of 0.625 ms), minimum equal to maximum |
| Interval while Bluetooth audio (A2DP) streams | 1,022.5 ms (1,636 units). Discovery then takes longer |
| Filter policy | None: any scanner may scan and any central may connect |

AirPlay streaming does not change the interval. BLE control and AirPlay can run at the same time. While an A2DP stream starts or stops, the device turns advertising off, changes the interval and turns it on again.

If the controller rejects an advertising command, advertising halts (`RADIO.BLE_STATUS` flag 128). It is tried again when BLE control is switched off and on, the unit is renamed, a central disconnects, or the Bluetooth host restarts.

### 3.3 Advertising data and scan response

**Advertising data, 21 B.**

| Bytes | Meaning |
|---|---|
| `02 01 06` | Flags: LE General Discoverable, BR/EDR not supported |
| `11 07` | Complete list of 128-bit service UUIDs, 16 bytes follow |
| `24 B7 3E 2A CB 65 FE AC 1B 4B A2 90 4E 93 DD DC` | `dcdd934e-90a2-4b1b-acfe-65cb2a3eb724`, least significant byte first |

**Scan response, 3 to 31 B.** It holds one AD structure, made of a length byte, a type byte and the name bytes.

| Field | Value |
|---|---|
| Type | 0x09 Complete Local Name, or 0x08 Shortened Local Name when the name was cut |
| Name | The unit name (`SYS` device name, see `device_name_spec.md`) as UTF-8. At most 29 bytes, cut before a character that would not fit whole. An unnamed unit advertises `DSPi` |

The name is only in the scan response, so a passive scanner sees no name. Filter on the service UUID, not the name. A rename takes effect in the scan response at once, and in the GAP Device Name characteristic (section 6) on the next read. The GAP name can be up to 31 bytes, so it can be longer than the advertised one.

On Apple platforms read the advertised name from the advertisement (`CBAdvertisementDataLocalNameKey`). `CBPeripheral.name` may be a cached GAP name.

### 3.4 Address

The device advertises from a **random static address**. It is created once, by the first settings write that turns BLE on, as a CRC32 mix of the unit serial, the time of the write and the Wi-Fi MAC with the top two bits set (Core Vol 6 Part B 1.3.2.1). It is stored in the radio settings and kept from then on. Reboots, firmware updates, BLE off and on, and factory reset all keep it. Only `RADIO.WIFI_FORGET` scope 1 erases it. The address never rotates and is not a resolvable private address, so the device is trackable by anyone who can see it.

This address is separate from the classic Bluetooth address the audio sink uses.

### 3.5 Matching an advertiser to a unit

The advertisement carries no serial number. A client has three ways to tie an advertiser to a unit it knows.

| Method | Before connecting | Platforms |
|---|---|---|
| Compare the advertiser's address with `RADIO.BLE_STATUS` bytes 4-9 (section 14), read earlier over USB or Wi-Fi | Yes | Android, Linux, Windows, ESP32. Not macOS or iOS, which hide addresses behind a per-host UUID |
| Compare the advertised name | Yes | All, but names need not be unique |
| Connect, then send DISCOVER and read the unit serial at payload offset 48 (16 ASCII hex characters, the same string as the USB serial and `SYS.SERIAL`) | No | All. This is the only reliable method on Apple platforms |

DISCOVER over BLE needs no token and does not claim control (section 11).

---

## 4. Connection

### 4.1 One central

The device is a peripheral only and accepts one central at a time. Because advertising stops on connection, a second central normally cannot connect. One that connects in a race, a link that arrives while BLE control is off, and any link in which the device would be the central are all disconnected at once with reason 0x13 (Remote User Terminated Connection), counted in `RADIO.BLE_STATUS` "centrals refused".

### 4.2 Parameters, PHY and data length

The device has no preferences and requests nothing.

| Item | Device behaviour |
|---|---|
| Connection interval, latency, supervision timeout | Whatever the central chooses. The device never sends an L2CAP Connection Parameter Update Request and has no Peripheral Preferred Connection Parameters characteristic |
| Connection parameter request from the central (LL procedure) | Accepted exactly as asked |
| Connection update from the central | Applied by the controller. The host does nothing |
| PHY | The host neither requests nor restricts a PHY. The controller answers a central's PHY request on its own. Which PHY the bench link used was not recorded |
| Data length | The host sets the controller's suggested default to 251 octets and 2,120 µs, so data length extension is available. The device does not start the procedure itself. On the bench the macOS central reached 251 octets |
| ATT MTU | The device never starts an MTU exchange. The central must (section 7.2) |
| LE packets in flight | The device queues at most 4 outgoing LE packets at the controller |

### 4.3 Disconnect

A disconnect from either side resets the per-connection state. The ATT MTU returns to 23, both CCCDs are cleared, and any partial message in either direction is discarded. **If the central held control, control is freed at once** (section 11). The BLE address stays the same, and advertising resumes.

A radio restart (for example `RADIO.WIFI_COUNTRY`, which restarts the radio) drops the central the same way.

### 4.4 Idle timeout

*Hardware-tested on RP2040 (2026-12-13). The link dropped 30.03 to 30.06 s after the last request or the connection. The 30 s run from the link coming up, so a client that times from the end of its own connect and discovery sees slightly less. The 0x13 reason could not be read on macOS.*

The device disconnects a central, with reason 0x13, when no request from it has gone to dispatch for 30 s. The 30 s run from the connection or from the last request that went to dispatch. Only a complete request taken for dispatch counts, whatever the control layer then answers (an `IN_USE`, `AUTH` or malformed request counts too). These do not count.

- ATT traffic of any kind: MTU exchange, discovery, reads, CCCD writes.
- Fragments of a request that is never completed.
- Requests dropped because reply notifications were off (section 7.5). A client that is not subscribed is not using the link.

The device checks about every 0.5 s, so the disconnect comes between 30.0 and about 30.5 s. It is an ordinary disconnect (section 4.3): a BLE holder is freed and advertising resumes. A holder must send a request at least every 10 s to keep control (section 11), so a client that keeps control never meets this timeout. A client must still disconnect when it is done, since the slot stays taken for up to 30 s otherwise.

### 4.5 During a Wi-Fi audio stream

*Added 2026-12-17 (owner decision). AirPlay builds only. Host-tested; not yet run on hardware.*

The radio's one antenna serves Wi-Fi and Bluetooth, so the device keeps Bluetooth off the air while a Wi-Fi audio stream (AirPlay) plays. That includes BLE control: an AirPlay user controls the unit over Wi-Fi. This applies only while Wi-Fi control is on (`RADIO.CTRL_CONFIG` bit 0x01). With Wi-Fi control off, BLE would be the only wireless control, so BLE is left exactly as in the rest of this document.

The hold starts with the stream's first audio and lasts until 5 s after its last audio (a skip or a quick pause and resume stays inside it). While it holds:

- **No advertising.** The device cannot be found or connected over BLE. A central that connects in a race is disconnected at once with reason 0x13 and counted in "centrals refused".
- **A connected central is disconnected** with reason 0x13 (Remote User Terminated Connection) within about 0.5 s of the stream's first audio. If the controller refuses the disconnect it is sent again 1 to 2 s later. It is an ordinary disconnect (section 4.3): a BLE holder is freed at once, so a Wi-Fi client can claim control with a plain HELLO, and a Wi-Fi holder is never affected.
- **Traffic in flight.** A half-written request is discarded unrun, and so is a complete one not yet run. A request already run keeps its effect and only its reply is lost, as with any disconnect. A notification being sent is not lost: the next holder receives it. A SET already accepted completes, including its flash write. A chunked `STORE.ALL_PARAMS_CHUNK` SET is applied only when its last chunk arrives, so an interrupted one changes nothing.
- **Afterwards.** Advertising resumes 5 s after the stream's last audio, exactly as configured (not at all if BLE control is off). The device does not reconnect anything: the client reconnects by itself.

`RADIO.BLE_STATUS` byte 1 bit 64 (section 14) reads 1 while advertising is held off. USB, UART and I2C control are never affected.

A client that sees a 0x13 disconnect while the unit plays AirPlay should not retry in a tight loop. It should offer Wi-Fi control, or scan again in the background.

---

## 5. Physical layer and coexistence notes

The radio is a CYW43439 shared by Wi-Fi, classic Bluetooth audio and BLE on one antenna. The firmware does not change BLE behaviour for Wi-Fi traffic. It lengthens the advertising interval during A2DP streaming (section 3.2) and leaves connected-link scheduling to the controller. In AirPlay builds BLE control stops while an AirPlay stream plays, if Wi-Fi control is on (section 4.5). Coexistence of BLE control with SBC or AAC streaming under load, and with AirPlay streaming while Wi-Fi control is off, is untested (section 15).

---

## 6. GATT database

The database is fixed. Handles never change at runtime, and no attribute requires encryption or authentication.

| Handle | Type | UUID | Properties | Value and access |
|---|---|---|---|---|
| 0x0001 | Primary Service | 0x2800 | | `0x1800` (GAP). Group 0x0001 to 0x0005 |
| 0x0002 | Characteristic | 0x2803 | | Read, value handle 0x0003, UUID 0x2A00 |
| 0x0003 | Device Name | 0x2A00 | Read | Unit name, UTF-8, 1 to 31 bytes, no terminator (`DSPi` when unnamed). Read only |
| 0x0004 | Characteristic | 0x2803 | | Read, value handle 0x0005, UUID 0x2A01 |
| 0x0005 | Appearance | 0x2A01 | Read | `00 00` (unknown). Read only |
| 0x0006 | Primary Service | 0x2800 | | `0x1801` (GATT). Group 0x0006 to 0x0009 |
| 0x0007 | Characteristic | 0x2803 | | Indicate, value handle 0x0008, UUID 0x2A05 |
| 0x0008 | Service Changed | 0x2A05 | Indicate | Never indicated. Not readable |
| 0x0009 | CCCD | 0x2902 | | Read and write, 2 B. Bit 1 (indicate) is stored for this connection and never used |
| 0x000A | Primary Service | 0x2800 | | `dcdd934e-90a2-4b1b-acfe-65cb2a3eb724` (DSPi control). Group 0x000A to 0x000F |
| 0x000B | Characteristic | 0x2803 | | Write and Write Without Response (0x0C), value handle 0x000C |
| 0x000C | Command | `dcdd934f-90a2-4b1b-acfe-65cb2a3eb724` | Write, Write Without Response | Request fragments (section 9). Not readable |
| 0x000D | Characteristic | 0x2803 | | Notify (0x10), value handle 0x000E |
| 0x000E | Reply | `dcdd9350-90a2-4b1b-acfe-65cb2a3eb724` | Notify | Every message from the device, as notifications. Not readable |
| 0x000F | CCCD | 0x2902 | | Read and write, 2 B. Bit 0 (notify) enables replies |

The two vendor characteristic UUIDs count on from the service UUID in their first field (…4e, …4f, …50).

**Discover by UUID.** The handles above are stable in this firmware, but a client must find the service and characteristics by UUID on every connection and must not rely on cached handles. Service Changed exists but is never indicated, and the device stores no bond, so a client caching handles across a firmware update would have no warning of a change.

There is no Database Hash or Client Supported Features characteristic, so GATT robust caching is not available.

---

## 7. ATT server

### 7.1 Supported PDUs

| Opcode | PDU | Device behaviour |
|---|---|---|
| 0x02 | Exchange MTU Request | Answered with server MTU 247 (section 7.2) |
| 0x04 | Find Information Request | Supported |
| 0x06 | Find By Type Value Request | Supported for type 0x2800 (primary service by UUID). Any other type: Attribute Not Found |
| 0x08 | Read By Type Request | Supported, 16-bit or 128-bit type |
| 0x0A | Read Request | Supported |
| 0x0C | Read Blob Request | Supported |
| 0x10 | Read By Group Type Request | Type 0x2800 only. Any other group type: Unsupported Group Type (0x10) |
| 0x12 | Write Request | CCCDs and the command characteristic |
| 0x52 | Write Command | CCCDs and the command characteristic. No response, and no error on failure |
| 0x1E | Handle Value Confirmation | Ignored (the device never indicates) |
| Any other request | Read Multiple (0x0E), Prepare Write (0x16), Execute Write (0x18), Read Multiple Variable (0x20) and the rest | Error Response, Request Not Supported (0x06) |
| Any other command (bit 6 set), including Signed Write (0xD2) | | Ignored silently |
| Responses, notifications and indications from the central | | Ignored |

**No long writes.** Prepare Write and Execute Write are not supported, so a client must never write a value longer than MTU - 3 bytes. Android's default write type falls back to a prepared write for long values. Keep every fragment within MTU - 3 (section 9.2).

### 7.2 MTU

The server MTU is 247, which fills one 251-octet LE data PDU. A central's Exchange MTU Request gets a response of 247, and the MTU in use becomes the smaller of the two, never below 23. Until an exchange, the MTU is 23. A repeat exchange is answered again and the MTU follows it.

Every MTU from 23 up works. A smaller MTU only means more fragments: at MTU 23 even the smallest request (20 B plus the 1 B fragment header) takes two writes. MTU 247 is strongly recommended. On Android call `requestMtu(247)` (or larger) after connecting. iOS, macOS and bleak on macOS exchange a large MTU on their own.

ATT responses (to reads and discovery) are at most min(MTU, 56) bytes, a fixed limit of the device's response buffer. Every value in the database fits that, and standard discovery handles short responses, so a client sees no difference. Reply notifications are not subject to it.

### 7.3 Error responses

| Condition | ATT error |
|---|---|
| Handle 0 or above 0x000F, or a range with start 0 or start above end | Invalid Handle (0x01) |
| Read of Service Changed, Command or Reply values | Read Not Permitted (0x02) |
| Write to any handle other than the two CCCDs and the command value | Write Not Permitted (0x03) |
| Malformed PDU length | Invalid PDU (0x04) |
| Unsupported request | Request Not Supported (0x06) |
| Read Blob offset past the value | Invalid Offset (0x07) |
| Nothing in the range matches | Attribute Not Found (0x0A) |
| CCCD write of other than 2 bytes | Invalid Attribute Value Length (0x0D) |
| Read By Group Type with a type other than 0x2800 | Unsupported Group Type (0x10) |

The device never answers Insufficient Authentication, Insufficient Encryption or Insufficient Authorization.

### 7.4 The command characteristic: write vs write without response

Both work and both feed the same reassembly. **Write Without Response is preferred**: it avoids a round trip per fragment, and it is what the tested reference client uses.

A Write Request is answered with a Write Response after the fragment has been taken in. The device sends a Write Response for every Write Request to the command value, including one whose fragment it dropped (section 9.4), so a Write Response does not mean the request was accepted. Only the reply message says that.

### 7.5 CCCDs

| CCCD | Meaning |
|---|---|
| 0x000F (Reply) | Bit 0 set: replies, notifications and telemetry are sent. Bit 0 clear: nothing is sent. Bit 1 (indicate) is ignored. Writing `02 00` therefore turns replies **off** |
| 0x0009 (Service Changed) | Bit 1 is stored and readable. Nothing is ever indicated |

Both CCCDs reset to 0 at every connection. Nothing is remembered between connections, since the device does not bond. A client must write `01 00` to 0x000F after every connect, and should use a Write Request so it knows the subscription is in place before the first request.

Replies are notifications, never indications. The device does not wait for any acknowledgement at the ATT layer. Delivery rests on the link layer.

**With notifications off, requests do not run.** *(Hardware-tested on RP2040, 2026-12-13.)* A request is dropped, unrun and unanswered, when bit 0 is clear at the moment the device would dispatch it. That covers a request completed while bit 0 is clear and one whose bit 0 was cleared after it completed but before its dispatch, so a request never runs without a way to answer it. The drop is counted in `RADIO.BLE_STATUS` "messages lost (notifications off)" (offset 46). It never reaches the control layer, so `RADIO.CTRL_STATUS` does not count it, it claims no control and it does not count as activity for the idle timeout (section 4.4). The client sees a timeout and, once subscribed, its resend runs. A reply already going out when bit 0 is cleared is cut off and counted the same way. Turning notifications off does not release control at once, but the holder's requests no longer run, so it lapses 10 s after its last one that did.

---

## 8. Security

There is no pairing, bonding or encryption. The link is always unencrypted.

| Central action | What the central sees |
|---|---|
| SMP Pairing Request (or any SMP PDU other than Pairing Failed) | Pairing Failed, reason 0x05 Pairing Not Supported |
| Start encryption with a stored key (LTK Request at the device) | LTK Request Negative Reply. Encryption fails and the central typically reports a key-missing failure. Some centrals then disconnect |
| Ordinary GATT use | No attribute needs security, so iOS, macOS and Android never start pairing by themselves |

Expected platform behaviour (not yet observed on hardware). iOS and Android show no pairing prompt in normal use. An app that calls Android `createBond()`, or a user who tries to pair the device from system Bluetooth settings, gets a pairing failure. Do not pair. The BLE identity cannot be paired and is not related to the classic Bluetooth audio pairing, which uses a different address.

**The token travels in clear text.** In token mode every request carries the 8-byte token unencrypted, so any BLE sniffer in radio range can capture it and then control the device over BLE or Wi-Fi. Over BLE the token keeps out casual clients, not a determined one. The same is true on an open Wi-Fi network. The token never appears in any GET, notification or advertisement.

LE signalling channel requests are refused: an LE credit-based connection request gets "LE_PSM not supported", and any other request gets Command Reject. No L2CAP channel other than ATT is used.

---

## 9. Message framing

### 9.1 Messages

A **message** is exactly one UDP control datagram. The device takes these from the client.

| Message | Layout reference | BLE size |
|---|---|---|
| GET, SET, DISCOVER, HELLO, BYE request | 20 B request header, then the payload (UDP spec) | 20 to 276 B |

The device sends these to the client.

| Message | First bytes | BLE size |
|---|---|---|
| Reply | `A5`, request type with bit 7 set, seq u16, status, 0, length u16 | 8 to 276 B |
| Notification | `A5 40` | 6 B header plus one notification packet (at most 64 B) |
| Control-taken notice | `A5 41` | 30 B |
| Telemetry push | `A5 42` | 13 B header plus sections, at most 276 B |

Byte 1 classifies a finished message. Bit 7 set is a reply, to be matched on type and seq. 0x40, 0x41 and 0x42 are the unsolicited types. A client ignores any other value.

### 9.2 Fragments

Every write to the command characteristic and every notification on the reply characteristic is one **fragment**: one header byte, then data.

| Bit | Mask | Meaning |
|---|---|---|
| 7 | 0x80 | First fragment of a message |
| 6 | 0x40 | Last fragment of a message |
| 0 to 5 | 0x3F | Fragment index within the message: 0 for the first, then 1, 2 and so on, modulo 64 |

A message that fits in one fragment has header 0xC0. The index restarts at 0 with every message. A message of at most 276 B never needs more than 15 fragments, so the index never wraps in practice. Fragments of one message are sent in order and never interleave with fragments of another message.

**Fragment sizes.**

| Direction | Data bytes per fragment |
|---|---|
| Client to device | At most MTU - 4 (the write value is at most MTU - 3, the ATT limit). Any size from 0 to that is accepted. On CoreBluetooth use `maximumWriteValueLength(for: .withoutResponse) - 1` |
| Device to client | min(MTU - 3, LE buffer length - 7) - 1. With the CYW43439's 251-byte LE buffers that is MTU - 4 for every MTU up to 247: 19 B at MTU 23, 243 B at MTU 247 |

A client should fill each fragment to the maximum except the last, but the device does not require it.

### 9.3 Maximum message size and what it means

The device gathers a request into, and builds every outgoing message in, one 276-byte buffer. 276 = 20 B request header + 256 B, the largest SET payload any command accepts (`set_max` is at most 256 across the command set).

| Limit | UDP | BLE |
|---|---|---|
| Largest request | 532 B | 276 B |
| Largest SET payload | 512 B | 256 B |
| Largest GET reply data | 512 B | 268 B (276 - 8) |
| GET `wLength` 0, or above the limit | Treated as 512 | Treated as 268 |

Every ordinary GET reply is at most 256 B (the dispatcher's reply buffer), so every ordinary GET is answered whole over BLE. Only `STORE.ALL_PARAMS_CHUNK` reads can be longer, and over BLE they are cut to 268 B (section 13.2). The cut is silent: the reply is OK with the shorter length. A client must advance by the length it received.

A SET of more than 256 B cannot be sent over BLE. The device drops a request over 276 B without a reply (section 9.4), where UDP would answer `OVERSIZE`.

### 9.4 Reassembly at the device (client to device)

The device keeps one message state, which is idle, gathering a request, a request waiting for dispatch, or sending a message. These are the rules, in the order the device applies them to each fragment.

| Fragment arrives | Device action |
|---|---|
| Write value of 0 bytes (no header) | Dropped |
| First bit set, while idle, gathering or sending | Starts a new request at index 0. A request still being gathered is discarded silently. A message still being sent is cut off (the "preempt", section 10.2) |
| Any fragment while a request is waiting for dispatch | Dropped. The request it belongs to gets no reply |
| Index equal to the next expected index, while gathering | Data appended |
| Index not the next expected (out of order, repeated, or a first fragment with index other than 0) | The whole request is discarded |
| Not first, while not gathering (missing first fragment) | Dropped |
| Data would take the request over 276 B | The whole request is discarded |
| Last bit set, with the index accepted | The request is complete and waits for dispatch. At dispatch it runs only if reply notifications are on (section 7.5) |
| No accepted fragment for 2 s while gathering | The partial request is discarded and the device returns to idle (see below) |

Every drop above is silent, with no ATT error and no reply. Each is counted in `RADIO.BLE_STATUS` "fragments dropped", except a request discarded by a new first fragment, which is not counted. The client recovers by resending after its timeout, as for a lost UDP datagram (section 10.3). A complete request shorter than 20 B, or with a bad sync byte or unknown type, is dropped unanswered exactly as over UDP.

**Reassembly timeout, 2 s.** *(Hardware-tested on RP2040, 2026-12-13: discarded 2.02 to 2.05 s after the last fragment.)* A request being gathered is discarded when no fragment of it has been accepted for 2 s. Each accepted fragment restarts the 2 s, so a slow client is never cut off between fragments that keep coming. The device checks about every 0.5 s, so the discard comes between 2.0 and about 2.5 s after the last accepted fragment. It counts once in "fragments dropped". A fragment of the discarded request that arrives later is dropped as one with no first fragment. While a request is half-gathered the device sends nothing at all, so notifications and telemetry wait behind it for at most that long, then go out. A client that abandons a request can also start the next one with a first fragment at once, without waiting.

### 9.5 Reassembly at the client (device to client)

A client should apply these rules.

- On a first fragment, discard anything partly gathered and start a new message.
- Append a fragment only if its index is the next expected one. On any gap, discard the message.
- Discard data that arrives without a first fragment.
- A message is complete on its last fragment. Then classify it by byte 1 (section 9.1).
- A message cut off by a preempt (section 10.2) ends without a last fragment. The next first fragment discards it. Never parse a partial message.
- Do not time out partial messages on a clock. The next first fragment is the signal.

### 9.6 Worked example 1: one-fragment GET at MTU 247

`SYS.PLATFORM` is page 0x01, command 0x20. Open mode, so the token is zero. Sequence number 0x0001, `wLength` 7.

Request message, 20 B:

| Bytes | Field |
|---|---|
| `A5` | Sync |
| `02` | Type GET |
| `01 00` | seq 1 |
| `00 00 00 00 00 00 00 00` | Token (zero: open mode) |
| `20` | bRequest: command 0x20 |
| `00` | Flags |
| `00 00` | wValue |
| `00 01` | wIndex 0x0100: page 0x01 in the high byte. The low byte is ignored |
| `07 00` | wLength 7 |

One write to handle 0x000C, 21 B:

```
C0 A5 02 01 00 00 00 00 00 00 00 00 00 20 00 00 00 00 01 07 00
```

The reply arrives as one notification on handle 0x000E, 16 B. The 7 bytes of payload are the `SYS.PLATFORM` reply (values from the bench unit, layout in `commands.md`).

```
C0 A5 82 01 00 00 00 07 00 00 01 17 04 01 07 03
```

That is header 0xC0, then the reply message. It holds `A5`, type 0x82 (GET reply), seq 1, status 0x00 OK, a zero byte, length 7 and the payload.

At MTU 23 the same request needs two writes, because 21 B exceeds the 20 B write limit. The first is `80` followed by the first 19 bytes. The second is `41 00`, the last fragment at index 1 carrying the final byte of wLength. The 16 B reply still fits in one notification.

### 9.7 Worked example 2: multi-fragment HELLO at MTU 23

HELLO with a 33 B payload (client ID `11 22 33 44 55 66 77 88`, name "Console", no take flag), seq 2, open mode. The message is 53 B. At MTU 23 each write carries at most 19 data bytes, so it goes in three writes.

Message bytes 0-52 are the header `A5 20 02 00`, eight zero token bytes, `00 00 00 00 00 00` (bRequest, flags, wValue, wIndex), `21 00` (wLength 33), then the ID, the name "Console" padded with zeros to 24 bytes, and flags 0.

| Write | Header | Data (message bytes) | Value on the air |
|---|---|---|---|
| 1 | `80` first, index 0 | 0 to 18 | `80 A5 20 02 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 21` |
| 2 | `01` index 1 | 19 to 37 | `01 00 11 22 33 44 55 66 77 88 43 6F 6E 73 6F 6C 65 00 00 00` |
| 3 | `42` last, index 2 | 38 to 52 | `42` then 15 zero bytes |

The reply is one notification, `C0 A5 A0 02 00 00 00 00 00`. Type 0xA0 is the HELLO reply, seq 2, status OK, no payload. Had another client held control, the status would be 0x0A `IN_USE` with the holder's 24-byte name as payload.

### 9.8 Worked example 3: multi-fragment reply

The DISCOVER reply is 105 B (8 B header plus the 97 B payload). At MTU 247 it arrives as one notification with header 0xC0. At MTU 23 it arrives as six notifications of at most 19 data bytes.

| Notification | Header | Data bytes |
|---|---|---|
| 1 | `80` | 0 to 18 |
| 2 | `01` | 19 to 37 |
| 3 | `02` | 38 to 56 |
| 4 | `03` | 57 to 75 |
| 5 | `04` | 76 to 94 |
| 6 | `45` (last, index 5) | 95 to 104 |

If the client sent a new request after notification 3, the device would stop this message there. The client would see notifications 1 to 3, no last fragment, then the first fragment of the new reply, and would discard the partial DISCOVER reply.

---

## 10. Flow and ordering

### 10.1 One request in flight

**A client must keep at most one request outstanding** and send the next only after the reply has fully arrived or the request has timed out. This is stricter than a convention. The device holds one message buffer for both directions, which has two consequences.

- A request sent while the previous one still waits for dispatch is dropped without a reply (section 9.4).
- A request sent while the previous reply is still arriving cuts that reply off (section 10.2).

The device dispatches a complete request on its next main-loop pass, typically well under a millisecond, and builds the reply in the same buffer. Round-trip time is dominated by the connection interval.

### 10.2 What shares the reply characteristic

The device sends one message at a time on the reply characteristic. The candidates, in priority order, are listed below.

1. The reply to the request just dispatched. A complete request is always dispatched before anything else is sent.
2. A control-taken notice owed to this client (section 11).
3. One pending notification.
4. A telemetry push, when due.

At most one unsolicited message starts per device poll, and none starts while a request is being gathered (for at most about 2.5 s, section 9.4) or waits for dispatch.

**Preempt.** A first fragment from the client always wins. If the device is in the middle of sending any message when it arrives, the device stops sending that message, without its last fragment, and takes the new request. The table gives what happens to the cut message.

| Message cut off | Outcome |
|---|---|
| A reply | Lost. Only a client that broke the one-request rule can cause this |
| A notification (`A5 40`) | Not lost. It stays queued and is sent again whole after the new reply |
| A control-taken notice (`A5 41`) | Not lost. Sent again whole |
| A telemetry push (`A5 42`) | Lost. The next refresh replaces it |

### 10.3 Sequence numbers, timeouts and resends

Sequence numbers work exactly as over UDP. Each new request takes the next seq, a resend keeps it, the reply echoes it, and the device runs a resent SET only once (it answers a repeat of its last SET from the saved status). A client discards any reply whose type or seq does not match the outstanding request.

Over BLE the link layer retransmits lost packets, so a message is lost only by the device's own drops (section 9.4), a preempt, notifications being off, or a disconnect. Resends should therefore be rare and need not be aggressive. The UDP schedule of 150, 300, 600 and 1,200 ms is too eager for BLE.

**Recommended schedule.** Wait 1 s for a reply, then resend with the same seq. The reference client (`tools/radio/ble_ctrl.py`) waits 1, 2 and 3 s across three sends and then reports a timeout. A disconnect ends every outstanding request at once.

**Measured** (Pico W, macOS central via bleak, MTU 247, data length 251, Wi-Fi joined, 2026-12-12). These are 1,000-operation soaks of alternating `SYS.PLATFORM` GETs and `ROUTE.MASTER_VOLUME` SETs.

| Run | Errors | Resends | RTT median | p95 | p99 | Max |
|---|---|---|---|---|---|---|
| Soak | 0 | 0 | 60.0 ms | 63.1 to 63.5 ms | 90.1 ms | 94.0 to 121.8 ms |
| Soak with 250 ms telemetry running | 0 | 0 | 60.0 ms | 62.8 ms | 89.6 ms | 92.6 ms |

Expect a different median on another central, since it depends on the connection interval the central picks.

---

## 11. Control (the holder) over BLE

All the rules of "One network controller" apply to BLE unchanged, and **one holder is shared by UDP and BLE**. A BLE client and a Wi-Fi client contend for control exactly as two Wi-Fi clients do. USB, UART and I2C are never blocked.

| Item | Over BLE |
|---|---|
| How the BLE peer is identified | As IP 0, port 0 (no UDP sender can have these). The connected central is the only BLE peer. `RADIO.CTRL_HOLDER` shows a BLE holder with flags bit 16, IP 0 and port 0. `RADIO.BLE_STATUS` flag 64 is also set |
| HELLO, BYE | Identical to UDP, payloads included |
| GET or SET without HELLO while control is free | Claims control as an anonymous client, as over UDP |
| HELLO without take while another client holds control (either transport) | `IN_USE` (0x0A) with the holder's 24-byte name |
| HELLO with take | Moves control to the sender at once. The displaced holder gets one control-taken notice (`A5 41`) on its own transport, UDP or BLE |
| HELLO carrying the holder's nonzero client ID from the other transport | Silent reclaim: control moves to the new transport without a notice. A client that switches between Wi-Fi and BLE should keep one client ID |
| GET or SET from a non-holder | `IN_USE`, not run |
| Holder lapse | 10 s after the holder's last authenticated request, as over UDP. Telemetry pushes do not count. The BLE link stays up until the idle timeout, 30 s after the central's last request (section 4.4) |
| BLE disconnect, including the device's own idle disconnect | Frees a BLE holder at once (measured: freed by the time the next UDP request arrived). Any telemetry subscription ends with reason 8 |
| BLE control switched off | Disconnects the central and frees a BLE holder (telemetry end reason 5) |
| Radio restart | Frees the holder on either transport (telemetry end reason 7) |
| Bluetooth controller restart alone | Drops the central and frees a BLE holder (telemetry end reason 8) |
| Notifications turned off (CCCD) | Does not free control at once. Its requests no longer run (section 7.5), so the holder lapses 10 s after its last request that ran, and the link is dropped 30 s after it (section 4.4) |
| UDP switched off, or the Wi-Fi address lost | Frees a UDP holder only. A BLE holder keeps control |
| Token or open-mode change | Frees the holder on either transport |
| DISCOVER | Works over BLE, needs no token, never claims control. Payload identical to UDP. Byte 64 bit 2 (value 4) means the holder is on BLE |

**Keeping control.** Send some request at least every 10 s. A HELLO every 3 s, as Wi-Fi clients do, is the recommended keepalive. The same requests keep the link up (section 4.4).

**What the losing side sees.** A BLE client displaced by a UDP take receives the `A5 41` notice as a BLE message. If the notice is cut by a preempt it is resent. Any later request of the displaced client gets `IN_USE`, so it always finds out. Telemetry to it stops at once.

On the bench, 13 of 13 holder checks between a BLE client and a UDP client passed. They covered claim, refusal naming the holder, take in both directions, exactly one notice each way, silent reclaim by ID in both directions, release on BLE disconnect, and a free claim afterwards.

**Shared counters.** `RADIO.CTRL_STATUS` counts BLE messages together with UDP datagrams ("datagrams", "dispatched", "malformed", "bad token" and so on). Its peer IP and port read 0 for a BLE holder. The bad-token limiter treats every BLE client as one address: after 8 bad tokens in a 10 s window, `AUTH` replies to BLE are muted for the rest of the window. A request with the valid token is always served.

**Per-transport results.** `SYS.LAST_RESULT` keeps a separate slot for BLE, so a BLE client reads the result of its own last BLE request. Parameter-change notifications caused by a BLE SET carry source 11 (`PARAM_SRC_BLE`). A UDP SET carries 10. A client suppresses echoes of its own changes by that source.

---

## 12. Notifications and telemetry over BLE

### 12.1 Notifications

Notifications go only to the holder, on the holder's transport. Their content is identical to UDP. Each `A5 40` message carries one notification packet, with the same 8-bit packet sequence and the same events.

The delivery guarantee is stronger than over UDP. Over BLE a notification leaves the device's queue only after its last fragment has been handed to the controller. If it is cut off by a preempt, or notifications are off, or the link drops before then, it stays queued and is sent again whole later. Each notification is therefore delivered exactly once while the link and the holder stay the same. The one exception: a BLE holder that lapses and claims control again while a notification is still going out receives that notification twice. A client should tolerate a repeated packet sequence number.

On the bench, 200 parameter changes made over USB during back-to-back BLE GETs gave 200 notifications, no duplicates and contiguous sequence numbers, in two runs.

While notifications are off, or a request is half-gathered (at most about 2.5 s), notifications wait in the device's queue. If the queue overflows, notifications are dropped and counted in `RADIO.CTRL_STATUS` bytes 38-39, exactly as for a slow UDP holder. A gap in the packet sequence means the client should re-read state.

### 12.2 Telemetry

A BLE holder subscribes with `RADIO.TELEMETRY` (0x0D47) exactly as a UDP holder does. The SET, the GET, the push layout, sections, epoch and lifetime are identical to UDP. These are the differences.

| Item | UDP | BLE |
|---|---|---|
| Interval range | 33 to 5,000 ms | 250 to 5,000 ms. A smaller requested interval is raised to 250 ms, and `RADIO.TELEMETRY` GET shows the interval in use |
| Largest push | 580 B | 276 B: 13 B header plus at most 263 B of sections |
| Parts per refresh | 1 or 2 | 1 or 2. Sections that fit neither part are cut and counted (GET bytes 18-19). Over BLE a full section set generally needs both parts |
| Resend | Never | Never. A push cut by a preempt is lost and the next refresh replaces it |
| End reason 8 | Wi-Fi address lost | BLE link dropped |

A push never delays a reply: a request preempts a push in flight. When a push cannot start (a request is in progress, or notifications are off) the device retries for up to half an interval and then skips that refresh, as over UDP. Nothing builds up.

Measured at a 250 ms interval during a 1,000-operation soak: 4.01 pushes per second, with no effect on the soak's errors or RTT.

---

## 13. Commands that behave differently over BLE

### 13.1 Refused commands

Exactly the commands refused over UDP are refused over BLE, with `VC_ERR_BLOCKED` (0x16). There are no BLE-only refusals.

- The one wired-only SET, `SYS.ENTER_BOOTLOADER`.
- Every command flagged `USB_ONLY` in `dspi_commands.json`, in both directions, except `STORE.ALL_PARAMS_CHUNK`.
- Every SET flagged `SET_USB_ONLY` (among them `RADIO.CTRL_CONFIG`, `RADIO.WL_SOURCES`, which replaced `RADIO.BT_CONFIG` on 2026-12-16, `RADIO.WIFI_FORGET`).
- `STORE.ALL_PARAMS` (single shot) and `MEAS.RTA_BANDS_ALL`.

Together these mean a BLE client cannot switch BLE or Wi-Fi control on or off, change the token, or enter the bootloader.

`SYS.COMMAND_INFO` reports each command's flags. The list in `current_architecture.md` "UDP control transport (Phase 4)", "Wired-only commands", applies to BLE.

### 13.2 Bulk parameters

`STORE.ALL_PARAMS_CHUNK` (0x0241) moves the bulk parameter block over BLE in the same chunk session as over UDP, with `wValue` the byte offset. Every rule of the UDP chunk session holds. Offset 0 opens a session and SET chunks must arrive in order. Other requests may run between chunks. A resent SET chunk is answered from its saved status, a lost reply to the final GET chunk means reading again from offset 0, and a holder change aborts the session.

These are the BLE differences.

| Item | UDP | BLE |
|---|---|---|
| GET chunk | Up to 512 B | Up to 268 B. A larger `wLength`, or 0, gives 268 B |
| SET chunk | Up to 512 B | Up to 256 B. A larger chunk cannot be sent (section 9.3) |
| Recommended chunk size | 512 B | 256 B, both directions |
| Chunks for the 5,920 B block (wire V38) | 12 | 24 at 256 B |
| Time for a full block | About 50 ms | About 1.5 s (24 round trips at about 60 ms) |

Read the block's real length from its header in the first chunk rather than hard-coding it (`bulk_params_chunking.md`).

**Stale-session hazard.** The device may end a wireless chunk session that has seen no chunk for 500 ms. A BLE resend after a 1 s timeout can arrive after that. If a chunk request gets `VC_ERR_STATE` (0x18), restart the transfer from offset 0. A client should send each chunk as soon as the previous reply arrives.

UDP and BLE use the same bulk buffer. While a UDP or USB transfer holds it, a BLE offset-0 chunk gets `VC_ERR_BUSY` or `BULK_LOCKED`, which the client retries.

### 13.3 Other differences

| Command | Difference over BLE |
|---|---|
| `RADIO.TELEMETRY` SET | 250 ms interval floor (section 12.2) |
| `RADIO.WIFI_ENABLE` 0 | Leaves the Wi-Fi network only. The BLE link is not affected |
| `RADIO.WIFI_COUNTRY` SET | Restarts the radio, which drops the BLE central. The reply may not arrive |
| `STORE.FACTORY_RESET`, preset load and save, flash writes | Allowed. Radio settings are kept. The radio is paused briefly during the flash write, which can delay the reply. Not yet exercised over BLE |

Every other command behaves exactly as over UDP.

---

## 14. `RADIO.BLE_STATUS` (0x0D48)

GET only, 52 B, any transport (USB, UART, I2C, UDP, BLE). With no radio fitted every byte is 0. Multi-byte integers are little-endian except the two addresses.

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Flags. 1 BLE control on. 2 Bluetooth host running. 4 advertising. 8 central connected. 16 reply notifications on (CCCD bit 0 set). 32 BLE address stored. 64 the holder of control is on BLE. 128 advertising halted by a controller error |
| 1 | 1 | Advertising set-up steps done. 1 address, 2 parameters, 4 advertising data, 8 scan response, 16 advertising on, 32 slow interval (A2DP streaming). 64 advertising held off by a Wi-Fi audio stream (AirPlay builds, section 4.5) |
| 2 | 1 | Message state. 0 idle, 1 gathering a request, 2 request waiting for dispatch, 3 sending a message |
| 3 | 1 | LE packets the controller still takes (0 to byte 17) |
| 4 | 6 | Own random static address, most significant byte first. Valid when flag 32 is set, even while BLE is off |
| 10 | 6 | Central address, most significant byte first. The connected central, or the last one since the Bluetooth host started |
| 16 | 1 | Central address type as HCI reports it (0 public, 1 random) |
| 17 | 1 | LE packets usable in flight (at most 4) |
| 18 | 2 | ATT MTU in use (23 until an exchange, back to 23 on disconnect) |
| 20 | 2 | LE data length, maximum TX octets, from the last Data Length Change (0 before one) |
| 22 | 2 | Controller LE ACL buffer size in bytes |
| 24 | 2 | Counter count (13). Read this many counters, so later firmware can append |
| 26 | 2 | Connections accepted |
| 28 | 2 | Disconnects, from either side, the idle disconnect included |
| 30 | 2 | Centrals refused (second central, BLE off, wrong role) |
| 32 | 2 | ATT PDUs received |
| 34 | 2 | ATT Error Responses sent |
| 36 | 2 | Requests received (complete messages, those later dropped because notifications were off included) |
| 38 | 2 | Messages sent (completed) |
| 40 | 2 | Fragments dropped, and partial requests discarded by the 2 s reassembly timeout (section 9.4) |
| 42 | 2 | Outgoing messages cut off by a request (preempts) |
| 44 | 2 | ATT, signalling or SMP responses dropped for lack of a response buffer |
| 46 | 2 | Messages lost because notifications were off: outgoing messages cut off, and complete requests dropped unrun (section 7.5) |
| 48 | 2 | Advertising command errors |
| 50 | 2 | SMP PDUs refused |

Bytes 1-3 and 10-51 are zero while the Bluetooth host is not running (flag 2 clear), except byte 24. Counters are u16 and wrap. They restart from zero whenever the Bluetooth host restarts, including when BLE is switched off with the audio sink off.

A bench example, read over BLE itself while connected (Pico W, macOS central):

```
7B 0F 02 03 F0 8A 0F ED 00 EC F8 4D 89 71 EB 1A 00 04 F7 00 FB 00 FB 00 0D 00 ...
```

Flags 0x7B (on, host, connected, notify, address, holder on BLE), set-up steps 0x0F (advertising off while connected), message state 2 (this request), 3 of 4 LE packets free, own address F0:8A:0F:ED:00:EC, central F8:4D:89:71:EB:1A (public), MTU 247, data length 251, LE buffer 251, 13 counters.

Related status is in `RADIO.CTRL_CONFIG` flag 16 (BLE live), `RADIO.CTRL_HOLDER` flag 16 (holder on BLE) and `RADIO.BT_STATUS` (controller state).

---

## 15. Limits and known gaps

**Tested** (2026-12-12). One unit, a Pico W (RP2040, CYW43439), firmware v1.1.7-beta3 plus this transport, with Wi-Fi joined throughout. One central, bleak on macOS (CoreBluetooth), negotiating MTU 247 and data length 251.

- Advertising, the address, toggling and reboot (3 of 3 toggles, address kept).
- The regression suite over BLE gave 160 pass, 15 fail and 2 error. It matched the UDP run except one analyser test that is timing-sensitive at 60 ms per round trip. Every other failure is a wired-only, USB-only or chunk-size refusal that UDP shares.
- 13 of 13 cross-transport holder checks.
- Exactly-once notifications (200 of 200, twice).
- 1,000-operation soaks with and without telemetry, 0 errors, 0 resends.
- The notification gate, the 2 s reassembly timeout and the 30 s idle disconnect (2026-12-13, `bench_results/ble_traps_2026-12-13`). An unsubscribed SET did not run. A half-sent request was discarded after 2.02 to 2.05 s and held notifications resumed. A silent central, one doing only GATT reads and an unsubscribed one sending HELLOs were each dropped at 30.03 to 30.06 s, and one sending HELLO every 3 s for 122 s was kept. A 200-operation soak on that image had 0 errors.
- Main-loop cost while advertising, connected, under a request soak and with telemetry, with and without USB audio, with 0 underruns and 0 tone slips.

**Not tested. Do not treat as verified.**

- RP2350 (Pico 2 W). It builds, but has never run BLE control.
- iOS and Android centrals, and therefore every statement in section 8 about pairing prompts and in section 7.2 about Android MTU and write behaviour.
- ESP32, Windows and Linux centrals.
- Coexistence under load with Bluetooth audio streaming (SBC or AAC) or AirPlay streaming. The advertising interval change during A2DP is host-tested only.
- BLE control with Wi-Fi disabled or not joined.
- MTUs other than 247 on hardware (MTU 23 is host-tested).
- Switching BLE off with a central connected and the audio sink off (section 16, item 9).
- Factory reset, preset load and other flash writes issued over BLE.
- The disconnect reason (0x13) a central sees on an idle disconnect. bleak on macOS does not expose it.

---

## 16. Traps for client authors

1. **Subscribe before sending anything.** A request sent before the reply CCCD is enabled is dropped unrun, with no reply, so the client only sees a timeout.
2. **One request at a time.** A second request before the first reply is complete is dropped or cuts the first reply off.
3. **Fragments of at most MTU - 3 bytes per write.** The device has no Prepare Write. Android's default write type may use it for long values.
4. **`02 00` on the reply CCCD turns replies off.** Write `01 00`.
5. **Finish or restart a request.** An abandoned partial request blocks all device-to-client traffic until the next first fragment, or for 2 to about 2.5 s until the device discards it.
6. **Keep the link busy, or disconnect when done.** The device does not advertise while connected, so a connected central keeps everyone else out. It drops a central that has sent no request for 30 s. ATT traffic and requests sent while unsubscribed do not keep the link.
7. **Chunk reads are cut to 268 B without an error.** Advance by the bytes received.
8. **Chunk sessions can expire after 500 ms.** A slow resend can need a restart from offset 0.
9. **Switching BLE off with the audio sink off** resets the Bluetooth controller rather than sending a clean disconnect. A central may notice the drop only at its supervision timeout.
10. **Rediscover the GATT database on every connection.** Service Changed is never indicated.

---

## 17. Implementer's checklist

1. **Enable (once, over USB).** Read `RADIO.CTRL_CONFIG`. If flag 16 is clear, write it back with bit 0x02 set. Decide token or open mode, and set the token over USB if needed. Optionally read `RADIO.BLE_STATUS` bytes 4-9 to learn the advertising address.
2. **Scan.** Active scan, filtered on service UUID `dcdd934e-90a2-4b1b-acfe-65cb2a3eb724`. Take the name from the scan response. Expect up to about 1 s between advertisements while the unit plays Bluetooth audio.
3. **Connect.** On Android use `connectGatt(..., TRANSPORT_LE)`. Do not pair or bond.
4. **MTU.** Exchange MTU, asking for 247 or more. Compute the write fragment size as MTU - 4 data bytes.
5. **Discover.** Find the service, the command characteristic (`…934f…`) and the reply characteristic (`…9350…`) by UUID.
6. **Subscribe.** Write `01 00` to the reply CCCD with a Write Request and wait for the Write Response.
7. **Identify (optional).** Send DISCOVER (type 0x10, zero token). Read the serial at offset 48, the firmware version at 2-5, and the holder at 64-96.
8. **HELLO.** Send HELLO with the client's persistent ID and display name. On `IN_USE`, show the holder's name and offer to take control (HELLO with the take flag).
9. **Command loop.** One request at a time. New seq per request, same seq on resend. Resend after 1 s without a reply. Match replies on type and seq. File `A5 40` as notifications, `A5 41` as loss of control, `A5 42` as telemetry. Send a request at least every 10 s (HELLO every 3 s). This also keeps the link, which the device drops after 30 s without a request. On an unexpected disconnect, reconnect from step 3.
10. **Telemetry (optional).** `RADIO.TELEMETRY` SET with an interval of 250 ms or more. Re-send it, or any request, within 10 s.
11. **Teardown.** Send BYE, then disconnect. A disconnect alone also releases control.

---

## 18. Conformance

A conforming central does the following.

- Discovers the service and both characteristics by UUID on every connection.
- Enables notifications (`01 00` on 0x000F) before its first request, since a request sent without them never runs.
- Writes no value longer than MTU - 3 bytes, and never uses Prepare Write or Execute Write.
- Starts every message with a first fragment of index 0, numbers fragments consecutively modulo 64, and sets the last bit on the final fragment.
- Sends no request larger than 276 bytes and no SET payload larger than 256 bytes.
- Keeps at most one request outstanding and waits for the whole reply.
- Resends only with the same seq, and only after a timeout of about 1 s or more.
- Reassembles notifications by index, discards a message on any gap or on a new first fragment, and never parses a partial message.
- Classifies finished messages by byte 1 and ignores types it does not know.
- Tolerates a repeated notification packet sequence number.
- Sends a request at least every 10 s while it wants to keep control, and in any case at least every 30 s while it stays connected.
- Moves the bulk parameter block in chunks of at most 256 bytes, advancing by the bytes received.
- Does not pair, bond or request encryption.
- Sends BYE and disconnects when finished.

A conforming device (this firmware) does the following.

- Advertises the service UUID only while BLE control is on and no central is connected.
- Serves the database of section 6 with server MTU 247 and no security requirements.
- Accepts one central and disconnects any other with reason 0x13.
- Carries byte-identical UDP control messages of at most 276 bytes, framed as in section 9.
- Dispatches each complete request once and answers it on the reply characteristic, and drops unrun any request that would be dispatched while reply notifications are off.
- Discards a half-gathered request 2 s after its last accepted fragment.
- Disconnects, with reason 0x13, a central from which no request has gone to dispatch for 30 s.
- Delivers each notification and control-taken notice exactly once per holder and link, and never resends telemetry.
- Frees a BLE holder on disconnect and shares one holder with UDP.
