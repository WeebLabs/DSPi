# Bluetooth Host Stack Research: A2DP Sink, AVRCP Volume, BLE Control

*Research note, written 2026-12-03. Nothing here is implemented. Companion to `../wifi_bluetooth_plan.md` sections 5, 6 and 8.*

## 0. How to read this note

This note covers everything above the HCI transport. It assumes a working layer that can send an HCI command or ACL packet and deliver HCI events and ACL packets. The radio bus that carries them is covered in `research_bus.md`.

Every fact carries a source tag.

| Tag | Meaning |
|---|---|
| [Core] | Bluetooth Core Specification v5.x, with volume and part. Section names are given where the number is not certain. |
| [A2DP], [AVDTP], [AVRCP], [AVCTP], [GAVDP], [DID] | The Bluetooth SIG profile specification of that name. A2DP 1.3/1.4, AVDTP 1.3, AVRCP 1.6, AVCTP 1.4. |
| [BTstack: path] | BTstack 1.6.x source as bundled with the Pico SDK. DSPi's own submodule at `firmware/pico-sdk/lib/btstack` is empty, so the copy read was `/Users/weeblabs/DSPi-Zero-old-layout/pico-sdk/lib/btstack`. |
| [PicoSDK: path] | Pico SDK glue in `/Users/weeblabs/DSPi-Zero-old-layout/pico-sdk/src/rp2_common/pico_cyw43_driver/` or its `test/kitchen_sink/btstack_config.h`. |
| [AOSP: file] | Android Bluetooth module, `android.googlesource.com/platform/packages/modules/Bluetooth`, main branch, read 2026-12-03. |
| [Apple ADG] | Apple "Accessory Design Guidelines for Apple Devices", revision dated 2026-10-30, `developer.apple.com/accessories/Accessory-Design-Guidelines.pdf`. Chapter numbers are from that revision. |
| [Est] | My estimate or design recommendation. Not measured, not taken from a source. |
| [Mem] | From general working knowledge of these stacks, not re-verified for this note. Treat as likely but check against a trace. |

Byte layouts use hex. Multi-byte HCI, L2CAP, ATT and SMP fields are little-endian [Core]. AVDTP, AVCTP, AVRCP, SDP and RTP fields are big-endian [AVDTP], [AVCTP], [Core Vol 3 Part B]. The one exception inside A2DP is the vendor codec element, whose vendor ID and codec ID are little-endian [A2DP 4.7], [AOSP: a2dp_vendor_aptx.cc].

---

## 1. HCI

### 1.1 Packet formats

| Packet | Layout | Source |
|---|---|---|
| Command | opcode (2, LE, OGF<<10 \| OCF), param length (1), params | [Core Vol 4 Part E 5.4.1] |
| ACL data | handle (12 bits) \| PB flag (2 bits) \| BC flag (2 bits) as 2 bytes LE, data length (2, LE), data | [Core Vol 4 Part E 5.4.2] |
| Event | event code (1), param length (1), params | [Core Vol 4 Part E 5.4.4] |

PB flag values matter. Host to controller, use `00` (first, non-flushable) to start an LE L2CAP PDU and `10` (first, flushable) or `00` for BR/EDR. Use `01` for continuation fragments. Controller to host, `10` marks the first fragment and `01` a continuation [Core Vol 4 Part E 5.4.2]. LE links do not accept automatically-flushable starts, so do not send `10` on an LE handle [Core], [Mem].

Command Complete (0x0E) carries Num_HCI_Command_Packets (1), the opcode (2) and return parameters starting with a status byte. Command Status (0x0F) carries status (1), Num_HCI_Command_Packets (1) and opcode (2) [Core Vol 4 Part E 7.7.14, 7.7.15]. Allow one outstanding command at a time. The controller grants more through Num_HCI_Command_Packets, but one is enough for this design [Est].

### 1.2 Init sequence after the patch is loaded

The order below follows BTstack's init state machine [BTstack: src/hci.h `HCI_INIT_*` states, src/hci.c] trimmed to what an acceptor-only sink needs. Opcodes are from [Core Vol 4 Part E 7.x].

| # | Command | Opcode | Parameters | Why |
|---|---|---|---|---|
| 1 | HCI_Reset | 0x0C03 | none | BTstack re-sends after 1 s if no reply, for slow controllers [PicoSDK: kitchen_sink btstack_config.h `HCI_RESET_RESEND_TIMEOUT_MS 1000`] |
| 2 | Read_Local_Version_Information | 0x1001 | none | Log HCI/LMP version and manufacturer. Optional |
| 3 | Vendor Write_BD_ADDR | 0xFC01 | 6 bytes, LE order | See 1.3. Must precede anything that uses the address |
| 4 | Read_BD_ADDR | 0x1009 | none | Confirm the address took |
| 5 | Read_Local_Supported_Features | 0x1003 | none | Check EDR 2M (bit 25), EDR 3M (bit 26), 3-slot EDR (bit 39), 5-slot EDR (bit 40), LE (bit 38), SSP (bit 51) [Core Vol 2 Part C 3.3] |
| 6 | Read_Buffer_Size | 0x1005 | none | ACL data length and packet count for host-to-controller flow control |
| 7 | Host_Buffer_Size | 0x0C33 | ACL len (2), SCO len (1), ACL num (2), SCO num (2) | See 1.5 |
| 8 | Set_Controller_To_Host_Flow_Control | 0x0C31 | 0x01 (ACL on) | See 1.5 |
| 9 | Set_Event_Mask | 0x0C01 | 8 bytes | BTstack sends 0x3FFFFFFF_FFFFFFFF when LE is supported, which includes bit 61 (LE Meta) [BTstack: src/hci.c `HCI_INIT_SET_EVENT_MASK`] |
| 10 | Write_Simple_Pairing_Mode | 0x0C56 | 0x01 | Enables SSP |
| 11 | Write_Secure_Connections_Host_Support | 0x0C7A | 0x00 at first, 0x01 once tested | Optional. Phones then use P-256 keys and AES-CCM, all in the controller [Est] |
| 12 | Write_Default_Link_Policy_Settings | 0x080F | 0x0005 | Role switch (bit 0) and sniff (bit 2) allowed. BTstack's A2DP sink demo sets exactly these [BTstack: example/a2dp_sink_demo.c] |
| 13 | Write_Class_Of_Device | 0x0C24 | 3 bytes | See section 10 |
| 14 | Write_Local_Name | 0x0C13 | 248 bytes, UTF-8, zero padded | Shown in phone lists. The controller answers remote name requests by itself [Core Vol 2 Part C] |
| 15 | Read_Inquiry_Response_Transmit_Power_Level | 0x0C58 | none | Value for the EIR TX power field |
| 16 | Write_Extended_Inquiry_Response | 0x0C52 | FEC_Required (1) = 0x01, 240 bytes of AD structures | See 1.4 |
| 17 | Write_Page_Scan_Activity | 0x0C1C | interval (2), window (2), slots of 0.625 ms | Default 0x0800/0x0012. A shorter interval speeds up phone connects at an airtime cost [Core] |
| 18 | Write_Page_Scan_Type | 0x0C47 | 0x01 (interlaced) | Faster page response [Core] |
| 19 | Write_Inquiry_Scan_Activity and Write_Inquiry_Scan_Type | 0x0C1E, 0x0C43 | as above | Discovery speed |
| 20 | Write_LE_Host_Support | 0x0C6D | 0x01, 0x00 | Sets the LE host-supported LMP bit on dual-mode controllers |
| 21 | LE_Set_Event_Mask | 0x2001 | 8 bytes, e.g. 0x7F | Connection complete, connection update, LTK request, remote parameter request, data length change |
| 22 | LE_Read_Buffer_Size | 0x2002 | none | A length of 0 means LE shares the BR/EDR buffer pool [Core Vol 4 Part E 7.8.2] |
| 23 | LE_Write_Suggested_Default_Data_Length | 0x2024 | 251, 2120 | Optional. Phones start the data length update anyway |
| 24 | Write_Scan_Enable | 0x0C1A | 0x00, 0x02 or 0x03 | Last. 0x03 = inquiry + page scan (discoverable), 0x02 = page scan only (bonded phones may connect), 0x00 = off |

Write_Inquiry_Mode (0x0C45) is not needed. It only changes the format of results when this device runs an inquiry, which an acceptor never does [Core Vol 4 Part E 7.3.50], [Est]. BTstack sends it because it also supports scanning [BTstack: src/hci.c].

Plan 5.1 maps cleanly onto step 24. Use 0x00 while Bluetooth is not the selected input, 0x03 for a pairing window and 0x02 otherwise [Est]. BLE advertising is controlled separately and stays on under every input (section 7).

### 1.3 Bluetooth address on the CYW43439

The Pico SDK sets the address explicitly because an unprogrammed OTP leaves every board at the same fixed address 43:43:A2:12:1F:AC. With OTP programmed the controller would use the Wi-Fi MAC plus one. The SDK takes the Wi-Fi MAC, adds one to the last byte, and sends it with vendor opcode 0xFC01 and the 6 address bytes reversed [PicoSDK: btstack_hci_transport_cyw43.c lines 80-87, btstack_chipset_cyw43.c]. Copy this behaviour. Two Pico W boards with the same address are indistinguishable to a phone.

### 1.4 EIR contents

Apple requires the local name and TX power level in EIR [Apple ADG 56.5]. A good EIR is shown below as AD structures (length, type, data) [Core Supplement Part A].

| AD | Bytes |
|---|---|
| Complete local name | `len 09 "DSPi-1A2B"` |
| TX power level | `02 0A <dBm>` |
| Complete list of 16-bit service UUIDs | `07 03 0B 11 0E 11 0C 11` (Audio Sink, AV Remote Control, AV Remote Control Target, little-endian) |

The rest of the 240 bytes is zero. The name should not contain ':' or ';' and may carry up to six distinguishing characters [Apple ADG 56.5].

### 1.5 Flow control and buffer sizes

**Host to controller.** Read_Buffer_Size returns ACL_Data_Packet_Length and Total_Num_ACL_Data_Packets [Core Vol 4 Part E 7.4.5]. The host keeps a credit count, decrements it per ACL packet sent and adds back the counts in Number_Of_Completed_Packets (event 0x13: num handles (1), then handle (2) and count (2) per handle). LE has its own pool if LE_Read_Buffer_Size returns a non-zero length. The Pico SDK caps the credits at 3 whatever the controller reports, "to avoid cyw43 shared bus overrun" [PicoSDK: kitchen_sink btstack_config.h `MAX_NR_CONTROLLER_ACL_BUFFERS 3`]. Copy the cap. A sink sends almost nothing on ACL, so 3 credits never limit it [Est].

**Controller to host.** This is the direction that matters. The host declares its buffers with Host_Buffer_Size, enables flow control, and after consuming each received ACL packet sends Host_Number_Of_Completed_Packets (0x0C35: num handles (1), handle (2), count (2)) [Core Vol 4 Part E 7.3.39, 7.3.40]. That command may be sent even when no command credits are free and normally produces no Command Complete [Core Vol 4 Part E 7.3.40]. The Pico SDK enables this with 3 packets of 1024 bytes, again to protect the shared bus [PicoSDK: kitchen_sink btstack_config.h `ENABLE_HCI_CONTROLLER_TO_HOST_FLOW_CONTROL`, `HCI_HOST_ACL_PACKET_LEN 1024`, `HCI_HOST_ACL_PACKET_NUM 3`]. The shared bus ring in each direction is 4 KB [PicoSDK: cybt_shared_bus_driver.h `BTSDIO_FWBUF_SIZE 0x1000`].

Forgetting to return credits stalls audio within three packets. Return them as soon as a packet's bytes have left the bus, not when the codec has consumed them [Est].

**Packet sizes to plan around.**

| Item | Size | Source |
|---|---|---|
| 2-DH5 baseband payload | 679 bytes | [Core Vol 2 Part B 6.7] |
| 3-DH5 baseband payload | 1021 bytes | [Core Vol 2 Part B 6.7] |
| DH5 (basic rate) payload | 339 bytes | [Core Vol 2 Part B 6.7] |
| Android caps the AVDTP media MTU when the peer lacks 3 Mbps EDR | `MAX_2MBPS_AVDTP_MTU` | [AOSP: a2dp_aac_encoder.cc] names it. Its value, 663, is [Mem] |
| Apple's recommended AAC streaming channel L2CAP MTU | 885 bytes | [Apple ADG 52.3] |
| BTstack's ACL payload on Pico W | 1691 + 4 bytes, sized for BNEP's 1691-byte minimum MTU, not for A2DP | [PicoSDK: kitchen_sink btstack_config.h], [BTstack: src/bluetooth.h `BNEP_MTU_MIN`] |
| HCI event, largest | 2 + 255 bytes | [Core Vol 4 Part E 5.4.4] |

The controller forwards ACL data as it arrives from the air, so one L2CAP PDU can arrive as several HCI fragments. A 1000-byte media packet sent over 2-DH5 arrives as two fragments. With the 1024-byte host buffer and 3-DH5 it arrives as one [Core Vol 4 Part E 5.4.2], [Est]. The host must reassemble L2CAP by the PB flag in either case.

The media channel MTU the sink advertises decides how big the phone's packets are. Advertise at least 1005 for the media channel so a 3-DH5 packet can be filled. LDAC at 990 kbps needs this (section 5.6) [Est].

### 1.6 Events to handle

| Code | Event | Action |
|---|---|---|
| 0x04 | Connection Request | Link type 0x01 (ACL): Accept_Connection_Request (0x0409) with role 0x01 (remain peripheral). SCO/eSCO: Reject_Synchronous_Connection_Request (0x042A) |
| 0x03 | Connection Complete | Record handle, address, encryption flag. Status non-zero: forget the attempt |
| 0x05 | Disconnection Complete | Tear down all L2CAP channels on that handle |
| 0x08 / 0x59 | Encryption Change (v1 / v2) | Unblock pending L2CAP connects on protected PSMs (2.4) |
| 0x0E / 0x0F | Command Complete / Status | Command credit, init sequencing |
| 0x10 | Hardware Error | Restart the radio [Est] |
| 0x12 | Role Change | Log only |
| 0x13 | Number Of Completed Packets | Host-to-controller credits |
| 0x14 | Mode Change | Log only. Sniff is entered and left by the phone |
| 0x16 | PIN Code Request | PIN_Code_Request_Negative_Reply (0x040E). Only pre-2.1 phones get here |
| 0x17 | Link Key Request | 2.2 |
| 0x18 | Link Key Notification | 2.2 |
| 0x1A | Data Buffer Overflow | Log. Indicates a credit bug |
| 0x30 | Encryption Key Refresh Complete | Ignore |
| 0x31 | IO Capability Request | 2.1 |
| 0x32 | IO Capability Response | Note the phone's bonding request |
| 0x33 | User Confirmation Request | 2.1 |
| 0x34 / 0x35 | User Passkey / Remote OOB Data Request | Negative reply (0x042E / 0x0433). Cannot happen with NoInputNoOutput |
| 0x36 | Simple Pairing Complete | Log status |
| 0x3E | LE Meta | Subevents 0x01/0x0A connection complete, 0x03 connection update complete, 0x05 LTK request (negative reply, 0x201B), 0x06 remote connection parameter request (reply 0x2020), 0x07 data length change (log) |

Everything else can be ignored. The Event Mask can also suppress them [Est].

Commands used after init are few. They are Accept_Connection_Request, Reject_Connection_Request (0x040A, reason 0x0D limited resources), Link_Key_Request_Reply (0x040B), Link_Key_Request_Negative_Reply (0x040C), IO_Capability_Request_Reply (0x042B), User_Confirmation_Request_Reply (0x042C), Authentication_Requested (0x0411), Set_Connection_Encryption (0x0413), Read_Encryption_Key_Size (0x1408), Disconnect (0x0406), Write_Scan_Enable, and the LE advertising commands in 7.1 [Core Vol 4 Part E 7.1-7.8].

---

## 2. Pairing (BR/EDR Secure Simple Pairing, Just Works, as responder)

### 2.1 Event flow

All cryptography for BR/EDR SSP runs in the controller. That covers ECDH (P-192, or P-256 with Secure Connections), the commitment and check values, link key derivation, E0 or AES-CCM encryption and the authentication challenge. The host only answers four questions and stores 23 bytes [Core Vol 2 Part F, Vol 3 Part C 5.2.2].

A first pairing, with the phone initiating, runs in this order [Core Vol 2 Part F 4.2], [BTstack: src/hci.c].

1. Connection Request, answered by Accept_Connection_Request.
2. Connection Complete.
3. Link Key Request. The host has no key, so it sends Link_Key_Request_Negative_Reply (address).
4. IO Capability Response. This is the phone's capabilities. Note its Authentication_Requirements.
5. IO Capability Request. Reply with IO_Capability_Request_Reply carrying address, IO capability 0x03 (NoInputNoOutput), OOB 0x00, and authentication requirement 0x04 (MITM not required, general bonding). BTstack's default is the same [BTstack: src/hci.c]. If the phone asked for dedicated bonding (0x02), 0x02 is also acceptable.
6. User Confirmation Request (address and a 6-digit value). Reply with User_Confirmation_Request_Reply (address). This is the "Just Works" accept.
7. Simple Pairing Complete.
8. Link Key Notification (address, 16-byte key, key type). Store it. Key type is 0x04 for unauthenticated P-192 or 0x07 for unauthenticated P-256 [Core Vol 4 Part E 7.7.24].
9. Encryption Change with enabled = 0x01 (E0) or 0x02 (AES-CCM).

Authentication Complete (0x06) goes only to the host that issued Authentication_Requested. As responder it will not arrive, so do not wait for it [Core Vol 4 Part E 7.7.6], [Mem].

The phone may show a confirmation dialog. With NoInputNoOutput on this side, iOS and Android show a simple "Pair?" consent, or nothing when the user started the pairing from Settings [Mem].

After step 9, send Read_Encryption_Key_Size and disconnect if the size is under 7 bytes. This is the KNOB mitigation. Android does the same on its side [Core Vol 4 Part E 7.5.7], [Mem]. A 16-byte minimum is stricter and still interoperable with current phones [Est].

### 2.2 Bonded reconnection

On reconnection the controller sends Link Key Request. If a key for that address is stored, reply with Link_Key_Request_Reply (address, key). The controller runs the challenge and encryption without further host involvement [Core Vol 2 Part F]. If the phone deleted its bond and starts a fresh pairing, the flow in 2.1 runs and the stored key is overwritten.

If the device lost its key but the phone kept one, the phone's challenge fails with "PIN or Key Missing" (0x06). Android then re-pairs by itself. iOS usually reports a failed connection and the user must "Forget This Device" first [Mem]. Losing bonds is therefore a user-visible failure on iPhones. Keep link keys across firmware updates and presets. Only an explicit "forget phones" action, or factory reset, should clear them [Est].

### 2.3 What to store per bonded device

| Field | Bytes | Why |
|---|---|---|
| BD_ADDR | 6 | Key lookup |
| Link key | 16 | Link_Key_Request_Reply |
| Key type | 1 | Lets the host tell an unauthenticated from an authenticated key |
| Use sequence number | 1-2 | LRU replacement and "last connected" for reconnect |
| Last AVRCP volume | 1 | Optional. Restores the INTERIM value (6.3) |

That is 26 bytes per device. Eight entries are about 210 bytes of flash and fit the existing metadata sector scheme [Est]. BTstack defaults to 16 link keys on Pico [PicoSDK: kitchen_sink btstack_config.h `NVM_NUM_LINK_KEYS 16`].

### 2.4 Security requirements before A2DP

Under Security Mode 4 (SSP), every service except SDP must run on an encrypted link (level 2 at least). SDP is level 0 [Core Vol 3 Part C 5.2.2]. Phones authenticate and encrypt before they open AVDTP or AVCTP channels, because they enforce the same rule as initiator [Mem], [AOSP: bta_av security mask, not re-read]. Just Works keys are unauthenticated, and phones accept them for A2DP [Mem].

The sink should still enforce encryption on PSM 0x0019 (AVDTP) and 0x0017 (AVCTP). If a Connection Request for those PSMs arrives on an unencrypted link, answer it with result 0x0001 (pending) and status 0x0001 (authentication pending). Then send Authentication_Requested and, after Link Key handling, Set_Connection_Encryption(1). On Encryption Change success, send the final Connection Response with result 0x0000 [Core Vol 3 Part A 4.3]. In practice phones never trigger this path, so it can be a simple refuse (result 0x0003, security block) in the first version [Est].

---

## 3. L2CAP

### 3.1 Formats

Basic L2CAP header is length (2) and channel ID (2), little-endian [Core Vol 3 Part A 3.1]. Signalling runs on CID 0x0001 (BR/EDR) and CID 0x0005 (LE). A signalling command is code (1), identifier (1), length (2), data [Core Vol 3 Part A 4]. Responses echo the identifier.

Fixed CIDs on LE are 0x0004 ATT, 0x0005 LE signalling and 0x0006 SMP [Core Vol 3 Part A 2.1]. Dynamic CIDs on BR/EDR start at 0x0040.

### 3.2 BR/EDR signalling as acceptor

| Code | Command | Data | Acceptor action |
|---|---|---|---|
| 0x01 | Command Reject | reason (2) + data | Send for unknown codes. Reason 0x0000 not understood, 0x0001 signalling MTU exceeded (data = our MTUsig (2)), 0x0002 invalid CID (data = local CID, remote CID) |
| 0x02 | Connection Request | PSM (2), source CID (2) | Allocate a channel. Reply with Connection Response |
| 0x03 | Connection Response | dest CID (2), source CID (2), result (2), status (2) | Result 0x0000 success, 0x0001 pending, 0x0002 PSM not supported, 0x0003 security block, 0x0004 no resources |
| 0x04 | Configuration Request | dest CID (2), flags (2, bit 0 = continuation), options | Parse, reply, and send our own request |
| 0x05 | Configuration Response | source CID (2), flags (2), result (2), options | Result 0x0000 success, 0x0001 unacceptable parameters, 0x0002 rejected, 0x0003 unknown options |
| 0x06 | Disconnection Request | dest CID (2), source CID (2) | Free the channel. Reply 0x07 with the same two CIDs |
| 0x08 | Echo Request | any | Reply 0x09 with no data (allowed) |
| 0x0A | Information Request | info type (2) | See below |

Codes and layouts are from [Core Vol 3 Part A 4.1-4.11].

Information Request types and replies follow [Core Vol 3 Part A 4.10, 4.11]. The reply carries info type (2), result (2), data.

- Type 0x0001, connectionless MTU. Reply result 0x0001 (not supported) is legal.
- Type 0x0002, extended features mask. Reply success with 4 bytes of 0x00000000 (basic mode only). Setting bit 7 (fixed channels) obliges answering type 3 with a mask, so leave it clear.
- Type 0x0003, fixed channels. Reply success with 8 bytes, 0x02 then zeros (signalling channel only), or reply not supported.

Android sends the extended features query on every new ACL link before its first channel [Mem]. Answer it promptly or Android delays the AVDTP connect.

### 3.3 Configuration

Each side configures the direction in which it receives. A channel is open when we have sent a success response to the phone's request and received a success response to ours. The two exchanges may happen in either order and may interleave [Core Vol 3 Part A 7.1].

Options are type (1), length (1), value. A type with bit 7 set is a hint and may be ignored [Core Vol 3 Part A 5].

| Type | Option | Length | Acceptor handling |
|---|---|---|---|
| 0x01 | MTU | 2 | Store as the most we may send to the phone. Ours goes in our own request |
| 0x02 | Flush timeout | 2 | Accept. Phones sometimes set it on the media channel [Mem] |
| 0x03 | QoS | 22 | Accept best effort. Ignore the values |
| 0x04 | Retransmission and flow control | 9 | Mode 0x00 (basic): accept. Any other mode: reply 0x0001 with a basic-mode option |
| 0x05 | FCS | 1 | Accept. Meaningless in basic mode |
| 0x06 | Extended flow spec | 16 | Reply 0x0001 or 0x0003. Only used with AMP |
| 0x07 | Extended window size | 2 | Same as 0x06 |
| other, bit 7 clear | unknown | n | Reply result 0x0003 listing the unknown options |

Without an MTU option the default MTU is 672. The minimum legal MTU is 48 on BR/EDR [Core Vol 3 Part A 5.1]. Send our own MTU on every channel so the phone never sends more than our buffer.

| Channel | Our MTU | Why |
|---|---|---|
| SDP (PSM 0x0001) | 128 | Requests are small. Responses are sized by the phone's MTU, and continuation handles the rest [Est] |
| AVDTP signalling (PSM 0x0019, first channel) | 128 | Set Configuration with every category is under 30 bytes [Est] |
| AVDTP media (PSM 0x0019, second channel) | 1005 to 1017 | Fills one 3-DH5 packet [Est] |
| AVCTP control (PSM 0x0017) | 128 | Volume PDUs are under 20 bytes. Larger unknown commands arrive fragmented at the AVCTP layer and are rejected [Est] |

### 3.4 What may be rejected safely

These rejections are safe [Core Vol 3 Part A], [Est].

- Any PSM except 0x0001, 0x0017 and 0x0019. Reply 0x0002 (PSM not supported). This includes 0x001B (AVCTP browsing), 0x0003 (RFCOMM, so no HFP or SPP) and 0x001F (ATT over BR/EDR, see 7.5).
- ERTM and streaming modes, by the option 0x04 counter-proposal.
- Connectionless data (CID 0x0002). Drop it.
- A second AVDTP signalling channel from the same phone while one is open. Reply 0x0004 (no resources).

### 3.5 LE signalling (CID 0x0005)

The phone is central. A central may send Connection Parameter Update Response (0x13) only to a peripheral's request, and LE credit-based connection requests (0x14, 0x17) if it wants a channel. Reply to 0x14 with result 0x0002 (LE_PSM not supported) and to anything else with Command Reject [Core Vol 3 Part A 4.22-4.26]. Parameter changes are better done by the controller procedure, which the phone runs (7.3).

### 3.6 SMP (CID 0x0006)

SMP can be refused. Answer a Pairing Request (code 0x01) or a Security Request with Pairing Failed (code 0x05) and reason 0x05 (Pairing Not Supported) [Core Vol 3 Part H 3.5.5]. Answer an LE Long Term Key Request event with LE_Long_Term_Key_Request_Negative_Reply (0x201B) [Core Vol 4 Part E 7.8.26].

LE pairing crypto is not in the controller. Unlike BR/EDR, the host computes c1/s1 (legacy) or f4/f5/f6 and the P-256 DH key (Secure Connections). The controller only offers AES-128 (LE_Encrypt, 0x2017), and optionally P-256 helpers (LE_Read_Local_P256_Public_Key, LE_Generate_DHKey) [Core Vol 3 Part H 2.2, Vol 4 Part E 7.8]. BTstack on Pico enables software AES and micro-ecc for this reason [PicoSDK: kitchen_sink btstack_config.h `ENABLE_SOFTWARE_AES128`, `ENABLE_MICRO_ECC_FOR_LE_SECURE_CONNECTIONS`]. The plan's 3 to 4 KB for BLE pairing holds only if the controller's P-256 commands work on this chip [Est].

### 3.7 Per-channel state

| Field | Bytes |
|---|---|
| Local CID, remote CID | 4 |
| PSM | 2 |
| Remote MTU | 2 |
| State (closed, wait-config, open, wait-disconnect) and config flags (our req sent, our rsp got, their rsp sent) | 1 |
| Signalling identifier for the pending request | 1 |
| Connection handle index | 1 |
| Reassembly progress for the media channel | 2 |

About 14 bytes per channel. Five channels (SDP, AVDTP signalling, AVDTP media, AVCTP, one spare for a collision) are 70 bytes [Est].

---

## 4. SDP

### 4.1 Is a constant response viable?

Constant record data is viable. A constant response is not. Phones search by different UUIDs and attribute lists, and an answer must contain only the records that match the search pattern [Core Vol 3 Part B 2.5, 4.7]. The smallest correct server keeps the records as constant bytes in flash and computes each answer from them. It needs no RAM state because continuation can be a byte offset [Est]. BTstack's server uses the same offset-style continuation [BTstack: src/classic/sdp_server.c, not quoted].

### 4.2 Records needed

| Handle | Record | Why |
|---|---|---|
| 0x00000000 | SDP server (class 0x1000) with ServiceDatabaseState (attribute 0x0201) | Apple requires both, and uses the state value to decide whether its SDP cache is stale [Apple ADG 56.11.2] |
| 0x00010001 | A2DP sink | Required [A2DP 5.3] |
| 0x00010002 | AVRCP Target, Category 2 | This is what makes phones send absolute volume (6.1) |
| 0x00010003 | AVRCP Controller | Android needs a CT record to set RCCT, which its AVRCP code still requires before absolute volume [AOSP: profile/avrcp/connection_handler.cc] |
| 0x00010004 | Device ID (class 0x1200) | Apple requires DID 1.3 or later [Apple ADG 56.11.1]. Android also reads it [Mem] |

Every record needs BrowseGroupList (0x0005) containing PublicBrowseRoot (0x1002). Clients that browse rather than search by profile UUID, iOS among them, see nothing without it [Core Vol 3 Part B 2.6], [Mem].

Change ServiceDatabaseState whenever any record changes, for example when a firmware update adds AAC. Otherwise an iPhone keeps its cached view until the user forgets the device [Apple ADG 56.11.2].

### 4.3 Data element encoding

A data element header byte is type (5 bits) << 3 | size index (3 bits) [Core Vol 3 Part B 3.2, 3.3].

| Header | Meaning |
|---|---|
| 0x08 | uint8 |
| 0x09 | uint16 |
| 0x0A | uint32 |
| 0x19 | UUID16 |
| 0x1A | UUID32 |
| 0x1C | UUID128 |
| 0x25 nn | text, 1-byte length |
| 0x28 | boolean |
| 0x35 nn | data element sequence, 1-byte length |
| 0x36 nnnn | sequence, 2-byte length |

### 4.4 Exact records

These byte strings were composed for this note from the attribute structure in [BTstack: src/classic/a2dp.c `a2dp_create_sdp_record`, src/classic/avrcp.c `avrcp_create_sdp_record`] and the encoding rules above. Versions are recommendations [Est].

A2DP sink, 66 bytes:

```
35 40
  09 00 00  0A 00 01 00 01                     ServiceRecordHandle
  09 00 01  35 03  19 11 0B                    ServiceClassIDList: AudioSink
  09 00 04  35 10                              ProtocolDescriptorList
              35 06  19 01 00  09 00 19        L2CAP, PSM 0x0019
              35 06  19 00 19  09 01 03        AVDTP, version 1.3
  09 00 05  35 03  19 10 02                    BrowseGroupList: PublicBrowseRoot
  09 00 09  35 08  35 06  19 11 0D  09 01 03   ProfileDescriptorList: A2DP 1.3
  09 03 11  09 00 02                           SupportedFeatures: speaker
```

AVDTP version 1.3 matters. Android uses Get All Capabilities and delay reporting only when the sink's SDP record says AVDTP 1.3 [Mem]. SupportedFeatures bits for a sink are headphone (0), speaker (1), recorder (2), amplifier (3) [A2DP 5.3]. Speaker or amplifier both fit DSPi.

AVRCP Target, 66 bytes:

```
35 40
  09 00 00  0A 00 01 00 02
  09 00 01  35 03  19 11 0C                    AV Remote Control Target
  09 00 04  35 10
              35 06  19 01 00  09 00 17        L2CAP, PSM 0x0017
              35 06  19 00 17  09 01 04        AVCTP 1.4
  09 00 05  35 03  19 10 02
  09 00 09  35 08  35 06  19 11 0E  09 01 06   Profile: AV Remote Control (0x110E), AVRCP 1.6
  09 03 11  09 00 02                           SupportedFeatures: Category 2 (monitor/amplifier)
```

The profile descriptor uses UUID 0x110E in both AVRCP records, not 0x110C [AVRCP 8], [BTstack: src/classic/avrcp.c]. Android looks the version up under 0x110E and requires at least 1.4 [AOSP: connection_handler.cc].

AVRCP Controller, 69 bytes:

```
35 43
  09 00 00  0A 00 01 00 03
  09 00 01  35 06  19 11 0E  19 11 0F          AV Remote Control, AV Remote Control Controller
  09 00 04  35 10  (same L2CAP 0x0017 / AVCTP 1.4 block)
  09 00 05  35 03  19 10 02
  09 00 09  35 08  35 06  19 11 0E  09 01 06
  09 03 11  09 00 01                           SupportedFeatures: Category 1
```

Device ID: class 0x1200, then SpecificationID (0x0200) = 0x0103, VendorID (0x0201), ProductID (0x0202), Version (0x0203), PrimaryRecord (0x0204) = `28 01`, VendorIDSource (0x0205) = 0x0001 (Bluetooth SIG) or 0x0002 (USB-IF) [DID 5]. See section 10 for the values.

SDP server: class 0x1000, ProtocolDescriptorList L2CAP PSM 0x0001 plus SDP UUID 0x0001, VersionNumberList (0x0200) = `35 03 09 01 00`, ServiceDatabaseState (0x0201) = uint32 [Core Vol 3 Part B 5.2].

Attribute IDs 0x0200 and up mean different things in different service classes. That is why the same IDs appear in the DID and SDP server records [Core Vol 3 Part B 5.1.17].

Records total about 330 bytes of flash [Est].

### 4.5 PDUs

Every PDU has PDU ID (1), transaction ID (2), parameter length (2) [Core Vol 3 Part B 4.2].

| ID | PDU | Request parameters | Response parameters |
|---|---|---|---|
| 0x01 | Error Response | n/a | error code (2): 0x0001 bad version, 0x0002 bad handle, 0x0003 bad syntax, 0x0004 bad PDU size, 0x0005 bad continuation, 0x0006 insufficient resources |
| 0x02 / 0x03 | Service Search | pattern (DES of up to 12 UUIDs), max record count (2), continuation | total count (2), current count (2), handles (4 each), continuation |
| 0x04 / 0x05 | Service Attribute | handle (4), max attribute byte count (2), attribute ID list (DES of uint16 IDs or uint32 ranges hi16-lo16), continuation | byte count (2), attribute list (DES), continuation |
| 0x06 / 0x07 | Service Search Attribute | pattern, max attribute byte count (2), attribute ID list, continuation | byte count (2), DES of per-record attribute DESs, continuation |

Continuation is a length byte (0 to 16) followed by that many bytes [Core Vol 3 Part B 4.3].

### 4.6 Matching rules and how phones query

A record matches when every UUID in the pattern appears somewhere in its attribute values, at any depth. UUID16, UUID32 and UUID128 compare equal after expansion with the Base UUID 00000000-0000-1000-8000-00805F9B34FB [Core Vol 3 Part B 2.5.1, 2.5.2]. Precompute a UUID set per record.

| Record | UUIDs present |
|---|---|
| SDP server | 0x1000, 0x0100, 0x0001, 0x1002 |
| A2DP sink | 0x110B, 0x0100, 0x0019, 0x1002, 0x110D |
| AVRCP TG | 0x110C, 0x0100, 0x0017, 0x1002, 0x110E |
| AVRCP CT | 0x110E, 0x110F, 0x0100, 0x0017, 0x1002 |
| DID | 0x1200, 0x1002 |

The AVDTP protocol UUID and the AVDTP PSM are both 0x0019, and AVCTP's are both 0x0017. They are different things that share a value. The PSM is a uint16, not a UUID, and does not take part in matching [Core Vol 3 Part B 2.5].

Typical queries are listed below.

- Android A2DP source: Service Search Attribute for 0x110B with ServiceClassIDList, ProtocolDescriptorList and ProfileDescriptorList. AVRCP: searches for 0x110E and 0x110C with SupportedFeatures. DID: 0x1200 [AOSP: connection_handler.cc for AVRCP], [Mem for the rest].
- iOS and macOS: Service Search Attribute on 0x0100 (L2CAP) or 0x1002 (PublicBrowseRoot) with range 0x0000-0xFFFF, which returns everything, then cache by ServiceDatabaseState [Mem].
- Windows and BlueZ: per-profile Service Search Attribute requests [Mem].

### 4.7 Smallest correct server

1. Parse the pattern. Mark the records whose UUID sets contain every pattern UUID.
2. Walk each matching record's constant bytes attribute by attribute. Emit only attributes inside the requested ID list. The emitted stream is a DES of per-record DESs, so the outer lengths must be computed first by a dry run [Est].
3. Treat that stream as a virtual byte array. Send bytes [offset, offset + n) where n = min(remaining, request's max attribute byte count, what fits the phone's MTU and our transmit budget).
4. If bytes remain, set the continuation to 2 bytes holding the next offset. On a follow-up request with continuation, validate the offset and resume. A bad offset gets error 0x0005.

The answer is generated from flash on every request, so the server holds no state between requests [Est]. Code size is about 1 KB [Est]. Filtering attributes is worth the small extra code. Returning unrequested attributes is non-conformant, and some clients parse strictly [Est].

---

## 5. AVDTP as acceptor and the A2DP codecs

### 5.1 Channels and states

The phone opens a first L2CAP channel on PSM 0x0019 for signalling. After a successful OPEN it opens a second channel on PSM 0x0019 for media. The acceptor tells them apart by order [AVDTP 5.4, 6.12]. Stream states are Idle, Configured, Open, Streaming, Closing and Aborting [AVDTP 9].

### 5.2 Signalling header

Single packet header, 2 bytes [AVDTP 8.4]:

| Byte | Bits | Field |
|---|---|---|
| 0 | 7-4 | Transaction label |
| 0 | 3-2 | Packet type: 00 single, 01 start, 10 continue, 11 end |
| 0 | 1-0 | Message type: 00 command, 01 general reject, 10 response accept, 11 response reject |
| 1 | 7-6 | RFA |
| 1 | 5-0 | Signal identifier |

A start packet inserts a number-of-signal-packets byte between the two. Responses echo the label and signal ID. Signal IDs are below [AVDTP 8.5-8.19].

| ID | Signal | Command params | Accept params | Reject params |
|---|---|---|---|---|
| 0x01 | DISCOVER | none | 2 bytes per SEP | error (1) |
| 0x02 | GET_CAPABILITIES | ACP SEID << 2 | capabilities (AVDTP 1.0 categories only) | error (1) |
| 0x03 | SET_CONFIGURATION | ACP SEID << 2, INT SEID << 2, configuration | none | category (1), error (1) |
| 0x04 | GET_CONFIGURATION | ACP SEID << 2 | current configuration | error (1) |
| 0x05 | RECONFIGURE | ACP SEID << 2, codec category only | none | category (1), error (1) |
| 0x06 | OPEN | ACP SEID << 2 | none | error (1) |
| 0x07 | START | list of ACP SEID << 2 | none | first failing SEID << 2, error (1) |
| 0x08 | CLOSE | ACP SEID << 2 | none | error (1) |
| 0x09 | SUSPEND | list of ACP SEID << 2 | none | first failing SEID << 2, error (1) |
| 0x0A | ABORT | ACP SEID << 2 | none | (no reject defined) |
| 0x0B | SECURITY_CONTROL | ACP SEID << 2, data | data | error (1) |
| 0x0C | GET_ALL_CAPABILITIES | ACP SEID << 2 | all capabilities, delay reporting included | error (1) |
| 0x0D | DELAYREPORT | ACP SEID << 2, delay (2, units of 0.1 ms) | none | error (1) |

Discover response, per SEP [AVDTP 8.6.2]:

| Byte | Bits | Field |
|---|---|---|
| 0 | 7-2 | SEID (1 to 62) |
| 0 | 1 | In use |
| 1 | 7-4 | Media type (0 = audio) |
| 1 | 3 | TSEP (0 = source, 1 = sink) |

A free audio sink SEP is therefore `(seid << 2), 0x08`.

Unknown signal IDs get a general reject, which is the 2-byte header with message type 01 [AVDTP 8.18]. Error codes [AVDTP 8.20.6], [A2DP 5.1.3] are listed below.

| Code | Name |
|---|---|
| 0x01 | BAD_HEADER_FORMAT |
| 0x11 | BAD_LENGTH |
| 0x12 | BAD_ACP_SEID |
| 0x13 | SEP_IN_USE |
| 0x14 | SEP_NOT_IN_USE |
| 0x17 | BAD_SERV_CATEGORY |
| 0x18 | BAD_PAYLOAD_FORMAT |
| 0x19 | NOT_SUPPORTED_COMMAND |
| 0x1A | INVALID_CAPABILITIES |
| 0x23 | BAD_MEDIA_TRANSPORT_FORMAT |
| 0x27 | BAD_CP_FORMAT |
| 0x29 | UNSUPPORTED_CONFIGURATION |
| 0x31 | BAD_STATE |
| 0xC1-0xC8 | A2DP codec errors (invalid codec type, unsupported codec type, invalid sampling frequency, and so on) |

### 5.3 Service capabilities

Each capability is category (1), LOSC (1), information [AVDTP 8.21].

| Category | Name | LOSC | Offer it? |
|---|---|---|---|
| 0x01 | Media Transport | 0 | Yes, mandatory |
| 0x02 | Reporting | 0 | No |
| 0x03 | Recovery | 3 | No |
| 0x04 | Content Protection | 2+ (type LSB, MSB. SCMS-T = 0x0002) | No. Phones then send no CP header byte [A2DP 3.2.1], [Mem] |
| 0x05 | Header Compression | 1 | No |
| 0x06 | Multiplexing | var | No |
| 0x07 | Media Codec | var | Yes, one per SEP |
| 0x08 | Delay Reporting | 0 | Yes, but only in GET_ALL_CAPABILITIES |

GET_CAPABILITIES must return only the AVDTP 1.0 categories. Delay Reporting goes only in GET_ALL_CAPABILITIES [AVDTP 8.8].

A Media Codec element is `07, LOSC, media type << 4 (audio = 0x00), codec type, codec info` [AVDTP 8.21.5]. Codec types are 0x00 SBC, 0x01 MPEG-1,2 audio, 0x02 MPEG-2,4 AAC, 0x03 MPEG-D USAC (A2DP 1.4), 0x04 ATRAC and 0xFF vendor specific [A2DP 4.2].

### 5.4 One SEP per codec

A SEP carries exactly one Media Codec capability, so each codec needs its own SEP [AVDTP 8.21.5], [A2DP 4.2]. BTstack's A2DP sink likewise registers one endpoint per codec [BTstack: src/classic/a2dp_sink.c]. Suggested SEIDs are 1 SBC, 2 AAC, 3 aptX, 4 aptX HD, 5 LDAC [Est]. After SET_CONFIGURATION succeeds on one SEP, mark every SEP in use. One decoder can run at a time, and phones skip in-use SEPs [Est], [Mem].

Discover response for all five is 2 + 10 bytes [Est].

### 5.5 Codec elements, capability form

Capability form sets every supported option bit. Configuration form, sent by the phone in SET_CONFIGURATION, has exactly one bit set per field [A2DP 4.3-4.7].

**SBC** [A2DP 4.3.2]. LOSC 6. Bytes are `07 06 00 00 b0 b1 b2 b3`.

| Byte | Bits |
|---|---|
| b0 | 7: 16 kHz, 6: 32 kHz, 5: 44.1 kHz, 4: 48 kHz, 3: mono, 2: dual channel, 1: stereo, 0: joint stereo |
| b1 | 7: 4 blocks, 6: 8, 5: 12, 4: 16, 3: 4 subbands, 2: 8 subbands, 1: SNR, 0: loudness |
| b2 | Minimum bitpool (2 to 250) |
| b3 | Maximum bitpool |

A sink must support 44.1 and 48 kHz, all four channel modes, all block lengths, both subband counts and both allocation methods [A2DP 4.3.2]. So the capability is `07 06 00 00 3F FF 02 35`. Apple uses bitpool 2 to 53 and asks accessories to support 53 [Apple ADG 52.2 table 52-1]. A max bitpool above 53 lets some Android builds send higher-rate SBC [Mem]. It costs nothing in decoder state and only raises bitrate [Est].

Example configuration from a phone: `07 06 00 00 21 15 02 35` is 44.1 kHz joint stereo, 16 blocks, 8 subbands, loudness, bitpool up to 53.

**AAC** [A2DP 4.5.2]. LOSC 8. Bytes are `07 08 00 02 o0 o1 o2 o3 o4 o5`.

| Byte | Bits |
|---|---|
| o0 | Object type. 7: MPEG-2 AAC LC, 6: MPEG-4 AAC LC, 5: MPEG-4 LTP, 4: MPEG-4 scalable. A2DP 1.4 adds 3: HE-AAC, 2: HE-AACv2, 1: HE-AAC-ELDv2, 0: DRC |
| o1 | Sampling. 7: 8 kHz, 6: 11.025, 5: 12, 4: 16, 3: 22.05, 2: 24, 1: 32, 0: 44.1 |
| o2 | 7: 48 kHz, 6: 64, 5: 88.2, 4: 96. Channels 3: one, 2: two (A2DP 1.4 also uses bits 1-0 for 6 and 8 channels) |
| o3 | 7: VBR. Bits 6-0: bitrate bits 22-16 |
| o4, o5 | Bitrate bits 15-0, in bits per second |

Recommended capability is `07 08 00 02 80 01 8C 84 E2 00`. That is MPEG-2 AAC LC, 44.1 and 48 kHz, one and two channels, VBR, 320,000 bit/s maximum [Est]. iOS sends MPEG-2 AAC LC, stereo, VBR, nominal 264,630 bit/s [Apple ADG 52.3 table 52-2]. A VBR sink must handle down to 96 kbps and bitrate changes without gaps [Apple ADG 52.3]. Offering MPEG-4 LC as well is harmless, since the decoder is the same LC decoder, but no phone needs it [Est].

**aptX** [AOSP: a2dp_vendor_aptx.cc]. LOSC 9. Bytes are `07 09 00 FF 4F 00 00 00 01 00 32`.

- Vendor ID 0x0000004F (APT Licensing) and codec ID 0x0001, both little-endian. The values are [Mem]. The AOSP file names them `A2DP_APTX_VENDOR_ID` and `A2DP_APTX_CODEC_ID_BLUETOOTH` but defines them in a header not read.
- The last byte's high nibble holds the sample rate (0x20 = 44.1 kHz, 0x10 = 48 kHz) and its low nibble the channel mode (0x02 = stereo, 0x01 = mono) [AOSP: a2dp_vendor_aptx.cc for the nibble split], [Mem for the values].

**aptX HD** [AOSP: a2dp_vendor_aptx_hd.cc]. LOSC 13. Bytes are `07 0D 00 FF D7 00 00 00 24 00 32 00 00 00 00`.

- Vendor ID 0x000000D7 (Qualcomm) and codec ID 0x0024 [Mem].
- Same rate and channel byte as aptX, then four reserved bytes, which AOSP calls "acl_sprint_reserved" and ANDs between both sides during negotiation [AOSP: a2dp_vendor_aptx_hd.cc]. Send zeros.

**LDAC** [AOSP: stack/include/a2dp_vendor_ldac_constants.h]. LOSC 10. Bytes are `07 0A 00 FF 2D 01 00 00 AA 00 30 07`.

- Vendor ID 0x0000012D (Sony), codec ID 0x00AA.
- Sample rate byte, mask 0x3F: 0x20 = 44.1 kHz, 0x10 = 48, 0x08 = 88.2, 0x04 = 96, 0x02 = 176.4, 0x01 = 192.
- Channel mode byte, mask 0x07: 0x04 = mono, 0x02 = dual, 0x01 = stereo.

Apple's new AAC-ELD codec, from iOS 27, is a vendor codec with company ID 0x004C and a 14-byte element. iOS selects it only if the sink also offers delay reporting, and otherwise falls back to AAC-LC or SBC [Apple ADG 52.4]. It is out of scope but should be noted for later.

### 5.6 How phones choose among endpoints

| Source | Behaviour | Source tag |
|---|---|---|
| Android (AOSP) | Discovers all SEPs, queries each, then picks by codec priority. Default order is LDAC, aptX HD, aptX, AAC, SBC. Users can override in developer options or per device. Vendors (Samsung, Xiaomi and others) reorder or add their own codecs | [Mem] |
| Android LDAC | Default mode is adaptive (ABR), stepping 990, 660, 492, 396, 330 kbps with link quality. 330, 660 and 990 are the fixed modes | [AOSP: a2dp_vendor_ldac_constants.h, a2dp_vendor_ldac_encoder.cc] |
| Android AAC | Bitrate is capped to fit the peer MTU, and to `MAX_2MBPS_AVDTP_MTU` if the peer lacks 3 Mbps EDR | [AOSP: a2dp_aac_encoder.cc] |
| iOS, iPadOS | AAC-LC if offered, else SBC. Ignores aptX and LDAC. AAC-ELD from iOS 27 | [Apple ADG 52.3, 52.4] |
| macOS | AAC if offered, else SBC. aptX support has varied by macOS version and Mac model | [Mem], uncertain |
| Windows 11 | SBC and AAC in the inbox stack. aptX only with some OEM driver packs | [Mem] |
| Windows 10 | SBC only | [Mem] |
| Linux (PipeWire with BlueZ) | SBC, SBC-XQ, AAC, aptX, aptX HD, LDAC and others, chosen by PipeWire's endpoint priority | [Mem] |

LDAC at 990 kbps needs large packets. One LDAC frame of 128 samples at 48 kHz is about 330 bytes at 990 kbps, so three frames plus headers come to about 1003 bytes. That fills a 3-DH5 packet but not a 2-DH5 packet [Est from the frame size in AOSP: a2dp_vendor_ldac_encoder.cc]. The sink should advertise a media MTU of at least 1005 and the link must run 3 Mbps EDR. If the controller or the radio environment forces 2-DH5, expect Android's ABR to stay at 660 kbps or below [Est].

### 5.7 Acceptor behaviour per signal

| Signal | State needed | Action |
|---|---|---|
| DISCOVER | any | List the SEPs with in-use flags |
| GET_CAPABILITIES / GET_ALL_CAPABILITIES | any | Media Transport, Media Codec, and Delay Reporting for the "all" variant |
| SET_CONFIGURATION | SEP idle | Validate one bit per field and that a Media Transport category is present. Store the codec bytes and the phone's INT SEID. Accept. Then send a DELAYREPORT (5.8) |
| GET_CONFIGURATION | configured | Return the stored configuration |
| RECONFIGURE | Open, not streaming | Media Codec category only. Same SEP only. Re-init the decoder |
| OPEN | Configured | Accept, then expect the media L2CAP channel |
| START | Open | Accept, enable the media path and servo |
| SUSPEND | Streaming | Accept. Back to Open, ring drains |
| CLOSE | Open or Streaming | Accept. The phone then closes the media channel. Return to Idle and clear in-use |
| ABORT | any | Accept always. Expect channel closures. Return to Idle |
| SECURITY_CONTROL | n/a | Reject 0x19 or BAD_STATE. No CP is offered |
| DELAYREPORT received | n/a | Reject 0x19. Only a source accepts these |

Implement RECONFIGURE rather than rejecting it. Android uses it when the user changes codec settings on the same codec, and a reject sends Android down a close-and-reopen path that is less well tested [Mem]. It costs very little code [Est].

### 5.8 Delay reporting

The sink is the initiator for this one command. Send `label<<4 | 00, 0x0D, phone_SEID << 2, delay_hi, delay_lo` after accepting SET_CONFIGURATION, in the Configured state, and again whenever the latency changes [AVDTP 8.19]. The delay is in units of 0.1 ms. Report no more than 1000 ms and update no more than once per second [Apple ADG 56.10]. iOS requires delay reporting before it will choose AAC-ELD [Apple ADG 52.4]. Android uses it for video lip sync [Mem].

The value is the jitter ring fill target plus pipeline and output latency [Est].

### 5.9 Media packets

The media channel carries RTP [AVDTP 7.2], [RFC 3550 5.1].

| Bytes | Field |
|---|---|
| 0 | V = 2 (bits 7-6), P (5), X (4), CC (3-0). Usually 0x80 |
| 1 | M (7), payload type (6-0). Dynamic, often 0x60 |
| 2-3 | Sequence number, big-endian |
| 4-7 | Timestamp, big-endian, in samples for SBC and AAC |
| 8-11 | SSRC |
| 12+ | CSRC list, 4 × CC bytes. Then a header extension if X = 1 |

Skip 4 × CC bytes, skip the extension if X is set, and drop trailing padding if P is set (last byte gives the count) [RFC 3550]. Phones do not set these in practice, but the cost of honouring them is a few instructions [Est].

Per-codec payload after RTP is shown below.

| Codec | After RTP | Source tag |
|---|---|---|
| SBC | 1 byte: F (7, fragmented), S (6, start), L (5, last), RFA (4), number of frames (3-0). Then whole SBC frames, each starting with sync 0x9C | [A2DP 4.3.4] |
| AAC | LATM AudioMuxElement with muxConfigPresent = 1, one per RTP packet. Contains StreamMuxConfig in band, then PayloadLengthInfo (bytes of 255 summed until a byte below 255), then the raw AAC frame. Not byte aligned after StreamMuxConfig | [A2DP 4.5.4], [Apple ADG 52.3], [AOSP: a2dp_aac_encoder.cc `TT_MP4_LATM_MCP1`, header period 1] |
| aptX | No RTP header at all on Android. Raw aptX codewords, 4 bytes per 4 stereo samples | [AOSP: a2dp_vendor_aptx.cc, `UsesRtpHeader` returns false] |
| aptX HD | RTP header, no payload header. Then raw aptX HD codewords, 6 bytes per 4 stereo samples | [AOSP: a2dp_vendor_aptx_hd.cc, returns true]. Codeword size [Mem] |
| LDAC | 1 byte with the same F/S/L/count layout as SBC (masks 0x80, 0x40, 0x20, 0x0F). Then LDAC frames, each starting with sync 0xAA | [AOSP: a2dp_vendor_ldac_constants.h `A2DP_LDAC_MPL_HDR_LEN 1`]. Sync byte [Mem] |

AOSP sets `AACENC_AUDIOMUXVER` to 2 [AOSP: a2dp_aac_encoder.cc]. The LATM parser must therefore handle audioMuxVersion 1 as well as 0, including LatmGetValue-coded lengths [Est]. This is a common source of "AAC works on iPhone, fails on Android" bugs in hobby sinks [Mem].

aptX classic without RTP means the media parser must be codec-aware from SET_CONFIGURATION. It cannot detect the format from the packet. Linux PipeWire follows the same convention [Mem]. Whether macOS and Windows aptX sources also omit RTP has not been verified and should be checked with a trace [Est].

Stream the payload straight into the jitter ring as fragments arrive. Commit the write pointer only when the whole L2CAP PDU has arrived, so a dropped or truncated packet can be discarded by rewinding [Est].

---

## 6. AVRCP absolute volume

### 6.1 Roles

For absolute volume the roles are reversed from play/pause. The phone is the Controller and sends SetAbsoluteVolume to the sink, which is the Target with Category 2 (monitor/amplifier). The sink reports local changes through the EVENT_VOLUME_CHANGED notification the phone registers for [AVRCP 6.13], [BTstack: example/a2dp_sink_demo.c, which registers a TG record with Category 2 "to receive Category 2 commands"].

Android enables absolute volume (BTA_AV_FEAT_ADV_CTRL) when the peer's TG record has version 1.4 or later and the CAT2 bit, or its CT record has version 1.4 or later and CAT2 [AOSP: profile/avrcp/connection_handler.cc]. It also needs RCCT, which comes from the presence of a CT record. A TODO in the code says this should not be needed but is under the current API. Absolute volume is disabled by the property `persist.bluetooth.disableabsvol` or by an interop table entry matching the device address [AOSP: connection_handler.cc]. When ADV_CTRL is set, Android registers for volume changes as soon as AVRCP opens [AOSP: connection_handler.cc].

Apple says every Apple device acting as Controller supports volume handling, and accessories supporting AVRCP should support absolute volume [Apple ADG 56.11.5.5].

### 6.2 Which side opens the channel

The phone normally opens AVCTP (PSM 0x0017) after or alongside A2DP. Android connects as initiator after its SDP query, and also listens as acceptor [AOSP: connection_handler.cc]. An acceptor-only sink therefore works. If the phone never opens AVCTP within a few seconds of A2DP, the sink could open it itself. That is a small addition once an L2CAP initiator exists for reconnection (8.3) [Est].

### 6.3 Framing

AVCTP header, 3 bytes for a single packet [AVCTP 6.1.1]:

| Byte | Bits | Field |
|---|---|---|
| 0 | 7-4 | Transaction label |
| 0 | 3-2 | Packet type (00 single, 01 start, 10 continue, 11 end) |
| 0 | 1 | C/R (0 command, 1 response) |
| 0 | 0 | IPID (1 = invalid profile ID) |
| 1-2 | | PID 0x110E, big-endian |

For an unknown PID, echo the header with IPID = 1 and no body [AVCTP 6.1.1].

AV/C frame [AVRCP 6.3, AV/C Panel Subunit spec]:

| Byte | Field |
|---|---|
| 0 | ctype (command) or response code, low 4 bits. Commands: 0x0 CONTROL, 0x1 STATUS, 0x3 NOTIFY. Responses: 0x8 NOT_IMPLEMENTED, 0x9 ACCEPTED, 0xA REJECTED, 0xC STABLE, 0xD CHANGED, 0xF INTERIM |
| 1 | Subunit type << 3 \| ID. Panel = 0x48 |
| 2 | Opcode: 0x00 VENDOR DEPENDENT, 0x30 UNIT INFO, 0x31 SUBUNIT INFO, 0x7C PASS THROUGH |

Vendor dependent body [AVRCP 6.3.1]: company ID 00 19 58 (Bluetooth SIG), PDU ID (1), packet type (1, low 2 bits, 00 single), parameter length (2, big-endian), parameters.

### 6.4 Minimal command set

| Phone sends | Bytes after the AVCTP header | Sink replies |
|---|---|---|
| GetCapabilities, company IDs | `01 48 00 00 19 58 10 00 00 01 02` | `0C 48 00 00 19 58 10 00 00 05 02 01 00 19 58` |
| GetCapabilities, events | `01 48 00 00 19 58 10 00 00 01 03` | `0C 48 00 00 19 58 10 00 00 03 03 01 0D` |
| RegisterNotification, volume | `03 48 00 00 19 58 31 00 00 05 0D 00 00 00 00` | INTERIM `0F 48 00 00 19 58 31 00 00 02 0D vv` |
| SetAbsoluteVolume | `00 48 00 00 19 58 50 00 00 01 vv` | ACCEPTED `09 48 00 00 19 58 50 00 00 01 vv` with the volume actually set |
| UNIT INFO | `01 FF 30 FF FF FF FF FF` | STABLE `0C FF 30 07 48 ff ff ff`, unit type panel, then a company ID |
| SUBUNIT INFO | `01 FF 31 07 FF FF FF FF` | STABLE `0C FF 31 07 48 FF FF FF` |
| PASS THROUGH volume up/down (op 0x41/0x42) | `00 48 7C 41 00` | ACCEPTED, echoing the frame. Optionally step the volume |

PDU and event values are from [AVRCP 6.4.1 (0x10), 6.7.2 (0x31), 6.13.2 (0x50), 28 (event 0x0D)]. Volume is 0 to 0x7F with bit 7 reserved [AVRCP 6.13.1].

When DSPi's volume changes locally (Console, IR remote, control surface), send CHANGED `0D 48 00 00 19 58 31 00 00 02 0D vv` using the transaction label of the phone's RegisterNotification command. The registration is then consumed and the phone re-registers [AVRCP 6.7.2]. Hold only one pending registration [Est].

Any other vendor-dependent PDU gets REJECTED with status 0x00 (invalid command), or 0x01 (invalid parameter) for an unsupported event in RegisterNotification. Any other opcode gets NOT_IMPLEMENTED, echoing the frame [AVRCP 6.15]. Fragmented commands (AVCTP start/continue/end) can be discarded until the end packet and then rejected [Est].

### 6.5 What breaks if other commands are ignored

| Omission | Effect |
|---|---|
| No reply at all to an unknown command | Phones time out per command. Android drops AVRCP or disables absolute volume after timeouts [Mem]. Always reply |
| No INTERIM to the volume registration | Android falls back to attenuating locally [Mem] |
| No CT record | Android does not enable absolute volume [AOSP: connection_handler.cc] |
| No play/pause sending | Nothing breaks. Users control playback on the phone |
| No metadata or play-status support | Nothing on the phone. The device just cannot show track info |

### 6.6 Mapping to DSPi volume

Android maps its media volume steps linearly onto 0 to 127, and iOS has 16 steps [Mem]. A linear 0 to 127 to dB mapping feels wrong at the bottom of the range. Map through a curve, for example a straight line in dB from about -60 dB at 1 to 0 dB at 127, with 0 as mute. Route it through `update_user_volume()` as the plan says [Est].

---

## 7. BLE control

### 7.1 Advertising

| Command | Opcode | Parameters |
|---|---|---|
| LE_Set_Random_Address | 0x2005 | 6 bytes. Optional, see 7.5 |
| LE_Set_Advertising_Parameters | 0x2006 | interval min (2), interval max (2) in 0.625 ms units, type 0x00 (ADV_IND), own address type (0 public, 1 random), peer address type and address (unused), channel map 0x07, filter policy 0x00 |
| LE_Set_Advertising_Data | 0x2008 | length (1), 31 bytes |
| LE_Set_Scan_Response_Data | 0x2009 | length (1), 31 bytes |
| LE_Set_Advertising_Enable | 0x200A | 0x01 |

Opcodes are from [Core Vol 4 Part E 7.8.4-7.8.9]. Legacy advertising stops automatically when a connection forms. Re-enable it after Disconnection Complete [Core Vol 6 Part B 4.4.2].

Advertising data is flags `02 01 06` (LE general discoverable, BR/EDR not supported on this address) and the 128-bit service UUID `11 07 <16 bytes LE>`, 21 bytes in all. Put the name in the scan response [Est]. Apple asks for 20 ms advertising for the first 30 s, then one of a list of longer intervals such as 152.5 ms or 211.25 ms [Apple ADG 57.5]. During A2DP streaming, use the longer interval so advertising takes less airtime from audio [Est].

### 7.2 Smallest GATT database

| Handle | Attribute type | Value | Permissions |
|---|---|---|---|
| 0x0001 | 0x2800 Primary Service | 0x1800 (GAP) | read |
| 0x0002 | 0x2803 Characteristic | 02, 0x0003, 0x2A00 | read |
| 0x0003 | 0x2A00 Device Name | "DSPi-1A2B" | read |
| 0x0004 | 0x2803 | 02, 0x0005, 0x2A01 | read |
| 0x0005 | 0x2A01 Appearance | 0x0000 | read |
| 0x0006 | 0x2800 | 0x1801 (GATT) | read |
| 0x0007 | 0x2803 | 20, 0x0008, 0x2A05 | read |
| 0x0008 | 0x2A05 Service Changed | 0x0001, 0xFFFF | none (indicate only) |
| 0x0009 | 0x2902 CCCD | 2 bytes | read, write |
| 0x000A | 0x2800 | custom 128-bit UUID | read |
| 0x000B | 0x2803 | 0C, 0x000C, command UUID | read |
| 0x000C | command value | written by the phone | write, write without response |
| 0x000D | 0x2803 | 10, 0x000E, reply UUID | read |
| 0x000E | reply value | notified | none |
| 0x000F | 0x2902 CCCD | 2 bytes | read, write |

The GAP service with Device Name and Appearance is mandatory [Core Vol 3 Part C 12]. A characteristic declaration value is properties (1), value handle (2, LE), UUID (2 or 16) [Core Vol 3 Part G 3.3.1]. Property bits are 0x02 read, 0x04 write without response, 0x08 write, 0x10 notify, 0x20 indicate.

Service Changed is optional, and Apple says to include it only if the database can change [Apple ADG 57.12.2]. Without it, a client may cache the database forever [Core Vol 3 Part G 2.5.2]. Include it from the first release. A later firmware could then add a characteristic without stale caches on phones [Est]. Apple also asks for the Device Information Service [Apple ADG 57.12.3]. It is about 60 bytes of flash and can come later [Est].

Keep handles fixed across releases even with Service Changed present. Unbonded clients do not keep CCCD state between connections, so a changed layout reaches them only if they re-discover [Core Vol 3 Part G 7.1], [Est].

### 7.3 ATT PDUs to implement

| Opcode | PDU | Notes |
|---|---|---|
| 0x01 | Error Response | request opcode (1), handle (2), code (1). Codes: 0x01 invalid handle, 0x02 read not permitted, 0x03 write not permitted, 0x04 invalid PDU, 0x05 insufficient authentication, 0x06 request not supported, 0x07 invalid offset, 0x0A attribute not found, 0x0B attribute not long, 0x0D invalid length, 0x0F insufficient encryption, 0x10 unsupported group type |
| 0x02 / 0x03 | Exchange MTU | client RX MTU (2) / server RX MTU (2). Effective MTU is the smaller |
| 0x04 / 0x05 | Find Information | start, end / format (1 = 16-bit, 2 = 128-bit), then handle and UUID pairs, one format per reply |
| 0x06 / 0x07 | Find By Type Value | start, end, type, value / found handle, group end. iOS uses this to find a service by UUID [Mem] |
| 0x08 / 0x09 | Read By Type | start, end, UUID / length (1), then handle and value pairs. Used for 0x2803 (characteristic discovery) and 0x2802 (includes, answer "not found") |
| 0x0A / 0x0B | Read | handle / value, truncated to MTU - 1 |
| 0x0C / 0x0D | Read Blob | handle, offset / value part |
| 0x10 / 0x11 | Read By Group Type | start, end, 0x2800 / length, then handle, end handle, value. 0x2801 gets "unsupported group type" or "not found". Do not mix 16-bit and 128-bit UUIDs in one reply |
| 0x12 / 0x13 | Write Request | handle, value / empty |
| 0x52 | Write Command | handle, value, no reply |
| 0x1B | Handle Value Notification | handle, value |
| 0x1D / 0x1E | Indication / Confirmation | wait for the confirmation before the next indication |

All other requests get Error Response 0x06. Commands (opcode bit 6 set) that are not understood are dropped silently [Core Vol 3 Part F 3.4]. Prepare Write and Execute Write (0x16, 0x18) are only needed for writes longer than MTU - 3. Console avoids them by chunking [Est].

ATT is one request at a time per direction [Core Vol 3 Part F 3.3.2], so one receive buffer is enough. Android requests MTU 517, iOS up to 527 [Mem]. Answer with a server RX MTU of 247, which fits one LE data channel PDU of 251 bytes after data length extension, and size the ATT receive buffer to match [Est]. Apple asks the server to choose an MTU equal to or greater than the device's request [Apple ADG 57.11]. Answering 247 still works, because the effective MTU is the minimum, but it does not follow that recommendation to the letter [Est].

### 7.4 Connections, data length, throughput, coexistence

The phone is the central and picks the connection parameters. A peripheral may ask for others through the controller procedure. Apple's rules are interval min at least 15 ms and a multiple of 15 ms, peripheral latency up to 30, supervision timeout 6 to 18 s, and interval max at least 15 ms above min [Apple ADG 57.6]. The default chosen by iOS is about 30 ms [Mem]. A peripheral that never asks gets whatever the phone picks, which is fine for control traffic [Est].

Data length extension is negotiated by the controllers. iOS and Android start it themselves, and the host only sees an LE Data Length Change event [Apple ADG 57.7], [Core Vol 6 Part B 5.1.9]. Whether the CYW43439 supports data length extension and the LE 2M PHY should be checked from LE_Read_Local_Supported_Features at runtime. The datasheet title claims Bluetooth 5.2 compliance but the search done for this note did not confirm these features [Infineon CYW43439 datasheet 002-30348, title only].

Throughput for control is modest and adequate. At a 30 ms interval with one or two 247-byte packets per event, it is roughly 8 to 16 KB/s each way [Est]. During A2DP streaming the controller interleaves LE connection events with the ACL link. Audio keeps priority, so expect fewer packets per event [Est]. The plan's open question 4 (coexistence) is real for BLE plus Wi-Fi on the same antenna. BLE plus A2DP inside the Bluetooth core is ordinary for this class of controller [Est]. Measure both in phase 3.

### 7.5 Unencrypted GATT on each OS

No OS forces pairing for a GATT server that does not ask for it. iOS, macOS and Android pair only when the server answers an ATT request with Insufficient Authentication (0x05) or Insufficient Encryption (0x0F) [Apple ADG 57.9, 57.10], [Mem for Android]. Apple asks that service and characteristic discovery never need pairing [Apple ADG 57.9]. So an open GATT server works on all three, and on Windows [Mem].

Two dual-mode pitfalls need design care [Mem], [Est].

1. **Android transport choice.** `connectGatt` with the default transport (AUTO) can choose BR/EDR for a dual-mode device it already knows over BR/EDR. Android then opens L2CAP PSM 0x001F (ATT over BR/EDR) instead of an LE link. The sink rejects that PSM (3.4), so the connection fails. Console's Android build should call `connectGatt` with `TRANSPORT_LE`.
2. **One identity or two.** If BLE advertises from the public BR/EDR address, phones merge the two into one device record. The OS may then try to reuse classic bonding state or derive LE keys. Advertising from a random static address, generated once and stored in flash, keeps the control link separate from the audio bond. The flags byte can then truthfully say "BR/EDR not supported". This is the recommended default.

---

## 8. Known quirks a minimal sink must tolerate

### 8.1 All sources

| Quirk | Handling |
|---|---|
| Phone requests role switch to become central | Accept with role 0x01 at connection, keep role switch enabled in link policy. Apple requires accepting role switches and tolerating their rejection, and asks accessories not to demand central [Apple ADG 56.4] |
| Sniff mode when idle | Allow sniff in link policy. Do not renegotiate. Apple requires accepting sniff, including a 15 ms interval and subrating [Apple ADG 56.3]. The phone exits sniff before streaming [Mem] |
| AVRCP opened before, during or after A2DP | Per-channel state machines. No global "connecting" state [Est] |
| SDP and AVDTP channels opened at the same time | Same as above |
| Config Request arrives before our Connection Response is processed by the phone, or both config requests cross | Handle either order (3.3) |
| START sent immediately after OPEN, before the media channel is fully configured | Accept START. Begin taking media once the channel opens [Mem] |
| Link loss or media channel closed without CLOSE | Treat as CLOSE plus ABORT. Return to Idle [Est] |
| ABORT at any time | Always accept [AVDTP 8.16] |
| Encryption key refresh during streaming | Ignore event 0x30 |
| A second phone connects | Reject the ACL with 0x0D, or accept and drop the old one. Pick one policy [Est] |

### 8.2 By source OS

| OS | Quirk | Source tag |
|---|---|---|
| iOS | Requires DID and SDP ServiceDatabaseState. Caches SDP until the state changes | [Apple ADG 56.11.1, 56.11.2] |
| iOS | Losing a bond on the device side needs the user to forget the device on the phone | [Mem] |
| iOS | AAC is VBR with bitrate changes mid-stream, down to 96 kbps | [Apple ADG 52.3] |
| iOS | Suspends the stream a few seconds after pause and starts it again on play. Keep the decoder ready in Open state | [Mem] |
| iOS | AAC-ELD selection needs delay reporting and the vendor element (from iOS 27) | [Apple ADG 52.4] |
| macOS | Similar to iOS. May use 48 kHz where iOS uses 44.1 kHz | [Mem], uncertain |
| macOS | A device whose CoD says headset gets offered for calls. Use a hi-fi or loudspeaker minor class (section 10) | [Mem] |
| Android | Sends L2CAP Information Requests on every new link | [Mem] |
| Android | Uses GET_ALL_CAPABILITIES and delay reporting only if SDP says AVDTP 1.3 | [Mem] |
| Android | Codec changes use SUSPEND then RECONFIGURE on the same SEP, or CLOSE and SET_CONFIGURATION on another SEP | [Mem] |
| Android | LDAC ABR changes bitrate mid-stream. Frame count per packet varies | [AOSP: a2dp_vendor_ldac_encoder.cc] |
| Android | aptX classic arrives without RTP | [AOSP: a2dp_vendor_aptx.cc] |
| Android | AAC LATM uses audioMuxVersion 1 framing | [AOSP: a2dp_aac_encoder.cc] |
| Android | Absolute volume can be disabled per address by an interop table. Check whether any Raspberry Pi OUI is listed in `interop_database` | [AOSP: connection_handler.cc]. The OUI check is [Est] |
| Android | `connectGatt` transport AUTO can pick BR/EDR | 7.5 |
| Android vendors | Samsung, Xiaomi and others reorder codec priority or add their own codecs | [Mem] |
| Windows | Streams silence continuously while the device is the default output, and rarely suspends | [Mem] |
| Windows | Has had absolute-volume bugs. A registry switch disables it | [Mem] |
| Linux | BlueZ may try the AVRCP browsing PSM 0x001B. Reject it | [Mem] |

### 8.3 Reconnection

An acceptor-only device never reconnects by itself. Phones do not page known sinks on their own except at their own Bluetooth power-on. After DSPi reboots, or when the user selects the Bluetooth input, nothing happens until the user taps the device in the phone's settings [Mem]. Headphones solve this by paging the last phone.

The fix is small. Send Create_Connection (0x0405) to the most recently used bonded address. On Connection Complete, authenticate and encrypt, then open an L2CAP channel to PSM 0x0019. Android waits briefly for the remote to start AVDTP discovery and then starts it itself as the source [Mem]. iOS behaves similarly [Mem].

Collisions are possible. The phone may page at the same moment, giving Connection Complete with status 0x0B (connection already exists) for one attempt. Both sides may open AVDTP signalling at once. Keep the phone's incoming channel and close ours [AVDTP 6.11], [Est].

---

## 9. State, RAM, code size and implementation order

### 9.1 Per-layer estimate, one phone, acceptor-first

All figures are [Est].

| Layer | Code | RAM | Permanent or arena |
|---|---|---|---|
| HCI core, init, event dispatch, credits | 2.0 KB | 300 B (260 B event buffer, 40 B state) | Permanent |
| Pairing and link key store | 0.6 KB | 30 B, plus 26 B × 8 in flash | Permanent |
| L2CAP BR/EDR signalling, LE fixed channels, reassembly | 1.5 KB | 70 B channels, 128 B shared small-PDU buffer | Permanent |
| SDP server with filtering and continuation | 1.0 KB, plus 330 B records | 0 B, uses the small-PDU buffer | Permanent code, no state |
| AVDTP signalling, SEPs, reconfigure, delay report | 2.0 KB, plus 70 B capability tables | 50 B | Arena |
| RTP and codec payload framing | 0.5 KB | 20 B | Arena |
| AVCTP and AVRCP volume | 1.0 KB | 16 B | Arena |
| Reconnect initiator | 0.4 KB | 10 B | Permanent |
| LE advertising, ATT/GATT server, SMP refusal | 1.8 KB, plus 150 B database | 40 B, plus an ATT receive buffer of MTU + 4 | Permanent |
| **Total** | **about 11 KB** | **about 0.7 KB permanent, 0.1 KB arena, plus the ATT buffer** | |

The plan's flash figures (7 KB core, 3 KB BLE, 3 KB AVRCP, 13 KB in all) match this total. The split differs: the core is closer to 9 KB and AVRCP closer to 1 KB.

The plan's 2 KB permanent budget is tight but plausible. Bluetooth needs about 0.7 KB of it plus the ATT buffer. The ATT buffer can be the shared 512-byte control buffer only if Wi-Fi control, BLE control and USB never deliver into it at the same time. That needs an ownership rule, like the input arena's [Est].

The media path needs no full-packet buffer if the bus driver can read the HCI and L2CAP headers first and then stream the payload into the ring. `research_bus.md` should confirm that partial reads from the CYW43 shared bus ring are cheap [Est].

### 9.2 Module breakdown

| Module | Owns |
|---|---|
| `bt_hci.c` | Init sequence, command queue and credits, event dispatch, ACL credit accounting, Host_Number_Of_Completed_Packets |
| `bt_sec.c` | SSP replies, link key flash store, encryption gating, key size check |
| `bt_l2cap.c` | Channel table, BR/EDR signalling, LE fixed-channel dispatch, PSM registry, reassembly cursor |
| `bt_sdp.c` | Constant records, UUID match, attribute filter, continuation |
| `bt_avdtp.c` | SEP table, signalling state machine, delay report, media channel binding |
| `bt_a2dp_media.c` | RTP parse, per-codec payload header, write into the jitter ring |
| `bt_avrcp.c` | AVCTP framing, the volume PDUs, notification state, volume mapping |
| `bt_le.c` | Advertising, LE connection state, SMP refusal, LE signalling replies |
| `bt_gatt.c` | Constant database, ATT PDUs, CCCD, notification send, vendor dispatcher transport glue |
| `bt_snoop.c` | btsnoop-format HCI log over USB or UART, debug builds only |

### 9.3 Implementation order and what each step proves

| Step | Work | Test |
|---|---|---|
| 0 | `bt_snoop.c` first. Every later step is debugged by opening the log in Wireshark | Wireshark parses the log |
| 1 | HCI reset, address, buffer sizes, event mask | Command Complete for each, sane address and buffer counts in the log |
| 2 | Name, CoD, EIR, scan enable | The device appears in iOS and Android Bluetooth lists with the right name and icon |
| 3 | Accept ACL, SSP Just Works, link key store | Phone pairs. The pairing persists across a DSPi reboot. Profiles fail, which is expected |
| 4 | L2CAP signalling and SDP | `sdptool browse` or `bluetoothctl` on Linux lists the five records. Android snoop log shows the SDP query answered |
| 5 | AVDTP with the SBC SEP, media channel, RTP parse | Phone shows "connected for media audio". Packet and byte counters move during playback. PipeWire on Linux is the most controllable source for this step |
| 6 | SBC decode into the input pipeline | Audio out. Servo holds the ring fill |
| 7 | AVRCP absolute volume | Phone slider moves DSPi volume. Console volume moves the phone slider |
| 8 | Delay report, reconnect initiator | YouTube lip sync on Android. The phone reconnects when Bluetooth input is selected |
| 9 | BLE advertising and GATT | nRF Connect or LightBlue lists the service. A write reaches the vendor dispatcher and the reply arrives as a notification |
| 10 | BLE during A2DP | Control round trips while streaming LDAC or SBC |
| 11 | aptX, aptX HD, LDAC, AAC SEPs, one codec at a time | Android developer options force each codec. iPhone selects AAC |

---

## 10. Qualification and identifiers

### 10.1 Class of Device

Class of Device is major service classes (bits 23-13), major device class (bits 12-8) and minor device class (bits 7-2) [Bluetooth Assigned Numbers, Baseband].

| Value | Meaning |
|---|---|
| 0x240428 | Audio (bit 21) + Rendering (bit 18) service, Audio/Video major class, Hi-Fi Audio Device minor class. Recommended for DSPi [Est] |
| 0x240414 | Same, Loudspeaker minor class. Also suitable |
| 0x200404 | BTstack demo value. Wearable headset minor class [BTstack: example/a2dp_sink_demo.c]. Avoid it, since hosts may then offer the device for calls [Mem] |

### 10.2 Company identifiers

A company ID is needed in a few places.

| Place | What to use |
|---|---|
| DID VendorID | The product owner's Bluetooth SIG company ID with VendorIDSource 0x0001, or a USB-IF vendor ID with source 0x0002. Apple requires the end-product maker's own ID and forbids Apple's [Apple ADG 56.11.1]. DSPi's USB descriptors use VID 0x2E8B [`firmware/DSPi/usb_descriptors.h`]. It can be used with source 0x0002 only if the product owner holds it |
| AVRCP vendor-dependent PDUs | Always 00 19 58 (Bluetooth SIG) [AVRCP 6.3.1] |
| AVRCP UNIT INFO | Any 24-bit value. 0xFFFFFF is common [Mem] |
| BLE manufacturer data | Not needed. Use a 128-bit service UUID instead |
| aptX, aptX HD, LDAC elements | Fixed by the codec owner (section 5.5). Advertising them uses Qualcomm's and Sony's identifiers, which is the licensing exposure the plan already lists |

Never use BlueKitchen's ID from the BTstack demo, Apple's 0x004C (outside the AAC-ELD element) or 0xFFFF in a shipped product. 0xFFFF is reserved for internal testing [Bluetooth Assigned Numbers], [Est].

### 10.3 What a from-scratch stack means for SIG listing

Every product sold with Bluetooth must complete the SIG Qualification Process and be listed under a Declaration ID, which carries a fee [Bluetooth SIG Qualification Program, general knowledge, Mem]. Check the current fee schedule rather than relying on a number here.

The usual shortcut is to reference already-qualified designs. Infineon's CYW43439 controller design can probably be referenced for the controller and radio layers [Mem]. A from-scratch host cannot reference anything for the host layers. Every implemented layer and profile becomes a new design that needs test evidence. That means L2CAP, SDP, GAP, AVDTP, GAVDP, A2DP, AVCTP, AVRCP, ATT, GATT, and SMP if pairing is added. The evidence normally comes from the SIG's Profile Tuning Suite (PTS) and the matching test cases [Mem]. This is engineering time far larger than the fee.

Two consequences follow [Est].

- Implement only the mandatory features of each profile role claimed, and claim as few optional features as possible. Every claimed feature adds test cases.
- The aptX, aptX HD and LDAC elements raise questions in qualification only in the sense that their use needs the owners' licences, which is a separate matter from SIG listing.

Radio regulatory approval (FCC, CE) is separate from SIG qualification and comes from the Pico W or Pico 2 W module approvals [Mem].

---

## 11. Where the plan is wrong or optimistic

| Plan text | Finding |
|---|---|
| 6.1 "An SDP server that returns one constant record" | Five records are needed: SDP server, A2DP sink, AVRCP Target, AVRCP Controller, Device ID (4.2). They are still constant flash data, but the server must match UUIDs, filter attributes and support continuation (4.7). About 1 KB code and 330 B flash |
| 6.1 "The host answers two events" for pairing | The host answers four on first pairing (Link Key Request, IO Capability Request, User Confirmation Request, Link Key Notification) and one on reconnection, plus Connection Request and Encryption Change. All BR/EDR crypto is indeed in the controller (2.1) |
| 1 and 8 "the radio does ... Bluetooth pairing cryptography" | True for BR/EDR only. LE pairing crypto runs in the host. That matters if BLE pairing is added later (3.6) |
| 6.1 "AVDTP as the accepting side only" | The sink must initiate DELAYREPORT (5.8). Acceptor-only also means no automatic reconnection after a DSPi reboot or an input switch, because sinks are expected to page the phone (8.3). A small initiator (Create_Connection plus one L2CAP connect) should be in phase 2 |
| 5.1 "discoverable and accepts a phone's audio connection only while Bluetooth is selected" | Workable, but it makes the reconnect gap above visible on every input switch. Selecting Bluetooth should page the last phone |
| 6.3 "The device therefore has to accept 990 kbps" | Correct, and it also needs 3 Mbps EDR packets and a media MTU of at least about 1005. With 2-DH5 only, Android's LDAC stays at 660 kbps or below (5.6) |
| 6.3 "the radio holds roughly another 24 ms in its own flow-control buffers" | Consistent with 3 host buffers of 1024 bytes at 990 kbps (1.5). The controller's own internal buffering beyond that is unknown |
| 6.4 "iPhones offer only SBC and AAC" | From iOS 27 iPhones also offer Apple's AAC-ELD vendor codec, which needs delay reporting. Optional. iOS falls back to AAC-LC (5.5) |
| 6.1 "All codecs are advertised at 44.1 and 48 kHz only" | Fine, but the SBC sink must decode all four channel modes, including mono and dual channel, and all block and subband options (5.5). The AAC sink must accept mono |
| 6.2 AAC row | iOS AAC is VBR and may rise above the nominal 264 kbps on peaks. Size the ring for the advertised maximum bitrate, not the nominal one (5.5) |
| 8 "BLE works from Console on macOS, iOS and Android alike" | True, but Console's Android build must force `TRANSPORT_LE`, and the device should advertise from a random static address (7.5) |
| 9 "Bluetooth core 7 KB, AVRCP 3 KB" | The total is about right. The core is nearer 9 KB and AVRCP nearer 1 KB (9.1) |
| 10 "Bluetooth qualification" | Understated. A from-scratch host means PTS testing of every host layer and profile, not just a listing (10.3) |

## 12. Biggest interoperability risks

1. **AAC LATM on Android.** AOSP's audioMuxVersion 1 framing differs from what a decoder tested only on iPhones expects (5.9).
2. **Reconnection UX.** Acceptor-only sinks feel broken after every reboot (8.3).
3. **Absolute volume gating.** Android needs both AVRCP records with the right versions and bits, a prompt INTERIM, and an address outside its interop table (6.1, 6.5).
4. **SDP caching on iOS.** A forgotten ServiceDatabaseState bump hides new codecs until users forget the device (4.2).
5. **Bond loss.** Any path that erases link keys strands iPhone users (2.2).
6. **Controller features not yet verified.** 3 Mbps EDR, LE data length extension and the LE P-256 commands on the CYW43439 should be read from the feature masks in step 1 before committing to LDAC 990 kbps or BLE pairing (1.2, 7.4).
7. **Untested vendor framing.** aptX framing from macOS and Windows sources has not been verified (5.9).
