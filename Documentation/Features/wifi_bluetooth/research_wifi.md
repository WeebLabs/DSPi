# Wi-Fi Above the Bus Layer: Research Note

*Discovery research for `Documentation/Features/wifi_bluetooth_plan.md`, section 4. Written 2026-12-03. Nothing here is implemented or bench-tested.*

This note covers everything above a working "send ioctl or iovar, receive event, send or receive Ethernet frame" layer. It does not cover the gSPI bus, firmware boot, SDPCM framing or the BDC header.

## 0. How to read this note

Every fact carries a source tag.

| Tag | Meaning |
|---|---|
| SDK | Pico SDK 2.2.0 `lib/cyw43-driver/src` (`cyw43_ll.c`, `cyw43_ll.h`, `cyw43_ctrl.c`, `cyw43.h`). Path used: `/Users/weeblabs/.pico-sdk/sdk/2.2.0/lib/cyw43-driver/src`. |
| EMB | Embassy `cyw43` crate, `control.rs`, `consts.rs`, `events.rs`, fetched from the `main` branch on 2026-12-03. |
| LNX | Linux `brcmfmac` (`core.c`, `fwil_types.h`), the same Broadcom firmware family. |
| BLOB | Strings found in the 43439 firmware image `w43439A0_7_95_49_00_combined.h` (version 7.95.49), converted to binary and scanned. |
| RFC n | The named RFC, from memory of the text unless stated. |
| WEB | A public write-up found by search. Quality varies. |
| EST | My estimate. Needs measurement. |
| BEL | Believed from general Broadcom or industry knowledge. Not confirmed in a source I read. Needs a bench check. |

Two housekeeping facts.

- `firmware/pico-sdk/lib/cyw43-driver` is an empty directory in this checkout, so the SDK tag above came from the user-level SDK install. The two should match in behaviour.
- The cyw43-driver source licence allows personal, non-commercial use only. This note describes the sequences in prose. Do not paste driver code into DSPi. The firmware blob has its own permissive binary licence (Embassy ships the licence text beside it, EMB repo `cyw43-firmware/`). The plan's section 10 should state both.

## 1. Station join

### 1.1 Encoding conventions (SDK, EMB)

- An ioctl is a numeric command with a payload. An iovar is `WLC_SET_VAR` (263) or `WLC_GET_VAR` (262) whose payload is the variable name, a NUL, then the value. All integers are little-endian. (SDK `cyw43_ll.c`)
- Variables whose names start with `bsscfg:` take a leading u32 bsscfg index. Index 0 is the station, index 1 the soft AP. The command itself is still sent on interface 0. (SDK)
- Plain iovars such as `mfp`, `sae_password` and `2g_mrate` apply to the interface the command is sent on. For the AP the SDK sends them on interface 1. (SDK)
- `cyw43_ll.h` lists ioctl numbers shifted left by one with the low bit as the set flag. Divide by two to get the real number. The values below are the real ones. SDK and EMB agree on every number below.

### 1.2 Numeric constants (SDK `cyw43_ll.c` and `cyw43_ll.h`, EMB `consts.rs`)

| Name | Value |
|---|---|
| WLC_UP / WLC_DOWN | 2 / 3 |
| WLC_SET_INFRA | 20 |
| WLC_SET_AUTH | 22 |
| WLC_GET_BSSID | 23 |
| WLC_GET_SSID / WLC_SET_SSID | 25 / 26 |
| WLC_GET_CHANNEL / WLC_SET_CHANNEL | 29 / 30 |
| WLC_DISASSOC | 52 |
| WLC_SET_ANTDIV | 64 |
| WLC_SET_DTIMPRD | 78 |
| WLC_GET_PM / WLC_SET_PM | 85 / 86 |
| WLC_SET_GMODE | 110 |
| WLC_SET_AP | 118 (EMB only) |
| WLC_GET_RSSI | 127 |
| WLC_SET_WSEC | 134 |
| WLC_SET_BAND | 142 |
| WLC_GET_ASSOCLIST | 159 |
| WLC_SET_WPA_AUTH | 165 |
| WLC_GET_VAR / WLC_SET_VAR | 262 / 263 |
| WLC_SET_WSEC_PMK | 268 |

Value codes.

| Item | Values |
|---|---|
| wsec (WLC_SET_WSEC, `bsscfg:wsec`) | 0 none, 2 TKIP, 4 AES, 6 both |
| WLC_SET_AUTH | 0 open system, 3 SAE |
| `mfp` | 0 none, 1 capable, 2 required |
| WLC_SET_WPA_AUTH | 0 disabled, 0x0004 WPA-PSK, 0x0080 WPA2-PSK, 0x40000 WPA3-SAE |
| WLC_SET_PM | 0 off, 1 PM1, 2 PM2 |

All from SDK and EMB.

Payload layouts (SDK, EMB).

| Object | Layout |
|---|---|
| SSID (WLC_SET_SSID) | u32 length, 32 bytes SSID padded with zeros. 36 bytes. |
| `wsec_pmk` (WLC_SET_WSEC_PMK) | u16 key length, u16 flags, 64 bytes key. 68 bytes. Flags bit 0 set means "this is a passphrase, hash it". Flags 0 means a 32-byte pre-hashed PMK. |
| `sae_password` | u16 length, 128 bytes password. 130 bytes. |
| `country` | 4 bytes abbreviation (two letters, zero padded), i32 revision (-1 for "any"), 4 bytes country code. 12 bytes. |
| `bsscfg:sup_wpa`, `bsscfg:sup_wpa2_eapver`, `bsscfg:sup_wpa_tmo`, `bsscfg:wsec`, `bsscfg:wpa_auth`, `bss` | u32 bsscfg index, then u32 value. |
| `bsscfg:ssid` | u32 bsscfg index, then the SSID object. |
| `bsscfg:event_msgs` | u32 interface, then the event bit mask. SDK sends 19 mask bytes, EMB sends 24. |

### 1.3 One-time radio setup that touches Wi-Fi (the "country and mode" step)

The bus agent owns firmware and CLM upload. After that, both SDK and EMB do this, in this order.

1. Set `country`. Wait 50 ms (SDK says it takes about 32 ms) or 100 ms (EMB). Later ioctls fail without the wait. (SDK, EMB)
2. `WLC_SET_ANTDIV` = 0 (use the chip antenna). (SDK, EMB)
3. `bus:txglom` = 0. Turns off TX packet gluing. (SDK, EMB)
4. `apsta` = 1. Enables simultaneous AP and station. (SDK, EMB)
5. `ampdu_ba_wsize` = 8, `ampdu_mpdu` = 4. SDK also sets `ampdu_rx_factor` = 0. EMB notes that the `apsta` re-write and `ampdu_rx_factor` crash the firmware in its tests, so it omits them. Treat `ampdu_rx_factor` as optional and skip it. (SDK, EMB)
6. SDK waits until at least 150 ms have passed since power-up before the next step. (SDK)
7. Set `bsscfg:event_msgs` (see 1.5).
8. 50 ms wait, `WLC_UP`, 50 ms wait. (SDK)
9. `WLC_SET_GMODE` = 1 (auto), `WLC_SET_BAND` = 0 (any). SDK does these inside its power-save call. (SDK, EMB)
10. Read the MAC with the `cur_etheraddr` iovar (6 bytes). (SDK, EMB)

The total of the mandatory waits is roughly 400 to 500 ms. The plan did not mention this. The driver must be a non-blocking state machine so the audio producer keeps running (section 8 of this note, plan problem 9).

### 1.4 Country

- The `country` iovar takes the two-letter ISO code. `XX` with revision 0 is "worldwide". (SDK `cyw43_country.h`)
- The country decides which channels are legal and the transmit power limits. `XX` is the safe default. It allows channels 1 to 11 in practice. (BEL)
- Channels 12 and 13 need a country that permits them. A setup AP should use channel 1, 6 or 11 so it is legal everywhere. (EST)
- The firmware image uses a "minimal CLM" build and the Pico W ships a 984-byte CLM blob (BLOB tag `clm_min`, `noclminc`; blob length from the SDK header and EMB repo file size). I could not see which country codes the ROM regulatory table supports. The SDK header lists dozens of countries. Console should offer a country list and the device should report whether the `country` SET succeeded. A bench check is needed. (open risk)
- Country can be stored in the same flash record as the credentials. (EST) Superseded 2026-12-17: DSPi sends one fixed code from the firmware and stores none (current_architecture.md "Wi-Fi country").

### 1.5 Event mask

The firmware sends many asynchronous events. SDK enables almost all of them and clears a few noisy ones. EMB does the same. Each event costs an SPI read of the full packet, so a tight mask saves bus time.

Events DSPi needs (numbers from SDK `cyw43_ll.h` and EMB `events.rs`, they agree).

| Event | Number | Use |
|---|---|---|
| SET_SSID | 0 | Join finished or failed |
| AUTH | 3 | 802.11 authentication result |
| DEAUTH_IND | 6 | Deauthenticated by the AP |
| ASSOC_IND | 8 | AP mode: station associated |
| REASSOC_IND | 10 | AP mode: station reassociated |
| DISASSOC | 11 | Local disassociate completed |
| DISASSOC_IND | 12 | Disassociated by the other end |
| LINK | 16 | Link up or down (flags bit 0) |
| PRUNE | 23 | AP rejected by the join logic (reason 8 is an RSN mismatch) |
| PSK_SUP | 46 | Supplicant state machine, the key handshake |
| ICV_ERROR | 49 | Decrypt failure, the SDK rejoins on it |
| ESCAN_RESULT | 69 | Only while scanning |

Proposed mask, 8 low bytes in order from event 0: `49 1D 81 00 00 40 02 00`. Add `20` at byte 8 only while scanning. Pad to 24 bytes with zeros. (EST, computed from the numbers above)

The SDK's own commented-out minimal mask is smaller than this (it leaves out ASSOC_IND, REASSOC_IND, DISASSOC and PRUNE). Keep PRUNE if you want the WPA-fallback behaviour in 1.8.

Event message layout, after the Broadcom event header the bus agent already parses. All fields big-endian. (SDK `cyw43_async_event_t`, EMB)

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | version |
| 2 | 2 | flags (LINK: bit 0 set means up) |
| 4 | 4 | event type |
| 8 | 4 | status |
| 12 | 4 | reason |
| 16 | 4 | auth type |
| 20 | 4 | data length |
| 24 | 6 | address (the client MAC for AP events) |
| 30 | 16 | interface name |
| 46 | 1 | interface index (0 station, 1 AP) |
| 47 | 1 | bsscfg index |

### 1.6 The join sequence, ordered

Open, WPA2-PSK, WPA3-SAE and mixed share one skeleton. The differences are in steps 2, 5, 6, 8, 9, 10 and 11. The order below is the SDK order (SDK `cyw43_ll_wifi_join`) cross-checked against EMB `join`. EMB differs in two places that are noted.

1. `ampdu_ba_wsize` = 8.
2. `WLC_SET_WSEC` = wsec byte (0 open, 4 AES, 6 TKIP and AES).
3. `bsscfg:sup_wpa` {0, 1} for secured networks, {0, 0} for open. This switches on the chip's internal supplicant.
4. `bsscfg:sup_wpa2_eapver` {0, -1}. Follow whatever EAPOL version the AP uses.
5. `bsscfg:sup_wpa_tmo` {0, 5000} ms. This is the EAPOL key timeout. EMB uses 2500. (SDK 5000)
6. 2 to 3 ms pause (SDK and EMB both insist on it, "firmware must be ready to receive the PMK"). Then `WLC_SET_WSEC_PMK` with flags 1 and the passphrase. Needed for WPA2 and for the WPA2 half of mixed. Not sent for SAE-only.
7. SAE only or mixed: 2 to 3 ms pause, then the `sae_password` iovar.
8. `WLC_SET_INFRA` = 1.
9. `WLC_SET_AUTH` = 0, or 3 when SAE is in play (SAE-only and mixed).
10. `mfp`. SDK: 1 (capable) for WPA2 and for any SAE mode, 0 for open. EMB: 2 (required) for WPA3-only. Use 2 for WPA3-only so a downgrade is refused, 1 for mixed and WPA2.
11. `WLC_SET_WPA_AUTH`. Open 0. WPA2 0x80. SAE-only 0x40000. Mixed also 0x40000, with both the PMK and the SAE password installed. (SDK and EMB agree on mixed using the SAE flag alone. The chip then picks SAE or PSK from what the AP offers. BEL for that last sentence.)
12. `WLC_SET_SSID` with the SSID object. This starts the join. The firmware scans, authenticates, associates and runs the handshake by itself.

Notes.

- SDK has an alternative, the extended `join` iovar, which adds a BSSID and a channel hint. Only needed to pin a specific AP. Not needed for DSPi.
- No scan is needed first. The chip scans for the SSID itself. Hidden SSIDs are probed by name. (BEL)
- A second join needs `WLC_DISASSOC` (52) first, then the sequence again. EMB calls leave before a new join. (EMB)
- A listing of nearby networks for Console would use the `escan` iovar and event 69. Each result is about 150 bytes parsed in a stream. The plan has no UI need for it, so it is optional. (SDK shows the request layout)
- Passphrase length. WPA2 needs 8 to 63 ASCII characters. SDK accepts 64 because 64 hex characters mean a raw PSK. If Console accepts 64 hex characters it must convert them to 32 raw bytes and send flags 0. EMB exposes a "prehashed" option. (SDK, EMB)

### 1.7 Does the host need crypto?

No. Confirmed three ways.

- The firmware feature string contains `idsup` (internal supplicant), `idauth` (internal authenticator), `mfp` (management frame protection) and `sae`. (BLOB)
- The passphrase to PMK step (PBKDF2) runs in the chip when `wsec_pmk` flags bit 0 is set. (SDK and EMB send the raw passphrase)
- SAE (WPA3) runs in the chip, driven by `sae_password`. (SDK, EMB)

The host sees only decrypted Ethernet frames. The only secret the host handles is the stored passphrase. Expect the PBKDF2 and the SAE exchange to add a few hundred milliseconds to a join. (EST)

### 1.8 Result events and how to decide

The SDK keeps a small state set. It needs all of these to call a secured join complete: a good AUTH, LINK up, PSK_SUP keyed, and a SET_SSID that did not fail. For an open network PSK_SUP is not needed. (SDK `cyw43_cb_process_async_event`)

| Outcome | Events | Source |
|---|---|---|
| Success, secured | AUTH status 0, LINK flags bit 0 with status 0 on interface 0, PSK_SUP status 6 (keyed). EMB treats PSK_SUP status 6 alone as success. | SDK, EMB |
| Success, open | SET_SSID status 0 (EMB). SDK waits for AUTH and LINK as well. | SDK, EMB |
| Network not found | SET_SSID status 3 (no networks), reason 0 | SDK, EMB |
| Other join failure | SET_SSID with any other non-zero status | SDK, EMB |
| Authentication failure | AUTH status not 0 and not 6, or PSK_SUP in a failure state | SDK, EMB |
| Wrong passphrase (WPA2) | See below | SDK, BEL |
| Disconnected later | LINK with flags bit 0 clear, DEAUTH_IND, DISASSOC_IND | SDK |

Status 6 on AUTH means "unsolicited" and is ignored. Status 6 on PSK_SUP is the keyed state. (SDK)

PSK_SUP states from SDK `cyw43_ll.h`: 0 disconnected, 1 connecting, 3 authenticating, 4 authenticated and waiting for M1, 5 key exchange, 6 keyed, 7 timeout, 8 waiting for M3, 9 preparing M4, 10 waiting for G1. Reason 15 means "4-way handshake timeout".

Wrong passphrase on WPA2 is not reported cleanly. The AP drops the handshake after the supplicant's M2 fails its MIC check. The chip then reports PSK_SUP in state 4, 8 or 10 with reason 15, or a DEAUTH_IND with reason 2. The SDK reads state 4, 8 or 10 with reason 15 as "edge of the cell, retry", and a DEAUTH_IND with reason 2 as "probably the wrong password", on which it issues `WLC_DISASSOC` to stop endless retries. (SDK) A weak signal produces the same events, so the two cannot be told apart from one attempt.

Recommended rule. Count consecutive handshake timeouts and reason-2 deauths. After 3 in a row report "authentication failed, passphrase likely wrong" to Console and stop retrying. A SET_SSID retry in between is allowed. (EST)

SAE with a wrong password is expected to fail at AUTH with a non-zero status. (BEL)

PRUNE with status 0 and reason 8 (RSN mismatch) means the join logic rejected an AP because its security does not match. The SDK retries once with the WPA auth value 0x0004. That helps with WPA/WPA2 mixed APs. (SDK) Skip it unless a bench test shows a need.

### 1.9 Reconnect

- After a handshake timeout or an ICV error the SDK re-issues only `WLC_SET_SSID` with the last SSID. All wsec, supplicant, PMK and auth settings persist in the chip. (SDK `cyw43_ll_wifi_rejoin`)
- After a link loss (LINK down, DEAUTH_IND, DISASSOC_IND) the same single `WLC_SET_SSID` works. Wait about 1 s between attempts and back off to about 30 s. (EST)
- Changing network or credentials needs `WLC_DISASSOC`, then the full sequence from step 1. (EMB)
- The firmware has its own roaming and beacon-loss logic. The SDK clears the ROAM event but leaves roaming on. A short drop that the chip heals by itself may show only as LINK down then up. (BEL)
- After the LINK up event the host must run DHCP again. Keep the old lease only as a hint.

### 1.10 Link status for Console

- RSSI: `WLC_GET_RSSI` (127), 4 bytes, signed. (SDK, EMB)
- BSSID: `WLC_GET_BSSID` (23), 6 bytes. (SDK)
- Channel: `WLC_GET_CHANNEL` (29). (EMB)

## 2. Access point mode

### 2.1 Two recipes

SDK and EMB use different recipes. Both are written for the same firmware family.

- **SDK recipe.** Keeps `apsta` = 1. The AP is bsscfg 1 and ethernet interface 1. Station and AP can both be up. (SDK `cyw43_ll_wifi_ap_init`)
- **EMB recipe.** Takes the radio down, sets `apsta` = 0, brings it up, then `WLC_SET_AP` (118) = 1 and uses bsscfg 0. Station mode is gone while the AP runs. Closing the AP reverses it. (EMB `start_ap_with`)

Recommendation: use the SDK recipe. It matches the plan's single shared radio state, it is the one most deployed, and it keeps `apsta` constant so nothing needs a radio restart. The EMB recipe is the fallback if the SDK recipe misbehaves on the bench. EMB notes that rewriting `apsta` after init can crash the firmware in some states, which is another reason to keep it constant. (EMB)

### 2.2 SDK recipe, ordered

1. Query `bss` {1} (a GET). If it is already up, do nothing. The GET can fail with "not associated" when the AP is down, so ignore that error. (SDK)
2. `ampdu_ba_wsize` = 2.
3. `bsscfg:ssid` {1, SSID object}.
4. `WLC_SET_CHANNEL` = channel.
5. `bsscfg:wsec` {1, wsec byte}.
6. `mfp` on interface 1: 0 for open and WPA2, 2 for WPA3-only, 1 for WPA3 and WPA2 mixed.
7. Secured only. `bsscfg:wpa_auth` {1, value}. WPA2 value is 0x84 (WPA-PSK and WPA2-PSK together). WPA3-only 0x40000. Mixed 0x40080.
8. Secured only. 2 ms pause, then `WLC_SET_WSEC_PMK` on interface 1 with flags 1 and the passphrase. SAE modes also send `sae_password` on interface 1, and set `sae_max_pwe_loop` = 5 on interface 1.
9. `WLC_SET_GMODE` = 1 on interface 1.
10. `2g_mrate` = 22 on interface 1. This is 11 Mbit/s in units of 500 kbit/s. It raises multicast and broadcast from the 1 Mbit/s default, which matters for mDNS and DHCP broadcast airtime.
11. `WLC_SET_DTIMPRD` = 1 on interface 1.
12. `bss` {1, 1}. The AP starts.
13. Wait for a LINK event with flags bit 0 set on interface index 1. The SDK treats that as "AP up". (SDK)

Open AP: skip steps 7 and 8, wsec 0, mfp 0. Close: `bss` {1, 0}. (SDK, EMB)

### 2.3 Limits

- **Clients.** The `maxassoc` iovar (GET, bsscfg 1) reports the limit. The SDK reads it to size the station list. The actual number is small. I believe 4, but I have not confirmed it. Query it at start-up and log it. (SDK for the iovar, BEL for the value)
- **Channel.** One radio. With the AP and the station both active, they share one channel. The AP follows the station's channel. (BEL, standard Broadcom concurrent-mode behaviour)
- **Band.** 2.4 GHz only. The 43439 has no 5 GHz radio. (BEL)
- **WPA3 AP.** The firmware can do it (`sae` in BLOB). Phones need current OS versions and some Android versions mishandle it. For the setup network use open or WPA2. (EMB notes "requires compatible firmware and client support")
- **Concurrent AP and station.** Supported by the chip and set up by default through `apsta` = 1 at init. The plan chooses never to run them together. That is a policy choice, not a chip limit. (SDK)
- **Throughput.** Not a concern for a setup page or UDP control.
- **Offloads.** ARP offload is not used in AP mode by Linux (LNX `brcmf_configure_arp_nd_offload` skips it while the AP runs), so the host must answer ARP itself in AP mode. (LNX)

### 2.4 Client join and leave events

| Event | Number | Meaning on interface index 1 |
|---|---|---|
| ASSOC_IND | 8 | A station associated. Address field is its MAC. |
| REASSOC_IND | 10 | A station reassociated. |
| DISASSOC_IND | 12 | A station disassociated. |
| DEAUTH_IND | 6 | A station deauthenticated. |

The numbers are confirmed (SDK, EMB). That the 43439 delivers them with the client MAC in the address field on the AP interface is BEL. The SDK has a disabled code block that frees a DHCP lease on DISASSOC_IND using that address field, which supports it (SDK). No SDK or EMB path actually consumes ASSOC_IND.

Fallback that is confirmed: `WLC_GET_ASSOCLIST` (159) on interface 1. The request carries a u32 maximum count, the reply a u32 count followed by 6-byte MACs. (SDK `cyw43_ll_wifi_ap_get_stas`)

In practice the host does not need ASSOC_IND. A DHCP DISCOVER from the phone is the signal that the client is usable. Use DISASSOC_IND only to reset the single lease early.

## 3. Radio offloads

### 3.1 What the blob contains (BLOB)

The firmware's own feature string is:

`43439a0-roml/sdio-g-pool-p2p-idsup-idauth-pktfilter-keepalive-aoe-lpc-swdiv-srfast-fuart-btcx-noclminc-clm_min-fbt-mfp-sae-wowlpf-tko`

Meaning of the relevant tags.

| Tag | Meaning |
|---|---|
| `pktfilter` | Packet filter engine |
| `keepalive` | MAC-level keep-alive frames |
| `aoe` | ARP offload engine (WEB: Infineon forum says "aoe" is ARP offload) |
| `tko` | TCP keep-alive offload (WEB) |
| `wowlpf` | Wake-on-WLAN pattern filter |
| `idsup`, `idauth` | Internal supplicant and authenticator |
| `fbt` | Fast BSS transition (802.11r) |

No tag for mDNS offload or neighbor discovery (IPv6) offload. The string's version is 7.95.49. This firmware is what the SDK ships. EMB ships the same family.

The iovar names themselves are not in the downloadable blob. Most of the iovar table lives in chip ROM. A scan of the 225 KB image found only a handful of names (`sae_max_pwe_loop`, `sae_pwe_hnp_enable`, `ccode`, `wowl_gpio`, `wowl_gpiopol`, `idsup`). So iovar spellings below are confirmed only where an SDK or EMB source uses them.

### 3.2 Confirmed to exist and work (SDK, EMB)

| Feature | iovar | Layout |
|---|---|---|
| Multicast filter list | `mcast_list` | u32 count, then 6-byte MACs. The SDK keeps at most 10 entries, so the firmware table holds at least that many. A GET returns the same layout. |
| MAC keep-alive | `mkeep_alive` (EMB `keepalive`) | 11-byte fixed header: u16 version 1, u16 length 11, u32 period in ms, u16 data length (0 means a null frame), u8 keep-alive id. Sends a null-data frame to the AP periodically without waking the host. |
| Power save and listen interval | `pm2_sleep_ret`, `bcn_li_bcn`, `bcn_li_dtim`, `assoc_listen` | u32 each (SDK, EMB). See section 4. |

The multicast list matters. Unless an address is in `mcast_list` the chip does not pass frames sent to that group to the host. The SDK's lwIP glue adds the IGMP group MAC there when lwIP joins a group. DSPi must add `01:00:5e:00:00:fb` (mDNS) itself. (SDK `cyw43_lwip.c` shows the pattern. Broadcast frames such as ARP and DHCP need no entry.)

### 3.3 Believed from the Broadcom family (LNX, BEL)

These names come from Linux `brcmfmac`, which talks to the same firmware family. The 43439 feature tags support them. I found no source showing any of them used on a 43439 specifically.

| Feature | iovar | Notes |
|---|---|---|
| ARP offload mode | `arp_ol` | Flags: 1 agent, 2 snoop, 4 host auto-reply, 8 peer auto-reply. Linux enables 1 plus 8. (LNX) |
| ARP offload enable | `arpoe` | u32 0 or 1. Linux sets `arp_ol` then `arpoe`, and treats a failure as "not supported". (LNX) |
| ARP host IP table | `arp_hostip`, `arp_hostip_clear` | One 4-byte IPv4 address per SET. Table holds a few entries. (LNX) |
| Accept all multicast | `allmulti` | u32 0 or 1, written after `mcast_list`. (LNX, WEB: pico-usb-wifi sets it on each association) |
| Packet filter add | `pkt_filter_add` | u32 id, u32 type (0 for pattern), u32 negate flag, then u32 offset, u32 size, mask bytes, pattern bytes. Offset 0 is the first byte of the Ethernet header. (LNX struct) |
| Packet filter enable | `pkt_filter_enable` | u32 id, u32 enable. (LNX struct) |
| Packet filter mode | `pkt_filter_mode` | Forward or discard on match. (BEL, not in the Linux header I read) |
| Wake patterns | `wowl`, `wowl_pattern` | Not useful for a mains-powered device. |
| TCP keep-alive offload | `tko` | Not needed. |

WEB: an Infineon forum answer says the pattern filter is for filtering received packets, not for waking the host, and that `wl arpoe` shows ARP offload state after association.

### 3.4 What to do with them

- **ARP offload.** The firmware could answer ARP for DSPi's IP. Skip it in the first version. The host ARP reply is a 42-byte frame and it is the only path that works in AP mode. If the offload is also on, the two replies are identical and harmless. Revisit only if a bench test shows the host missing ARP requests under load. The offload also behaves differently in the three agent modes, and only the host path is certain.
- **Broadcast and multicast filtering.** The chip drops multicast not in `mcast_list` already. Broadcast (DHCP, ARP) passes. A packet filter would add savings on a noisy network, because every unwanted mDNS or SSDP frame costs an SPI read. This is the one offload worth testing early. It needs a pattern filter that matches a broadcast MAC or multicast MAC prefix plus UDP ports. Keep it as phase 2.
- **Keep-alive.** `mkeep_alive` with a null frame every 10 to 30 s keeps the AP from aging the device out of its association table when there is no traffic. Cheap and confirmed to exist (EMB). Use it in PM0 only if idle disconnects show up. (EST)
- **mDNS offload.** Not present (no tag). The host must answer. Note that in power save the radio sleeps and would miss queries, so run PM0 (section 4).

## 4. Power save

### 4.1 Modes (SDK `cyw43_ll.h`, `cyw43.h`)

| Mode | `WLC_SET_PM` | Behaviour |
|---|---|---|
| PM0, no power save | 0 | Radio stays awake. Lowest latency. Highest draw. |
| PM1 | 1 | Aggressive. Sleeps between beacons with PS-Poll. Throughput drops. |
| PM2 | 2 | Sleeps after `pm2_sleep_ret` ms of no traffic. Higher throughput than PM1. |

SDK default is PM2 with `pm2_sleep_ret` = 200 ms, `bcn_li_bcn` = 1, `bcn_li_dtim` = 1, `assoc_listen` = 10. (SDK `CYW43_PERFORMANCE_PM`) The SDK writes `pm2_sleep_ret` in units of 10 ms internally.

### 4.2 Effect on latency and audio streaming

- In PM2 the first downlink frame after 200 ms of silence waits for the AP's next beacon or DTIM. At a 102.4 ms beacon interval that adds up to about 100 ms per listen interval, and more with `bcn_li_bcn` above 1. Pings on a sleeping PM2 device commonly show 100 to 300 ms spikes. (BEL, standard 802.11 power-save behaviour)
- Multicast and broadcast to a dozing station are delivered by the AP only after a DTIM beacon. A PM2 device can miss or delay mDNS queries and DHCP broadcasts. (BEL, 802.11)
- A steady audio stream (RTP or A2DP-adjacent traffic) with frames every few ms keeps a PM2 radio awake, so streaming itself is mostly unaffected. The control path and discovery suffer. Bursty AirPlay buffering and the 45 ms flash blackout do not help.
- Console control is interactive, and parameter sweeps send at tens of Hz. PM2 sleep jitter will be felt on the first packet after a pause.

### 4.3 Recommendation for a mains-powered device

- Use PM0: one `WLC_SET_PM` = 0. EMB writes the four extra iovars only in mode 2, so PM0 needs no others. (EMB)
- Never put the gSPI bus into its own sleep. The SDK lets the bus sleep after idle (`cyw43_ll_bus_sleep`) and wake on access. That is separate from radio power save and it only adds wake latency for DSPi. Leave the bus awake. (SDK)
- Cost: the radio listens continuously. Tens of mA more at 3.3 V (EST, check the CYW43439 datasheet). This is irrelevant on mains power. The extra heat on the module is small. It should still be checked beside the RP2350 at 480 MHz.
- Leave a Console setting for "low power" (PM2) only if someone runs on a battery. Not needed now.

## 5. The minimal IP stack

Design intent: no ARP cache, no IPv6, no IP reassembly, no TLS. All state is per feature. Everything the host sends is a reply to a frame it just received, or goes to a peer whose MAC it has just seen.

### 5.1 Ethernet and IPv4

Frame types to handle: `0x0800` IPv4, `0x0806` ARP. Ignore the rest, including IPv6 (`0x86DD`). Apple, Windows and Android all send IPv6 as well. They fall back to IPv4 for everything DSPi offers. This is the same trade-off every ESP32 mDNS device makes. (BEL)

Receive checks (RFC 791, RFC 1122).

- Version 4, header length 5 or more words. Use the header length to find the payload and ignore options.
- Total length must not exceed the frame. Ignore any trailing Ethernet padding. Short frames are padded to 60 bytes, so trust the IP total length, not the frame length.
- Drop fragments: the more-fragments flag set, or a non-zero fragment offset. DSPi has no reassembly. RFC 1122 says a host must be able to reassemble 576-byte datagrams. Dropping fragments breaks that rule on purpose. Keep every datagram DSPi emits under the MTU, and tell Console to keep requests under about 1400 bytes. (RFC 791 and 1122 for the rule, EST for the decision)
- Destination must be the unicast address, 255.255.255.255, the subnet broadcast, or 224.0.0.251 (mDNS), 224.0.0.1 (IGMP queries).
- Verifying the IP header checksum is optional. The Wi-Fi frame check sequence already protects the packet. It costs about 20 cycles per header. Verify it. (EST)

Send rules.

- IP header 20 bytes, no options. Exception: IGMP (see 5.8).
- TTL 64. mDNS must use TTL 255 (RFC 6762 section 11). IGMP uses TTL 1.
- Set the DF flag (0x4000) and an increasing ID.
- Header checksum is the one's-complement sum of 16-bit words (RFC 1071). The chip does not offload checksums on this path. (BEL)
- Pad the Ethernet payload to 46 bytes so the frame is 60 bytes before FCS. I do not know whether the firmware pads. Padding is harmless. (BEL)

ICMP (RFC 792). Answer echo request (type 8) with echo reply (type 0), copying the payload up to the buffer size. This is the single most useful diagnostic and costs about 40 lines. Do not send port-unreachable for UDP. Do send TCP RST for closed TCP ports (see 6).

### 5.2 ARP

RFC 826. Behaviour needed.

1. Request for our IP (target IP equals ours): send a reply to the sender's MAC with our MAC and IP.
2. Probe (sender IP 0.0.0.0, RFC 5227): target IP equals ours, reply the same way. This defends the address.
3. Gratuitous announce after configuring an address: send one or two broadcast requests with sender and target both equal to our IP. This updates neighbours that cached an old MAC. Optional but cheap. (RFC 5227)
4. Never originate a request. See below.

Reply frame, 42 bytes (60 padded): Ethernet dst = requester MAC, src = ours, type 0x0806. ARP body: hardware type 1, protocol 0x0800, sizes 6 and 4, opcode 2, sender = ours, target = requester MAC and IP. This frame is a good constant: only the three variable fields need patching.

Is "always reply to the MAC in the frame, no ARP cache" sound?

- **For replies to ARP requests:** yes. The request carries the sender's MAC and RFC 826 says to reply to it. RFC 826 also suggests merging the sender into the cache, but a host with no cache has nothing to merge into. (RFC 826)
- **For replies to IP packets:** sound for every reply that answers a packet just received. Use the source MAC of the frame that carried the request. This is also correct when the sender is across a router, because the frame's source MAC is then the router's. The reply goes back through the router, which is exactly right. (EST, standard reverse-path behaviour)
- **For the gateway:** there is no need to know the gateway MAC in advance if DSPi only ever replies. If DSPi must originate to an off-subnet address (it should not), it needs the router's MAC. The DHCP ACK frame's source MAC gives it. Store 6 bytes for that at DHCP time. (EST)
- **For unsolicited sends, such as notifications:** this is where the scheme needs a small cache. A notification goes to a Console peer. Store `(IP, UDP port, MAC)` of that peer, 12 bytes, and refresh the MAC from every datagram the peer sends. The peer's keep-alive (section 8) keeps it fresh. If the peer's MAC changes (it moved from Wi-Fi to Ethernet, or the router changed) the next received datagram repairs it. If the peer stops, the entry expires after 10 s.
- **Failure cases.** (a) A peer on the other side of a router whose router MAC changes (HSRP, mesh node roam): repaired by the next datagram. (b) Proxy ARP or a Wi-Fi extender that rewrites MACs: replying to the frame's MAC still works. (c) A client behind a bridge that learns a stale path: not DSPi's problem. None of these is a reason to add a cache.
- **Multicast and broadcast sends (mDNS, DHCP):** the destination MAC is constant, so no ARP.

Verdict: sound, provided every unsolicited send has a stored MAC that is refreshed by receive. A full ARP cache and request logic is not needed. The one thing to add is the gratuitous announce.

### 5.3 UDP

RFC 768. Header 8 bytes. Ports needed: 67 and 68 (DHCP), 53 (catch-all DNS), 5353 (mDNS), and the Console control port. Drop everything else without a reply.

Checksum rules (RFC 768, RFC 1071).

- IPv4 UDP checksum covers a pseudo-header (source IP, destination IP, zero, protocol 17, UDP length), the UDP header and the payload. A zero field means "no checksum" and is legal for IPv4.
- On transmit compute it anyway. It costs a short pass over the payload. If the sum comes out zero send 0xFFFF. Some receivers drop zero checksums, and mDNS stacks differ. (EST)
- On receive, accept zero. If non-zero, verification is optional. The radio already guarantees frame integrity. Skip it for DHCP and mDNS, verify it for the control port if cheap. (EST)

Minimum sizes DSPi must handle.

| Traffic | Size to accept | Source |
|---|---|---|
| DHCP | 576 bytes of DHCP message is the guaranteed minimum a client must accept. A typical home-router reply is 342 to 350 bytes. | RFC 2131 section 4.1 (BEL on typical size) |
| DNS query (captive) | Up to 512 bytes of UDP payload, plus EDNS0 OPT in the query | RFC 1035, RFC 6891 |
| mDNS | Queries are usually under 200 bytes. Other devices send responses up to the MTU. | RFC 6762 |
| Control datagram | Up to about 500 bytes, by DSPi's own design | section 8 |

A DHCP reply with the standard Ethernet, IP and UDP headers adds 42 bytes. A full 576-byte DHCP message is 618 bytes on the wire. That does not fit the 512-byte control buffer. The plan says the buffer is 512 bytes. See the contradictions list.

Practical answer for the client path.

- The DHCP fixed part is 240 bytes (236 plus the 4-byte magic cookie). That leaves 230 bytes of options in a 512-byte frame buffer. Typical replies use under 100. (EST)
- Send a short parameter-request list (option 55 with subnet mask, router, and little else). A server then adds few options of its own. This keeps replies near 300 bytes. (RFC 2132, EST)
- Parse options in a loop and ignore any that fall past the buffer. The options DSPi needs (53, 54, 51, 1, 3) come early in every router reply I know of. (EST)
- If the bus driver can read the payload in two parts, parse the options in the second part. Then any size works. This is the clean fix.

### 5.4 DHCP client

RFC 2131, RFC 2132.

Minimum behaviour that interoperates with home routers, enterprise servers, and phone hotspots.

1. **DISCOVER.** Ethernet dst ff:ff:ff:ff:ff:ff, IP 0.0.0.0:68 to 255.255.255.255:67. BOOTP op 1, htype 1, hlen 6, random xid, flags 0x8000 (broadcast). The flag asks the server to reply by broadcast. It is harmless, and it covers servers that cannot unicast to a client without an address. Options: 53 = 1, 61 (client id, type 1 plus MAC), 12 (host name, for the router's client list), 55 (request list), 57 (max message size, at least 576), 255.
2. **OFFER.** Match xid and chaddr. Take the first offer. Read yiaddr, option 54 (server id), 51 (lease time), 1 (mask), 3 (router).
3. **REQUEST.** Broadcast again with option 50 (requested IP) and option 54 (server id). Same xid.
4. **ACK.** Take the address. Store the frame's source MAC as the server MAC. Start timers. A NAK sends the client back to DISCOVER.
5. **Renewal.** At T1 (half the lease) unicast a REQUEST to the server using ciaddr and the stored server MAC. At T2 (7/8) broadcast. At expiry drop the address and restart. Treat missing option 58 and 59 as the RFC defaults. (RFC 2131 section 4.4.5)
6. **Retransmission.** Start at 2 s, double to 16 s, add jitter. RFC suggests 4 s start. A local appliance can start faster. (EST)
7. **Link change.** On every LINK up, restart at DISCOVER. Optionally try INIT-REBOOT (REQUEST for the last address) first, which saves one round trip. (RFC 2131 section 3.2)
8. **Fallback.** If no server answers, fall back to link-local 169.254.x.x (RFC 3927) only if a feature needs it. Not needed for a first version.
9. **Address conflict.** RFC 2131 says a client should probe the offered address with ARP before use. Skipping it is common on small devices. A probe costs three 42-byte frames and 750 ms. Recommend it. (RFC 5227)

Accept replies sent to broadcast or to our MAC. Do not require the destination IP to match until configured.

RAM state, about 44 bytes: state (1), xid (4), IP (4), mask (4), router (4), server id (4), lease (4), T1 and T2 deadlines (8), server MAC (6), retry state (3). (EST)

Do not store the DNS server list unless DSPi resolves names. It does not.

### 5.5 DHCP server for AP mode (single lease)

RFC 2131.

- AP address 192.168.4.1/24 (the SDK uses this range). Offer 192.168.4.2.
- DISCOVER gets OFFER. REQUEST gets ACK if the requested IP is the offered one (or the client is renewing), otherwise NAK. RELEASE and DECLINE reset the lease.
- Options in OFFER and ACK: 53 (type), 54 (server id 192.168.4.1), 51 (lease, 3600 s is fine), 1 (255.255.255.0), 3 (router 192.168.4.1), 6 (DNS 192.168.4.1), 255. Without option 6 phones may not send DNS to the catch-all server.
- Reply as an IP and Ethernet broadcast to 255.255.255.255:68. Every client accepts it, including ones that did not set the broadcast flag. (BEL, the pattern used by MicroPython and Pico AP examples)
- Size: 240 fixed plus about 30 bytes of options, 270 bytes. Pad to 300 so ancient BOOTP clients accept it. Frame about 316 bytes. Fits the 512-byte buffer. (EST)
- Single lease: remember the MAC of the client holding it. A DISCOVER from a different MAC while the lease is live gets no reply. Free it on DISASSOC_IND or after 120 s of silence. The lease should not stop a user whose phone dropped off and rejoined with a new random MAC (iOS and Android use per-network random MACs): the second MAC just gets the address once the first has timed out. (EST)
- Do not send option 114 (captive portal URI). RFC 8910 and RFC 8908 require an HTTPS API. DSPi has no TLS. (RFC 8908, RFC 8910)
- RAM: 6 bytes for the lease MAC plus 4 for a deadline. Fixed IPs live in flash.

### 5.6 Catch-all DNS responder (captive portal)

RFC 1035, RFC 6891.

Goal: every name resolves to 192.168.4.1 so phones believe the network is up and send their HTTP probes to DSPi.

Behaviour.

- Parse only the header and the first question. Ignore opcode and class details beyond standard query (opcode 0, class IN).
- Reply with the same ID, flags 0x8180 (response, recursion desired copied, recursion available), RCODE 0.
- Echo the question section byte for byte, including letter case. Resolvers with 0x20 case randomisation compare it. (BEL)
- Question type A: one answer record using a name pointer to the question (0xC00C), type A, class IN, a short TTL (1 to 5 s so caches expire once the real network is joined), length 4, the AP address.
- Question type AAAA, HTTPS (65) and SVCB (64): reply with RCODE 0 and zero answers (NODATA). Do not send NXDOMAIN or SERVFAIL. Either makes some clients treat the whole name as failed or wait for timeouts. (BEL)
- Queries from macOS, Windows and Android carry an EDNS0 OPT record in the additional section. The reply may omit it. Set the additional count to 0. (RFC 6891)
- Never truncate. Replies are under 100 bytes.
- TCP port 53 is not served. Answer a SYN to it with RST. Android's "private DNS" may probe TCP 853. A silent drop of those SYNs stalls the phone for seconds, so closed ports must send RST (see 6).

The reply is a constant with a handful of patch points. RAM: none. The query's own bytes are the reply template.

### 5.7 mDNS and DNS-SD responder

RFC 6762 (mDNS), RFC 6763 (DNS-SD).

Needs, in order of importance.

1. **Join the multicast group at the radio and in IGMP.** Add `01:00:5e:00:00:fb` to `mcast_list` (SDK, section 3.2) and send an IGMP report (section 5.8). Without both, queries do not arrive on many Wi-Fi networks. The plan omits this.
2. **Frame format.** Destination Ethernet `01:00:5e:00:00:fb`, destination IP 224.0.0.251, UDP port 5353 both ends, IP TTL 255. Receivers may check TTL 255. (RFC 6762 sections 11 and 18)
3. **Records to answer** (all in the same flat layout, DNS names with compression pointers).

| Query | Answer |
|---|---|
| `<host>.local` A | A record with our IP, TTL 120, cache-flush bit set |
| `<host>.local` AAAA | NSEC saying only A exists (RFC 6762 section 6.2), or an empty answer. macOS asks AAAA and A together and waits on the AAAA reply otherwise. |
| `_dspi._udp.local` PTR | PTR to `<instance>._dspi._udp.local`, TTL 4500, shared (no cache-flush) |
| `_services._dns-sd._udp.local` PTR | PTR to `_dspi._udp.local` (the service enumeration meta query) |
| `<instance>._dspi._udp.local` SRV | priority 0, weight 0, control port, target `<host>.local`, TTL 120 |
| `<instance>._dspi._udp.local` TXT | key=value pairs: protocol version, platform, firmware version |

"Answer" means: the matched record in the Answer section and the dependent records (SRV, TXT, A, NSEC) in the Additional section of the same packet. That saves the browser from sending follow-up queries. A complete response is 200 to 300 bytes. (RFC 6763 section 12)

4. **Service type.** `_dspi._udp` is an unregistered name. Service names are 15 characters at most. `dspi` fits. Registration with IANA is optional. (RFC 6335, EST)
5. **Probing and announcing** (RFC 6762 sections 8.1 and 8.3). Before using a name send three probe queries (type ANY, the proposed records in the Authority section), 250 ms apart, after a random 0 to 250 ms delay. Then send two unsolicited announcements one second apart. A MAC-derived name such as `dspi-a1b2` makes a real conflict extremely unlikely. If a conflict reply arrives, append `-2` and restart. If the full probe cycle is dropped, the device still works in practice. Recommend implementing it. It is only three packets. (EST)
6. **Goodbye.** When a service is withdrawn send the same PTR with TTL 0 (RFC 6762 section 10.1). This matters for AirPlay in the plan (section 5.1 of the plan): the device must disappear from a phone's AirPlay list when it is deselected. PTR records have a 4500 s TTL. Without a goodbye the phone keeps showing the device for up to 75 minutes. Announce on select and send a goodbye on deselect.
7. **Rate limiting.** One multicast response per record per second (RFC 6762 section 6). Add a one-bit timestamp per record class.
8. **Known-answer suppression.** RFC 6762 section 7.1 says a responder must not answer if the query already lists that answer with at least half its TTL left. Ignoring it only wastes airtime. It is a MUST in the RFC and skipping it is non-compliant. Implement the simple version: if the Answer section of the query contains our PTR with a TTL at or above 2250 s, stay silent. (EST)
9. **Unicast replies.** A query whose UDP source port is not 5353 is a "legacy unicast" query (RFC 6762 section 6.7). Reply by unicast to that port, copy the query ID, copy the question, and use a TTL of at most 10. One-shot tools use it. A set QU bit (top bit of the question class) permits a unicast reply, and multicast is also allowed. Always multicast, except for legacy queries. (RFC 6762, EST)
10. **IPv6.** DSPi answers on IPv4 only. macOS and iOS query both families and use whichever answers. (BEL)

Client behaviour worth knowing.

- macOS and iOS Console builds resolve with Bonjour (BEL, assumed from the platform).
- Windows 10 and later resolve `<host>.local` A queries in the system resolver. Browsing DNS-SD services needs an app that uses the Windows DNS-SD API or Bonjour for Windows. (BEL)
- Android has `NsdManager`. Since Android 12 it uses its own mDNS stack. (BEL)

AirPlay 1 advert (for later). Service `_raop._tcp`, instance name `<12 hex digits of the MAC>@<friendly name>`, TXT keys such as `txtvers`, `ch`, `cn`, `et`, `md`, `pw`, `sr`, `ss`, `tp`, `vn`, `da`, `sv`. These come from the shairport-sync project's documentation. I have not read it for this note. (BEL, verify against shairport-sync before building)

RAM: name suffix and probe or announce state, 8 bytes; per-record rate-limit stamps, 8 bytes; a small counter for random delays. Records are constants in flash with patch points for the IP, the name suffix and the port. About 30 bytes total. (EST)

### 5.8 IGMP

RFC 2236 (IGMPv2), RFC 3376 (IGMPv3 compatibility).

- On joining 224.0.0.251, send an unsolicited membership report. Type 0x16, 8 bytes: type, max response time 0, checksum, group address. IP destination is the group address, TTL 1, protocol 2. The IP header carries the Router Alert option (4 bytes, `94 04 00 00`), so the header is 24 bytes.
- Answer general queries (type 0x11, sent to 224.0.0.1, every 125 s by default) with a report after a random delay up to the max response time. A v3 query is longer. Answer it with a v2 report. That is the compatible choice. (RFC 3376 section 7)
- Leave: send a leave group (type 0x17) to 224.0.0.2, or stay silent. Staying silent costs nothing on a device that always wants the group.
- Why it matters: switches and Wi-Fi APs with IGMP snooping forward multicast only to ports that reported membership. Without a report the AP may stop forwarding mDNS to DSPi within minutes. (BEL, widely observed)
- RAM: one timestamp for the pending report.

### 5.9 Constants worth canning

All can be stored in flash and patched. Sizes are rough.

| Constant | Length | Patch points |
|---|---|---|
| Ethernet + IPv4 + UDP header skeleton | 42 bytes | MACs, IP addresses, ports, lengths, checksums, ID |
| ARP reply and gratuitous announce | 42 bytes | MACs, IPs, opcode |
| ICMP echo reply | header only, reuse the request | swap addresses, type, checksum |
| DHCP DISCOVER and REQUEST | about 280 bytes | xid, MAC, requested IP, server id |
| DHCP OFFER and ACK (server) | about 300 bytes | xid, chaddr, message type |
| DNS NODATA and A answer | about 50 bytes | ID, question copy |
| mDNS probe, announce, goodbye, answer set | 200 to 300 bytes each | name suffix, IP, port, TTL |
| IGMP report | 32 bytes with IP | group address, checksum |
| HTTP 204 | 60 bytes | none |
| HTTP 302 to the portal | 100 bytes | none |
| HTTP "Success" body for Apple | 120 bytes | none |

### 5.10 RAM state, summary (EST)

| Piece | Bytes |
|---|---|
| ARP, none |  0 |
| Control peer (IP, port, MAC, expiry) | 16 |
| DHCP client | 44 |
| DHCP server lease | 10 |
| mDNS | 30 |
| DNS | 0 |
| TCP, 4 connections at 40 to 48 bytes | 160 to 190 |
| HTTP parser | 16 to 24 |
| UDP control dedupe | 4 |
| Total | about 300 to 340 |

The 512-byte shared buffer is on top. The plan's 2 KB permanent budget has room.

## 6. Minimal TCP for a server role

This is a uIP-style design. Goal: a few short-lived connections for the setup page and, later, RTSP. No retransmit buffer.

### 6.1 What can be dropped safely (RFC 9293, RFC 5681, RFC 7323)

- Congestion control. Use a fixed send window of one or two segments. A LAN or Wi-Fi hop does not need slow start for a few kilobytes.
- Window scaling, SACK, timestamps, ECN. Reply to a SYN with an MSS option only. Peers then do not use the others. (RFC 7323 requires both sides to offer them)
- Out-of-order reassembly. Drop an out-of-order segment and re-ACK the expected sequence number. The peer retransmits.
- Delayed ACK on the receive side. ACK every data segment at once. It costs a frame and makes the state machine trivial.
- Nagle, urgent data, keep-alive, TIME_WAIT beyond a short guard.
- Round-trip estimation. Use a fixed RTO of 500 ms, doubling on each retry, five tries (about 15 s total), then send RST and free the slot. (EST)
- ICMP path MTU handling.

### 6.2 What must stay

- The 3-way handshake with sequence numbers from a timer plus a random value (RFC 6528 in spirit).
- Correct 32-bit sequence arithmetic with wrap-around.
- The TCP checksum with its pseudo-header on both directions. TCP has no zero checksum.
- Obeying the peer's advertised window. Never send more than it allows.
- Retransmission on timeout.
- RST on a SYN to a closed port, and on a segment for an unknown connection. This keeps DNS-over-TCP and DoT probes from hanging.
- FIN handling in both directions, and an idle timeout.
- Reset on out-of-window data.

### 6.3 State per connection (EST)

| Field | Bytes |
|---|---|
| Peer IP | 4 |
| Peer port | 2 |
| Peer MAC | 6 |
| Local port or service id | 2 |
| State, flags, retry count | 3 |
| Send sequence number (next to send) | 4 |
| Receive sequence number (next expected) | 4 |
| Peer window | 2 |
| RTO timer | 2 |
| Idle timer | 2 |
| Response pointer, bytes sent and acknowledged | 8 |
| Parser state | 4 |

About 43 bytes. The plan's "under 100 bytes" is correct. Stop-and-wait means the oldest unacknowledged byte is the send sequence number minus the in-flight length, so no separate `snd_una` is needed.

### 6.4 Serving constant data from flash without a retransmit buffer

- The response is a pointer into flash plus a length. A segment is built from `pointer + acknowledged offset` for up to one MSS.
- A retransmit just rebuilds the same segment from the same offset, since the data cannot change. No copy is kept.
- The bus driver streams the payload from flash (XIP) to the chip. The TCP checksum needs one pass over the payload. For 1460 bytes this is about 365 word reads. (EST: well under a millisecond with XIP cache misses)
- Dynamic replies (a status string) must fit one segment in the 512-byte buffer and are regenerated on retransmit by calling the generator again. It must be deterministic for that segment.
- Send `Connection: close` and a correct `Content-Length`. After the last byte is acknowledged send FIN.

### 6.5 Window and MSS choices

- **Receive MSS.** The peer's segments arrive in the RX buffer. Ethernet 14 + IP 20 + TCP 20 + options 12 (timestamps from macOS, iOS and Linux clients) leaves 446 bytes of payload in 512. Offer MSS 400. (EST)
- **Receive window.** One MSS (400). The peer sends one segment and waits for an ACK. No segment queueing is needed. The cost is round trips, which is fine for small requests.
- **Send MSS.** Honour the peer's MSS option, capped at 1460. With the bus streaming from flash, large send segments cost no RAM.
- **Send window.** Two segments. This is the important choice.

Why two. With stop-and-wait, every segment waits for the peer's ACK. Most stacks delay an ACK for one segment by 40 ms (Linux) to 200 ms (Windows), and macOS uses about 100 ms. A 3 KB page at one segment per round trip then takes seconds. A peer ACKs immediately when it has two full-sized segments outstanding (RFC 5681, RFC 1122). Sending two back to back avoids the delayed-ACK stall. (RFC 1122, RFC 5681, BEL for the exact delays)

### 6.6 Known pitfalls with modern clients (BEL unless noted)

1. **Speculative connections.** Chrome opens extra sockets in advance and leaves them idle. Safari and iOS CNA open several in parallel. A 4-slot table can be filled by idle connections. Give a connection that has sent no request a 5 to 10 s idle timeout, and when the table is full reset the oldest idle one. The browser retries.
2. **Silent drops.** A browser or OS that gets no answer to a SYN waits 1 to 3 s and retries. Always answer: SYN-ACK or RST.
3. **Request split across segments.** Safari and CNA can send headers and a POST body in separate segments. The parser must run across segment boundaries.
4. **Segment sizes.** Linux, macOS and iOS add timestamp options, so data segments are 12 bytes shorter than the MSS suggests. Phones behind Wi-Fi may send small segments.
5. **Duplicate and old segments.** After a retransmit the peer can send a segment already acknowledged. Re-ACK it. Do not treat it as new data.
6. **FIN with data.** Handle a FIN in the same segment as the last request bytes.
7. **TIME_WAIT.** A full TIME_WAIT is 2 minutes in uIP. With no memory for that, use a short guard of about 2 s and rely on random ephemeral ports at the client. Risk: a late duplicate FIN may confuse a recycled slot. Probability is very low on a LAN. (EST)
8. **HTTP/1.1 keep-alive.** Always answer with `Connection: close`. A client that expects a persistent connection reconnects.
9. **Windows retransmits SYN at 1, 3 and 9 s.** Be ready for repeats of the same SYN without creating two slots.
10. **Zero window.** A peer can advertise zero. Probe with one byte at the RTO interval.
11. **IPv4 only.** Dual-stack clients may open an IPv6 connection first. Without IPv6 DSPi never sees it, and the client falls back. Fine.
12. **RSTs for closed ports** also matter for the captive portal (section 7).
13. **RTSP for AirPlay** needs longer-lived connections, bodies of 1 to 2 KB (SDP with an RSA-wrapped key) and keep-alive handling. A 400-byte window means several segments per request. It works, but the idle timeout there must be minutes, not seconds. This is outside this note's scope. (BEL)

## 7. Captive-portal provisioning

### 7.1 What each OS probes (WEB, BEL)

| OS | Probe | Treated as "no portal" if | Treated as portal if |
|---|---|---|---|
| iOS and macOS | GET `http://captive.apple.com/hotspot-detect.html`, User-Agent `CaptiveNetworkSupport`, HTTP/1.0 or 1.1 | 200 with a body of `<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>` | Any other response, including a redirect or a different 200 body |
| Android | GET `http://connectivitycheck.gstatic.com/generate_204` (also `clients3.google.com/generate_204`, `connectivitycheck.android.com/generate_204`, `www.google.com/gen_204`) | HTTP 204 with no body | A redirect (301, 302, 303, 307, 308) or a 200 with a body. Android also runs an HTTPS probe in parallel. |
| Windows 10 and 11 | GET `http://www.msftconnecttest.com/connecttest.txt`, also a DNS lookup for `dns.msftncsi.com` expecting 131.107.255.255. Older: `www.msftncsi.com/ncsi.txt` | 200 with body `Microsoft Connect Test` | Any other response. Windows then opens the browser at `http://www.msftconnecttest.com/redirect` or follows the redirect. |
| Firefox | GET `http://detectportal.firefox.com/canonical.html` or `success.txt` | Expected body | Other |
| NetworkManager | GET `http://nmcheck.gnome.org/check_network_status.txt` (also Ubuntu's `connectivity-check.ubuntu.com`) | Expected body | Other |

The WEB sources for these rows are the Purple and SANS write-ups from search, which agree on all rows. They differ on the Android host name. Both spellings should be handled, so do not match on host.

### 7.2 Smallest response set

The catch-all DNS makes every probe land on DSPi. Then one rule covers all of them.

- Answer every HTTP request on TCP port 80, whatever the host and path, with `302 Found`, `Location: http://192.168.4.1/`, `Content-Length: 0`, `Connection: close`.
- Serve the portal page itself only for `GET /` when the host is the AP address (or no host). Serve the form submit endpoint at one fixed path.
- Android and Windows follow the redirect and open their sign-in browser. iOS and macOS open the CNA mini browser. (BEL, this is the pattern the Espressif and many ESP32 captive-portal examples use. I have not tested it with DSPi)
- If iOS does not pop the page on a 302, answer `/hotspot-detect.html` with a 200 and the portal page body directly. Apple's mini browser renders what the probe returns. (BEL)
- The portal page must not be the exact Apple "Success" body.
- Use an IP-literal `Location`. That avoids another DNS round trip.
- The HTTPS probes (Android's second probe, anything on port 443) get an RST. The browser shows an error for a user-typed `https://` URL. That is acceptable.
- RFC 8910 option 114 is not usable because its API must be HTTPS. (RFC 8908, RFC 8910)

Also note: after the user joins, Android may show "no internet" and offer to leave. The portal flow keeps it connected because the probe is answered with a redirect rather than silence. Ask the user to choose "stay connected" if prompted. (BEL)

### 7.3 Typical HTTP request sizes (EST from header lists I know)

| Request | Size |
|---|---|
| iOS or macOS probe | 200 to 300 bytes |
| Android probe | 150 to 250 bytes |
| Windows probe | 150 to 250 bytes |
| Chrome or Edge `GET /` | 450 to 800 bytes (client hints add 200) |
| Safari `GET /` | 300 to 500 bytes |
| Form POST headers | 400 to 900 bytes |
| Form POST body | SSID up to 32 characters plus passphrase up to 63, percent-encoded up to three times larger, so about 300 bytes worst case |

Plan the parser as a streaming state machine.

- Collect the method and the path up to 64 bytes. Ignore the rest of the request line.
- Scan header lines for `Content-Length:` (case-insensitive) and `Host:` only if used. Discard everything else without storing it.
- After the blank line, read the body byte by byte for the number of bytes in `Content-Length`. Percent-decode and turn `+` into a space in place.
- Keep 16 to 24 bytes of state. The parser must survive any segment boundary.
- Send the form with `method="post"` so the passphrase is not in a URL that ends up in browser history.

Open-AP risk, repeating the plan. The passphrase crosses the air unencrypted over an open setup AP. A WPA2 setup AP with a per-device passphrase encrypts the exchange. The phone can join by QR code (`WIFI:T:WPA;S:<ssid>;P:<pass>;;`) on both iOS and Android, so entry is not a burden. Captive-portal probing still runs on a WPA2 network. This is a trade-off for the owner. (EST)

## 8. UDP control protocol for Console

### 8.1 What exists (read from the repo)

- The UART frame is `A5 type bReq wValL wValH wIdxL wIdxH wLenL wLenH payload crcL crcH`. Types: `0x01` SET, `0x02` GET, `0x81` status response, `0x82` GET response, `0x40` notification. The page is `wIndex` high byte, command is `bReq`. (`Documentation/Features/control_interfaces_spec.md` section 3.2)
- Response to GET: `A5 82 status lenL lenH payload crc`. Status byte rule: `0x00` OK, `0x01` to `0x07` transport, `0x10` and up the command's own result. Retry only `0x01`, `0x04`, `0x17`. (same spec, section 5.1)
- Notifications are the verbatim v2 notify packet in a `0x40` frame. A gap in the 8-bit sequence means events were lost. The client re-reads `STORE.ALL_PARAMS`. (`notification_protocol_v2_spec.md`, control spec section 3.6)
- External transports send SET payloads of at most 64 bytes, except `STORE.ALL_PARAMS`, which streams the whole bulk buffer (6292 bytes in 1.1.7). Non-bulk GET replies are at most 256 bytes. (`current_architecture.md`, "External Control Interfaces")
- `STORE.ALL_PARAMS_CHUNK` (page 0x02, command 0x41) moves the blob in `wValue`-offset chunks but is `VC_F_USB_ONLY` and its session logic is tied to USB ownership. (`vendor/vc_bulk.c`, `bulk_params_chunking.md`)
- Chunk rules today: a SET must be sequential from offset 0. Any other request tears a session down. An idle session is dropped after about 3 s. A GET at offset 0 snapshots the buffer, and the final chunk closes the session. (`bulk_params_chunking.md`, `vc_bulk.c`)

### 8.2 Proposed datagram, request

All integers little-endian. Header 16 bytes, aligned. One request per datagram. Maximum datagram about 500 bytes.

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Sync `0xA5` (same as UART, so a frame parser can be shared) |
| 1 | 1 | Type: `0x01` SET, `0x02` GET, `0x10` DISCOVER, `0x20` HELLO |
| 2 | 2 | Sequence number, chosen by the client, echoed in the reply |
| 4 | 4 | Token (0 allowed for DISCOVER only) |
| 8 | 1 | `bReq` |
| 9 | 1 | Flags (bit 0: retransmit). Zero otherwise. |
| 10 | 2 | `wValue` |
| 12 | 2 | `wIndex` (page in the high byte) |
| 14 | 2 | `wLength` (SET: payload length, GET: requested reply length) |
| 16 | n | SET payload |

No CRC. The UDP checksum covers integrity. This is the one deliberate difference from UART. (EST)

### 8.3 Proposed datagram, reply

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `0xA5` |
| 1 | 1 | Type: `0x81` status only (SET), `0x82` GET reply, `0x90` DISCOVER reply |
| 2 | 2 | Sequence number, copied from the request |
| 4 | 1 | Status, same codes as UART |
| 5 | 1 | Reserved zero |
| 6 | 2 | Reply length |
| 8 | n | Payload |

Status codes are the existing ones. Add `0x08 CTRL_STATUS_AUTH` (bad token) and `0x09 CTRL_STATUS_DISABLED` as new transport conditions. They sit in the free `0x08` to `0x0F` range. (EST)

### 8.4 Notification datagram

`A5 40 0000 lenL lenH packet[len]`, six-byte header, then the v2 notify packet verbatim. This matches the UART `0x40` frame with the CRC dropped. One packet per datagram at first. Batching several packets per datagram is an optional later change. No acknowledgement.

Loss handling stays as it is today. The v2 packet already carries an 8-bit sequence. A gap tells the client to re-read `STORE.ALL_PARAMS`. UDP loss on Wi-Fi is rare in PM0. No new mechanism.

### 8.5 Discovery

Two paths, both optional to use.

- **mDNS.** Console browses `_dspi._udp`. The TXT record carries protocol version, platform and firmware version. This is the normal path. (section 5.7)
- **DISCOVER broadcast.** Console sends type `0x10` to the subnet broadcast address on the control port. A device with Wi-Fi control enabled replies with type `0x90`: protocol version, platform, firmware version, board name, and whether a token is required. The reply is small, so it cannot be used for amplification. This path works on networks that block multicast. The device replies by unicast to the sender's MAC from the frame. No token needed.

If Wi-Fi control is disabled the device must not answer DISCOVER. That makes it invisible by default.

### 8.6 Sequencing and retries

- The client picks sequence numbers. It resends the same sequence number on timeout.
- Retry schedule: 150, 300, 600, 1200 ms, then fail. A LAN round trip is a few milliseconds. (EST)
- The device keeps `(last_seq, last_status)` for the current peer, 4 bytes. A repeat of a SET with the same sequence number returns the saved status without running the command again. This protects non-idempotent commands and the chunk session.
- GET requests are re-executed. They have no side effects. A repeated `STORE.ALL_PARAMS_CHUNK` GET at offset 0 restarts the snapshot, which is harmless.
- One request is processed at a time, from the main loop, like UART. If another transport holds the shared buffers the device answers `0x01` BUSY and the client retries. The dispatcher already retries internally for 50 ms. (control spec section 3.4)

### 8.7 Chunking large transfers

A 6292-byte bulk blob does not fit one datagram. IP fragmentation is off, so it must be chunked. The plan says "chunked by offset through the existing transient region". That is right, with these extra facts.

- Reuse `STORE.ALL_PARAMS_CHUNK` semantics: offset in `wValue` (16 bits is enough, 6292 fits).
- Chunk payload: up to 440 bytes per datagram, so reply plus 8-byte header stays under 450. The blob then takes 15 round trips each way. At a few milliseconds each, well under a second. (EST)
- The command is `VC_F_USB_ONLY` today and its session state is `usb_chunk_*` tied to the USB owner. The Wi-Fi transport needs its own owner class in the bulk lock, with the same 500 ms stale rule as UART and I2C. This is new work, not reuse. The plan reads as if it were free.
- SET chunks must be sent in order, one at a time, starting at offset 0. UDP can reorder and duplicate. Send them stop-and-wait and let the `(last_seq, last_status)` rule absorb duplicates. A duplicated chunk without that rule gets `VC_ERR_STATE` and ends the session.
- GET chunks can be requested in order with several in flight if the final chunk is requested last. A GET of the final chunk closes the session in the current code, so an out-of-order final chunk would close it early. Keep GET in order, or stop-and-wait. (`vc_bulk.c`)
- While a chunk session is open, any other request from any peer tears it down. With UDP this means one controller at a time. Take control by token. A request from another peer while a session is open gets BUSY.

### 8.8 Pushing notifications

- A HELLO datagram registers the sender as the notification peer. It carries the token. The device stores `(IP, port, MAC)` from the frame, 12 bytes plus an expiry.
- The client sends HELLO every 3 s. The device expires the peer after 10 s with no authenticated datagram. Any valid request also refreshes it.
- One peer at a time. A new HELLO with a valid token replaces the old peer. Most recent wins, which matches the plan.
- Notifications use the same ring consumer idea as UART. Add a `NOTIFY_CONSUMER_UDP` that is active only while a peer is registered. The existing "snap the tail to head on activation" rule gives a fresh peer no stale backlog. (`current_architecture.md`, multi-consumer ring)
- Push only from the main loop, only when no reply is pending, like UART's idle priority.
- Send rate: coalesce parameter sweeps by the existing coalescing in the ring. Consider capping to one datagram per 4 ms to match the USB endpoint cadence. (EST)

### 8.9 Port choice

Pick any port above 49152, or an unassigned registered port, and publish it through mDNS SRV. A fixed default makes DISCOVER broadcast work. I do not know which numbers are free of existing registrations. Check the IANA registry before choosing. (open item)

## 9. Security at near-zero cost

### 9.1 Free options

1. **Enable switch.** Wi-Fi control is off by default. Only USB can change it. This follows the existing UART and I2C rule (`XPORT.*_CONFIG` is SET-over-USB-only). It is already in the plan.
2. **Shared token.** A 4-byte field in every request header. The device stores the token in flash. It is set over USB by Console during pairing. A mismatch gets status `0x08` and no action. Compare in constant time. Cost: 4 bytes in the header, a few bytes of flash, a handful of instructions. This is close to free. Put the field in the header from day one. Adding it later is a wire change. The plan calls it "a cheap later addition". The cost is low enough to include now.
3. **Command allow-list.** The Wi-Fi transport refuses a set of commands the way UART refuses `VC_F_USB_ONLY` ones. At least refuse `SYS.ENTER_BOOTLOADER`, the Wi-Fi credential and control-switch commands, `XPORT.*` SETs, pin remapping and clock and voltage commands (0x40, 0x41).
4. **Write-only secrets.** The Wi-Fi passphrase and the token have no GET command on any transport, USB included. A user who forgets one re-enters it.
5. **Reply size limit.** Until a request has a valid token, only DISCOVER replies are sent, and they are small. This stops the device being used as an amplifier.
6. **Idle timeout.** The control peer expires after 10 s.

### 9.2 Upgrade path

On the Pico 2 W (RP2350) the chip has a hardware SHA-256 block. A per-request MAC (HMAC-SHA-256 truncated to 8 bytes over the header and payload, keyed by the shared secret, with a per-boot nonce from a DISCOVER or HELLO reply) adds integrity and replay protection without encryption. It needs RP2350-only code and a different path on RP2040. Not recommended for the first version. (BEL for the accelerator, EST for the design)

### 9.3 What an unauthenticated LAN control port exposes

The vendor protocol is the whole device. Anyone on the same network, or anyone on a WPA2 network who knows the shared passphrase, could do all of these.

- Change any audio setting: filters, volume, mute, routing, loudness, limiter. Destroy a speaker with a bad crossover or boost. This is a physical risk for tweeters and subwoofers.
- Switch the input source, which interrupts playback.
- Save, delete or overwrite user presets and the stored configuration. Each flash write also causes the 45 ms blackout and the output restart.
- Factory reset the device.
- Reboot it into the USB bootloader. That is a denial of service until a power cycle. (`SYS.ENTER_BOOTLOADER` is allowed on UART and I2C today.)
- Remap pins and the clock configuration. Wrong settings can leave outputs silent.
- Read the whole state with one GET. Not secret, but it is a privacy leak.
- Amplification. A 16-byte request for `STORE.ALL_PARAMS` produces a 6292-byte reply, a factor of nearly 400. With a spoofed source address the device becomes a reflector against another LAN host. The risk needs a local attacker. Cap replies to unauthenticated peers.
- Wi-Fi credentials. The device stores them in flash in plain form. A read command for them must never exist.
- Firmware update. Not reachable over UDP unless a command is added. Keep it USB-only.

A WPA2 network does not fix this. Every device that knows the passphrase can decrypt every other device's traffic. WPA2 only keeps outsiders away. The token adds a second layer against other devices on the network.

## 10. Where the plan is wrong or optimistic

Numbers match the section where the evidence sits.

1. **Plan 4.1, "no ARP cache, and the radio answers ARP itself if the blob supports it."** The blob has the ARP offload tag (BLOB, `aoe`), so the engine exists. But the offload is a station-only feature in the Linux driver, and its iovars are unconfirmed on this chip. The host reply is needed anyway, certainly in AP mode. The no-cache scheme is sound for replies, but unsolicited sends (notifications) need a stored MAC refreshed by receive (5.2). The plan should say that.
2. **Plan 4.3 and 3, the 512-byte buffer.** A DHCP reply that is allowed to reach 576 bytes of DHCP data is 618 bytes on the wire (5.3). The bus driver must either parse DHCP options from a second read, or use a larger buffer during DHCP, or limit the option list it asks for. Also, the bus driver must be able to discard a large frame (an mDNS response from another device, up to the MTU) without a buffer. That is easy but it must be a stated requirement.
3. **Plan 4.1, mDNS responder.** The plan omits IGMP membership and the `mcast_list` entry. Without both, queries do not arrive on many Wi-Fi networks (5.7, 5.8). It also omits goodbye packets, which the plan's own AirPlay deselect behaviour needs (5.7).
4. **Plan 4.2, setup network.** The plan lists a DHCP server, a DNS catch-all and a form. It omits what makes the pop-up actually appear: HTTP redirect behaviour for four OSes, RST on closed TCP ports, a short DNS TTL, NODATA for AAAA and HTTPS queries (5.6, 7). It also underplays that the DNS catch-all needs DHCP option 6 to be used at all.
5. **Plan 4.2, "AP and station never run together."** This is a policy choice, not a chip limit. The firmware supports concurrent mode (`apsta` = 1 at init, SDK). The plan's wording suggests a limit. The real limit is a shared channel (2.3).
6. **Plan 4.3, chunking "through the existing transient region".** The existing chunk command is USB-only and its session code is tied to the USB owner (8.7). Wi-Fi needs a new owner class and its own session rules. Also SET chunks have to be strictly in order, and UDP duplicates need handling.
7. **Plan 4.3, "paged vendor command per datagram".** Fine, but external transports cap SET payloads at 64 bytes and non-bulk GET replies at 256 bytes today (8.1). A 500-byte UDP datagram does not raise those caps. They come from the dispatcher.
8. **Plan 4.5, token as "a cheap later addition".** It is cheap enough to build in now, and adding a header field later is a wire change. Also the plan omits the allow-list (bootloader, pin, clock, credential commands), the amplification risk, and write-only secrets (9).
9. **Plan 3, "Servicing: polled from Core 0 main loop".** Station bring-up has about 400 to 500 ms of mandatory waits and several 2 to 3 ms waits, plus a join that takes seconds (1.3). It must be written as a non-blocking state machine. Blocking waits would starve the audio producer.
10. **Plan 4.1, power save.** The plan never mentions it. The SDK default is PM2, which adds 100 ms class latency and delays multicast, which hurts both mDNS and control. Use PM0 (4).
11. **Plan 4.1, TCP "advertises a tiny window".** A window of one segment with stop-and-wait collides with delayed ACKs and makes a 3 KB page take seconds (6.5). Send two segments per round trip.
12. **Plan 4.1 and 4.2, TCP "a few connections".** Chrome and Safari fill slots with idle speculative connections. The plan needs an idle timeout and an eviction rule (6.6).
13. **Plan 3, "SPI clock follows the selectable system clock".** Not my topic, but one Wi-Fi consequence. A flash blackout or a clock change stops host polling. TCP and DHCP timers tolerate 45 ms. A clock change mid-join may disturb the SPI divider. The join state machine should hold during `sys_clk` changes. (EST)
14. **Plan 10, licensing.** The cyw43-driver licence is personal and non-commercial only. This matters if the project is ever distributed commercially. Reading the SDK for behaviour is fine. Copying its code is not. State this in the licensing section (0).

## 11. Open risks and bench checks

| Risk | Check |
|---|---|
| iovar spellings for `arp_ol`, `arpoe`, `arp_hostip`, `pkt_filter_*`, `allmulti` are not confirmed on this blob | Issue a GET of each at bring-up and log the status |
| Which `country` codes the minimal CLM supports | Set several countries and read back; list the ones that fail |
| AP client limit, `maxassoc` value | GET it and log it |
| ASSOC_IND and DISASSOC_IND carry the client MAC on interface 1 | Join a phone to the setup AP and dump events |
| Wrong-passphrase signature on WPA2 and SAE | Join with a bad key against a router; record the event sequence |
| SDK AP recipe vs EMB recipe on this firmware | Bring up the AP both ways; verify beacons, DHCP and PM0 behaviour |
| iOS pop-up on a 302 vs a direct 200 | Test iOS, macOS, Android and Windows against the portal |
| Delayed-ACK behaviour with two-segment send | Time a 3 KB page on each client OS |
| IGMP snooping on the user's AP | Check mDNS survives 10 minutes without IGMP, then with it |
| PM0 power draw and module temperature at 480 MHz | Measure |
| DHCP reply size on real routers | Capture replies from a few routers and check the options fit |
| Wi-Fi and Bluetooth coexistence in PM0 | Bench check beside BLE (plan section 11 item 4) |

## 12. Sources

- Pico SDK 2.2.0 cyw43-driver: `cyw43_ll.c`, `cyw43_ll.h`, `cyw43_ctrl.c`, `cyw43.h`, `cyw43_lwip.c`, `cyw43_country.h`, `firmware/w43439A0_7_95_49_00_combined.h`, at `/Users/weeblabs/.pico-sdk/sdk/2.2.0/lib/cyw43-driver`.
- Embassy `cyw43`: `https://github.com/embassy-rs/embassy` (`cyw43/src/control.rs`, `consts.rs`, `events.rs`, and `cyw43-firmware/`), main branch, fetched 2026-12-03.
- Linux `brcmfmac`: `https://github.com/torvalds/linux` (`drivers/net/wireless/broadcom/brcm80211/brcmfmac/core.c`, `fwil_types.h`), fetched 2026-12-03.
- WEB: Infineon community thread on the CYW43439 low-power Wi-Fi (`https://community.infineon.com/t5/AIROC-Wi-Fi-and-Wi-Fi-Bluetooth/Low-Power-Wifi-CYW43439/td-p/725226`), pico-usb-wifi project page, SANS ISC captive portal diary (`https://isc.sans.edu/diary/33172`), Purple captive portal detection guide (`https://www.purple.ai/en-us/blogs/captive-portal-detection`).
- RFCs: 768, 791, 792, 826, 1035, 1071, 1122, 2131, 2132, 2236, 3376, 3927, 5227, 5681, 6335, 6528, 6762, 6763, 6891, 7323, 8908, 8910, 9293.
- Repo: `Documentation/Features/wifi_bluetooth_plan.md`, `Documentation/Features/control_interfaces_spec.md`, `Documentation/Features/bulk_params_chunking.md`, `Documentation/Features/notification_protocol_v2_spec.md`, `Documentation/current_architecture.md` ("External Control Interfaces"), `firmware/DSPi/vendor/vc_bulk.c`.
- Scratch analysis (not part of the repo): the firmware image was converted to binary and scanned for strings in the session scratchpad.
