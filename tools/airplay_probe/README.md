# AirPlay pacing probe

This is Phase E of the Wi-Fi and Bluetooth plan. It runs before any AirPlay code exists in the firmware.

## What it decides

An AirPlay 1 (RAOP) sender may send audio in real time, or it may send a burst of seconds of audio at the start and then pace itself. DSPi's receive ring holds about 75 to 141 ms. Real-time pacing fits. A 2 s burst does not, and a ring big enough for it would need about 200 KB.

The tools measure the lead, which is how many seconds of audio the receiver has been given beyond the time that has elapsed. AirPlay stays in scope if the lead never exceeds 100 ms after the first 100 ms of every segment (a segment is one play, resume or track skip). Otherwise decision D6 in the plan applies and AirPlay is dropped or re-scoped.

The same test also checks that current iOS still lists an AirPlay 1 receiver, which only you can observe.

## Files

- `raop_stub.py` is a stand-in AirPlay 1 receiver for the Mac. It advertises itself, answers the sender, timestamps every audio packet on arrival and writes a pcap per session. It never decrypts or plays the audio. Standard library only, no sudo.
- `raop_pacing.py` analyses a pcap or pcapng capture. The stub runs it for you.
- `make_test_pcap.py`, `test_raop_pacing.py` and `test_raop_stub.py` are the host tests.

## Primary procedure: the stand-in receiver

### The key file

The sender only connects if the receiver proves it holds the well-known AirPort Express private key. The key is committed at `firmware/DSPi/radio/airplay_key.pem` (the owner's decision), and the stub reads it from there by default. `--key` points at another file. If the file is missing the stub stops with a clear error.

### Run

```
python3 -I tools/airplay_probe/raop_stub.py
```

It prints the receiver name (`DSPi Probe`), its RTSP port (the first free one from 5100, never 5000 or 7000, which macOS's own AirPlay Receiver uses), the Mac's address and the output directory. The first time, macOS may ask whether Python may accept incoming connections. Click Allow, or the iPhone will list the receiver but fail to connect.

### On the iPhone

1. Open Control Center or the Music app's AirPlay button and note whether `DSPi Probe` appears. Pick it.
2. Play music for 60 s.
3. Pause for 10 s.
4. Resume.
5. Skip to the next track.
6. Stop, or pick the iPhone itself as the output.
7. Press Ctrl-C in the terminal.

If you have a Mac with the Music app, repeat from it. Each run writes to its own subdirectory.

### IPv4-only mode

```
python3 -I tools/airplay_probe/raop_stub.py --ipv4-only
```

This proves a phone will list and connect to a receiver that is reachable over IPv4 only, as the firmware is. The stub advertises `DSPi Probe v4` by proxy registration at the host `dspi-probe-v4.local` with an A record and no AAAA record, and binds IPv4 sockets only. The banner, each connection line and `summary.json` state the address family.

On the iPhone, pick `DSPi Probe v4` (not `DSPi Probe`), play for 30 s, stop, then press Ctrl-C in the terminal. Every connection should log `[IPv4]`. Send back the printed output and whether the receiver was listed and played.

### Stage 0: how long iOS waits, and what it checks

These four runs answer the questions in `Documentation/Features/wifi_bluetooth/airplay_plan.md` ("Stage 0 detail") before the firmware does any RSA. Each one is a normal listening session: pick `DSPi Probe` on the iPhone, play for 30 s, pause for 5 s, resume, play 10 s more, stop, then press Ctrl-C. Run them one at a time.

```
python3 -I tools/airplay_probe/raop_stub.py --options-delay 1.5
python3 -I tools/airplay_probe/raop_stub.py --announce-delay 1.5
python3 -I tools/airplay_probe/raop_stub.py --bad-response
python3 -I tools/airplay_probe/raop_stub.py --txt md=0
```

- `--options-delay 1.5` holds every reply that carries an Apple-Response for 1.5 s, as long as the RP2040 needs to sign (measured 1.40 to 1.53 s on the Pico W, 2026-12-04). The connection stays open and the reply is correct, only late.
- `--announce-delay 1.5` holds the ANNOUNCE reply for 1.5 s, as long as the RP2040 needs to unwrap the AES key.
- `--bad-response` answers the challenge with a well-formed signature over the wrong message. If iOS still plays, the firmware can skip signing.
- `--txt md=0` advertises no metadata support. Watch whether the transcript still shows large `SET_PARAMETER` bodies (JPEG artwork).

The banner repeats the stage 0 settings, the log shows `holding the reply` for each held reply, and `summary.json` records them under `receiver`. For each run send back whether the receiver was listed, whether playback started, whether it resumed after the pause, and the printed output. If a run fails, try once more with half the delay (0.75) and say so.

### What it prints

- One line per RTSP request, for example `RTSP ANNOUNCE ... codec=96 AppleLossless ... rsaaeskey=yes`.
- While audio flows, one status line per second with packet count, packets in the last second (about 125), sync and resend counts, the lead right now, and the worst lead so far after the first 100 ms of each segment.
- When a session ends, the full `raop_pacing.py` report ending in `VERDICT: PASS` or `VERDICT: FAIL`.
- On exit, one verdict per session. The exit code is 0 if every session passed, 1 if any failed and 2 if no usable audio arrived.

### Output files

The output directory holds `session-NN.pcap` (one per session, packet headers only, no audio), `rtsp_transcript.txt` (every request and reply with timestamps; the AES key fields are not logged) and `summary.json` (sender, user agent, segments, payload sizes, packet rate, lead statistics, timing round trip). They contain network addresses. Do not commit them.

To re-analyse a session, run `python3 -I tools/airplay_probe/raop_pacing.py <dir>/session-01.pcap`.

### What to send back

- The full printed output.
- `summary.json`.
- The iOS and macOS versions.
- Whether `DSPi Probe` appeared in the AirPlay list, and whether playback started.
- If it was listed but never connected, `rtsp_transcript.txt` as well.

### Options

- `--name` changes the name in the AirPlay list.
- `--port` picks the RTSP port.
- `--out` picks the output directory.
- `--key` points at the key file (default: the repo key).
- `--options-delay S`, `--announce-delay S` and `--bad-response` are the stage 0 options above.
- `--iface` or `--ip` sets the receiver address if it cannot be found automatically. `--ip` also overrides the address signed in the Apple-Response.
- `--no-timing` stops the receiver from sending timing requests to the sender.
- `--latency` sets the Audio-Latency in the RECORD reply (default 11025 frames, as shairport-sync).
- `--txt KEY=VALUE` overrides a TXT record, and `--txt KEY=` removes one.
- `--duration` stops after that many seconds.
- `--ipv4-only` selects the IPv4-only mode above, with its own default name and hardware address.
- `--no-advertise` skips the mDNS registration. The tests use it.

### What was assumed

If the iPhone does not list the receiver or will not connect, these are the likely causes.

- TXT records. The research names the keys and recommends `et=0,1`, `cn=0,1`, `md=0,1,2` and `tp=UDP`. The rest (`ek`, `sm`, `sv`, `vs=105.1`, `vn=65537`, `da`, `sf=0x4`, `fv`, `am`) follow the classic shairport-sync record from memory and were not re-read. Try `--txt` changes before editing code.
- Timing. The receiver sends timing requests (0.3 s three times, then every 3 s) as shairport-sync does, and answers any the sender sends. The research says DSPi will not need them. Whether a sender drops a receiver that sends none is unknown, so try `--no-timing` once to find out.
- Unknown requests. `POST /feedback` gets 200, other unknown methods get 501.

## Fallback procedure: shairport-sync and tcpdump

Use this if the stand-in receiver will not connect.

1. Install an AirPlay 1 (classic) build of shairport-sync yourself. Be careful with a Homebrew build, which may be AirPlay 2 and would make this test meaningless. Check the version banner it prints at startup. If the capture contains no UDP packets with RTP payload type 96, you have probably captured AirPlay 2.
2. Start shairport-sync on the Mac.
3. Find the interface name with `route get default | grep interface`. It is usually `en0` for Wi-Fi.
4. Find the phone's address in Settings, Wi-Fi, the network's info button, IP Address.
5. Run `sudo tcpdump -i en0 -w raop_ios.pcap host <iphone-ip>` and leave it running.
6. Do the iPhone listening script above.
7. Press Ctrl-C to stop the capture, then run `python3 -I tools/airplay_probe/raop_pacing.py raop_ios.pcap`.

`raop_pacing.py` options.
- `--src <ip>` selects the sender address if more than one flow is present.
- `--port <n>` selects the receiver's audio UDP port.
- `--csv out.csv` writes time and lead for each packet so you can plot it.

pcapng files are read directly. The exit code is 0 for pass, 1 for fail and 2 for unusable input.

## Reading the report

- The audio flow line shows which UDP flow was picked (the one with the most payload type 96 packets).
- Max lead after the first 100 ms is the number the verdict uses. A paced sender shows a few milliseconds. A burst sender shows seconds.
- Segments lists each play, resume or skip with the reason it began (start, marker bit, gap over 1 s, or timestamp jump). Each should show a small lead of its own.
- Retransmissions counts resend packets on the control port. They are excluded from the lead.
- Sequence gaps and reordered packets show how lossy the link was.
- The steady packet rate should be near 125.28 packets per second (352 frames at 44.1 kHz).
