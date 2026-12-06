#!/usr/bin/env python3
"""Wi-Fi settings for a DSPi radio build over USB (RADIO page). The passphrase is typed at a
getpass prompt and goes to the device only; it is never printed, logged or taken from argv.
Run with /Users/weeblabs/venv/bin/python. Modes: join (default), --status, --forget, --enable.
"""
from __future__ import annotations

import argparse
import getpass
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.dspi_test.device import (Disconnected, DspiDevice, PagedStall, ProtocolError,  # noqa: E402
                                    Stall, Timeout)

WIFI_SSID, WIFI_PASSPHRASE, WIFI_COUNTRY, WIFI_COMMIT = 0x0D20, 0x0D21, 0x0D22, 0x0D23
WIFI_FORGET, WIFI_STATUS, WIFI_ENABLE = 0x0D24, 0x0D25, 0x0D26

STATES = "OFF WAIT_RADIO JOINING JOINED RETRY_WAIT FAILED".split()
REASONS = ("NONE NOT_FOUND AUTH_FAILED HANDSHAKE JOIN_FAILED TIMEOUT LINK_LOST IOCTL BAD_CONFIG "
           "RADIO").split()
SECURITY = {"auto": 0, "open": 1, "wpa2": 2, "wpa3": 3, "wpa2-wpa3": 4}
SEC_NAMES = {v: k for k, v in SECURITY.items()}
ST_JOINED, ST_FAILED = 3, 5


def name_of(table, i):
    return table[i] if i < len(table) else f"?{i}"


def get_wifi(dev):
    r = dev.pget(WIFI_STATUS, length=40)
    st, reason, sec, flags, rssi, ch = struct.unpack_from("<BBBBbB", r, 0)
    attempts, joins, losses, auth_fails, _ = struct.unpack_from("<HHHBB", r, 12)
    join_ms, last_status, in_state_ms, next_ms = struct.unpack_from("<IiII", r, 20)
    ev_type, ev_status, ev_reason = struct.unpack_from("<BBH", r, 36)
    return dict(state=st, reason=reason, security=sec, flags=flags, rssi=rssi, channel=ch,
                bssid=bytes(r[6:12]), attempts=attempts, joins=joins, losses=losses, auth_fails=auth_fails,
                join_ms=join_ms, last_status=last_status, in_state_ms=in_state_ms, next_ms=next_ms,
                ev_type=ev_type, ev_status=ev_status, ev_reason=ev_reason)


def get_ssid(dev):
    r = dev.pget(WIFI_SSID, length=33)
    return bytes(r[1:1 + min(r[0], 32)])


def get_country(dev):
    r = dev.pget(WIFI_COUNTRY, length=6)
    return r[0:2].decode("ascii", "replace"), r[2:4].decode("ascii", "replace"), r[4]


def fmt_wifi(w, ssid=None):
    f = w["flags"]
    lines = [f"state      {name_of(STATES, w['state'])}, reason {name_of(REASONS, w['reason'])}, "
             f"in state {w['in_state_ms'] / 1000:.1f} s"
             + (f", next attempt in {w['next_ms'] / 1000:.1f} s" if w["next_ms"] else "")]
    stored = "none" if not f & 1 else (f"'{ssid.decode('utf-8', 'replace')}'" if ssid is not None else "yes")
    lines.append(f"network    {stored}, security {SEC_NAMES.get(w['security'], w['security'])}, "
                 f"key stored {'yes' if f & 0x10 else 'no'}, Wi-Fi {'enabled' if f & 2 else 'disabled'}"
                 f"{', WRITE PENDING' if f & 4 else ''}{', stage open' if f & 8 else ''}")
    if w["state"] == ST_JOINED:
        lines.append(f"link       RSSI {w['rssi']} dBm, channel {w['channel']}, BSSID {w['bssid'].hex(':')}, "
                     f"joined in {w['join_ms']} ms")
    lines.append(f"counters   attempts {w['attempts']}, joins {w['joins']}, losses {w['losses']}, "
                 f"auth failures in a row {w['auth_fails']}, last status {w['last_status']}, "
                 f"last event {w['ev_type']} status {w['ev_status']} reason {w['ev_reason']}")
    return "\n".join(lines)


def cmd_status(dev):
    stored, used, cflags = get_country(dev)
    print(fmt_wifi(get_wifi(dev), get_ssid(dev)))
    print(f"country    stored {stored}, in use {used}"
          f"{' (the radio refused the stored code)' if cflags & 1 else ''}")
    return 0


def wait_write(dev, timeout_s=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            if not get_wifi(dev)["flags"] & 4:
                return True
        except (Stall, Timeout):
            pass
        time.sleep(0.1)
    return False


def cmd_join(dev, a):
    ssid = a.ssid if a.ssid is not None else input("SSID: ")
    raw = ssid.encode("utf-8")
    if not 1 <= len(raw) <= 32:
        sys.exit("the SSID must be 1 to 32 bytes")
    key = b""
    if a.security != "open":
        key = getpass.getpass("Passphrase (blank for an open network): ").encode("utf-8")
        if key and not (8 <= len(key) <= 63 or len(key) == 64):
            sys.exit("a passphrase is 8 to 63 characters, or 64 hex digits")
    sec = SECURITY[a.security]
    if not key and sec not in (0, 1):
        sys.exit(f"{a.security} needs a passphrase")
    if a.country:
        dev.pset(WIFI_COUNTRY, a.country.upper().encode("ascii"))
        if not wait_write(dev):
            sys.exit("the country write did not finish")
    dev.pset(WIFI_SSID, raw)
    if key:
        dev.pset(WIFI_PASSPHRASE, key[:32], addr=0)
        if len(key) > 32:
            dev.pset(WIFI_PASSPHRASE, key[32:], addr=1)
    key = None
    dev.pset(WIFI_COMMIT, bytes([sec]))
    # The status reply reuses the control endpoint buffer the passphrase went through.
    get_wifi(dev)
    if not wait_write(dev):
        sys.exit("the settings write did not finish")
    print(f"stored '{ssid}'; waiting up to {a.timeout:.0f} s for the join")
    t0, last = time.monotonic(), None
    while time.monotonic() - t0 < a.timeout:
        w = get_wifi(dev)
        key_now = (w["state"], w["reason"])
        if key_now != last:
            print(f"  {time.monotonic() - t0:5.1f} s  {name_of(STATES, w['state'])} "
                  f"{name_of(REASONS, w['reason'])}")
            last = key_now
        if w["state"] in (ST_JOINED, ST_FAILED):
            break
        time.sleep(0.25)
    if w["state"] == ST_JOINED:
        time.sleep(3.0)   # the first RSSI and channel queries follow the join
    cmd_status(dev)
    return 0 if get_wifi(dev)["state"] == ST_JOINED else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--ssid", help="network name (prompted when absent); the passphrase is always prompted")
    ap.add_argument("--security", choices=sorted(SECURITY), default="auto")
    ap.add_argument("--country", help="two-letter country code, stored before joining (restarts the radio)")
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--status", action="store_true")
    ap.add_argument("--forget", choices=["wifi", "all", "bt"], help="bt: every Bluetooth pairing, nothing else")
    ap.add_argument("--enable", type=int, choices=[0, 1])
    a = ap.parse_args(argv)
    try:
        dev = DspiDevice()
        if a.status:
            return cmd_status(dev)
        if a.forget:
            dev.pset(WIFI_FORGET, bytes([{"wifi": 0, "all": 1, "bt": 2}[a.forget]]))
            wait_write(dev)
            return cmd_status(dev)
        if a.enable is not None:
            dev.pset(WIFI_ENABLE, bytes([a.enable]))
            wait_write(dev)
            return cmd_status(dev)
        return cmd_join(dev, a)
    except Disconnected as e:
        sys.exit(f"no device: {e}")
    except ProtocolError as e:
        sys.exit(f"protocol error: {e}")
    except PagedStall as e:
        sys.exit(f"command refused: {e}")
    except (Stall, Timeout) as e:
        sys.exit(f"transfer failed: {e}")


if __name__ == "__main__":
    sys.exit(main())
