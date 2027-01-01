#!/usr/bin/env python3
"""Sends one output pair to Bluetooth headphones (RADIO.BT_SOURCE, builds with DSPI_BT_SOURCE).

  bt_source.py send [PAIR]           PAIR 1 to 4 (outputs 1/2, 3/4, 5/6, 7/8); turns Bluetooth on, stored
  bt_source.py receive               Bluetooth is an input again, stored
  bt_source.py pair PAIR             another pair, the link stays
  bt_source.py scan [seconds]        lists audio devices in range
  bt_source.py connect [ADDR] [--pair]   without ADDR: the stored headphones; --pair: pair afresh
  bt_source.py disconnect | forget   forget: the stored headphones only, phones stay
  bt_source.py config | status | watch [seconds] | clear
"""
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.dspi_test.device import DspiDevice  # noqa: E402

CMD, WL_SOURCES = 0x0D60, 0x0D49
PHASES = "- PAGE CANCEL AUTH NEXT L2SIG DISCOVER CAPS SETCONF OPEN L2MEDIA WAIT START SUSPEND RECONF".split()
AV = "IDLE CONFIGURED OPEN STREAMING".split()
ERR = "- CMD KEY_SIZE SECURITY PAIRING QUEUE L2CAP AVDTP PAGE AVRCP".split()
FLAGS = "on ready connected encrypted streaming scanning connecting audio".split()


def mac(b):
    return ":".join(f"{x:02X}" for x in b)


def config(d):
    b = d.pget(CMD, 9, 64)
    return dict(send=b[0], pair=b[1], queued=b[2] & 1, bonded=b[2] >> 1 & 1, on=b[2] >> 2 & 1, addr=mac(b[4:10]))


def configure(d, send, pair):
    d.pset(CMD, bytes([1, send, pair]))
    if send:   # Bluetooth on and connectable; the row's other bits stay as they are
        now = d.pget(WL_SOURCES, 0, 16)[4]
        if now & 5 != 5:
            d.pset(WL_SOURCES, bytes([0, now | 5]))
    for _ in range(30):
        time.sleep(0.1)
        c = config(d)
        if not c["queued"] and (c["send"], c["pair"]) == (send, pair):
            return show_config(c)
    sys.exit("the setting was not taken over within 3 s")


def show_config(c):
    print(f"{'send' if c['send'] else 'receive'}, pair {c['pair'] + 1} (outputs {2 * c['pair'] + 1}/{2 * c['pair'] + 2}), "
          f"Bluetooth {'on' if c['on'] else 'off'}, headphones {c['addr'] if c['bonded'] else 'none'}")


def status(d):
    b = d.pget(CMD, 0, 64)
    s = dict(flags=b[0], phase=b[1], av=b[2], err=b[3], err_status=b[4], disc=b[5], n=b[14], fpp=b[15])
    s["peer"], s["sbc"] = mac(b[8:14]), b[16:20].hex()
    (s["err_op"],) = struct.unpack_from("<H", b, 6)
    s.update(zip("flen rmtu packets frames skipped silent backlog last worst permille pair rssi acl rate starts qfull cmdfail".split(),
                 struct.unpack_from("<HHIIIIHHHHBbHIHHH", b, 20)))
    return s


def ready(d):   # the radio restarts at a change of direction and takes no command until it is up
    for _ in range(50):
        if status(d)["flags"] & 2:
            return
        time.sleep(0.1)
    sys.exit("not sending: bt_source.py send first")


def show(s):
    f = [n for i, n in enumerate(FLAGS) if s["flags"] >> i & 1]
    print(f"{' '.join(f) or 'not sending'} | peer {s['peer']} rssi {s['rssi']} | {AV[s['av']]} phase {PHASES[s['phase']]} "
          f"starts {s['starts']} | err {ERR[s['err']]} 0x{s['err_status']:02X} op 0x{s['err_op']:04X} disc 0x{s['disc']:02X}")
    if s["flags"] & 16:
        print(f"  pair {s['pair'] + 1}, {s['rate']} Hz sbc {s['sbc']} {s['fpp']}x{s['flen']} B, mtu {s['rmtu']} acl {s['acl']} | "
              f"packets {s['packets']} frames {s['frames']} (silence {s['silent']}) skipped {s['skipped']} "
              f"backlog max {s['backlog']} ms | encode {s['last']} us, worst {s['worst']} us, core 0 {s['permille'] / 10:.1f} %")


def main():
    a = sys.argv[1:]
    if not a:
        sys.exit(__doc__)
    op, r = a[0], [x for x in a[1:] if not x.startswith("--")]
    pair = int(r[0]) - 1 if op in ("send", "pair") and r else None
    if pair is not None and not 0 <= pair <= 3 or op == "pair" and pair is None:
        sys.exit("PAIR is 1 to 4")
    d = DspiDevice()
    if op in ("send", "receive", "pair"):
        c = config(d)
        configure(d, {"send": 1, "receive": 0, "pair": c["send"]}[op], c["pair"] if pair is None else pair)
    elif op == "scan":
        ready(d)
        sec = float(r[0]) if r else 10
        d.pset(CMD, bytes([2, max(1, min(30, round(sec / 1.28)))]))
        time.sleep(sec + 1)
        for i in range(1, status(d)["n"] + 1):
            b = d.pget(CMD, i, 64)
            print(mac(b[2:8]), f"{struct.unpack('b', b[1:2])[0]:4d} dBm  class {b[8:11].hex()}  {b[12:44].split(bytes(1))[0].decode(errors='replace')}")
    elif op == "connect":
        addr = bytes.fromhex(r[0].replace(":", "")) if r else bytes(6)
        if len(addr) != 6:
            sys.exit("ADDR is six bytes, like 12:34:56:78:9A:BC")
        ready(d)
        d.pset(CMD, b"\x03" + addr + bytes(["--pair" in a]))
    elif op in ("disconnect", "forget", "clear"):
        d.pset(CMD, bytes([{"disconnect": 4, "forget": 5, "clear": 6}[op]]))
    elif op == "watch":
        for _ in range(int(r[0]) if r else 10):
            show(status(d))
            time.sleep(1)
    elif op == "config":
        show_config(config(d))
    elif op == "status":
        show(status(d))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
