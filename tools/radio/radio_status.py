#!/usr/bin/env python3
"""Status and bench tests for the CYW43439 radio over the paged vendor protocol (RADIO, DIAG pages).
Run with /Users/weeblabs/venv/bin/python; DIAG tests need a bench build. See --help for modes.
"""
from __future__ import annotations

import argparse
import random
import statistics
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.dspi_test.device import (Disconnected, DspiDevice, PagedStall, ProtocolError,  # noqa: E402
                                    Stall, Timeout)
from tools.radio.wifi_setup import (REASONS, STATES, WIFI_COMMIT, WIFI_ENABLE,  # noqa: E402
                                    WIFI_FORGET, WIFI_PASSPHRASE, WIFI_SSID, fmt_wifi, get_country, get_ssid,
                                    get_wifi, wait_write)

# Numeric ids (page << 8 | cmd) so the tool works before dspi_commands.json is regenerated.
RADIO_STATUS, RADIO_FW_VERSION, RADIO_BUS_STATS, RADIO_RESTART = 0x0D10, 0x0D11, 0x0D12, 0x0D13
RADIO_PRESENCE = 0x0D14
RADIO_BT_STATUS = 0x0D50
RADIO_WIFI_SCAN, RADIO_WIFI_SCAN_RESULTS = 0x0D27, 0x0D28
SCAN_STATES = "IDLE WAITING RUNNING DONE FAILED".split()
SCAN_SEC = ((0x02, "WPA"), (0x04, "WPA2"), (0x08, "WPA3"), (0x10, "802.1X"))
SCAN_CIPHER = ((0x01, "TKIP"), (0x02, "AES"))
DIAG_BUS_PAUSE, DIAG_UPLOAD_VERIFY, DIAG_BT_SNOOP, DIAG_USB_HEALTH = 0xF070, 0xF071, 0xF072, 0xF074
DIAG_USB_EP0_STATE = 0xF07D
DIAG_BT_INJECT = 0xF07E
DIAG_BT_PROF = 0xF07F
DIAG_BT_HEADROOM = 0xF080
DIAG_RADIO_COUNTRY = 0xF089   # bench: the regulatory domain in use (--country)
DIAG_RADIO_CTRL, DIAG_POLL_PEAKS, DIAG_NET_RENEW = 0xF075, 0xF076, 0xF077
RADIO_NET_STATUS = 0x0D30
RADIO_MDNS_STATUS = 0x0D31
RADIO_AIRPLAY_STATUS, RADIO_AIRPLAY_STREAM = 0x0D44, 0x0D45
RADIO_WL_SOURCES = 0x0D49   # the Bluetooth and AirPlay settings since BT_CONFIG and AIRPLAY_CONFIG retired
WL_BT, WL_AIRPLAY, WL_VBAN = 0, 1, 2   # RADIO.WL_SOURCES row indices
RADIO_VBAN_STATUS, RADIO_VBAN_NAME = 0x0D4A, 0x0D4B
RADIO_BT_AUDIO_STATUS, RADIO_BT_REMOTE, RADIO_BT_NOW_PLAYING = 0x0D54, 0x0D56, 0x0D57   # 0x0D55 retired
RADIO_BT_AAC_STATUS, RADIO_BT_AAC_CONFIG = 0x0D58, 0x0D59   # DSPI_BT_AAC builds only
RADIO_CTRL_CONFIG = 0x0D40
RADIO_BLE_STATUS = 0x0D48
INPUT_SOURCES = 0x0313   # u16 valid mask, u16 selectable mask (bit n = input source n)
DIAG_PATH_PROF = 0xF07B
AP_STATES = "IDLE CONNECTED ANNOUNCED SETUP RECORD".split()
AP_ERRORS = "NONE REQUEST METHOD STATE CHALLENGE KEY UNWRAP TX BT_STREAMING FORMAT".split()
AP_FLAGS = ((0x01, "on"), (0x02, "leased"), (0x04, "lent"), (0x08, "key"), (0x10, "advertised"),
            (0x20, "not-input"), (0x40, "bt-streaming"))
# From byte 92 (stage 7): AirPlay as the input, and its playout (radio/ap_play.h AP_PL_*).
AP_IN_FLAGS = ((0x01, "input"), (0x02, "locked"), (0x04, "stream"), (0x08, "alac-ok"), (0x10, "selectable"),
               (0x20, "settling"))
AP_PL_STATES = "IDLE TIMING RUNNING FADING HELD".split()
AP_PL_FIELDS = ("trim_x100 err_us resyncs dry skips bad late units unit_us unit_worst_us pull_worst_us fill_min "
                "windows stage_frames play_off").split()
AP_FIELDS = ("packets bytes gaps reorder largest max_gap_us hist worst_late_us sign_us unwrap_us connect_us "
             "proofs_ok proofs_bad requests bad sessions flushes control timing foreign volume_cdb discarded "
             "job_worst_us refused lease_bytes lent_bytes since_ms").split()
MDNS_STATES = "OFF JOIN PROBE ANNOUNCE ON BYE".split()
MDNS_RECORDS = "A NSEC(host) PTR SRV TXT NSEC(instance) PTR(meta)".split()
MDNS_COUNTERS = ("queries answered responses legacy known limited probes conflicts malformed igmp_queries "
                 "igmp_reports tx_lost").split()
DHCP_STATES = "OFF SELECTING REQUESTING PROBING BOUND RENEWING REBINDING DECLINED".split()
DHCP_BOUND = 4
STORE_FACTORY_RESET = 0x0230
SYS_DEVICE_NAME = 0x0124
RADIO_PAGE, DIAG_PAGE = 0x0D, 0xF0

ST_OFF, ST_BOOTING, ST_UP, ST_ERROR = range(4)
STATE_NAMES = ["OFF", "BOOTING", "UP", "ERROR"]
ERROR_NAMES = ("NONE NO_PATTERN TEST_RW BUS_CONFIG F1_RW ALP_TIMEOUT CHIP_ID CORE_RESET UPLOAD CORE_UP "
               "HT_TIMEOUT F2_TIMEOUT IOCTL IOCTL_TIMEOUT CLM BUS NO_BLOB NO_RADIO").split()
STEP_NAMES = ("NONE POWER_OFF POWER_ON TEST_POLL TEST_RW BUS_CONFIG ALP_REQ ALP_WAIT CHIP_ID CORES_DOWN "
              "UPLOAD_FW VERIFY_FW UPLOAD_NVRAM CORE_UP HT_WAIT F2_WAIT CLOCK_SETUP CLM CLM_STATUS COUNTRY "
              "TUNE EVENTS WLC_UP PM MAC VERSION GPIO UP").split()
BT_STATE_NAMES = ["OFF", "BOOTING", "READY", "ERROR"]
BT_ERROR_NAMES = ("NONE NO_PATCH PATCH_FORMAT BUS FW_TIMEOUT NO_RING AWAKE_TIMEOUT HCI_TIMEOUT HCI RING").split()
BT_STEP_NAMES = ("NONE CHECK IRQ WAKE PATCH FW_READY RING AWAKE HOST_READY HCI READY").split()
HCI_ERROR_NAMES = ("NONE STATUS BDADDR HW_ERROR SHORT").split()
BT_READY = 2
# LMP feature bits recorded by the plan (Core Vol 2 Part C 3.3) and LE feature bits (Vol 6 Part B 4.6).
LMP_BITS = {25: "EDR 2M", 26: "EDR 3M", 39: "3-slot EDR", 40: "5-slot EDR", 38: "LE", 51: "SSP",
            57: "LE+BR/EDR controller"}
LE_BITS = {0: "LE encryption", 5: "LE data length extension", 8: "LE 2M PHY", 11: "LE coded PHY",
           12: "LE extended advertising"}
STAT_NAMES = ("transfers f2_in f2_out status_errors credit_stalls worst_poll_us worst_boot_step_us "
              "rx_discards ioctl_timeouts worst_boot_ms best_boot_ms events frame_errors").split()
CUMULATIVE = {0, 1, 2, 3, 4, 7, 8, 11, 12}


def name_of(table, i):
    return table[i] if i < len(table) else f"?{i}"


def get_status(dev):
    r = dev.pget(RADIO_STATUS, length=32)
    if len(r) < 32:
        raise ProtocolError(f"RADIO.STATUS returned {len(r)} bytes, expected 32")
    st, err, fail_step, step, boot_ms, chip, rev, flags = struct.unpack_from("<BBBBIHBB", r, 0)
    attempts, ups, detail, ioctl_status, up_ms = struct.unpack_from("<HHHiI", r, 18)
    return dict(state=st, error=err, fail_step=fail_step, step=step, boot_ms=boot_ms, chip=chip, rev=rev,
                flags=flags, mac=r[12:18], attempts=attempts, ups=ups, ioctl_status=ioctl_status,
                up_ms=up_ms, detail=detail)


def get_version(dev):
    return dev.pget(RADIO_FW_VERSION, length=80).split(b"\0")[0].decode("ascii", "replace").rstrip()


def get_bus_stats(dev):
    return list(struct.unpack("<13I", dev.pget(RADIO_BUS_STATS, length=52)))


def get_bt_status(dev):
    r = dev.pget(RADIO_BT_STATUS, length=92)
    if len(r) < 92:
        raise ProtocolError(f"RADIO.BT_STATUS returned {len(r)} bytes, expected 92")
    st, err, fail_step, step = r[0:4]
    hci_ver, lmp_ver = r[10], r[11]
    hci_rev, manuf, lmp_sub, acl_len, acl_num, le_len = struct.unpack_from("<6H", r, 12)
    le_num, sco_len, sco_num = r[24], r[25], struct.unpack_from("<H", r, 26)[0]
    patch_ms, start_ms, total_ms = struct.unpack_from("<HHI", r, 44)
    hw_err, faults, starts, readies, detail, opcode = struct.unpack_from("<6H", r, 52)
    events, cmds, base, worst_start, drops, worst_us = struct.unpack_from("<IIIHHI", r, 64)
    fw_ready_ms, hci_ms, irq_wakes, bus_errors = struct.unpack_from("<4H", r, 84)
    return dict(state=st, error=err, fail_step=fail_step, step=step, bd_addr=bytes(r[4:10]),
                hci_ver=hci_ver, lmp_ver=lmp_ver, hci_rev=hci_rev, manufacturer=manuf, lmp_subver=lmp_sub,
                acl_len=acl_len, acl_num=acl_num, le_len=le_len, le_num=le_num, sco_len=sco_len,
                sco_num=sco_num, features=int.from_bytes(r[28:36], "little"),
                le_features=int.from_bytes(r[36:44], "little"), patch_ms=patch_ms, start_ms=start_ms,
                total_ms=total_ms, hw_errors=hw_err, faults=faults, starts=starts, readies=readies,
                detail=detail, opcode=opcode, events=events, cmds=cmds, ring_base=base,
                worst_start_ms=worst_start, drops=drops, worst_us=worst_us, fw_ready_ms=fw_ready_ms,
                hci_ms=hci_ms, irq_wakes=irq_wakes, bus_errors=bus_errors)


def has_bt(dev):
    gets, _ = dev.paged_commands().get(RADIO_PAGE, (frozenset(), frozenset()))
    return (RADIO_BT_STATUS & 0xFF) in gets


def fmt_presence(dev):
    """The boot probe's verdict and GPIO 29 readings, or None on firmware without RADIO.PRESENCE."""
    gets, _ = dev.paged_commands().get(RADIO_PAGE, (frozenset(), frozenset()))
    if (RADIO_PRESENCE & 0xFF) not in gets:
        return None
    absent, idc, down, up, limit = struct.unpack("<BBHHH", dev.pget(RADIO_PRESENCE, length=8))
    volts = lambda n: f"{n} ({n * 3.3 / 4095:.2f} V)"
    # Byte 1 was 0 before the ID check existed, which reads as "not run".
    check = ("ID check not run" if not idc & 1 else
             "ID check: radio answered" if idc & 2 else "ID check: no answer")
    return (f"presence   {'NO RADIO FITTED' if absent else 'radio assumed present'}  GPIO 29 pull-down "
            f"{volts(down)}, pull-up {volts(up)}, threshold {volts(limit)}; {check}")


def mac_plus_one(mac):
    return bytes(mac[:5]) + bytes([(mac[5] + 1) & 0xFF])


def fmt_bt_detail(b):
    if b["error"] == 8:     # HCI: script error and HCI status
        return f"(hci {name_of(HCI_ERROR_NAMES, b['detail'] >> 8)}, status 0x{b['detail'] & 0xFF:02x}, " \
               f"opcode 0x{b['opcode']:04x})"
    if b["error"] == 7:
        return f"(opcode 0x{b['opcode']:04x})"
    return f"(detail 0x{b['detail']:04x})"


def fmt_bits(v, table):
    return ", ".join(f"{n} {'yes' if v >> bit & 1 else 'no'}" for bit, n in sorted(table.items()))


def fmt_bt(b, mac=None):
    addr = ":".join(f"{x:02x}" for x in b["bd_addr"])
    ok = "" if mac is None else ("  (= Wi-Fi MAC + 1)" if b["bd_addr"] == mac_plus_one(mac) else
                                 "  (NOT Wi-Fi MAC + 1)")
    lines = [f"bt state   {name_of(BT_STATE_NAMES, b['state'])}  error {name_of(BT_ERROR_NAMES, b['error'])}"
             f"  failing step {name_of(BT_STEP_NAMES, b['fail_step'])}  current step "
             f"{name_of(BT_STEP_NAMES, b['step'])}{'  ' + fmt_bt_detail(b) if b['error'] else ''}",
             f"bd_addr    {addr}{ok}",
             f"hci        version {b['hci_ver']} rev 0x{b['hci_rev']:04x}  lmp version {b['lmp_ver']} subversion "
             f"0x{b['lmp_subver']:04x}  manufacturer {b['manufacturer']} (0x{b['manufacturer']:04x})",
             f"buffers    ACL {b['acl_num']} x {b['acl_len']} B, SCO {b['sco_num']} x {b['sco_len']} B, "
             f"LE {b['le_num']} x {b['le_len']} B",
             f"features   0x{b['features']:016x}: {fmt_bits(b['features'], LMP_BITS)}",
             f"le feat.   0x{b['le_features']:016x}: {fmt_bits(b['le_features'], LE_BITS)}",
             f"timing     patch {b['patch_ms']} ms, patch end to firmware ready {b['fw_ready_ms']} ms, "
             f"HCI init {b['hci_ms']} ms, Wi-Fi UP to ready {b['start_ms']} ms (worst {b['worst_start_ms']}), "
             f"power-on to ready {b['total_ms']} ms",
             f"counters   starts {b['starts']}, ready {b['readies']}, events {b['events']}, commands {b['cmds']}, "
             f"hardware errors {b['hw_errors']}, ring faults {b['faults']}, drops {b['drops']}, "
             f"worst bt poll {b['worst_us']} us, interrupt wakes {b['irq_wakes']}, bus errors {b['bus_errors']}, "
             f"ring base 0x{b['ring_base']:08x}"]
    return "\n".join(lines)


def fmt_detail(d):
    """Failing position inside the step and the bus result behind it (16 = wrong value read back)."""
    return f"(position {d >> 8:#04x}, bus result -{d & 0xFF})"


def fmt_status(s):
    mac = ":".join(f"{b:02x}" for b in s["mac"])
    return (f"state      {name_of(STATE_NAMES, s['state'])}\n"
            f"error      {name_of(ERROR_NAMES, s['error'])}  failing step {name_of(STEP_NAMES, s['fail_step'])}"
            f"  current step {name_of(STEP_NAMES, s['step'])}  last ioctl status {s['ioctl_status']}"
            f"{'  ' + fmt_detail(s['detail']) if s['error'] else ''}\n"
            f"chip       {s['chip']} rev {s['rev']}  mac {mac}  flags "
            f"{'bench ' if s['flags'] & 1 else ''}{'led-lit' if s['flags'] & 2 else ''}".rstrip() + "\n"
            f"boots      last boot {s['boot_ms']} ms, attempts {s['attempts']}, reached UP {s['ups']}, "
            f"up for {s['up_ms'] / 1000:.1f} s")


def fmt_stats(stats, prev=None):
    lines = []
    for i, (n, v) in enumerate(zip(STAT_NAMES, stats)):
        d = f" ({v - prev[i]:+d})" if prev is not None and i in CUMULATIVE else ""
        lines.append(f"  {n:20s} {v}{d}")
    return "\n".join(lines)


def check_pages(dev, need_diag_cmds=()):
    """Raise SystemExit with a clear reason when the RADIO page or a DIAG command is missing."""
    pages = dev.paged_commands()
    if not pages:
        raise SystemExit("device does not expose the paged protocol (firmware older than 1.1.7)")
    if RADIO_PAGE not in pages:
        raise SystemExit("this firmware has no RADIO page: not a radio (Pico W / Pico 2 W) build")
    for cid in need_diag_cmds:
        gets, sets = pages.get(DIAG_PAGE, (frozenset(), frozenset()))
        if (cid & 0xFF) not in gets | sets:
            opt = "DSPI_BT_PROF" if cid == DIAG_BT_PROF else "the radio bench option"
            raise SystemExit(f"DIAG command 0x{cid:04X} is absent: not a bench build "
                             f"(configure with {opt} and flash that build)")


def wait_boot(dev, attempts_before, timeout_s):
    """Poll STATUS every 20 ms until a boot newer than attempts_before ends in UP or ERROR."""
    end = time.monotonic() + timeout_s
    s = None
    while time.monotonic() < end:
        try:
            s = get_status(dev)
        except (Stall, Timeout):
            s = None
        if s and s["attempts"] != attempts_before and s["state"] in (ST_UP, ST_ERROR):
            return s
        time.sleep(0.02)
    return s


def wait_up(dev, timeout_s=5.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        try:
            if get_status(dev)["state"] == ST_UP:
                return True
        except (Stall, Timeout):
            pass
        time.sleep(0.02)
    return False


def fmt_input_sources(dev):
    """INPUT.SOURCES as one line; None on firmware older than INPUT page revision 3."""
    try:
        valid, sel = struct.unpack("<HH", bytes(dev.pget(INPUT_SOURCES, length=4)))
    except PagedStall:
        return None
    return f"inputs     valid {valid:#06x}, selectable {sel:#06x} (bluetooth {'yes' if sel & 0x80 else 'no'}, airplay {'yes' if sel & 0x100 else 'no'}, vban {'yes' if sel & 0x200 else 'no'})"


def cmd_status(dev, bt=False):
    s = get_status(dev)
    print(fmt_status(s))
    presence = fmt_presence(dev)
    if presence:
        print(presence)
    print(f"version    {get_version(dev) if s['state'] == ST_UP else '(radio not up)'}")
    sources = fmt_input_sources(dev)
    if sources:
        print(sources)
    print("bus stats")
    print(fmt_stats(get_bus_stats(dev)))
    ok = s["state"] == ST_UP
    if has_bt(dev):
        b = get_bt_status(dev)
        print(fmt_bt(b, s["mac"]))
        if bt:
            ok &= b["state"] == BT_READY and b["bd_addr"] == mac_plus_one(s["mac"])
    elif bt:
        raise SystemExit("this firmware has no RADIO.BT_STATUS")
    return 0 if ok else 1


def cmd_watch(dev, period):
    prev = None
    try:
        while True:
            s = get_status(dev)
            st = get_bus_stats(dev)
            print(f"\n--- {time.strftime('%H:%M:%S')} ---\n{fmt_status(s)}\nbus stats")
            print(fmt_stats(st, prev))
            prev = st
            time.sleep(period)
    except KeyboardInterrupt:
        return 0


def wait_bt(dev, starts_before, timeout_s):
    """Poll BT_STATUS every 20 ms until a bring-up newer than starts_before ends READY or ERROR."""
    end = time.monotonic() + timeout_s
    b = None
    while time.monotonic() < end:
        try:
            b = get_bt_status(dev)
        except (Stall, Timeout):
            b = None
        if b and b["starts"] != starts_before and b["state"] in (BT_READY, 3):
            return b
        time.sleep(0.02)
    return b


def get_net(dev):
    """RADIO.NET_STATUS (radio.def): DHCP state, addresses, lease timers, IP counters."""
    r = dev.pget(RADIO_NET_STATUS, length=68)
    ip = lambda o: ".".join(str(b) for b in r[o:o + 4])  # noqa: E731
    left, t1, fin, drop, over, arp, echo = struct.unpack_from("<7I", r, 20)
    leases, renewals = struct.unpack_from("<2H", r, 48)
    eth_drops, next_ms = struct.unpack_from("<2I", r, 60)
    return dict(state=r[0], link=bool(r[1] & 1), bound=bool(r[1] & 2), naks=r[2], declines=r[3], ip=ip(4),
                mask=ip(8), router=ip(12), server=ip(16), left=left, t1=t1, frames_in=fin, dropped=drop,
                oversize=over, arp_replies=arp, echoes=echo, leases=leases, renewals=renewals,
                server_mac=":".join(f"{b:02x}" for b in r[52:58]), tries=r[58], eth_drops=eth_drops,
                next_ms=next_ms)


def fmt_secs(v):
    return "infinite" if v == 0xFFFFFFFF else f"{v} s"


def fmt_net(n):
    return "\n".join([
        f"dhcp       {name_of(DHCP_STATES, n['state'])}, link {'up' if n['link'] else 'down'}, "
        f"address {'in use' if n['bound'] else 'not in use'}, sends of this message {n['tries']}, "
        f"next step in {n['next_ms']} ms",
        f"address    {n['ip']} mask {n['mask']} router {n['router']}",
        f"server     {n['server']} ({n['server_mac']}), lease left {fmt_secs(n['left'])}, renewal in {fmt_secs(n['t1'])}",
        f"dhcp count leases {n['leases']}, renewals {n['renewals']}, NAKs {n['naks']}, declines {n['declines']}",
        f"frames     in {n['frames_in']}, dropped {n['dropped']}, oversize {n['oversize']}, ARP replies "
        f"{n['arp_replies']}, echo replies {n['echoes']}, lost to a busy buffer {n['eth_drops']}",
    ])


def get_mdns(dev):
    """RADIO.MDNS_STATUS (radio.def): responder state, host label, port and counters."""
    r = dev.pget(RADIO_MDNS_STATUS, length=56)
    port, = struct.unpack_from("<H", r, 20)
    next_ms, = struct.unpack_from("<I", r, 28)
    d = dict(state=r[0], want=bool(r[1] & 1), group=bool(r[1] & 2), list_busy=bool(r[1] & 4),
             bound=bool(r[1] & 8), renames=r[2], reports_owed=r[3],
             label=r[4:20].split(b"\0")[0].decode(errors="replace"), port=port, owed=r[22], legacy_owed=r[23],
             ip=".".join(str(b) for b in r[24:28]), next_ms=next_ms)
    d.update(zip(MDNS_COUNTERS, struct.unpack_from("<12H", r, 32)))
    return d


def fmt_mdns(m):
    owed = [n for i, n in enumerate(MDNS_RECORDS) if m["owed"] >> i & 1]
    return "\n".join([
        f"mdns       {name_of(MDNS_STATES, m['state'])}, UDP control {'on' if m['want'] else 'off'}, group "
        f"{'joined' if m['group'] else 'not joined'}{' (list change in flight)' if m['list_busy'] else ''}, "
        f"address {'held' if m['bound'] else 'none'}",
        f"name       {m['label']}.local (instance {m['label'].replace('dspi', 'DSPi', 1)}._dspi._udp.local), "
        f"port {m['port']}, advertised {m['ip']}, renames {m['renames']}",
        f"owed       answers {', '.join(owed) or 'none'}, legacy {m['legacy_owed']:#04x}, IGMP reports "
        f"{m['reports_owed']}, next step in {m['next_ms']} ms",
        "counters   " + ", ".join(f"{k} {m[k]}" for k in MDNS_COUNTERS),
    ])


def wait_lease(dev, timeout_s):
    """Poll NET_STATUS every 50 ms until an address is in use."""
    end = time.monotonic() + timeout_s
    n = None
    while time.monotonic() < end:
        try:
            n = get_net(dev)
        except (Stall, Timeout):
            n = None
        if n and n["bound"]:
            return n
        time.sleep(0.05)
    return n


def cmd_net(dev, renew=None, wait_s=10.0):
    if renew:
        before = get_net(dev)
        dev.pset(DIAG_NET_RENEW, bytes([{"renew": 1, "rebind": 2, "expire": 3}[renew]]))
        t0 = time.monotonic()
        key = "leases" if renew == "expire" else "renewals"
        n = before
        while time.monotonic() - t0 < wait_s:
            time.sleep(0.05)
            n = get_net(dev)
            if n[key] > before[key] and n["state"] == DHCP_BOUND and n["bound"]:
                break
        ok = n[key] > before[key] and n["bound"]
        print(f"{renew}: {'done' if ok else 'NOT DONE'} in {time.monotonic() - t0:.2f} s, address "
              f"{before['ip']} -> {n['ip']}{' (changed)' if n['ip'] != before['ip'] else ''}")
        print(fmt_net(n))
        return 0 if ok else 1
    n = get_net(dev)
    print(fmt_net(n))
    return 0 if n["bound"] else 1


def cmd_restart(dev, n, bt=False, net=False):
    boots, fails, bt_ms, bt_total, patch = [], [], [], [], []
    lease_s, addrs = [], set()
    for i in range(n):
        t_start = time.monotonic()
        before = get_status(dev)["attempts"]
        bt_before = get_bt_status(dev)["starts"] if bt else 0
        dev.pset(RADIO_RESTART)
        s = wait_boot(dev, before, 5.0)
        if s and s["state"] == ST_UP and bt:
            b = wait_bt(dev, bt_before, 5.0)
            if b and b["state"] == BT_READY and b["bd_addr"] == mac_plus_one(s["mac"]):
                bt_ms.append(b["start_ms"])
                bt_total.append(b["total_ms"])
                patch.append(b["patch_ms"])
            else:
                fails.append(i)
                why = (f"bt {name_of(BT_STATE_NAMES, b['state'])} error {name_of(BT_ERROR_NAMES, b['error'])} at "
                       f"{name_of(BT_STEP_NAMES, b['fail_step'])} {fmt_bt_detail(b)}" if b else "no bt status")
                print(f"restart {i + 1}: BLUETOOTH FAILED, {why}")
                continue
        if s and s["state"] == ST_UP and net:
            ln = wait_lease(dev, 20.0)
            if ln and ln["bound"]:
                lease_s.append(time.monotonic() - t_start)
                addrs.add(ln["ip"])
            else:
                fails.append(i)
                print(f"restart {i + 1}: NO LEASE, dhcp {name_of(DHCP_STATES, ln['state']) if ln else '?'}")
                continue
        if s and s["state"] == ST_UP:
            boots.append(s["boot_ms"])
        else:
            why = (f"error {name_of(ERROR_NAMES, s['error'])} at step {name_of(STEP_NAMES, s['fail_step'])}"
                   f" ioctl status {s['ioctl_status']} {fmt_detail(s['detail'])}" if s else "no status")
            fails.append(i)
            print(f"restart {i + 1}: FAILED, {why}" + ("" if s and s["state"] == ST_ERROR else " (timeout)"))
    st = get_bus_stats(dev)
    print(f"ups {len(boots)}/{n}")
    if boots:
        print(f"boot ms min {min(boots)} median {statistics.median(boots):g} max {max(boots)}")
    if bt:
        print(f"bluetooth ready {len(bt_ms)}/{n}")
        for name, v in (("patch ms", patch), ("Wi-Fi UP to bt ready ms", bt_ms), ("power-on to bt ready ms", bt_total)):
            if v:
                print(f"{name} min {min(v)} median {statistics.median(v):g} max {max(v)}")
        b = get_bt_status(dev)
        print(f"bt counters: hardware errors {b['hw_errors']}, ring faults {b['faults']}, worst bt poll {b['worst_us']} us")
    if net:
        print(f"leases {len(lease_s)}/{n}, addresses {sorted(addrs)}")
        if lease_s:
            print(f"restart to lease s min {min(lease_s):.2f} median {statistics.median(lease_s):.2f} "
                  f"max {max(lease_s):.2f}")
    print(f"bus stats: worst boot step {st[6]} us, worst boot ms {st[9]}")
    return 0 if len(boots) == n and (not bt or len(bt_ms) == n) and (not net or len(lease_s) == n) else 1


def pause_status(dev):
    r = dev.pget(DIAG_BUS_PAUSE, length=28)
    state, fn, hold = struct.unpack_from("<BBH", r, 0)
    runs, mism, pat, errs, held, quiesced = struct.unpack_from("<6I", r, 4)
    return dict(state=state, fn=fn, hold=hold, runs=runs, mism=mism, pat=pat, errs=errs, held=held,
                quiesced=quiesced)


def start_pause(dev, fn, hold_ms):
    """SET refuses unless the radio is up and idle, so retry briefly."""
    end = time.monotonic() + 3.0
    while True:
        try:
            dev.pset(DIAG_BUS_PAUSE, struct.pack("<BH", fn, hold_ms))
            return
        except PagedStall as e:
            if time.monotonic() > end:
                raise SystemExit(f"DIAG.RADIO_BUS_PAUSE refused for 3 s ({e.result_name}); is the radio up?")
            time.sleep(0.02)


def cmd_pause_test(dev, runs):
    if not wait_up(dev):
        raise SystemExit("radio is not up; cannot run the pause test")
    ok = True
    print("fn hold_ms  runs mismatch pattern errors quiesced max_held_us")
    for fn in (1, 2):
        for hold in (1, 10, 50):
            base = pause_status(dev)
            tot = dict(runs=0, mism=0, pat=0, errs=0, quiesced=0)
            max_held, cur = 0, base
            for _ in range(runs):
                want = cur["runs"] + 1
                start_pause(dev, fn, hold)
                end = time.monotonic() + hold / 1000 + 2.0
                while time.monotonic() < end:
                    p = pause_status(dev)
                    if p["runs"] >= want and p["state"] == 2:
                        break
                    time.sleep(0.005)
                else:
                    print(f"fn {fn} hold {hold}: run timed out")
                    ok = False
                    break
                for k in ("mism", "pat", "errs", "quiesced"):
                    tot[k] += p[k] - cur[k]
                tot["runs"] += 1
                max_held = max(max_held, p["held"])
                cur = p
            combo_ok = tot["runs"] == runs and not (tot["mism"] or tot["pat"] or tot["errs"])
            ok &= combo_ok
            print(f"{fn:2d} {hold:7d} {tot['runs']:5d} {tot['mism']:8d} {tot['pat']:7d} {tot['errs']:6d} "
                  f"{tot['quiesced']:8d} {max_held:12d}  {'ok' if combo_ok else 'FAIL'}")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


def cmd_verify(dev):
    before = get_status(dev)["attempts"]
    dev.pset(DIAG_UPLOAD_VERIFY)
    s = wait_boot(dev, before, 5.0)
    if not s or s["state"] != ST_UP:
        print("radio did not come back up after arming the verify")
        return 1
    r = dev.pget(DIAG_UPLOAD_VERIFY, length=20)
    state, match, _res, crc_blob, crc_back, first, compared = struct.unpack("<BBHIIII", r)
    print(f"state {state} (2 = done)  match {match}  blob crc 0x{crc_blob:08X}  readback crc "
          f"0x{crc_back:08X}  first mismatch {'none' if first == 0xFFFFFFFF else first}  compared {compared} bytes")
    return 0 if state == 2 and match else 1


def reconnect(timeout_s=10.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        try:
            d = DspiDevice()
            if d.wait_ready(1.0):
                return d
        except (Disconnected, ProtocolError, Stall, Timeout):
            pass
        time.sleep(0.2)
    return None


def cmd_flash_stress(dev, count, bt=False):
    # SYS.SYSTEM_STATUS has no uptime field, so a drop in the RADIO.STATUS boot attempt counter marks a reset.
    orig = dev.pget(SYS_DEVICE_NAME, length=32).split(b"\0")[0]
    names = (b"RadioStressA", b"RadioStressB")
    resets, fails, bt_fails, last_attempts = 0, 0, 0, get_status(dev)["attempts"]
    try:
        for i in range(count):
            try:
                dev.pset(RADIO_RESTART)
                time.sleep(random.uniform(0.0, 1.5))
                dev.pset(SYS_DEVICE_NAME, names[i % 2] + b"\0")
                s = None
                end = time.monotonic() + 8.0
                while time.monotonic() < end:
                    s = get_status(dev)
                    if s["state"] == ST_UP:
                        break
                    time.sleep(0.02)
                if s["attempts"] < last_attempts:
                    resets += 1
                    print(f"round {i + 1}: device reset (boot attempts {last_attempts} -> {s['attempts']})")
                last_attempts = s["attempts"]
                if s["state"] != ST_UP:
                    fails += 1
                    print(f"round {i + 1}: radio not up after 8 s, state {name_of(STATE_NAMES, s['state'])} "
                          f"error {name_of(ERROR_NAMES, s['error'])} at step {name_of(STEP_NAMES, s['fail_step'])} "
                          f"{fmt_detail(s['detail'])}")
                elif bt:
                    b = None
                    end = time.monotonic() + 3.0
                    while time.monotonic() < end:
                        b = get_bt_status(dev)
                        if b["state"] in (BT_READY, 3):
                            break
                        time.sleep(0.02)
                    if b["state"] != BT_READY:
                        bt_fails += 1
                        print(f"round {i + 1}: bluetooth {name_of(BT_STATE_NAMES, b['state'])} error "
                              f"{name_of(BT_ERROR_NAMES, b['error'])} at {name_of(BT_STEP_NAMES, b['fail_step'])} "
                              f"{fmt_bt_detail(b)}")
            except (Disconnected, Stall, Timeout):
                resets += 1
                print(f"round {i + 1}: device disappeared or stalled, reconnecting")
                dev = reconnect()
                if dev is None:
                    print("device did not come back")
                    return 1
                last_attempts = 0
                fails += not wait_up(dev, 8.0)
    finally:
        d = dev or reconnect()
        if d is not None:
            try:
                d.pset(SYS_DEVICE_NAME, orig + b"\0")
                print(f"restored device name {orig.decode('ascii', 'replace')!r}")
            except Exception as e:  # noqa: BLE001
                print(f"WARNING: could not restore device name {orig!r}: {e}")
    print(f"{count} rounds, {resets} resets, {fails} radio failures"
          + (f", {bt_fails} bluetooth failures" if bt else ""))
    return 0 if resets == 0 and fails == 0 and bt_fails == 0 else 1


def refused(dev, cid, data=b"", addr=0, get=False):
    """The VC_* result name of a refused request, or None when it was accepted."""
    try:
        dev.pget(cid, addr=addr) if get else dev.pset(cid, data, addr=addr)
        return None
    except PagedStall as e:
        return (e.result_name or "STALL").replace("VC_ERR_", "")


def watch_join(dev, seconds, label):
    """Polls Wi-Fi, radio and Bluetooth state; returns the transitions and any radio or BT drop."""
    t0, last, seen, drops = time.monotonic(), None, [], 0
    while time.monotonic() - t0 < seconds:
        w = get_wifi(dev)
        s = get_status(dev)
        b = get_bt_status(dev)
        if s["state"] != ST_UP or b["state"] != BT_READY:
            drops += 1
        k = (w["state"], w["reason"])
        if k != last:
            seen.append((round(time.monotonic() - t0, 1), name_of(STATES, k[0]), name_of(REASONS, k[1]),
                         w["next_ms"]))
            last = k
        time.sleep(0.1)
    for t, st, r, nxt in seen:
        print(f"  {label} {t:5.1f} s  {st:11s} {r:12s}" + (f" next attempt in {nxt} ms" if nxt else ""))
    return seen, drops


def cmd_wifi_test(dev, which):
    """Credential-free Wi-Fi checks with dummy values. Leaves no network stored unless 'store' ran alone."""
    ok = True

    def check(cond, msg):
        nonlocal ok
        ok &= bool(cond)
        print(f"{'PASS' if cond else 'FAIL'}  {msg}")

    if which in ("formats", "all"):
        check(refused(dev, WIFI_PASSPHRASE, get=True) is not None, "GET WIFI_PASSPHRASE is refused")
        check(refused(dev, WIFI_SSID, b"x" * 33) is not None, "33-byte SSID refused")
        check(refused(dev, WIFI_COMMIT, b"\x02") == "STATE", "COMMIT with nothing staged: STATE")
        for key, sec, what in ((b"short12", 2, "7-byte passphrase"), (b"z" * 64, 2, "64 non-hex digits"),
                               (b"0123456789abcdef" * 4, 3, "WPA3 with a PMK"), (b"pass\nword", 2, "control byte")):
            dev.pset(WIFI_SSID, b"DSPi-format-test")
            dev.pset(WIFI_PASSPHRASE, key[:32], addr=0)
            if len(key) > 32:
                dev.pset(WIFI_PASSPHRASE, key[32:], addr=1)
            check(refused(dev, WIFI_COMMIT, bytes([sec])) == "VALUE", f"{what}: COMMIT refused with VALUE")
        check(refused(dev, WIFI_PASSPHRASE, b"x", addr=2) == "ADDRESS", "passphrase half 2: ADDRESS")
        dev.pset(WIFI_SSID, b"DSPi-format-test")
        check(refused(dev, WIFI_PASSPHRASE, b"x", addr=1) == "VALUE", "half 1 before half 0: VALUE")
        w = get_wifi(dev)
        check(not w["flags"] & 4, "no write queued by refused commits")
        print("  (the open stage above is wiped by its 10 s timeout)")
        time.sleep(10.5)
        check(not get_wifi(dev)["flags"] & 8, "stage closed after its timeout")

    if which in ("store", "all"):
        dev.pset(WIFI_SSID, b"DSPi-bench-no-such-network")
        dev.pset(WIFI_PASSPHRASE, b"dummy-passphrase-0000", addr=0)
        dev.pset(WIFI_COMMIT, b"\x02")
        check(wait_write(dev), "dummy network written")
        check(get_ssid(dev) == b"DSPi-bench-no-such-network", "SSID reads back")
        w = get_wifi(dev)
        check(w["flags"] & 0x11 == 0x11 and w["security"] == 2, "stored, key present, WPA2")
        seen, drops = watch_join(dev, 40.0, "join")
        reasons = {r for _, _, r, _ in seen}
        check(any(st == "JOINING" for _, st, _, _ in seen), "attempts start without a USB action")
        check(reasons & {"NOT_FOUND", "TIMEOUT", "JOIN_FAILED"}, f"fails cleanly ({', '.join(sorted(reasons))})")
        check(not any(st == "FAILED" for _, st, _, _ in seen), "keeps retrying (not AUTH_FAILED)")
        waits = [n for _, st, _, n in seen if st == "RETRY_WAIT"]
        check(len(waits) >= 3 and waits[-1] > waits[0], f"back-off grows: {waits} ms")
        check(drops == 0, f"radio UP and Bluetooth READY throughout ({drops} bad polls)")
        print(f"  worst wireless poll {get_bus_stats(dev)[5]} us, attempts {get_wifi(dev)['attempts']}")

    if which in ("enable", "all"):
        dev.pset(WIFI_ENABLE, b"\x00")
        wait_write(dev)
        a0 = get_wifi(dev)["attempts"]
        time.sleep(6.0)
        w = get_wifi(dev)
        check(w["state"] == 0 and dev.pget(WIFI_ENABLE)[0] == 0, "disabled: OFF")
        check(w["attempts"] == a0, "disabled: no attempts")
        dev.pset(WIFI_ENABLE, b"\x01")
        wait_write(dev)
        time.sleep(2.0)
        check(get_wifi(dev)["attempts"] > 0, "enabled again: attempts resume")

    if which in ("factory", "all"):
        ctrl0 = dev.pget(DIAG_RADIO_CTRL)[0]
        dev.pset(DIAG_RADIO_CTRL, b"\x07")
        wait_write(dev)
        check(dev.pget(DIAG_RADIO_CTRL)[0] == 7, "control bits stored, open mode included")
        ssid = get_ssid(dev)
        dev.pset(STORE_FACTORY_RESET)
        time.sleep(1.0)
        wait_write(dev)
        check(dev.pget(DIAG_RADIO_CTRL)[0] == 7, "factory reset keeps wireless control and open mode")
        check(get_ssid(dev) == ssid, "factory reset keeps the network")
        dev.pset(DIAG_RADIO_CTRL, bytes([ctrl0]))
        wait_write(dev)

    if which in ("forget-bt", "all"):
        def kept():   # stored settings scope 2 must leave alone; no key, token or phone address
            w, c = get_wifi(dev), bytes(dev.pget(RADIO_CTRL_CONFIG, length=8))
            return (get_ssid(dev), w["security"], w["flags"] & 0x11, dev.pget(WIFI_ENABLE)[0],
                    c[0], c[1] & 1, c[2:4], get_wl_sources(dev)["rows"][WL_BT][1])
        check(refused(dev, WIFI_FORGET, b"\x03") == "VALUE", "forget scope 3: VALUE")
        before = kept()
        r = bytes(dev.pget(RADIO_BT_AUDIO_STATUS, length=256))
        print(f"  before: bonds stored {r[25]}, phone connected {'yes' if r[0] & 0x08 else 'no'}, "
              f"encrypted {'yes' if r[0] & 0x10 else 'no'}")
        dev.pset(WIFI_FORGET, b"\x02")
        check(wait_write(dev), "forget Bluetooth: write landed (or none was needed)")
        r = bytes(dev.pget(RADIO_BT_AUDIO_STATUS, length=256))
        check(r[25] == 0 and not r[0] & 0x80, "forget Bluetooth: bonds stored 0, none queued")
        check(not r[0] & 0x10, "forget Bluetooth: no encrypted link (a phone may reconnect but cannot authenticate)")
        check(kept() == before, "forget Bluetooth: SSID, security, Wi-Fi enable, control config and "
                                "Bluetooth config unchanged")
        dev.pset(WIFI_FORGET, b"\x02")
        check(not get_wifi(dev)["flags"] & 4, "forget Bluetooth again with none stored: no write queued")

    if which in ("forget", "all"):
        dev.pset(WIFI_FORGET, b"\x00")
        wait_write(dev)
        w = get_wifi(dev)
        check(get_ssid(dev) == b"" and not w["flags"] & 0x11 and w["state"] == 0, "forget Wi-Fi: network gone, OFF")
        dev.pset(DIAG_RADIO_CTRL, b"\x01")
        wait_write(dev)
        dev.pset(WIFI_FORGET, b"\x01")
        wait_write(dev)
        check(dev.pget(DIAG_RADIO_CTRL)[0] == 4 and dev.pget(WIFI_ENABLE)[0] == 1,
              "forget all: control off, open mode on, Wi-Fi enabled (defaults)")
    check(wait_up(dev, 6.0), "radio UP at the end")
    return 0 if ok else 1


def get_scan(dev):
    r = dev.pget(RADIO_WIFI_SCAN, length=16)
    st, n, cap, flags, heard, dropped, ms, status = struct.unpack("<BBBBHHIi", bytes(r))
    return dict(state=st, n=n, cap=cap, flags=flags, heard=heard, dropped=dropped, ms=ms, status=status)


def get_scan_results(dev):
    out, first = [], 0
    while True:
        r = bytes(dev.pget(RADIO_WIFI_SCAN_RESULTS, addr=first))
        total, _, n, size = r[0:4]
        for i in range(n):
            e = r[4 + i * size:4 + (i + 1) * size]
            out.append(dict(ssid=e[1:1 + min(e[0], 32)], bssid=e[33:39], channel=e[39],
                            rssi=struct.unpack_from("<b", e, 40)[0], sec=e[41], cipher=e[42], seen=e[43]))
        first += n
        if n == 0 or first >= total:
            return out


def fmt_security(sec, cipher):
    names = [n for bit, n in SCAN_SEC if sec & bit]
    if not names:
        names = ["WEP" if sec & 1 else "open"]
    ciph = lambda sh: "+".join(n for bit, n in SCAN_CIPHER if cipher >> sh & bit) or "-"
    txt = "/".join(names)
    if names[0] not in ("open", "WEP"):
        txt += f" pairwise {ciph(0)} group {ciph(2)}"
    return txt + (" (IEs cut short)" if sec & 0x20 else "")


def cmd_country(dev):
    """DIAG.RADIO_COUNTRY op 2: one readout of the domain in use. Marks: A active, P passive, R radar, X invalid."""
    dev.pset(DIAG_RADIO_COUNTRY, b"\x02" + bytes(7))   # op 2: read again, no restart
    end = time.monotonic() + 10.0
    while True:
        r = bytes(dev.pget(DIAG_RADIO_COUNTRY, length=256))
        if r[0] == 3 or time.monotonic() > end:
            break
        time.sleep(0.1)
    n = r[24]
    st = struct.unpack_from("<10i", r, 156)
    chans = struct.unpack_from("<6I", r, 60)
    qtx = struct.unpack_from("<I", r, 84)[0]
    print(f"readout state {r[0]}; asked {r[4:6].decode()}/{struct.unpack_from('<i', r, 8)[0]}, in use "
          f"{r[6:8].decode()}, refused {'yes, status ' + str(struct.unpack_from('<b', r, 3)[0]) if r[2] & 1 else 'no'}")
    print(f"country iovar: {r[12:14].decode('ascii', 'replace')}/{struct.unpack_from('<i', r, 16)[0]} "
          f"{r[20:22].decode('ascii', 'replace')} (status {st[0]})")
    print(f"valid channels ({n}, status {st[1]}): {list(r[28:28 + min(n, 32)])}")
    for i, ch in enumerate((1, 6, 11, 12, 13, 14)):
        f = chans[i]
        m = "X" if not f & 2 else (("P" if f & 0x40 else "") + ("R" if f & 0x08 else "") + ("r" if f & 0x80 else "") or "A")
        print(f"  channel {ch:2d}: per_chan_info 0x{f:08X} {m} (status {st[2 + i]})")
    print(f"qtxpower {(qtx & 0x7FFFFFFF) / 4:.2f} dBm{' override' if qtx >> 31 else ''} (status {st[8]})")
    print(f"radio state {r[196]}, Wi-Fi state {r[197]}, joined channel {r[198]}, RSSI {struct.unpack_from('<b', r, 199)[0]}")
    return 0


def cmd_scan(dev, ssid=None, timeout_s=12.0):
    """Starts a scan, waits for it, prints the table sorted by RSSI and drops the results."""
    payload = b"\x01" + (ssid.encode("utf-8") if ssid else b"")
    end = time.monotonic() + 5.0
    while True:
        why = refused(dev, RADIO_WIFI_SCAN, payload)
        if why is None:
            break
        if why != "BUSY" or time.monotonic() > end:
            print(f"scan refused: {why}")
            return 1
        time.sleep(0.2)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        s = get_scan(dev)
        if s["state"] in (3, 4):
            break
        time.sleep(0.1)
    rows = get_scan_results(dev)
    dev.pset(RADIO_WIFI_SCAN, b"\x00")
    print(f"scan {name_of(SCAN_STATES, s['state'])} in {s['ms']} ms, final status {s['status']}, "
          f"{len(rows)} networks kept of capacity {s['cap']}, {s['heard']} results heard, {s['dropped']} dropped"
          + (f", directed at '{ssid}'" if ssid else ""))
    print(f"  {'SSID':32s} {'BSSID':17s} {'ch':>3s} {'RSSI':>4s} {'seen':>4s}  security")
    for e in sorted(rows, key=lambda e: -e["rssi"]):
        name = e["ssid"].decode("utf-8", "replace") if e["ssid"] else "(hidden)"
        print(f"  {name:32s} {e['bssid'].hex(':')} {e['channel']:3d} {e['rssi']:4d} {e['seen']:4d}  "
              f"{fmt_security(e['sec'], e['cipher'])}")
    return 0 if s["state"] == 3 else 1


RESET_NAMES = ["power-on or other", "watchdog timeout", "software reboot"]
SNAP_REASONS = {1: "periodic copy", 2: "EP0 wedge reboot"}


def fmt_setup(b):
    rt, req, wv, wi, wl = struct.unpack("<BBHHH", bytes(b))
    return f"bmRequestType 0x{rt:02x} bRequest 0x{req:02x} wValue 0x{wv:04x} wIndex 0x{wi:04x} wLength {wl}"


def cmd_usb(dev):
    """Bench USB counters and the copy the previous boot left in watchdog scratch 0 to 3."""
    r = dev.pget(DIAG_USB_HEALTH, length=52)
    setups, ep0 = struct.unpack_from("<II", r, 0)
    resets, unplugs, susp, res, mounts, umounts = struct.unpack_from("<6H", r, 8)
    since, flags, prev_reset, served = struct.unpack_from("<IBBH", r, 28)
    words = struct.unpack_from("<4I", r, 36)
    print(f"setups     {setups} queued by the USB IRQ, {served} handler callback calls (1 or 2 per request, low 16 bits), "
          f"{ep0} EP0 stages completed by the stack")
    print(f"bus        resets {resets}, unplugs {unplugs}, suspends {susp}, resumes {res}, mounts {mounts}, "
          f"unmounts {umounts}")
    print(f"last setup {fmt_setup(r[20:28])}, "
          f"{'never' if since == 0xFFFFFFFF else f'{since} ms ago'}")
    print(f"stack      {'mounted' if flags & 1 else 'NOT mounted'}, {'SUSPENDED' if flags & 2 else 'not suspended'}"
          f", {'ready' if flags & 4 else 'not ready'}")
    print(f"last reset {name_of(RESET_NAMES, prev_reset)}")
    try:
        e = dev.pget(DIAG_USB_EP0_STATE, length=32)
        irqs, queued, stalls, sie, inte, bin_, bout, arm = struct.unpack_from("<5I2HI", e, 0)
        print(f"ep0        SETUP IRQs {irqs}, queued {queued} ({irqs - queued} dropped by a full event queue), "
              f"EP0 STALLs {stalls}, last stalled {fmt_setup(bytes(e[28:32]) + bytes(4))[:46]}")
        print(f"           SIE_STATUS 0x{sie:08x} INTE 0x{inte:08x} EP0 IN 0x{bin_:04x} OUT 0x{bout:04x} "
              f"STALL_ARM {arm & 3} USB IRQ {'on' if arm & 0x100 else 'OFF'} events {'waiting' if arm & 0x200 else 'none'}")
    except Exception:
        pass
    if not words[0]:
        print("previous   no copy (power-on, or the previous firmware kept none); nothing survives a power cycle")
        return 0
    w0, w1, w2, w3 = words
    print(f"previous   {SNAP_REASONS.get((w0 >> 16) & 0xFF, '?')}: setups {w1 >> 16} (low 16 bits), "
          f"EP0 stages {w1 & 0xFFFF}, flags {'mounted ' if w0 >> 8 & 1 else 'NOT-mounted '}"
          f"{'suspended ' if w0 >> 8 & 2 else ''}{'setups-without-EP0 ' if w0 >> 8 & 4 else ''}"
          f"last setup {w0 & 0xFF} s before the copy (255 = never or longer)")
    print(f"           bus resets {w2 & 0xFF}, suspends {w2 >> 8 & 0xFF}, resumes {w2 >> 16 & 0xFF}, "
          f"mounts {w2 >> 24 & 0xF}, unmounts {w2 >> 28 & 0xF} (saturating or low bits)")
    print(f"           last setup bmRequestType 0x{w3 & 0xFF:02x} bRequest 0x{w3 >> 8 & 0xFF:02x} "
          f"wValue high 0x{w3 >> 16 & 0xFF:02x} wIndex high 0x{w3 >> 24:02x}")
    return 0


PHASE_NAMES = ["BT bring-up", "Wi-Fi idle", "connecting", "joined", "scan"]
POLL_FLAGS = ((0x01, "F2-rx"), (0x02, "F2-tx"), (0x04, "event"), (0x08, "irq-poll"), (0x10, "ioctl-start"),
              (0x20, "ioctl-end"), (0x40, "LED-ioctl"), (0x80, "BT-slice"))
IOCTL_NAMES = "IDLE QUEUED SENDING WAIT DONE FAILED".split()
JOIN_STEPS = "DISASSOC WSEC SUP_WPA EAPVER TMO PMK SAE INFRA AUTH MFP WPA_AUTH SSID WAIT".split()
QUERY_STEPS = "BSSID CHANNEL RSSI".split()


def fmt_join_step(step, joined):
    """wifi_join.c step: the join script position, or the link query while JOINED; 0x80 = ioctl out."""
    names = QUERY_STEPS if joined else JOIN_STEPS
    return name_of(names, step & 0x7F) + ("(out)" if step & 0x80 else "")


def get_airplay(dev):
    """RADIO.AIRPLAY_STATUS as a dict (layout: firmware/DSPi/vendor/pages/radio.def)."""
    r = bytes(dev.pget(RADIO_AIRPLAY_STATUS, length=156))
    v = list(struct.unpack_from("<3IHHI", r, 8)) + [list(struct.unpack_from("<6H", r, 28))]
    v += list(struct.unpack_from("<4I", r, 40)) + list(struct.unpack_from("<9Hh", r, 56))
    v += [struct.unpack_from("<I", r, 76)[0]] + list(struct.unpack_from("<4H", r, 80)) + [struct.unpack_from("<I", r, 88)[0]]
    d = dict(zip(AP_FIELDS, v))
    d.update(flags=r[0], state=r[1], err=r[2], busy_refused=r[3], peer=".".join(str(b) for b in r[4:8]))
    d.update(in_flags=r[92], pl_state=r[93], staged=struct.unpack_from("<H", r, 94)[0])
    d.update(zip(AP_PL_FIELDS, struct.unpack_from("<ii7I6H", r, 96)))
    d["kind_worst"] = list(struct.unpack_from("<5H", r, 144))
    d["lag_us"] = struct.unpack_from("<H", r, 154)[0]
    return d


def get_wl_sources(dev):
    """RADIO.WL_SOURCES: header flags, the mask of rows with a write queued, and rows of
    (settings in effect, stored, capabilities, live)."""
    r = bytes(dev.pget(RADIO_WL_SOURCES, length=16))
    return {"flags": r[2], "queued": r[3], "rows": [tuple(r[4 + 4 * i:8 + 4 * i]) for i in range(r[0])]}


def set_wl_source(dev, src, bits):
    """Store one row's settings, then wait up to 5 s for the queued write to land."""
    dev.pset(RADIO_WL_SOURCES, bytes([src, bits]))
    for _ in range(50):
        if not get_wl_sources(dev)["queued"] & (1 << src):
            return True
        time.sleep(0.1)
    return False


def get_airplay_row(dev):
    w = get_wl_sources(dev)
    eff, stored = w["rows"][WL_AIRPLAY][:2]
    return {"stored": stored & 1, "auto": stored & 8, "effective": eff, "queued": w["queued"] & (1 << WL_AIRPLAY)}


def fmt_airplay(d, c):
    on = " ".join(n for b, n in AP_FLAGS if d["flags"] & b) or "off"
    lines = [f"airplay    stored {'on' if c['stored'] else 'off'}, auto switch {'on' if c['auto'] else 'off'}"
             f"{' (write queued)' if c['queued'] else ''}; "
             f"live: {on}; session {name_of(AP_STATES, d['state'])}, last error {name_of(AP_ERRORS, d['err'])}, "
             f"peer {d['peer']}",
             f"rtsp       {d['requests']} requests, {d['bad']} bad, {d['sessions']} sessions, {d['flushes']} flushes, "
             f"{d['refused']} second clients refused, {d['busy_refused']} refused while Bluetooth streamed, "
             f"volume {d['volume_cdb'] / 100:.2f} dB, "
             f"{d['discarded']} body bytes dropped",
             f"crypto     sign {d['sign_us'] / 1000:.1f} ms, unwrap {d['unwrap_us'] / 1000:.1f} ms, connect "
             f"{d['connect_us'] / 1000:.1f} ms, key proofs {d['proofs_ok']} good {d['proofs_bad']} bad, "
             f"worst step {d['job_worst_us']} us",
             f"rtp        {d['packets']} packets, {d['bytes']} bytes, {d['gaps']} missing, {d['reorder']} reordered, "
             f"largest {d['largest']} B; control {d['control']}, timing {d['timing']}, foreign {d['foreign']}",
             f"arrival    (from 5 s after each stream start"
             f"{'; settling now' if d['in_flags'] & 0x20 else ''}) longest gap {d['max_gap_us'] / 1000:.1f} ms, "
             f"worst lateness {d['worst_late_us'] / 1000:.1f} ms; "
             f"gaps <10/<20/<50/<100/<200/longer ms: {'/'.join(str(x) for x in d['hist'])}; last packet "
             f"{'never' if d['since_ms'] == 0xFFFFFFFF else str(d['since_ms']) + ' ms ago'}",
             f"memory     arena {d['lease_bytes']} B, "
             + (f"codec decoder block {d['lent_bytes']} B lent to the ring, " if d['lent_bytes'] else "") + "playout " + ("in its own block" if d['play_off'] == 0xFFFF else f"at offset {d['play_off']}") + f", stage {d['stage_frames']} frames"]
    inp = " ".join(n for b, n in AP_IN_FLAGS if d["in_flags"] & b) or "-"
    lines.append(f"input      {inp}; playout {name_of(AP_PL_STATES, d['pl_state'])}, {d['staged']} frames staged "
                 f"(lowest {d['fill_min'] if d['fill_min'] != 0xFFFF else '-'}), trim {d['trim_x100'] / 100:+.2f} ppm, "
                 f"timing error {d['err_us']} us over {d['windows']} windows, timeline steps set aside {d['lag_us']} us")
    lines.append(f"playout    {d['resyncs']} resyncs, {d['dry']} pulls dry, {d['skips']} frames skipped by the outputs, "
                 f"{d['bad']} packets refused, {d['late']} taken too late; {d['units']} units, mean "
                 f"{d['unit_us'] / d['units'] if d['units'] else 0:.1f} us, worst {d['unit_worst_us']} us; worst pull "
                 f"{d['pull_worst_us']} us; worst unit by kind: take {d['kind_worst'][0]}, decode {d['kind_worst'][1]}, "
                 f"output {d['kind_worst'][2]}, silence {d['kind_worst'][3]}, give up {d['kind_worst'][4]} us")
    return "\n".join(lines)


# RADIO.AIRPLAY_STREAM counters, by index (radio/ap_recv.h AP_S_*).
AS_NAMES = ["arrived", "stored", "played", "missed", "underruns", "late", "dup", "overflow", "stale", "dec_late",
            "decrypted", "rs_req", "rs_asked", "rs_got", "rs_useful", "sync", "starts"]
AS_FILL_BINS = ["0", "1", "2", "3-4", "5-8", "9-16", "17-32", ">32"]
AS_DEPTHS = [40, 60, 100, 150, 200, 250, 300]
AS_UNITS = ["RSA", "begin", "reply part", "playout", "AES"]
AS_EXT = ["run", "bytes", "pkts", "lead_us", "sender_latency"]
PKT_MS = 352 / 44.1


def get_airplay_stream(dev, which):
    """RADIO.AIRPLAY_STREAM (layout: firmware/DSPi/vendor/pages/radio.def): which 0 session, 1 every session."""
    r = bytes(dev.pget(RADIO_AIRPLAY_STREAM, addr=which, length=240))
    count = struct.unpack_from("<H", r, 2)[0]
    d = dict(flags=r[0], which=r[1])
    d.update(zip(["ring_bytes", "lat_ms", "lat_set", "lat_default", "used_now", "pkts_now"],
                 struct.unpack_from("<6H", r, 4)))
    d["unit_worst"] = list(struct.unpack_from("<5H", r, 16))
    d["ppm"] = struct.unpack_from("<i", r, 28)[0] / 100
    mx = struct.unpack_from("<5i", r, 32)
    mn = struct.unpack_from("<5i", r, 52)
    d["max"] = dict(zip(AS_EXT, mx))
    d["min"] = dict(zip(AS_EXT, mn))
    n = struct.unpack_from(f"<{count}I", r, 72)
    d.update(zip(AS_NAMES, n))
    k = len(AS_NAMES)
    d["fill"] = list(n[k:k + 8])
    d["hyp_miss"] = list(n[k + 8:k + 15])
    d["hyp_ev"] = list(n[k + 15:k + 22])
    end = 72 + 4 * count
    d["job_us"], d["steps"], d["steps_over"] = struct.unpack_from("<III", r, end)
    return d


def ext(d, key, scale=1.0, unit=""):
    lo, hi = d["min"][key], d["max"][key]
    if hi == -2 ** 31:
        return "none"
    return f"{lo * scale:.1f} to {hi * scale:.1f}{unit}" if scale != 1.0 else f"{lo} to {hi}{unit}"


def fmt_hyp(d):
    out = [f"{'depth ms':>9s} {'missed pkts':>12s} {'missed ms':>10s} {'events':>7s} {'of pkts':>8s}"]
    total = d["played"] + d["missed"]
    for ms, m, e in zip(AS_DEPTHS, d["hyp_miss"], d["hyp_ev"]):
        out.append(f"{ms:9d} {m:12d} {m * PKT_MS:10.0f} {e:7d} {total:8d}")
    return "\n".join(out)


def fmt_stream(d):
    f = " ".join(n for b, n in ((1, "leased"), (2, "ring-on"), (4, "playing"), (8, "locked"), (16, "key")) if d["flags"] & b)
    total = d["played"] + d["missed"]
    lines = [
        f"{'session' if d['which'] == 0 else 'all sessions'}: {f or 'no lease'}",
        f"ring       {d['ring_bytes']} B; latency {d['lat_ms']} ms in use, set {d['lat_set'] or 'default'}, default "
        f"{d['lat_default']} ms; now {d['used_now']} B in {d['pkts_now']} packets; peak {ext(d, 'bytes', unit=' B')}, "
        f"{ext(d, 'pkts', unit=' packets')}",
        f"fill       packets when one falls due {'/'.join(AS_FILL_BINS)}: {'/'.join(str(x) for x in d['fill'])}",
        f"consumer   {d['played']} played, {d['missed']} missed ({d['missed'] * PKT_MS:.0f} ms), {d['underruns']} underruns, "
        f"longest {d['max']['run'] if d['max']['run'] > 0 else 0} packets "
        f"({max(d['max']['run'], 0) * PKT_MS:.0f} ms); decrypted late {d['dec_late']}; starts {d['starts']}",
        f"packets    {d['arrived']} arrived, {d['stored']} stored, {d['late']} late, {d['dup']} duplicate, "
        f"{d['overflow']} overflow, {d['stale']} stale, {d['decrypted']} decrypted",
        f"resends    {d['rs_req']} requests for {d['rs_asked']} packets, {d['rs_got']} received, {d['rs_useful']} useful",
        f"sync       {d['sync']} packets, lead over arrivals {ext(d, 'lead_us', 0.001, ' ms')}, sender latency "
        f"{ext(d, 'sender_latency', unit=' frames')}; sender clock {d['ppm']:+.2f} ppm",
        f"steps      worst us: " + ", ".join(f"{n} {v}" for n, v in zip(AS_UNITS, d["unit_worst"])) +
        f"; {d['steps']} steps, {d['job_us'] / 1e6:.2f} s in all, {d['steps_over']} "
        f"({100.0 * d['steps_over'] / max(d['steps'], 1):.1f} %) past 100 us (since the last clear)",
        "hypothetical depths (from arrival times alone, from 5 s after each stream start; a packet misses a depth when it "
        "arrives later than that):",
        fmt_hyp(d),
    ]
    if total:
        lines.insert(4, f"           {100 * d['missed'] / total:.2f} % of {total} packet slots missed")
    return "\n".join(lines)


# RADIO.BT_AUDIO_STATUS (layout: firmware/DSPi/vendor/pages/radio.def; names: radio/bt_host.h).
BT_AF = [(1, "on"), (2, "leased"), (4, "ready"), (8, "connected"), (16, "encrypted"), (32, "streaming"),
         (64, "airplay-playing"), (128, "bond-queued")]
BT_HOST_STATES = ["IDLE", "CONFIG", "READY"]
BT_HE = ["NONE", "CMD", "KEY_SIZE", "SECURITY", "PAIRING", "QUEUE", "L2CAP", "AVDTP", "PAGE", "AVRCP"]
BT_AV = ["IDLE", "CONFIGURED", "OPEN", "STREAMING"]
BT_N = ["events", "acl_in", "acl_out", "cmds", "cmd_fails", "conns", "conn_rejects", "disconnects", "pairings",
        "key_found", "key_missing", "pin_rejects", "l2_conns", "l2_rejects", "sdp_reqs", "av_signals", "av_rejects",
        "reasm_drops", "queue_full", "acl_frags_out"]
BT_DEPTHS = [20, 40, 60, 100, 150, 200, 300]
BT_PLAY = ["IDLE", "FILLING", "PLAYING", "UNDERRUN", "REFILLING"]
BT_AF2 = [(1, "selected"), (2, "locked"), (4, "injector"), (8, "draining")]


def fmt_sbc(e):
    """A2DP SBC codec element (4 bytes) in words."""
    freq = {0x80: "16k", 0x40: "32k", 0x20: "44.1k", 0x10: "48k"}.get(e[0] & 0xF0, "?")
    mode = {8: "mono", 4: "dual", 2: "stereo", 1: "joint"}.get(e[0] & 0x0F, "?")
    blocks = {0x80: 4, 0x40: 8, 0x20: 12, 0x10: 16}.get(e[1] & 0xF0, "?")
    sub = {8: 4, 4: 8}.get(e[1] & 0x0C, "?")
    alloc = {2: "SNR", 1: "loudness"}.get(e[1] & 0x03, "?")
    return f"{freq} {mode} {blocks} blocks {sub} subbands {alloc} bitpool {e[2]}..{e[3]}"


BT_REMOTE = {"play": 1, "pause": 2, "stop": 3, "next": 4, "previous": 5, "toggle": 6}
BT_PT_ANSWER = {0: "none yet", 8: "not implemented", 9: "accepted", 10: "rejected", 15: "interim"}


def fmt_bt_remote(g):
    """RADIO.BT_REMOTE GET: transport command and delay report state (layout: pages/radio.def)."""
    last = next((k for k, v in BT_REMOTE.items() if v == g[1]), "none")
    dr = ("not configured" if not g[0] & 4 else
          f"configured, {'last sent ' + format(struct.unpack_from('<H', g, 4)[0] / 10, '.1f') + ' ms' if g[0] & 8 else 'none sent yet'}"
          f"{', accepted' if g[0] & 16 else ', rejected' if g[0] & 32 else ''}")
    return (f"remote     AVRCP {'open' if g[0] & 1 else 'closed'}; toggle sends {'pause' if g[0] & 2 else 'play'}; "
            f"last {last}, answer {BT_PT_ANSWER.get(g[2], g[2])}, {g[3]} presses sent\n"
            f"delay      report {dr}; sink delay now {struct.unpack_from('<H', g, 6)[0] / 10:.1f} ms")


BT_PLAY_STATUS = {0: "stopped", 1: "playing", 2: "paused", 3: "seeking forward", 4: "seeking back", 255: "error"}


def fmt_bt_now_playing(g):
    """RADIO.BT_NOW_PLAYING GET: the phone's track text and play status (layout: pages/radio.def)."""
    text = [bytes(g[o:o + n]).split(b"\0", 1)[0].decode("utf-8", "replace") for o, n in ((4, 64), (68, 48), (116, 48))]
    regs = [n for b, n in ((2, "track events"), (4, "play status events")) if g[0] & b]
    refused = [n for b, n in ((8, "track events"), (16, "play status events")) if g[0] & b]
    ps = BT_PLAY_STATUS.get(g[1], g[1]) if g[0] & 32 else "not reported"
    lines = [f"playing    {'yes' if g[0] & 64 else 'no'} (phone: {ps}); registered for "
             f"{', '.join(regs) or 'nothing'}{'; refused ' + ', '.join(refused) if refused else ''}; "
             f"text changes {g[2]}{', request out' if g[0] & 128 else ''}"]
    for label, t in zip(("title", "artist", "album"), text):
        lines.append(f"{label:<10} {t!r}" if t else f"{label:<10} -")
    length, pos = struct.unpack_from("<2I", g, 164)
    pf = g[3]
    notes = [n for b, n in ((1, "advancing"), (2, "length from track attributes"), (4, "request out"),
                            (8, "phone gives no position"), (16, "position events registered"),
                            (32, "position events refused: asked every 10.5 s")) if pf & b]
    lines.append(f"progress   {fmt_track_time(pos)} / {fmt_track_time(length)}"
                 f"{' (' + ', '.join(notes) + ')' if notes else ''}")
    return "\n".join(lines)


BT_NOW_PLAYING_LEN = 172


def fmt_track_time(ms):
    """m:ss or h:mm:ss; '--' for 0xFFFFFFFF (unknown)."""
    if ms == 0xFFFFFFFF:
        return "--"
    s = ms // 1000
    return f"{s // 3600}:{s // 60 % 60:02d}:{s % 60:02d}" if s >= 3600 else f"{s // 60}:{s % 60:02d}"


def cmd_bt_now_playing(dev):
    g = bytes(dev.pget(RADIO_BT_NOW_PLAYING, length=BT_NOW_PLAYING_LEN))
    if not g[0] & 1:
        print("no AVRCP channel (no phone, or the phone has not opened AVRCP)")
    print(fmt_bt_now_playing(g))
    return 0


def fmt_aac(e):
    """A2DP MPEG-2/4 AAC codec element (6 bytes) in words."""
    ot = [n for b, n in ((0x80, "MPEG-2 LC"), (0x40, "MPEG-4 LC"), (0x20, "MPEG-4 LTP"), (0x10, "MPEG-4 scalable")) if e[0] & b]
    fs = (e[1] << 4) | (e[2] >> 4)
    rates = [r for i, r in enumerate((8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000, 64000, 88200, 96000))
             if fs & (0x800 >> i)]
    ch = [n for b, n in ((8, "mono"), (4, "stereo")) if e[2] & b]
    br = ((e[3] & 0x7F) << 16) | (e[4] << 8) | e[5]
    return (f"{'/'.join(ot) or '?'} {'/'.join(str(r) for r in rates) or '?'} Hz {'/'.join(ch) or '?'}"
            f"{' VBR' if e[3] & 0x80 else ''} {br} bit/s max")


def has_aac(dev):
    gets, _ = dev.paged_commands().get(RADIO_PAGE, (frozenset(), frozenset()))
    return (RADIO_BT_AAC_STATUS & 0xFF) in gets


def fmt_bt_aac(a, c):
    """RADIO.BT_AAC_STATUS (48 B) and RADIO.BT_AAC_CONFIG (layout: pages/radio.def)."""
    flags = [n for b, n in ((1, "endpoint offered"), (2, "write queued"), (4, "tables loaded"), (8, "holds codec_dec"))
             if a[0] & b]
    codec = {0: "SBC", 1: "AAC", 0xFF: "none configured"}.get(a[1], a[1])
    bps, elems, hdr, skipped, mark = struct.unpack_from("<5I", a, 8)
    gaps, odrops = struct.unpack_from("<2I", a, 28)
    cap, used, stg, left, tdone, tlen = struct.unpack_from("<6H", a, 36)
    lines = [f"aac        setting {'on' if c[0] else 'off'}{' (write queued: ' + ('on' if c[2] else 'off') + ')' if c[1] & 1 else ''}; "
             f"{', '.join(flags) or 'no flags'}; codec configured: {codec}"]
    if a[1] == 1:
        lines.append(f"aac config {fmt_aac(a[2:8])} ({a[2:8].hex(' ')}); payload {bps / 1000:.1f} kbit/s (last second)")
    lines.append(f"aac media  {elems} elements, {hdr} headers refused, {skipped} packets skipped after a loss, "
                 f"{mark} markers on an unfinished element")
    if cap:
        lines.append(f"aac play   ring {used} of {cap} B, stage {stg} samples, frame left {left}; tables {tdone} of {tlen} B; "
                     f"{gaps} gaps decoded across, {odrops} elements dropped for ring")
    return "\n".join(lines)


def cmd_bt_aac(dev, setting):
    if not has_aac(dev):
        print("this image has no AAC endpoint (built without DSPI_BT_AAC)")
        return 1
    if setting is not None:
        dev.pset(RADIO_BT_AAC_CONFIG, bytes([1 if setting == "on" else 0]))
        for _ in range(50):
            if not bytes(dev.pget(RADIO_BT_AAC_CONFIG, length=4))[1] & 1:
                break
            time.sleep(0.1)
    print(fmt_bt_aac(bytes(dev.pget(RADIO_BT_AAC_STATUS, length=48)), bytes(dev.pget(RADIO_BT_AAC_CONFIG, length=4))))
    return 0


def cmd_bt_remote(dev, action):
    try:
        dev.pset(RADIO_BT_REMOTE, bytes([BT_REMOTE[action]]))
    except Exception as e:   # PagedStall: VC_ERR_STATE without an AVRCP channel, VC_ERR_BUSY queue full
        print(f"refused: {e}")
        return 1
    time.sleep(0.3)   # the phone's answer to the press
    print(fmt_bt_remote(bytes(dev.pget(RADIO_BT_REMOTE, length=8))))
    return 0


def cmd_bt_audio(dev, setting):
    if setting is not None:
        cur = get_wl_sources(dev)["rows"][WL_BT][1]
        if setting in ("auto", "manual"):   # the auto switch bit alone, the rest as stored
            cfg = cur | 8 if setting == "auto" else cur & ~8
        else:   # on and hidden keep the stored auto switch bit
            cfg = {"off": 0, "on": 7 | (cur & 8), "hidden": 5 | (cur & 8)}[setting]
        set_wl_source(dev, WL_BT, cfg)
    w = get_wl_sources(dev)
    r = bytes(dev.pget(RADIO_BT_AUDIO_STATUS, length=256))
    flags = " ".join(n for b, n in BT_AF if r[0] & b) or "off"
    op = struct.unpack_from("<H", r, 4)[0]
    print(f"bt audio   stored 0x{w['rows'][WL_BT][1]:02x} (1 on, 2 discoverable, 4 connectable, 8 auto switch)"
          f"{' (write queued)' if w['queued'] & (1 << WL_BT) else ''}; "
          f"live: {flags}; host {name_of(BT_HOST_STATES, r[1])}, last error {name_of(BT_HE, r[2])} "
          f"(detail 0x{r[3]:02x}, opcode 0x{op:04x}); scan wanted {r[6]} written {r[7]}; bonds stored {r[25]}")
    le = bytes(dev.pget(RADIO_BLE_STATUS, length=52))   # byte 1 bit 64: advertising held off by a Wi-Fi stream
    print(f"ble        advertising wanted {le[0] & 1} written {le[0] >> 2 & 1}"
          f"{' (held: Wi-Fi stream)' if le[1] & 64 else ''}; central {'connected' if le[0] & 8 else 'none'}")
    peer = ":".join(f"{b:02x}" for b in r[8:14])
    sig = struct.unpack_from("<b", r, 167)[0]   # dBm; -128 none
    print(f"link       phone {peer}, last disconnect reason 0x{r[14]:02x}, key size {r[15]}; AVDTP "
          f"{name_of(BT_AV, r[16] & 15)}, L2CAP channels open {r[17] & 15}; "
          f"signal {'none' if sig == -128 else f'{sig} dBm'}")
    rc = [n for b, n in ((16, "AVCTP open"), (32, "volume registered"), (64, "phone set volume"),
                         (128, "volume reply queued")) if r[17] & b]
    print(f"avrcp      {', '.join(rc) if rc else 'no AVCTP channel'}")
    print(fmt_bt_remote(bytes(dev.pget(RADIO_BT_REMOTE, length=8))))
    print(fmt_bt_now_playing(bytes(dev.pget(RADIO_BT_NOW_PLAYING, length=BT_NOW_PLAYING_LEN))))
    aac = has_aac(dev)
    if aac:
        print(fmt_bt_aac(bytes(dev.pget(RADIO_BT_AAC_STATUS, length=48)), bytes(dev.pget(RADIO_BT_AAC_CONFIG, length=4))))
    if any(r[18:22]) and not (aac and bytes(dev.pget(RADIO_BT_AAC_STATUS, length=48))[1] == 1):
        print(f"codec      {fmt_sbc(r[18:22])}; newest frame header {r[22]:02x} {r[23]:02x} {r[24]:02x} "
              f"(bitpool {r[23]})")
    pk, by, gaps, frames, ferr, maxgap, late = struct.unpack_from("<7I", r, 32)
    reorder, small, large, starts = struct.unpack_from("<4H", r, 60)
    hist = struct.unpack_from("<6H", r, 68)
    miss = struct.unpack_from("<7H", r, 80)
    ev = struct.unpack_from("<7H", r, 94)
    print(f"media      {pk} packets, {by} bytes, {gaps} missing, {reorder} reordered, sizes {small}..{large} B, "
          f"{frames} frames, {ferr} payload errors, {starts} starts")
    print(f"arrival    longest gap {maxgap / 1000:.1f} ms, worst lateness {late / 1000:.1f} ms; gaps "
          f"<10/<20/<50/<100/<200/longer ms: {'/'.join(str(x) for x in hist)}")
    print("depths     " + ", ".join(f"{d} ms: {m} late in {e} runs" for d, m, e in zip(BT_DEPTHS, miss, ev)))
    rin, rout, chunks = struct.unpack_from("<3I", r, 108)
    drops, ncount = struct.unpack_from("<2H", r, 120)
    n = struct.unpack_from(f"<{ncount}H", r, 124)
    seq_drops, resyncs = struct.unpack_from("<HB", r, 164)
    print(f"sequence   {seq_drops} packets discarded, {resyncs} restarts taken inside a stream")
    print(f"ring       {rin} records in, {rout} out, {chunks} chunks, {drops} dropped")
    print("counters   " + ", ".join(f"{name_of(BT_N, i)} {v}" for i, v in enumerate(n)))
    if len(r) >= 236 and r[169] & 1:
        print(fmt_bt_play(r))
    else:
        print("playout    Bluetooth is not the input")
    return 0


def fmt_bt_play(r):
    """Playout fields of RADIO.BT_AUDIO_STATUS (offset 168 on; 26 to 31 are its decode counts)."""
    flags = " ".join(n for b, n in BT_AF2 if r[169] & b)
    now, lo, hi, cap, depth, now10, ref10 = struct.unpack_from("<7H", r, 170)
    under, under_ms, late, over, trim, rx, dec, bad = struct.unpack_from("<8I", r, 184)
    ppm100 = struct.unpack_from("<i", r, 216)[0]
    cpu, wdec, wdel, filt10 = struct.unpack_from("<4H", r, 220)
    rate, sil_ms = struct.unpack_from("<2I", r, 228)
    wins, used, waits, inl = struct.unpack_from("<4H", r, 236) if len(r) >= 244 else (0, 0, 0, 0)
    peak = struct.unpack_from("<H", r, 30)[0]
    return "\n".join([
        f"playout    {name_of(BT_PLAY, r[168])} ({flags}) at {rate} Hz; fill now {now} frames ({now10 / 10:.1f} ms), "
        f"lowest {lo}, highest {hi}, ring {cap} frames, depth {depth} ms",
        f"clock      trim {ppm100 / 100:+.2f} ppm; filtered peak fill {filt10 / 10:.1f} ms against reference {ref10 / 10:.1f} ms; "
        f"{used} of {wins} windows used",
        f"faults     {under} underruns ({under_ms} ms), {late} late frames dropped, {over} overflow drops, "
        f"{trim} frames trimmed, {bad} bad frames; silence played {sil_ms} ms",
        f"frames     {rx} received, {dec} decoded; output peak {peak} (PCM16, last second)",
        f"cpu        decode, delivery and servo {cpu / 10:.1f} % of the last second; worst decode slice {wdec} us, "
        f"worst delivery {wdel} us; {waits} deliveries waited for decode, {inl} decoded inline",
    ])


def cmd_bt_inject(dev, spec):
    """DIAG.BT_INJECT: MODE[,JITTER_MS[,PPM[,STALL_MS]]]; mode 0 stops, 1 starts at 44.1 kHz, 2 at 48 kHz,
    3 and 4 the same in the iPhone pattern."""
    if spec is not None:
        v = [int(x) for x in spec.split(",")] + [0, 0, 0]
        dev.pset(DIAG_BT_INJECT, struct.pack("<BBhH", v[0], v[1], v[2], v[3]))
    r = bytes(dev.pget(DIAG_BT_INJECT, length=16))
    ppm, stall = struct.unpack_from("<hH", r, 2)
    sent, dur = struct.unpack_from("<II", r, 8)
    print(f"injector   mode {r[0]}, jitter {r[1]} ms, sender clock {ppm:+d} ppm, stall {stall} ms each 10 s; "
          f"{sent} packets sent, period {dur / 1e6:.4f} ms")
    return 0


VB_FLAGS = [(1, "on"), (2, "auto"), (4, "input"), (8, "locked"), (16, "stream"), (32, "holdoff"), (64, "buffer-lent"),
            (128, "codec-lent")]
VB_COUNTERS = "packets bytes lost late reordered duplicates foreign refused bad past_ring".split()


def get_vban(dev):
    """RADIO.VBAN_STATUS and RADIO.VBAN_NAME as a dict (layouts: firmware/DSPi/vendor/pages/radio.def)."""
    r = bytes(dev.pget(RADIO_VBAN_STATUS, length=134))
    n = bytes(dev.pget(RADIO_VBAN_NAME, length=34))
    s = lambda b: b.split(b"\0")[0].decode("latin-1")
    d = {"flags": r[0], "state": r[1], "ch": r[2], "fmt": r[3], "peer": ".".join(str(b) for b in r[4:8]),
         "name": s(r[12:28]), "name_queued": n[0] & 1, "want": s(n[2:18]), "stored_name": s(n[18:34]),
         "auto_flags": r[132], "ret": r[133]}
    d["port"], d["spp"] = struct.unpack_from("<HH", r, 8)
    d["rate"], d["lat_ms"], d["most_ms"], d["ring"], d["fill"] = struct.unpack_from("<IHHII", r, 28)
    d.update(zip(VB_COUNTERS, struct.unpack_from("<10I", r, 44)))
    d["max_gap"] = struct.unpack_from("<I", r, 84)[0]
    d["hist"] = list(struct.unpack_from("<6H", r, 88))
    d["underruns"], d["silent"], d["resyncs"], d["skips"], ppm, d["err_us"] = struct.unpack_from("<4Iii", r, 100)
    d["ppm"] = ppm / 100
    d["windows"], d["streams"], d["since_ms"] = struct.unpack_from("<HHI", r, 124)
    return d


def fmt_vban(d, row):
    live = " ".join(n for b, n in VB_FLAGS if d["flags"] & b) or "off"
    eff, stored = row[:2]
    lines = [f"vban       stored {'on' if stored & 1 else 'off'}, auto switch {'on' if stored & 8 else 'off'}; "
             f"stream name '{d['want']}'{' (write queued)' if d['name_queued'] else ''}; live: {live}; "
             f"auto: {'return armed' if d['auto_flags'] & 1 else 'no return'}"
             f"{', switch requested' if d['auto_flags'] & 2 else ''}"]
    if not d["flags"] & 4:
        return "\n".join(lines + ["           not the input: nothing more to show"])
    since = "never" if d["since_ms"] == 0xFFFFFFFF else f"{d['since_ms']} ms ago"
    lines += [f"stream     '{d['name']}' from {d['peer']}:{d['port']}, {d['rate']} Hz, {d['ch']} ch, {d['spp']} samples "
              f"a packet; playout {name_of(AP_PL_STATES, d['state'])}, latency {d['lat_ms']} ms (most {d['most_ms']}), "
              f"fill {d['fill']} of {d['ring']} frames; last packet {since}",
              "packets    " + ", ".join(f"{d[k]} {k.replace('_', ' ')}" for k in VB_COUNTERS),
              f"gaps       longest {d['max_gap']} us; <10/<20/<50/<100/<200/more ms: {'/'.join(map(str, d['hist']))}",
              f"playout    {d['underruns']} underruns, {d['silent']} silent frames, {d['resyncs']} resyncs, "
              f"{d['skips']} frames skipped, {d['streams']} streams",
              f"clock      trim {d['ppm']:+.2f} ppm, depth error {d['err_us']:+d} us, {d['windows']} windows"]
    return "\n".join(lines)


def cmd_vban(dev, setting, clear=False, name=None):
    if setting is not None:
        eff = get_wl_sources(dev)["rows"][WL_VBAN][0]
        bits = {"on": eff | 1, "off": eff & ~1, "auto": eff | 8, "manual": eff & ~8}[setting]
        set_wl_source(dev, WL_VBAN, bits)
    if name is not None:
        dev.pset(RADIO_VBAN_NAME, name.encode("latin-1")[:16] or b"\0")
    if clear:
        dev.pset(RADIO_VBAN_STATUS, bytes([1]))
    print(fmt_vban(get_vban(dev), get_wl_sources(dev)["rows"][WL_VBAN]))
    return 0


def cmd_airplay(dev, setting, clear=False, latency=None):
    if setting is not None:
        eff = get_wl_sources(dev)["rows"][WL_AIRPLAY][0]
        bits = {"on": eff | 1, "off": eff & ~1, "auto": eff | 8, "manual": eff & ~8}[setting]
        set_wl_source(dev, WL_AIRPLAY, bits)
    if clear or latency is not None:
        bits = (1 if clear else 0) | (2 if latency is not None else 0)
        dev.pset(RADIO_AIRPLAY_STREAM, struct.pack("<BH", bits, latency or 0))
    print(fmt_airplay(get_airplay(dev), get_airplay_row(dev)))
    for which in (0, 1):
        print(fmt_stream(get_airplay_stream(dev, which)))
    if clear:
        print("cleared")
    return 0


def cmd_path_prof(dev, mode, btc=None):
    """Bench split of the large-frame path and the AES bench job (DIAG.RADIO_PATH_PROF).
    btc writes the radio's btc_mode (Bluetooth coexistence) first, then reads it back with the power-save mode."""
    if btc is not None:
        dev.pset(DIAG_PATH_PROF, bytes([(mode or 0) | 0x20, btc]))
        time.sleep(0.3)
    elif mode is not None:
        dev.pset(DIAG_PATH_PROF, bytes([mode]))
    if mode is not None and mode & 0x10 or btc is not None:
        time.sleep(0.3)
    r = bytes(dev.pget(DIAG_PATH_PROF, length=56))
    frames = struct.unpack_from("<I", r, 0)[0]
    t = struct.unpack_from("<6H", r, 4)
    a = struct.unpack_from("<4H", r, 20)
    print(f"mode       {r[16]:#04x} (1 byte-wise checksum, 2 byte-wise sink sum, 4 old AES estimate, 8 one-block AES units)")
    print(f"frames     {frames}: checks+checksums last {t[0]} worst {t[1]} us, hook last {t[2]} worst {t[3]} us, "
          f"whole last {t[4]} worst {t[5]} us")
    print(f"aes bench  worst unit first in a step {a[0]} us, later unit {a[1]} us, packet boundary {a[2]} us, "
          f"steps past 100 us: {a[3]}")
    h = struct.unpack_from("<8H", r, 28)
    tags = " ".join(n for b, n in ((1, "mDNS"), (2, "TCP"), (4, "AirPlay-UDP"), (8, "large-frame")) if r[44] & b)
    print(f"paths      mDNS last {h[0]} worst {h[1]} us (at {h[2]} B), TCP worst {h[3]} us (at {h[4]} B), "
          f"AirPlay datagram worst {h[5]} us")
    print(f"airplay    worst job step {h[6]} us with no stream playing, {h[7]} us while one plays")
    print(f"worst pass delivered: {tags or 'none of these'}")
    pm = struct.unpack_from("<i", r, 48)[0]
    btc = struct.unpack_from("<i", r, 52)[0]
    pst = {0: "not asked (MODE | 16 asks)", 1: "asked", 2: f"PM{pm}, btc_mode {btc}", 3: f"query failed ({pm}, {btc})"}.get(r[45], str(r[45]))
    print(f"power save {pst}")
    return 0


def cmd_poll_peaks(dev, clear):
    """Bench wireless_poll() peaks per phase and the context of the overall worst call."""
    r = dev.pget(DIAG_POLL_PEAKS, length=60)
    peaks = struct.unpack_from("<5H", r, 0)
    worst, svc, wifi, bt, rest, since = struct.unpack_from("<5HI", r, 10)
    phase, wst, js0, js1, flags, io0, io1, bst = r[24:32]
    calls = struct.unpack_from("<5I", r, 32)
    bs0, bs1 = r[52], r[53]
    print(f"{'phase':12s} {'peak us':>8s} {'calls':>10s}")
    for n, p, c in zip(PHASE_NAMES, peaks, calls):
        print(f"{n:12s} {p:8d} {c:10d}")
    if len(r) >= 60:
        print(f"passes     {struct.unpack_from('<I', r, 56)[0]} main-loop passes, {sum(calls)} of them polled the radio")
    if not worst:
        print("worst      none recorded")
    else:
        joined = wst == 3
        print(f"worst      {worst} us, {since / 1000:.1f} s ago, phase {name_of(PHASE_NAMES, phase)}, "
              f"Wi-Fi {name_of(STATES, wst)}, BT {name_of(BT_STATE_NAMES, bst)}")
        print(f"split      service {svc} us, Wi-Fi scan+join {wifi} us, BT {bt} us, rest (LED, USB, bookkeeping) {rest} us")
        print(f"inside     {' '.join(n for b, n in POLL_FLAGS if flags & b) or 'nothing flagged'}; "
              f"ioctl {name_of(IOCTL_NAMES, io0)} -> {name_of(IOCTL_NAMES, io1)}; "
              f"join step {fmt_join_step(js0, joined)} -> {fmt_join_step(js1, joined)}; "
              f"BT step {name_of(BT_STEP_NAMES, bs0)} -> {name_of(BT_STEP_NAMES, bs1)}")
    if clear:
        dev.pset(DIAG_POLL_PEAKS)
        print("cleared")
    return 0


# DIAG.BT_PROF buckets in wire order: (name, parent or None, label). Nesting: current_architecture.md
# "Bluetooth core 0 time profiler (bench)". BT_PROF_NOTES are subsets shown under a line, never subtracted.
BT_PROF_BUCKETS = (
    ("POLL", None, "wireless poll"),
    ("POLL_IDLE", "POLL", "polls with no bus transaction"),
    ("SVC", "P_WIFI", "radio service"),
    ("BUS_OTHER", "POLL", "gSPI waits in the regions below"),
    ("BUS_BT", "CTL", "gSPI waits, Bluetooth ring"),
    ("BUS_IRQ", "SVC", "gSPI waits, interrupt check"),
    ("BUS_SVC", "SVC", "gSPI waits, rest of service"),
    ("CTL", "P_BT", "Bluetooth link step"),
    ("HOST_RX", "CTL", "HCI/ACL, L2CAP, AVDTP receive"),
    ("STORE", "HOST_RX", "frame ring store"),
    ("HOST_TX", "CTL", "HCI send build"),
    ("SNOOP", "CTL", "bench HCI capture"),
    ("EST", "P_BTAUDIO", "clock estimate"),
    ("SERVO", None, "clock servo"),
    ("DELIVER", None, "delivery"),
    ("INJECT", "DELIVER", "bench injector"),
    ("AHEAD", "DELIVER", "decode-ahead slices"),
    ("PULL", "DELIVER", "pull and copy"),
    ("PIPE", "DELIVER", "DSP pipeline (not Bluetooth)"),
    ("DEC_BEGIN", "AHEAD", "SBC frame begin"),
    ("DEC_UNPACK", "AHEAD", "SBC block unpack"),
    ("DEC_SYNTH", "AHEAD", "SBC block synthesis"),
    ("DEC_INLINE", "PULL", "SBC decode inside the pull"),
    ("P_BENCH", "POLL", "bench: snapshot, USB health, sink, peaks"),
    ("P_PRE", "POLL", "gate; stage, scan, notify, TCP owed if due"),
    ("P_WIFI", "POLL", "radio service; Wi-Fi, IP/DHCP when due"),
    ("P_BT", "POLL", "Bluetooth link poll and its gate"),
    ("P_LED", "POLL", "tail gate (full polls), LED heartbeat"),
    ("P_CTRL", "POLL", "UDP control poll"),
    ("P_AIRPLAY", "POLL", "AirPlay poll"),
    ("P_BTAUDIO", "POLL", "Bluetooth audio poll"),
    ("P_MDNS", "POLL", "mDNS poll"),
    ("P_TAIL", "POLL", "gate, TCP timers, idle check"),
    ("POLL_DEC", "POLL", "polls after a decode slice or pull"),
    ("IDLE_CTL", "POLL", "link step inside polls with no bus transaction"),
    ("POLL_LIGHT", "POLL", "light polls: housekeeping not due, skipped"),
    ("DLV_RAM", "DELIVER", "deliveries that never left RAM (no pull)"),
    ("RX_IRQ", "CTL", "ring interrupts acknowledged"),
    ("RX_SAFE", "CTL", "safety ring checks (no interrupt pending)"),
    ("RX_SAFE_HIT", "CTL", "safety checks that found a record"),
    ("XFER_START", "CTL", "payload reads started without waiting (count)"),
    ("XFER_CHECK", "P_WIFI", "payload read completion checks"),
    ("POLL_TIMER", "POLL", "polls woken by the deadline alone (no lease, line low)"),
    ("SVC_SKIP", "P_WIFI", "radio service calls skipped, nothing due (count)"),
    ("AV_RX", "HOST_RX", "AVDTP receive: media parse, statistics and the push"),
    ("FULL_HK", "POLL", "full polls: pre_due() or TCP due (count)"),
    ("FULL_FOLLOW", "POLL", "full polls: a Wi-Fi frame handed up last pass (count)"),
    ("FULL_AP", "POLL", "full polls: AirPlay timer (count)"),
    ("FULL_LED", "POLL", "full polls: LED heartbeat due or pending (count)"),
    ("FULL_IOCTL", "POLL", "full polls: an ioctl in flight (count)"),
    ("FULL_COEX", "POLL", "full polls: coexistence write owed (count)"),
    ("FULL_BENCH", "POLL", "full polls: bench-only terms (count)"),
    ("FULL_CTRL", "POLL", "full polls: UDP or BLE control due (count)"),
    ("FULL_MDNS", "POLL", "full polls: mDNS due (count)"),
    ("FULL_BTA", "POLL", "full polls: bt_audio_poll_due() (count)"),
    ("BTA_TICK", "POLL", "  of those: playout window tick (count)"),
    ("BTA_WIN", "POLL", "  of those: 1 s CPU window (count)"),
    ("BTA_START", "POLL", "  of those: stream start or playout not idle (count)"),
    ("BTA_LIVE", "POLL", "  of those: live flag to refresh (count)"),
    ("BTA_REACH", "POLL", "  of those: lease, auto-switch or reachability (count)"),
    ("RX_IRQ_EMPTY", "CTL", "ring checks owed by an interrupt or a skip that found nothing (us: since the last check)"),
    ("LED_PEND", "POLL", "  LED: its ioctl in flight (count)"),
    ("LED_QUIET", "POLL", "  LED: due, pass not busy at the gate (count)"),
    ("LED_LATE", "POLL", "  LED: due past the 100 ms defer (count)"),
    ("LED_HELD", "POLL", "LED blink held: ioctl busy, bus paused or no credit (count)"),
    ("LED_DEFER", "POLL", "LED blink deferred: busy pass (count)"),
    ("METER", None, "core 0 meter shares at read time (not a bucket)"),
)
# The P_LED to P_MDNS regions run only in full polls (housekeeping due); light polls file the gate in P_TAIL.
BT_PROF_NOTES = ("POLL_IDLE", "POLL_DEC", "IDLE_CTL", "POLL_LIGHT", "BUS_OTHER", "DLV_RAM", "RX_IRQ", "RX_SAFE",
                 "RX_SAFE_HIT", "XFER_START", "POLL_TIMER", "SVC_SKIP", "FULL_HK", "FULL_FOLLOW", "FULL_AP",
                 "FULL_LED", "FULL_IOCTL", "FULL_COEX", "FULL_BENCH", "FULL_CTRL", "FULL_MDNS", "FULL_BTA", "BTA_TICK",
                 "BTA_WIN", "BTA_START", "BTA_LIVE", "BTA_REACH", "RX_IRQ_EMPTY",
                 "LED_PEND", "LED_QUIET", "LED_LATE", "LED_HELD", "LED_DEFER")
BT_PROF_REGIONS = tuple(n for n, _, _ in BT_PROF_BUCKETS if n.startswith("P_"))
BT_PROF_META = ("METER",)   # filled at read time: radio share, Bluetooth share (Q8 percent), cpu0_load
BT_PROF_PAGE = 24           # buckets per DIAG.BT_PROF reply
BT_PROF_PROBE_CYCLES = 40   # estimated cost of one timed interval (two timer reads and the bucket update)


def cmd_bt_headroom(dev, clear):
    """Bench Bluetooth playout headroom (DIAG.BT_HEADROOM): print, then clear if asked."""
    pages = [bytes(dev.pget(DIAG_BT_HEADROOM, addr=i, length=256)) for i in (0, 1)]
    print(fmt_bt_headroom(*pages))
    try:   # the move trace page; firmware older than BT_HEADROOM_PAGES 3 refuses it
        print(fmt_bt_moves(bytes(dev.pget(DIAG_BT_HEADROOM, addr=BT_HEADROOM_PAGES - 1, length=256))))
    except Exception as e:   # noqa: BLE001
        print(f"moves      not available ({e})")
    if clear:
        dev.pset(DIAG_BT_HEADROOM)
        print("cleared")
    return 0


BT_HEADROOM_PAGES = 3   # firmware bt_audio.h; tools/radio_test/run.sh checks they agree
BT_MOVE_PATHS = {1: "pull gap at a pull", 2: "pull gap at a push", 3: "handshake", 4: "outputs' skip settled", 5: "flash restart"}


def fmt_bt_moves(r):
    """DIAG.BT_HEADROOM page 2: the last playout moves, oldest first. Moved samples > 0 were dropped."""
    _, _, _, rate = struct.unpack_from("<BBHI", r, 0)
    total = struct.unpack_from("<I", r, 8)[0]
    ms = lambda v: v * 1000.0 / rate   # noqa: E731
    out = [f"moves      last {min(total, 8)} of {total} since the clear (oldest first):"]
    for i in range(min(total, 8)):
        path, seq, a, b, _, us, moved = struct.unpack_from("<BBHHHIi", r, 16 + 16 * i)
        what = BT_MOVE_PATHS.get(path, f"path {path}")
        if path == 3:
            extra = f"drain to start {us / 1000:.2f} ms, slot 0 fill before the drain {a} fr, prefilled {b} fr"
        elif path in (1, 2):
            extra = f"gap {us / 1000:.2f} ms, cover {a / 1000:.2f} ms (an estimate the skip settles)"
        else:
            extra = f"outputs skipped {a} fr, gap estimates had dropped {b} smp"
        out.append(f"    #{seq:3d} {what:22s} moved {moved:+6d} smp ({ms(moved):+.2f} ms); {extra}")
    return "\n".join(out)


def hr_room(hist, share):
    """Smallest bin (frames of room) holding share of the windows, or None with no windows."""
    total, run = sum(hist), 0
    for b, n in enumerate(hist):
        run += n
        if total and run >= share * total:
            return b
    return None


def fmt_bt_headroom(r, r1):
    """Both pages of DIAG.BT_HEADROOM as text. Levels are relative to top, the fill a cut leaves."""
    flags, bins, spf, rate = struct.unpack_from("<BBHI", r, 0)
    secs, wins, hi, hi_ago, hi_ppm, ppm, hi_lost, lo = struct.unpack_from("<IIiIhhii", r, 8)
    drops, cuts, cut_smp, unders, top, cut_at, capf, _, ref, lost = struct.unpack_from("<6IHHii", r, 36)
    hist_hi = struct.unpack_from(f"<{bins}H", r, 72)
    hist_lo = struct.unpack_from(f"<{bins}H", r, 72 + 2 * bins)
    now, pauses, pause_smp = struct.unpack_from("<iII", r, 72 + 4 * bins)
    cuts_r = struct.unpack_from(f"<{bins}H", r1, 8)
    smp_r = struct.unpack_from(f"<{bins}I", r1, 92)
    fms = spf * 1000.0 / rate
    ms = lambda v: v * 1000.0 / rate   # noqa: E731
    none = -(1 << 31)
    state = [n for b, n in ((1, "Bluetooth selected"), (2, "running"), (4, "settled"), (8, "reference taken"))
             if flags & b] or ["Bluetooth not selected"]
    out = [f"state      {', '.join(state)}; {rate} Hz, {spf} samples a frame ({fms:.2f} ms)"]
    if flags & 1:
        room = capf - top / spf
        out.append(f"levels     top {top} samples ({ms(top):.1f} ms), cut at top + {(cut_at - top) / spf:.0f} frames, ring "
                   f"{capf} frames: {room:.1f} frames ({room * fms:.1f} ms) above top")
        out.append(f"           reference {'not taken' if ref == none else f'{ms(ref):+.1f} ms'} from top, "
                   f"queued now {ms(now):+.1f} ms, {ms(lost):.1f} ms added back since it last started running")
    out.append(f"windows    {wins} counted of {secs} closed since the clear (1 s each; only while running and settled)")
    if hi == none:
        out.append("highest    none yet")
    else:
        out.append(f"highest    {ms(hi):+.1f} ms ({hi / spf:+.2f} frames) above top, {hi_ago} s ago; trim then "
                   f"{hi_ppm / 100:+.2f} ppm (now {ppm / 100:+.2f}); {ms(hi_lost):.1f} ms of it added back")
    if lo != none:
        out.append(f"deepest    {ms(lo):.1f} ms ({lo / spf:.2f} frames) below top, real fill")
    out.append(f"removed    {drops} overflow drops, {cuts} cuts ({ms(cut_smp):.1f} ms), {unders} underruns, "
               f"{pauses} pull pauses and handshake moves ({ms(pause_smp):.1f} ms)")
    for name, hist in (("above top", hist_hi), ("below top", hist_lo)):
        out.append(f"{name}  windows by the whole frames their extreme reached (bin {bins - 1} is {bins - 1} and over):")
        last = max((b for b, n in enumerate(hist) if n), default=-1)
        for b in range(last + 1):
            if hist[b]:
                out.append(f"    {b:2d} fr {b * fms:6.1f} ms  {hist[b]:6d}  {100.0 * hist[b] / max(1, sum(hist)):6.2f} %")
    need = []
    for share in (1.0, 0.999, 0.99):
        b = hr_room(hist_hi, share)
        need.append("-" if b is None else f">= {b} fr" if b == bins - 1 else f"{b} fr ({b * fms:.1f} ms)")
    out.append(f"room       above top holding 100 %: {need[0]}, 99.9 %: {need[1]}, 99 %: {need[2]} of windows")
    out.append("cut at     cuts a playout would make if it cut back to top only past r frames (each run is "
               "the real one's input, so the servo did what it did here):")
    for b in range(bins):
        if cuts_r[b] or b in (0, 2) or (b and cuts_r[b - 1]):
            out.append(f"    r {b:2d} fr {b * fms:6.1f} ms  {cuts_r[b]:6d} cuts  {ms(smp_r[b]):8.1f} ms cut")
    last = max((b for b in range(bins) if cuts_r[b]), default=-1)   # not monotonic: an earlier cut can spare a later one
    first = last + 1 if last + 1 < bins else None
    out.append(f"           smallest r with no cut: {'over ' + str(bins - 1) if first is None else str(first)} frames"
               + ("" if first is None else f" ({first * fms:.1f} ms); the ring then needs top + r + one packet"))
    return "\n".join(out)


def cmd_bt_prof(dev, seconds):
    """Bench core 0 time split of Bluetooth playback (DIAG.BT_PROF): clear, wait, read, print."""
    dev.pset(DIAG_BT_PROF)
    time.sleep(seconds)
    pages = [bytes(dev.pget(DIAG_BT_PROF, addr=0, length=256))]
    for first in range(BT_PROF_PAGE, pages[0][12], BT_PROF_PAGE):
        pages.append(bytes(dev.pget(DIAG_BT_PROF, addr=first, length=256)))
    print(fmt_bt_prof(pages))
    return 0


def fmt_bt_prof(pages):
    r = pages[0]
    win_us, passes, hz = struct.unpack_from("<3I", r, 0)
    n, esz, flags = r[12], r[13], r[14]
    if n != len(BT_PROF_BUCKETS) or esz != 10:
        raise ProtocolError(f"DIAG.BT_PROF reports {n} buckets of {esz} B, this tool knows "
                            f"{len(BT_PROF_BUCKETS)} of 10 B")
    raw = {}
    for p in pages:
        first = p[15]
        for j in range(min(BT_PROF_PAGE, n - first)):
            raw[first + j] = struct.unpack_from("<IIH", p, 16 + 10 * j)
    b = {name: raw[i] for i, (name, _, _) in enumerate(BT_PROF_BUCKETS)}
    parent = {name: par for name, par, _ in BT_PROF_BUCKETS}
    label = {name: lab for name, _, lab in BT_PROF_BUCKETS}
    kids = {}
    for name, par, _ in BT_PROF_BUCKETS:
        if par and name not in BT_PROF_NOTES:
            kids.setdefault(par, []).append(name)
    win = max(win_us, 1)

    def depth(name):
        return 0 if parent[name] is None else 1 + depth(parent[name])

    order = []

    def walk(name):
        order.append(name)
        order.extend(k for k in BT_PROF_NOTES if parent[k] == name)
        for k in kids.get(name, ()):
            walk(k)

    for name, par, _ in BT_PROF_BUCKETS:
        if par is None and name not in BT_PROF_META:
            walk(name)
    fl = " ".join(t for m, t in ((1, "bench-capture"), (2, "BT-live"), (4, "injector")) if flags & m)
    out = [f"window     {win_us / 1e6:.3f} s, clk_sys {hz / 1e6:.1f} MHz, flags {fl or 'none'}",
           f"{'bucket (indented: inside the line it sits under)':46s} {'calls':>9s} {'total us':>11s} {'% core0':>8s} "
           f"{'excl %':>7s} {'avg us':>9s} {'worst us':>9s}"]
    for name in order:
        calls, us, worst = b[name]
        ex = "" if name in BT_PROF_NOTES else \
            f"{100.0 * (us - sum(b[k][1] for k in kids.get(name, ()))) / win:7.2f}"
        tag = "  " * depth(name) + label[name]
        out.append(f"{tag:46s} {calls:9d} {us:11d} {100.0 * us / win:8.2f} {ex:>7s} "
                   f"{us / calls if calls else 0.0:9.2f} {worst:9d}")
    top = b["POLL"][1] + b["SERVO"][1] + b["DELIVER"][1]
    out.append(f"passes     {passes} main-loop passes, {passes * 1e6 / win:.0f}/s; wireless polls "
               f"{b['POLL'][0] * 1e6 / win:.0f}/s, {b['POLL_IDLE'][0] * 1e6 / win:.0f}/s of them with no bus transaction")
    out.append(f"accounted  {100.0 * top / win:.2f} % (poll + servo + delivery); Bluetooth alone (less the DSP "
               f"pipeline) {100.0 * (top - b['PIPE'][1]) / win:.2f} %")
    out.append(f"remainder  {100.0 * (win - top) / win:.2f} % of core 0 in no bucket (USB, the rest of the main "
               "loop, interrupts, waiting)")
    out.append(f"cpu meter  decode-ahead + pull = {100.0 * (b['AHEAD'][1] + b['PULL'][1]) / win:.2f} %, the "
               "intervals bt_audio_cpu_q8 sums with the servo ticks (SERVO also holds the checks that tick nothing)")
    rq8, bq8, load = b["METER"]
    out.append(f"meter now  cpu0_load {load} %; radio share {rq8 / 256:.2f} % (against wireless poll "
               f"{100.0 * b['POLL'][1] / win:.2f} % above), Bluetooth share {bq8 / 256:.2f} %; last 1 s window at the read")
    frames = b["DEC_BEGIN"][0]
    if frames:
        f = [b[k][1] / frames for k in ("DEC_BEGIN", "DEC_UNPACK", "DEC_SYNTH")]
        out.append(f"decode     {frames} frames begun ahead: {sum(f):.1f} us per frame in the decoder (begin "
                   f"{f[0]:.1f}, unpack {f[1]:.1f}, synthesis {f[2]:.1f}); {b['DEC_INLINE'][0]} decoder calls inline")
    polls = b["POLL"][0]
    if polls:
        def per(name):
            return (b[name][1] - sum(b[k][1] for k in kids.get(name, ()))) / polls
        rest = (b["POLL"][1] - sum(b[k][1] for k in BT_PROF_REGIONS)) / polls
        out.append("per poll   exclusive us per wireless poll: " +
                   ", ".join(f"{k[2:].lower()} {per(k):.1f}" for k in BT_PROF_REGIONS) +
                   f"; poll remainder {rest:.2f} (bench bookkeeping is not paid by release builds)")
        dn, dus = b["POLL_DEC"][0], b["POLL_DEC"][1]
        on, ous = polls - dn, b["POLL"][1] - dus
        out.append(f"cold check {dn} polls after a decode slice or pull avg {dus / dn if dn else 0.0:.1f} us; "
                   f"{on} other polls avg {ous / on if on else 0.0:.1f} us")
        ln, lus = b["POLL_LIGHT"][0], b["POLL_LIGHT"][1]
        fn, fus = polls - ln, b["POLL"][1] - lus
        out.append(f"gate       {ln} light polls avg {lus / ln if ln else 0.0:.1f} us; {fn} full polls "
                   f"avg {fus / fn if fn else 0.0:.1f} us")
        idle = b["POLL_IDLE"][0]
        if idle:
            ic = b["IDLE_CTL"]
            out.append(f"idle polls {idle} avg {b['POLL_IDLE'][1] / idle:.1f} us; {ic[0]} of them ran a link step "
                       f"(avg {ic[1] / ic[0] if ic[0] else 0.0:.1f} us of link step each)")
    dc, dr = b["DELIVER"], b["DLV_RAM"]
    if dc[0]:
        out.append(f"delivery   {dr[0]} of {dc[0]} calls returned from RAM (avg {dr[1] / dr[0] if dr[0] else 0.0:.2f} us, "
                   f"worst {dr[2]} us); the rest pulled or ran the injector")
    ri, rs, rh, hrx = b["RX_IRQ"][0], b["RX_SAFE"][0], b["RX_SAFE_HIT"][0], b["HOST_RX"][0]
    if ri or rs:
        out.append(f"ring gate  {ri} interrupts acknowledged for {hrx} records received; {rs} safety checks "
                   f"({rs * 1e6 / win:.0f}/s, avg {b['RX_SAFE'][1] / rs if rs else 0.0:.1f} us), {rh} of them found a "
                   "record the interrupt had not announced yet")
    xs, xc = b["XFER_START"][0], b["XFER_CHECK"]
    if xs:
        out.append(f"payload    {xs} reads started without waiting ({xs / hrx if hrx else 0.0:.1f} per record), "
                   f"{xc[0]} completion checks avg {xc[1] / xc[0] if xc[0] else 0.0:.1f} us, worst {xc[2]} us")
    pt, sk, sv = b["POLL_TIMER"], b["SVC_SKIP"][0], b["SVC"][0]
    out.append(f"deadline   {pt[0]} polls woken by the timer alone ({pt[0] * 1e6 / win:.0f}/s, avg "
               f"{pt[1] / pt[0] if pt[0] else 0.0:.1f} us); radio service skipped in {sk} of {sk + sv} UP passes")
    probes = sum(b[k][0] for k in b if k not in BT_PROF_NOTES + BT_PROF_META) + b["DEC_UNPACK"][0]   # a block also marks its midpoint
    if hz:
        out.append(f"overhead   about {100.0 * probes * BT_PROF_PROBE_CYCLES / hz * 1e6 / win:.2f} % of core 0: "
                   f"{probes} timed intervals at ~{BT_PROF_PROBE_CYCLES} cycles each (estimate)")
    return "\n".join(out)


NAME_CHECK = "Radio Name Check \u00e9".encode()   # dummy, with a two-byte UTF-8 character


def bt_audio_raw(dev):
    r = bytes(dev.pget(RADIO_BT_AUDIO_STATUS, length=256))
    ncount, = struct.unpack_from("<H", r, 122)
    return dict(host=r[1], av=r[16] & 15, flags=r[0], n=struct.unpack_from(f"<{ncount}H", r, 124))


def snoop_names(dev):
    """Bench builds: Write_Local_Name and EIR names sent since the last radio restart, if the log had room."""
    pages = dev.paged_commands()
    if (DIAG_BT_SNOOP & 0xFF) not in pages.get(DIAG_PAGE, (frozenset(), frozenset()))[0]:
        return None
    from tools.radio.bt_snoop_dump import parse, read_log
    log, dropped = read_log(dev)
    seen = []
    for r in parse(log):
        d = r["data"]
        if r["dir"] or r["type"] != 1 or len(d) < 6:
            continue
        op = d[0] | d[1] << 8
        if op == 0x0C13:
            seen.append(("name", d[3:].split(b"\0")[0]))
        elif op == 0x0C52 and d[5] == 0x09:
            seen.append(("EIR", d[6:5 + d[4]]))
    return seen, dropped


def cmd_name_check(dev):
    """Renames the unit to a dummy over USB, reads back every radio name that has a readback, restores the name."""
    raw = bytes(dev.pget(SYS_DEVICE_NAME, length=32))
    orig = raw.split(b"\0")[0]
    fails = []

    def check(cond, msg):
        print(("ok    " if cond else "FAIL  ") + msg)
        if not cond:
            fails.append(msg)

    def until(fn, timeout_s):
        end = time.monotonic() + timeout_s
        while True:
            v = fn()
            if v or time.monotonic() >= end:
                return v
            time.sleep(0.05)

    m0, a0, b0 = get_mdns(dev), get_airplay(dev), bt_audio_raw(dev)
    advertised = bool(a0["flags"] & 0x10)
    bt_ready = b0["host"] == 2
    print(f"before: name {orig!r}; mDNS {name_of(MDNS_STATES, m0['state'])} host label {m0['label']}; AirPlay "
          f"{'advertised' if advertised else 'not advertised'}; Bluetooth host {name_of(BT_HOST_STATES, b0['host'])}, "
          f"AVDTP {name_of(BT_AV, b0['av'])}")
    try:
        t0 = time.monotonic()
        dev.pset(SYS_DEVICE_NAME, NAME_CHECK + b"\0")
        got = bytes(dev.pget(SYS_DEVICE_NAME, length=32)).split(b"\0")[0]
        check(got == NAME_CHECK, f"SYS.DEVICE_NAME reads back the dummy ({got!r})")
        if bt_ready:
            cmds = BT_N.index("cmds")
            b1 = until(lambda: (lambda b: b if b["n"][cmds] >= b0["n"][cmds] + 2 else None)(bt_audio_raw(dev)), 2.0)
            check(b1 is not None, f"Bluetooth: name and EIR written ({time.monotonic() - t0:.2f} s)")
            b1 = b1 or bt_audio_raw(dev)
            keep = [BT_N.index(k) for k in ("disconnects", "conns", "cmd_fails")]
            check(all(b1["n"][i] == b0["n"][i] for i in keep) and b1["av"] == b0["av"] and b1["host"] == 2,
                  "Bluetooth: no disconnect, no failed command, AVDTP state and host state unchanged")
            sn = snoop_names(dev)
            if sn is None:
                print("info  Bluetooth: no HCI capture in this build, names on air not read back")
            elif not any(v == NAME_CHECK for _, v in sn[0]):
                print(f"info  Bluetooth: HCI capture full or missed it ({sn[1]} records dropped)")
            else:
                kinds = {k for k, v in sn[0] if v == NAME_CHECK}
                check(kinds == {"name", "EIR"}, f"Bluetooth: HCI capture shows the dummy in {sorted(kinds)}")
        else:
            print(f"skip  Bluetooth: host {name_of(BT_HOST_STATES, b0['host'])}, the init script will read the name")
        if advertised:
            m1 = until(lambda: (lambda m: m if m["probes"] >= m0["probes"] + 3 else None)(get_mdns(dev)), 3.0)
            check(m1 is not None and m1["responses"] > m0["responses"],
                  f"AirPlay: goodbye sent, new name probed ({time.monotonic() - t0:.2f} s)")
            m2 = until(lambda: (lambda m: m if m["state"] == 4 else None)(get_mdns(dev)), 5.0)
            a1 = get_airplay(dev)
            check(m2 is not None and a1["flags"] & 0x10, f"AirPlay: announced again ({time.monotonic() - t0:.2f} s)")
            m2 = m2 or get_mdns(dev)
            check(m2["renames"] == m0["renames"], f"mDNS: no name conflict (renames {m2['renames']})")
        else:
            print("skip  AirPlay: not advertised, nothing to re-announce")
        m3 = get_mdns(dev)
        check(m3["label"] == m0["label"], f"mDNS host label unchanged ({m3['label']}): it carries the MAC, not the name")
        print("info  UDP DISCOVER reads the name live: check with tools/radio/udp_ctrl.py discover from the network")
    finally:
        try:
            dev.pset(SYS_DEVICE_NAME, orig + b"\0")
            back = bytes(dev.pget(SYS_DEVICE_NAME, length=32)).split(b"\0")[0]
            print(f"restored device name {orig!r}" + ("" if back == orig else f" BUT it reads back {back!r}"))
            if back != orig:
                fails.append("restore")
        except Exception as e:  # noqa: BLE001
            print(f"WARNING: could not restore device name {orig!r}: {e}")
            fails.append("restore")
    print(f"name check: {len(fails)} failed")
    return 1 if fails else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--watch", nargs="?", const=1.0, type=float, metavar="SECONDS")
    ap.add_argument("--restart", type=int, metavar="N")
    ap.add_argument("--pause-test", action="store_true")
    ap.add_argument("--runs", type=int, default=100)
    ap.add_argument("--verify", action="store_true")
    ap.add_argument("--flash-stress", action="store_true")
    ap.add_argument("--count", type=int, default=50)
    ap.add_argument("--bt", action="store_true", help="also require Bluetooth READY with BD_ADDR = MAC + 1")
    ap.add_argument("--usb", action="store_true", help="bench USB counters and the previous boot's copy")
    ap.add_argument("--wifi", action="store_true", help="Wi-Fi join state and stored settings")
    ap.add_argument("--poll-peaks", action="store_true", help="bench wireless poll peaks per phase")
    ap.add_argument("--net", action="store_true",
                    help="DHCP lease and IP counters; with --restart also wait for a lease after each restart")
    ap.add_argument("--mdns", action="store_true", help="mDNS responder state, host name and counters")
    ap.add_argument("--name-check", action="store_true",
                    help="rename the unit to a dummy over USB, read back each radio name, restore the name")
    ap.add_argument("--airplay", nargs="?", const="", choices=["", "on", "off", "auto", "manual"],
                    help="AirPlay receiver status; on or off stores the enable first, auto or manual its auto switch")
    ap.add_argument("--vban", nargs="?", const="", choices=["", "on", "off", "auto", "manual"],
                    help="VBAN input status (RP2350 AirPlay images); on or off stores the enable first, auto or manual "
                         "its auto switch; --clear clears its counters")
    ap.add_argument("--vban-name", metavar="NAME",
                    help="with --vban: store the stream name its auto switch takes (empty: none)")
    ap.add_argument("--bt-audio", nargs="?", const="", choices=["", "on", "off", "hidden", "auto", "manual"],
                    help="Bluetooth audio sink status; on (discoverable, connectable), hidden (connectable only) "
                         "or off stores the setting first; auto lets a phone reach the unit whatever the input and "
                         "switch the input to Bluetooth when it starts playing, manual (the default) keeps it "
                         "unreachable unless Bluetooth is the input")
    ap.add_argument("--bt-aac", nargs="?", const="", choices=["", "on", "off"],
                    help="Bluetooth AAC endpoint (DSPI_BT_AAC images): status; on or off stores the setting first "
                         "(a stream already configured keeps its codec until the phone reconnects)")
    ap.add_argument("--bt-remote", choices=list(BT_REMOTE),
                    help="send an AVRCP transport command to the connected phone, then print its answer and the "
                         "delay report state")
    ap.add_argument("--bt-now-playing", action="store_true",
                    help="the connected phone's track title, artist, album, play status, elapsed time and length (AVRCP)")
    ap.add_argument("--bt-inject", nargs="?", const="", metavar="MODE[,JITTER,PPM,STALL]",
                    help="bench: Bluetooth tone injector (Bluetooth must be the input); 0 stops, 1 starts at "
                         "44.1 kHz, 2 at 48 kHz, 3 and 4 the same in an iPhone's arrival pattern; jitter and stall "
                         "in ms, the sender clock in ppm")
    ap.add_argument("--bt-prof", nargs="?", const=10.0, type=float, metavar="SECONDS",
                    help="bench (DSPI_BT_PROF builds): clear the Bluetooth core 0 time split, wait SECONDS "
                         "(default 10), then print it")
    ap.add_argument("--bt-headroom", nargs="?", const="", choices=["", "clear"],
                    help="bench: Bluetooth playout headroom above the line (drops and cuts added back), per-window "
                         "histograms and the cuts each candidate room would have made; clear restarts them after printing")
    ap.add_argument("--path-prof", nargs="?", const=-1, type=int, metavar="MODE",
                    help="bench: large-frame and AES step split; MODE sets the A/B switches and clears "
                         "(16 also reads the power-save mode and btc_mode)")
    ap.add_argument("--btc-mode", type=int, metavar="N",
                    help="bench: write the radio's btc_mode (Bluetooth coexistence), then read it back")
    ap.add_argument("--renew", choices=["renew", "rebind", "expire"],
                    help="bench: force a DHCP renewal, rebind or expiry now and wait for the lease")
    ap.add_argument("--clear", action="store_true",
                    help="with --poll-peaks: clear them after reading; with --airplay: clear every AirPlay counter")
    ap.add_argument("--latency", type=int, metavar="MS",
                    help="with --airplay: fixed latency of the next stream (0 the ring's default, else 20 to 2000)")
    ap.add_argument("--scan", nargs="?", const="", metavar="SSID",
                    help="scan for Wi-Fi networks; an SSID also probes for that (hidden) network")
    ap.add_argument("--wifi-test", choices=["formats", "store", "enable", "factory", "forget-bt", "forget", "all"],
                    help="credential-free Wi-Fi checks with dummy values (factory and forget need a bench build; "
                         "forget-bt and all erase every Bluetooth pairing)")
    ap.add_argument("--country", action="store_true",
                    help="bench: what the radio allows under the country in use (valid channels, per-channel "
                         "flags for 1, 6, 11, 12, 13, 14, transmit power); no restart")
    a = ap.parse_args(argv)
    try:
        dev = DspiDevice()
        check_pages(dev, [DIAG_BUS_PAUSE] if a.pause_test else [DIAG_UPLOAD_VERIFY] if a.verify else
                    [DIAG_USB_HEALTH] if a.usb else [DIAG_POLL_PEAKS] if a.poll_peaks else
                    [DIAG_NET_RENEW] if a.renew else [DIAG_BT_INJECT] if a.bt_inject is not None else
                    [DIAG_BT_PROF] if a.bt_prof is not None else
                    [DIAG_BT_HEADROOM] if a.bt_headroom is not None else
                    [DIAG_RADIO_CTRL] if a.wifi_test in ("factory", "forget", "all") else
                    [DIAG_RADIO_COUNTRY] if a.country else [])
        if a.usb:
            return cmd_usb(dev)
        if a.airplay is not None:
            return cmd_airplay(dev, a.airplay or None, a.clear, a.latency)
        if a.vban is not None:
            return cmd_vban(dev, a.vban or None, a.clear, a.vban_name)
        if a.bt_audio is not None:
            return cmd_bt_audio(dev, a.bt_audio or None)
        if a.bt_aac is not None:
            return cmd_bt_aac(dev, a.bt_aac or None)
        if a.bt_remote:
            return cmd_bt_remote(dev, a.bt_remote)
        if a.bt_now_playing:
            return cmd_bt_now_playing(dev)
        if a.bt_inject is not None:
            return cmd_bt_inject(dev, a.bt_inject or None)
        if a.bt_prof is not None:
            return cmd_bt_prof(dev, a.bt_prof)
        if a.bt_headroom is not None:
            return cmd_bt_headroom(dev, a.bt_headroom == "clear")
        if a.path_prof is not None or a.btc_mode is not None:
            m = None if a.path_prof is None or a.path_prof < 0 else a.path_prof
            return cmd_path_prof(dev, m, a.btc_mode)
        if a.poll_peaks:
            return cmd_poll_peaks(dev, a.clear)
        if a.restart:
            return cmd_restart(dev, a.restart, a.bt, a.net)
        if a.name_check:
            return cmd_name_check(dev)
        if a.mdns:
            print(fmt_mdns(get_mdns(dev)))
            return 0
        if a.net or a.renew:
            return cmd_net(dev, a.renew)
        if a.country:
            return cmd_country(dev)
        if a.wifi:
            used, refused_cc = get_country(dev)
            print(fmt_wifi(get_wifi(dev), get_ssid(dev)))
            print(f"country    {used}{' (the radio refused the fixed code, fell back)' if refused_cc else ''}")
            return 0
        if a.wifi_test:
            return cmd_wifi_test(dev, a.wifi_test)
        if a.scan is not None:
            return cmd_scan(dev, a.scan or None)
        if a.watch is not None:
            return cmd_watch(dev, a.watch)
        if a.restart:
            return cmd_restart(dev, a.restart, a.bt)
        if a.pause_test:
            return cmd_pause_test(dev, a.runs)
        if a.verify:
            return cmd_verify(dev)
        if a.flash_stress:
            return cmd_flash_stress(dev, a.count, a.bt)
        return cmd_status(dev, a.bt)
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
