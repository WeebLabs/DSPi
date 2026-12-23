"""
DspiDevice: the QA suite's single USB vendor-control transport (VID/PID as in tools/dspi_poke). It speaks
only the paged protocol (Documentation/commands.md): pget/pset name a command as PAGE.NAME or its ID.
Refusals raise PagedStall carrying the VC_* reason, a vanished device raises Disconnected.
Control-plane only: no audio streaming, no isochronous endpoints.
"""

from __future__ import annotations

import json
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import usb.core
    import usb.util
except ImportError:  # pragma: no cover
    sys.exit("pyusb not installed.  Run: pip install pyusb  (macOS also needs `brew install libusb`)")


# --- USB constants (match dspi_poke.py) -------------------------------------

VID, PID = 0x2E8B, 0xFEAA
VENDOR_IFACE = 2
BM_VENDOR_IN = 0xC1   # device -> host (vendor | interface)
BM_VENDOR_OUT = 0x41  # host   -> device

SYS_PAGE = 0x01
SYS_PROTOCOL_INFO = 0x0110
SYS_LAST_RESULT = 0x0114
PROTOCOL_MAGIC = b"DSPi"

VC_RESULTS = {
    0x00: "VC_OK", 0x10: "VC_ERR_UNKNOWN", 0x11: "VC_ERR_DIRECTION", 0x12: "VC_ERR_LENGTH",
    0x13: "VC_ERR_ADDRESS", 0x14: "VC_ERR_VALUE", 0x15: "VC_ERR_UNSUPPORTED", 0x16: "VC_ERR_BLOCKED",
    0x17: "VC_ERR_BUSY", 0x18: "VC_ERR_STATE", 0x19: "VC_ERR_PIN_INVALID", 0x1A: "VC_ERR_PIN_IN_USE",
}
VC_CODES = {v: k for k, v in VC_RESULTS.items()}


def paged_windex(page: int) -> int:
    """The one place the page carrier is defined (plan 11.1 may move it off wIndex)."""
    return ((page & 0xFF) << 8) | VENDOR_IFACE


# --- Exceptions -------------------------------------------------------------

class Stall(Exception):
    """The firmware refused/stalled the control transfer (libusb pipe error)."""

    def __init__(self, request, direction, errno, message):
        self.request = request   # bRequest, or the command ID for a PagedStall
        self.direction = direction
        self.errno = errno
        super().__init__(f"STALL on {direction} 0x{request:02X}: {message}")


class PagedStall(Stall):
    """A paged request STALLed. `result` is the VC_* code from SYS.LAST_RESULT, None if unreadable."""

    def __init__(self, cmd_id, direction, addr, errno, message, result=None):
        self.cmd_id = cmd_id
        self.addr = addr
        self.result = result
        self.result_name = VC_RESULTS.get(result, f"0x{result:02X}") if result is not None else None
        why = f" [{self.result_name}]" if self.result_name else ""
        super().__init__(cmd_id, direction, errno, f"addr 0x{addr:04X}{why}: {message}")


class Disconnected(Exception):
    """The device vanished from the bus (crash / re-enumeration / unplug)."""


class Timeout(Exception):
    """A transfer kept timing out even after retries (device wedged, not a stall)."""


class ProtocolError(Exception):
    """The device does not speak the paged protocol (SYS.PROTOCOL_INFO STALLed or lacked "DSPi")."""


# --- Repo files -------------------------------------------------------------

def _find_repo_file(rel: Path) -> Path | None:
    for start in (Path(__file__).resolve().parent, Path.cwd().resolve()):
        for parent in (start, *start.parents):
            cand = parent / rel
            if cand.is_file():
                return cand
    return None


def _find_config_h() -> Path | None:
    return _find_repo_file(Path("firmware") / "DSPi" / "config.h")


REGISTRY_REL = Path("Documentation") / "protocol" / "dspi_commands.json"


# --- Paged command metadata -------------------------------------------------

@dataclass(frozen=True)
class CommandInfo:
    page: int
    cmd: int
    name: str            # PAGE.NAME
    has_get: bool
    has_set: bool
    addr: str            # contract ADDR_KIND token, "?" when unknown
    get_len: object      # int, "var" or None
    source: str          # "registry" or "numeric"

    @property
    def id(self) -> int:
        return (self.page << 8) | self.cmd


_REGISTRY_CACHE: dict = {}


def load_registry(path=None) -> dict[str, CommandInfo]:
    """{PAGE.NAME: CommandInfo} from dspi_commands.json; {} when the file is absent or unreadable."""
    if isinstance(path, dict):
        return _registry_from_json(path)
    key = str(path) if path else "default"
    if key not in _REGISTRY_CACHE:
        p = Path(path) if path else _find_repo_file(REGISTRY_REL)
        try:
            _REGISTRY_CACHE[key] = _registry_from_json(json.loads(p.read_text())) if p else {}
        except (OSError, ValueError, KeyError, TypeError):
            _REGISTRY_CACHE[key] = {}
    return _REGISTRY_CACHE[key]


def _registry_from_json(doc: dict) -> dict[str, CommandInfo]:
    out = {}
    for pg in doc.get("pages", []):
        for c in pg.get("commands", []):
            name = f"{pg['mnemonic']}.{c['name']}"
            out[name] = CommandInfo(pg["page"], c["cmd"], name, bool(c.get("get")), bool(c.get("set")),
                                    c.get("addr", "?"), c.get("get_len"), "registry")
    return out


def resolve_command(cmd, registry=None) -> CommandInfo:
    """Numeric IDs always resolve, names only through the registry (dspi_commands.json)."""
    if isinstance(cmd, CommandInfo):
        return cmd
    if isinstance(cmd, int):
        if not 0 <= cmd <= 0xFFFF:
            raise ValueError(f"command ID out of range: {cmd:#x}")
        for info in load_registry(registry).values():
            if info.id == cmd:
                return info
        return CommandInfo(cmd >> 8, cmd & 0xFF, f"0x{cmd:04X}", True, True, "?", None, "numeric")
    name = str(cmd).upper()
    table = load_registry(registry)
    if name in table:
        return table[name]
    raise KeyError(f"unknown paged command {cmd!r} (not in dspi_commands.json)")


@dataclass(frozen=True)
class LastResult:
    cmd_id: int
    direction: str       # "SET" or "GET"
    result: int
    wvalue: int

    @property
    def result_name(self) -> str:
        return VC_RESULTS.get(self.result, f"0x{self.result:02X}")


# --- The device wrapper -----------------------------------------------------

class DspiDevice:
    def __init__(self, timeout_ms: int = 1500, usb_dev=None, registry=None):
        dev = usb_dev if usb_dev is not None else usb.core.find(idVendor=VID, idProduct=PID)
        if dev is None:
            raise Disconnected(
                f"no DSPi at {VID:04X}:{PID:04X}. Is it plugged in and not held by another app?")
        self.dev = dev
        self.timeout = timeout_ms
        self.registry = registry
        # Count every transfer for the report.
        self.gets = 0
        self.sets = 0
        # Re-enumerations on benign commands are themselves a finding, so they are counted.
        self.reenumerations = 0
        self._paged_ok = None   # None until SYS.PROTOCOL_INFO has been probed
        self._paged_cmds = None  # {page: (GET cmds, SET cmds)} read from the device once

    def _reacquire(self) -> bool:
        try:
            usb.util.dispose_resources(self.dev)
        except Exception:  # noqa: BLE001
            pass
        d = usb.core.find(idVendor=VID, idProduct=PID)
        if d is not None:
            self.dev = d
            self.reenumerations += 1
            self._paged_ok = None   # may be different firmware now
            self._paged_cmds = None
            return True
        return False

    # -- transfers -----------------------------------------------------------

    # Transient timeouts (errno 60 ETIMEDOUT / 110) happen when the device is
    # briefly busy with a deferred pipeline reset (type switch, pin move, bulk
    # apply) during which it disables the USB control IRQ.  These are NOT stalls
    # and NOT crashes, so retry a few times before giving up.
    _TIMEOUT_RETRIES = 4
    _TIMEOUT_BACKOFF_S = 0.15
    _REACQUIRE_ATTEMPTS = 6
    _REACQUIRE_BACKOFF_S = 0.4

    def _xfer(self, direction, request, wvalue, windex, data_or_len):
        bm = BM_VENDOR_IN if direction == "GET" else BM_VENDOR_OUT
        timeouts = 0
        reacquires = 0
        while True:
            try:
                return self.dev.ctrl_transfer(bm, request, wvalue, windex, data_or_len, timeout=self.timeout)
            except usb.core.USBError as e:
                msg = str(e)
                errno = getattr(e, "errno", None)
                # ENODEV: a re-enumeration staled the handle. Re-acquire and retry.
                if errno == 19 or "No such device" in msg or "no device" in msg.lower():
                    if reacquires < self._REACQUIRE_ATTEMPTS:
                        reacquires += 1
                        time.sleep(self._REACQUIRE_BACKOFF_S)
                        self._reacquire()
                        continue
                    raise Disconnected(f"device gone during {direction} 0x{request:02X} "
                                       f"after {reacquires} re-acquire attempts: {msg}") from e
                # Transient busy window during a deferred reset.
                if errno in (60, 110) or "timed out" in msg.lower() or "timeout" in msg.lower():
                    if timeouts < self._TIMEOUT_RETRIES:
                        timeouts += 1
                        time.sleep(self._TIMEOUT_BACKOFF_S)
                        continue
                    raise Timeout(f"{direction} 0x{request:02X} timed out after "
                                  f"{timeouts} retries: {msg}") from e
                # EPIPE / everything else on a healthy session => protocol stall.
                raise Stall(request, direction, errno, msg) from e

    def raw_request(self, bm_request_type: int, request: int, wvalue: int, windex: int, data_or_len,
                    timeout_ms: int | None = None):
        """One control request sent exactly as given: no page carrier, probe, retry or re-acquire, and a
        USBError propagates. Only tests/paged_page0.py uses it, to prove requests outside the paged scheme STALL."""
        if bm_request_type & 0x80:
            self.gets += 1
        else:
            self.sets += 1
        r = self.dev.ctrl_transfer(bm_request_type, request, wvalue, windex, data_or_len,
                                   timeout=self.timeout if timeout_ms is None else timeout_ms)
        return bytes(r) if bm_request_type & 0x80 else r

    def paged_commands(self) -> dict:
        """{page: (GET cmd set, SET cmd set)} from SYS.PAGE_LIST / PAGE_COMMANDS, read once per handle.
        Empty on firmware without the dispatcher. A failed read is not cached, so it is retried."""
        if self._paged_cmds is not None:
            return self._paged_cmds
        if self._paged_ok is None:
            self.protocol_info()
        if not self._paged_ok:
            self._paged_cmds = {}
            return self._paged_cmds
        try:
            pl = self.pget(0x0111, length=256)
            out = {}
            for page in pl[0::2]:
                bm = self.pget(0x0112, page, 64)
                bits = [{i for i in range(256) if bm[half + i // 8] >> (i % 8) & 1} for half in (0, 32)]
                out[page] = (frozenset(bits[0]), frozenset(bits[1]))
        except (Stall, Timeout):
            return {}
        self._paged_cmds = out
        return out

    # -- paged commands ------------------------------------------------------

    def resolve(self, cmd) -> CommandInfo:
        return resolve_command(cmd, self.registry)

    def _require_paged(self):
        # 1.1.6 ignores wIndex and would run a paged command as the old opcode
        # with the same number, some of them destructive, so probe first (plan 5.14).
        if self._paged_ok is None:
            self.protocol_info()
        if not self._paged_ok:
            raise ProtocolError("device does not answer SYS.PROTOCOL_INFO, so it predates the paged protocol: "
                                "this harness needs DSPi firmware 1.1.7 or later and sends it nothing else")

    def pget(self, cmd, addr: int = 0, length: int | None = None) -> bytes:
        """GET a paged command by PAGE.NAME or ID. Length defaults to the table's fixed reply size."""
        info = self.resolve(cmd)
        self._require_paged()
        if length is None:
            length = info.get_len if isinstance(info.get_len, int) and info.get_len > 0 else 256
        self.gets += 1
        try:
            return bytes(self._xfer("GET", info.cmd, addr, paged_windex(info.page), length))
        except Stall as e:
            raise self._paged_stall(info, "GET", addr, e) from e

    def pset(self, cmd, data: bytes = b"", addr: int = 0) -> int:
        """SET a paged command by PAGE.NAME or ID. Raises PagedStall carrying the VC_* reason."""
        info = self.resolve(cmd)
        self._require_paged()
        self.sets += 1
        try:
            return self._xfer("SET", info.cmd, addr, paged_windex(info.page), bytes(data))
        except Stall as e:
            raise self._paged_stall(info, "SET", addr, e) from e

    def _paged_stall(self, info: CommandInfo, direction: str, addr: int, e: Stall) -> PagedStall:
        try:
            lr = self.last_result()
        except Timeout:
            lr = None
        # LAST_RESULT is per transport, so another USB host can overwrite it.
        ok = lr is not None and lr.cmd_id == info.id and lr.direction == direction and lr.wvalue == addr
        return PagedStall(info.id, direction, addr, e.errno, f"{info.name} refused",
                          lr.result if ok else None)

    def last_result(self) -> LastResult | None:
        """SYS.LAST_RESULT, or None where it STALLs (firmware without the dispatcher)."""
        if self._paged_ok is None:
            self.protocol_info()
        if not self._paged_ok:
            return None
        try:
            self.gets += 1
            r = bytes(self._xfer("GET", SYS_LAST_RESULT & 0xFF, 0, paged_windex(SYS_PAGE), 8))
        except Stall:
            return None
        if len(r) < 6:
            return None
        cmd_id, dirb, res, wv = struct.unpack_from("<HBBH", r)
        return LastResult(cmd_id, "GET" if dirb == 1 else "SET", res, wv)

    def protocol_info(self) -> dict | None:
        """Probe SYS.PROTOCOL_INFO: None on a STALL (1.1.6 or older), parsed fields otherwise."""
        try:
            self.gets += 1
            r = bytes(self._xfer("GET", SYS_PROTOCOL_INFO & 0xFF, 0, paged_windex(SYS_PAGE), 16))
        except Stall:
            self._paged_ok = False
            return None
        if len(r) < 16 or r[:4] != PROTOCOL_MAGIC:
            self._paged_ok = False
            raise ProtocolError(f"SYS.PROTOCOL_INFO without the DSPi magic: {r.hex()}")
        major, minor, pages, flags, max_set, max_get, reserved = struct.unpack_from("<BBBBHHI", r, 4)
        self._paged_ok = True
        return {"magic": r[:4].decode(), "major": major, "minor": minor, "page_count": pages,
                "flags": flags, "max_set": max_set, "max_get": max_get, "reserved": reserved}

    # -- typed paged helpers -------------------------------------------------

    def pget_u8(self, cmd, addr: int = 0) -> int:
        return self.pget(cmd, addr, 1)[0]

    def pget_u16(self, cmd, addr: int = 0) -> int:
        return struct.unpack("<H", self.pget(cmd, addr, 2))[0]

    def pget_u32(self, cmd, addr: int = 0) -> int:
        return struct.unpack("<I", self.pget(cmd, addr, 4))[0]

    def pget_i32(self, cmd, addr: int = 0) -> int:
        return struct.unpack("<i", self.pget(cmd, addr, 4))[0]

    def pget_f32(self, cmd, addr: int = 0) -> float:
        return struct.unpack("<f", self.pget(cmd, addr, 4))[0]

    def pget_str(self, cmd, addr: int = 0, length: int = 32) -> bytes:
        """Raw bytes up to the first NUL (caller decodes)."""
        return self.pget(cmd, addr, length).split(b"\x00", 1)[0]

    def pset_u8(self, cmd, val: int, addr: int = 0) -> int:
        return self.pset(cmd, struct.pack("<B", val & 0xFF), addr)

    def pset_u16(self, cmd, val: int, addr: int = 0) -> int:
        return self.pset(cmd, struct.pack("<H", val & 0xFFFF), addr)

    def pset_u32(self, cmd, val: int, addr: int = 0) -> int:
        return self.pset(cmd, struct.pack("<I", val & 0xFFFFFFFF), addr)

    def pset_i32(self, cmd, val: int, addr: int = 0) -> int:
        return self.pset(cmd, struct.pack("<i", val), addr)

    def pset_f32(self, cmd, val: float, addr: int = 0) -> int:
        return self.pset(cmd, struct.pack("<f", val), addr)

    def pget_ready(self, cmd, addr: int = 0, length: int | None = None, retries: int = 3) -> bytes:
        """pget that must succeed, retried through wait_ready() across a deferred-reset busy window.
        Never use it where a refusal is the expected answer: the retry would hide it."""
        for attempt in range(retries):
            try:
                return self.pget(cmd, addr, length)
            except (Stall, Timeout, ProtocolError):
                if attempt == retries - 1:
                    raise
                self.wait_ready()
                time.sleep(0.05)

    def is_alive(self) -> bool:
        """One SYS.PLATFORM read answered cleanly."""
        try:
            return len(self.pget("SYS.PLATFORM", length=7)) == 7
        except (Stall, Disconnected, Timeout, ProtocolError, usb.core.USBError):
            return False

    def wait_ready(self, timeout_s: float = 4.0, poll_s: float = 0.1) -> bool:
        """Poll SYS.PLATFORM until it answers. A deferred restart (type switch, pin move, bulk apply, preset
        load) briefly blocks control transfers, so only a device that never recovers reports False."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                if len(self.pget("SYS.PLATFORM", length=7)) == 7:
                    return True
            except Disconnected:
                return False
            except ProtocolError:
                # A probe that STALLed inside the busy window cached "not paged"; probe again.
                self._paged_ok = None
            except (Stall, Timeout):
                pass
            time.sleep(poll_s)
        return False


# --- UDP control transport (radio builds, Documentation/current_architecture.md "UDP control transport") --

UDP_PORT_DEFAULT = 43715          # firmware CTRL_WIRE_PORT_DEFAULT (provisional)
UDP_SYNC = 0xA5
UDP_SET, UDP_GET, UDP_DISCOVER, UDP_HELLO, UDP_BYE, UDP_NOTIFY = 0x01, 0x02, 0x10, 0x20, 0x21, 0x40
UDP_TAKEN = 0x41                  # control-taken notice: 6-byte header, then the new holder's name[24]
UDP_TELEM = 0x42                  # telemetry push: 13-byte header, then sections (never a reply)
UDP_IN_USE = 0x0A
UDP_STATUS = {0x00: "OK", 0x01: "BUSY", 0x04: "BULK_LOCKED", 0x05: "CRC_ERROR", 0x06: "OVERSIZE",
              0x07: "FRAME_ERROR", 0x08: "AUTH", 0x09: "DISABLED", 0x0A: "IN_USE"}
UDP_NAME_LEN = 24


def udp_name(b: bytes) -> str:
    """A NUL-padded display name from the wire."""
    return b.split(b"\0", 1)[0].decode("utf-8", errors="replace")


def udp_hello_payload(client_id: bytes, name: str, take: bool = False) -> bytes:
    """HELLO payload: client ID[8], name[24] UTF-8 NUL padded, flags (bit 0 take control)."""
    n = name.encode("utf-8")[:UDP_NAME_LEN]
    return bytes(client_id) + n.ljust(UDP_NAME_LEN, b"\0") + bytes([1 if take else 0])
UDP_RETRY_S = (0.15, 0.3, 0.6, 1.2)   # resend the same sequence number after each wait
UDP_CHUNK = 512
STORE_ALL_PARAMS, STORE_ALL_PARAMS_CHUNK = 0x0240, 0x0241


class UdpLink:
    """One UDP control peer: 20-byte request header with the 8-byte token, retries on the same sequence
    number. drop_reply is a test hook: the probability that a received reply is ignored and resent. It never
    ignores the reply to the last send, so only real losses end in Timeout."""

    def __init__(self, host: str, token: bytes, port: int = UDP_PORT_DEFAULT, drop_reply: float = 0.0,
                 rng=None, client_id: bytes | None = None, name: str = ""):
        import random
        import socket
        self.addr = (host, port)
        self.client_id = bytes(client_id) if client_id else None   # None: legacy HELLO, no payload
        self.name = name
        self.taken = []            # (time, new holder's name) from control-taken notices
        self.token = bytes(token)
        if len(self.token) != 8:
            raise ValueError("the token is 8 bytes")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = random.randrange(0x10000)
        self.drop_reply = drop_reply
        self.rng = rng or random.Random()
        self.sent = self.resent = self.dropped = 0
        self.sent_by = {}          # datagrams per request type
        self.replies_by = {}       # (request type, status) -> every reply datagram received, stale or not
        self.calls_by = {}         # (request type, accepted status or None on Timeout) -> request() calls
        self.notes = []            # notification packets seen while waiting for replies
        self.telem = []            # (arrival time, datagram) of telemetry pushes seen while waiting
        self.rtts = []

    def close(self):
        self.sock.close()

    def _next_seq(self):
        self.seq = (self.seq + 1) & 0xFFFF
        return self.seq

    def frame(self, kind, breq=0, wvalue=0, windex=0, wlength=0, payload=b"", seq=None, token=None):
        seq = self._next_seq() if seq is None else seq
        tok = self.token if token is None else token
        return seq, struct.pack("<BBH8sBBHHH", UDP_SYNC, kind, seq, tok, breq, 0, wvalue, windex, wlength) + payload

    def _recv(self, seq, deadline):
        import socket
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            self.sock.settimeout(left)
            try:
                d, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                return None
            if len(d) >= 6 and d[0] == UDP_SYNC and d[1] == UDP_NOTIFY:
                n = struct.unpack_from("<H", d, 4)[0]
                self.notes.append((time.monotonic(), d[6:6 + n]))
                continue
            if len(d) >= 6 and d[0] == UDP_SYNC and d[1] == UDP_TAKEN:
                self.taken.append((time.monotonic(), udp_name(d[6:6 + UDP_NAME_LEN])))
                continue
            if len(d) >= 2 and d[0] == UDP_SYNC and d[1] == UDP_TELEM:
                self.telem.append((time.monotonic(), bytes(d)))
                continue
            if len(d) < 8 or d[0] != UDP_SYNC:
                continue
            k = (d[1] & 0x7F, d[4])
            self.replies_by[k] = self.replies_by.get(k, 0) + 1
            if struct.unpack_from("<H", d, 2)[0] != seq:
                continue   # a late reply to an earlier attempt
            n = struct.unpack_from("<H", d, 6)[0]
            return d[1], d[4], bytes(d[8:8 + n])

    def request(self, kind, breq=0, wvalue=0, windex=0, wlength=0, payload=b"", token=None,
                retries=UDP_RETRY_S):
        """(reply type, status, payload); Timeout after the retry schedule. Retries keep the sequence."""
        seq, d = self.frame(kind, breq, wvalue, windex, wlength, payload, token=token)
        t0 = time.monotonic()
        ignored = 0
        for i, wait in enumerate(retries):
            self.sock.sendto(d, self.addr)
            self.sent += 1
            self.sent_by[kind] = self.sent_by.get(kind, 0) + 1
            if i:
                self.resent += 1
            r = self._recv(seq, time.monotonic() + wait)
            if r is None:
                continue
            if self.drop_reply and i < len(retries) - 1 and self.rng.random() < self.drop_reply:
                self.dropped += 1
                ignored += 1
                continue
            self.rtts.append(time.monotonic() - t0)
            self.calls_by[(kind, r[1])] = self.calls_by.get((kind, r[1]), 0) + 1
            return r
        self.calls_by[(kind, None)] = self.calls_by.get((kind, None), 0) + 1
        raise Timeout(f"UDP {kind:#x} 0x{breq:02X} seq {seq}: no reply after {len(retries)} sends"
                      + (f" ({ignored} ignored by drop_reply)" if ignored else ""))

    def hello(self, take: bool = False):
        """Status of a HELLO (with the client ID and name when the link has an ID). IN_USE leaves the holder's
        name in self.holder."""
        payload = udp_hello_payload(self.client_id, self.name, take) if self.client_id else b""
        _t, st, data = self.request(UDP_HELLO, wlength=len(payload), payload=payload)
        self.holder = udp_name(data) if st == UDP_IN_USE else None
        return st

    def bye(self):
        return self.request(UDP_BYE)[1]

    def wait_notes(self, secs):
        """Collect notifications for secs seconds."""
        deadline = time.monotonic() + secs
        while self._recv(-1, deadline) is not None:
            pass
        return self.notes


def local_broadcasts():
    """Directed broadcast address of each local IPv4 interface, from ifconfig or ip. [] when neither runs."""
    import re
    import subprocess
    for cmd in (["ifconfig"], ["ip", "-4", "-o", "addr"]):
        try:
            text = subprocess.run(cmd, capture_output=True, text=True, timeout=2).stdout
        except (OSError, subprocess.SubprocessError):
            continue
        out = []
        for m in re.finditer(r"(?:broadcast|Bcast:|brd)\s*(\d+\.\d+\.\d+\.\d+)", text):
            if m.group(1) not in out and m.group(1) != "255.255.255.255":
                out.append(m.group(1))
        if out:
            return out
    return []


def discover(host=None, port=UDP_PORT_DEFAULT, wait_s=1.0):
    """DISCOVER (no token). [(ip, parsed reply)], one per address; empty when nothing answers. With no host
    it goes to 255.255.255.255 and to each interface's directed broadcast: with a VPN up, macOS routes the
    limited broadcast into the tunnel. Fields past the first 48 B are read only when the reply carries them."""
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    seq = 0x5150
    d = struct.pack("<BBH8sBBHHH", UDP_SYNC, UDP_DISCOVER, seq, bytes(8), 0, 0, 0, 0, 0)
    for to in [host] if host else ["255.255.255.255"] + local_broadcasts():
        try:
            s.sendto(d, (to, port))
        except OSError:
            pass
    out, seen = [], set()
    deadline = time.monotonic() + wait_s
    while True:
        left = deadline - time.monotonic()
        if left <= 0:
            break
        s.settimeout(left)
        try:
            d, a = s.recvfrom(2048)
        except socket.timeout:
            break
        if len(d) >= 8 + 48 and d[0] == UDP_SYNC and d[1] == 0x90 and a[0] not in seen:
            seen.add(a[0])
            p = d[8:]
            r = {"wire": p[0], "platform": p[1], "version": tuple(p[2:6]), "vc_major": p[6],
                 "flags": p[7], "mac": p[8:14].hex(":"), "port": struct.unpack_from("<H", p, 14)[0],
                 "name": p[16:48].split(b"\0", 1)[0].decode(errors="replace"), "bytes": len(d)}
            if len(p) >= 64:
                r["serial"] = p[48:64].decode("ascii", errors="replace")
            r["token_required"], r["token_provisioned"] = bool(p[7] & 1), bool(p[7] & 2)
            if len(p) >= 97:
                r["open"] = bool(p[64] & 1)
                r["held"] = bool(p[64] & 2)
                if r["held"]:
                    r["holder_id"] = p[65:73].hex()
                    r["holder"] = udp_name(p[73:97])
            out.append((a[0], r))
    s.close()
    return out


class UdpStall(Stall):
    """A non-OK status over UDP. status is the wire byte: a VC_* result or a transport code."""

    def __init__(self, request, direction, status):
        self.status = status
        name = VC_RESULTS.get(status) or UDP_STATUS.get(status, f"0x{status:02X}")
        super().__init__(request, direction, None, f"status {name}")


class UdpDspiDevice(DspiDevice):
    """DspiDevice over the UDP control transport. The paged API is unchanged; refusals carry the status
    byte directly. STORE.ALL_PARAMS, which no datagram holds, is moved with STORE.ALL_PARAMS_CHUNK."""

    _BUSY_RETRY_S = 3.0
    CHUNK = UDP_CHUNK   # STORE.ALL_PARAMS_CHUNK size; BLE uses 256 (its messages are 276 B)

    def __init__(self, host: str, token: bytes, port: int = UDP_PORT_DEFAULT, timeout_ms: int = 1500,
                 registry=None, link: UdpLink | None = None):
        self.link = link or UdpLink(host, token, port)
        self.dev = None
        self.timeout = timeout_ms
        self.registry = registry
        self.gets = self.sets = self.reenumerations = 0
        self._paged_ok = None
        self._paged_cmds = None
        self.busy_retries = 0

    def _reacquire(self) -> bool:
        return False

    def _xfer(self, direction, request, wvalue, windex, data_or_len):
        page = windex >> 8
        cid = (page << 8) | request
        is_get = direction == "GET"
        if cid == STORE_ALL_PARAMS:
            return self._bulk(is_get, data_or_len)
        size = data_or_len if is_get else len(data_or_len)
        if cid == STORE_ALL_PARAMS_CHUNK and size > self.CHUNK:
            return self._split_chunk(is_get, wvalue, windex, data_or_len)
        kind = UDP_GET if is_get else UDP_SET
        payload = b"" if is_get else bytes(data_or_len)
        wlen = data_or_len if is_get else len(payload)
        deadline = time.monotonic() + self._BUSY_RETRY_S
        while True:
            _t, st, data = self.link.request(kind, request, wvalue, windex & 0xFF00, wlen, payload)
            if st in (0x01, 0x04) and time.monotonic() < deadline:   # transport busy: the command never ran
                self.busy_retries += 1
                time.sleep(0.02)
                continue
            if st != 0:
                raise UdpStall(request, direction, st)
            return data if is_get else len(payload)

    def _split_chunk(self, is_get, off, windex, n_or_data):
        """A USB-sized chunk (up to 2048) as consecutive 512-byte chunks: the session needs no gap."""
        if is_get:
            out = b""
            while len(out) < n_or_data:
                part = self._xfer("GET", STORE_ALL_PARAMS_CHUNK & 0xFF, off + len(out), windex,
                                  min(self.CHUNK, n_or_data - len(out)))
                out += part
                if len(part) < self.CHUNK:
                    break
            return out
        data = bytes(n_or_data)
        for o in range(0, len(data), self.CHUNK):
            self._xfer("SET", STORE_ALL_PARAMS_CHUNK & 0xFF, off + o, windex, data[o:o + self.CHUNK])
        return len(data)

    def _chunk(self, is_get, off, n_or_data):
        deadline = time.monotonic() + self._BUSY_RETRY_S
        while True:
            try:
                return self._xfer("GET" if is_get else "SET", STORE_ALL_PARAMS_CHUNK & 0xFF, off,
                                  (STORE_ALL_PARAMS_CHUNK >> 8) << 8, n_or_data)
            except UdpStall as e:
                if e.status != 0x17 or time.monotonic() >= deadline:
                    raise
                self.busy_retries += 1
                time.sleep(0.05)

    def _bulk(self, is_get, data_or_len):
        try:
            if is_get:
                out = b""
                while len(out) < data_or_len:
                    part = self._chunk(True, len(out), min(self.CHUNK, data_or_len - len(out)))
                    if not part:
                        break
                    out += part
                return out
            data = bytes(data_or_len)
            for off in range(0, len(data), self.CHUNK):
                self._chunk(False, off, data[off:off + self.CHUNK])
            return len(data)
        except UdpStall as e:
            raise UdpStall(STORE_ALL_PARAMS & 0xFF, "GET" if is_get else "SET", e.status) from e

    def _paged_stall(self, info, direction, addr, e):
        st = getattr(e, "status", None)
        return PagedStall(info.id, direction, addr, None, f"{info.name} refused",
                          st if st is not None and st >= 0x10 else None)

    def raw_request(self, bm_request_type, request, wvalue, windex, data_or_len, timeout_ms=None):
        import usb.core
        is_get = bool(bm_request_type & 0x80)
        if is_get:
            self.gets += 1
        else:
            self.sets += 1
        _t, st, data = self.link.request(UDP_GET if is_get else UDP_SET, request, wvalue, windex & 0xFF00,
                                         data_or_len if is_get else len(data_or_len),
                                         b"" if is_get else bytes(data_or_len))
        if st != 0:
            raise usb.core.USBError(f"UDP status 0x{st:02X}", errno=32)
        return data if is_get else len(data_or_len)
