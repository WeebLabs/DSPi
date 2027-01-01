"""
Native paged tests for the Control Surfaces page (plan section 5.10). Record writes use empty
records, claim no GPIO and are put back in every outcome.
"""

import struct

from ..framework import Skip, test
from ..helpers import expect_stall, registry, require_page
from ._cs import (AUX_TYPES, CS, binding, cs_limits, cs_settle, cs_snapshot, cs_status, display_page, ir_cmd, macro_step,
                  put_record, restore_records)

INVALID_VALUE, INVALID_TARGET = 0x14, 0x17
INVALID_AUX = 0x26
NO_IR = 0x1E
TYPE_IR = 7

# Known-valid records of the golden scripts (tools/dspi_test/golden/script_*.json).
IR_REC = ir_cmd(3, 4, code=0x00FF12ED)
STEP0 = macro_step(3, 5, value=1)
STEP1 = macro_step(9, 4, pre_delay=10)
PAGE_REC = display_page(17, targets=0x02, flags=0x09, label=b"GoldPage")


def _raw_no_dirty(dev):
    """CS.STATUS without the dirty byte, which clears whenever an earlier change saves itself."""
    raw = cs_status(dev)["raw"]
    return raw[:3] + raw[4:]


@test("paged_cs")
def pcs_command_info_matches_registry(dev, profile, chk):
    """SYS.COMMAND_INFO and PAGE_COMMANDS for every CS command match the generated registry."""
    require_page(dev, CS)
    page = next((p for p in registry(dev)["pages"] if p["page"] == CS), None)
    if page is None:
        raise Skip("registry has no CS page")
    gets, sets = dev.paged_commands()[CS]
    for c in page["commands"]:
        chk.eq(c["cmd"] in gets, bool(c["get"]), f"GET bit of CS.{c['name']}")
        chk.eq(c["cmd"] in sets, bool(c["set"]), f"SET bit of CS.{c['name']}")
        r = dev.pget(0x0113, addr=(CS << 8) | c["cmd"], length=8)
        flags, get_len, smin, smax, _akind, has = struct.unpack("<HHBBBB", r)
        want = 0xFFFF if c["get_len"] == "var" else (c["get_len"] or 0)
        chk.eq(get_len, want if c["get"] else 0, f"CS.{c['name']} get_len")
        chk.eq((smin, smax), (c["set_min"], c["set_max"]), f"CS.{c['name']} SET bounds")
        chk.eq(has & 3, (1 if c["get"] else 0) | (2 if c["set"] else 0), f"CS.{c['name']} directions")
    chk.eq(sorted((gets | sets) - {c["cmd"] for c in page["commands"]}), [], "no unlisted CS command")


@test("paged_cs")
def pcs_reads_shape(dev, profile, chk):
    """Every CS GET has its table size; MACRO agrees with MACRO_HEADER + MACRO_STEP, AUX_ALL with AUX_STATE/LEVEL."""
    require_page(dev, CS)
    lim = cs_limits(dev)
    chk.eq(len(dev.pget("CS.CAPS")), 51, "CAPS length")
    for n in range(lim["nouns"]):
        d = dev.pget("CS.NOUN_DESC", addr=n)
        if chk.eq(len(d), 12, f"NOUN_DESC {n} length"):
            lo, hi = struct.unpack_from("<hh", d, 4)
            chk.ok(lo <= hi, f"NOUN_DESC {n} min_q {lo} <= max_q {hi}")
    st = dev.pget("CS.STATUS")
    chk.eq(len(st), 41, "STATUS length")
    chk.member(st[3], (0, 1), "STATUS dirty flag")
    chk.eq(dev.pget("CS.EXT_STATUS")[:2], bytes([lim["macros"], lim["steps"]]), "EXT_STATUS limits")
    chk.eq(len(dev.pget("CS.EXT_STATUS")), 12, "EXT_STATUS length")
    chk.ok(len(dev.pget("CS.IR_LEARN_STATUS")) > 0, "IR_LEARN_STATUS answers")
    aux_all = dev.pget("CS.AUX_ALL")
    chk.eq(len(aux_all), 48, "AUX_ALL length")
    for s in range(lim["slots"]):
        b = dev.pget("CS.BINDING", addr=s)
        chk.eq(len(b), 24, f"BINDING {s} length")
        nm = dev.pget("CS.SLOT_NAME", addr=s)
        chk.ok(len(nm) == 32 and b"\0" in nm, f"SLOT_NAME {s} is 32 NUL-terminated bytes: {nm!r}")
        if b[0] in AUX_TYPES:
            chk.eq(dev.pget("CS.AUX_STATE", addr=s), aux_all[s:s + 1], f"AUX_STATE {s} == AUX_ALL")
            chk.eq(dev.pget("CS.AUX_LEVEL", addr=s), aux_all[16 + 2 * s:18 + 2 * s], f"AUX_LEVEL {s} == AUX_ALL")
        else:
            expect_stall(chk, lambda: dev.pget("CS.AUX_STATE", addr=s), "VC_ERR_STATE", f"AUX_STATE {s}, not an aux")
            expect_stall(chk, lambda: dev.pget("CS.AUX_LEVEL", addr=s), "VC_ERR_STATE", f"AUX_LEVEL {s}, not an aux")
    for i in range(lim["ir"]):
        chk.eq(len(dev.pget("CS.IR_CMD", addr=i)), 16, f"IR_CMD {i} length")
    for m in range(lim["macros"]):
        mac = dev.pget("CS.MACRO", addr=m)
        chk.eq(len(mac), 132, f"MACRO {m} length")
        chk.eq(dev.pget("CS.MACRO_HEADER", addr=m), mac[:33] + bytes(3), f"MACRO_HEADER {m} == header, reserved 0")
        for k in range(lim["steps"]):
            chk.eq(dev.pget("CS.MACRO_STEP", addr=(k << 8) | m), mac[36 + 12 * k:48 + 12 * k],
                   f"MACRO_STEP {k} of macro {m}")
    caps = dev.pget("CS.DISPLAY_CAPS")
    chk.eq(len(caps), 4, "DISPLAY_CAPS length")
    chk.eq(caps[2:], b"\0\0", "DISPLAY_CAPS reserved")
    cfg = dev.pget("CS.DISPLAY_CONFIG")
    chk.eq(len(cfg), 12, "DISPLAY_CONFIG length")
    chk.ok(cfg[1] < caps[0], f"DISPLAY_CONFIG home page {cfg[1]} below the page count {caps[0]}")
    chk.ok(cfg[10] == 0 or 10 <= cfg[10] <= 250, f"DISPLAY_CONFIG scroll step {cfg[10]} is 0 or 10-250")
    chk.eq(cfg[11], 0, "DISPLAY_CONFIG reserved")
    pwr = dev.pget("CS.DISPLAY_POWER")
    chk.eq(len(pwr), 4, "DISPLAY_POWER length")
    chk.ok(pwr[2] <= 3 and pwr[3] == 0, f"DISPLAY_POWER flags {pwr[2]:#04x} known, reserved {pwr[3]} is 0")
    for p in range(lim["pages"]):
        pg = dev.pget("CS.DISPLAY_PAGE", addr=p)
        chk.eq(len(pg), 24, f"DISPLAY_PAGE {p} length")
        chk.eq(pg[23:], b"\0", f"DISPLAY_PAGE {p} label ends in NUL")
    ds = dev.pget("CS.DISPLAY_STATUS")
    chk.eq(len(ds), 8, "DISPLAY_STATUS length")
    chk.in_range(ds[0], 0, 3, "display init state")
    chk.ok(ds[1] < caps[0] or ds[1] == 0xFF, f"display current page {ds[1]}")
    chk.ok(ds[2] < 0x0C, f"display flags {ds[2]:#04x}: none unknown, not dimmed and off at once")
    chk.ok(ds[3] < caps[1], f"display model {ds[3]} below the model count {caps[1]}")
    chk.eq(ds[6:], b"\0\0", "DISPLAY_STATUS reserved")


@test("paged_cs")
def pcs_address_errors(dev, profile, chk):
    """Out-of-range addresses STALL with VC_ERR_ADDRESS before any handler runs; CS.STATUS is untouched."""
    require_page(dev, CS)
    lim = cs_limits(dev)
    before = _raw_no_dirty(dev)
    bad_get = [("CS.NOUN_DESC", lim["nouns"]), ("CS.BINDING", lim["slots"]), ("CS.SLOT_NAME", lim["slots"]),
               ("CS.SLOT_NAME", 0x0100), ("CS.IR_CMD", lim["ir"]),
               ("CS.MACRO", lim["macros"]), ("CS.MACRO_HEADER", lim["macros"]),
               ("CS.MACRO_STEP", lim["steps"] << 8), ("CS.MACRO_STEP", lim["macros"]),
               ("CS.AUX_STATE", lim["slots"]), ("CS.AUX_LEVEL", lim["slots"]), ("CS.DISPLAY_PAGE", lim["pages"])]
    bad_get += [(n, 1) for n in ("CS.CAPS", "CS.STATUS", "CS.EXT_STATUS", "CS.IR_LEARN_STATUS", "CS.AUX_ALL",
                                 "CS.DISPLAY_CONFIG", "CS.DISPLAY_CAPS", "CS.DISPLAY_STATUS", "CS.DISPLAY_POWER")]
    for name, a in bad_get:
        expect_stall(chk, lambda: dev.pget(name, addr=a), "VC_ERR_ADDRESS", f"GET {name} @0x{a:04X}")
    bad_set = [("CS.BINDING", lim["slots"], 24), ("CS.SLOT_NAME", lim["slots"], 4), ("CS.IR_CMD", lim["ir"], 16),
               ("CS.MACRO_HEADER", lim["macros"], 36),
               ("CS.MACRO_STEP", lim["steps"] << 8, 12), ("CS.MACRO_FIRE", lim["macros"], 0),
               ("CS.AUX_STATE", lim["slots"], 1), ("CS.AUX_LEVEL", lim["slots"], 2),
               ("CS.DISPLAY_PAGE", lim["pages"], 24), ("CS.DISPLAY_CONFIG", 1, 12),
               ("CS.DISPLAY_POWER", 1, 4),
               ("CS.MACRO_CANCEL", 1, 0), ("CS.IR_LEARN_CANCEL", 1, 0)]
    for name, a, n in bad_set:
        expect_stall(chk, lambda: dev.pset(name, bytes(n), addr=a), "VC_ERR_ADDRESS", f"SET {name} @0x{a:04X}")
    chk.eq(_raw_no_dirty(dev), before, "CS.STATUS unchanged by refused requests")


@test("paged_cs")
def pcs_length_and_direction(dev, profile, chk):
    """Payloads outside each SET's bounds give VC_ERR_LENGTH, the wrong direction VC_ERR_DIRECTION."""
    require_page(dev, CS)
    before = _raw_no_dirty(dev)
    bad_len = [("CS.BINDING", 23), ("CS.BINDING", 25), ("CS.SLOT_NAME", 0), ("CS.SLOT_NAME", 33),
               ("CS.IR_CMD", 15), ("CS.IR_CMD", 17), ("CS.MACRO_HEADER", 35),
               ("CS.MACRO_STEP", 11), ("CS.MACRO_STEP", 13), ("CS.AUX_STATE", 0), ("CS.AUX_STATE", 2),
               ("CS.AUX_LEVEL", 1), ("CS.DISPLAY_CONFIG", 11), ("CS.DISPLAY_CONFIG", 13),
               ("CS.DISPLAY_PAGE", 23), ("CS.DISPLAY_PAGE", 25), ("CS.DISPLAY_POWER", 3), ("CS.DISPLAY_POWER", 5),
               ("CS.MACRO_FIRE", 1), ("CS.MACRO_CANCEL", 1),
               ("CS.IR_LEARN_ARM", 1), ("CS.IR_LEARN_CANCEL", 1)]
    for name, n in bad_len:
        expect_stall(chk, lambda: dev.pset(name, bytes(n)), "VC_ERR_LENGTH", f"{n}-byte SET {name}")
    for name in ("CS.MACRO_FIRE", "CS.MACRO_CANCEL", "CS.IR_LEARN_ARM", "CS.IR_LEARN_CANCEL"):
        expect_stall(chk, lambda: dev.pget(name, length=8), "VC_ERR_DIRECTION", f"GET {name}")
    for name in ("CS.CAPS", "CS.NOUN_DESC", "CS.STATUS", "CS.EXT_STATUS", "CS.IR_LEARN_STATUS", "CS.MACRO",
                 "CS.AUX_ALL", "CS.DISPLAY_CAPS", "CS.DISPLAY_STATUS"):
        expect_stall(chk, lambda: dev.pset(name), "VC_ERR_DIRECTION", f"SET {name}")
    chk.eq(_raw_no_dirty(dev), before, "CS.STATUS unchanged by refused requests")


@test("paged_cs")
def pcs_ir_learn_and_macro_actions(dev, profile, chk):
    """IR_LEARN_CANCEL while idle, MACRO_FIRE of an empty macro and MACRO_CANCEL succeed as no-ops, twice over."""
    require_page(dev, CS)
    lim = cs_limits(dev)
    if dev.pget("CS.IR_LEARN_STATUS")[0] != 0:
        raise Skip("IR learn is not idle")
    ext = dev.pget("CS.EXT_STATUS")
    if ext[2] != 0xFF:
        raise Skip("a macro is running")
    empty = [m for m in range(lim["macros"]) if dev.pget("CS.MACRO", addr=m)[32] == 0]
    if not empty:
        raise Skip("no macro with zero steps")
    before = _raw_no_dirty(dev)
    for k in (1, 2):
        chk.eq(dev.pset("CS.IR_LEARN_CANCEL"), 0, f"IR_LEARN_CANCEL accepted ({k})")
        chk.eq(dev.pget("CS.IR_LEARN_STATUS")[0], 0, f"learn still idle ({k})")
    m = empty[-1]
    chk.eq(dev.pset("CS.MACRO_FIRE", addr=m), 0, f"MACRO_FIRE of empty macro {m}")
    chk.eq(dev.pget("CS.EXT_STATUS")[2], 0xFF, "an empty macro never runs")
    chk.eq(dev.pset("CS.MACRO_CANCEL"), 0, "MACRO_CANCEL while idle")
    chk.eq(dev.pset("CS.MACRO_FIRE", addr=m), 0, f"MACRO_FIRE of empty macro {m} again")
    chk.eq(dev.pset("CS.MACRO_CANCEL"), 0, "MACRO_CANCEL again")
    chk.eq(dev.pget("CS.EXT_STATUS"), ext, "EXT_STATUS unchanged")
    chk.eq(_raw_no_dirty(dev), before, "CS.STATUS unchanged")


@test("paged_cs", mutating=True)
def pcs_rejections_report_status(dev, profile, chk):
    """AUX SETs on a non-aux slot and IR_LEARN_ARM without a receiver STALL with VC_ERR_STATE and post the reason.

    Leaves CS.STATUS last_status/last_slot on the last rejection (runtime only, nothing stored).
    """
    require_page(dev, CS)
    lim = cs_limits(dev)
    types = [dev.pget("CS.BINDING", addr=s)[0] for s in range(lim["slots"])]
    free = [s for s in range(lim["slots"]) if types[s] == 0]
    if not free:
        raise Skip("no empty binding slot")
    s = free[-1]
    for name, payload in (("CS.AUX_STATE", b"\x00"), ("CS.AUX_LEVEL", b"\x00\x00")):
        expect_stall(chk, lambda: dev.pset(name, payload, addr=s), "VC_ERR_STATE", f"{name} on empty slot {s}")
        st = cs_status(dev)
        chk.eq((st["last"], st["slot"]), (INVALID_AUX, s), f"{name} posts INVALID_AUX for slot {s}")
    if len(free) > 1:
        s2 = free[-2]   # another empty slot, so the post visibly names the new slot
        expect_stall(chk, lambda: dev.pset("CS.AUX_STATE", b"\x01", addr=s2), "VC_ERR_STATE",
                     f"CS.AUX_STATE on empty slot {s2}")
        st = cs_status(dev)
        chk.eq((st["last"], st["slot"]), (INVALID_AUX, s2), f"the post follows the latest slot {s2}")
    if TYPE_IR in types:
        chk.note("an IR receiver binding exists: IR_LEARN_ARM not sent")
        return
    expect_stall(chk, lambda: dev.pset("CS.IR_LEARN_ARM"), "VC_ERR_STATE", "IR_LEARN_ARM without a receiver")
    st = cs_status(dev)
    chk.eq((st["last"], st["slot"]), (NO_IR, 0xFF), "IR_LEARN_ARM posts NO_IR")
    chk.eq(dev.pget("CS.IR_LEARN_STATUS")[0], 0, "learn still idle")


@test("paged_cs", mutating=True, flash=True)
def pcs_records_roundtrip_and_save(dev, profile, chk):
    """SETs on empty records round-trip and mark the config dirty; put back in every outcome, they save clean."""
    require_page(dev, CS)
    lim = cs_limits(dev)
    if cs_settle(dev) is None:
        raise Skip("a deferred CS request is still pending")
    snap = cs_snapshot(dev, lim)

    def last_free(records, size):
        idx = [i for i, r in enumerate(records) if r == bytes(size)]
        if not idx:
            raise Skip("no empty record of every kind")
        return idx[-1]
    slot = last_free(snap["binding"], 24)
    sub, mac, page = last_free(snap["ir"], 16), last_free(snap["macro"], 132), last_free(snap["page"], 24)

    def put(name, payload, addr, tag):
        err = put_record(dev, name, payload, addr, tag)
        chk.ok(err is None, err or "")

    try:
        rec = binding(noun=17, gpio=(0, 0), targets=0x02)   # CS_TYPE_NONE: stored, never claims a pin
        put("CS.BINDING", rec, slot, slot)
        chk.eq(dev.pget("CS.BINDING", addr=slot), rec, "BINDING round trip")
        rec2 = bytes([0, 18]) + rec[2:]
        put("CS.BINDING", rec2, slot, slot)
        chk.eq(dev.pget("CS.BINDING", addr=slot), rec2, "a second BINDING write replaces the record")

        put("CS.SLOT_NAME", b"PagedName", slot, slot)
        chk.eq(dev.pget("CS.SLOT_NAME", addr=slot), b"PagedName".ljust(32, b"\0"), "SLOT_NAME round trip")
        put("CS.SLOT_NAME", b"A" * 32, slot, slot)
        chk.eq(dev.pget("CS.SLOT_NAME", addr=slot), b"A" * 31 + b"\0", "32-byte name keeps a NUL terminator")
        put("CS.SLOT_NAME", b"Short", slot, slot)
        chk.eq(dev.pget("CS.SLOT_NAME", addr=slot), b"Short".ljust(32, b"\0"), "a shorter name clears the old tail")

        put("CS.IR_CMD", IR_REC, sub, 0x80 | sub)
        chk.eq(dev.pget("CS.IR_CMD", addr=sub), IR_REC, "IR_CMD round trip")

        put("CS.MACRO_STEP", STEP0, mac, 0x60 | mac)
        chk.eq(dev.pget("CS.MACRO_STEP", addr=mac), STEP0, "MACRO_STEP 0 round trip")
        put("CS.MACRO_STEP", STEP1, (1 << 8) | mac, 0x60 | mac)
        chk.eq(dev.pget("CS.MACRO_STEP", addr=(1 << 8) | mac), STEP1, "MACRO_STEP 1 round trip")
        hdr = struct.pack("<32sBBBB", b"PagedMacro", 0, 0, 0, 0)
        put("CS.MACRO_HEADER", hdr, mac, 0x60 | mac)
        chk.eq(dev.pget("CS.MACRO_HEADER", addr=mac), hdr, "MACRO_HEADER round trip")
        m = dev.pget("CS.MACRO", addr=mac)
        chk.eq((m[:36], m[36:48], m[48:60], m[60:]), (hdr, STEP0, STEP1, bytes(72)),
               "MACRO is MACRO_HEADER followed by every MACRO_STEP")

        put("CS.DISPLAY_PAGE", PAGE_REC, page, 0x50 | page)
        chk.eq(dev.pget("CS.DISPLAY_PAGE", addr=page), PAGE_REC, "DISPLAY_PAGE round trip")
        full = display_page(17, targets=0x03, label=b"L" * 19)
        put("CS.DISPLAY_PAGE", full, page, 0x50 | page)
        chk.eq(dev.pget("CS.DISPLAY_PAGE", addr=page), full[:23] + b"\0", "a 19-byte label keeps a NUL terminator")

        power = bytes([30, 20, 1, 0])                 # dim after 5 min, off after 20 min, DIM_PLAYING
        put("CS.DISPLAY_POWER", power, 0, 0x50)
        chk.eq(dev.pget("CS.DISPLAY_POWER"), power, "DISPLAY_POWER round trip")

        # Refused records leave the stored one alone and post their reason.
        for name, a, tag, payload, why, what in (
                ("CS.DISPLAY_PAGE", page, 0x50 | page, display_page(17), INVALID_TARGET, "no channels"),
                ("CS.DISPLAY_PAGE", page, 0x50 | page, display_page(17, targets=0x8001), INVALID_TARGET,
                 "one unknown channel"),
                ("CS.DISPLAY_POWER", 0, 0x50, bytes([1, 1, 0x04, 0]), INVALID_VALUE, "an unknown flag"),
                ("CS.DISPLAY_POWER", 0, 0x50, bytes([1, 1, 0, 1]), INVALID_VALUE, "a reserved byte set"),
                ("CS.IR_CMD", sub, 0x80 | sub, ir_cmd(3, 4, targets=0x01, code=1), INVALID_TARGET,
                 "channels on an untargeted noun"),
                ("CS.IR_CMD", sub, 0x80 | sub, ir_cmd(18, 4, targets=0x03, flags=0x20, code=1), INVALID_VALUE,
                 "flag 0x20")):
            was = dev.pget(name, addr=a)
            dev.pset(name, payload, addr=a)
            st = cs_settle(dev)
            chk.eq(st and (st["last"], st["slot"]), (why, tag), f"{name} with {what} is refused")
            chk.eq(dev.pget(name, addr=a), was, f"{name} with {what} changes nothing")

        cfg = bytearray(snap["display"])
        cfg[6] ^= 1                                   # brightness, one step
        cfg[10] = 60 if cfg[10] != 60 else 0          # scroll step, 600 ms or the default
        put("CS.DISPLAY_CONFIG", bytes(cfg), 0, 0x50)
        chk.eq(dev.pget("CS.DISPLAY_CONFIG"), bytes(cfg), "DISPLAY_CONFIG round trip")
        chk.eq(dev.pget("CS.DISPLAY_CAPS")[0], lim["pages"], "DISPLAY_CAPS unchanged by a config write")
        chk.eq(dev.pget("CS.DISPLAY_POWER"), power, "DISPLAY_POWER unchanged by a config write")
        # A silent device may save a second after the last write, so look right after one.
        put("CS.DISPLAY_CONFIG", snap["display"], 0, 0x50)
        chk.eq(cs_status(dev)["dirty"], 1, "a written record waits to be saved")
    finally:
        st = restore_records(dev, lim, snap)
    chk.eq((st["last"], st["dirty"]), (0, 0), "the restored records saved clean")
    chk.eq(cs_snapshot(dev, lim), snap, "records unchanged by the save")
