"""
Native paged tests for the STORE page (plan section 5.2): preset slots, directory, startup and bulk
parameters; saving and the sound reset are in saving.py. Every test SKIPs without the paged STORE page.
Flash tests use one scratch slot (the highest empty one) and restore everything they change.
"""

import struct
import time

from .. import wire
from ..framework import Skip, test
from ..helpers import expect_stall, reached, require_page, settle

STORE = 0x02
PRESET_SLOTS = 10
BULK_LEN = wire.BULK_LEN
CHUNK = 2048


def _dir(dev, ready=False):
    d = (dev.pget_ready if ready else dev.pget)("STORE.DIRECTORY", length=5)
    return {"occupied": d[0] | (d[1] << 8), "startup_mode": d[2], "default_slot": d[3], "active": d[4]}


def _scratch_slot(dev):
    occ = _dir(dev)["occupied"]
    return next((s for s in range(PRESET_SLOTS - 1, -1, -1) if not occ & (1 << s)), None)


def _bulk(dev):
    return dev.pget_ready("STORE.ALL_PARAMS", length=BULK_LEN)


def _paged_chunks(dev, size=CHUNK):
    return b"".join(dev.pget("STORE.ALL_PARAMS_CHUNK", off, min(size, BULK_LEN - off))
                    for off in range(0, BULK_LEN, size))


# --- Reads -------------------------------------------------------------------

@test("paged_store")
def reads_consistent(dev, profile, chk):
    """DIRECTORY fields are in range and agree with PRESET_ACTIVE and STARTUP."""
    require_page(dev, STORE)
    chk.eq(len(dev.pget("STORE.DIRECTORY")), 5, "DIRECTORY length")
    d = _dir(dev)
    chk.eq(d["occupied"] >> PRESET_SLOTS, 0, "no occupied bit above slot 9")
    chk.member(d["startup_mode"], (0, 1), "startup mode")
    chk.in_range(d["default_slot"], 0, PRESET_SLOTS - 1, "default slot")
    chk.in_range(d["active"], 0, PRESET_SLOTS - 1, "last-active slot")
    chk.eq(dev.pget("STORE.PRESET_ACTIVE", length=1), bytes([d["active"]]), "PRESET_ACTIVE == DIRECTORY byte 4")
    chk.eq(dev.pget("STORE.STARTUP", length=2), bytes([d["startup_mode"], d["default_slot"]]),
           "STARTUP == DIRECTORY bytes 2-3")
    for slot in range(PRESET_SLOTS):
        name = dev.pget("STORE.PRESET_NAME", slot, 32)
        chk.eq(len(name), 32, f"PRESET_NAME {slot} length")
        chk.ok(b"\0" in name, f"PRESET_NAME {slot} is NUL-terminated: {name!r}")


@test("paged_store")
def read_errors(dev, profile, chk):
    """Bad slot and non-zero wValue are VC_ERR_ADDRESS; GET of an action and SET of a read are VC_ERR_DIRECTION."""
    require_page(dev, STORE)
    for addr in (PRESET_SLOTS, 0x100):
        expect_stall(chk, lambda: dev.pget("STORE.PRESET_NAME", addr, 32), "VC_ERR_ADDRESS",
                     f"PRESET_NAME GET slot {addr:#x}")
    for name, n in (("STORE.PRESET_UNDO", 2), ("STORE.PRESET_RECALL", 1), ("STORE.DIRECTORY", 5), ("STORE.PRESET_ACTIVE", 1), ("STORE.STARTUP", 2),
                    ("STORE.SAVE_POLICY", 2), ("STORE.SAVE_STATE", 16), ("STORE.TEMPORARY", 4),
                    ("STORE.ALL_PARAMS", BULK_LEN)):
        expect_stall(chk, lambda: dev.pget(name, 1, n), "VC_ERR_ADDRESS", f"{name} at wValue 1")
    for name in ("STORE.DIRECTORY", "STORE.PRESET_ACTIVE", "STORE.SAVE_STATE"):
        expect_stall(chk, lambda: dev.pset(name, b"\x00"), "VC_ERR_DIRECTION", f"SET {name}")
    for name in ("STORE.PRESET_SAVE", "STORE.PRESET_LOAD", "STORE.PRESET_DELETE", "STORE.SAVE_NOW",
                 "STORE.SAVE_HOLD", "STORE.RESET_SOUND", "STORE.ERASE"):
        expect_stall(chk, lambda: dev.pget(name, 0, 1), "VC_ERR_DIRECTION", f"GET {name}")


# --- SET guards that never reach a handler or are refused by it (no flash) ---------------

@test("paged_store")
def set_guards(dev, profile, chk):
    """Action payloads, bad slots, bad sizes and bad startup values are refused before anything is queued."""
    require_page(dev, STORE)
    before = dev.pget("STORE.DIRECTORY", length=5)
    for name in ("STORE.PRESET_SAVE", "STORE.PRESET_LOAD", "STORE.PRESET_DELETE"):
        expect_stall(chk, lambda: dev.pset(name, b"", PRESET_SLOTS), "VC_ERR_ADDRESS", f"{name} slot 10")
        expect_stall(chk, lambda: dev.pset(name, b"", 0xFF), "VC_ERR_ADDRESS", f"{name} slot 255")
        expect_stall(chk, lambda: dev.pset(name, b"\x00", 0), "VC_ERR_LENGTH", f"{name} with a payload")
    recall = dev.pget("STORE.PRESET_RECALL", length=1)
    expect_stall(chk, lambda: dev.pset("STORE.PRESET_RECALL", b"\x10"), "VC_ERR_VALUE", "PRESET_RECALL bit 4")
    chk.eq(dev.pget("STORE.PRESET_RECALL", length=1), recall, "refused PRESET_RECALL changes nothing")
    # The confirmation is wrong in every one of these, so none can erase anything.
    for what in (0, 1, 7, 8):
        expect_stall(chk, lambda: dev.pset("STORE.ERASE", bytes([what, 0, 0, 0, 0])), "VC_ERR_VALUE", f"ERASE {what}")
    expect_stall(chk, lambda: dev.pset("STORE.ERASE", b"\x01"), "VC_ERR_LENGTH", "ERASE without a confirmation")
    for name in ("STORE.RESET_SOUND", "STORE.SAVE_NOW", "STORE.PRESET_UNDO"):
        expect_stall(chk, lambda: dev.pset(name, b"\x00"), "VC_ERR_LENGTH", f"{name} with a payload")
    expect_stall(chk, lambda: dev.pset("STORE.PRESET_NAME", b"x", PRESET_SLOTS), "VC_ERR_ADDRESS",
                 "PRESET_NAME SET slot 10")
    expect_stall(chk, lambda: dev.pset("STORE.PRESET_NAME", b"", 0), "VC_ERR_LENGTH", "PRESET_NAME empty")
    expect_stall(chk, lambda: dev.pset("STORE.PRESET_NAME", b"N" * 33, 0), "VC_ERR_LENGTH", "PRESET_NAME 33 B")
    for n in (1, 3):
        expect_stall(chk, lambda: dev.pset("STORE.STARTUP", bytes(n)), "VC_ERR_LENGTH", f"STARTUP {n} B")
    expect_stall(chk, lambda: dev.pset("STORE.STARTUP", bytes([2, 0])), "VC_ERR_VALUE", "STARTUP mode 2")
    expect_stall(chk, lambda: dev.pset("STORE.STARTUP", bytes([0, PRESET_SLOTS])), "VC_ERR_VALUE",
                 "STARTUP slot 10")
    expect_stall(chk, lambda: dev.pset("STORE.STARTUP", bytes([0, 0]), 1), "VC_ERR_ADDRESS", "STARTUP wValue 1")
    time.sleep(0.2)
    chk.eq(dev.pget("STORE.DIRECTORY", length=5), before, "directory untouched by refused SETs")


# --- Bulk parameters -------------------------------------------------------------

@test("paged_store")
def all_params_reads_agree(dev, profile, chk):
    """STORE.ALL_PARAMS has the profile's header, and whole-struct reads assembled from paged chunks equal it."""
    require_page(dev, STORE)
    for attempt in range(3):
        whole = _bulk(dev)
        paged = _paged_chunks(dev)
        odd = _paged_chunks(dev, 1000)
        if whole == paged == odd:
            break
        chk.note(f"bulk reads disagreed on attempt {attempt} (live change or another host)")
    chk.eq(len(whole), BULK_LEN, "ALL_PARAMS length")
    chk.eq(paged, whole, "2048-byte paged chunks == ALL_PARAMS")
    chk.eq(odd, whole, "1000-byte paged chunks == ALL_PARAMS")
    fmt, plat, nch = struct.unpack_from("<BBB", whole)
    chk.eq((fmt, plat, nch), (profile.wire_format_version, profile.platform_id, profile.num_channels), "header")
    chk.eq(struct.unpack_from("<H", whole, 6)[0], BULK_LEN, "header payload length")
    chk.eq(struct.unpack_from("<I", whole, wire.HEADER_FLAGS_OFF)[0], 0, "a GET sends header flags 0")
    head = dev.pget("STORE.ALL_PARAMS_CHUNK", 0, 16)
    chk.eq(head, whole[:16], "a short offset-0 chunk is the struct prefix")


@test("paged_store", mutating=True)
def all_params_set_roundtrip(dev, profile, chk):
    """A paged SET of a snapshot, device sections included, is a fixpoint, whole or in 2048, 1000 or 64-byte chunks."""
    require_page(dev, STORE)
    a = _bulk(dev)
    dev.pset("STORE.ALL_PARAMS", wire.device_blob(a))
    settle(dev)
    want = _bulk(dev)
    if want != a:
        chk.note("first apply normalized the snapshot (clamped fields); comparing against the normalized blob")
    b = wire.device_blob(want)
    for label, send in (
            ("whole paged SET", lambda: dev.pset("STORE.ALL_PARAMS", b)),
            ("2048-byte paged chunks", lambda: [dev.pset("STORE.ALL_PARAMS_CHUNK", b[o:o + CHUNK], o)
                                                for o in range(0, BULK_LEN, CHUNK)]),
            ("64-byte paged chunks", lambda: [dev.pset("STORE.ALL_PARAMS_CHUNK", b[o:o + 64], o)
                                              for o in range(0, BULK_LEN, 64)]),
            ("1000-byte paged chunks", lambda: [dev.pset("STORE.ALL_PARAMS_CHUNK", b[o:o + 1000], o)
                                                for o in range(0, BULK_LEN, 1000)])):
        reenum = dev.reenumerations
        send()
        settle(dev)
        got = _bulk(dev)
        if dev.reenumerations != reenum:
            chk.note(f"{label}: re-enumeration during the apply, compare skipped")
            continue
        chk.eq(got, want, f"{label} leaves the state unchanged")


@test("paged_store", mutating=True)
def all_params_set_guards(dev, profile, chk):
    """Wrong lengths are VC_ERR_LENGTH, a header the apply would drop is VC_ERR_VALUE, and nothing changes."""
    require_page(dev, STORE)
    a = _bulk(dev)
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS", a[:100]), "VC_ERR_LENGTH", "100-byte SET")
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS", a[:64]), "VC_ERR_LENGTH", "64-byte SET")
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS", a + b"\x00"), "VC_ERR_LENGTH", "SET one byte too long")
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS", a, 1), "VC_ERR_ADDRESS", "SET at wValue 1")
    for off, val, what in ((0, 99, "format version"), (1, a[1] ^ 1, "platform"), (2, a[2] + 1, "channel count")):
        bad = bytearray(a)
        bad[off] = val & 0xFF
        expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS", bytes(bad)), "VC_ERR_VALUE", f"bad {what}")
    bad = bytearray(a)
    bad[0] = 99
    for o in range(0, BULK_LEN - CHUNK, CHUNK):
        dev.pset("STORE.ALL_PARAMS_CHUNK", bytes(bad[o:o + CHUNK]), o)
    last = (BULK_LEN // CHUNK) * CHUNK
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS_CHUNK", bytes(bad[last:]), last), "VC_ERR_VALUE",
                 "chunked SET with a bad header fails on its final chunk")
    settle(dev)
    chk.eq(_bulk(dev), a, "refused bulk SETs left the state alone")


@test("paged_store")
def chunk_errors(dev, profile, chk):
    """Chunk offsets past the struct, overruns, out-of-order SETs and reads without a snapshot are refused."""
    require_page(dev, STORE)
    expect_stall(chk, lambda: dev.pget("STORE.ALL_PARAMS_CHUNK", BULK_LEN, 64), "VC_ERR_ADDRESS", "GET at the end")
    expect_stall(chk, lambda: dev.pget("STORE.ALL_PARAMS_CHUNK", 64, 64), "VC_ERR_STATE", "GET at 64, no session")
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS_CHUNK", b"\x00", BULK_LEN), "VC_ERR_ADDRESS",
                 "SET at the end")
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS_CHUNK", bytes(64), BULK_LEN - 32), "VC_ERR_LENGTH",
                 "SET past the end")
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS_CHUNK", bytes(64), 64), "VC_ERR_STATE",
                 "SET at 64, no session")
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS_CHUNK", b""), "VC_ERR_LENGTH", "zero-length SET")
    snap = _bulk(dev)
    dev.pset("STORE.ALL_PARAMS_CHUNK", snap[:64], 0)
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS_CHUNK", snap[128:192], 128), "VC_ERR_STATE",
                 "SET skipping a chunk")
    after = _bulk(dev)
    chk.eq(after, snap, "an abandoned chunked SET applies nothing")


@test("paged_store")
def chunk_sessions_closed_by_other_requests(dev, profile, chk):
    """Any request between two chunks ends the session, and a GET session never continues as a SET or back."""
    require_page(dev, STORE)
    whole = _bulk(dev)
    dev.pget("STORE.ALL_PARAMS_CHUNK", 0, CHUNK)
    dev.pget("SYS.PLATFORM", length=7)
    expect_stall(chk, lambda: dev.pget("STORE.ALL_PARAMS_CHUNK", CHUNK, CHUNK), "VC_ERR_STATE",
                 "a GET session is gone after an unrelated request")

    dev.pget("STORE.ALL_PARAMS_CHUNK", 0, CHUNK)
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS_CHUNK", whole[CHUNK:2 * CHUNK], CHUNK),
                 "VC_ERR_STATE", "a SET does not continue a GET session")

    dev.pset("STORE.ALL_PARAMS_CHUNK", whole[:CHUNK], 0)
    expect_stall(chk, lambda: dev.pget("STORE.ALL_PARAMS_CHUNK", CHUNK, CHUNK), "VC_ERR_STATE",
                 "a GET does not continue a SET session")

    dev.pset("STORE.ALL_PARAMS_CHUNK", whole[:CHUNK], 0)
    dev.pget("SYS.PLATFORM", length=7)
    expect_stall(chk, lambda: dev.pset("STORE.ALL_PARAMS_CHUNK", whole[CHUNK:2 * CHUNK], CHUNK),
                 "VC_ERR_STATE", "a SET session is gone after an unrelated request")

    chk.eq(_bulk(dev), whole, "no half-received chunked SET was applied")
    chk.eq(_paged_chunks(dev), whole, "a fresh paged session still reads the whole struct")


# --- Flash -------------------------------------------------------------------------

def _occupied(dev, slot):
    return (_dir(dev, ready=True)["occupied"] >> slot) & 1


def _drop_scratch(dev, slot):
    """Delete the scratch preset if a save reached flash; raise naming the slot if it will not go."""
    dev.wait_ready()
    reached(lambda: _occupied(dev, slot), 1, timeout_s=1.0, tolerate=())   # a queued save may still be landing
    if not _occupied(dev, slot):
        return
    dev.pset("STORE.PRESET_DELETE", b"", slot)
    if not reached(lambda: _occupied(dev, slot), 0, tolerate=()):
        raise AssertionError(f"scratch preset slot {slot} is still occupied after cleanup: delete it by hand")


@test("paged_store", mutating=True, flash=True)
def preset_lifecycle(dev, profile, chk):
    """PRESET_SAVE, PRESET_LOAD and PRESET_DELETE on a scratch slot, tracked through DIRECTORY, then restored."""
    require_page(dev, STORE)
    scratch = _scratch_slot(dev)
    if scratch is None:
        raise Skip("every preset slot is occupied; no scratch slot to use")
    orig_active = dev.pget("STORE.PRESET_ACTIVE", length=1)[0]
    saved = False
    try:
        saved = True
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        chk.ok(reached(lambda: dev.pget_ready("STORE.PRESET_ACTIVE", length=1)[0], scratch, tolerate=()),
               "active became scratch after save")
        chk.ok(reached(lambda: _occupied(dev, scratch), 1, tolerate=()), "scratch occupied")
        chk.eq(_dir(dev)["active"], scratch, "DIRECTORY last-active byte follows the save")
        dev.pset("STORE.PRESET_LOAD", b"", scratch)
        dev.wait_ready()
        chk.ok(reached(lambda: dev.pget_ready("STORE.PRESET_ACTIVE", length=1)[0], scratch, tolerate=()),
               "active is scratch after load")
        dev.pset("STORE.PRESET_DELETE", b"", scratch)
        chk.ok(reached(lambda: _occupied(dev, scratch), 0, tolerate=()), "scratch freed")
    finally:
        try:
            if saved:
                _drop_scratch(dev, scratch)
        finally:
            dev.pset("STORE.PRESET_LOAD", b"", orig_active)
            dev.wait_ready()
    chk.ok(reached(lambda: dev.pget_ready("STORE.PRESET_ACTIVE", length=1)[0], orig_active, tolerate=()),
           "original slot active again")


@test("paged_store", mutating=True, flash=True)
def preset_undo(dev, profile, chk):
    """PRESET_UNDO takes back a delete and an overwrite of a scratch slot, name and sound included, once each."""
    require_page(dev, STORE)
    scratch = _scratch_slot(dev)
    if scratch is None:
        raise Skip("every preset slot is occupied; no scratch slot to use")
    live, orig_active = _bulk(dev), dev.pget("STORE.PRESET_ACTIVE", length=1)[0]
    undo = lambda: dev.pget_ready("STORE.PRESET_UNDO", length=2)  # noqa: E731
    bass = lambda: round(dev.pget_f32("DYN.TONE_BASS"), 2)  # noqa: E731
    name = lambda: dev.pget_ready("STORE.PRESET_NAME", scratch, 32).split(b"\0", 1)[0]  # noqa: E731
    try:
        dev.pset_f32("DYN.TONE_BASS", -1.0)
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        chk.ok(reached(undo, bytes([1, scratch]), tolerate=()), "a save can be undone")
        dev.pset("STORE.PRESET_NAME", b"QA Undo", scratch)
        dev.pset_f32("DYN.TONE_BASS", -2.0)
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        settle(dev)
        dev.pset("STORE.PRESET_UNDO")
        chk.ok(reached(undo, bytes([0]) + undo()[1:], tolerate=()), "there is one step of undo")
        chk.ok(reached(bass, -1.0, tolerate=()), "undoing the save of the active preset plays the old one")
        expect_stall(chk, lambda: dev.pset("STORE.PRESET_UNDO"), "VC_ERR_STATE", "nothing left to undo")

        dev.pset("STORE.PRESET_DELETE", b"", scratch)
        chk.ok(reached(undo, bytes([2, scratch]), tolerate=()), "a delete can be undone")
        chk.eq((_occupied(dev, scratch), name()), (0, b""), "slot and name are gone")
        chk.eq(bass(), 0.0, "deleting the active preset plays the defaults")
        dev.pset("STORE.PRESET_UNDO")
        chk.ok(reached(lambda: _occupied(dev, scratch), 1, tolerate=()), "the preset is back")
        chk.ok(reached(bass, -1.0, tolerate=()), "with its sound")
        chk.eq(name(), b"QA Undo", "and its name")
    finally:
        dev.pset("STORE.PRESET_LOAD", b"", orig_active)
        dev.wait_ready()
        _drop_scratch(dev, scratch)
        dev.pset("STORE.ALL_PARAMS", wire.device_blob(live))
        settle(dev)


@test("paged_store", mutating=True, flash=True)
def preset_name_roundtrip(dev, profile, chk):
    """PRESET_NAME on a scratch slot: SET round-trips, a GET reply is a valid SET payload, 31-byte cap, restored."""
    require_page(dev, STORE)
    scratch = _scratch_slot(dev)
    if scratch is None:
        raise Skip("every preset slot is occupied; no scratch slot to use")
    name = lambda: dev.pget_ready("STORE.PRESET_NAME", scratch, 32)  # noqa: E731
    orig = name()
    try:
        dev.pset("STORE.PRESET_NAME", b"QA Paged", scratch)
        chk.ok(reached(lambda: name().split(b"\x00", 1)[0], b"QA Paged", tolerate=()), "paged SET readable")
        got = name()
        dev.pset("STORE.PRESET_NAME", got, scratch)
        dev.wait_ready()
        chk.ok(reached(name, got, tolerate=()), "a GET reply is a valid SET payload")
        dev.pset("STORE.PRESET_NAME", b"P" * 32, scratch)
        chk.ok(reached(name, b"P" * 31 + b"\x00", tolerate=()), "32-byte SET keeps 31 + NUL")
    finally:
        dev.pset("STORE.PRESET_NAME", orig.split(b"\x00", 1)[0] or b"\x00", scratch)
        dev.wait_ready()
    chk.ok(reached(name, orig, tolerate=()), "name restored")


@test("paged_store", mutating=True, flash=True)
def startup_roundtrip(dev, profile, chk):
    """STARTUP {mode, slot} round-trips, shows in DIRECTORY bytes 2-3, and is restored."""
    require_page(dev, STORE)
    get = lambda: dev.pget_ready("STORE.STARTUP", length=2)  # noqa: E731
    orig = get()
    flipped = bytes([1 - orig[0], orig[1]])
    try:
        dev.pset("STORE.STARTUP", flipped)
        chk.ok(reached(get, flipped, tolerate=()), "paged SET readable")
        chk.eq(dev.pget("STORE.DIRECTORY", length=5)[2:4], flipped, "DIRECTORY bytes 2-3 agree")
        dev.pset("STORE.STARTUP", orig)
        chk.ok(reached(get, orig, tolerate=()), "paged SET back to the original")
        dev.pset("STORE.STARTUP", get())
        chk.ok(reached(get, orig, tolerate=()), "a GET reply is a valid SET payload")
    finally:
        dev.pset("STORE.STARTUP", orig)
        dev.wait_ready()
