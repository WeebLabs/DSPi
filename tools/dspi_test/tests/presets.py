"""
Channel names, the STORE.ALL_PARAMS header and live apply, and what a preset load changes and leaves alone.
Flash tests (--allow-flash) use one scratch slot, delete it even when a step fails, and push the pre-test
live state back.
"""

import struct

from .. import wire
from ..framework import test
from ..helpers import (RECALL_MASTER_VOLUME, RECALL_USER_VOLUME, RECALL_WIRING, SAVE_PRESET_WIRING, expect_stall, has_command,
                       push_bulk, read_bulk, reached, save_state, settle, wait_for)

PRESET_SLOTS = 10


def _occupied(dev):
    return struct.unpack_from("<H", dev.pget_ready("STORE.DIRECTORY", length=5))[0]


def _scratch_slot(dev):
    occ = _occupied(dev)
    return next((s for s in range(PRESET_SLOTS - 1, -1, -1) if not occ & (1 << s)), None)


def _slot_used(dev, slot):
    return (_occupied(dev) >> slot) & 1


def _drop_scratch(dev, slot):
    """Delete the scratch preset if a save reached flash; raise naming the slot if it will not go."""
    dev.wait_ready()
    wait_for(lambda: _slot_used(dev, slot), 1, timeout_s=1.0)   # a queued save may still be landing
    if not _slot_used(dev, slot):
        return
    dev.pset("STORE.PRESET_DELETE", b"", slot)
    if wait_for(lambda: _slot_used(dev, slot), 0) != 0:
        raise AssertionError(f"scratch preset slot {slot} is still occupied after cleanup: delete it by hand")


def _run_all(*steps):
    """Run every cleanup step even when an earlier one raises, then re-raise the first failure."""
    first = None
    for step in steps:
        try:
            step()
        except Exception as e:  # noqa: BLE001
            first = first or e
    if first is not None:
        raise first


def _load(dev, slot):
    dev.pset("STORE.PRESET_LOAD", b"", slot)
    settle(dev, 0.3)


# --- Non-flash --------------------------------------------------------------

@test("presets", mutating=True)
def channel_name_roundtrip(dev, profile, chk):
    """ROUTE.CHANNEL_NAME round-trips in RAM and keeps 31 of 32 bytes; longer names change nothing.
    33 or more bytes is VC_ERR_LENGTH; a channel past the end is VC_ERR_ADDRESS."""
    ch = 2
    name = lambda: dev.pget("ROUTE.CHANNEL_NAME", ch, 32)  # noqa: E731
    orig = name()
    try:
        dev.pset("ROUTE.CHANNEL_NAME", b"QA Test Name", ch)
        chk.eq(name().split(b"\x00", 1)[0], b"QA Test Name", "channel name round-trip")
        dev.pset("ROUTE.CHANNEL_NAME", b"A" * 32, ch)
        chk.eq(name(), b"A" * 31 + b"\x00", "32-byte name keeps 31 + NUL")
        before = name()
        for n in (33, 40):
            expect_stall(chk, lambda: dev.pset("ROUTE.CHANNEL_NAME", b"B" * n, ch), "VC_ERR_LENGTH",
                         f"{n}-byte name")
            chk.eq(name(), before, f"{n}-byte name left the stored name alone")
        n_ch = profile.num_channels
        expect_stall(chk, lambda: dev.pget("ROUTE.CHANNEL_NAME", n_ch, 32), "VC_ERR_ADDRESS", "GET ch==count")
        expect_stall(chk, lambda: dev.pset("ROUTE.CHANNEL_NAME", b"x", n_ch), "VC_ERR_ADDRESS", "SET ch==count")
    finally:
        dev.pset("ROUTE.CHANNEL_NAME", orig.split(b"\x00", 1)[0] or b"\x00", ch)


@test("presets")
def bulk_get_header(dev, profile, chk):
    """STORE.ALL_PARAMS header reports the wire format, platform, channel geometry and payload length."""
    hdr = dev.pget("STORE.ALL_PARAMS", length=16)
    (fmt, plat, nch, nout, nin, mbands, plen) = struct.unpack_from("<BBBBBBH", hdr, 0)
    chk.eq(fmt, profile.wire_format_version, "format version")
    chk.eq(plat, profile.platform_id, "platform id")
    chk.eq(nch, profile.num_channels, "num_channels")
    chk.eq(nout, profile.num_output_channels, "num_output_channels (SYS.PLATFORM)")
    chk.eq(nin, profile.num_input_channels, "num_input_channels")
    chk.eq(plen, profile.bulk_payload_len, "payload length")


@test("presets", mutating=True)
def bulk_roundtrip_apply(dev, profile, chk):
    """STORE.ALL_PARAMS apply reaches a fixpoint, and a live change shows in the next snapshot.
    The first apply may clamp fields. A re-enumeration mid-apply reloads the preset, so it is not compared."""
    d = None
    for attempt in range(3):
        a = read_bulk(dev, profile)
        push_bulk(dev, a, settle_s=0.1)
        c = read_bulk(dev, profile)
        reenum0 = dev.reenumerations
        push_bulk(dev, c, settle_s=0.1)
        d = read_bulk(dev, profile)
        if dev.reenumerations != reenum0:
            chk.note(f"re-enumeration during bulk apply (attempt {attempt}); device reloaded preset, retrying")
            continue
        chk.eq(c, d, "bulk apply reaches a stable fixpoint (idempotent round-trip)")
        break
    else:
        chk.note("could not complete a re-enum-free bulk fixpoint in 3 tries")
        chk.ok(dev.is_alive(), "device still responsive after bulk-apply re-enum churn")
    byp = dev.pget_u8("FILTER.EQ_BYPASS")
    try:
        dev.pset_u8("FILTER.EQ_BYPASS", 0 if byp else 1)
        chk.ne(read_bulk(dev, profile), d, "bulk snapshot reflects a live param change")
    finally:
        dev.pset_u8("FILTER.EQ_BYPASS", byp)


# --- Flash-gated ------------------------------------------------------------

@test("presets", mutating=True, flash=True)
def preset_load_keeps_device_settings(dev, profile, chk):
    """A load of a preset that recalls nothing extra applies the sound, and leaves wiring, limiter, decode config,
    LG Sound Sync and both volumes alone."""
    scratch = _scratch_slot(dev)
    if scratch is None:
        chk.note("all preset slots occupied, skipping the preset load test")
        return
    out = profile.num_output_channels - 1

    def num(cmd, addr=0):
        return (lambda: round(dev.pget_f32(cmd, addr), 3)), (lambda v: dev.pset_f32(cmd, v, addr))

    def raw(cmd):
        return (lambda: bytes(dev.pget(cmd))), (lambda v: dev.pset(cmd, v))
    mult = dev.pget("CLOCK.MCK_MULTIPLIER")
    lg = dev.pget("INPUT.LG_SOUND_SYNC_ENABLE")
    # name, (get, put), value in the slot, live value before the load. The MCK marker is inert while MCK is off.
    device = [("MCK multiplier", raw("CLOCK.MCK_MULTIPLIER"), bytes([1 - mult[0]]), mult),
              ("limiter threshold", num("DYN.LIMITER_THRESHOLD", out), -17.0, -5.0),
              ("LG Sound Sync enable", raw("INPUT.LG_SOUND_SYNC_ENABLE"), bytes([1 - lg[0]]), lg),
              ("master volume", num("ROUTE.MASTER_VOLUME"), -41.0, -47.0)]
    if has_command(dev, "INPUT.DECODE_CONFIG"):
        device.append(("decode config", raw("INPUT.DECODE_CONFIG"), bytes([0, 2, 0, 0]), bytes([1, 1, 1, 0])))
    sound = [("output gain", num("ROUTE.OUTPUT_GAIN", out), -9.25, -3.5)]
    if dev.pget_u8("INPUT.SOURCE") == 0:        # on S/PDIF a TV may own the listening volume
        device.append(("listening volume", num("ROUTE.USER_VOLUME"), -23.0, -29.0))
    live = read_bulk(dev, profile)
    orig_active = dev.pget_u8("STORE.PRESET_ACTIVE")
    saved = False
    try:
        for _what, (_get, put), slot_val, _live_val in device + sound:
            put(slot_val)
        dev.pset_u8("STORE.PRESET_RECALL", 0)
        settle(dev)
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        saved = True
        chk.eq(wait_for(lambda: _slot_used(dev, scratch), 1), 1, "scratch preset saved")
        for what, (get, put), _slot_val, live_val in device + sound:
            put(live_val)
            chk.eq(wait_for(get, live_val), live_val, f"live {what} set")
        _load(dev, scratch)
        for what, (get, _put), slot_val, _live_val in sound:
            chk.eq(wait_for(get, slot_val), slot_val, f"the load applied the slot's {what}")
        for what, (get, _put), _slot_val, live_val in device:
            chk.eq(get(), live_val, f"the load left the {what} alone")
    finally:
        # Reload the original slot so the scratch is no longer active, then drop it and push the live state.
        _run_all(lambda: _load(dev, orig_active),
                 lambda: _drop_scratch(dev, scratch) if saved else None,
                 lambda: push_bulk(dev, live))


@test("presets", mutating=True, flash=True)
def preset_recalls_what_it_was_told(dev, profile, chk):
    """A preset with recall bits brings back the volumes and its own wiring. Loading one without them puts the
    device's wiring back and leaves the volumes. The wiring marker is the MCK multiplier, inert while MCK is off."""
    scratch = _scratch_slot(dev)
    if scratch is None:
        chk.note("all preset slots occupied, skipping the recall test")
        return
    if dev.pget_u8("CLOCK.MCK_ENABLE") or dev.pget_u8("INPUT.SOURCE") != 0:
        chk.note("MCK runs or the input is not USB, skipping the recall test")
        return
    live, orig_active = read_bulk(dev, profile), dev.pget_u8("STORE.PRESET_ACTIVE")
    recall0 = dev.pget_u8("STORE.PRESET_RECALL")
    if recall0 & RECALL_WIRING:
        chk.note("the active preset has its own wiring, skipping the recall test")
        return
    mult0 = dev.pget_u8("CLOCK.MCK_MULTIPLIER")
    own = lambda: bool(save_state(dev).flags & SAVE_PRESET_WIRING)  # noqa: E731
    vols = lambda: (round(dev.pget_f32("ROUTE.USER_VOLUME"), 2), round(dev.pget_f32("ROUTE.MASTER_VOLUME"), 2))  # noqa: E731

    def put_vols(user, master):
        dev.pset_f32("ROUTE.USER_VOLUME", user)
        dev.pset_f32("ROUTE.MASTER_VOLUME", master)
    saved = False
    want = RECALL_USER_VOLUME | RECALL_MASTER_VOLUME | RECALL_WIRING
    try:
        put_vols(-23.0, -41.0)
        dev.pset_u8("STORE.PRESET_RECALL", want)
        chk.ok(reached(own, True), "own wiring flag rises with the recall bit")
        dev.pset_u8("CLOCK.MCK_MULTIPLIER", 1 - mult0)
        settle(dev)
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        saved = True
        chk.eq(wait_for(lambda: _slot_used(dev, scratch), 1), 1, "scratch preset saved")
        put_vols(-29.0, -47.0)
        _load(dev, orig_active)
        chk.eq(dev.pget_u8("STORE.PRESET_RECALL"), recall0, "the other preset has its own choice")
        chk.eq((own(), dev.pget_u8("CLOCK.MCK_MULTIPLIER")), (False, mult0), "the device's wiring is back")
        chk.eq(vols()[1], -47.0, "and the master volume stays")
        _load(dev, scratch)
        chk.eq(dev.pget_u8("STORE.PRESET_RECALL"), want, "the choice comes back with the preset")
        chk.eq((own(), dev.pget_u8("CLOCK.MCK_MULTIPLIER")), (True, 1 - mult0), "the preset's wiring applies")
        chk.eq(vols(), (-23.0, -41.0), "both volumes come back")
        dev.pset_u8("STORE.PRESET_RECALL", want & ~RECALL_WIRING)
        chk.ok(reached(own, False), "clearing the bit gives up the own wiring")
        chk.ok(reached(lambda: dev.pget_u8("CLOCK.MCK_MULTIPLIER"), mult0), "and puts the device's back")
    finally:
        _run_all(lambda: _load(dev, orig_active),
                 lambda: _drop_scratch(dev, scratch) if saved else None,
                 lambda: push_bulk(dev, live))
    chk.eq(dev.pget_u8("CLOCK.MCK_MULTIPLIER"), mult0, "wiring as found")


@test("presets", mutating=True, flash=True)
def upmix_profiles_persist(dev, profile, chk):
    """Both upmixer profiles, routes included, survive a preset save and load."""
    if profile.platform_id != 1:
        chk.note("upmixer is RP2350-only")
        return
    scratch = _scratch_slot(dev)
    if scratch is None:
        chk.note("all preset slots occupied, skipping the upmixer persistence test")
        return
    live = read_bulk(dev, profile)
    orig_active = dev.pget_u8("STORE.PRESET_ACTIVE")
    image = lambda: {p: bytes(dev.pget("FX.UPMIX_CONFIG", addr=p)) + bytes(dev.pget("FX.UPMIX_CONFIG_EXT", addr=p))
                     for p in (0, 1)}
    saved = False
    try:
        dev.pset("FX.UPMIX_STRENGTH", struct.pack("<f", 61.0), addr=1)
        dev.pset("FX.UPMIX_PRESENCE", struct.pack("<f", -2.5), addr=1)
        ext = bytearray(dev.pget("FX.UPMIX_CONFIG_EXT", addr=1))
        struct.pack_into("<BBBBf", ext, 0, 4, 5, 0x0C, 0, 3.5)
        struct.pack_into("<HbB", ext, 8 + 4 * 5, 0x40, -9, 1)       # BA to output 6
        dev.pset("FX.UPMIX_CONFIG_EXT", bytes(ext), addr=1)
        dev.pset("FX.UPMIX_ROUTE", struct.pack("<HbB", 0x04, -6, 0), addr=0x002)   # profile 0: C to output 2
        want = image()
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        saved = True
        chk.eq(wait_for(lambda: _slot_used(dev, scratch), 1), 1, "scratch preset saved")
        dev.pset("FX.UPMIX_ROUTE", struct.pack("<HbB", 0, 0, 0), addr=0x002)
        dev.pset("FX.UPMIX_SOURCE_A", struct.pack("<f", 0.0), addr=1)
        chk.ok(image() != want, "live profiles changed before the load")
        _load(dev, scratch)
        chk.eq(image(), want, "both profiles, routes included, come back from the preset")
    finally:
        _run_all(lambda: _load(dev, orig_active),
                 lambda: _drop_scratch(dev, scratch) if saved else None,
                 lambda: push_bulk(dev, live))


@test("presets", mutating=True, flash=True)
def spatial_persists(dev, profile, chk):
    """The spatializer config survives a preset save and load and travels in STORE.ALL_PARAMS."""
    scratch = _scratch_slot(dev)
    if scratch is None:
        chk.note("all preset slots occupied, skipping the spatializer persistence test")
        return
    live = read_bulk(dev, profile)
    orig_active = dev.pget_u8("STORE.PRESET_ACTIVE")
    image = lambda: bytes(dev.pget("FX.SPATIAL_CONFIG"))
    saved = False
    try:
        want_cfg = struct.pack("<BBBBfffffff", 0, 1, 0x01, 0, 140.0, 90.0, 450.0, 17.5, 4.5, 70.0, -1.5)
        dev.pset("FX.SPATIAL_CONFIG", want_cfg)
        want = image()
        chk.eq(want, want_cfg, "spatial config set")
        chk.eq(read_bulk(dev, profile)[slice(*wire.span("spatial"))], want,
               "STORE.ALL_PARAMS carries the config in its spatial section")
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        saved = True
        chk.eq(wait_for(lambda: _slot_used(dev, scratch), 1), 1, "scratch preset saved")
        dev.pset("FX.SPATIAL_SPAN", struct.pack("<f", 9.0))
        dev.pset("FX.SPATIAL_MODE", b"\x00")
        chk.ok(image() != want, "live config changed before the load")
        _load(dev, scratch)
        chk.eq(image(), want, "the spatializer config comes back from the preset")
    finally:
        _run_all(lambda: _load(dev, orig_active),
                 lambda: _drop_scratch(dev, scratch) if saved else None,
                 lambda: push_bulk(dev, live))
