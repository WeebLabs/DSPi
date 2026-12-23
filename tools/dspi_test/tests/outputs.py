"""
Output enables and the core 1 interlock, output pins, slot types, slots in use, the main output switch, the
I2S BCK pair, MCK and output latency (ROUTE.OUTPUT_ENABLE, SYS.CORE1_MODE, OUTPUT.PIN/TYPE/SLOT_COUNT/ENABLE/
LATENCY*, CLOCK.I2S_BCK_PIN/MCK_*). Every hardware
change is restored in a finally block: pin and type moves restart all slots together, so a perturbed one
would break slot alignment for later tests.
"""

import struct
import time

from .. import telemetry
from ..framework import Skip, test
from ..helpers import (LAT_FLAG_AVAILABLE, LAT_FLAG_NOT_PWM, LAT_FLAG_STREAM_ONLY, PIN_CLAIM_ACTIVE, PIN_FN_PWM_OUT,
                       TYPE_I2S, TYPE_PWM, TYPE_SPDIF, any_slot_pwm, any_slot_type, busy_gpios, expect_result,
                       expect_stall, free_gpio, gpio_owners, has_command, held_by_others, invalid_gpios,
                       main_outputs_on, pin_claims, poll_type, push_bulk, pwm_capable, read_bulk, sample_rate,
                       set_and_wait, set_type, settle, slots_in_use, try_set, wait_for)
from ..profile import MAX_GPIO

CORE1_IDLE, CORE1_EQ_WORKER = 0, 2   # 1 is retired


def _enables(dev, n):
    return [dev.pget_u8("ROUTE.OUTPUT_ENABLE", i) for i in range(n)]


def _set_enables(dev, states):
    for i, v in enumerate(states):
        if not v:
            dev.pset_u8("ROUTE.OUTPUT_ENABLE", 0, i)
    for i, v in enumerate(states):
        if v:
            dev.pset_u8("ROUTE.OUTPUT_ENABLE", 1, i)


# --- enable / core 1 --------------------------------------------------------

@test("outputs", mutating=True)
def output_enable_roundtrip(dev, profile, chk):
    """ROUTE.OUTPUT_ENABLE round-trips on the always-safe core 0 outputs (0, 1); past the end is VC_ERR_ADDRESS."""
    n = profile.num_output_channels
    saved = _enables(dev, n)
    try:
        for i in (0, 1):
            dev.pset_u8("ROUTE.OUTPUT_ENABLE", 1, i)
            chk.eq(dev.pget_u8("ROUTE.OUTPUT_ENABLE", i), 1, f"out{i} enable->1")
            dev.pset_u8("ROUTE.OUTPUT_ENABLE", 0, i)
            chk.eq(dev.pget_u8("ROUTE.OUTPUT_ENABLE", i), 0, f"out{i} enable->0")
        expect_stall(chk, lambda: dev.pget("ROUTE.OUTPUT_ENABLE", n, 1), "VC_ERR_ADDRESS", "GET enable idx==count")
        expect_stall(chk, lambda: dev.pset_u8("ROUTE.OUTPUT_ENABLE", 1, n), "VC_ERR_ADDRESS", "SET enable idx==count")
    finally:
        _set_enables(dev, saved)


@test("outputs", mutating=True)
def core1_mode_follows_enables(dev, profile, chk):
    """SYS.CORE1_MODE is IDLE with only outputs 0/1 on, EQ_WORKER once any output from 2 is on; no enable is refused."""
    n = profile.num_output_channels
    saved = _enables(dev, n)
    mode = lambda: dev.pget_u8("SYS.CORE1_MODE")  # noqa: E731
    try:
        for i in range(2, n):
            dev.pset_u8("ROUTE.OUTPUT_ENABLE", 0, i)
        chk.eq(mode(), CORE1_IDLE, "mode IDLE when only 0/1 active")
        for i in range(2, n):
            expect_result(chk, lambda: dev.pset_u8("ROUTE.OUTPUT_ENABLE", 1, i), "VC_OK", f"enable out{i}")
            chk.eq(dev.pget_u8("ROUTE.OUTPUT_ENABLE", i), 1, f"out{i} enabled")
            chk.eq(mode(), CORE1_EQ_WORKER, f"mode EQ_WORKER with out2..out{i} on")
        try:
            has_conflict = has_command(dev, "ROUTE.OUTPUT_ENABLE_CONFLICT", "GET")
        except KeyError:
            has_conflict = False
        if has_conflict:
            chk.eq([dev.pget_u8("ROUTE.OUTPUT_ENABLE_CONFLICT", o) for o in range(n)], [0] * n,
                   "OUTPUT_ENABLE_CONFLICT predicts no conflict on any output")
    finally:
        _set_enables(dev, saved)


# --- Output pins ------------------------------------------------------------

def _pins(dev, profile):
    return [dev.pget_u8("OUTPUT.PIN", i) for i in range(profile.num_pin_outputs)]


def _restore_pins(dev, profile, saved):
    """Put back any output pin a refused-by-spec SET moved anyway, then wait out the restart."""
    for i, (now, want) in enumerate(zip(_pins(dev, profile), saved)):
        if now != want:
            dev.pset_u8("OUTPUT.PIN", want, i)
    settle(dev)


@test("outputs", mutating=True)
def output_pin_status_codes(dev, profile, chk):
    """OUTPUT.PIN refusals carry their codes and no pin moves.
    Bad pin output VC_ERR_ADDRESS, invalid GPIO VC_ERR_PIN_INVALID, GPIO held elsewhere VC_ERR_PIN_IN_USE."""
    saved = _pins(dev, profile)
    npin = profile.num_pin_outputs
    try:
        expect_stall(chk, lambda: dev.pset_u8("OUTPUT.PIN", saved[0], npin), "VC_ERR_ADDRESS",
                     f"SET pin output {npin}")
        for g in invalid_gpios(profile):
            expect_stall(chk, lambda: dev.pset_u8("OUTPUT.PIN", g, 0), "VC_ERR_PIN_INVALID", f"GPIO {g}")
        if 1 in slots_in_use(dev, profile):
            expect_stall(chk, lambda: dev.pset_u8("OUTPUT.PIN", saved[1], 0), "VC_ERR_PIN_IN_USE",
                         f"GPIO {saved[1]} held by output 1")
        expect_stall(chk, lambda: dev.pget("OUTPUT.PIN", npin, 1), "VC_ERR_ADDRESS", f"GET pin output {npin}")
        chk.eq(_pins(dev, profile), saved, "no output pin moved")
    finally:
        _restore_pins(dev, profile, saved)


@test("outputs", mutating=True)
def output_pin_move_roundtrip(dev, profile, chk):
    """OUTPUT.PIN moves S/PDIF output 0 to a free GPIO and back (each a synchronized restart)."""
    owners = gpio_owners(dev, profile)
    free = free_gpio(dev, profile, prefer=[p for p in (16, 17, 18, 19, 20, 21, 22, 26, 27) if p not in owners])
    if free is None:
        chk.note("no free GPIO available to test pin move; skipping move")
        return
    orig = dev.pget_u8("OUTPUT.PIN", 0)
    pin0 = lambda: dev.pget_u8("OUTPUT.PIN", 0)  # noqa: E731
    try:
        expect_result(chk, lambda: dev.pset_u8("OUTPUT.PIN", free, 0), "VC_OK", f"move out0 -> GPIO {free}")
        chk.eq(wait_for(pin0, free), free, "pin reflects move")
        expect_result(chk, lambda: dev.pset_u8("OUTPUT.PIN", free, 0), "VC_OK", "same-pin SET is a no-op")
    finally:
        dev.pset_u8("OUTPUT.PIN", orig, 0)
        settle(dev)
        chk.eq(wait_for(pin0, orig), orig, "pin restored")


# --- Output type (S/PDIF <-> I2S) -------------------------------------------

@test("outputs", mutating=True)
def output_type_switch_roundtrip(dev, profile, chk):
    """OUTPUT.TYPE: slot 0 S/PDIF -> I2S -> back; the deferred switch applies and the device stays responsive."""
    orig = dev.pget_u8("OUTPUT.TYPE", 0)
    target = TYPE_I2S if orig == TYPE_SPDIF else TYPE_SPDIF
    try:
        expect_result(chk, lambda: dev.pset_u8("OUTPUT.TYPE", target, 0), "VC_OK", f"switch slot0 -> {target}")
        chk.ok(poll_type(dev, 0, target), f"slot0 type became {target} (deferred)")
        chk.ok(dev.is_alive(), "device responsive after type switch")
    finally:
        chk.ok(set_type(dev, 0, orig), "slot0 type restored")


@test("outputs", mutating=True)
def output_pwm_switch_and_level(dev, profile, chk):
    """OUTPUT.TYPE 2: slot 0 to PWM and back with its stored right pin, and a PWM_LEVEL round trip.
    Skipped while a NOT_PWM latency is selected (the switch is refused) or the pair is held elsewhere."""
    if not pwm_capable(dev):
        chk.note("no PWM output on this build")
        return
    orig_type, orig_level = dev.pget_u8("OUTPUT.TYPE", 0), dev.pget_u8("OUTPUT.PWM_LEVEL", 0)
    pins = (dev.pget_u8("OUTPUT.PIN", 0), dev.pget_u8("OUTPUT.PIN_R", 0))
    level = lambda: dev.pget_u8("OUTPUT.PWM_LEVEL", 0)  # noqa: E731
    try:
        nxt = (orig_level + 1) % 3
        chk.eq(try_set(dev, "OUTPUT.PWM_LEVEL", bytes([nxt]), 0), "VC_OK", f"level -> {nxt}")
        chk.eq(level(), nxt, "a queued level reads back at once")
        settle(dev)
        if orig_type == TYPE_PWM:
            return
        if not main_outputs_on(dev):
            chk.note("the main outputs are switched off; type switch not tried")
            return
        if dev.pget("OUTPUT.LATENCY_STATUS", length=12)[0] in (1, 2, 3):
            chk.note("a NOT_PWM latency option is selected; type switch not tried")
            return
        if held_by_others(gpio_owners(dev, profile), pins, "output0"):
            chk.note(f"PWM pair {pins} held by another function; type switch not tried")
            return
        expect_result(chk, lambda: dev.pset_u8("OUTPUT.TYPE", TYPE_PWM, 0), "VC_OK", "switch slot0 -> PWM")
        chk.ok(poll_type(dev, 0, TYPE_PWM), "slot0 type became PWM (deferred)")
        chk.ok(dev.is_alive(), "device responsive after the PWM switch")
        for opt in (1, 2, 3):
            expect_stall(chk, lambda: dev.pset_u8("OUTPUT.LATENCY", opt), "VC_ERR_STATE",
                         f"latency option {opt} refused while slot0 is PWM")
    finally:
        if dev.pget_u8("OUTPUT.TYPE", 0) != orig_type:
            chk.ok(set_type(dev, 0, orig_type), "slot0 type restored")
        dev.pset_u8("OUTPUT.PWM_LEVEL", orig_level, 0)
        settle(dev)
        chk.eq(level(), orig_level, "PWM level restored")


# --- Slots in use (Documentation/Features/output_count_spec.md) ----------------

def _active_slots(dev) -> set:
    """Output slots that hold a pin now, as a data pin or as a PWM pair."""
    return {idx for _g, fn, idx, state, *_ in pin_claims(dev)
            if fn in (1, PIN_FN_PWM_OUT) and state == PIN_CLAIM_ACTIVE}


def _slot_settings(dev, profile) -> list:
    """(type, pin, right pin, PWM level) of every slot, in use or not."""
    return [tuple(dev.pget_u8(f"OUTPUT.{c}", s) for c in ("TYPE", "PIN", "PIN_R", "PWM_LEVEL"))
            for s in range(profile.num_spdif)]


def _set_block(dev, chk, cmd, value, label):
    """SET a slot count or the switch and wait until its GET shows it live."""
    got = set_and_wait(dev, f"OUTPUT.{cmd}", bytes([value]), timeout_s=3.0)
    chk.eq(got[0], value, label)
    settle(dev)


def _all_slots_running(dev, profile, chk):
    """Start from every slot in use; skips when a stored pin does not allow it."""
    if not has_command(dev, "OUTPUT.SLOT_COUNT"):
        raise Skip("no output slot count on this build")
    for cmd, v in (("SLOT_COUNT", profile.num_spdif), ("ENABLE", 1)):
        if not has_command(dev, f"OUTPUT.{cmd}") or dev.pget_u8(f"OUTPUT.{cmd}") == v:
            continue
        r = try_set(dev, f"OUTPUT.{cmd}", bytes([v]))
        if r != "VC_OK":
            raise Skip(f"{cmd} {v} is refused on this setup: {r}")
        chk.eq(wait_for(lambda: dev.pget_u8(f"OUTPUT.{cmd}"), v, 3.0), v, f"start from {cmd} {v}")
        settle(dev)


@test("outputs", mutating=True)
def output_count_steps(dev, profile, chk):
    """OUTPUT.SLOT_COUNT steps down to 1 and back up. Slots above it stop and free their pins, and every
    slot's settings stay. Restores the wiring."""
    live = read_bulk(dev, profile)
    top = profile.num_spdif
    try:
        _all_slots_running(dev, profile, chk)
        want = _slot_settings(dev, profile)
        for n in list(range(top - 1, 0, -1)) + list(range(2, top + 1)):
            _set_block(dev, chk, "SLOT_COUNT", n, f"{n} slots in use")
            chk.eq(_active_slots(dev), set(range(n)), f"count {n}: only those slots hold a pin")
            chk.eq(_slot_settings(dev, profile), want, f"count {n}: settings of every slot kept")
            slots = telemetry.buffer_stats(dev)["spdif"]
            for s in range(n, top):
                chk.eq(tuple(slots[s].values())[:4], (16, 0, 0, 0), f"count {n}: slot {s} reads as empty, not playing")
    finally:
        push_bulk(dev, live)


@test("outputs", mutating=True)
def output_slot_not_in_use(dev, profile, chk):
    """A slot not in use stores a type and a held GPIO at once. Raising the count is then refused with
    VC_ERR_PIN_IN_USE and changes nothing, and with a free GPIO it starts with the new settings."""
    live = read_bulk(dev, profile)
    last = profile.num_spdif - 1
    count = lambda: dev.pget_u8("OUTPUT.SLOT_COUNT")  # noqa: E731
    try:
        _all_slots_running(dev, profile, chk)
        own = dev.pget_u8("OUTPUT.PIN", last)
        _set_block(dev, chk, "SLOT_COUNT", last, "the last slot out of use")
        dev.pset_u8("OUTPUT.TYPE", TYPE_SPDIF, last)
        chk.eq(dev.pget_u8("OUTPUT.TYPE", last), TYPE_SPDIF, "its type is stored at once")
        held = dev.pget_u8("OUTPUT.PIN", 0)
        chk.eq(try_set(dev, "OUTPUT.PIN", bytes([held]), last), "VC_OK", f"it stores GPIO {held}, which slot 0 holds")
        before = (count(), _slot_settings(dev, profile), pin_claims(dev))
        expect_stall(chk, lambda: dev.pset_u8("OUTPUT.SLOT_COUNT", last + 1), "VC_ERR_PIN_IN_USE",
                     "raise onto a held GPIO")
        chk.eq((count(), _slot_settings(dev, profile), pin_claims(dev)), before, "the refused raise changed nothing")
        dev.pset_u8("OUTPUT.PIN", own, last)
        _set_block(dev, chk, "SLOT_COUNT", last + 1, "raised once its GPIO is free")
        chk.eq(gpio_owners(dev, profile).get(own), {f"output{last}"}, "it holds its own GPIO")
        chk.eq(dev.pget_u8("OUTPUT.TYPE", last), TYPE_SPDIF, "and runs the type stored while stopped")
    finally:
        push_bulk(dev, live)


@test("outputs", flash=True, mutating=True)
def output_count_pwm_refusals(dev, profile, chk):
    """A PWM slot that would start is refused with VC_ERR_STATE under a NOT_PWM latency and, on RP2040, with
    VC_ERR_PIN_INVALID on the soft VCXO's slice. The count stays. Restores the wiring and the latency."""
    live = read_bulk(dev, profile)
    lat0 = _latency(dev)["requested"]
    last = profile.num_spdif - 1
    try:
        _all_slots_running(dev, profile, chk)
        _set_block(dev, chk, "SLOT_COUNT", last, "the last slot out of use")
        if any_slot_pwm(dev, profile):
            raise Skip("another slot is PWM, so no NOT_PWM latency can be selected")
        own = dev.pget_u8("OUTPUT.PIN", last)
        dev.pset_u8("OUTPUT.TYPE", TYPE_SPDIF, last)
        if profile.platform_id == 0:
            chk.eq(try_set(dev, "OUTPUT.PIN", b"\x0e", last), "VC_OK", "GPIO 14 is valid for S/PDIF")
            dev.pset_u8("OUTPUT.TYPE", TYPE_PWM, last)
            expect_stall(chk, lambda: dev.pset_u8("OUTPUT.SLOT_COUNT", last + 1), "VC_ERR_PIN_INVALID",
                         "start PWM on GPIO 14 and 15")
            dev.pset_u8("OUTPUT.TYPE", TYPE_SPDIF, last)
            dev.pset_u8("OUTPUT.PIN", own, last)
        dev.pset_u8("OUTPUT.TYPE", TYPE_PWM, last)
        chk.eq(_set_latency(dev, LAT_2MS)["requested"], LAT_2MS, "a stopped PWM slot does not bar a NOT_PWM latency")
        r = dev.pget("OUTPUT.PWM_PIN_AVAIL", last, 40)
        if not r[1] & 0x08:
            chk.note("the PWM pair is held elsewhere; the latency refusal is not probed")
            return
        expect_stall(chk, lambda: dev.pset_u8("OUTPUT.SLOT_COUNT", last + 1), "VC_ERR_STATE",
                     "start PWM under a NOT_PWM latency")
        chk.eq(dev.pget_u8("OUTPUT.SLOT_COUNT"), last, "count unchanged by the refused raise")
    finally:
        _set_latency(dev, lat0)          # first, or a NOT_PWM latency would cost a restored PWM slot its type
        push_bulk(dev, live)


@test("outputs", mutating=True)
def main_output_switch(dev, profile, chk):
    """OUTPUT.ENABLE 0 frees every main output pin and keeps the settings, the count changes at once meanwhile,
    and ADAT can take output 0's GPIO, which then refuses the switch. Restores the wiring. RP2350 only."""
    if not has_command(dev, "OUTPUT.ENABLE"):
        chk.ok(profile.platform_id == 0 or not has_command(dev, "OUTPUT.SLOT_COUNT"), "only RP2350 has the switch")
        return
    live = read_bulk(dev, profile)
    top = profile.num_spdif
    try:
        _all_slots_running(dev, profile, chk)
        want = _slot_settings(dev, profile)
        adat_was_on = dev.pget_u8("OUTPUT.ADAT_TX_ENABLE")
        _set_block(dev, chk, "ENABLE", 0, "main outputs off")
        chk.eq(_active_slots(dev), set(), "no output slot holds a pin")
        chk.eq(_slot_settings(dev, profile), want, "every slot keeps its settings")
        chk.eq(dev.pget_u8("OUTPUT.ADAT_TX_ENABLE"), adat_was_on, "the ADAT output keeps its own switch")
        dev.pset_u8("OUTPUT.SLOT_COUNT", 1)
        chk.eq(dev.pget_u8("OUTPUT.SLOT_COUNT"), 1, "the count changes at once while off")
        dev.pset_u8("OUTPUT.SLOT_COUNT", top)
        if sample_rate(dev) <= 48000:
            taken = want[0][1]
            chk.eq(set_and_wait(dev, "OUTPUT.ADAT_TX_PIN", bytes([taken]))[0], taken, f"ADAT pin -> GPIO {taken}")
            chk.eq(set_and_wait(dev, "OUTPUT.ADAT_TX_ENABLE", b"\x01")[0], 1, "ADAT on")
            settle(dev)
            chk.eq(gpio_owners(dev, profile).get(taken), {"adat_tx"}, f"ADAT holds GPIO {taken}")
            expect_stall(chk, lambda: dev.pset_u8("OUTPUT.ENABLE", 1), "VC_ERR_PIN_IN_USE", "switch on under ADAT")
            chk.eq(dev.pget_u8("OUTPUT.ENABLE"), 0, "still off after the refusal")
            set_and_wait(dev, "OUTPUT.ADAT_TX_ENABLE", b"\x00")
            settle(dev)
        _set_block(dev, chk, "ENABLE", 1, "main outputs back on")
        chk.eq(_active_slots(dev), set(range(top)), "every slot holds its pin again")
        chk.eq(_slot_settings(dev, profile), want, "with the settings it had")
    finally:
        push_bulk(dev, live)


# --- I2S BCK / MCK ----------------------------------------------------------

@test("outputs", mutating=True)
def i2s_bck_pin(dev, profile, chk):
    """CLOCK.I2S_BCK_PIN role 0 refuses invalid pairs and moves to a free pair and back.
    A pair with an invalid GPIO is VC_ERR_PIN_INVALID; a move while a slot is I2S is VC_ERR_STATE."""
    orig = dev.pget_u8("CLOCK.I2S_BCK_PIN", 0)
    bad = invalid_gpios(profile)
    for b in (g - 1 for g in bad if g - 1 not in bad):
        expect_stall(chk, lambda: dev.pset_u8("CLOCK.I2S_BCK_PIN", b, 0), "VC_ERR_PIN_INVALID",
                     f"BCK {b} (LRCLK {b + 1} invalid)")
    chk.eq(dev.pget_u8("CLOCK.I2S_BCK_PIN", 0), orig, "BCK unchanged by refused SETs")
    if any_slot_type(dev, profile, TYPE_I2S):
        cand = next(p for p in (16, 18) if p not in (orig, orig + 1))
        expect_stall(chk, lambda: dev.pset_u8("CLOCK.I2S_BCK_PIN", cand, 0), "VC_ERR_STATE",
                     "BCK move refused while an I2S slot is active")
        return
    owners = gpio_owners(dev, profile)
    others = held_by_others(owners, (orig, orig + 1), "i2s_bck0")
    if others:
        chk.note(f"BCK pair {orig}/{orig + 1} is also held by {sorted(others)}; not moving what cannot go back")
        return
    taken = set(owners)
    top = MAX_GPIO[profile.platform_id]
    free = free_gpio(dev, profile, prefer=[p for p in (16, 18, 20, 26)
                                           if p not in taken and p + 1 not in taken and p + 1 <= top])
    if free is None or free + 1 in busy_gpios(dev, profile):
        chk.note("no free BCK pin pair; skipping move")
        return
    try:
        expect_result(chk, lambda: dev.pset_u8("CLOCK.I2S_BCK_PIN", free, 0), "VC_OK", f"BCK move -> {free}")
        chk.eq(dev.pget_u8("CLOCK.I2S_BCK_PIN", 0), free, "BCK pin reflects move")
    finally:
        dev.pset_u8("CLOCK.I2S_BCK_PIN", orig, 0)
        settle(dev)
        chk.eq(dev.pget_u8("CLOCK.I2S_BCK_PIN", 0), orig, "BCK pin restored")


@test("outputs", mutating=True)
def mck_enable_and_multiplier(dev, profile, chk):
    """CLOCK.MCK_ENABLE and CLOCK.MCK_MULTIPLIER round-trip; MCK_PIN is refused while MCK runs.
    Multiplier 0 is 128x and 1 is 256x, 2 is VC_ERR_VALUE; a pin SET while enabled is VC_ERR_STATE."""
    u8 = dev.pget_u8
    en0, mult0, pin0 = u8("CLOCK.MCK_ENABLE"), u8("CLOCK.MCK_MULTIPLIER"), u8("CLOCK.MCK_PIN")
    try:
        for m in (0, 1):
            expect_result(chk, lambda: dev.pset_u8("CLOCK.MCK_MULTIPLIER", m), "VC_OK", f"mult {m} accepted")
            chk.eq(u8("CLOCK.MCK_MULTIPLIER"), m, f"mult reads {m}")
        expect_stall(chk, lambda: dev.pset_u8("CLOCK.MCK_MULTIPLIER", 2), "VC_ERR_VALUE", "mult 2")
        chk.eq(u8("CLOCK.MCK_MULTIPLIER"), 1, "mult unchanged after bad set")
        expect_result(chk, lambda: dev.pset_u8("CLOCK.MCK_ENABLE", 1), "VC_OK", "MCK enable accepted")
        chk.eq(u8("CLOCK.MCK_ENABLE"), 1, "MCK enabled")
        expect_stall(chk, lambda: dev.pset_u8("CLOCK.MCK_PIN", 21), "VC_ERR_STATE",
                     "MCK pin move refused while enabled")
        chk.eq(u8("CLOCK.MCK_PIN"), pin0, "MCK pin unchanged")
        expect_result(chk, lambda: dev.pset_u8("CLOCK.MCK_ENABLE", 0), "VC_OK", "MCK disable accepted")
        chk.eq(u8("CLOCK.MCK_ENABLE"), 0, "MCK disabled")
    finally:
        dev.pset_u8("CLOCK.MCK_ENABLE", en0)
        dev.pset_u8("CLOCK.MCK_MULTIPLIER", mult0)
        chk.eq((u8("CLOCK.MCK_ENABLE"), u8("CLOCK.MCK_MULTIPLIER")), (en0, mult0), "MCK restored")


# --- Output latency ---------------------------------------------------------

LAT_LOW, LAT_2MS, LAT_3MS, LAT_4MS = 1, 3, 4, 5
LAT_STREAM_ONLY, LAT_NOT_PWM, LAT_AVAILABLE = LAT_FLAG_STREAM_ONLY, LAT_FLAG_NOT_PWM, LAT_FLAG_AVAILABLE


def _latency(dev):
    req, eff, eff_us, frames, batch, pending, count, _ = struct.unpack(
        "<BBHHHBBH", dev.pget("OUTPUT.LATENCY_STATUS", length=12))
    return dict(requested=req, effective=eff, effective_us=eff_us, target_frames=frames,
                batch_frames=batch, pending=pending, count=count)


def _latency_options(dev, count):
    raw = dev.pget("OUTPUT.LATENCY_OPTIONS", length=8 * count)
    return [dict(zip(("id", "flags", "latency_us", "batch_us", "effective_us"),
                     struct.unpack_from("<BBHHH", raw, 8 * i))) for i in range(count)]


def _set_latency(dev, opt_id, timeout_s=8.0):
    """The main loop applies the SET inside a mute bracket; poll until nothing is pending."""
    dev.pset_u8("OUTPUT.LATENCY", opt_id)
    st = wait_for(lambda: _latency(dev), lambda s: not s["pending"], timeout_s, poll_s=0.1)
    return st if st is not None else _latency(dev)


@test("outputs")
def output_latency_get(dev, profile, chk):
    """OUTPUT.LATENCY_STATUS and LATENCY_OPTIONS agree with each other and with the sample rate."""
    st = _latency(dev)
    rate = sample_rate(dev)
    opts = _latency_options(dev, st["count"])
    ids = [o["id"] for o in opts]
    chk.eq(len(set(ids)), len(ids), "option IDs unique")
    chk.ok(st["requested"] in ids and st["effective"] in ids, "requested and effective are listed")
    chk.ok(0 not in ids, "0 is never an option ID")
    chk.ok(abs(st["target_frames"] - st["effective_us"] * rate / 1e6) <= 1.0,
           f"target {st['target_frames']} frames matches {st['effective_us']} us at {rate} Hz")
    eff = next(o for o in opts if o["id"] == st["effective"])
    chk.eq(eff["effective_us"], st["effective_us"], "table effective_us matches status for the option in force")
    chk.ok(st["batch_frames"] < st["target_frames"], "input batch below the target")
    if dev.pget_u8("INPUT.SOURCE") == 0:   # USB: stream-only options fall back
        for o in opts:
            if o["flags"] & LAT_STREAM_ONLY:
                chk.ok(not o["flags"] & LAT_AVAILABLE, f"option {o['id']} unavailable on USB")
    if pwm_capable(dev) and any_slot_pwm(dev, profile):   # a PWM slot runs NOT_PWM options as 3 ms
        for o in opts:
            if o["flags"] & LAT_NOT_PWM:
                chk.ok(not o["flags"] & LAT_AVAILABLE, f"option {o['id']} unavailable while a slot is PWM")


@test("outputs", mutating=True, flash=True)
def output_latency_roundtrip(dev, profile, chk):
    """OUTPUT.LATENCY applies options, falls back on USB, and refuses unknown IDs with VC_ERR_VALUE."""
    orig = _latency(dev)["requested"]
    pwm_live = pwm_capable(dev) and any_slot_pwm(dev, profile)
    base = LAT_3MS if pwm_live else LAT_2MS   # 2 ms is NOT_PWM, refused while a slot is PWM
    try:
        st = _set_latency(dev, base)
        chk.eq((st["requested"], st["effective"]), (base, base), f"option {base} applied")
        if pwm_live:
            expect_stall(chk, lambda: dev.pset_u8("OUTPUT.LATENCY", LAT_LOW), "VC_ERR_STATE",
                         "low latency refused while a slot is PWM")
        elif dev.pget_u8("INPUT.SOURCE") == 0:
            st = _set_latency(dev, LAT_LOW)
            chk.eq((st["requested"], st["effective"]), (LAT_LOW, LAT_2MS),
                   "low latency on USB stores the request and runs 2 ms")
        before = _latency(dev)
        for bad in (0x00, 0x63):
            expect_stall(chk, lambda: dev.pset_u8("OUTPUT.LATENCY", bad), "VC_ERR_VALUE", f"ID {bad}")
            time.sleep(0.2)
            chk.eq(_latency(dev), before, f"ID {bad} left the latency alone")
    finally:
        _set_latency(dev, orig)
