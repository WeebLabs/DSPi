"""
Control Surfaces group: a discarded STORE.SAVE_HOLD reloads the stored bindings as a background job.
Changes only pots on empty slots, and every test puts the bindings back and stores them.
"""

import struct
import time

from ..framework import Skip, test
from ..helpers import (HOLD_BEGIN, HOLD_DISCARD, expect_result, expect_stall, has_command, require_page, save_hold,
                       set_retry_busy, store_pending, wait_for)
from ._cs import CS, PENDING, binding, cs_limits, cs_snapshot, cs_status, restore_records

CS_TYPE_POT = 3
CS_NOUN_OUTPUT_GAIN = 17
CS_ACT_ADJUST = 0
CS_STATUS_BUSY = 0x1B
POT_PINS = (26, 27, 28)
PACE = "DIAG.LOOP_PROF_BG_PACE"   # DSPI_LOOP_PROF builds only
BG_PACE = 50                      # one background unit per 50 passes: a reload spans tens of ms


def _pot(gpio):
    return binding(CS_TYPE_POT, CS_NOUN_OUTPUT_GAIN, CS_ACT_ADJUST, gpio=(gpio, 0xFF), targets=0x01)


def _per_slot(st):
    """The status bytes a reload must not tear: everything past last_status/last_slot/dirty."""
    return st["raw"][2:3] + st["raw"][4:]


def _runtime(st):
    """Live binding and IR state (masks and per-slot apply status), without the IR learn state."""
    return st["raw"][4:24] + st["raw"][25:]


def _set_pace(dev, n):
    """True on a build that paces background jobs and reads back `n`."""
    if not has_command(dev, PACE, "SET"):
        return False
    dev.pset(PACE, struct.pack("<H", n))
    return dev.pget_u16(PACE) == n


def _bindings(dev, n):
    return [dev.pget("CS.BINDING", i) for i in range(n)]


def _wait_settled(dev, timeout_s=2.0):
    """CS.STATUS once the last deferred request has left PENDING, else None."""
    st = wait_for(lambda: cs_status(dev), lambda s: s["last"] != PENDING,
                  timeout_s=timeout_s, poll_s=0.01)
    return st if st is not None and st["last"] != PENDING else None


def _begin(dev):
    """The clean start each test returns to: CS.STATUS, limits and record snapshot, with nothing unsaved."""
    require_page(dev, CS)
    if not store_pending(dev):
        raise Skip("a setting stays pending: a discard would throw it away")
    st = _wait_settled(dev)
    if st is None:
        raise Skip("a deferred CS request is still pending")
    lim = cs_limits(dev)
    return st, lim, cs_snapshot(dev, lim)


def _free_slots(snap, count):
    free = [i for i, b in enumerate(snap["binding"]) if b[0] == 0]
    if len(free) < count:
        raise Skip(f"needs {count} free binding slots")
    return free[-count:]


def _wait_clean(dev, timeout_s=2.0) -> bool:
    """True once CS.STATUS dirty clears: the discard landed, and the reload has started."""
    st = wait_for(lambda: cs_status(dev), lambda s: not s["dirty"], timeout_s, 0.002)
    return st is not None and not st["dirty"]


def _wait_runtime(dev, st0, timeout_s=2.0):
    """CS.STATUS once the reload is over and the live state equals `st0`, else the last one read."""
    return wait_for(lambda: cs_status(dev), lambda s: not s["dirty"] and _runtime(s) == _runtime(st0),
                    timeout_s, 0.01)


def _restore(dev, lim, snap):
    """Discard a hold a failed step left, then rewrite and store anything still off the snapshot."""
    _set_pace(dev, 1)
    _wait_settled(dev)
    save_hold(dev, HOLD_DISCARD)
    _wait_clean(dev)
    time.sleep(0.1)              # with nothing pending no flag shows the reload ending
    restore_records(dev, lim, snap)


def _hold(dev, chk):
    expect_result(chk, lambda: save_hold(dev, HOLD_BEGIN), "VC_OK", "SAVE_HOLD begin")


def _discard(dev, chk, msg):
    expect_result(chk, lambda: save_hold(dev, HOLD_DISCARD), "VC_OK", msg)


def _put_pots(dev, chk, slots):
    for k, slot in enumerate(slots):
        set_retry_busy(dev, "CS.BINDING", _pot(POT_PINS[k % len(POT_PINS)]), slot)
        st = _wait_settled(dev)
        chk.ok(st is not None and (st["last"], st["slot"]) == (0, slot), f"pot on slot {slot} applied")


@test("control_surfaces", mutating=True)
def cs_discard_restores_stored(dev, profile, chk):
    """A discarded hold brings back exactly the stored bindings and their live state, dirty cleared."""
    st0, lim, snap = _begin(dev)
    slots = _free_slots(snap, 3)
    try:
        _hold(dev, chk)
        _put_pots(dev, chk, slots)
        chk.eq(cs_status(dev)["dirty"], 1, "changed bindings wait to be saved")
        _discard(dev, chk, "SAVE_HOLD discard accepted")
        done = _wait_runtime(dev, st0)
        if chk.ok(done is not None, "CS.STATUS answers after the discard"):
            chk.eq(done["dirty"], 0, "the discard clears dirty")
            chk.eq(_runtime(done), _runtime(st0), "live binding and IR status equal the clean start")
        chk.ok(_bindings(dev, lim["slots"]) == snap["binding"], "bindings equal the stored ones after the discard")
    finally:
        _restore(dev, lim, snap)


@test("control_surfaces", mutating=True)
def cs_discard_reads_never_torn(dev, profile, chk):
    """Binding and status reads issued while a discard reloads the bindings never show a half-reloaded slot.

    The reload takes about a millisecond, shorter than one host read, so the check
    needs a DSPI_LOOP_PROF build, whose DIAG.LOOP_PROF_BG_PACE stretches it over tens of ms.
    """
    st0, lim, snap = _begin(dev)
    slots = _free_slots(snap, 3)
    n = lim["slots"]
    clean = _per_slot(st0)
    paced = False
    reads_mid = mismatches = status_torn = 0
    try:
        for rep in range(20):
            _hold(dev, chk)
            _put_pots(dev, chk, slots)
            before = _per_slot(cs_status(dev))
            held = _bindings(dev, n)
            paced = _set_pace(dev, BG_PACE)
            _discard(dev, chk, f"discard {rep + 1} accepted")
            # Read the changed slots first: they change most across the reload.
            for i in slots + [i for i in range(n) if i not in slots]:
                now = cs_status(dev)
                b = dev.pget("CS.BINDING", i)
                # Until the discard lands the changed binding still answers.
                mismatches += b != snap["binding"][i] and not (now["dirty"] and b == held[i])
                status_torn += _per_slot(now) not in (before, clean)
                reads_mid += not now["dirty"] and _per_slot(now) == before
            _set_pace(dev, 1)
            end = _wait_runtime(dev, st0)
            chk.ok(end is not None and _runtime(end) == _runtime(st0), f"reload {rep + 1} completes")
        chk.eq(mismatches, 0, "every binding read across 20 discards is the held or the stored one")
        chk.eq(status_torn, 0, "every status read equals the one before the discard or the clean start")
        if paced:
            chk.ok(reads_mid > 0, "reads landed mid-reload (paced)")
            chk.note(f"{reads_mid} reads landed mid-reload across 20 paced discards")
        else:
            chk.note("no DIAG.LOOP_PROF_BG_PACE: no read can land mid-reload, so only the final state was checked")
        chk.eq(cs_status(dev)["dirty"], 0, "nothing unsaved at the end")
        chk.ok(_bindings(dev, n) == snap["binding"], "bindings equal the stored ones at the end")
    finally:
        _restore(dev, lim, snap)


@test("control_surfaces", mutating=True)
def cs_set_during_discard_waits(dev, profile, chk):
    """A binding SET sent mid-reload is kept and applied after it; a second one, and an aux SET, answer BUSY."""
    st0, lim, snap = _begin(dev)
    slots = _free_slots(snap, 2)
    n = lim["slots"]
    late, other = _pot(POT_PINS[1]), _pot(POT_PINS[2])
    try:
        _hold(dev, chk)
        _put_pots(dev, chk, slots[:1])
        before = _per_slot(cs_status(dev))
        paced = _set_pace(dev, BG_PACE)
        _discard(dev, chk, "SAVE_HOLD discard accepted")
        chk.ok(_wait_clean(dev), "the discard lands")   # a SET before this would be discarded too
        _hold(dev, chk)                                 # keeps the late SET out of flash
        mid = cs_status(dev)
        expect_result(chk, lambda: dev.pset("CS.BINDING", late, slots[1]), "VC_OK",
                      "a binding SET mid-reload is queued")
        if paced:
            chk.eq(_per_slot(mid), before, "the SET was sent while the reload was still running")
            expect_stall(chk, lambda: dev.pset("CS.BINDING", other, slots[1]), "VC_ERR_BUSY",
                         "a second binding SET while the first waits")
            busy = cs_status(dev)
            chk.eq((busy["last"], busy["slot"]), (CS_STATUS_BUSY, slots[1]),
                   "the refused binding SET posts BUSY")
            expect_stall(chk, lambda: dev.pset("CS.AUX_STATE", b"\x00", slots[0]), "VC_ERR_BUSY",
                         "CS.AUX_STATE mid-reload")
            chk.eq(cs_status(dev)["raw"][:2], busy["raw"][:2], "the refused aux SET leaves the status alone")
        else:
            chk.note("no DIAG.LOOP_PROF_BG_PACE: the reload may finish before the SET arrives")
        _set_pace(dev, 1)
        done = wait_for(lambda: cs_status(dev),
                        lambda s: s["last"] not in (PENDING, CS_STATUS_BUSY), poll_s=0.01)
        if chk.ok(done is not None, "CS.STATUS answers after the reload"):
            chk.eq((done["last"], done["slot"]), (0, slots[1]), "the final result is the late SET's SUCCESS")
            chk.eq(done["dirty"], 1, "the late SET waits to be saved")
        now = _bindings(dev, n)
        chk.eq(now[slots[0]], snap["binding"][slots[0]], "the earlier change is discarded")
        chk.eq(now[slots[1]], late, "the SET sent during the reload is applied after it")
        _discard(dev, chk, "second discard accepted")
        end = _wait_runtime(dev, st0)
        chk.ok(end is not None and end["dirty"] == 0, "the second discard leaves nothing unsaved")
        chk.ok(_bindings(dev, n) == snap["binding"], "stored bindings restored")
        if end:
            chk.eq(_runtime(end), _runtime(st0), "live binding and IR status equal the clean start")
    finally:
        _restore(dev, lim, snap)


@test("control_surfaces", mutating=True, flash=True)
def cs_discard_reloads_stored_pot(dev, profile, chk):
    """A stored non-button binding comes back live after a discarded hold, with SUCCESS in its slot status."""
    _st0, lim, snap = _begin(dev)
    slot, held = _free_slots(snap, 2)
    pot = _pot(POT_PINS[0])
    try:
        _put_pots(dev, chk, [slot])
        chk.ok(store_pending(dev) and not cs_status(dev)["dirty"], "SAVE_NOW stores the pot")
        want = cs_status(dev)
        _hold(dev, chk)
        set_retry_busy(dev, "CS.BINDING", _pot(POT_PINS[1]), held)
        _wait_settled(dev)
        _discard(dev, chk, "SAVE_HOLD discard accepted")
        done = _wait_runtime(dev, want)
        if chk.ok(done is not None, "CS.STATUS answers after the discard"):
            active = struct.unpack_from("<H", done["raw"], 4)[0]
            chk.ok(active & (1 << slot), f"slot {slot} is live after the reload (active mask 0x{active:04X})")
            chk.eq(done["raw"][6 + slot], 0, f"slot {slot} apply status after the reload")
            chk.ok(not active & (1 << held), f"slot {held}, changed during the hold, is gone")
        chk.eq(dev.pget("CS.BINDING", slot), pot, "the stored pot is the binding after the reload")
    finally:
        _restore(dev, lim, snap)
