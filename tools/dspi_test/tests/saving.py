"""
How changes reach flash (Documentation/Features/persistence_redesign_spec.md section 4): the save timing,
STORE.SAVE_STATE, SAVE_NOW and SAVE_HOLD, the unsaved-sound flag, the bulk device flag and STORE.RESET_SOUND.
Timing tests use the board name, a setting nothing else reads.
"""

import struct
import time

from ..framework import Skip, test
from ..helpers import (HOLD_BEGIN, HOLD_DISCARD, HOLD_END, HOLD_LIMIT_S, REC_BOARD_NAME, REC_MASTER_VOLUME,
                       SAVE_DEVICE_PENDING, SAVE_HOLD, SAVE_SOUND_CHANGED, SAVE_STATE_FMT, SAVE_TEMPORARY,
                       SAVE_VALUE_PENDING, SAVE_WAITS_SILENCE, SAVE_WRITE_FAILED, expect_stall, push_bulk, read_band,
                       read_bulk, reached, require_page, save_hold, save_state, settle, store_pending, wait_for,
                       write_band)
from .presets import _drop_scratch, _load, _run_all, _scratch_slot, _slot_used

STORE = 0x02
DELAY_S = 3                     # the policy the timing tests run under
SILENT_S = 1.0                  # a silent device saves this long after the last change
MARGIN_S = 1.0
REMEMBERED = 1 << 1 | 1 << 6 | 1 << 21 | 1 << 22 | 1 << 25    # records that hold a person's last choice
KNOWN_FLAGS = 0x07FF
SECONDS_WAITING = 0xFF          # no countdown: silence, a hold or a failed write
PEAKING = 1


def _name(dev):
    return dev.pget_ready("SYS.DEVICE_NAME", length=32)


def _set_name(dev, text):
    dev.pset("SYS.DEVICE_NAME", text.split(b"\0", 1)[0] or b"\0")


class _Policy:
    """Runs a test under {after a delay, `seconds`} with nothing pending, then puts policy and name back."""

    def __init__(self, dev, seconds=DELAY_S):
        self.dev, self.seconds = dev, seconds

    def __enter__(self):
        require_page(self.dev, STORE)
        self.policy = self.dev.pget("STORE.SAVE_POLICY")
        self.name = _name(self.dev)
        self.dev.pset("STORE.SAVE_POLICY", bytes([0, self.seconds]))
        if not store_pending(self.dev):
            self.dev.pset("STORE.SAVE_POLICY", self.policy)
            raise Skip("a setting stays pending, so no save can be told from another")
        return self

    def __exit__(self, *exc):
        _run_all(lambda: save_hold(self.dev, HOLD_DISCARD),     # nothing happens without a hold
                 lambda: _settled(self.dev),
                 lambda: self.dev.pset("STORE.SAVE_POLICY", self.policy),
                 lambda: _set_name(self.dev, self.name),
                 lambda: store_pending(self.dev))
        return False


def _settled(dev):
    """Wait until the last hold is over and its discard, which runs from the main loop, has landed."""
    wait_for(lambda: save_state(dev), lambda s: not s.flags & (SAVE_HOLD | SAVE_DEVICE_PENDING), 2.0)
    settle(dev, 0.2)


def _is_pending(st, tag):
    return bool(st.pending >> tag & 1)


def _until_saved(dev, tag, timeout_s):
    """Seconds until record `tag` is no longer pending, and the state then."""
    t0 = time.monotonic()
    st = wait_for(lambda: save_state(dev), lambda s: not _is_pending(s, tag), timeout_s, 0.02)
    return time.monotonic() - t0, st


# --- Values and shapes ------------------------------------------------------------------------

@test("saving", mutating=True)
def save_policy_roundtrip(dev, profile, chk):
    """SAVE_POLICY {mode, seconds} round-trips its ranges and refuses mode 2, seconds 0 and 61."""
    require_page(dev, STORE)
    orig = dev.pget("STORE.SAVE_POLICY")
    chk.eq(len(orig), 2, "SAVE_POLICY length")
    chk.ok(orig[0] <= 1 and 1 <= orig[1] <= 60, f"current policy {orig.hex()} in range")
    try:
        for rec in (bytes([0, 60]), bytes([1, 1]), bytes([0, 3])):
            dev.pset("STORE.SAVE_POLICY", rec)
            chk.eq(dev.pget("STORE.SAVE_POLICY"), rec, f"policy {rec.hex()}")
        for rec, what in (((2, 3), "mode 2"), ((0, 0), "0 seconds"), ((0, 61), "61 seconds")):
            expect_stall(chk, lambda: dev.pset("STORE.SAVE_POLICY", bytes(rec)), "VC_ERR_VALUE", what)
            chk.eq(dev.pget("STORE.SAVE_POLICY"), bytes([0, 3]), f"{what} left the policy alone")
        for n in (1, 3):
            expect_stall(chk, lambda: dev.pset("STORE.SAVE_POLICY", bytes(n)), "VC_ERR_LENGTH", f"{n} B")
        expect_stall(chk, lambda: dev.pset("STORE.SAVE_POLICY", bytes([0, 3]), 1), "VC_ERR_ADDRESS", "wValue 1")
    finally:
        dev.pset("STORE.SAVE_POLICY", orig)


def _check_coherent(chk, st, what):
    waiting = bool(st.pending)
    chk.eq(st.flags & ~KNOWN_FLAGS, 0, f"{what}: no unknown flag")
    chk.eq(bool(st.flags & SAVE_DEVICE_PENDING), bool(st.pending & ~REMEMBERED), f"{what}: device-pending flag")
    chk.eq(bool(st.flags & SAVE_VALUE_PENDING), bool(st.pending & REMEMBERED), f"{what}: value-pending flag")
    chk.eq(bool(st.flags & SAVE_WRITE_FAILED), st.last_result != 0, f"{what}: write-failed flag")
    chk.ok(waiting or not st.flags & SAVE_WAITS_SILENCE, f"{what}: waits for silence only with something pending")
    if not waiting:
        chk.eq(st.seconds, 0, f"{what}: no countdown with nothing pending")
    elif st.flags & (SAVE_HOLD | SAVE_WAITS_SILENCE):
        chk.eq(st.seconds, SECONDS_WAITING, f"{what}: no countdown while the save waits")
    elif st.seconds != SECONDS_WAITING:
        chk.ok(st.seconds <= 60, f"{what}: countdown {st.seconds} s")


@test("saving", mutating=True)
def save_state_shape(dev, profile, chk):
    """SAVE_STATE is 16 bytes, its flags agree with the pending records, and TEMPORARY agrees with its flag."""
    with _Policy(dev):
        raw = dev.pget("STORE.SAVE_STATE")
        chk.eq(len(raw), struct.calcsize(SAVE_STATE_FMT), "SAVE_STATE length")
        chk.eq(raw[12:], bytes(4), "SAVE_STATE reserved")
        _check_coherent(chk, save_state(dev), "nothing pending")
        chk.eq(save_state(dev).last_result, 0, "the last save succeeded")
        save_hold(dev, HOLD_BEGIN)
        _set_name(dev, b"QA state")
        st = save_state(dev)
        chk.ok(_is_pending(st, REC_BOARD_NAME) and st.flags & SAVE_HOLD, f"hold with a change: {st}")
        _check_coherent(chk, st, "during a hold")

    tmp = dev.pget("STORE.TEMPORARY")
    chk.eq(len(tmp), 4, "TEMPORARY length")
    limiters, others, automatic = struct.unpack("<HBB", tmp)
    chk.eq(limiters >> profile.num_output_channels, 0, "TEMPORARY names only real outputs")
    chk.eq(others & ~0x07, 0, "TEMPORARY names only known settings")
    chk.ok(automatic == 0 or (automatic == 1 and (limiters or others)), f"TEMPORARY automatic {automatic}")
    chk.eq(bool(save_state(dev).flags & SAVE_TEMPORARY), bool(limiters or others), "temporary flag")
    for v in (0, 3):
        expect_stall(chk, lambda: dev.pset_u8("STORE.TEMPORARY", v), "VC_ERR_VALUE", f"TEMPORARY {v}")


# --- When a change is stored ------------------------------------------------------------------

@test("saving", mutating=True, flash=True)
def setting_saves_itself(dev, profile, chk):
    """A changed board name is pending at once and saves within the delay, as one save."""
    with _Policy(dev):
        before = save_state(dev)
        _set_name(dev, b"QA delay")
        st = save_state(dev)
        chk.ok(_is_pending(st, REC_BOARD_NAME), "the name is pending right after the SET")
        chk.ok(st.flags & SAVE_DEVICE_PENDING, "device-pending flag")
        chk.in_range(st.seconds, 1, DELAY_S, "countdown")
        took, st = _until_saved(dev, REC_BOARD_NAME, DELAY_S + MARGIN_S)
        chk.ok(not _is_pending(st, REC_BOARD_NAME), f"saved within {DELAY_S + MARGIN_S} s (took {took:.1f} s)")
        chk.ok(took > SILENT_S - 0.2, f"not before the change settled ({took:.2f} s)")
        chk.eq(st.saves, before.saves + 1, "exactly one save")
        chk.eq(st.last_result, 0, "the save succeeded")
        chk.eq(_name(dev).rstrip(b"\0"), b"QA delay", "the name reads back after the save")


@test("saving", mutating=True, flash=True)
def save_now_stores_at_once(dev, profile, chk):
    """SAVE_NOW stores a pending change without the delay, and does nothing when nothing is pending."""
    with _Policy(dev, seconds=60):
        before = save_state(dev)
        _set_name(dev, b"QA now")
        dev.pset("STORE.SAVE_NOW")
        took, st = _until_saved(dev, REC_BOARD_NAME, 2.0)
        chk.ok(took < SILENT_S - 0.1, f"stored at once ({took:.2f} s)")
        chk.eq(st.saves, before.saves + 1, "one save")
        dev.pset("STORE.SAVE_NOW")
        time.sleep(0.5)
        chk.eq(save_state(dev).saves, st.saves, "SAVE_NOW with nothing pending writes nothing")


@test("saving", mutating=True)
def unchanged_value_writes_nothing(dev, profile, chk):
    """Setting the board name to what it already is clears from pending without a save."""
    with _Policy(dev, seconds=1):
        before = save_state(dev)
        _set_name(dev, _name(dev))
        dev.pset("STORE.SAVE_NOW")
        _took, st = _until_saved(dev, REC_BOARD_NAME, 2.0 + MARGIN_S)
        chk.eq(st.pending, 0, "nothing left pending")
        chk.eq(st.saves, before.saves, "no save")


@test("saving", mutating=True, flash=True)
def volume_saves_in_silence(dev, profile, chk):
    """With the outputs silent, a master volume change waits for silence and saves within 1 to 4 s."""
    mv, mute = dev.pget("ROUTE.MASTER_VOLUME"), dev.pget("ROUTE.USER_MUTE")
    with _Policy(dev):
        try:
            dev.pset_u8("ROUTE.USER_MUTE", 1)
            time.sleep(2.5)                     # past the silence a save asks for
            before = save_state(dev)
            dev.pset_f32("ROUTE.MASTER_VOLUME", -47.0 if struct.unpack("<f", mv)[0] != -47.0 else -48.0)
            st = save_state(dev)
            chk.ok(_is_pending(st, REC_MASTER_VOLUME), "the volume is pending right after the SET")
            chk.ok(st.flags & SAVE_WAITS_SILENCE, "it waits for silence")
            chk.eq(st.seconds, SECONDS_WAITING, "no countdown")
            took, st = _until_saved(dev, REC_MASTER_VOLUME, 4.0 + MARGIN_S)
            chk.in_range(took, SILENT_S - 0.2, 4.0, "seconds until the save")
            chk.eq(st.saves, before.saves + 1, "one save")
        finally:
            dev.pset("ROUTE.MASTER_VOLUME", mv)
            dev.pset("ROUTE.USER_MUTE", mute)


# --- Holds ------------------------------------------------------------------------------------

@test("saving", mutating=True, flash=True)
def hold_keeps_and_ends(dev, profile, chk):
    """A hold keeps a change pending past the delay, discard brings the stored name back, END saves."""
    with _Policy(dev, seconds=1) as p:
        for op in (HOLD_END, HOLD_DISCARD):
            chk.no_stall(lambda: save_hold(dev, op), f"SAVE_HOLD {op} without a hold")
        expect_stall(chk, lambda: save_hold(dev, 3), "VC_ERR_VALUE", "SAVE_HOLD 3")
        before = save_state(dev)

        save_hold(dev, HOLD_BEGIN)
        _set_name(dev, b"QA held")
        expect_stall(chk, lambda: dev.pset("STORE.SAVE_NOW"), "VC_ERR_STATE", "SAVE_NOW during a hold")
        time.sleep(3.5)                         # past the delay, and past what a silent device needs
        st = save_state(dev)
        chk.ok(st.flags & SAVE_HOLD and _is_pending(st, REC_BOARD_NAME), "still held and pending")
        chk.eq((st.seconds, st.saves), (SECONDS_WAITING, before.saves), "no countdown, no save")
        save_hold(dev, HOLD_DISCARD)
        chk.ok(reached(lambda: _name(dev), p.name, 2.0), "discard brings the stored name back")
        st = save_state(dev)
        chk.ok(not st.flags & SAVE_HOLD and not _is_pending(st, REC_BOARD_NAME), f"hold over, nothing pending: {st}")
        chk.eq(st.saves, before.saves, "a discard saves nothing")
        settle(dev, 0.2)

        save_hold(dev, HOLD_BEGIN)
        _set_name(dev, b"QA kept")
        save_hold(dev, HOLD_END)
        _took, st = _until_saved(dev, REC_BOARD_NAME, 2.0)
        chk.ok(not st.flags & SAVE_HOLD, "END ends the hold")
        chk.eq(st.saves, before.saves + 1, "END saves")
        chk.eq(_name(dev).rstrip(b"\0"), b"QA kept", "END keeps the change")


@test("saving", mutating=True)
def hold_expires(dev, profile, chk):
    """A repeated hold lasts past 10 s; one not repeated for 10 s discards by itself."""
    with _Policy(dev, seconds=1) as p:
        saves = save_state(dev).saves
        save_hold(dev, HOLD_BEGIN)
        start = time.monotonic()
        _set_name(dev, b"QA gone")
        time.sleep(3.0)
        save_hold(dev, HOLD_BEGIN)
        repeated = time.monotonic()
        time.sleep(max(0.0, start + HOLD_LIMIT_S + 1.0 - time.monotonic()))
        chk.ok(save_state(dev).flags & SAVE_HOLD, "repeating the hold extends it")
        chk.ok(reached(lambda: _name(dev), p.name, 4.0, 0.1), "the stored name comes back by itself")
        chk.approx(time.monotonic() - repeated, HOLD_LIMIT_S, 1.0, "seconds after the last repeat")
        st = save_state(dev)
        chk.ok(not st.flags & SAVE_HOLD, "the hold is over")
        chk.eq(st.saves, saves, "nothing was saved")


# --- Sound ------------------------------------------------------------------------------------

@test("saving", mutating=True, flash=True)
def sound_changed_flag(dev, profile, chk):
    """SOUND_CHANGED rises on an EQ or tone SET and clears when the active preset is saved or loaded."""
    require_page(dev, STORE)
    scratch = _scratch_slot(dev)
    if scratch is None:
        raise Skip("every preset slot is occupied; no scratch slot to use")
    live = read_bulk(dev, profile)
    orig_active = dev.pget_u8("STORE.PRESET_ACTIVE")
    out = profile.num_input_channels            # first output channel
    changed = lambda: bool(save_state(dev).flags & SAVE_SOUND_CHANGED)  # noqa: E731
    saved = False
    try:
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        saved = True
        chk.eq(wait_for(lambda: _slot_used(dev, scratch), 1), 1, "scratch preset saved")
        chk.ok(reached(changed, False), "clear after PRESET_SAVE")
        gain = read_band(dev, out, 0).gain_db
        write_band(dev, out, 0, PEAKING, 1000.0, 1.0, -2.0 if gain != -2.0 else -3.0, wait=True)
        chk.ok(changed(), "raised by FILTER.BAND")
        dev.pset("STORE.PRESET_SAVE", b"", scratch)
        chk.ok(reached(changed, False), "clear after saving the active preset again")
        bass = dev.pget_f32("DYN.TONE_BASS")
        dev.pset_f32("DYN.TONE_BASS", -1.0 if bass != -1.0 else -2.0)
        chk.ok(changed(), "raised by DYN.TONE_BASS")
        _load(dev, scratch)
        chk.ok(reached(changed, False), "clear after PRESET_LOAD")
        chk.approx(dev.pget_f32("DYN.TONE_BASS"), bass, 1e-3, "the load brought the saved tone back")
    finally:
        _run_all(lambda: _load(dev, orig_active),
                 lambda: _drop_scratch(dev, scratch) if saved else None,
                 lambda: push_bulk(dev, live))


def _device_marks(dev, out):
    return {"master volume": round(dev.pget_f32("ROUTE.MASTER_VOLUME"), 3),
            "limiter threshold": round(dev.pget_f32("DYN.LIMITER_THRESHOLD", out), 3)}


def _put_marks(dev, out, mv, threshold, gain):
    dev.pset_f32("ROUTE.MASTER_VOLUME", mv)
    dev.pset_f32("DYN.LIMITER_THRESHOLD", threshold, out)
    dev.pset_f32("ROUTE.OUTPUT_GAIN", gain, out)


@test("saving", mutating=True)
def all_params_device_flag(dev, profile, chk):
    """An ALL_PARAMS SET without header flag bit 0 changes the sound only; with it, volume and limiter too."""
    require_page(dev, STORE)
    out = profile.num_output_channels - 1
    live = read_bulk(dev, profile)
    try:
        _put_marks(dev, out, -41.0, -17.0, -9.25)
        blob, sent = read_bulk(dev, profile), _device_marks(dev, out)
        for device in (False, True):
            _put_marks(dev, out, -47.0, -5.0, -3.5)
            want = sent if device else _device_marks(dev, out)
            push_bulk(dev, blob, device=device)
            label = "with the flag" if device else "without the flag"
            chk.approx(dev.pget_f32("ROUTE.OUTPUT_GAIN", out), -9.25, 1e-3, f"{label} the sound applies")
            chk.eq(_device_marks(dev, out), want, f"{label} the device settings")
    finally:
        push_bulk(dev, live)


@test("saving", mutating=True)
def reset_sound_leaves_device(dev, profile, chk):
    """RESET_SOUND puts the live sound to its defaults and leaves volumes, limiter, wiring and presets alone."""
    require_page(dev, STORE)
    out = profile.num_output_channels - 1
    live = read_bulk(dev, profile)

    def device():
        return dict(_device_marks(dev, out), user_volume=dev.pget("ROUTE.USER_VOLUME"),
                    pins=[dev.pget_u8("OUTPUT.PIN", i) for i in range(profile.num_pin_outputs)],
                    types=[dev.pget_u8("OUTPUT.TYPE", s) for s in range(profile.num_spdif)],
                    source=dev.pget_u8("INPUT.SOURCE"), directory=dev.pget("STORE.DIRECTORY"))
    try:
        _put_marks(dev, out, -41.0, -17.0, -9.25)
        dev.pset_f32("DYN.TONE_BASS", -3.0)
        want = device()
        dev.pset("STORE.RESET_SOUND")
        gain = wait_for(lambda: dev.pget_f32("ROUTE.OUTPUT_GAIN", out), 0.0)
        chk.eq(gain, 0.0, "output gain back at its default")
        settle(dev)
        chk.eq(dev.pget_f32("DYN.TONE_BASS"), 0.0, "bass back at its default")
        got = device()
        for k, v in want.items():
            chk.eq(got[k], v, f"RESET_SOUND leaves {k} alone")
        chk.ok(save_state(dev).flags & SAVE_SOUND_CHANGED, "the preset now has unsaved changes")
    finally:
        push_bulk(dev, live)
