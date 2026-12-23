"""
audio_loopback.py — hardware-in-the-loop output & filter tests (group "audio").

Unlike the rest of the suite (control-plane only), these tests measure real
audio: a host signal is played out the DSPi USB audio output, processed by the
DSP, and captured back from DSPi's own USB capture input (the DSPI_LOOPBACK
firmware build, which taps output slot 0 after all DSP), and the measured result
is compared against the firmware's filter math
(tools/filter_tester/compare_filter.py).

Gating: this group is EXCLUDED from the default run; enable with `--audio`
(or `--group audio`). It needs the DSPI_LOOPBACK firmware plus
`sounddevice`+`numpy`+`scipy` (`pip install sounddevice numpy scipy`). If the
deps or the capture interface are absent the tests SKIP (never hard-fail).

The capture is hardwired to output slot 0, so the target slot is slot 0; it is
still auto-probed once per session (the probe empirically confirms which slot
reaches the capture). State is mutated freely; the suite's pre-suite snapshot is
restored at the end.
"""

from __future__ import annotations

import os
import struct
import threading
import time

from ..device import Stall, Timeout
from .. import coreaudio
from ..framework import test, Skip, REGISTRY
from ..helpers import (band_addr, read_field, read_route, save_state, store_pending, wait_for, write_band,
                       write_route)
from .. import audio

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None


# --- Tolerances / parameters (tunable) --------------------------------------

MAG_TOL_DB = 0.7        # max |measured - expected| magnitude error
PHASE_TOL_DEG = 6.0     # max phase-shape error (after removing fixed delay), all-pass
CORR_MIN = 0.30         # cross-correlation strength that means "signal present"
NOISE_MAX_DBFS = -100.0
RESIDUAL_MAX_DBFS = -80.0   # flat-path per-sample residual (bit-exact-ish)
GAIN_TOL_DB = 0.5           # flat-path overall gain vs unity

# --- Operating rates --------------------------------------------------------
# DSPi follows the host USB rate. The capture advertises 44.1/48 kHz only, so
# the playback-only 96 kHz cannot be measured; _require_rate() skips there.
FS = audio.DEFAULT_FS       # 48 kHz, the primary rate
FS_ALT = 44100              # secondary rate

# The full matrix runs at every rate in RATES. Only one config in the tables
# changes DSP path between 48 and 44.1 kHz (the boundary is Fs/7.5), but the
# coefficients are recomputed from fs for all of them, so both rates are run by
# default; --audio-rates narrows it (e.g. to a single rate for a faster pass).
_RATES_ENV = os.environ.get("DSPI_AUDIO_RATES", "").replace(",", " ").split()
RATES = [int(r) for r in _RATES_ENV] if _RATES_ENV else [FS, FS_ALT]

# Empty at the first primary rate, so existing test names stay comparable.
_RATE_TAGS = {48000: "48k", 44100: "44k1", 96000: "96k"}


def _rate_tag(fs):
    return "" if fs == RATES[0] else "_" + _RATE_TAGS.get(fs, str(fs))

# FilterType enum (firmware) by RBJ-reference name.
TYPE = {"peaking": 1, "lowshelf": 2, "highshelf": 3, "lowpass": 4, "highpass": 5,
        "notch": 6, "allpass": 7, "allpass1": 8, "lowshelf1": 9, "highshelf1": 10,
        "lowpass1":12, "highpass1":13}

FLAT = 0
INPUT_USB = 0
# Crossover bands live above the PEQ block at wire indices
# [XOVER_BAND_BASE .. XOVER_BAND_BASE + MAX_XOVER_BANDS - 1] (config.h).
XO_BAND = 20                  # XOVER_BAND_BASE
XO_BANDS = 4                  # MAX_XOVER_BANDS
TYPE_SPDIF, TYPE_I2S = 0, 1   # OutputType enum (firmware)

# Capture servo counters: DSPI_LOOPBACK builds only, VC_ERR_UNKNOWN on a release build.
LOOPBACK_STATS = "DIAG.LOOPBACK_STATS"

# The loopback capture function advertises 44.1/48 kHz only, and the servo can
# emit at most LOOPBACK_MAX_FRAMES_PER_PACKET (52) stereo frames per USB frame.
# The playback function also advertises 96 kHz, so the device can legitimately be
# running at a rate the capture cannot carry; measuring there yields garbage.
CAPTURE_MAX_RATE = 48000

# Magnitude-shaping PEQ configs: (name, rbj_name, fc, Q, gain_db). Frequencies
# straddle the RP2350 SVF/biquad boundary (Fs/7.5 ~= 6400 Hz @ 48 kHz).

PEQ_CONFIGS = [
    ("lowpass1_lo",   "lowpass1",      300.0, 0.707, 0.0),
    ("lowpass1_hi",   "lowpass1",     9000.0, 0.707, 0.0),
    ("highpass1_lo",  "highpass1",     300.0, 0.707, 0.0),
    ("highpass1_hi",  "highpass1",    9000.0, 0.707, 0.0),
    ("peaking_lo",    "peaking",       300.0, 2.0,   6.0),
    ("peaking_hi",    "peaking",      9000.0, 2.0,   6.0),
    ("peaking_cut",   "peaking",      1000.0, 1.0,  -6.0),
    ("lowshelf_lo",   "lowshelf",      300.0, 0.707, 6.0),
    ("lowshelf_hi",   "lowshelf",     9000.0, 0.707, 6.0),
    ("highshelf_lo",  "highshelf",     300.0, 0.707, 6.0),
    ("highshelf_hi",  "highshelf",    9000.0, 0.707, 6.0),
    ("lowpass_lo",    "lowpass",       300.0, 0.707, 0.0),
    ("lowpass_hi",    "lowpass",      9000.0, 0.707, 0.0),
    ("highpass_lo",   "highpass",      300.0, 0.707, 0.0),
    ("highpass_hi",   "highpass",     9000.0, 0.707, 0.0),
    ("notch_lo",      "notch",         300.0, 4.0,   0.0),
    ("notch_hi",      "notch",        9000.0, 4.0,   0.0),
    ("lowshelf1_lo",  "lowshelf1",     300.0, 0.707, 6.0),
    ("lowshelf1_hi",  "lowshelf1",    9000.0, 0.707, 6.0),
    ("highshelf1_lo", "highshelf1",    300.0, 0.707, 6.0),
    ("highshelf1_hi", "highshelf1",   9000.0, 0.707, 6.0),
    ("allpass1_lo",   "allpass1",      300.0, 0.707, 0.0),
    ("allpass1_hi",   "allpass1",     9000.0, 0.707, 0.0),
    ("allpass_lo",    "allpass",       300.0, 0.707, 0.0),
    ("allpass_hi",    "allpass",      9000.0, 0.707, 0.0),
]


# --- Deferred-operation barriers --------------------------------------------
# Output-type, input-source and rate changes are applied by the main loop, and
# each SET no-ops when the request already matches the APPLIED state. So a round
# trip issued faster than the main loop gets silently swallowed. wait_ready()
# only proves liveness; poll the applied state instead.

BARRIER_TIMEOUT_S = 4.0
BARRIER_POLL_S = 0.05

# A pipeline reset drains the loopback ring, so the capture servo emits silence
# until it re-primes. Measuring inside that window reads a splice, not the DSP.
PIPELINE_SETTLE_S = 2.0


def _wait_applied(getter, expected, timeout_s=None, poll_s=None):
    """Poll `getter()` until it reports `expected`; return the last value read.

    Stalls are tolerated: a deferred reset briefly disables the control IRQ.
    Bounds resolve from the module constants here, not in the signature, so
    raising BARRIER_TIMEOUT_S at runtime actually takes effect.
    """
    return wait_for(getter, expected, BARRIER_TIMEOUT_S if timeout_s is None else timeout_s,
                    BARRIER_POLL_S if poll_s is None else poll_s)


def _read_settled(getter, timeout_s=None):
    """Read a device value tolerating a settling reset's control-IRQ blackout;
    None if it never answers. Entry-time reads need this or a bare GET escapes
    as an unexpected STALL and turns the test into an ERROR."""
    timeout_s = BARRIER_TIMEOUT_S if timeout_s is None else timeout_s
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            return getter()
        except (Stall, Timeout):
            if time.monotonic() >= deadline:
                return None
            time.sleep(BARRIER_POLL_S)


def _set_output_type(dev, slot, otype):
    """Switch `slot` to `otype` and wait until APPLIED; True on success.
    A request matching the applied type costs one GET and no reset."""
    cur = _read_settled(lambda: dev.pget_u8("OUTPUT.TYPE", slot))
    if cur is None:
        return False        # device never answered
    if cur == otype:
        return True
    if _optional(lambda: dev.pset_u8("OUTPUT.TYPE", otype, slot), False) is False:
        return False        # refused outright (bad slot / type / pin conflict)
    if _wait_applied(lambda: dev.pget_u8("OUTPUT.TYPE", slot), otype) != otype:
        return False        # accepted but never applied
    time.sleep(PIPELINE_SETTLE_S)
    return True


def _set_input_source(dev, src):
    """Switch the input source and wait until it is APPLIED.  Returns True on
    success; a refused source (e.g. a disabled S/PDIF 2/3) returns False."""
    cur = _read_settled(lambda: dev.pget_u8("INPUT.SOURCE"))
    if cur is None:
        return False
    if cur == src:
        return True
    if _optional(lambda: dev.pset_u8("INPUT.SOURCE", src), False) is False:
        return False
    if _wait_applied(lambda: dev.pget_u8("INPUT.SOURCE"), src) != src:
        return False
    time.sleep(PIPELINE_SETTLE_S)
    return True


def _glitches(dev):
    """(dropped frames, underruns) from the capture servo, None if unavailable.

    A dropped or inserted frame splices the captured stream and fails a strict
    comparison exactly as a DSP fault would; sampling these tells them apart.
    """
    raw = _optional(lambda: dev.pget(LOOPBACK_STATS, length=8))
    return None if raw is None or len(raw) < 8 else struct.unpack_from("<II", raw)


SAVE_FADE_S = 0.2           # the mute bracket of a save, faded back up


def _store_settings(dev):
    """Save pending settings now: a save that fires during a capture mutes it."""
    if save_state(dev).pending:
        store_pending(dev)
        time.sleep(SAVE_FADE_S)


# Capture dump instrumentation (test_failures_diag.md section 8): with
# DSPI_AUDIO_DUMP=<dir> every capture's raw waveforms + context go to <dir> as
# sequential .npz files, so a failing full run can be analysed offline.
_DUMP_DIR = os.environ.get("DSPI_AUDIO_DUMP") or None
_DUMP_SEQ = [0]


def _dump_capture(dev, before, after):
    if not _DUMP_DIR or np is None or audio.LAST_RUN is None:
        return
    import json
    from .. import framework
    run = audio.LAST_RUN
    _DUMP_SEQ[0] += 1
    os.makedirs(_DUMP_DIR, exist_ok=True)
    name = framework.CURRENT_TEST or "unknown"
    extra = {}
    for label, struct_name, field in (("spdif_under", "SYS.SPDIF_TX_STATS", "spdif_underruns"),
                                      ("clk_sys", "SYS.SYSTEM_STATUS", "clk_sys_hz"),
                                      ("dma_starve", "SYS.SPDIF_TX_STATS", "dma_starvations"),
                                      ("usb_ring_over", "SYS.USB_AUDIO_STATUS", "ring_overruns")):
        extra[label] = _optional(lambda n=struct_name, f=field: read_field(dev, n, f))
    meta = {"test": name, "seq": _DUMP_SEQ[0], "fs_host": run["fs"],
            "attempts": run["attempts"], "final_bad": run["final_bad"],
            "in_blocks": run.get("in_blocks"), "in_block_max": run.get("in_block_max"),
            "glitch_before": before, "glitch_after": after,
            "dev_rate": _optional(lambda: _sample_rate(dev)),
            "counters": extra, "time": time.time()}
    np.savez(os.path.join(_DUMP_DIR, f"{_DUMP_SEQ[0]:04d}_{name}.npz"),
             exc=run["exc"], cap=run["cap"], meta=json.dumps(meta))


# Engine heals performed this run: (test name, gap count) per event. Reported
# by rate_switch_round_trip so a chronically tripping host is visible.
_HEAL_EVENTS = []
_MAX_HEALS_PER_CAPTURE = 2


def _heal_capture_engine(dev):
    """Reset coreaudiod's input engine by bouncing the nominal rate.

    The zero-stuffing runaway lives in the host engine and survives stream
    close/reopen; only an engine reconfigure clears it (test_failures_diag.md
    8a-2/8c). Ends back at the entry rate; True on success.
    """
    cur = _device_rate(dev)
    if cur not in (48000, 44100):
        return False
    other = 44100 if cur == 48000 else 48000
    return (_set_rate(dev, None, None, other)
            and _set_rate(dev, None, None, cur))


def _capture(dev, fn, attempts=3):
    """Run a capture, retrying while the servo reports a glitch, and healing
    the host engine when the capture carries the zero-stuffing signature.

    The first capture after a pause routinely underruns: the ring drains, the
    servo emits silence, and the capture comes back dead, which reads as a huge
    measurement error rather than as a transport fault. Skip if it never comes
    back clean, so a dead capture is never asserted on.

    Separately, coreaudiod's input engine can enter a runaway where it
    replaces a growing share of every capture with zeros while no counter on
    either side moves (test_failures_diag.md section 8a). Detected via
    audio.capture_zero_gaps() and healed by a nominal-rate bounce; a capture
    that stays gapped after _MAX_HEALS_PER_CAPTURE heals fails loudly.
    """
    glitch_tries = 0
    heals = 0
    while True:
        _store_settings(dev)
        before = _glitches(dev)
        result = fn()
        after = _glitches(dev)
        _dump_capture(dev, before, after)
        if not (before is None or after is None or after == before):
            glitch_tries += 1
            if glitch_tries >= attempts:
                delta = (after[0] - before[0], after[1] - before[1])
                raise Skip(f"capture never came back clean in {attempts} attempts "
                           f"(last: +{delta[0]} dropped, +{delta[1]} underrun)")
            continue
        run = audio.LAST_RUN
        gaps = 0 if run is None else audio.capture_zero_gaps(run["cap"], run["exc"])
        if gaps:
            if heals >= _MAX_HEALS_PER_CAPTURE:
                raise RuntimeError(
                    f"capture still zero-stuffed after {heals} engine heals "
                    f"({gaps} gaps): the coreaudiod input-engine runaway "
                    f"persists; see tools/dspi_test/test_failures_diag.md")
            heals += 1
            from .. import framework
            _HEAL_EVENTS.append((framework.CURRENT_TEST or "?", gaps))
            print(f"    ! zero-stuffed capture ({gaps} gaps): bouncing the "
                  f"CoreAudio nominal rate to reset the input engine", flush=True)
            if not _heal_capture_engine(dev):
                raise Skip("engine heal failed: could not bounce the nominal rate")
            continue
        return result


def _sample_rate(dev):
    return read_field(dev, "SYS.SYSTEM_STATUS", "sample_rate_hz")


def _device_rate(dev):
    """DSPi's live operating rate (audio_state.freq), or None if it will not
    answer (see _read_settled)."""
    return _read_settled(lambda: _sample_rate(dev))


def _set_rate(dev, out_dev, in_dev, fs):
    """Move DSPi to `fs` and wait until applied; True on success.

    There is no vendor command: DSPi follows the host USB rate. Opening a
    stream at `fs` is NOT enough, since CoreAudio accepts it and resamples in
    software; the device only moves when the HAL's nominal rate is set on both
    of its audio functions (see coreaudio.py).
    """
    if _device_rate(dev) == fs:
        return True
    if not coreaudio.set_rate_by_name(audio.DSPI_OUT_NAME, fs):
        return False
    got = _wait_applied(lambda: _sample_rate(dev), fs)
    if got != fs:
        return False
    time.sleep(PIPELINE_SETTLE_S)
    return True


def _require_rate(dev, fs):
    """Skip unless the device is actually running at `fs`.

    Every reference here is computed from fs, and the capture streams at
    audio_state.freq regardless, so a mismatch is a silent pitch error.
    """
    actual = _device_rate(dev)
    if actual is None:
        raise Skip("device would not report its sample rate (still settling?)")
    if actual != fs:
        if actual > CAPTURE_MAX_RATE:
            raise Skip(f"device at {actual} Hz: above the loopback capture's "
                       f"{CAPTURE_MAX_RATE} Hz ceiling (servo cannot carry it)")
        raise Skip(f"device at {actual} Hz, tests reference {fs} Hz "
                   f"(set the host stream rate to {fs})")
    return actual


# --- Vendor-command helpers --------------------------------------------------

def _set_band(dev, ch, band, ftype, freq, q, gain, qp_x512=0):
    """FILTER.BAND write, blocking until it reads back: the write is deferred and
    the next measurement must see it applied."""
    return write_band(dev, ch, band, ftype, freq, q, gain, qp_x512=qp_x512, wait=True)


def _route(dev, inp, out, enabled, gain_db=0.0, phase=0):
    write_route(dev, inp, out, enabled, gain_db, phase)


def _signal_amp(gain_db):
    """Pick a sweep amplitude so the post-filter peak stays well below 0 dBFS."""
    boost = 10.0 ** (max(gain_db, 0.0) / 20.0)
    return min(0.4, 0.6 / boost)


# --- Session rig (devices + auto-probed target slot), discovered once --------

_RIG = {}        # fs -> rig dict, built on first use at that rate
_RIG_FAIL = {}   # fs -> reason, once we know that rate is unusable
_DEVS = None     # (out_dev, in_dev, info) from find_devices(), rate-independent

# Rate a _rate_variant() wrapper has selected for the test currently running.
# The framework runs tests strictly serially, so a module-level current-rate is
# safe; it lets an existing test body be replayed at another rate untouched.
_ACTIVE_FS = None


def _slot_indices(profile, slot):
    """For output slot `s`: (out_l, out_r) matrix/enable/gain indices (0-based
    output index) and (ch_l, ch_r) EQ channel indices.  In the unified channel
    model the EQ channel space is inputs [0..NUM_INPUT-1] followed by outputs, so
    output EQ channels start at NUM_INPUT_CHANNELS (2 on RP2040, 8 on RP2350) —
    NOT a fixed +2."""
    out_l, out_r = 2 * slot, 2 * slot + 1
    base = profile.num_input_channels
    return out_l, out_r, base + out_l, base + out_r


def _optional(fn, default=None):
    """Run a device call that a given platform may not implement, returning
    `default` on STALL (e.g. the upmixer, which is RP2350-only)."""
    try:
        return fn()
    except Stall:
        return default


def _baseline(dev, profile):
    """Put every stage that can perturb a measurement into a known-inert state.

    The group runs against the device's live preset, so anything not zeroed
    here is preset-dependent. loopback_baseline_clean verifies the result.
    """
    if not _set_input_source(dev, INPUT_USB):
        raise Skip("could not switch the input source to USB")

    # Gain stages.  Master volume powers on at MASTER_VOL_DEFAULT_DB (-20 dB),
    # and user volume / user mute are independent stages; all must be zeroed or
    # absolute-level measurements read low.
    dev.pset_f32("ROUTE.MASTER_VOLUME", 0.0)
    dev.pset_f32("ROUTE.USER_VOLUME", 0.0)
    dev.pset_u8("ROUTE.USER_MUTE", 0)
    for ch in range(profile.num_input_channels):
        dev.pset_f32("ROUTE.PREAMP", 0.0, ch)

    # Per-input PEQ off.  bypass_master_eq gates ONLY the per-input EQ pass
    # (audio_pipeline.c PASS 2, both platforms); output-channel EQ is untouched,
    # and that is what the filter tests drive.
    dev.pset_u8("FILTER.EQ_BYPASS", 1)

    # Each sits on a different part of the chain, so none covers the others.
    dev.pset_u8("DYN.LOUDNESS_ENABLE", 0)
    _optional(lambda: dev.pset_u8("DYN.LOUDNESS_TREBLE", 1))   # loudness_shape expects the treble shelf
    dev.pset_u8("FX.CROSSFEED_ENABLE", 0)
    dev.pset_u8("DYN.LEVELLER_ENABLE", 0)
    dev.pset_u8("FX.PSYBASS_ENABLE", 0)
    _optional(lambda: dev.pset_f32("FX.UPMIX_ENABLE", 0.0))
    _optional(lambda: dev.pset("MEAS.SIGGEN_STOP_NOW"))

    # Output stage at unity on EVERY output, not just the target pair: a stray
    # delay or mute on the other leg would skew an inter-leg lag measurement.
    for out in range(profile.num_output_channels):
        dev.pset_f32("ROUTE.OUTPUT_GAIN", 0.0, out)
        dev.pset_u8("ROUTE.OUTPUT_MUTE", 0, out)
        dev.pset_f32("ROUTE.OUTPUT_DELAY", 0.0, out)
    dev.wait_ready()


def _neutral_state(dev, profile):
    """Read back what _baseline() set, as [(label, expected, actual), ...].

    Entries a platform does not implement are reported with actual=None by
    _optional() and skipped by the caller."""
    checks = [
        ("input source",   INPUT_USB, _optional(lambda: dev.pget_u8("INPUT.SOURCE"))),
        ("master volume",  0.0,  _optional(lambda: dev.pget_f32("ROUTE.MASTER_VOLUME"))),
        ("user volume",    0.0,  _optional(lambda: dev.pget_f32("ROUTE.USER_VOLUME"))),
        ("user mute",      0,    _optional(lambda: dev.pget_u8("ROUTE.USER_MUTE"))),
        ("input EQ bypass", 1,   _optional(lambda: dev.pget_u8("FILTER.EQ_BYPASS"))),
        ("loudness",       0,    _optional(lambda: dev.pget_u8("DYN.LOUDNESS_ENABLE"))),
        ("crossfeed",      0,    _optional(lambda: dev.pget_u8("FX.CROSSFEED_ENABLE"))),
        ("leveller",       0,    _optional(lambda: dev.pget_u8("DYN.LEVELLER_ENABLE"))),
        ("psybass",        0,    _optional(lambda: dev.pget_u8("FX.PSYBASS_ENABLE"))),
    ]
    for ch in range(profile.num_input_channels):
        checks.append((f"preamp ch{ch}", 0.0,
                       _optional(lambda c=ch: dev.pget_f32("ROUTE.PREAMP", c))))
    for out in range(profile.num_output_channels):
        checks.append((f"output {out} gain", 0.0,
                       _optional(lambda o=out: dev.pget_f32("ROUTE.OUTPUT_GAIN", o))))
        checks.append((f"output {out} mute", 0,
                       _optional(lambda o=out: dev.pget_u8("ROUTE.OUTPUT_MUTE", o))))
        checks.append((f"output {out} delay", 0.0,
                       _optional(lambda o=out: dev.pget_f32("ROUTE.OUTPUT_DELAY", o))))
    # Upmixer: RP2350-only, so absent entries are legitimate.  Its status byte 0
    # is "processing this packet stream", which is what actually matters.
    st = _optional(lambda: dev.pget("FX.UPMIX_STATUS", length=16))
    if st is not None:
        checks.append(("upmixer active", 0, st[0]))
    return checks


def _route_only(dev, profile, out_l, out_r):
    """Route USB L/R 1:1 to the (out_l, out_r) pair at 0 dB and disable every
    other crosspoint. Matrix writes apply immediately (no deferred reset).

    EVERY input row is cleared, so a multichannel input left on rows 2..7
    cannot still feed the target output.
    """
    for inp in range(profile.num_input_channels):
        for out in range(profile.num_output_channels):
            _route(dev, inp, out, 0)
    _route(dev, 0, out_l, 1, 0.0)   # USB L -> target L
    _route(dev, 1, out_r, 1, 0.0)   # USB R -> target R


_BAND_CEILING = {}   # channel -> PEQ band count, probed once per channel


def _band_ceiling(dev, ch, hi=16):
    """PEQ band count for THIS channel: the smallest band index whose GET STALLs.
    channel_band_counts[] is per-channel, and profile.band_ceiling comes from
    channel 0 (an input), so it can under-flatten the output channels."""
    if ch in _BAND_CEILING:
        return _BAND_CEILING[ch]
    ceiling = hi + 1
    for band in range(hi + 1):
        try:
            dev.pget("FILTER.BAND", band_addr(ch, band), 16)
        except Stall:
            ceiling = band
            break
    _BAND_CEILING[ch] = ceiling
    return ceiling


def _config_slot(dev, profile, slot, flatten_all=False, otype=TYPE_SPDIF):
    """Make `slot` the only output carrying USB audio (1:1, 0 dB), as output
    type `otype` (S/PDIF or I2S). Returns (ch_l, ch_r). With flatten_all, zero
    every band on both channels. The loopback tap is pre-encoder, so the
    captured DSP output is identical for either output type."""
    out_l, out_r, ch_l, ch_r = _slot_indices(profile, slot)
    if not _set_output_type(dev, slot, otype):
        raise Skip(f"slot {slot} could not be set to "
                   f"{'I2S' if otype == TYPE_I2S else 'S/PDIF'} output "
                   f"(check BCK pin / pin conflict)")
    dev.pset_u8("ROUTE.OUTPUT_ENABLE", 1, out_l)
    dev.pset_u8("ROUTE.OUTPUT_ENABLE", 1, out_r)
    dev.wait_ready()
    _route_only(dev, profile, out_l, out_r)
    if flatten_all:
        for ch in (ch_l, ch_r):
            for b in range(_band_ceiling(dev, ch)):
                _set_band(dev, ch, b, FLAT, 1000.0, 0.707, 0.0)
            for b in range(XO_BAND, XO_BAND + XO_BANDS):
                _set_band(dev, ch, b, FLAT, 1000.0, 0.707, 0.0)
    dev.wait_ready()
    return ch_l, ch_r


def _autoprobe_slot(dev, profile, out_dev, in_dev, fs):
    """Find which output slot the DSPi capture receives. With the DSPI_LOOPBACK
    tap this is always slot 0, but each slot is still probed in ISOLATION (USB
    routed to only that slot, all others muted) so the result is confirmed
    empirically: only the slot the capture taps shows signal — otherwise an
    earlier-routed slot keeps carrying audio and every later probe would falsely
    succeed."""
    for k in range(profile.num_spdif):     # enable all S/PDIF outputs once
        ol, orr = 2 * k, 2 * k + 1
        if not _set_output_type(dev, k, TYPE_SPDIF):
            raise Skip(f"could not put slot {k} into S/PDIF mode for the probe")
        dev.pset_u8("ROUTE.OUTPUT_ENABLE", 1, ol)
        dev.pset_u8("ROUTE.OUTPUT_ENABLE", 1, orr)
    dev.wait_ready()

    best, best_lvl = None, -200.0
    for slot in range(profile.num_spdif):
        out_l, out_r, _cl, _cr = _slot_indices(profile, slot)
        _route_only(dev, profile, out_l, out_r)
        level, _thd, strength = _capture(dev, lambda: audio.measure_tone(out_dev, in_dev, 0, fs, 1000.0, amp=0.3))
        if strength > CORR_MIN and level > best_lvl:
            best, best_lvl = slot, level
    if best is None:
        raise Skip("no output slot reached the DSPi capture — check input source (USB) / slot-0 routing")
    return best


def _find_devices_once():
    """Host audio devices, discovered once (they do not depend on the rate)."""
    global _DEVS
    if _DEVS is None:
        _DEVS = audio.find_devices()
    return _DEVS


def _get_rig(dev, profile, fs=None):
    """Rig for `fs`, building it on first use at that rate and caching it.

    `fs` defaults to whatever rate the running test was registered for
    (_ACTIVE_FS), or the primary rate for the tests registered directly.
    """
    if fs is None:
        fs = _ACTIVE_FS if _ACTIVE_FS is not None else RATES[0]
    if fs in _RIG_FAIL:
        raise Skip(_RIG_FAIL[fs])
    if np is None:
        _RIG_FAIL[fs] = "numpy not installed (pip install numpy scipy sounddevice)"
        raise Skip(_RIG_FAIL[fs])
    try:
        out_dev, in_dev, info = _find_devices_once()
    except audio.AudioUnavailable as e:
        _RIG_FAIL[fs] = f"audio loopback unavailable: {e}"
        raise Skip(_RIG_FAIL[fs])

    if fs in _RIG:
        # The device may have been moved since this rig was built (the previous
        # test ran at another rate, or another host client changed it), so put
        # it back before measuring rather than just failing the comparison.
        if not _set_rate(dev, out_dev, in_dev, fs):
            raise Skip(f"could not return the device to {fs} Hz "
                       f"(now at {_device_rate(dev)})")
        return _RIG[fs]


    try:
        _baseline(dev, profile)
        if not _set_rate(dev, out_dev, in_dev, fs):
            # _require_rate names the specific reason (wrong rate, or above the
            # capture's ceiling) and always raises here, since the rate cannot
            # match after _set_rate failed.
            _require_rate(dev, fs)
            raise Skip(f"host would not move the device to {fs} Hz")
        # The target slot is a property of the loopback tap, not of the rate, so
        # a second rate reuses it rather than paying for another probe sweep.
        slot = next(iter(_RIG.values()))["slot"] if _RIG else \
            _autoprobe_slot(dev, profile, out_dev, in_dev, fs)
        ch_l, ch_r = _config_slot(dev, profile, slot, flatten_all=True)
    except Skip as e:
        # Rig setup runs once per rate.  Cache the reason so the remaining tests
        # at this rate skip instantly rather than each re-running the whole
        # (multi-second, barrier-bounded) setup and re-reporting the same fault.
        _RIG_FAIL[fs] = str(e)
        raise
    _RIG[fs] = {"out": out_dev, "in": in_dev, "chan": 0, "slot": slot,
                "ch_l": ch_l, "ch_r": ch_r, "fs": fs,
                "out_name": info["out"]["name"], "in_name": info["in"]["name"]}
    return _RIG[fs]


def _expected(rbj_name, fc, q, gain, fs, freqs):
    """Expected (mag_db, phase_deg) at `freqs` from the RBJ reference."""
    from tools.filter_tester.compare_filter import rbj_coefficients, eval_biquad
    coefs = rbj_coefficients(rbj_name, fc, q, gain, fs)
    w = 2.0 * np.pi * np.asarray(freqs) / fs
    H = eval_biquad(coefs, w)
    return 20.0 * np.log10(np.abs(H) + 1e-30), np.degrees(np.unwrap(np.angle(H)))


def _phase_shape_err(freqs, meas_deg, exp_deg):
    """Max phase error after removing a best-fit (delay + offset), so residual
    sub-sample alignment delay does not masquerade as a phase error."""
    d = np.asarray(meas_deg) - np.asarray(exp_deg)
    A = np.vstack([np.asarray(freqs), np.ones_like(freqs)]).T
    coef, *_ = np.linalg.lstsq(A, d, rcond=None)
    return float(np.max(np.abs(d - A @ coef)))


def _test_freqs(fs):
    return np.logspace(np.log10(40.0), np.log10(fs * 0.40), 64)


# --- Tests ------------------------------------------------------------------

# Where this module's own registrations begin, so the per-rate replay below can
# pick out exactly the tests defined here (REGISTRY is shared by every module).
_REGISTRY_MARK = len(REGISTRY)


@test("audio", mutating=True)
def loopback_baseline_clean(dev, profile, chk):
    """Every stage the measurements assume inert really is inert.

    Registered first, so a baseline that did not take gives one failure naming
    the stage rather than ~80 downstream failures with no cause.
    """
    rig = _get_rig(dev, profile)
    chk.note(f"out='{rig['out_name']}' in='{rig['in_name']}' slot={rig['slot']} "
             f"ch_l={rig['ch_l']} ch_r={rig['ch_r']} fs={rig['fs']}")
    bad = []
    for label, want, got in _neutral_state(dev, profile):
        if got is None:
            continue          # not implemented on this platform
        ok = abs(got - want) < 1e-3 if isinstance(want, float) else got == want
        if not ok:
            bad.append(f"{label}={got!r} (want {want!r})")
    chk.ok(not bad, "baseline not neutral: " + ", ".join(bad[:8]) +
           (f" (+{len(bad) - 8} more)" if len(bad) > 8 else ""))

    # Matrix isolation: exactly USB L -> target L and USB R -> target R are
    # enabled.  This is what makes "unrouted crosspoint is silent" and the
    # auto-probe's isolation claim meaningful.
    out_l, out_r, _cl, _cr = _slot_indices(profile, rig["slot"])
    want_on = {(0, out_l), (1, out_r)}
    stray = []
    for inp in range(profile.num_input_channels):
        for out in range(profile.num_output_channels):
            r = _optional(lambda i=inp, o=out: read_route(dev, i, o))
            if r is None:
                continue
            enabled = bool(r.enabled)
            if enabled != ((inp, out) in want_on):
                stray.append(f"in{inp}->out{out}={'on' if enabled else 'off'}")
    chk.ok(not stray, "matrix not isolated to the target pair: " + ", ".join(stray[:8]) +
           (f" (+{len(stray) - 8} more)" if len(stray) > 8 else ""))
    chk.note(f"band ceilings: ch_l={_band_ceiling(dev, rig['ch_l'])} "
             f"ch_r={_band_ceiling(dev, rig['ch_r'])} (profile says {profile.band_ceiling})")


@test("audio", mutating=True)
def loopback_integrity(dev, profile, chk):
    """Flat path: signal reaches the DSPi capture at unity, low noise/THD, near bit-exact."""
    rig = _get_rig(dev, profile)
    chk.note(f"out='{rig['out_name']}' in='{rig['in_name']}' slot={rig['slot']} "
             f"ch_l={rig['ch_l']} fs={rig['fs']}")
    _set_band(dev, rig["ch_l"], 0, FLAT, 1000.0, 0.707, 0.0)
    dev.wait_ready()

    amp = 0.4
    level, thd, strength = _capture(dev, lambda: audio.measure_tone(rig["out"], rig["in"], rig["chan"],
                                              rig["fs"], 1000.0, amp=amp))
    chk.ok(strength > CORR_MIN, f"tone reaches DSPi capture (corr {strength:.2f})")
    exp_level = 20.0 * np.log10(amp / np.sqrt(2.0))
    chk.approx(level, exp_level, 1.0, f"tone level ~{exp_level:.1f} dBFS")
    chk.ok(thd < 0.1, f"THD {thd:.4f}% < 0.1%")

    noise = _capture(dev, lambda: audio.measure_noise(rig["out"], rig["in"], rig["chan"], rig["fs"]))
    chk.ok(noise < NOISE_MAX_DBFS, f"noise floor {noise:.1f} dBFS < {NOISE_MAX_DBFS}")

    resid, scale = _capture(
        dev, lambda: audio.bit_exact_residual(rig["out"], rig["in"], rig["chan"], rig["fs"]))
    chk.ok(resid < RESIDUAL_MAX_DBFS, f"flat-path residual {resid:.1f} dBFS < {RESIDUAL_MAX_DBFS}")
    # The S/PDIF path may invert polarity (scale < 0); that is fine for a DAC.
    # Check |scale| for unity magnitude and just report the sign.
    gain_db = 20.0 * np.log10(abs(scale) + 1e-20)
    chk.approx(gain_db, 0.0, GAIN_TOL_DB,
               f"path gain ~0 dB (|scale| {abs(scale):.4f}, polarity {'+' if scale >= 0 else '-'})")
    chk.note(f"level={level:.2f}dBFS thd={thd:.4f}% noise={noise:.1f}dBFS "
             f"residual={resid:.1f}dBFS scale={scale:.4f}")


@test("audio", mutating=True)
def loopback_allpass_phase(dev, profile, chk):
    """First-order all-pass: magnitude stays flat and the phase shape matches."""
    rig = _get_rig(dev, profile)
    fc, q = 1000.0, 0.707
    _set_band(dev, rig["ch_l"], 0, TYPE["allpass1"], fc, q, 0.0)
    dev.wait_ready()
    freqs = _test_freqs(rig["fs"])
    mag, phase, strength = _capture(dev, lambda: audio.measure_transfer(rig["out"], rig["in"], rig["chan"],
                                                  rig["fs"], freqs, amp=0.4))
    chk.ok(strength > CORR_MIN, f"signal present (corr {strength:.2f})")
    chk.ok(float(np.max(np.abs(mag))) < 0.3, f"all-pass magnitude flat (max |{np.max(np.abs(mag)):.3f}| dB)")
    _, exp_phase = _expected("allpass1", fc, q, 0.0, rig["fs"], freqs)
    perr = _phase_shape_err(freqs, phase, exp_phase)
    chk.ok(perr < PHASE_TOL_DEG, f"all-pass phase-shape err {perr:.2f} deg < {PHASE_TOL_DEG}")
    chk.note(f"allpass1 fc={fc}: mag_flat={np.max(np.abs(mag)):.3f}dB phase_err={perr:.2f}deg")


def _make_peq_test(name, rbj_name, fc, q, gain):
    # An all-pass is flat by definition, so a magnitude-only check passes even on
    # a filter that does nothing at all.  Assert the phase shape too, or these
    # configs have no fault-detection value.
    is_allpass = rbj_name in ("allpass", "allpass1")

    def fn(dev, profile, chk):
        rig = _get_rig(dev, profile)
        _set_band(dev, rig["ch_l"], 0, TYPE[rbj_name], fc, q, gain)
        dev.wait_ready()
        freqs = _test_freqs(rig["fs"])
        mag, phase, strength = _capture(dev, lambda: audio.measure_transfer(
            rig["out"], rig["in"], rig["chan"], rig["fs"], freqs, amp=_signal_amp(gain)))
        chk.ok(strength > CORR_MIN, f"signal present (corr {strength:.2f})")
        exp_mag, exp_phase = _expected(rbj_name, fc, q, gain, rig["fs"], freqs)
        err = float(np.max(np.abs(mag - exp_mag)))
        chk.ok(err < MAG_TOL_DB,
               f"{name} fc={fc:g} Q={q:g} gain={gain:g}: max |mag err| {err:.3f} dB < {MAG_TOL_DB}")
        if is_allpass:
            perr = _phase_shape_err(freqs, phase, exp_phase)
            chk.ok(perr < PHASE_TOL_DEG,
                   f"{name} fc={fc:g}: phase-shape err {perr:.2f} deg < {PHASE_TOL_DEG}")
            chk.note(f"{name}: max_mag_err={err:.3f}dB phase_err={perr:.2f}deg corr={strength:.2f}")
        else:
            chk.note(f"{name}: max_mag_err={err:.3f}dB corr={strength:.2f}")
    fn.__name__ = f"peq_{name}"
    fn.__doc__ = f"PEQ {rbj_name} fc={fc:g} Q={q:g} gain={gain:g}: measured FR matches RBJ reference."
    return test("audio", mutating=True)(fn)


# Register one test per PEQ config (distinct names for per-config reporting).
for _name, _rbj, _fc, _q, _gain in PEQ_CONFIGS:
    globals()[f"peq_{_name}"] = _make_peq_test(_name, _rbj, _fc, _q, _gain)


# --- Crossover (XO) frequency response (Phase 1) ----------------------------

XO_MAG_TOL_DB = 1.0          # steeper slopes are more sensitive than mild PEQ
XO_MAG_FLOOR_DB = -60.0      # only compare where |H| is reliably measurable
XO_BASE = 32                 # FILTER_XOVER_FIRST = FILTER_LR2_LP

# Representative spread: families × orders × LP/HP, fc straddling Fs/7.5 (~6400 Hz).
# (name, family, order, is_hp, fc)
XO_CONFIGS = [
    ("lr2_lp_lo",  "lr",  2, False,   500.0),
    ("lr2_lp_hi",  "lr",  2, False,  9000.0),
    ("lr2_hp_lo",  "lr",  2, True,    500.0),
    ("lr2_hp_hi",  "lr",  2, True,   9000.0),
    ("lr4_lp",     "lr",  4, False,   800.0),
    ("lr4_hp",     "lr",  4, True,    800.0),
    ("lr6_hp",     "lr",  6, True,   1000.0),
    ("lr6_lp",     "lr",  6, False,  2000.0),
    ("lr8_lp",     "lr",  8, False,  5000.0),
    ("lr8_hp",     "lr",  8, True,   9000.0),
    ("bw1_lp_lo",  "bw",  1, False,   200.0),
    ("bw1_lp_hi",  "bw",  1, False,  9000.0),
    ("bw1_hp_lo",  "bw",  1, True,    200.0),
    ("bw1_hp_hi",  "bw",  1, True,   9000.0),
    ("bw2_lp",     "bw",  2, False,  1000.0),
    ("bw2_hp",     "bw",  2, True,   1000.0),
    ("bw3_lp",     "bw",  3, False,  2000.0),
    ("bw3_hp",     "bw",  3, True,   2000.0),
    ("bw4_lp",     "bw",  4, False,  3000.0),
    ("bw4_hp",     "bw",  4, True,   3000.0),
    ("bw5_lp",     "bw",  5, False,  5000.0),
    ("bw5_hp",     "bw",  5, True,   5000.0),
    ("bw6_lp",     "bw",  6, False,  7000.0),
    ("bw6_hp",     "bw",  6, True,   7000.0),
    ("bw7_lp",     "bw",  7, False,  9000.0),
    ("bw7_hp",     "bw",  7, True,   9000.0),
    ("bw8_lp",     "bw",  8, False, 10000.0),
    ("bw8_hp",     "bw",  8, True,  10000.0),
    ("bes2_lp",    "bes", 2, False,   500.0),
    ("bes2_hp",    "bes", 2, True,    500.0),
    ("bes4_lp",    "bes", 4, False,  1000.0),
    ("bes4_hp",    "bes", 4, True,   1000.0),
    ("bes6_lp",    "bes", 6, False,  4000.0),
    ("bes6_hp",    "bes", 6, True,   4000.0),
    ("bes8_lp",    "bes", 8, False,  8000.0),
    ("bes8_hp",    "bes", 8, True,   3000.0),
]


def _xo_enum(family, order, is_hp):
    """Firmware FilterType value for a crossover type (config.h, 32..63).
    Mirrors the contiguous enum: LR2/4/6/8, BW1..8, BES2/4/6/8, each LP then HP."""
    if family == "lr":
        base = XO_BASE + 2 * (2, 4, 6, 8).index(order)
    elif family == "bw":
        base = XO_BASE + 8 + 2 * (order - 1)
    elif family == "bes":
        base = XO_BASE + 24 + 2 * (2, 4, 6, 8).index(order)
    else:
        raise ValueError(family)
    return base + (1 if is_hp else 0)


def _xo_reference(family, order, is_hp, fc, fs, freqs):
    """Ground-truth complex H from scipy (same convention as
    tools/filter_tester/test_crossover.py: Butterworth/Bessel direct, LR = BW^2)."""
    try:
        import scipy.signal as sig
    except ImportError:
        raise Skip("scipy not installed (pip install scipy)")
    btype = "highpass" if is_hp else "lowpass"
    if family == "bw":
        sos = sig.butter(order, fc, btype=btype, output="sos", fs=fs)
    elif family == "bes":
        sos = sig.bessel(order, fc, btype=btype, output="sos", fs=fs, norm="mag")
    elif family == "lr":
        bw = sig.butter(order // 2, fc, btype=btype, output="sos", fs=fs)
        sos = np.vstack([bw, bw])
    else:
        raise ValueError(family)
    _, H = sig.sosfreqz(sos, worN=2.0 * np.pi * np.asarray(freqs) / fs)
    return H


def _make_xo_test(name, family, order, is_hp, fc):
    def fn(dev, profile, chk):
        rig = _get_rig(dev, profile)
        ftype = _xo_enum(family, order, is_hp)
        try:
            _set_band(dev, rig["ch_l"], 0, FLAT, 1000.0, 0.707, 0.0)   # clear any leftover PEQ band
            _set_band(dev, rig["ch_l"], XO_BAND, ftype, fc, 0.707, 0.0)
            dev.wait_ready()
            freqs = _test_freqs(rig["fs"])
            mag, _ph, _st = _capture(dev, lambda: audio.measure_transfer(
                rig["out"], rig["in"], rig["chan"], rig["fs"], freqs, amp=0.4))
            exp = 20.0 * np.log10(np.abs(_xo_reference(family, order, is_hp, fc, rig["fs"], freqs)) + 1e-30)
            band = exp > XO_MAG_FLOOR_DB     # compare only the measurable region
            # Presence by passband level, not correlation: a high-pass legitimately
            # cuts most of the sweep's energy, so corr is low even on a clean capture.
            present = float(np.max(mag[band])) if band.any() else -200.0
            chk.ok(present > -20.0, f"{name}: signal reaches passband ({present:.1f} dB)")
            err = float(np.max(np.abs(mag[band] - exp[band]))) if band.any() else 0.0
            chk.ok(err < XO_MAG_TOL_DB,
                   f"{name} fc={fc:g}: max |mag err| {err:.3f} dB < {XO_MAG_TOL_DB} "
                   f"(in the >{XO_MAG_FLOOR_DB:g} dB region)")
            chk.note(f"{name}: max_mag_err={err:.3f}dB passband={present:.2f}dB")
        finally:
            _set_band(dev, rig["ch_l"], XO_BAND, FLAT, 1000.0, 0.707, 0.0)
            dev.wait_ready()
    fn.__name__ = f"xo_{name}"
    fn.__doc__ = (f"Crossover {name} fc={fc:g}: measured FR matches the scipy "
                  f"{family.upper()}{order} reference.")
    return test("audio", mutating=True)(fn)


for _c in XO_CONFIGS:
    globals()[f"xo_{_c[0]}"] = _make_xo_test(*_c)


@test("audio", mutating=True)
def xo_lr4_complementary_sum(dev, profile, chk):
    """Linkwitz-Riley LP+HP at the same fc sum to flat magnitude (the LR property).

    Measures both legs in ONE capture (shared time reference): USB L is routed to
    both target outputs, LR4 LP on the left channel, LR4 HP on the right, and
    |H_LP + H_HP| must be ~0 dB across the band. (LR4 is even-order, so the legs
    are in phase; the path's common delay/polarity cancels in the sum.)
    """
    rig = _get_rig(dev, profile)
    fc = 1000.0
    out_l, out_r, ch_l, ch_r = _slot_indices(profile, rig["slot"])
    try:
        for out in range(profile.num_output_channels):   # USB L -> both target outputs only
            _route(dev, 0, out, 0)
            _route(dev, 1, out, 0)
        _route(dev, 0, out_l, 1, 0.0)
        _route(dev, 0, out_r, 1, 0.0)
        _set_band(dev, ch_l, 0, FLAT, 1000.0, 0.707, 0.0)   # clear leftover PEQ on both legs
        _set_band(dev, ch_r, 0, FLAT, 1000.0, 0.707, 0.0)
        _set_band(dev, ch_l, XO_BAND, _xo_enum("lr", 4, False), fc, 0.707, 0.0)  # LP
        _set_band(dev, ch_r, XO_BAND, _xo_enum("lr", 4, True),  fc, 0.707, 0.0)  # HP
        dev.wait_ready()
        freqs = _test_freqs(rig["fs"])
        h_lp, h_hp, strength = _capture(dev, lambda: audio.measure_complex_2ch(rig["out"], rig["in"], rig["fs"], freqs, amp=0.4))
        chk.ok(strength > CORR_MIN, f"signal present (corr {strength:.2f})")
        summ_db = 20.0 * np.log10(np.abs(h_lp + h_hp) + 1e-30)
        err = float(np.max(np.abs(summ_db)))
        chk.ok(err < 1.0, f"LR4 LP+HP sum flat: max |deviation from 0 dB| {err:.3f} dB < 1.0")
        chk.note(f"lr4_sum: max|sum-0dB|={err:.3f}dB corr={strength:.2f}")
    finally:
        _set_band(dev, ch_l, XO_BAND, FLAT, 1000.0, 0.707, 0.0)
        _set_band(dev, ch_r, XO_BAND, FLAT, 1000.0, 0.707, 0.0)
        dev.wait_ready()


# --- Phase 2: output-stage controls -----------------------------------------

LEVEL_TOL_DB = 0.5
MUTE_FLOOR_DBFS = -80.0


def _flatten_chain(dev, ch):
    """Flatten the PEQ band and crossover band the other tests use, so a level /
    delay / polarity measurement sees a unity filter chain on this channel."""
    _set_band(dev, ch, 0, FLAT, 1000.0, 0.707, 0.0)
    _set_band(dev, ch, XO_BAND, FLAT, 1000.0, 0.707, 0.0)


def _tone_level(dev, rig, freq=1000.0, amp=0.4):
    lvl, _thd, _st = _capture(dev, lambda: audio.measure_tone(rig["out"], rig["in"], rig["chan"], rig["fs"], freq, amp=amp))
    return lvl


@test("audio", mutating=True)
def output_gain_level(dev, profile, chk):
    """Per-output gain: measured level tracks the set dB."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    try:
        _flatten_chain(dev, rig["ch_l"])
        dev.pset_f32("ROUTE.OUTPUT_GAIN", 0.0, out_l); dev.wait_ready()
        base = _tone_level(dev, rig)
        for g in (-6.0, -3.0, 3.0):
            dev.pset_f32("ROUTE.OUTPUT_GAIN", g, out_l); dev.wait_ready()
            chk.approx(_tone_level(dev, rig) - base, g, LEVEL_TOL_DB, f"output gain {g:+g} dB -> level delta")
        chk.note(f"output_gain base={base:.2f}dBFS")
    finally:
        dev.pset_f32("ROUTE.OUTPUT_GAIN", 0.0, out_l); dev.wait_ready()


@test("audio", mutating=True)
def output_mute_silences(dev, profile, chk):
    """Per-output mute drops the output to silence; unmute restores it."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    try:
        _flatten_chain(dev, rig["ch_l"])
        base = _tone_level(dev, rig)
        chk.ok(base > -20.0, f"signal present before mute ({base:.1f} dBFS)")
        dev.pset_u8("ROUTE.OUTPUT_MUTE", 1, out_l); dev.wait_ready()
        muted = _tone_level(dev, rig)
        chk.ok(muted < MUTE_FLOOR_DBFS, f"muted output is silent ({muted:.1f} dBFS)")
        dev.pset_u8("ROUTE.OUTPUT_MUTE", 0, out_l); dev.wait_ready()
        chk.approx(_tone_level(dev, rig), base, LEVEL_TOL_DB, "unmute restores level")
        chk.note(f"mute: base={base:.1f} muted={muted:.1f} dBFS")
    finally:
        dev.pset_u8("ROUTE.OUTPUT_MUTE", 0, out_l); dev.wait_ready()


@test("audio", mutating=True)
def level_controls(dev, profile, chk):
    """Master volume, user volume, and per-input preamp each scale level by the set dB."""
    rig = _get_rig(dev, profile)
    try:
        _flatten_chain(dev, rig["ch_l"])
        base = _tone_level(dev, rig)
        for cmd, label in (("ROUTE.MASTER_VOLUME", "master volume"),
                           ("ROUTE.USER_VOLUME", "user volume")):
            dev.pset_f32(cmd, -6.0); dev.wait_ready()
            chk.approx(_tone_level(dev, rig) - base, -6.0, LEVEL_TOL_DB, f"{label} -6 dB")
            dev.pset_f32(cmd, 0.0); dev.wait_ready()
        dev.pset_f32("ROUTE.PREAMP", -6.0, 0); dev.wait_ready()  # input 0 feeds the captured leg
        chk.approx(_tone_level(dev, rig) - base, -6.0, LEVEL_TOL_DB, "preamp ch0 -6 dB")
        dev.pset_f32("ROUTE.PREAMP", 0.0, 0); dev.wait_ready()
        chk.note(f"level_controls base={base:.2f}dBFS")
    finally:
        dev.pset_f32("ROUTE.MASTER_VOLUME", 0.0)
        dev.pset_f32("ROUTE.USER_VOLUME", 0.0)
        dev.pset_f32("ROUTE.PREAMP", 0.0, 0)
        dev.wait_ready()


@test("audio", mutating=True)
def matrix_routing(dev, profile, chk):
    """Matrix crosspoint enable: a routed input reaches the output; unrouted is silent."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    try:
        _flatten_chain(dev, rig["ch_l"])
        base = _tone_level(dev, rig)
        chk.ok(base > -20.0, f"routed crosspoint passes ({base:.1f} dBFS)")
        _route(dev, 0, out_l, 0); dev.wait_ready()
        off = _tone_level(dev, rig)
        chk.ok(off < MUTE_FLOOR_DBFS, f"unrouted crosspoint is silent ({off:.1f} dBFS)")
        _route(dev, 0, out_l, 1, 0.0); dev.wait_ready()
        chk.approx(_tone_level(dev, rig), base, LEVEL_TOL_DB, "re-route restores level")
        chk.note(f"routing: on={base:.1f} off={off:.1f} dBFS")
    finally:
        _route(dev, 0, out_l, 1, 0.0); dev.wait_ready()


@test("audio", mutating=True)
def matrix_phase_invert(dev, profile, chk):
    """Matrix phase-invert flips output polarity (the fitted path-gain sign flips)."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    try:
        _flatten_chain(dev, rig["ch_l"])
        _route(dev, 0, out_l, 1, 0.0, 0); dev.wait_ready()
        _r, scale_n = _capture(dev, lambda: audio.bit_exact_residual(rig["out"], rig["in"], rig["chan"], rig["fs"]))
        _route(dev, 0, out_l, 1, 0.0, 1); dev.wait_ready()
        _r, scale_i = _capture(dev, lambda: audio.bit_exact_residual(rig["out"], rig["in"], rig["chan"], rig["fs"]))
        chk.ok(scale_n * scale_i < 0,
               f"phase-invert flips polarity (scale {scale_n:+.3f} -> {scale_i:+.3f})")
        chk.note(f"phase_invert: scale normal={scale_n:+.3f} inverted={scale_i:+.3f}")
    finally:
        _route(dev, 0, out_l, 1, 0.0, 0); dev.wait_ready()


@test("audio", mutating=True)
def output_delay(dev, profile, chk):
    """Per-output delay shifts that output by the set sample count (vs an undelayed leg)."""
    rig = _get_rig(dev, profile)
    out_l, out_r, ch_l, ch_r = _slot_indices(profile, rig["slot"])
    delay_ms = 5.0
    expect = round(delay_ms * rig["fs"] / 1000.0)   # 240 samples @ 48 kHz
    try:
        _flatten_chain(dev, ch_l); _flatten_chain(dev, ch_r)
        for out in range(profile.num_output_channels):   # USB L -> both legs only
            _route(dev, 0, out, 0)
            _route(dev, 1, out, 0)
        _route(dev, 0, out_l, 1, 0.0)
        _route(dev, 0, out_r, 1, 0.0)
        dev.pset_f32("ROUTE.OUTPUT_DELAY", 0.0, out_l)
        dev.pset_f32("ROUTE.OUTPUT_DELAY", 0.0, out_r)
        dev.wait_ready()
        lag_base, _ = _capture(
            dev, lambda: audio.measure_interchannel_lag(rig["out"], rig["in"], rig["fs"]))
        dev.pset_f32("ROUTE.OUTPUT_DELAY", delay_ms, out_l); dev.wait_ready()
        lag_delayed, _ = _capture(
            dev, lambda: audio.measure_interchannel_lag(rig["out"], rig["in"], rig["fs"]))
        delta = lag_delayed - lag_base
        chk.approx(delta, expect, 2,
                   f"output delay {delay_ms:g} ms = {expect} samples (measured {delta})")
        chk.note(f"output_delay: lag_base={lag_base} lag_delayed={lag_delayed} delta={delta} expect={expect}")
    finally:
        dev.pset_f32("ROUTE.OUTPUT_DELAY", 0.0, out_l)
        dev.pset_f32("ROUTE.OUTPUT_DELAY", 0.0, out_r)
        dev.wait_ready()


# --- Phase 3: alignment / latency stability ---------------------------------
#
# The DSPi capture taps ONE output slot (slot 0), so this verifies INTRA-slot
# L/R sample alignment and that it survives the pipeline-reset operations the
# firmware's "output slot alignment is inviolable" guarantee covers. Full
# INTER-slot alignment (the S/PDIF and I2S slots relative to each other) needs
# multichannel / second-receiver capture and is out of scope for this rig.

ALIGN_TOL_SAMPLES = 1
INPUT_SPDIF = 1


def _check_alignment(chk, label, lag, strength):
    """Assert L/R presence and alignment. _capture() has already guaranteed the
    capture was clean, so a bad lag here is a real alignment fault."""
    chk.ok(strength > 0.5, f"{label}: L/R present & correlated (corr {strength:.2f})")
    chk.ok(abs(lag) <= ALIGN_TOL_SAMPLES,
           f"{label}: L/R aligned, lag {lag} samples (<= {ALIGN_TOL_SAMPLES})")
    chk.note(f"{label}: lag={lag} corr={strength:.2f}")


def _lr_lag(dev, profile, rig):
    """(lag, strength) for the slot's L vs R, with the rig's standard
    1:1 routing restored and the chain flat. Identical signal feeds both legs,
    so lag ~ 0 and strength ~ 1 when L and R are sample-aligned."""
    _config_slot(dev, profile, rig["slot"])
    _flatten_chain(dev, rig["ch_l"])
    _flatten_chain(dev, rig["ch_r"])
    dev.wait_ready()
    return _capture(
        dev, lambda: audio.measure_interchannel_lag(rig["out"], rig["in"], rig["fs"]))


@test("audio", mutating=True)
def slot_lr_alignment(dev, profile, chk):
    """The captured S/PDIF slot's L and R channels are sample-aligned."""
    rig = _get_rig(dev, profile)
    _check_alignment(chk, "slot_lr_alignment", *_lr_lag(dev, profile, rig))


@test("audio", mutating=True)
def alignment_after_input_switch(dev, profile, chk):
    """Input-source switch (USB -> S/PDIF -> USB) preserves L/R sample alignment."""
    rig = _get_rig(dev, profile)
    try:
        # Both legs must be confirmed applied.  Without the barrier the restore
        # is compared against a stale active_input_source, silently swallowed,
        # and the test measures with the input still on S/PDIF.
        if not _set_input_source(dev, INPUT_SPDIF):
            raise Skip("S/PDIF input not selectable (disabled, or switch never applied)")
        if not _set_input_source(dev, INPUT_USB):
            raise Skip("could not switch the input source back to USB")
        _check_alignment(chk, "after_input_switch", *_lr_lag(dev, profile, rig))
    finally:
        _set_input_source(dev, INPUT_USB)


@test("audio", mutating=True)
def alignment_after_output_type_switch(dev, profile, chk):
    """Output-type switch (S/PDIF -> I2S -> S/PDIF) on the slot preserves L/R alignment."""
    rig = _get_rig(dev, profile)
    slot = rig["slot"]
    try:
        # Each leg is confirmed applied before the next is requested, so this
        # really is a S/PDIF -> I2S -> S/PDIF round trip.  Previously the
        # restore no-op'd against a stale output_types[] and the measurement
        # ran with the slot still in I2S.
        if not _set_output_type(dev, slot, TYPE_I2S):
            raise Skip("output-type switch to I2S unavailable (check BCK pin / status)")
        if not _set_output_type(dev, slot, TYPE_SPDIF):
            raise Skip("could not restore the slot to S/PDIF")
        _check_alignment(chk, "after_type_switch", *_lr_lag(dev, profile, rig))
    finally:
        _set_output_type(dev, slot, TYPE_SPDIF)


# --- Phase 3b: per-output-type audio integrity ------------------------------
#
# The loopback taps slot 0's finalized DSP output BEFORE the S/PDIF or I2S
# encoder, so the captured samples are identical for either output type. That
# makes signal PRESENCE a real liveness probe for the active output path: if the
# I2S DMA is not draining slot 0's ring, the ring fills, admission rejects every
# block (the tap is gated on it), and the tone vanishes. These tests measure
# real audio with slot 0 as I2S, and stress repeated type switches (which
# exercise the shared-DMA-channel teardown/re-setup path).


@test("audio", mutating=True)
def output_type_i2s_audio(dev, profile, chk):
    """Slot 0 as I2S output: real audio still reaches the capture at unity with
    low THD, near bit-exact, and L/R sample-aligned. Because the tap is
    pre-encoder, a dead I2S output path would stall the slot-0 producer and the
    tone would disappear; a clean tone confirms the I2S consumer is draining."""
    rig = _get_rig(dev, profile)
    slot = rig["slot"]
    try:
        # _set_output_type waits for the switch to be APPLIED and then settles
        # PIPELINE_SETTLE_S for the I2S clock and the loopback servo to
        # re-prime; _config_slot's own type request is then a no-op, so this is
        # a single switch rather than the probe-then-switch it used to be.
        if not _set_output_type(dev, slot, TYPE_I2S):
            raise Skip("output-type switch to I2S unavailable (check BCK pin / status)")
        _config_slot(dev, profile, slot, flatten_all=True, otype=TYPE_I2S)
        amp = 0.4
        level, thd, strength = _capture(dev, lambda: audio.measure_tone(rig["out"], rig["in"], rig["chan"],
                                                  rig["fs"], 1000.0, amp=amp))
        chk.ok(strength > CORR_MIN, f"I2S: tone reaches capture (corr {strength:.2f})")
        exp_level = 20.0 * np.log10(amp / np.sqrt(2.0))
        chk.approx(level, exp_level, 1.0, f"I2S: tone level ~{exp_level:.1f} dBFS")
        chk.ok(thd < 0.1, f"I2S: THD {thd:.4f}% < 0.1%")
        lag, _st = _capture(
            dev, lambda: audio.measure_interchannel_lag(rig["out"], rig["in"], rig["fs"]))
        chk.ok(abs(lag) <= ALIGN_TOL_SAMPLES,
               f"I2S: L/R aligned (lag {lag} samples <= {ALIGN_TOL_SAMPLES})")
        # Bit-exactness + unity gain of the (pre-encoder, type-agnostic) capture,
        # single-shot to the same standard as loopback_integrity.
        resid, scale = _capture(
            dev, lambda: audio.bit_exact_residual(rig["out"], rig["in"], rig["chan"], rig["fs"]))
        chk.ok(resid < RESIDUAL_MAX_DBFS, f"I2S: flat-path residual {resid:.1f} dBFS < {RESIDUAL_MAX_DBFS}")
        gain_db = 20.0 * np.log10(abs(scale) + 1e-20)
        chk.approx(gain_db, 0.0, GAIN_TOL_DB, f"I2S: path gain ~0 dB (|scale| {abs(scale):.4f})")
        chk.note(f"i2s_audio: level={level:.2f}dBFS thd={thd:.4f}% resid={resid:.1f}dBFS "
                 f"|scale|={abs(scale):.4f} lag={lag}")
    finally:
        _config_slot(dev, profile, slot, flatten_all=True, otype=TYPE_SPDIF)
        dev.wait_ready()


@test("audio", mutating=True)
def output_type_switch_stress(dev, profile, chk):
    """Repeated SPDIF<->I2S switching on slot 0 keeps the output alive, at unity,
    and L/R sample-aligned after EVERY switch. Exercises the shared-DMA-channel
    teardown/re-setup path; a double-claim panic, a stalled pipeline or lost
    alignment surfaces as lost signal, a bad lag, or a disconnect."""
    rig = _get_rig(dev, profile)
    slot = rig["slot"]
    cycles = 4
    try:
        # No separate availability probe: the first I2S leg below raises Skip
        # (via _config_slot) if the slot cannot take it, and the finally still
        # restores S/PDIF.  Probing first would cost two extra pipeline resets.
        for i in range(cycles):
            for otype, name in ((TYPE_SPDIF, "SPDIF"), (TYPE_I2S, "I2S")):
                _config_slot(dev, profile, slot, otype=otype)
                _flatten_chain(dev, rig["ch_l"])
                _flatten_chain(dev, rig["ch_r"])
                dev.wait_ready()
                lag, strength = _capture(
                    dev, lambda: audio.measure_interchannel_lag(rig["out"], rig["in"], rig["fs"]))
                level = _tone_level(dev, rig)
                chk.ok(level > -20.0, f"cycle {i} -> {name}: output at level ({level:.1f} dBFS)")
                _check_alignment(chk, f"cycle {i} -> {name}", lag, strength)
        chk.note(f"switch_stress: {cycles}x SPDIF<->I2S, signal+level+alignment intact after every switch")
    finally:
        _config_slot(dev, profile, slot, flatten_all=True, otype=TYPE_SPDIF)
        dev.wait_ready()


# --- Phase 4: full chain / dynamics -----------------------------------------

# Input-channel EQ needs no flattening here: _baseline() disables the whole
# per-input EQ pass with the global bypass flag, which is both cheaper and
# non-destructive (the preset's own bands survive the run).  loopback_baseline_
# clean asserts the flag is still set.


def _note_input_count(dev, chk):
    """Record the live active input count alongside a chain measurement.

    Loudness, leveller and crossfeed are input-count agnostic (audio_pipeline.c
    PASS 2.5 / 4.5 / 5-7), but the count selects which path ran.
    """
    nin = read_field(dev, "INPUT.STATUS", "active_input_channels")
    chk.note(f"active input channels: {nin}")
    return nin


@test("audio", mutating=True)
def multiband_eq(dev, profile, chk):
    """Several simultaneous PEQ bands compose to the sum (in dB) of their responses."""
    rig = _get_rig(dev, profile)
    cfgs = [(0, "lowshelf", 150.0, 0.707, 6.0),
            (1, "peaking", 1000.0, 2.0, -6.0),
            (2, "highshelf", 6000.0, 0.707, 4.0)]
    try:
        for b in range(profile.band_ceiling):
            _set_band(dev, rig["ch_l"], b, FLAT, 1000.0, 0.707, 0.0)
        _set_band(dev, rig["ch_l"], XO_BAND, FLAT, 1000.0, 0.707, 0.0)
        for (b, t, fc, q, g) in cfgs:
            _set_band(dev, rig["ch_l"], b, TYPE[t], fc, q, g)
        dev.wait_ready()
        freqs = _test_freqs(rig["fs"])
        mag, _p, _s = _capture(dev, lambda: audio.measure_transfer(rig["out"], rig["in"], rig["chan"], rig["fs"], freqs, amp=0.25))
        exp = np.zeros_like(freqs, dtype=float)
        for (b, t, fc, q, g) in cfgs:
            em, _ = _expected(t, fc, q, g, rig["fs"], freqs)
            exp = exp + em
        err = float(np.max(np.abs(mag - exp)))
        chk.ok(err < 0.7, f"3-band EQ FR matches sum-of-bands: max err {err:.3f} dB")
        chk.note(f"multiband_eq: max_err={err:.3f}dB")
    finally:
        for b in range(profile.band_ceiling):
            _set_band(dev, rig["ch_l"], b, FLAT, 1000.0, 0.707, 0.0)
        dev.wait_ready()


@test("audio", mutating=True)
def loudness_shape(dev, profile, chk):
    """Loudness compensation at low volume boosts bass and treble vs the mid band."""
    rig = _get_rig(dev, profile)
    _note_input_count(dev, chk)
    try:
        _flatten_chain(dev, rig["ch_l"])
        # Loudness is applied per output through loudness_output_mask; a preset
        # that cleared the target's bit would make the enable a silent no-op.
        dev.pset("DYN.LOUDNESS_MASK", struct.pack("<H", 0xFFFF))
        dev.pset_f32("ROUTE.USER_VOLUME", -40.0)
        dev.pset_u8("DYN.LOUDNESS_ENABLE", 0); dev.wait_ready()
        freqs = _test_freqs(rig["fs"])
        off, _p, _s = _capture(dev, lambda: audio.measure_transfer(rig["out"], rig["in"], rig["chan"], rig["fs"], freqs, amp=0.4))
        dev.pset_u8("DYN.LOUDNESS_ENABLE", 1); dev.wait_ready()
        on, _p, _s = _capture(dev, lambda: audio.measure_transfer(rig["out"], rig["in"], rig["chan"], rig["fs"], freqs, amp=0.4))
        diff = on - off
        mid = diff[int(np.argmin(np.abs(freqs - 1000.0)))]
        lf = diff[int(np.argmin(np.abs(freqs - 60.0)))] - mid
        hf = diff[int(np.argmin(np.abs(freqs - 12000.0)))] - mid
        chk.ok(lf > 2.0, f"loudness boosts bass at low volume (+{lf:.1f} dB @60Hz vs mid)")
        chk.ok(hf > 1.0, f"loudness boosts treble (+{hf:.1f} dB @12kHz vs mid)")
        chk.note(f"loudness_shape: LF +{lf:.1f} HF +{hf:.1f} dB vs mid @ -40 dB vol")
    finally:
        dev.pset_u8("DYN.LOUDNESS_ENABLE", 0); dev.pset_f32("ROUTE.USER_VOLUME", 0.0); dev.wait_ready()


@test("audio", mutating=True)
def crossfeed_bleed(dev, profile, chk):
    """Crossfeed mixes a (filtered, attenuated) copy of one channel into the opposite."""
    rig = _get_rig(dev, profile)
    _note_input_count(dev, chk)
    try:
        _config_slot(dev, profile, rig["slot"])
        _flatten_chain(dev, rig["ch_l"]); _flatten_chain(dev, rig["ch_r"])
        # Crossfeed runs per output PAIR, selected by output_pair_mask; without
        # the target slot's bit the enable below would do nothing.
        dev.pset_u8("FX.CROSSFEED_OUTPUTS", 1 << rig["slot"])
        dev.pset_u8("FX.CROSSFEED_ENABLE", 0); dev.wait_ready()
        l_off, r_off, _ = _capture(dev, lambda: audio.measure_tone_2ch(rig["out"], rig["in"], rig["fs"], 200.0, amp=0.4, left_only=True))
        dev.pset_u8("FX.CROSSFEED_ENABLE", 1); dev.wait_ready()
        l_on, r_on, _ = _capture(dev, lambda: audio.measure_tone_2ch(rig["out"], rig["in"], rig["fs"], 200.0, amp=0.4, left_only=True))
        chk.ok(r_off < -50.0, f"crossfeed off: opposite channel silent ({r_off:.1f} dBFS)")
        chk.ok(r_on > r_off + 15.0, f"crossfeed on: bleed into opposite channel ({r_off:.1f} -> {r_on:.1f} dBFS)")
        chk.ok(r_on < l_on - 1.0, f"bleed attenuated vs direct (R {r_on:.1f} < L {l_on:.1f} dBFS)")
        chk.note(f"crossfeed: off R={r_off:.1f} on R={r_on:.1f} direct L={l_on:.1f} dBFS")
    finally:
        dev.pset_u8("FX.CROSSFEED_ENABLE", 0); dev.wait_ready()


@test("audio", mutating=True)
def leveller_boost(dev, profile, chk):
    """The leveller lifts a sustained quiet signal, bounded by the max-gain ceiling."""
    rig = _get_rig(dev, profile)
    _note_input_count(dev, chk)
    try:
        _flatten_chain(dev, rig["ch_l"])
        # Detector and apply masks select which INPUT channels the one linked
        # gain is derived from and applied to; a preset that cleared the stereo
        # pair's bits would leave the leveller enabled but inert here.
        dev.pset("DYN.LEVELLER_MASKS", bytes([0xFF, 0xFF]))
        dev.pset_u8("DYN.LEVELLER_ENABLE", 0); dev.wait_ready()
        off, _r, _t = _capture(dev, lambda: audio.measure_tone_2ch(rig["out"], rig["in"], rig["fs"], 1000.0, dur_s=1.2, amp=0.05))
        dev.pset_f32("DYN.LEVELLER_AMOUNT", 100.0)
        dev.pset_f32("DYN.LEVELLER_MAX_GAIN", 12.0)
        dev.pset_u8("DYN.LEVELLER_SPEED", 2)
        dev.pset_u8("DYN.LEVELLER_ENABLE", 1); dev.wait_ready()
        on, _r, _t = _capture(dev, lambda: audio.measure_tone_2ch(rig["out"], rig["in"], rig["fs"], 1000.0, dur_s=1.2, amp=0.05))
        boost = on - off
        chk.ok(boost > 3.0, f"leveller lifts quiet signal (+{boost:.1f} dB)")
        chk.ok(boost <= 13.0, f"boost within max-gain ceiling (+{boost:.1f} dB <= ~12)")
        chk.note(f"leveller: quiet off={off:.1f} on={on:.1f} boost=+{boost:.1f} dB")
    finally:
        dev.pset_u8("DYN.LEVELLER_ENABLE", 0)
        dev.pset_f32("DYN.LEVELLER_AMOUNT", 0.0)
        dev.wait_ready()


@test("audio", mutating=True)
def output_clip_limit(dev, profile, chk):
    """Driving the output past 0 dBFS clamps at full scale (no wrap) and raises THD."""
    rig = _get_rig(dev, profile)
    try:
        _flatten_chain(dev, rig["ch_l"])
        lvl0, thd0, _ = _capture(dev, lambda: audio.measure_tone(rig["out"], rig["in"], rig["chan"], rig["fs"], 1000.0, amp=0.5))
        _set_band(dev, rig["ch_l"], 0, TYPE["peaking"], 1000.0, 1.0, 12.0)  # +12 dB pushes past full scale
        dev.wait_ready()
        lvl1, thd1, _ = _capture(dev, lambda: audio.measure_tone(rig["out"], rig["in"], rig["chan"], rig["fs"], 1000.0, amp=0.5))
        chk.ok(lvl1 > lvl0 + 3.0, f"+12 dB boost takes effect ({lvl0:.1f} -> {lvl1:.1f} dBFS)")
        chk.ok(lvl1 < 0.5, f"output clamped at full scale, not wrapped ({lvl1:.2f} dBFS)")
        chk.ok(thd1 > thd0 + 1.0, f"clipping raises THD ({thd0:.3f}% -> {thd1:.3f}%)")
        chk.note(f"clip: clean {lvl0:.1f}dBFS/{thd0:.3f}% clipped {lvl1:.1f}dBFS/{thd1:.3f}%")
    finally:
        _set_band(dev, rig["ch_l"], 0, FLAT, 1000.0, 0.707, 0.0); dev.wait_ready()


# --- Phase 5: feature coverage ----------------------------------------------

LT_TYPE = 11                  # FILTER_LINKWITZ_TRANSFORM
UPMIX_CENTER_OFF = 2          # upmix.h
UPMIX_CENTER_ADAPTIVE = 1
UPMIX_SURROUND_OFF = 0
UPMIX_SURROUND_PASSIVE = 1
UPMIX_GEN_A, UPMIX_GEN_B, UPMIX_GEN_C, UPMIX_GEN_SA, UPMIX_GEN_BA = 0, 1, 2, 3, 5
UPMIX_BACK_OFFSET_MS = 2.0    # default back_offset_ms: the backs land this long after the sides
UPMIX_NUM_GEN, UPMIX_NUM_PROFILES = 7, 2
PSYBASS_CUTOFF, PSYBASS_HARMONICS, PSYBASS_DRIVE = 120.0, 12.0, 18.0
SUBHARM_TONE = 60.0           # inside the 48-72 Hz band: sub lands at 30 Hz
SUBHARM_MIN_RISE_DB = 20.0    # sub bin must rise at least this much when enabled
SUBHARM_TOP_TONE = 128.0      # inside the 112-160 Hz third band: sub lands at 64 Hz
SUBHARM_LEVEL_OFF_DB = -30.0  # SUBHARM_LEVEL_MIN: a band at the floor is skipped
SUBHARM_SOLO_DROP_DB = 60.0   # dry tone must fall at least this far under solo
SUBHARM_SOLO_TONE_S = 1.2
SUBHARM_HOT_AMP = 0.8         # drives the uncapped sub well above the test ceilings
SUBHARM_CEILING_DBFS = -20.0
# The limiter drives the sub's PEAK to the ceiling; the 30 Hz bin sits a shade
# under that, and the tolerance also covers FFT scalloping (offline kernel model).
SUBHARM_CEILING_BIN_DBFS = -20.8
SUBHARM_CEILING_TOL_DB = 2.5
SUBHARM_SELECT_TONE_S = 1.5   # >= 1 s so the 30-95% window clears hold + release
SUBHARM_SELECT_HOLD_MS = 100.0
SUBHARM_SELECT_DROP_DB = 10.0     # percussive gates a sustained tone at least this far
SUBHARM_SELECT_KEEP_TOL_DB = 1.5  # sustained must match "all" this closely
# FX.SUBHARM_METER scale: peak of the synthesized sub, 32767 = full scale.  With no
# ceiling the divider leaves the sub 6.3 dB under the drive peak at 60 Hz.
SUBHARM_METER_DRIVE_DB = -6.3
SUBHARM_METER_TOL_DB = 3.0
SUBHARM_METER_SETTLE_S = 1.5  # covers the 300 ms meter tau and the 200 ms ceiling release
SUBHARM_METER_DRIVE_HI_DB = -6.0
SUBHARM_METER_DRIVE_LO_DB = -18.0

# siggen.h wire constants: a held tone lets a live meter be read while it plays.
SIGGEN_CFG_VERSION = 1
SIGGEN_SINE = 0


def _set_lt_band(dev, ch, band, f0, q0, fp, qp):
    """Linkwitz Transform band: f0/Q0/fp ride in the freq/Q/gain fields of FILTER.BAND
    and the target Qp in qp_x512 (Q * 512)."""
    return _set_band(dev, ch, band, LT_TYPE, f0, q0, fp, qp_x512=round(qp * 512))


@test("audio", mutating=True)
def peq_linkwitz_transform(dev, profile, chk):
    """Linkwitz Transform: measured FR matches the firmware's own LT design.

    The only PEQ type with no coverage, and the one carrying an out-of-band
    sidecar (Qp), so a wire-format regression here is otherwise silent.
    """
    rig = _get_rig(dev, profile)
    f0, q0, fp, qp = 80.0, 0.707, 50.0, 0.707
    try:
        from tools.filter_tester.user_linkwitz import _lt_biquad
        _set_lt_band(dev, rig["ch_l"], 0, f0, q0, fp, qp)
        dev.wait_ready()
        freqs = _test_freqs(rig["fs"])
        # DC boost is (f0/fp)^2, so back the drive off to keep the peak in range.
        mag, _p, strength = _capture(dev, lambda: audio.measure_transfer(
            rig["out"], rig["in"], rig["chan"], rig["fs"], freqs,
            amp=_signal_amp(20.0 * np.log10((f0 / fp) ** 2))))
        chk.ok(strength > CORR_MIN, f"signal present (corr {strength:.2f})")
        b, a = _lt_biquad(f0, q0, fp, qp, float(rig["fs"]))
        z = np.exp(-1j * 2.0 * np.pi * np.asarray(freqs) / rig["fs"])
        H = (b[0] + b[1] * z + b[2] * z * z) / (a[0] + a[1] * z + a[2] * z * z)
        exp = 20.0 * np.log10(np.abs(H) + 1e-30)
        err = float(np.max(np.abs(mag - exp)))
        chk.ok(err < MAG_TOL_DB,
               f"LT f0={f0:g} Q0={q0:g} fp={fp:g} Qp={qp:g}: max |mag err| "
               f"{err:.3f} dB < {MAG_TOL_DB}")
        chk.note(f"linkwitz: max_err={err:.3f}dB DC boost expected "
                 f"{20.0 * np.log10((f0 / fp) ** 2):.1f}dB")
    finally:
        _set_band(dev, rig["ch_l"], 0, FLAT, 1000.0, 0.707, 0.0); dev.wait_ready()


@test("audio", mutating=True)
def xo_all_band_slots(dev, profile, chk):
    """Every crossover band slot (20..23) applies its filter, not just band 20."""
    rig = _get_rig(dev, profile)
    fc, ftype = 1000.0, _xo_enum("bw", 2, False)
    freqs = _test_freqs(rig["fs"])
    exp = 20.0 * np.log10(np.abs(_xo_reference("bw", 2, False, fc, rig["fs"], freqs)) + 1e-30)
    band_sel = exp > XO_MAG_FLOOR_DB
    try:
        for b in range(XO_BAND, XO_BAND + XO_BANDS):
            for other in range(XO_BAND, XO_BAND + XO_BANDS):
                _set_band(dev, rig["ch_l"], other, FLAT, 1000.0, 0.707, 0.0)
            _set_band(dev, rig["ch_l"], b, ftype, fc, 0.707, 0.0)
            dev.wait_ready()
            mag, _p, _s = _capture(dev, lambda: audio.measure_transfer(
                rig["out"], rig["in"], rig["chan"], rig["fs"], freqs, amp=0.4))
            err = float(np.max(np.abs(mag[band_sel] - exp[band_sel])))
            chk.ok(err < XO_MAG_TOL_DB, f"band {b}: BW2 LP applied (max err {err:.3f} dB)")
    finally:
        for b in range(XO_BAND, XO_BAND + XO_BANDS):
            _set_band(dev, rig["ch_l"], b, FLAT, 1000.0, 0.707, 0.0)
        dev.wait_ready()


@test("audio", mutating=True)
def xo_two_band_cascade(dev, profile, chk):
    """Two crossover bands on one channel cascade into a band-pass."""
    rig = _get_rig(dev, profile)
    f_hp, f_lp = 300.0, 4000.0
    try:
        _set_band(dev, rig["ch_l"], XO_BAND, _xo_enum("bw", 2, True), f_hp, 0.707, 0.0)
        _set_band(dev, rig["ch_l"], XO_BAND + 1, _xo_enum("bw", 2, False), f_lp, 0.707, 0.0)
        dev.wait_ready()
        freqs = _test_freqs(rig["fs"])
        mag, _p, _s = _capture(dev, lambda: audio.measure_transfer(
            rig["out"], rig["in"], rig["chan"], rig["fs"], freqs, amp=0.4))
        H = (_xo_reference("bw", 2, True, f_hp, rig["fs"], freqs)
             * _xo_reference("bw", 2, False, f_lp, rig["fs"], freqs))
        exp = 20.0 * np.log10(np.abs(H) + 1e-30)
        sel = exp > XO_MAG_FLOOR_DB
        err = float(np.max(np.abs(mag[sel] - exp[sel])))
        chk.ok(err < XO_MAG_TOL_DB, f"HP{f_hp:g}+LP{f_lp:g} cascade: max err {err:.3f} dB")
        chk.note(f"xo_cascade: max_err={err:.3f}dB")
    finally:
        for b in (XO_BAND, XO_BAND + 1):
            _set_band(dev, rig["ch_l"], b, FLAT, 1000.0, 0.707, 0.0)
        dev.wait_ready()


@test("audio", mutating=True)
def loudness_output_mask(dev, profile, chk):
    """Loudness only lifts outputs selected by loudness_output_mask."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    try:
        _flatten_chain(dev, rig["ch_l"])
        dev.pset_f32("ROUTE.USER_VOLUME", -40.0)
        dev.pset_u8("DYN.LOUDNESS_ENABLE", 1)
        dev.pset("DYN.LOUDNESS_MASK", struct.pack("<H", 0))          # target excluded
        dev.wait_ready()
        freqs = _test_freqs(rig["fs"])
        lf_i = int(np.argmin(np.abs(freqs - 60.0)))
        mid_i = int(np.argmin(np.abs(freqs - 1000.0)))
        off, _p, _s = _capture(dev, lambda: audio.measure_transfer(rig["out"], rig["in"], rig["chan"],
                                             rig["fs"], freqs, amp=0.4))
        dev.pset("DYN.LOUDNESS_MASK", struct.pack("<H", 1 << out_l))  # target included
        dev.wait_ready()
        on, _p, _s = _capture(dev, lambda: audio.measure_transfer(rig["out"], rig["in"], rig["chan"],
                                            rig["fs"], freqs, amp=0.4))
        lift = (on[lf_i] - on[mid_i]) - (off[lf_i] - off[mid_i])
        chk.ok(lift > 2.0, f"masked-in output gains bass lift (+{lift:.1f} dB @60Hz vs mid)")
        chk.note(f"loudness_mask: lift={lift:.1f}dB with bit {out_l} set")
    finally:
        dev.pset_u8("DYN.LOUDNESS_ENABLE", 0)
        dev.pset("DYN.LOUDNESS_MASK", struct.pack("<H", 0xFFFF))
        dev.pset_f32("ROUTE.USER_VOLUME", 0.0); dev.wait_ready()


def _tone_set(dev, bass=0.0, treble=0.0, tilt=0.0, enable=1, mask=0xFFFF, mode=0):
    quad = mode or dev.pget("DYN.TONE_MODE")[0]
    dev.pset_u8("DYN.TONE_ENABLE", enable)
    dev.pset_u8("DYN.TONE_MODE", mode)
    dev.pset("DYN.TONE_MASK", struct.pack("<H", mask))
    for name, v in (("BASS", bass), ("TREBLE", treble), ("TILT", tilt)):
        dev.pset_f32(f"DYN.TONE_{name}", v)
    # The longest glide (24 dB at 0.07 dB/ms) and a mask change's hold. Quad modes glide slower, to flat and back.
    time.sleep(2.4 if quad else 0.8)


# Quad settings and their gain in dB at 60, 150, 630, 2000, 5000 and 10000 Hz, from tone.c's host build.
_TONE_QUAD = (
    (1, {"bass": 6.0}, (-1.707, -4.873, -7.003, -6.925, -6.807, -6.782)),
    (1, {"bass": -4.0, "treble": 8.0}, (-11.816, -9.826, -7.980, -5.326, -1.916, -0.467)),
    (2, {"bass": 3.0}, (-7.810, -10.823, -11.739, -11.946, -11.974, -11.978)),
    (2, {"bass": 9.0, "tilt": 3.0}, (-4.286, -11.209, -13.958, -12.259, -11.292, -11.087)),
    (2, {"bass": -3.0}, (-4.281, -2.026, -0.271, -0.048, -0.008, -0.002)),
    (2, {"tilt": -3.0}, (0.000, -0.412, -2.199, -4.546, -5.494, -5.680)),
)


@test("audio", mutating=True)
def tone_shape(dev, profile, chk):
    """Tilt is a straight line, Bass and Treble are standard shelves, all hang from 0 dB, and flat is flat."""
    rig = _get_rig(dev, profile)
    freqs = np.logspace(np.log10(25.0), np.log10(18000.0), 60)

    def sweep():
        return _capture(dev, lambda: audio.measure_transfer(rig["out"], rig["in"], rig["chan"],
                                                            rig["fs"], freqs, amp=0.4))[0]

    def at(curve, f):
        return float(np.interp(np.log(f), np.log(freqs), curve))

    try:
        _flatten_chain(dev, rig["ch_l"])
        _tone_set(dev, enable=0)
        ref = sweep()
        _tone_set(dev)
        chk.ok(np.max(np.abs(sweep() - ref)) < 0.02, "knobs at 0 change nothing")
        for tilt in (6.0, -6.0, 12.0, -12.0):
            _tone_set(dev, tilt=tilt)
            got = sweep() - ref
            off = got - tilt * (2.0 * np.log10(freqs / 20.0) / 3.0 - 1.0)
            err = float(np.ptp(off)) / 2.0      # the level is the check below
            chk.ok(err < 0.25, f"Tilt {tilt:+g}: {err:.3f} dB from the line")
            chk.ok(-0.6 - abs(tilt) / 15.0 < np.max(got) < 0.05, f"Tilt {tilt:+g}: highest gain {np.max(got):+.3f} dB")
        for knob, want in (("bass", ((105.0, -3.0), (200.0, -5.5), (15000.0, -6.0))),
                           ("treble", ((30.0, -6.0), (2000.0, -5.4), (3500.0, -3.0)))):
            _tone_set(dev, **{knob: 6.0})
            got = sweep() - ref
            for f, db in want:
                chk.approx(at(got, f), db, 0.35, f"{knob} +6 at {f:g} Hz")
            chk.ok(np.max(got) < 0.05, f"{knob} +6: highest gain {np.max(got):+.3f} dB")
        for mode, knobs, want in _TONE_QUAD:
            _tone_set(dev, mode=mode, **knobs)
            got = sweep() - ref
            err = max(abs(at(got, f) - w) for f, w in zip((60.0, 150.0, 630.0, 2000.0, 5000.0, 10000.0), want))
            chk.ok(err < 0.2, f"mode {mode} {knobs}: {err:.3f} dB from the design")
            chk.note(f"mode {mode} {knobs} {err:.3f} dB")
            chk.ok(np.max(got) < 0.08, f"mode {mode} {knobs}: highest gain {np.max(got):+.3f} dB")
        _tone_set(dev, tilt=6.0, mask=0xFFFF & ~(1 << _slot_indices(profile, rig["slot"])[0]))
        chk.ok(np.max(np.abs(sweep() - ref)) < 0.02, "an output outside the mask is untouched")
    finally:
        _tone_set(dev)
        dev.wait_ready()


@test("audio", mutating=True)
def tone_glide_click_free(dev, profile, chk):
    """Changing any tone setting under a 60 Hz tone leaves nothing above 480 Hz."""
    rig = _get_rig(dev, profile)
    fs, dur = rig["fs"], 2.6
    t = np.arange(int(dur * fs)) / fs
    exc = (10 ** (-12.0 / 20.0) * np.sin(2 * np.pi * 60.0 * t)).astype(np.float32)
    edge = int(0.02 * fs)
    ramp = np.sin(np.linspace(0, np.pi / 2, edge)) ** 2
    exc[:edge] *= ramp
    exc[-edge:] *= ramp[::-1]

    def f32(name, v):
        return lambda: dev.pset_f32(f"DYN.TONE_{name}", v)

    def mask(v):
        return lambda: dev.pset("DYN.TONE_MASK", struct.pack("<H", v))

    def en(v):
        return lambda: dev.pset_u8("DYN.TONE_ENABLE", v)

    def mode(v):
        return lambda: dev.pset_u8("DYN.TONE_MODE", v)

    cases = (("nothing", {}, ()),
             ("tilt", {}, (f32("TILT", 12.0), f32("TILT", -12.0), f32("TILT", 3.0))),
             ("bass and treble", {}, (f32("BASS", 12.0), f32("TREBLE", 12.0), f32("BASS", -12.0))),
             ("enable", {"tilt": 9.0}, (en(0), en(1), en(0))),
             ("mask", {"tilt": 9.0}, (mask(0), mask(0xFFFF), mask(0))),
             ("mode", {"bass": 4.0, "tilt": 2.0}, (mode(1), mode(2), mode(0))),
             ("Quad 33 knobs", {"mode": 1}, (f32("BASS", 9.0), f32("TREBLE", 9.0), f32("BASS", -9.0))),
             ("Quad 34 knobs", {"mode": 2}, (f32("BASS", 3.0), f32("TILT", -3.0), f32("BASS", -6.0))))

    def mute(v):
        return lambda: dev.pset_u8("ROUTE.USER_MUTE", v)

    def residual(actions, muted=False):
        def run():
            timers = [threading.Timer(0.9 + 0.45 * i, a) for i, a in enumerate(actions)]
            for x in timers:
                x.start()
            cap = audio.play_record(exc, fs, rig["out"], rig["in"])
            for x in timers:
                x.join()
            return cap[:, rig["chan"]]
        if muted:       # _capture() would take the muted stretches for a host fault
            before = _glitches(dev)
            y = run()
            chk.eq(_glitches(dev), before, "no dropout during the muted capture")
        else:
            y = _capture(dev, run)
        live = np.flatnonzero(np.abs(y) > 0.01)
        if not chk.ok(len(live) > fs, "the tone was captured"):
            return 0.0
        y = y[live[0] + 2 * edge:live[-1] - 2 * edge]
        # High-pass by windowed FIR, so the capture's edges do not leak into the band.
        n = np.arange(-1500, 1501)
        lp = np.sinc(2 * 480.0 / fs * n) * np.blackman(len(n))
        hp = -lp / lp.sum()
        hp[1500] += 1.0
        z = np.convolve(y, hp, "valid")
        return 20.0 * np.log10(np.max(np.abs(z)) + 1e-12)

    try:
        _flatten_chain(dev, rig["ch_l"])
        for name, start, actions in cases:
            _tone_set(dev, **start)
            r = residual(actions)
            chk.ok(r < -70.0, f"{name}: residual {r:.1f} dBFS")
            chk.note(f"{name} {r:.1f} dBFS")
        # A mute has a click of its own, so tone is judged by what it adds.
        _tone_set(dev)
        flat = residual((mute(1), mute(0), mute(1), mute(0)), muted=True)
        for name, start in (("bass +12", {"bass": 12.0}), ("tilt -6", {"tilt": -6.0})):
            _tone_set(dev, **start)
            r = residual((mute(1), mute(0), mute(1), mute(0)), muted=True)
            chk.ok(r < flat + 6.0, f"mute with {name}: residual {r:.1f} dBFS, {flat:.1f} with tone flat")
            chk.note(f"mute {name} {r:.1f} (flat {flat:.1f}) dBFS")
    finally:
        dev.pset_u8("ROUTE.USER_MUTE", 0)
        _tone_set(dev)
        dev.wait_ready()


def _upmix_route(dev, g, mask, trim_q1=0, flags=0, profile=0):
    dev.pset("FX.UPMIX_ROUTE", struct.pack("<HbB", mask, trim_q1, flags), addr=(profile << 8) | g)


def _upmix_reset(dev):
    """Upmixer off with no routes on either profile, so no output stays claimed."""
    _optional(lambda: dev.pset_f32("FX.UPMIX_ENABLE", 0.0))
    for p in range(UPMIX_NUM_PROFILES):
        for g in range(UPMIX_NUM_GEN):
            _optional(lambda g=g, p=p: _upmix_route(dev, g, 0, 0, 0, p))


def _upmix_peak_during(dev, g, fn):
    """Run fn while polling FX.UPMIX_STATUS; returns (fn's result, highest peak of
    generated channel g). Peaks are per packet, so they must be read while audio flows."""
    best, done = [0], threading.Event()

    def poll():
        while not done.is_set():
            st = dev.pget("FX.UPMIX_STATUS", length=32)
            best[0] = max(best[0], struct.unpack_from("<7H", st, 18)[g])
            time.sleep(0.05)

    t = threading.Thread(target=poll, daemon=True)
    t.start()
    try:
        return fn(), best[0]
    finally:
        done.set()
        t.join()


def _upmix_running(dev):
    st = dev.pget("FX.UPMIX_STATUS", length=32)
    if not st[0]:
        raise Skip(f"upmixer parked (reason {st[1]}: 1=disabled 2=no profile for this "
                   f"input count 3=rate>48k 4=source absent)")
    return st


@test("audio", mutating=True)
def upmix_centre_off_passthrough(dev, profile, chk):
    """Centre engine OFF: A'/B' routed over L/R are bit-exact, and the side channels still carry audio."""
    rig = _get_rig(dev, profile)
    if profile.platform_id != 1:
        raise Skip("upmixer is RP2350-only")
    out_l, out_r, _cl, _cr = _slot_indices(profile, rig["slot"])
    try:
        if _optional(lambda: dev.pset_f32("FX.UPMIX_CENTER_MODE", float(UPMIX_CENTER_OFF))) is None:
            raise Skip("upmixer not available on this build")
        dev.pset_f32("FX.UPMIX_SURROUND_MODE", float(UPMIX_SURROUND_PASSIVE))
        _upmix_route(dev, UPMIX_GEN_A, 1 << out_l)
        _upmix_route(dev, UPMIX_GEN_B, 1 << out_r)
        dev.pset_f32("FX.UPMIX_ENABLE", 1.0)
        dev.wait_ready()
        resid, scale = _capture(
            dev, lambda: audio.bit_exact_residual(rig["out"], rig["in"], rig["chan"], rig["fs"]))
        # Status follows audio packets, so read it once audio has flowed.
        st = _upmix_running(dev)
        chk.eq(st[16], 0, "status: profile 0 is the running profile")
        chk.ok(resid < RESIDUAL_MAX_DBFS,
               f"centre OFF: A'/B' bit-exact in place of L/R ({resid:.1f} dBFS < {RESIDUAL_MAX_DBFS})")
        chk.approx(20.0 * np.log10(abs(scale) + 1e-20), 0.0, GAIN_TOL_DB,
                   f"centre OFF: unity gain (|scale| {abs(scale):.4f})")
        # SA replaces A' on the left output; the claim keeps row 0 off it.
        _upmix_route(dev, UPMIX_GEN_A, 0)
        _upmix_route(dev, UPMIX_GEN_SA, 1 << out_l)
        dev.wait_ready()
        # SA = 0.7071*(L-R) under PASSIVE, so a mono-duplicated tone would
        # cancel to silence; drive the left channel only.
        (lvl, _r, _t), sa_pk = _upmix_peak_during(dev, UPMIX_GEN_SA, lambda: _capture(
            dev, lambda: audio.measure_tone_2ch(rig["out"], rig["in"], rig["fs"], 1000.0, amp=0.4,
                                                left_only=True)))
        chk.ok(lvl > -40.0, f"SA routed to the left output carries audio ({lvl:.1f} dBFS)")
        chk.ok(sa_pk > 0, f"status reports an SA peak while audio flows ({sa_pk})")
        chk.note(f"upmix: resid={resid:.1f}dBFS SA={lvl:.1f}dBFS")
    finally:
        _upmix_reset(dev)
        dev.wait_ready()


@test("audio", mutating=True)
def upmix_claim_and_release(dev, profile, chk):
    """A mono tone through the adaptive centre: A' drops 12 dB, C rises 3 dB, and disabling returns the plain matrix bit for bit."""
    rig = _get_rig(dev, profile)
    if profile.platform_id != 1:
        raise Skip("upmixer is RP2350-only")
    out_l, out_r, _cl, _cr = _slot_indices(profile, rig["slot"])
    run = lambda: audio.measure_tone_2ch(rig["out"], rig["in"], rig["fs"], 1000.0, amp=0.25)
    try:
        if _optional(lambda: dev.pset_f32("FX.UPMIX_CENTER_MODE", float(UPMIX_CENTER_ADAPTIVE))) is None:
            raise Skip("upmixer not available on this build")
        base_l, base_r, _t = _capture(dev, run)
        dev.pset_f32("FX.UPMIX_SURROUND_MODE", float(UPMIX_SURROUND_OFF))
        dev.pset_f32("FX.UPMIX_STRENGTH", 100.0)
        dev.pset_f32("FX.UPMIX_CENTER_WIDTH", 25.0)
        _upmix_route(dev, UPMIX_GEN_A, 1 << out_l)
        _upmix_route(dev, UPMIX_GEN_C, 1 << out_r)
        dev.pset_f32("FX.UPMIX_ENABLE", 1.0)
        dev.wait_ready()
        # Fully correlated input: C = 0.7071*(L+R) = +3.01 dB, A' = L - 0.375*(L+R) = -12.04 dB.
        lvl_l, lvl_r, _t = _capture(dev, run)
        _upmix_running(dev)
        chk.approx(lvl_l - base_l, -12.04, 0.5, f"A' on the left output: {lvl_l - base_l:+.2f} dB")
        chk.approx(lvl_r - base_r, 3.01, 0.5, f"C replaces R on the right output: {lvl_r - base_r:+.2f} dB")
        dev.pset_f32("FX.UPMIX_ENABLE", 0.0)
        dev.wait_ready()
        # The fade-out advances with audio packets, so status settles once audio has flowed.
        resid, _scale = _capture(
            dev, lambda: audio.bit_exact_residual(rig["out"], rig["in"], rig["chan"], rig["fs"]))
        chk.ok(resid < RESIDUAL_MAX_DBFS, f"after the fade-out the matrix is bit-exact ({resid:.1f} dBFS)")
        st = dev.pget("FX.UPMIX_STATUS", length=32)
        chk.eq((st[0], st[1], st[16]), (0, 1, 0xFF), "disabled: parked, reason 1, no profile held")
        chk.note(f"upmix claim: A' {lvl_l - base_l:+.2f} dB, C {lvl_r - base_r:+.2f} dB, release {resid:.1f} dBFS")
    finally:
        _upmix_reset(dev)
        dev.wait_ready()


@test("audio", mutating=True)
def upmix_back_pair_timing(dev, profile, chk):
    """Back pair: BA arrives back_offset (2 ms) after SA and carries the same ambience, decorrelated."""
    rig = _get_rig(dev, profile)
    if profile.platform_id != 1:
        raise Skip("upmixer is RP2350-only")
    out_l, out_r, _cl, _cr = _slot_indices(profile, rig["slot"])
    fs = rig["fs"]
    try:
        if _optional(lambda: dev.pset_f32("FX.UPMIX_CENTER_MODE", float(UPMIX_CENTER_OFF))) is None:
            raise Skip("upmixer not available on this build")
        dev.pset_f32("FX.UPMIX_SURROUND_MODE", float(UPMIX_SURROUND_PASSIVE))
        _upmix_route(dev, UPMIX_GEN_BA, 1 << out_l)
        _upmix_route(dev, UPMIX_GEN_SA, 1 << out_r)
        dev.pset_f32("FX.UPMIX_ENABLE", 1.0)
        dev.wait_ready()

        def lag_once():
            # Left only: the passive feed is L - R, so a centred signal would cancel.
            sweep = audio.make_sweep(fs, 0.5, 30.0, fs * 0.45, 0.4)
            pad = np.zeros(int(audio.PAD_S * fs), np.float32)
            sig = np.concatenate([pad, sweep, pad])
            cap = audio.play_record(np.column_stack([sig, np.zeros_like(sig)]), fs, rig["out"], rig["in"])
            a, b = cap[:, 0].astype(np.float64), cap[:, 1].astype(np.float64)
            n = 1 << (2 * len(a)).bit_length()
            c = np.fft.irfft(np.fft.rfft(a, n) * np.conj(np.fft.rfft(b, n)), n)   # c[k]: a delayed by k
            w = int(0.03 * fs)
            corr, lags = np.concatenate([c[-w:], c[:w + 1]]), np.arange(-w, w + 1)
            k = int(np.argmax(np.abs(corr)))
            return int(lags[k]), float(np.abs(corr[k]) / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-20))
        lag, strength = _capture(dev, lag_once)
        _upmix_running(dev)
        got_ms = 1000.0 * lag / fs
        chk.approx(got_ms, UPMIX_BACK_OFFSET_MS, 0.15, f"BA lands {got_ms:.2f} ms after SA")
        chk.ok(0.3 < strength < 0.9, f"BA and SA share the ambience but are decorrelated (peak r {strength:.2f})")
        chk.note(f"upmix back pair: +{got_ms:.2f} ms, r {strength:.2f}")
    finally:
        _upmix_reset(dev)
        dev.wait_ready()


@test("audio", mutating=True)
def psybass_harmonics(dev, profile, chk):
    """Psychoacoustic bass adds harmonics to content below its cutoff."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    tone = 60.0                        # well below PSYBASS_CUTOFF
    try:
        _flatten_chain(dev, rig["ch_l"])
        dev.pset_u8("FX.PSYBASS_ENABLE", 0); dev.wait_ready()
        _lvl0, thd0, _s = _capture(dev, lambda: audio.measure_tone(rig["out"], rig["in"], rig["chan"],
                                             rig["fs"], tone, amp=0.4))
        dev.pset_f32("FX.PSYBASS_CUTOFF", PSYBASS_CUTOFF)
        dev.pset_f32("FX.PSYBASS_HARMONICS", PSYBASS_HARMONICS)
        dev.pset_f32("FX.PSYBASS_DRIVE", PSYBASS_DRIVE)
        dev.pset("FX.PSYBASS_MASK", struct.pack("<H", 1 << out_l))
        dev.pset_u8("FX.PSYBASS_ENABLE", 1); dev.wait_ready()
        _lvl1, thd1, _s = _capture(dev, lambda: audio.measure_tone(rig["out"], rig["in"], rig["chan"],
                                             rig["fs"], tone, amp=0.4))
        chk.ok(thd1 > thd0 + 1.0,
               f"harmonics generated below cutoff (THD {thd0:.3f}% -> {thd1:.3f}%)")
        chk.note(f"psybass: {tone:g}Hz THD {thd0:.3f}% -> {thd1:.3f}% "
                 f"(cutoff {PSYBASS_CUTOFF:g}Hz)")
    finally:
        dev.pset_u8("FX.PSYBASS_ENABLE", 0); dev.wait_ready()


@test("audio", mutating=True)
def subharm_octave(dev, profile, chk):
    """Subharmonic synthesizer adds a tone one octave below a band-1 input."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    sub = SUBHARM_TONE / 2.0
    probes = (sub, SUBHARM_TONE)
    try:
        _flatten_chain(dev, rig["ch_l"])
        dev.pset_u8("FX.SUBHARM_ENABLE", 0); dev.wait_ready()
        off = _capture(dev, lambda: audio.measure_tone_bins(rig["out"], rig["in"], rig["chan"],
                                            rig["fs"], SUBHARM_TONE, probes))
        dev.pset_f32("FX.SUBHARM_LOW", 0.0)
        dev.pset_f32("FX.SUBHARM_HIGH", -30.0)     # floor = band off
        dev.pset_f32("FX.SUBHARM_BOOST", 0.0)
        dev.pset("FX.SUBHARM_MASK", struct.pack("<H", 1 << out_l))
        dev.pset_u8("FX.SUBHARM_ENABLE", 1); dev.wait_ready()
        on = _capture(dev, lambda: audio.measure_tone_bins(rig["out"], rig["in"], rig["chan"],
                                           rig["fs"], SUBHARM_TONE, probes))
        rise = on[sub] - off[sub]
        chk.ok(rise > SUBHARM_MIN_RISE_DB,
               f"sub-octave generated ({sub:g}Hz {off[sub]:.1f} -> {on[sub]:.1f} dBFS)")
        # The divider preserves the band amplitude and the 40 Hz post-lowpass
        # passes 30 Hz nearly flat, so the sub sits within a few dB of the tone.
        chk.ok(abs(on[sub] - on[SUBHARM_TONE]) < 6.0,
               f"sub level tracks the input band ({on[sub]:.1f} vs {on[SUBHARM_TONE]:.1f} dBFS)")
        chk.ok(abs(on[SUBHARM_TONE] - off[SUBHARM_TONE]) < 1.0,
               f"fundamental untouched ({off[SUBHARM_TONE]:.1f} -> {on[SUBHARM_TONE]:.1f} dBFS)")
        chk.note(f"subharm: {SUBHARM_TONE:g}Hz in, {sub:g}Hz sub rose {rise:.1f} dB")
    finally:
        dev.pset_u8("FX.SUBHARM_ENABLE", 0); dev.wait_ready()


# Every subharm scalar a test below may move, saved and restored wholesale so
# each test only has to state what it needs.
_SUBHARM_F32 = ("FX.SUBHARM_LOW", "FX.SUBHARM_HIGH", "FX.SUBHARM_TOP", "FX.SUBHARM_BOOST",
                "FX.SUBHARM_CEILING", "FX.SUBHARM_DEPTH", "FX.SUBHARM_HOLD")
_SUBHARM_U8 = ("FX.SUBHARM_ENABLE", "FX.SUBHARM_SELECT", "FX.SUBHARM_LINK")


def _subharm_save(dev):
    return ([(c, dev.pget_f32(c)) for c in _SUBHARM_F32],
            [(c, dev.pget_u8(c)) for c in _SUBHARM_U8],
            dev.pget_u16("FX.SUBHARM_MASK"))


def _subharm_restore(dev, saved):
    """Undo a _subharm_setup().  Solo is forced off rather than restored: it is
    runtime-only monitoring that must never survive into the next test."""
    f32, u8, mask = saved
    dev.pset_u8("FX.SUBHARM_SOLO", 0)
    for cmd, val in f32:
        dev.pset_f32(cmd, val)
    dev.pset("FX.SUBHARM_MASK", struct.pack("<H", mask))
    for cmd, val in u8:
        dev.pset_u8(cmd, val)
    dev.wait_ready()


def _subharm_setup(dev, out_mask, low=0.0, high=SUBHARM_LEVEL_OFF_DB,
                   top=SUBHARM_LEVEL_OFF_DB, ceiling=0.0, select=0, depth=100.0,
                   hold=SUBHARM_SELECT_HOLD_MS, link=1, solo=0, enable=1):
    """Write every subharm field, so nothing is inherited from the live preset.

    The LF boost is always 0: solo bypasses the boost bell, so a solo on/off
    comparison would not be like-for-like with it running.
    """
    dev.pset_f32("FX.SUBHARM_LOW", low)
    dev.pset_f32("FX.SUBHARM_HIGH", high)
    dev.pset_f32("FX.SUBHARM_TOP", top)
    dev.pset_f32("FX.SUBHARM_BOOST", 0.0)
    dev.pset_f32("FX.SUBHARM_CEILING", ceiling)
    dev.pset_f32("FX.SUBHARM_DEPTH", depth)
    dev.pset_f32("FX.SUBHARM_HOLD", hold)
    dev.pset_u8("FX.SUBHARM_SELECT", select)
    dev.pset_u8("FX.SUBHARM_LINK", link)
    dev.pset_u8("FX.SUBHARM_SOLO", solo)
    dev.pset("FX.SUBHARM_MASK", struct.pack("<H", out_mask))
    dev.pset_u8("FX.SUBHARM_ENABLE", enable)
    dev.wait_ready()


def _subharm_bins(dev, rig, tone, probes, dur_s=0.8, amp=0.4):
    return _capture(dev, lambda: audio.measure_tone_bins(
        rig["out"], rig["in"], rig["chan"], rig["fs"], tone, probes,
        dur_s=dur_s, amp=amp))


@test("audio", mutating=True)
def subharm_top_band(dev, profile, chk):
    """The third band divides 112-160 Hz program; at its floor nothing is made."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    sub = SUBHARM_TOP_TONE / 2.0
    probes = (sub, SUBHARM_TOP_TONE)
    saved = _subharm_save(dev)
    try:
        _flatten_chain(dev, rig["ch_l"])
        # Enabled with all three bands at the floor: the stage runs but skips
        # every divider, which is a stronger "no sub" case than disabling it.
        _subharm_setup(dev, 1 << out_l, low=SUBHARM_LEVEL_OFF_DB)
        off = _subharm_bins(dev, rig, SUBHARM_TOP_TONE, probes)
        _subharm_setup(dev, 1 << out_l, low=SUBHARM_LEVEL_OFF_DB, top=0.0)
        on = _subharm_bins(dev, rig, SUBHARM_TOP_TONE, probes)
        chk.ok(off[sub] < off[SUBHARM_TOP_TONE] - 40.0,
               f"all bands at the floor synthesize nothing "
               f"({sub:g}Hz {off[sub]:.1f} vs tone {off[SUBHARM_TOP_TONE]:.1f} dBFS)")
        rise = on[sub] - off[sub]
        chk.ok(rise > SUBHARM_MIN_RISE_DB,
               f"third band generates the sub ({sub:g}Hz {off[sub]:.1f} -> {on[sub]:.1f} dBFS)")
        chk.ok(abs(on[SUBHARM_TOP_TONE] - off[SUBHARM_TOP_TONE]) < 1.0,
               f"program tone untouched ({off[SUBHARM_TOP_TONE]:.1f} -> "
               f"{on[SUBHARM_TOP_TONE]:.1f} dBFS)")
        chk.note(f"subharm top: {SUBHARM_TOP_TONE:g}Hz in, {sub:g}Hz sub rose {rise:.1f} dB")
    finally:
        _subharm_restore(dev, saved)


@test("audio", mutating=True)
def subharm_solo(dev, profile, chk):
    """Solo leaves the masked output carrying the synthesized sub and nothing else."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    sub = SUBHARM_TONE / 2.0
    probes = (sub, SUBHARM_TONE)
    saved = _subharm_save(dev)

    def bins():
        # Envelope alignment in BOTH captures: with solo on there is nothing at
        # SUBHARM_TONE left to correlate the window against, and using one
        # alignment for the pair keeps any window bias common to the two.
        res, strength = _capture(dev, lambda: audio.measure_tone_bins_2ch(
            rig["out"], rig["in"], rig["fs"], SUBHARM_TONE, probes,
            dur_s=SUBHARM_SOLO_TONE_S, envelope_align=True))
        return res[0], strength

    try:
        _flatten_chain(dev, rig["ch_l"])
        _subharm_setup(dev, 1 << out_l, solo=0)
        off, st_off = bins()
        dev.pset_u8("FX.SUBHARM_SOLO", 1); dev.wait_ready()
        on, st_on = bins()
        if min(st_off, st_on) < CORR_MIN:
            raise Skip(f"envelope alignment never locked "
                       f"(strength {st_off:.2f} / {st_on:.2f})")
        drop = off[SUBHARM_TONE] - on[SUBHARM_TONE]
        chk.ok(drop > SUBHARM_SOLO_DROP_DB,
               f"dry tone removed under solo ({off[SUBHARM_TONE]:.1f} -> "
               f"{on[SUBHARM_TONE]:.1f} dBFS, {drop:.1f} dB down)")
        chk.approx(on[sub], off[sub], 1.0,
                   f"sub level unchanged by solo ({off[sub]:.1f} -> {on[sub]:.1f} dBFS)")
        chk.note(f"subharm solo: dry -{drop:.1f} dB, sub {on[sub]:.1f} dBFS")
    finally:
        dev.pset_u8("FX.SUBHARM_SOLO", 0)
        _subharm_restore(dev, saved)


@test("audio", mutating=True)
def subharm_ceiling(dev, profile, chk):
    """The sub ceiling pins the synthesized sub to its set dBFS."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    sub = SUBHARM_TONE / 2.0
    probes = (sub, SUBHARM_TONE)
    lower = SUBHARM_CEILING_DBFS - 10.0
    saved = _subharm_save(dev)
    try:
        _flatten_chain(dev, rig["ch_l"])
        # Measured WITHOUT solo: the ceiling only touches the sub, and leaving
        # the dry tone in place keeps waveform alignment (and its own bin)
        # available.  A hot drive puts the uncapped sub well above both ceilings.
        _subharm_setup(dev, 1 << out_l, ceiling=SUBHARM_CEILING_DBFS)
        hi = _subharm_bins(dev, rig, SUBHARM_TONE, probes, amp=SUBHARM_HOT_AMP)
        dev.pset_f32("FX.SUBHARM_CEILING", lower); dev.wait_ready()
        lo = _subharm_bins(dev, rig, SUBHARM_TONE, probes, amp=SUBHARM_HOT_AMP)
        chk.approx(hi[sub], SUBHARM_CEILING_BIN_DBFS, SUBHARM_CEILING_TOL_DB,
                   f"ceiling {SUBHARM_CEILING_DBFS:g} dBFS holds the sub at {hi[sub]:.1f} dBFS")
        chk.approx(hi[sub] - lo[sub], 10.0, 1.5,
                   f"ceiling {lower:g} dBFS drops it 10 dB further "
                   f"({hi[sub]:.1f} -> {lo[sub]:.1f} dBFS)")
        chk.ok(abs(hi[SUBHARM_TONE] - lo[SUBHARM_TONE]) < 1.0,
               f"dry tone untouched by the ceiling ({hi[SUBHARM_TONE]:.1f} vs "
               f"{lo[SUBHARM_TONE]:.1f} dBFS)")
        chk.note(f"subharm ceiling: {SUBHARM_CEILING_DBFS:g} -> {hi[sub]:.1f} dBFS, "
                 f"{lower:g} -> {lo[sub]:.1f} dBFS")
    finally:
        _subharm_restore(dev, saved)


@test("audio", mutating=True)
def subharm_selectivity(dev, profile, chk):
    """Percussive gates a sustained tone away; sustained keeps it."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    sub = SUBHARM_TONE / 2.0
    probes = (sub, SUBHARM_TONE)
    saved = _subharm_save(dev)

    def sub_level(mode):
        _subharm_setup(dev, 1 << out_l, select=mode, depth=100.0)
        # A tone this long puts the whole 30-95% measurement window past the
        # hold and the 100 ms gate-close slew, so only the settled gate is read.
        return _subharm_bins(dev, rig, SUBHARM_TONE, probes,
                             dur_s=SUBHARM_SELECT_TONE_S)[sub]

    try:
        _flatten_chain(dev, rig["ch_l"])
        every = sub_level(0)
        percussive = sub_level(1)
        sustained = sub_level(2)
        chk.ok(every - percussive > SUBHARM_SELECT_DROP_DB,
               f"percussive gates a held tone ({every:.1f} -> {percussive:.1f} dBFS)")
        chk.approx(sustained, every, SUBHARM_SELECT_KEEP_TOL_DB,
                   f"sustained keeps a held tone ({every:.1f} -> {sustained:.1f} dBFS)")
        chk.note(f"subharm select: all {every:.1f}, percussive {percussive:.1f}, "
                 f"sustained {sustained:.1f} dBFS")
    finally:
        _subharm_restore(dev, saved)


@test("audio", mutating=True)
def subharm_link_pair(dev, profile, chk):
    """Linked pairs synthesize from the mono sum; unlinked, per output."""
    rig = _get_rig(dev, profile)
    out_l, out_r = _slot_indices(profile, rig["slot"])[:2]
    sub = SUBHARM_TONE / 2.0
    probes = (sub, SUBHARM_TONE)
    pair_mask = (1 << out_l) | (1 << out_r)
    saved = _subharm_save(dev)

    def sub_level(right_scale):
        res, strength = _capture(dev, lambda: audio.measure_tone_bins_2ch(
            rig["out"], rig["in"], rig["fs"], SUBHARM_TONE, probes,
            right_scale=right_scale))
        if strength < CORR_MIN:
            raise Skip(f"capture never locked onto the tone (strength {strength:.2f})")
        return res[0][sub]

    try:
        _flatten_chain(dev, rig["ch_l"])
        _flatten_chain(dev, rig["ch_r"])
        # Both outputs must be masked, or the pass never pairs them.
        _subharm_setup(dev, pair_mask, link=1)
        in_phase = sub_level(1.0)
        anti = sub_level(-1.0)
        dev.pset_u8("FX.SUBHARM_LINK", 0); dev.wait_ready()
        unlinked = sub_level(-1.0)
        chk.ok(in_phase - anti > SUBHARM_MIN_RISE_DB,
               f"linked: anti-phase pair sums to silence, no sub "
               f"({in_phase:.1f} -> {anti:.1f} dBFS)")
        chk.approx(unlinked, in_phase, 1.5,
                   f"unlinked: output 0 keeps its own sub ({unlinked:.1f} vs "
                   f"{in_phase:.1f} dBFS)")
        chk.note(f"subharm link: in-phase {in_phase:.1f}, anti-phase linked {anti:.1f}, "
                 f"anti-phase unlinked {unlinked:.1f} dBFS")
    finally:
        _subharm_restore(dev, saved)


def _siggen_sine(dev, mask, freq, level_db):
    """Hold a continuous sine on `mask` (non-RAW, so it still feeds subharm).

    The loopback capture is synchronous, so a captured tone is long over by the
    time the host can read a live meter; a held generator tone is not.
    """
    dev.pset("MEAS.SIGGEN_CONFIG",
            struct.pack("<BBHHBBfIHHffff", SIGGEN_CFG_VERSION, SIGGEN_SINE, mask,
                        0, 0, 0, level_db, 0, 0, 0, freq, 0.0, 0.0, 0.0))
    dev.pset("MEAS.SIGGEN_START")
    dev.wait_ready()


def _subharm_meter(dev, profile, out):
    """(raw uint16, dBFS) of one output's sub peak; 32767 is full scale."""
    n = profile.num_output_channels
    peaks = struct.unpack(f"<{n}H", dev.pget("FX.SUBHARM_METER", length=2 * n))
    return peaks[out], 20.0 * np.log10(max(peaks[out], 1) / 32767.0)


@test("audio", mutating=True)
def subharm_meter(dev, profile, chk):
    """The sub meter reads the synthesized sub's peak, and clears when off."""
    rig = _get_rig(dev, profile)
    out_l = _slot_indices(profile, rig["slot"])[0]
    saved = _subharm_save(dev)
    try:
        _flatten_chain(dev, rig["ch_l"])
        _subharm_setup(dev, 1 << out_l)
        try:
            _siggen_sine(dev, 1 << out_l, SUBHARM_TONE, SUBHARM_METER_DRIVE_HI_DB)
        except Stall as e:
            raise Skip(f"onboard signal generator unavailable: {e}")
        time.sleep(SUBHARM_METER_SETTLE_S)
        raw_hi, hi = _subharm_meter(dev, profile, out_l)
        chk.ok(raw_hi > 0, f"meter reads the running sub (raw {raw_hi}, {hi:.1f} dBFS)")
        chk.approx(hi - SUBHARM_METER_DRIVE_HI_DB, SUBHARM_METER_DRIVE_DB,
                   SUBHARM_METER_TOL_DB,
                   f"meter tracks the sub level ({hi:.1f} dBFS from a "
                   f"{SUBHARM_METER_DRIVE_HI_DB:g} dBFS drive)")
        _siggen_sine(dev, 1 << out_l, SUBHARM_TONE, SUBHARM_METER_DRIVE_LO_DB)
        time.sleep(SUBHARM_METER_SETTLE_S)
        _raw_lo, lo = _subharm_meter(dev, profile, out_l)
        chk.approx(hi - lo, SUBHARM_METER_DRIVE_HI_DB - SUBHARM_METER_DRIVE_LO_DB, 2.0,
                   f"meter follows a 12 dB drive change ({hi:.1f} -> {lo:.1f} dBFS)")
        # The ceiling pins the sub's peak to a known dBFS, which checks the
        # meter's absolute scale without leaning on a band-filter model.
        _siggen_sine(dev, 1 << out_l, SUBHARM_TONE, SUBHARM_METER_DRIVE_HI_DB)
        dev.pset_f32("FX.SUBHARM_CEILING", SUBHARM_CEILING_DBFS); dev.wait_ready()
        time.sleep(SUBHARM_METER_SETTLE_S)
        _raw_c, capped = _subharm_meter(dev, profile, out_l)
        chk.approx(capped, SUBHARM_CEILING_DBFS, 2.0,
                   f"meter matches the {SUBHARM_CEILING_DBFS:g} dBFS ceiling "
                   f"({capped:.1f} dBFS)")
        dev.pset_u8("FX.SUBHARM_ENABLE", 0); dev.wait_ready()
        time.sleep(1.0)                     # 300 ms meter tau, plus slack
        raw_off, _off = _subharm_meter(dev, profile, out_l)
        chk.eq(raw_off, 0, "meter clears within a second of disabling the effect")
        chk.note(f"subharm meter: raw {raw_hi} = {hi:.1f} dBFS, capped {capped:.1f} dBFS")
    finally:
        _optional(lambda: dev.pset("MEAS.SIGGEN_STOP_NOW"))
        _subharm_restore(dev, saved)


# --- Per-rate replay --------------------------------------------------------
# Every test body is re-registered at each additional rate via _rate_variant.
# Variants go in rate order with the round-trip last, so a run performs one rate
# change per extra rate. See tools/dspi_test/test_harness.md section 9a.

def _rate_variant(body, fs):
    """Register an existing test body to run again at `fs`.

    The wrapper publishes the rate in _ACTIVE_FS for _get_rig(), restored in a
    finally so a failure cannot leak the rate into the next test.
    """
    tag = _rate_tag(fs)

    def fn(dev, profile, chk):
        global _ACTIVE_FS
        prev = _ACTIVE_FS
        _ACTIVE_FS = fs
        try:
            return body(dev, profile, chk)
        finally:
            _ACTIVE_FS = prev

    fn.__name__ = body.__name__ + tag
    first = (body.__doc__ or body.__name__).strip().split("\n")[0]
    fn.__doc__ = f"[{fs} Hz] {first}"
    return test("audio", mutating=True)(fn)


# Bodies registered above, in order: the full matrix at RATES[0].
_PRIMARY_BODIES = [tc.fn for tc in REGISTRY[_REGISTRY_MARK:]]

for _fs in RATES[1:]:
    for _body in _PRIMARY_BODIES:
        globals()[_body.__name__ + _rate_tag(_fs)] = _rate_variant(_body, _fs)


@test("audio", mutating=True)
def rate_switch_round_trip(dev, profile, chk):
    """Returning to the primary rate restores signal and L/R alignment.

    Registered last so it also leaves the device there: the rate is host driven
    and absent from the bulk blob, so the snapshot cannot restore it.
    """
    primary = RATES[0]
    rig = _get_rig(dev, profile, primary)
    chk.ok(_device_rate(dev) == primary, f"device back at {primary} Hz")
    _check_alignment(chk, "rate_round_trip", *_lr_lag(dev, profile, rig))
    # Multichannel USB alts are 48 kHz only, so a 44.1 kHz pass ran on a stereo alt.
    _note_input_count(dev, chk)
    chk.note(f"rate_round_trip: rates exercised {sorted(_RIG)}")
    # Surface host-engine heals: a host that trips constantly should be seen,
    # not silently tolerated (test_failures_diag.md 8c).
    if _HEAL_EVENTS:
        by_test = ", ".join(f"{t}({g} gaps)" for t, g in _HEAL_EVENTS[:6])
        chk.note(f"coreaudiod engine healed {len(_HEAL_EVENTS)}x this run: {by_test}"
                 + (" ..." if len(_HEAL_EVENTS) > 6 else ""))
