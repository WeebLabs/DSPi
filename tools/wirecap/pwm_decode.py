"""PWM output decoder for wirecap captures: per-pulse compare values from a phase-correct slice pin,
and the time a PWM slot plays each sample relative to another slot's frame starts.
Times are in sampler ticks unless named _ns. Background: Documentation/Features/pwm_output_plan.md.
"""

from __future__ import annotations

import numpy as np


def pwm_pulses(line: np.ndarray, fs: float, clk_hz: float, top: int) -> dict:
    """Decode one PWM pin. Phase-correct mode drives the pin high while the counter is below CC, so
    each period's low part is centred on the top turning point and lasts 2 * (TOP - CC) sys cycles."""
    cyc = clk_hz / fs                                # sys cycles per sampler tick
    d = np.diff(line.astype(np.int8))
    fall = np.flatnonzero(d == -1) + 1
    rise = np.flatnonzero(d == 1) + 1
    out = dict(kind="pwm", top=top, cycles_per_tick=cyc, errors=[])
    if len(fall) < 4 or len(rise) < 4:
        out["errors"].append(f"too few edges (fall {len(fall)}, rise {len(rise)})")
        out.update(n=0, centre=np.zeros(0), cc=np.zeros(0), merged=0)
        out["duty_mean"] = float(line.mean())
        return out
    rise = rise[rise > fall[0]]
    m = min(len(fall), len(rise))
    fall, rise = fall[:m], rise[:m]
    width_cyc = (rise - fall) * cyc
    centre = (fall + rise) / 2.0
    period_cyc = 2.0 * top
    # A low run longer than one period means CC reached 0 and pulses merged (ramp from 0 %).
    merged = width_cyc > period_cyc * 1.02
    out["merged"] = int(merged.sum())
    keep = ~merged
    out["centre"] = centre[keep]
    out["cc"] = top - width_cyc[keep] / 2.0
    out["n"] = int(keep.sum())
    per = np.diff(out["centre"]) * cyc
    good = per[np.abs(per - period_cyc) < period_cyc * 0.25]
    out["period_cycles_median"] = float(np.median(good)) if len(good) else None
    out["period_cycles_mean"] = float(good.mean()) if len(good) else None
    out["period_cycles_std"] = float(good.std()) if len(good) else None
    out["period_gaps"] = int(len(per) - len(good))
    out["duty_mean"] = float(line.mean())
    out["cc_mean"] = float(out["cc"].mean()) if out["n"] else None
    out["cc_min"] = float(out["cc"].min()) if out["n"] else None
    out["cc_max"] = float(out["cc"].max()) if out["n"] else None
    return out


def _upsampled(x: np.ndarray, up: int) -> np.ndarray:
    """Band-limited upsampling by zero-padding the spectrum (periodic, so edges are trimmed later)."""
    n = len(x)
    X = np.fft.rfft(x - x.mean())
    Y = np.zeros(n * up // 2 + 1, complex)
    Y[:len(X)] = X
    return np.fft.irfft(Y, n * up) * up + x.mean()


def pwm_delay(pwm: dict, frames: list, fs: float, rate: int, chan: int = 1,
              search_frames: float = 6.0, step_ns: float = 10.0) -> dict | None:
    """Delay tau from a slot's frame starts to where the PWM slot plays the same sample, by least
    squares over the pulses: cc[p] ~ a + b * x(centre[p] - tau). tau = 0 means the PWM slot plays
    sample f exactly at the reference line's frame-f start."""
    if pwm.get("n", 0) < 20 or len(frames) < 8:
        return None
    t = np.array([f[0] for f in frames], dtype=np.float64)
    x = np.array([f[chan] for f in frames], dtype=np.float64)
    T = fs / rate
    if np.any(np.abs(np.diff(t) - T) > T * 0.05):
        return dict(error="reference frames not contiguous")
    up = 32
    xu = _upsampled(x, up)
    tu = t[0] + np.arange(len(xu)) * (T / up)
    c = pwm["centre"]; cc = pwm["cc"]
    best = None
    taus = np.arange(-search_frames * T, search_frames * T, step_ns * 1e-9 * fs)
    margin = 3 * T                                   # stay clear of the periodic-upsampling edges
    for tau in taus:
        tt = c - tau
        sel = (tt > t[0] + margin) & (tt < t[-1] - margin)
        if sel.sum() < 16:
            continue
        xv = np.interp(tt[sel], tu, xu)
        A = np.vstack([np.ones(sel.sum()), xv]).T
        coef, res, *_ = np.linalg.lstsq(A, cc[sel], rcond=None)
        r = cc[sel] - A @ coef
        rms = float(np.sqrt(np.mean(r ** 2)))
        if best is None or rms < best[0]:
            best = (rms, tau, coef, int(sel.sum()), float(np.std(cc[sel])))
    if best is None:
        return dict(error="no overlap between PWM pulses and reference frames")
    rms, tau, coef, n, sd = best
    k = int(np.rint(tau / T))
    return dict(tau_ticks=float(tau), tau_ns=float(tau / fs * 1e9), frames=k,
                residual_ns=float((tau - k * T) / fs * 1e9), gain=float(coef[1]), offset=float(coef[0]),
                fit_rms_cc=rms, cc_std=sd, pulses_used=n, step_ns=step_ns)


def pulse_phase_ns(pwm: dict, frames: list, fs: float, pulse_hz: float) -> float:
    """Pulse centre after the frame start, modulo one pulse period, from edge times alone."""
    t = np.array([f[0] for f in frames], dtype=np.float64)
    c = pwm["centre"]
    P = fs / pulse_hz
    ph = np.exp(2j * np.pi * (c / P)).mean() / np.exp(2j * np.pi * (t / P)).mean()
    return round(float(np.angle(ph) / (2 * np.pi) % 1.0 * P / fs * 1e9), 2)


def _phasor(t_s: np.ndarray, y: np.ndarray, w: float) -> complex:
    A = np.vstack([np.cos(w * t_s), np.sin(w * t_s), np.ones(len(t_s))]).T
    (a, b, _), *_ = np.linalg.lstsq(A, y, rcond=None)
    return complex(a, -b)


def sine_delay(pwm: dict, frames: list, fs: float, rate: int, freq: float, chan: int = 1,
               polarity: int = 1) -> dict | None:
    """Sine on both lines: tau from the phasor ratio, pwm(t) = g * ref(t - tau). A linear-phase
    modulator then gives its true delay; polarity (+1/-1, from a noise fit) resolves the half period."""
    if pwm.get("n", 0) < 20 or len(frames) < 5:
        return None
    w = 2 * np.pi * freq
    tr = np.array([f[0] for f in frames], dtype=np.float64) / fs
    xr = np.array([f[chan] for f in frames], dtype=np.float64)
    zr = _phasor(tr, xr, w)
    zp = _phasor(pwm["centre"] / fs, pwm["cc"], w) * polarity
    ang = -np.angle(zp / zr)
    tau_s = ang / w
    T = 1.0 / rate
    kf = int(np.rint(tau_s / T))
    return dict(tau_ns=float(tau_s * 1e9), frames=kf, residual_ns=float((tau_s - kf * T) * 1e9),
                ref_amp=float(abs(zr)), pwm_amp_cc=float(abs(zp)), freq=freq,
                ambiguity_frames=float(rate / freq / 2))


def hold_delay(pwm: dict, frames: list, fs: float, rate: int, k: int, chan: int = 1) -> dict | None:
    """Low level: the K pulses of one frame hold one value. Group them, match group means to the
    reference samples, and return tau = group centre minus the matched frame's start."""
    if pwm.get("n", 0) < 4 * k or len(frames) < 8:
        return None
    hc = hold_centres(pwm, k)
    ph = hc["phase"]
    c, cc = pwm["centre"], pwm["cc"]
    ng = (len(cc) - ph) // k
    gc = c[ph:ph + ng * k].reshape(ng, k)
    # Pulse spacing must be regular inside a group, or a gap split it.
    ok = np.abs(np.diff(gc, axis=1).std(axis=1)) < 2.0
    gmean = cc[ph:ph + ng * k].reshape(ng, k).mean(axis=1)[ok]
    gcen = gc.mean(axis=1)[ok]
    t = np.array([f[0] for f in frames], dtype=np.float64)
    x = np.array([f[chan] for f in frames], dtype=np.float64)
    T = fs / rate
    best = None
    for j0 in range(-len(gmean) + 4, len(x) - 4):
        # Group g pairs with frame j0 + g' where g' counts groups by time from the first.
        gi = np.rint((gcen - gcen[0]) / T).astype(int)
        fi = j0 + gi
        sel = (fi >= 0) & (fi < len(x))
        if sel.sum() < 6:
            continue
        a = np.corrcoef(gmean[sel], x[fi[sel]])[0, 1]
        if best is None or abs(a) > abs(best[0]):
            best = (a, j0, sel, fi)
    if best is None:
        return dict(error="no overlap")
    a, j0, sel, fi = best
    tau = gcen[sel] - t[fi[sel]]
    tau_m = float(np.median(tau))
    kf = int(np.rint(tau_m / T))
    return dict(corr=float(a), groups=int(sel.sum()), within_group_std=hc["within_group_std"],
                tau_ns=tau_m / fs * 1e9, frames=kf, residual_ns=(tau_m - kf * T) / fs * 1e9,
                tau_spread_ns=float((tau.max() - tau.min()) / fs * 1e9))


def hold_centres(pwm: dict, k: int) -> dict:
    """For a Low (hold) slot: phase of the K-pulse groups. Returns the pulse index offset whose
    groups have the smallest within-group spread, and that spread."""
    cc = pwm["cc"]
    best = None
    for ph in range(k):
        g = cc[ph:ph + (len(cc) - ph) // k * k].reshape(-1, k)
        s = float(np.mean(np.std(g, axis=1)))
        if best is None or s < best[1]:
            best = (ph, s)
    return dict(phase=best[0], within_group_std=best[1])


def duty_curve(line: np.ndarray, fs: float, bin_us: float = 100.0) -> tuple[np.ndarray, np.ndarray]:
    """Mean pin level per time bin (an unbiased duty estimate, since sampling is asynchronous)."""
    b = max(1, int(round(bin_us * 1e-6 * fs)))
    n = len(line) // b
    d = line[:n * b].reshape(n, b).mean(axis=1)
    return (np.arange(n) + 0.5) * b / fs * 1e6, d
