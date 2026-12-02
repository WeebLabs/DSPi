"""Edge-exact model of the PWM output modulator candidates and the legacy PDM.

Design notes and results: Documentation/Features/pwm_output_plan.md.
"""
import numpy as np

FSYS = 307.2e6
BIN = 8            # sys cycles per analysis bin (38.4 MHz analysis rate at 307.2 MHz)
BAND = (20.0, 20000.0)


def ntf_coeffs(order, f_pulse, optimised=True):
    """Error-feedback taps c[1..order] so that Y = U + E * (1 + sum c_i z^-i)."""
    spread = {1: [0.0], 2: [0.57735], 3: [0.0, 0.77460], 4: [0.33998, 0.86114],
              5: [0.0, 0.53847, 0.90618]}[order]
    poly = np.array([1.0])
    for z in spread:
        th = 2 * np.pi * z * BAND[1] / f_pulse if optimised else 0.0
        if z == 0.0:
            poly = np.convolve(poly, [1.0, -1.0])
        else:
            poly = np.convolve(poly, [1.0, -2 * np.cos(th), 1.0])
    return poly[1:]


def halfband_taps(n_taps):
    """Odd-length halfband lowpass for 2x interpolation, unity passband gain after zero stuffing."""
    # Window design keeps exact zeros at even offsets, which the cost model relies on.
    m = np.arange(n_taps) - (n_taps - 1) / 2
    h = np.sinc(m / 2) * np.kaiser(n_taps, 7.0)
    return h / h.sum() * 2.0


def interpolate(x, mode, hb_taps=23):
    """Returns (y, ratio): the sample stream handed to the pulse stage and its rate multiple."""
    if mode in ("zoh", "lin"):
        return x, 1
    h = halfband_taps(hb_taps)
    up = np.zeros(2 * len(x))
    up[::2] = x
    y = np.convolve(up, h)[(len(h) - 1) // 2:][:len(up)]
    return y, 2


def spline_prefilter(y, poly):
    """Exact cardinal-spline coefficients, so the spline passes through the samples."""
    from scipy.linalg import solve_banded
    side, mid = (1 / 6, 4 / 6) if poly == "bs3" else (1 / 8, 6 / 8)
    ab = np.zeros((3, len(y)))
    ab[0, 1:] = side
    ab[1, :] = mid
    ab[2, :-1] = side
    return solve_banded((1, 1), ab, y)


def modulate(x, n_frame, k, edge="se", interp="lin", natural=True, order=3,
             optimised=True, margin=6, level=1.0, poly="lin", iters=6, step=1):
    """x: samples in [-1, 1] at Fs. Returns (rise, fall, period, modulation ceiling).

    n_frame: sys cycles per input sample. k: pulses per input sample.
    edge: 'se' trailing edge, 'alt' alternating leading/trailing edge.
    poly: 'lin' or 'cubic' model of the signal between samples, used to find the
    edge time where the signal meets the ramp. iters: fixed-point passes (0 = uniform).
    """
    y, ratio = interpolate(x, interp)
    kk = k // ratio                       # pulses per interpolated sample
    assert kk * ratio == k and n_frame % k == 0
    p = n_frame // k
    mod = (p - 2 * margin) / p            # modulation ceiling leaves room for shaped error
    if poly in ("bs2", "bs3"):
        y = spline_prefilter(y, poly)
    duty = 0.5 + 0.5 * mod * level * y
    c = ntf_coeffs(order, FSYS / p, optimised) if order else []
    e = [0.0] * len(c)
    n_int = len(duty) - 3
    n_p = n_int * kk
    rise = np.empty(n_p)
    fall = np.empty(n_p)
    gi = 0
    half = 0.5
    for n in range(1, n_int + 1):
        dm, d0, d1, d2 = duty[n - 1], duty[n], duty[n + 1], duty[n + 2]
        if interp == "zoh":
            a0, a1, a2, a3 = d1, 0.0, 0.0, 0.0
        elif poly == "lin":
            a0, a1, a2, a3 = d0, d1 - d0, 0.0, 0.0
        elif poly == "bs3":
            a0, a1 = (dm + 4 * d0 + d1) / 6, (d1 - dm) / 2
            a2, a3 = (dm - 2 * d0 + d1) / 2, (-dm + 3 * d0 - 3 * d1 + d2) / 6
        elif poly == "bs2":
            a0, a1, a2, a3 = (dm + d0) / 2, d0 - dm, (dm - 2 * d0 + d1) / 2, 0.0
        else:
            a0 = d0
            a1 = -dm / 3 - d0 / 2 + d1 - d2 / 6
            a2 = dm / 2 - d0 + d1 / 2
            a3 = -dm / 6 + d0 / 2 - d1 / 2 + d2 / 6
        for j in range(kk):
            lead = edge == "alt" and (gi & 1) == 0
            tc = (j + 0.5) / kk
            w = a0 + tc * (a1 + tc * (a2 + tc * a3))
            if edge == "de":
                if natural:
                    d1 = (a1 + tc * (2 * a2 + tc * 3 * a3)) / kk
                    d2 = (2 * a2 + 6 * a3 * tc) / (kk * kk)
                    w -= (6 * w * d1 * d1 + 3 * w * w * d2) / 24
            elif natural:
                for _ in range(iters):
                    tau = ((j + 1 - w) if lead else (j + w)) / kk
                    w = a0 + tau * (a1 + tau * (a2 + tau * a3))
            v = w * p
            for i in range(len(c)):
                v -= c[i] * e[i]
            q = float(min(max(step * round(v / step), step), p - step)) if order else v
            if order:
                e = [v - q] + e[:-1]
            t0 = gi * p
            if edge == "de":
                lo = (p - q) / 2
                if order and lo != int(lo):
                    half = -half
                    lo += half
                rise[gi] = t0 + lo
                fall[gi] = t0 + lo + q
            elif lead:
                rise[gi] = t0 + p - q
                fall[gi] = t0 + p
            else:
                rise[gi] = t0
                fall[gi] = t0 + q
            gi += 1
    return rise, fall, p, mod


def pdm_legacy(x, reverse_words=True, full_scale=29500, seed=123456789):
    """Bit-exact port of pdm_processing_loop() steady state. Returns the bit stream (256 per sample)."""
    M32 = 0xFFFFFFFF

    def s32(v):
        v &= M32
        return v - (1 << 32) if v & 0x80000000 else v

    rng = seed
    err1 = err2 = 0
    x1 = x2 = y1 = y2 = acc = 0
    bits = np.empty(len(x) * 256, dtype=np.int8)
    o = 0
    for xs in x:
        sample = int(round(xs * (1 << 29)))
        pcm = max(-32768, min(32768, sample >> 14))
        pcm = (pcm * full_scale) >> 15
        target = pcm + 32768
        for _ in range(8):
            rng ^= (rng << 13) & M32
            rng ^= rng >> 17
            rng ^= (rng << 5) & M32
            raw = (rng & 0x1FF) - (0x1FF >> 1)
            acc = ((acc * 248) >> 8) + ((err2 >> 8) >> 6)
            inp = raw - acc
            dith = s32(15778 * inp - 31556 * x1 + 15778 * x2 + 31531 * y1 - 15580 * y2) >> 14
            x2, x1, y2, y1 = x1, inp, y1, dith
            word = np.empty(32, dtype=np.int8)
            for b in range(32):
                bit = 1 if (err2 + dith) >= 0 else 0
                word[b] = bit
                fb = 65535 if bit else 0
                err1 = s32(err1 + target - fb)
                err2 = s32(err2 + err1 - fb)
            bits[o:o + 32] = word[::-1] if reverse_words else word
            o += 32
        err1 -= err1 >> 16
        err2 -= err2 >> 16
    return bits


def bits_to_edges(bits, cycles_per_bit):
    d = np.diff(np.concatenate(([0], bits.astype(np.int8), [0])))
    idx = np.nonzero(d)[0]
    t = idx.astype(np.float64) * cycles_per_bit
    return t[d[idx] > 0], t[d[idx] < 0]


def waveform(rise, fall, total_cycles, jitter_ps=0.0, asym_ps=0.0, seed=1):
    """Pin level averaged over BIN-cycle bins. asym_ps delays every falling edge."""
    cyc_ps = 1e12 / FSYS
    rng = np.random.default_rng(seed)
    nb = int(total_cycles // BIN)
    out = np.zeros(nb + 2)
    for t, sgn in ((rise, 1.0), (fall, -1.0)):
        t = t.astype(np.float64)
        if jitter_ps:
            t = t + rng.normal(0.0, jitter_ps / cyc_ps, len(t))
        if asym_ps and sgn < 0:
            t = t + asym_ps / cyc_ps
        t = np.clip(t, 0, total_cycles - 1e-9)
        j = np.floor(t / BIN).astype(np.int64)
        frac = t - j * BIN
        out[:nb + 1] += np.bincount(j, sgn * (BIN - frac), nb + 1)
        out[:nb + 2] += np.cumsum(np.bincount(j + 1, np.full(len(j), sgn * BIN), nb + 2))
    return out[:nb] / BIN


def bh4(n):
    a = (0.35875, 0.48829, 0.14128, 0.01168)
    t = 2 * np.pi * np.arange(n) / n
    return a[0] - a[1] * np.cos(t) + a[2] * np.cos(2 * t) - a[3] * np.cos(3 * t)


def analyse(wave, tones_hz, full_scale_amp, n_harm=9, lobe=6):
    """Band-limited metrics in dB. full_scale_amp: pin-level amplitude of a 0 dBFS sine."""
    n = len(wave)
    fs = FSYS / BIN
    win = bh4(n)
    spec = np.abs(np.fft.rfft((wave - wave.mean()) * win)) ** 2
    df = fs / n
    lo, hi = int(np.ceil(BAND[0] / df)), int(BAND[1] / df)
    # Power of a sine of amplitude A summed over its lobe is A^2/4 * sum(win)^2-normalised below.
    norm = (win.sum() ** 2) / 4.0
    enbw_corr = (win ** 2).sum() * n / win.sum() ** 2   # noise bins overcount by ENBW when summed
    ref = full_scale_amp ** 2 * norm
    band = spec[:hi + 1].copy()
    band[:lo] = 0.0

    def take(f):
        b = int(round(f / df))
        if b - lobe < lo or b + lobe > hi:
            return 0.0
        v = band[b - lobe:b + lobe + 1].sum() / enbw_corr
        band[b - lobe:b + lobe + 1] = 0.0
        return v

    fund = sum(take(f) for f in tones_hz)
    harm = 0.0
    if len(tones_hz) == 1:
        harm = sum(take(tones_hz[0] * h) for h in range(2, n_harm + 1))
    else:
        f1, f2 = tones_hz
        prods = {abs(a * f1 + b * f2) for a in range(-4, 5) for b in range(-4, 5)
                 if 2 <= abs(a) + abs(b) <= 5}
        harm = sum(take(f) for f in sorted(prods))
    noise = band.sum() / enbw_corr
    db = lambda v: 10 * np.log10(max(v, 1e-30) / ref)
    return {"fund": db(fund), "dist": db(harm), "noise": db(noise),
            "thdn": db(harm + noise) - db(fund)}


def tone(n, fs, freqs, dbfs, coherent_n=None):
    """Tones centred on bins of a coherent_n-sample record, at dbfs total peak level."""
    t = np.arange(n)
    amp = 10 ** (dbfs / 20) / len(freqs)
    cn = coherent_n or n
    used = [round(f * cn / fs) * fs / cn for f in freqs]
    return sum(amp * np.sin(2 * np.pi * f * t / fs + 0.3 * i) for i, f in enumerate(used)), used
