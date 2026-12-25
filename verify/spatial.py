#!/usr/bin/env python3
"""
SP1 Spatial Upmixer — Float64 Psychoacoustic Oracle & Hypothesis Suite
"""
import tempfile
import ctypes
import json
import os
import subprocess
import sys
import numpy as np
from scipy import signal
from hypothesis import given, settings, strategies as st

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LIB_PATH = os.path.join(tempfile.gettempdir(), "spatial.so")
METRICS_PATH = os.path.join(tempfile.gettempdir(), "spatial.json")
FS = 48000.0

MODE_OFF = 0
MODE_CROSSFEED = 1
MODE_APPLE = 2
MODE_DOLBY = 3
MODE_NAMES = {
    MODE_OFF: "OFF",
    MODE_CROSSFEED: "CROSSFEED",
    MODE_APPLE: "APPLE",
    MODE_DOLBY: "DOLBY",
}


def build_shared_lib():
    os.makedirs(os.path.dirname(LIB_PATH), exist_ok=True)
    cmd = [
        os.environ.get("CC", "clang"), "-std=c11", "-ffp-contract=off", "-Wall", "-Wextra", "-Werror", "-Wpedantic",
        "-Wconversion", "-O2", "-fPIC", "-shared",
        # same as the firmware, the 2.0 room is compiled out
        "-DSP1_SPATIAL_NO_REVERB",
        os.path.join(ROOT, "dsp", "spatial.c"),
        "-lm", "-o", LIB_PATH,
    ]
    subprocess.check_call(cmd)


def load_lib():
    if not os.path.exists(LIB_PATH):
        build_shared_lib()
    lib = ctypes.CDLL(LIB_PATH)
    # Query exact struct size via a tiny helper compile or oversized buffer
    lib.sp1_spatial_init.argtypes = [ctypes.c_void_p]
    lib.sp1_spatial_set_mode.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.sp1_spatial_set_params.argtypes = [
        ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float
    ]
    lib.sp1_spatial_process_stereo_block.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_size_t,
    ]
    return lib


def new_state(lib, mode, width=0.8, room_mix=0.35, crossfeed_db=-6.5):
    # 32 KB buffer safely covers sp1_spatial_state_t (11 KB)
    buf = ctypes.create_string_buffer(32768)
    lib.sp1_spatial_init(buf)
    lib.sp1_spatial_set_params(buf, ctypes.c_float(width), ctypes.c_float(room_mix), ctypes.c_float(crossfeed_db))
    lib.sp1_spatial_set_mode(buf, ctypes.c_int(mode))
    return buf


def process_signal(lib, buf, x_lr, block_size=64, skip_xfade=True):
    x_lr = np.ascontiguousarray(x_lr, dtype=np.float32)
    n_frames = x_lr.shape[0]
    if skip_xfade:
        # Warm through 64-frame xfade with zeros or leading samples
        # We pass a 128-frame dummy prefix of the first sample? No, for impulse
        # keep state zeroed by running 64 frames of silence first!
        z = np.zeros((128, 2), dtype=np.float32)
        zo = np.zeros_like(z)
        lib.sp1_spatial_process_stereo_block(
            buf,
            z.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            zo.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            128,
        )
    out = np.zeros_like(x_lr)
    i = 0
    while i < n_frames:
        n = min(block_size, n_frames - i)
        in_p = x_lr[i:].ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        out_p = out[i:].ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        lib.sp1_spatial_process_stereo_block(buf, in_p, out_p, n)
        i += n
    return out


def make_pink(n, seed=0):
    rng = np.random.default_rng(seed)
    w = rng.standard_normal(n)
    X = np.fft.rfft(w)
    f = np.fft.rfftfreq(n, 1.0 / FS)
    scale = np.ones_like(f)
    scale[1:] = 1.0 / np.sqrt(f[1:] / 100.0)
    scale[0] = 0.0
    # band-limit gently 20..20k
    scale[(f < 20.0) | (f > 20000.0)] = 0.0
    y = np.fft.irfft(X * scale, n=n)
    y = y / (np.sqrt(np.mean(y**2)) + 1e-12) * 0.12
    return y.astype(np.float32)


def rms_db(x_lr, y_lr, skip=4800):
    p_in = np.mean(x_lr[skip:].astype(np.float64) ** 2)
    p_out = np.mean(y_lr[skip:].astype(np.float64) ** 2)
    return 10.0 * np.log10((p_out + 1e-24) / (p_in + 1e-24))


def band_iacc(y_lr, flo, fhi, skip=4800):
    sos = signal.butter(4, [flo, fhi], btype="bandpass", fs=FS, output="sos")
    l = signal.sosfiltfilt(sos, y_lr[skip:, 0].astype(np.float64))
    r = signal.sosfiltfilt(sos, y_lr[skip:, 1].astype(np.float64))
    denom = np.sqrt(np.sum(l * l) * np.sum(r * r)) + 1e-24
    # Max normalized cross-correlation within +-1 ms (+-48 samples)
    lags = np.arange(-48, 49)
    best = 0.0
    for lag in lags:
        if lag == 0:
            c = np.sum(l * r)
        elif lag > 0:
            c = np.sum(l[lag:] * r[:-lag])
        else:
            c = np.sum(l[:lag] * r[-lag:])
        val = abs(c) / denom
        if val > best:
            best = val
    return float(best)


def estimate_rt60(ir_mono):
    # Schroeder backward integration
    e = ir_mono.astype(np.float64) ** 2
    sch = np.cumsum(e[::-1])[::-1]
    sch_db = 10.0 * np.log10((sch + 1e-30) / (sch[0] + 1e-30))
    # Linear fit between -5 dB and -35 dB (T30 -> RT60)
    idx = np.where((sch_db <= -5.0) & (sch_db >= -35.0))[0]
    if len(idx) < 20:
        return 0.0
    t = idx / FS
    slope, _ = np.polyfit(t, sch_db[idx], 1)
    if slope >= 0:
        return float("inf")
    return float(-60.0 / slope)


def main():
    build_shared_lib()
    lib = load_lib()
    print("=== SP1 Spatial Upmixer Psychoacoustic Verification ===")

    results = {"loudness_db": {}, "sub_iacc": {}, "mono_ripple_db": {}, "mono_fr": {}, "binaural": {}, "diffuse_iacc": {}, "rt60_s": {}}
    failures = []

    N = int(FS * 2.0)  # 2 seconds
    p1 = make_pink(N, seed=1)
    p2 = make_pink(N, seed=2)
    signals = {
        "mono_pink": np.stack([p1, p1], axis=1),
        "uncorr_pink": np.stack([p1, p2], axis=1),
        "corr_stereo": np.stack([p1, 0.85 * p1 + 0.526 * p2], axis=1),
        "hard_left": np.stack([p1, np.zeros_like(p1)], axis=1),
        "hard_right": np.stack([np.zeros_like(p1), p1], axis=1),
    }

    # 1. Loudness conservation (±0.5 dB for crossfeed, ±1.0 dB for wide allpass upmix)
    print("\n[1] Loudness Conservation (RMS delta vs OFF):")
    for m in [MODE_CROSSFEED, MODE_APPLE, MODE_DOLBY]:
        name = MODE_NAMES[m]
        lim = 0.5 if m == MODE_CROSSFEED else 1.0
        results["loudness_db"][name] = {}
        row = []
        for sname, sig in signals.items():
            buf = new_state(lib, m)
            out = process_signal(lib, buf, sig)
            d = rms_db(sig, out)
            results["loudness_db"][name][sname] = round(d, 4)
            row.append(f"{sname}={d:+.3f}dB")
            if abs(d) > lim:
                failures.append(f"Loudness {name}/{sname}: {d:+.3f} dB exceeds ±{lim:.1f} dB")
        print(f"  {name:9s}: " + "  ".join(row))

    # 2. Sub-bass phase coherence (20-150 Hz crossfeed, 20-100 Hz 1st-order 250 Hz split, 20-120 Hz monitor)
    print("\n[2] Sub-Bass Phase Coherence:")
    for m in [MODE_CROSSFEED, MODE_APPLE, MODE_DOLBY]:
        name = MODE_NAMES[m]
        buf = new_state(lib, m)
        out = process_signal(lib, buf, signals["uncorr_pink"])
        fhi, lim = {MODE_CROSSFEED: (150.0, 0.95), MODE_APPLE: (100.0, 0.85), MODE_DOLBY: (120.0, 0.90)}[m]
        iacc = band_iacc(out, 20.0, fhi)
        results["sub_iacc"][name] = round(iacc, 5)
        print(f"  {name:9s}: IACC(20-{fhi:.0f} Hz) = {iacc:.5f} (target >= {lim:.2f})")
        if iacc < lim:
            failures.append(f"Sub-bass IACC {name}: {iacc:.5f} < {lim:.2f}")

    # 3. Mono vocal neutrality / pinna contour (200 Hz - 4 kHz)
    print("\n[3] Mono Frequency Response (200 Hz - 4 kHz ripple):")
    n_ir = 8192
    # Prime mono coherence with steady mono noise, then capture impulse response
    freqs_plot = np.logspace(np.log10(20.0), np.log10(20000.0), 256)
    for m in [MODE_OFF, MODE_CROSSFEED, MODE_APPLE, MODE_DOLBY]:
        name = MODE_NAMES[m]
        buf = new_state(lib, m)
        # Prime state with realistic steady mono pink noise so coherence r -> 1.0
        mp = make_pink(4096, seed=7)
        prime = np.stack([mp, mp], axis=1)
        process_signal(lib, buf, prime, skip_xfade=True)
        # Drain FDN & ITD delay lines with silence while coherence stays locked
        process_signal(lib, buf, np.zeros((2048, 2), dtype=np.float32), skip_xfade=False)
        # Now send mono impulse on top of zero (coherence remains near 1.0)
        imp = np.zeros((n_ir, 2), dtype=np.float32)
        imp[0, 0] = 0.5
        imp[0, 1] = 0.5
        ir = process_signal(lib, buf, imp, skip_xfade=False)
        H = np.fft.rfft(ir[:, 0].astype(np.float64) * 2.0)
        f = np.fft.rfftfreq(n_ir, 1.0 / FS)
        mag_db = 20.0 * np.log10(np.abs(H) + 1e-12)
        band = (f >= 200.0) & (f <= 4000.0)
        ripple = float(mag_db[band].max() - mag_db[band].min())
        results["mono_ripple_db"][name] = round(ripple, 4)
        # Store subsampled curve for plotting
        mag_interp = np.interp(freqs_plot, f, mag_db)
        results["mono_fr"][name] = [round(float(v), 4) for v in mag_interp]
        lim = {MODE_OFF: 1.5, MODE_CROSSFEED: 1.5, MODE_APPLE: 10.5, MODE_DOLBY: 2.0}[m]
        print(f"  {name:9s}: max ripple (200-4k) = {ripple:.4f} dB (limit <= {lim:.1f} dB)")
        if ripple > lim:
            failures.append(f"Mono ripple {name}: {ripple:.4f} dB > {lim:.1f} dB")
    results["mono_fr"]["freqs"] = [round(float(v), 2) for v in freqs_plot]

    # 4. Binaural ITD & ILD on hard-panned L impulse (against Woodworth & Brown-Duda oracle)
    print("\n[4] Binaural ITD & ILD (Hard-Panned L Impulse):")
    n_bin = 48000  # 1.0 s for RT60 + IR plot
    a_over_c = 0.0875 / 343.0
    woodworth_30_us = a_over_c * (np.sin(np.deg2rad(30.0)) + np.deg2rad(30.0)) * 1e6
    print(f"  Theoretical Woodworth +-30° ITD = {woodworth_30_us:.1f} us (12.53 samp @ 48 kHz)")
    for m in [MODE_CROSSFEED, MODE_APPLE, MODE_DOLBY]:
        name = MODE_NAMES[m]
        buf = new_state(lib, m)
        # Prime pan detector with hard-left signal then silence? Better:
        # inject a hard-left chirp/pink burst briefly to lock pan_abs=1, coh_r=0,
        # OR simply measure with a clean fresh state primed with hard-left energy
        prime = np.zeros((2048, 2), dtype=np.float32)
        prime[:, 0] = 0.25 * make_pink(2048, seed=9)
        process_signal(lib, buf, prime, skip_xfade=True)
        # Wait 100 ms of silence? No, pan_abs decays slowly if energy drops proportionally!
        # Even cleaner: run a 1024-sample flush of tiny hard-left DC-free carrier? No,
        # wait for impulse response directly using a fresh state after 1 impulse with coh_r=0, pan_abs=1.
        # On a fresh buffer, sp1_spatial_init sets coh_r=1, so let's prime with 1024 samples of silence
        # after setting hard-left energy via real audio, then run 1024-sample impulse:
        imp_buf = new_state(lib, m)
        # Run 2048 frames of hard-left noise so pan_abs -> 1, coh_r -> 0
        hp_prime = np.zeros((2048, 2), dtype=np.float32)
        hp_prime[:, 0] = 0.2 * np.sin(2 * np.pi * 1000.0 * np.arange(2048) / FS).astype(np.float32)
        process_signal(lib, imp_buf, hp_prime, skip_xfade=True)
        # Drain delay lines with zeros (pan_abs stays ~1.0 because ratio is preserved!), the monitor also has a room
        drain = np.zeros((2048 if m == MODE_DOLBY else 128, 2), dtype=np.float32)
        process_signal(lib, imp_buf, drain, skip_xfade=False)
        # Send hard-left unit impulse
        imp = np.zeros((n_bin, 2), dtype=np.float32)
        imp[0, 0] = 0.9
        ir = process_signal(lib, imp_buf, imp, skip_xfade=False)

        # Measure ITD via first contralateral peak within first 40 samples
        l_early = ir[:48, 0]
        r_early = ir[:48, 1]
        idx_l = int(np.argmax(np.abs(l_early)))
        idx_r = int(np.argmax(np.abs(r_early)))
        itd_us = (idx_r - idx_l) / FS * 1e6

        # Measure early ILD (dB vs freq on first 256 samples, excluding FDN tail)
        HL = np.fft.rfft(ir[:256, 0].astype(np.float64))
        HR = np.fft.rfft(ir[:256, 1].astype(np.float64))
        f_b = np.fft.rfftfreq(256, 1.0 / FS)
        ild_db = 20.0 * np.log10((np.abs(HL) + 1e-12) / (np.abs(HR) + 1e-12))
        f_ild_low = float(np.mean(ild_db[(f_b >= 200) & (f_b <= 500)]))
        f_ild_hi = float(np.mean(ild_db[(f_b >= 3000) & (f_b <= 10000)]))

        # Measure FDN RT60 on late impulse response (after 50 ms direct/early)
        if m in (MODE_APPLE, MODE_DOLBY):
            # Feed uncorrelated ambient impulse to measure pure FDN RT60
            amb_buf = new_state(lib, m)
            ap = np.stack([make_pink(2048, seed=3), make_pink(2048, seed=4)], axis=1)
            process_signal(lib, amb_buf, ap, skip_xfade=True)
            process_signal(lib, amb_buf, np.zeros((256, 2), dtype=np.float32), skip_xfade=False)
            ai = np.zeros((n_bin, 2), dtype=np.float32)
            ai[0, 0] = 0.8
            ai[0, 1] = -0.8
            air = process_signal(lib, amb_buf, ai, skip_xfade=False)
            rt60 = estimate_rt60(air[240:, 0])
            results["rt60_s"][name] = round(rt60, 4)
        else:
            rt60 = 0.0
            results["rt60_s"][name] = 0.0

        results["binaural"][name] = {
            "itd_us": round(itd_us, 1),
            "itd_samp": idx_r - idx_l,
            "ild_200_500_db": round(f_ild_low, 2),
            "ild_3k_10k_db": round(f_ild_hi, 2),
            "ild_freqs": [round(float(v), 1) for v in f_b[1:]],
            "ild_curve": [round(float(v), 3) for v in ild_db[1:]],
            "ir_l_early": [round(float(v), 5) for v in ir[:2000, 0]],
            "ir_r_early": [round(float(v), 5) for v in ir[:2000, 1]],
        }
        print(
            f"  {name:9s}: ITD = {itd_us:5.1f} us ({idx_r - idx_l} samp), "
            f"ILD(200-500Hz) = {f_ild_low:+5.2f} dB, ILD(3-10kHz) = {f_ild_hi:+5.2f} dB, "
            f"RT60 = {rt60:.3f} s"
        )
        # Crossfeed and the monitor use Woodworth ITD (180..320 us); allpass upmix preserves matched delay (0 us)
        if m in (MODE_CROSSFEED, MODE_DOLBY):
            if not (180.0 <= itd_us <= 320.0):
                failures.append(f"ITD {name}: {itd_us:.1f} us outside [180, 320] us")
            if f_ild_hi <= f_ild_low + 3.0:
                failures.append(f"ILD {name}: HF shadow ({f_ild_hi:.2f}) not > LF ({f_ild_low:.2f}) + 3 dB")
        else:
            if abs(itd_us) > 25.0:
                failures.append(f"ITD {name}: {itd_us:.1f} us not matched-delay")
            if f_ild_hi < 6.0:
                failures.append(f"ILD {name}: HF separation too weak ({f_ild_hi:.2f} dB)")

    # Early reflections of the monitor: 5-25 ms against the direct 0-2 ms, both ears, nothing after them
    print("\n[4b] Monitor Early Reflections (5-25 ms vs 0-2 ms):")
    for sname, pair in {"hard_left": (0.9, 0.0), "hard_right": (0.0, 0.9)}.items():
        buf = new_state(lib, MODE_DOLBY)
        imp = np.zeros((4096, 2), dtype=np.float32)
        imp[0] = pair
        e = process_signal(lib, buf, imp).astype(np.float64) ** 2
        direct = e[:96].sum()
        er_db = 10.0 * np.log10(e[240:1200].sum() / direct + 1e-24)
        gap_db = 10.0 * np.log10(e[96:240].sum() / direct + 1e-24)
        tail_db = 10.0 * np.log10(e[1300:].sum() / direct + 1e-24)
        results["binaural"][MODE_NAMES[MODE_DOLBY]][f"er_{sname}_db"] = round(float(er_db), 2)
        print(f"  {sname:10s}: {er_db:+.2f} dB (target -26..-20), before them {gap_db:+.1f} dB, after them {tail_db:+.1f} dB")
        if not -26.0 <= er_db <= -20.0:
            failures.append(f"Reflections {sname}: {er_db:.2f} dB outside [-26, -20] dB")
        if gap_db > -35.0 or tail_db > -60.0:
            failures.append(f"Reflections {sname}: energy outside 5-25 ms ({gap_db:.1f}, {tail_db:.1f} dB)")

    # 5. Diffuse-field decorrelation (500 Hz - 4 kHz)
    print("\n[5] Externalization / Diffuse-Field Decorrelation (500 Hz - 4 kHz):")
    for m in [MODE_OFF, MODE_CROSSFEED, MODE_APPLE, MODE_DOLBY]:
        name = MODE_NAMES[m]
        buf = new_state(lib, m)
        out = process_signal(lib, buf, signals["uncorr_pink"])
        iacc = band_iacc(out, 500.0, 4000.0)
        results["diffuse_iacc"][name] = round(iacc, 4)
        print(f"  {name:9s}: IACC(500-4k Hz) = {iacc:.4f}")

    # 6. 10-second soak stability test
    print("\n[6] 10-Second Soak Stability Check:")
    soak_n = int(FS * 10.0)
    soak_in = np.stack([make_pink(soak_n, seed=11), make_pink(soak_n, seed=12)], axis=1)
    for m in [MODE_APPLE, MODE_DOLBY]:
        name = MODE_NAMES[m]
        buf = new_state(lib, m)
        soak_out = process_signal(lib, buf, soak_in, skip_xfade=True)
        max_abs = float(np.max(np.abs(soak_out)))
        finite = bool(np.all(np.isfinite(soak_out)))
        print(f"  {name:9s}: finite={finite}, max|y|={max_abs:.4f}")
        if not finite or max_abs > 2.5:
            failures.append(f"Soak {name}: finite={finite}, max={max_abs}")

    # 7. Hypothesis property-based fuzzing
    print("\n[7] Hypothesis Property Fuzzing (bounded finite output & param clamping):")
    bad_float = st.one_of(
        st.floats(min_value=-2.0, max_value=3.0),
        st.just(float("nan")),
        st.just(float("inf")),
        st.just(float("-inf")),
    )
    cf_float = st.one_of(
        st.floats(min_value=-40.0, max_value=10.0),
        st.just(float("nan")),
        st.just(float("inf")),
        st.just(float("-inf")),
    )
    @settings(max_examples=40, deadline=None)
    @given(
        mode=st.integers(min_value=0, max_value=3),
        width=bad_float,
        room_mix=bad_float,
        cf_db=cf_float,
        amp=st.floats(min_value=0.0, max_value=1.0),
        frames=st.sampled_from([1, 16, 32, 64, 128]),
        seed=st.integers(min_value=0, max_value=10000),
    )
    def prop_bounded_finite(mode, width, room_mix, cf_db, amp, frames, seed):
        buf = new_state(lib, mode, width=width, room_mix=room_mix, crossfeed_db=cf_db)
        rng = np.random.default_rng(seed)
        x = (rng.uniform(-1.0, 1.0, (frames * 4, 2)) * amp).astype(np.float32)
        y = process_signal(lib, buf, x, block_size=frames, skip_xfade=False)
        assert np.all(np.isfinite(y)), "non-finite output in Hypothesis fuzz"
        assert np.max(np.abs(y)) < 4.0, f"unbounded output {np.max(np.abs(y))}"

    prop_bounded_finite()
    print("  PASS: 40 randomized Hypothesis examples (incl. NaN/Inf params)")

    with open(METRICS_PATH, "w") as f:
        json.dump(results, f, indent=2)

    if failures:
        print("\nFAILURES:")
        for fl in failures:
            print("  -", fl)
        sys.exit(1)
    print(f"\nALL PSYCHOACOUSTIC & HYPOTHESIS CHECKS PASSED -> {METRICS_PATH}")


if __name__ == "__main__":
    main()
