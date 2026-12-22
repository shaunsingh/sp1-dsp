"""Explore ISO 226:2023 vs 2003 contours and fit 2- vs 3-biquad cascades."""
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import minimize

FS = 48000.0

# Exact ISO 226:2023 Table 1 (29 ISO 266 preferred 1/3-octave frequencies)
ISO_FREQS = np.array([
    20.0, 25.0, 31.5, 40.0, 50.0, 63.0, 80.0, 100.0, 125.0, 160.0,
    200.0, 250.0, 315.0, 400.0, 500.0, 630.0, 800.0, 1000.0, 1250.0, 1600.0,
    2000.0, 2500.0, 3150.0, 4000.0, 5000.0, 6300.0, 8000.0, 10000.0, 12500.0
], dtype=np.float64)

ISO2023_ALPHA = np.array([
    0.635, 0.602, 0.569, 0.537, 0.509, 0.482, 0.456, 0.433, 0.412, 0.391,
    0.373, 0.357, 0.343, 0.330, 0.320, 0.311, 0.303, 0.300, 0.295, 0.292,
    0.290, 0.290, 0.289, 0.289, 0.289, 0.293, 0.303, 0.323, 0.354
], dtype=np.float64)

ISO2023_LU = np.array([
    -31.5, -27.2, -23.1, -19.3, -16.1, -13.1, -10.4, -8.2, -6.3, -4.6,
    -3.2, -2.1, -1.2, -0.5, 0.0, 0.4, 0.5, 0.0, -2.7, -4.2,
    -1.2, 1.4, 2.3, 1.0, -2.3, -7.2, -11.2, -10.9, -3.5
], dtype=np.float64)

ISO2023_TF = np.array([
    78.1, 68.7, 59.5, 51.1, 44.0, 37.5, 31.5, 26.5, 22.1, 17.9,
    14.4, 11.4, 8.6, 6.2, 4.4, 3.0, 2.2, 2.4, 3.5, 1.7,
    -1.3, -4.2, -6.0, -5.4, -1.5, 6.0, 12.6, 13.9, 12.3
], dtype=np.float64)

# ISO 226:2003 Table 1 for cross-check
ISO2003_ALPHA = np.array([
    0.532, 0.506, 0.480, 0.455, 0.432, 0.409, 0.387, 0.367, 0.349, 0.330,
    0.315, 0.301, 0.288, 0.276, 0.267, 0.259, 0.253, 0.250, 0.246, 0.244,
    0.243, 0.243, 0.243, 0.242, 0.242, 0.245, 0.254, 0.271, 0.301
], dtype=np.float64)

ISO2003_LU = np.array([
    -31.6, -27.2, -23.0, -19.1, -15.9, -13.0, -10.3, -8.1, -6.2, -4.5,
    -3.1, -2.0, -1.1, -0.4, 0.0, 0.3, 0.5, 0.0, -2.7, -4.1,
    -1.0, 1.7, 2.5, 1.2, -2.1, -7.1, -11.2, -10.7, -3.1
], dtype=np.float64)

ISO2003_TF = np.array([
    78.5, 68.7, 59.5, 51.1, 44.0, 37.5, 31.5, 26.5, 22.1, 17.9,
    14.4, 11.4, 8.6, 6.2, 4.4, 3.0, 2.2, 2.4, 3.5, 1.7,
    -1.3, -4.2, -6.0, -5.4, -1.5, 6.0, 12.6, 13.9, 12.3
], dtype=np.float64)


def iso226_2023_spl(freqs, phon):
    logf = np.log10(ISO_FREQS)
    af = PchipInterpolator(logf, ISO2023_ALPHA, extrapolate=False)(np.log10(np.clip(freqs, 20.0, 12500.0)))
    lu = PchipInterpolator(logf, ISO2023_LU, extrapolate=False)(np.log10(np.clip(freqs, 20.0, 12500.0)))
    tf = PchipInterpolator(logf, ISO2023_TF, extrapolate=False)(np.log10(np.clip(freqs, 20.0, 12500.0)))
    alpha_r = 0.30
    t_r = 2.4
    term = ((4e-10) ** (alpha_r - af)) * (10.0 ** (alpha_r * phon / 10.0) - 10.0 ** (alpha_r * t_r / 10.0))
    a_f = term + 10.0 ** (af * (tf + lu) / 10.0)
    return (10.0 / af) * np.log10(a_f) - lu


def iso226_2003_spl(freqs, phon):
    logf = np.log10(ISO_FREQS)
    af = PchipInterpolator(logf, ISO2003_ALPHA, extrapolate=False)(np.log10(np.clip(freqs, 20.0, 12500.0)))
    lu = PchipInterpolator(logf, ISO2003_LU, extrapolate=False)(np.log10(np.clip(freqs, 20.0, 12500.0)))
    tf = PchipInterpolator(logf, ISO2003_TF, extrapolate=False)(np.log10(np.clip(freqs, 20.0, 12500.0)))
    a_f = 4.47e-3 * (10.0 ** (0.025 * phon) - 1.15) + (0.4 * 10.0 ** ((tf + lu) / 10.0 - 9.0)) ** af
    return (10.0 / af) * np.log10(a_f) - lu + 94.0


def diff_target(freqs, vol_db, ref_phon=80.0):
    ln = ref_phon + vol_db
    l_cur = iso226_2023_spl(freqs, ln) - iso226_2023_spl(np.array([1000.0]), ln)[0]
    l_ref = iso226_2023_spl(freqs, ref_phon) - iso226_2023_spl(np.array([1000.0]), ref_phon)[0]
    return l_cur - l_ref


def rbj_lowshelf(fc, gain_db, Q, fs=FS):
    A = 10.0 ** (gain_db / 40.0)
    w0 = 2.0 * np.pi * fc / fs
    cw, sw = np.cos(w0), np.sin(w0)
    alpha = sw / (2.0 * Q)
    sa = 2.0 * np.sqrt(A) * alpha
    b0 = A * ((A + 1.0) - (A - 1.0) * cw + sa)
    b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cw)
    b2 = A * ((A + 1.0) - (A - 1.0) * cw - sa)
    a0 = (A + 1.0) + (A - 1.0) * cw + sa
    a1 = -2.0 * ((A - 1.0) + (A + 1.0) * cw)
    a2 = (A + 1.0) + (A - 1.0) * cw - sa
    return np.array([b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0])


def rbj_highshelf(fc, gain_db, Q, fs=FS):
    A = 10.0 ** (gain_db / 40.0)
    w0 = 2.0 * np.pi * fc / fs
    cw, sw = np.cos(w0), np.sin(w0)
    alpha = sw / (2.0 * Q)
    sa = 2.0 * np.sqrt(A) * alpha
    b0 = A * ((A + 1.0) + (A - 1.0) * cw + sa)
    b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * cw)
    b2 = A * ((A + 1.0) + (A - 1.0) * cw - sa)
    a0 = (A + 1.0) - (A - 1.0) * cw + sa
    a1 = 2.0 * ((A - 1.0) - (A + 1.0) * cw)
    a2 = (A + 1.0) - (A - 1.0) * cw - sa
    return np.array([b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0])


def rbj_peaking(fc, gain_db, Q, fs=FS):
    A = 10.0 ** (gain_db / 40.0)
    w0 = 2.0 * np.pi * fc / fs
    cw, sw = np.cos(w0), np.sin(w0)
    alpha = sw / (2.0 * Q)
    b0 = 1.0 + alpha * A
    b1 = -2.0 * cw
    b2 = 1.0 - alpha * A
    a0 = 1.0 + alpha / A
    a1 = -2.0 * cw
    a2 = 1.0 - alpha / A
    return np.array([b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0])


def cascade_mag_db(sections, freqs, fs=FS):
    z = np.exp(-1j * 2.0 * np.pi * freqs / fs)
    H = np.ones_like(z, dtype=np.complex128)
    for b0, b1, b2, a1, a2 in sections:
        H *= (b0 + b1 * z + b2 * z * z) / (1.0 + a1 * z + a2 * z * z)
    return 20.0 * np.log10(np.maximum(np.abs(H), 1e-12))


# 1. Cross-check 2023 vs 2003
max_diff = 0.0
for phon in range(20, 91, 10):
    d = np.max(np.abs(iso226_2023_spl(ISO_FREQS, phon) - iso226_2003_spl(ISO_FREQS, phon)))
    max_diff = max(max_diff, d)
print(f"ISO 226:2023 vs 2003 max |diff| (20-90 phon): {max_diff:.3f} dB")
for p in [40, 60, 80]:
    print(f"  1 kHz @ {p} phon: 2023={iso226_2023_spl(np.array([1000.0]), p)[0]:.4f}, 2003={iso226_2003_spl(np.array([1000.0]), p)[0]:.4f}")

# 2. Target values at key volumes
freqs = np.geomspace(30.0, 16000.0, 400)
vols = [-5, -10, -15, -20, -25, -30, -35, -40]
print("\nISO 226:2023 differential targets (ref=80 phon, norm 1 kHz = 0 dB):")
for v in vols:
    t = diff_target(freqs, v, 80.0)
    print(f"  V={v:3d} dB: 20Hz={diff_target(np.array([20.0]),v)[0]:+5.2f}  30Hz={t[0]:+5.2f}  63Hz={diff_target(np.array([63.0]),v)[0]:+5.2f}  250Hz={diff_target(np.array([250.0]),v)[0]:+5.2f}  1k={diff_target(np.array([1000.0]),v)[0]:+5.2f}  4k={diff_target(np.array([4000.0]),v)[0]:+5.2f}  10k={diff_target(np.array([10000.0]),v)[0]:+5.2f}  12.5k={diff_target(np.array([12500.0]),v)[0]:+5.2f}")

# 3. Fit 2-biquad (LS + HS) free
print("\n=== 2-Biquad (Low-Shelf + High-Shelf) free fit ===")
for v in [-5, -10, -15, -20, -25, -30]:
    t = diff_target(freqs, v, 80.0)
    def loss2(p):
        f1, g1, q1, f2, g2, q2 = p
        s = [rbj_lowshelf(f1, g1, q1), rbj_highshelf(f2, g2, q2)]
        m = cascade_mag_db(s, freqs)
        m -= cascade_mag_db(s, np.array([1000.0]))[0]
        return np.sqrt(np.mean((m - t) ** 2))
    res = minimize(loss2, [100.0, -0.5 * v, 0.45, 7000.0, -0.18 * v, 0.7],
                   bounds=[(30, 500), (0, 20), (0.25, 1.5), (2000, 16000), (0, 12), (0.25, 1.5)])
    print(f"  V={v:3d} dB: RMSE={res.fun:.4f} dB | LS({res.x[0]:.1f}Hz, {res.x[1]:+.2f}dB, Q={res.x[2]:.3f}) HS({res.x[3]:.0f}Hz, {res.x[4]:+.2f}dB, Q={res.x[5]:.3f})")

# 4. Fit 3-biquad (LS + Peak + HS) free
print("\n=== 3-Biquad (Low-Shelf + Peaking + High-Shelf) free fit ===")
for v in [-5, -10, -15, -20, -25, -30]:
    t = diff_target(freqs, v, 80.0)
    def loss3(p):
        f1, g1, q1, f2, g2, q2, f3, g3, q3 = p
        s = [rbj_lowshelf(f1, g1, q1), rbj_peaking(f2, g2, q2), rbj_highshelf(f3, g3, q3)]
        m = cascade_mag_db(s, freqs)
        m -= cascade_mag_db(s, np.array([1000.0]))[0]
        return np.sqrt(np.mean((m - t) ** 2))
    res = minimize(loss3, [85.0, -0.45 * v, 0.5, 320.0, -0.05 * v, 0.6, 8500.0, -0.18 * v, 0.7],
                   bounds=[(30, 250), (0, 20), (0.25, 1.5), (150, 2500), (-6, 6), (0.25, 2.0), (2500, 16000), (0, 12), (0.25, 1.5)])
    print(f"  V={v:3d} dB: RMSE={res.fun:.4f} dB | LS({res.x[0]:.1f}Hz, {res.x[1]:+.2f}dB, Q={res.x[2]:.3f}) PK({res.x[3]:.0f}Hz, {res.x[4]:+.2f}dB, Q={res.x[5]:.3f}) HS({res.x[6]:.0f}Hz, {res.x[7]:+.2f}dB, Q={res.x[8]:.3f})")

# 5. Fit 2-biquad with FIXED (fc, Q) across all V — simplest possible interpolation!
print("\n=== 2-Biquad FIXED (fc, Q) ===")
def global_loss2_fixed(p):
    f1, q1, f2, q2 = p
    errs = []
    for v in [-5, -10, -15, -20, -25, -30]:
        t = diff_target(freqs, v, 80.0)
        def lg(g):
            s = [rbj_lowshelf(f1, g[0], q1), rbj_highshelf(f2, g[1], q2)]
            m = cascade_mag_db(s, freqs)
            m -= cascade_mag_db(s, np.array([1000.0]))[0]
            return np.mean((m - t) ** 2)
        r = minimize(lg, [-0.5 * v, -0.18 * v], bounds=[(0, 20), (0, 12)])
        errs.append(np.sqrt(r.fun))
    return np.max(errs)

rfix2 = minimize(global_loss2_fixed, [110.0, 0.45, 7500.0, 0.70],
                 bounds=[(40, 250), (0.25, 1.2), (3000, 14000), (0.3, 1.2)], method="Nelder-Mead")
f1, q1, f2, q2 = rfix2.x
print(f"Best fixed 2-biquad: LS({f1:.1f}Hz, Q={q1:.3f}) HS({f2:.0f}Hz, Q={q2:.3f}) max RMSE={rfix2.fun:.4f} dB")
for v in [-5, -10, -15, -20, -25, -30]:
    t = diff_target(freqs, v, 80.0)
    def lg(g):
        s = [rbj_lowshelf(f1, g[0], q1), rbj_highshelf(f2, g[1], q2)]
        m = cascade_mag_db(s, freqs)
        m -= cascade_mag_db(s, np.array([1000.0]))[0]
        return np.sqrt(np.mean((m - t) ** 2))
    r = minimize(lg, [-0.5 * v, -0.18 * v], bounds=[(0, 20), (0, 12)])
    print(f"  V={v:3d} dB: RMSE={r.fun:.4f} dB | g_ls={r.x[0]:+.2f} dB, g_hs={r.x[1]:+.2f} dB")
