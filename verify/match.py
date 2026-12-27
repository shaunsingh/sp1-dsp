import os
import ctypes as ct
from pathlib import Path
import sys
import tempfile
import subprocess

import numpy as np
from scipy.signal import sosfilt

from oracle import rbj_f64
from presets import parse_sp_fnl

FS = 48000
K = [[1.53512485958697, -2.69169618940638, 1.19839281085285, 1, -1.69065929318241, .73248077421585],
     [1, -2, 1, 1, -1.99004745483398, .99007225036621]]


def level(stereo):
    power = (sosfilt(K, stereo, axis=0) ** 2).sum(axis=1)
    blocks = np.lib.stride_tricks.sliding_window_view(power, 19200)[::4800].mean(axis=1)
    absolute = blocks[blocks > 10 ** ((-70 + .691) / 10)]
    if not len(absolute):
        return -np.inf
    gated = absolute[absolute > absolute.mean() / 10]
    return -.691 + 10 * np.log10(gated.mean())


def spectrum(f, kind):
    hz = np.maximum(f, 1)
    if kind == 'ltass':
        # long term speech, one-third octave band levels to spectral density
        bands = [47.8, 53.5, 56.8, 60.2, 60.3, 59, 62.1, 62.1, 60.5, 56.8, 53.7,
                 53, 52, 48.7, 48.1, 46.8, 45.6, 44.5, 44.3, 43.8, 43.1, 43.1]
        db = np.interp(3 * np.log2(hz / 63), np.arange(len(bands)), bands)
        return np.where((f >= 63) & (f <= 8000), 10 ** (db / 10) / hz, 0)
    pink = np.where((f >= 20) & (f <= 20000), 1 / hz, 0)
    if kind == 'iec':
        return pink / ((1 + (40 / hz)**4) * (1 + (hz / 5000)**4))
    return pink


def reference(seed, kind='pink'):
    rng = np.random.default_rng(seed)
    n = 6 * FS
    f = np.fft.rfftfreq(n, 1 / FS)
    scale = spectrum(f, kind) ** .5
    phase = rng.uniform(0, 2 * np.pi, (len(f), 2))
    x = np.fft.irfft(scale[:, None] * np.exp(1j * phase), axis=0)
    return x * (.06 / x.std())


def compiled(presets):
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR')) as tmp:
        subprocess.run([sys.executable, 'verify/presets.py', str(presets), str(Path(tmp) / 'testpresets.h')], cwd=root, check=True)
        path = Path(tmp) / 'controls.so'
        subprocess.run([os.environ.get('CC', 'clang'), '-O2', '-ffp-contract=off', '-shared', '-fPIC', '-Idsp', f'-I{tmp}', 'verify/controls.c', 'dsp/peq.c', 'dsp/ahead.c', 'dsp/spatial.c', 'dsp/loudness.c', '-lm', '-o', path], cwd=root, check=True)
        lib = ct.CDLL(str(path))
    process = lib.render
    process.argtypes = [ct.c_int, ct.c_void_p, ct.c_void_p, ct.c_size_t]
    process.restype = None

    def run(slot, x):
        inp = np.ascontiguousarray(x, dtype=np.float32)
        out = np.empty_like(inp)
        process(slot, inp.ctypes.data, out.ctypes.data, len(inp))
        return out.astype(float)

    return run


def gain(run, slot, hz):
    impulse = np.zeros((65536, 2))
    impulse[0] = .5
    out = run(slot, impulse)[:, 0]
    n = np.arange(len(out))
    return 20 * np.log10([abs(out @ np.exp(-2j * np.pi * w / FS * n)) / .5 for w in hz])


def eval_bands(bands, f):
    kinds = {'LOW_SHELF': 2, 'PEAKING': 1, 'HIGH_SHELF': 3}
    z = np.exp(-2j * np.pi * f / FS)
    each = []
    for kind, hz, db_gain, q in bands:
        s = rbj_f64(kinds[kind], hz, db_gain, q)
        each.append(20 * np.log10(abs((s[:3] @ [z**0, z, z**2]) / (s[3:] @ [z**0, z, z**2]))))
    return each, sum(each)


def check_bands(name, preamp, bands, f):
    """slots 0-1: lean, broad GRAS-fitted presets unchanged from v4.1"""
    each, db = eval_bands(bands, f)
    for kind, hz, _db_gain, q in bands:
        assert hz < 1000 or hz > 5500 or q <= 2.2
        assert hz <= 5500 or kind == 'HIGH_SHELF' and q <= .7071
        assert kind != 'LOW_SHELF' or q <= .707
        assert kind != 'PEAKING' or hz <= 4650
    shelves = [(hz, db_gain) for kind, hz, db_gain, _ in bands if kind == 'HIGH_SHELF']
    assert len(shelves) == 1 and 5500 <= shelves[0][0] <= 7500 and abs(shelves[0][1] + 4.3) <= .02
    # half of what bands of opposite sign take from each other
    cancel = ((np.abs(each).sum(axis=0) - abs(db)) / 2)[f < 2000].max()
    ratio = sum(abs(b[2]) for b in bands) / np.ptp(db)
    print(name, f'{len(bands)}/10 bands', 'sum gain / swing', round(ratio, 3), 'cancelled < 2k', round(cancel, 2))
    assert preamp == -4 and len(bands) <= 8 and ratio <= 1.85 and cancel <= .36
    return db + preamp


def check_refined_bands(name, preamp, bands, f):
    """slots 2-3: dual-rig 1:1 daybreak match (10 bands) and evolved over-ear meta preference"""
    each, db = eval_bands(bands, f)
    df_oct = np.diff(np.log2(f))
    slopes = np.abs(np.diff(db) / df_oct)
    shelves = [(hz, db_gain, q) for kind, hz, db_gain, q in bands if kind == 'HIGH_SHELF']
    assert len(shelves) == 1 and shelves[0][2] <= .7071
    for kind, hz, _db_gain, q in bands:
        assert kind not in ('LOW_SHELF', 'HIGH_SHELF') or q <= .7071
    cancel = ((np.abs(each).sum(axis=0) - abs(db)) / 2)[f < 2000].max()
    if name == 'dyson-daybreak':
        assert preamp == -6 and len(bands) == 10
        assert 5600 <= shelves[0][0] <= 8500
        assert all(q <= 3.5 for kind, _, _, q in bands if kind == 'PEAKING')
        # separated peaking windows, no > 16 db/oct fighting whip-saws across 20..16 khz
        pks = sorted(hz for kind, hz, _, _ in bands if kind == 'PEAKING')
        assert all(b / a >= 1.2 for a, b in zip(pks, pks[1:]))
        sl_all = slopes[(f[:-1] >= 20) & (f[1:] <= 16000)].max()
        assert sl_all <= 16.0 and cancel <= .36
        print(name, f'{len(bands)}/10 bands', 'peak EQ', round(db.max(), 2),
              'max slope', round(sl_all, 2), 'cancelled < 2k', round(cancel, 2))
    elif name == 'dyson-preference':
        assert preamp == -4 and len(bands) == 5
        assert 8000 <= shelves[-1][0] <= 8600 and -3.1 <= shelves[-1][1] <= -2.9
        ls = [(hz, g, q) for kind, hz, g, q in bands if kind == 'LOW_SHELF']
        assert len(ls) == 1 and 35 <= ls[0][0] <= 45 and 1.1 <= ls[0][1] <= 1.4 and ls[0][2] <= .7071
        deess = [(hz, g, q) for kind, hz, g, q in bands if kind == 'PEAKING' and 7300 <= hz <= 7600]
        assert len(deess) == 1 and -4.5 <= deess[0][1] <= -4.1 and 1.7 <= deess[0][2] <= 2.1
        fill = [(hz, g, q) for kind, hz, g, q in bands if kind == 'PEAKING' and 4500 <= hz <= 4900]
        assert len(fill) == 1 and 0.75 <= fill[0][1] <= 1.1 and 1.6 <= fill[0][2] <= 1.85
        assert all(hz <= 6000 or q <= 2.1 for _, hz, _, q in bands)
        assert all(2.0 <= g <= 2.45 for _, hz, g, _ in bands if 2800 <= hz <= 3200)
        flat_mid = float(np.abs(db[(f >= 200) & (f <= 500)]).max())
        assert flat_mid <= 0.10
        assert db.max() <= 3.4
        sl_hi = slopes[(f[:-1] >= 4500) & (f[1:] <= 9000)].max()
        assert sl_hi <= 12.0 and cancel <= .36
        print(name, f'{len(bands)}/10 bands', 'peak EQ', round(db.max(), 2),
              '200-500 max', round(flat_mid, 4), '4.5-9k slope', round(sl_hi, 2), 'cancelled < 2k', round(cancel, 2))
    else:
        raise AssertionError(f'unexpected preset {name}')
    return db + preamp


def check():
    root = Path(__file__).resolve().parents[1]
    presets = parse_sp_fnl(root / 'sp.fnl')
    assert [p[0] for p in presets] == ['dyson-neutral', 'dyson-harman', 'dyson-daybreak', 'dyson-preference']
    run = compiled(root / 'sp.fnl')
    t = np.arange(2 * FS) / FS
    sine = np.column_stack([np.sin(2 * np.pi * 1000 * t), np.zeros_like(t)])
    assert abs(level(sine) + 3) < .05
    assert abs(level(np.vstack((sine, sine * .01, sine))) - level(sine)) < .5
    for seed, kind in enumerate(('pink', 'iec', 'ltass')):
        x = reference(seed, kind)
        bypass = level(run(-1, x))
        errors = [level(run(i, x)) - bypass for i in range(4)]
        print(kind, seed, 'bypass LUFS', round(bypass, 4), 'differences LU', np.round(errors, 4))
        # a treble cut takes more from pink noise than from speech; slots 0-2 stay tight on iec
        limit = 1.25 if kind == 'pink' else (.95 if kind == 'iec' else .80)
        assert max(map(abs, errors)) <= limit
        if kind == 'iec':
            assert max(map(abs, errors[:3])) <= .55
        if kind != 'pink':
            assert max(map(abs, errors[:2])) <= .55 and abs(errors[0] - errors[1]) <= .45
            assert max(errors) - min(errors) <= .85
    table = np.genfromtxt(root / 'verify/response.csv', delimiter=',', names=True)
    f = table['hz']
    mid = (f >= 300) & (f <= 1000)
    dip = abs(f - 3200).argmin()
    peak = abs(f - 7100).argmin()
    scoop = abs(f - 1200).argmin()
    treble = (f >= 6000) & (f <= 16000)
    afters = []
    for i, preset in enumerate(presets, 1):
        db = gain(run, i - 1, f)
        ref = check_bands(*preset, f) if i <= 2 else check_refined_bands(*preset, f)
        f64 = abs(db - ref).max()
        after = table['zone'] + db - db[mid].mean()
        afters.append(after)
        cut = (db - preset[1])[treble].mean()
        if i <= 2:
            error = after - table[f'target{i}']
            # the fit follows the rig up to 6 khz, its 7 khz peak moves from head to head
            rms = np.mean(error[f <= 6000] ** 2) ** .5
            print(i, 'peak dB', round(db.max(), 3), 'shape RMSE < 6k', round(rms, 3), '< 8k', round(np.mean(error[f < 8000] ** 2) ** .5, 3),
                  '3.2k', round(error[dip], 2), '1.2k', round(error[scoop], 2), '7.1k', round(error[peak], 2), '6-16k EQ', round(cut, 2), 'f32 - f64', f'{f64:.5f}')
            assert db.max() < -.5 and rms <= .75 and abs(error[dip]) <= .83 and f64 < .01
            # the shelf reaches 7 khz, and neither the level match nor the shelf bends what lies below it
            assert error[peak] <= (3 if i == 2 else 4.35) and -3.75 <= cut <= -2.3
            assert error[scoop] > -.8 and (db - preset[1])[(f > 4000) & (f < 6000)].max() <= 2.2
            assert np.max(abs(after - table[f'after{i}'])) < .001
        elif i == 3:
            eq_shape = db - db[mid].mean()
            s2_norm = eq_shape
            ear = eq_shape[abs(f - 3000).argmin()]
            hi_cut = eq_shape[(f >= 7000) & (f <= 9000)].mean()
            print(i, 'peak dB', round(db.max(), 3), '3.0k EQ', round(ear, 2), '7-9k EQ', round(hi_cut, 2),
                  '6-16k EQ', round(cut, 2), 'f32 - f64', f'{f64:.5f}')
            assert db.max() <= -.5 and f64 < .02
            assert 2.5 <= ear <= 6.0 and -9.0 <= hi_cut <= -4.5
        else:
            raw = db - preset[1]
            s3_norm = db - db[mid].mean()
            p3k = raw[abs(f - 3000).argmin()]
            p485k = raw[abs(f - 4850).argmin()]
            air = raw[(f >= 10000) & (f <= 16000)].mean()
            flat_mid = float(np.abs(raw[(f >= 200) & (f <= 500)]).max())
            d68, d70, d71 = [float(s3_norm[abs(f - hz).argmin()] - s2_norm[abs(f - hz).argmin()]) for hz in (6800, 7000, 7100)]
            f64_40 = abs(db - ref)[f >= 40].max()
            print(i, 'peak dB', round(db.max(), 3), '200-500 max', round(flat_mid, 4), '3.0k EQ', round(p3k, 2),
                  '4.85k EQ', round(p485k, 2), '10-16k EQ', round(air, 2),
                  'vs s2 (6.8/7.0/7.1k)', f'{d68:+.4f}/{d70:+.4f}/{d71:+.4f}',
                  'f32 - f64', f'{f64:.5f} (>=40Hz {f64_40:.5f})')
            # 40 hz low shelf rounds by ~0.0275 db at 20 hz in float32 df2t, stays < 0.01 db from 40 hz up
            assert db.max() <= -.6 and f64 < .03 and f64_40 < .02
            assert flat_mid <= .10
            assert 2.0 <= p3k <= 2.5 and .40 <= p485k <= .65
            assert -3.5 <= air <= -2.9 and abs(d70) <= .05
    if len(sys.argv) > 1:
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 2, figsize=(12, 7), sharex=True, sharey=True)
        for i, (ax, name) in enumerate(zip(axes.flat, ['IEF Neutral 2023', 'Harman OE 2018', 'CrinEar Daybreak 1:1', 'Over-ear Meta Preference']), 1):
            ax.semilogx(f, table['zone'], color='0.7', label='Zone')
            ax.semilogx(f, table[f'target{min(i, 4)}'], '--', label='target')
            ax.semilogx(f, afters[i - 1], label='EQ')
            ax.axvspan(8000, 20000, color='gray', alpha=.14)
            ax.set_title(name)
            ax.grid(alpha=.3)
        axes[0, 0].legend()
        fig.supxlabel('Hz · shaded: uncertain fit')
        fig.supylabel('GRAS relative dB · 300–1000 Hz mean removed')
        fig.tight_layout()
        fig.savefig(sys.argv[1])


if __name__ == '__main__':
    check()
