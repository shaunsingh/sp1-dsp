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


def check_bands(name, preamp, bands, f):
    """a lean, broad preset: free slots for personal bands, nothing narrow where ears differ"""
    kinds = {'LOW_SHELF': 2, 'PEAKING': 1, 'HIGH_SHELF': 3}
    z = np.exp(-2j * np.pi * f / FS)
    each = []
    for kind, hz, db_gain, q in bands:
        s = rbj_f64(kinds[kind], hz, db_gain, q)
        each.append(20 * np.log10(abs((s[:3] @ [z**0, z, z**2]) / (s[3:] @ [z**0, z, z**2]))))
        assert hz < 1000 or hz > 5500 or q <= 2.2
        assert hz <= 5500 or kind == 'HIGH_SHELF' and q <= .7071
        assert kind != 'LOW_SHELF' or q <= .707
        assert kind != 'PEAKING' or hz <= 4650
    shelves = [(hz, db_gain) for kind, hz, db_gain, _ in bands if kind == 'HIGH_SHELF']
    assert len(shelves) == 1 and 5500 <= shelves[0][0] <= 7500 and abs(shelves[0][1] + 4.3) <= .02
    db = sum(each)
    # half of what bands of opposite sign take from each other
    cancel = ((np.abs(each).sum(axis=0) - abs(db)) / 2)[f < 2000].max()
    ratio = sum(abs(b[2]) for b in bands) / np.ptp(db)
    print(name, f'{len(bands)}/10 bands', 'sum gain / swing', round(ratio, 3), 'cancelled < 2k', round(cancel, 2))
    assert preamp == -4 and len(bands) <= 8 and ratio <= 1.85 and cancel <= .36
    return db + preamp


def check():
    root = Path(__file__).resolve().parents[1]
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
        # a treble cut takes more from pink noise than from speech
        assert max(map(abs, errors)) <= (1.25 if kind == 'pink' else .55)
        assert kind == 'pink' or np.abs(errors - np.mean(errors)).max() <= .35
    table = np.genfromtxt(root / 'verify/response.csv', delimiter=',', names=True)
    f = table['hz']
    mid = (f >= 300) & (f <= 1000)
    dip = abs(f - 3200).argmin()
    peak = abs(f - 7100).argmin()
    scoop = abs(f - 1200).argmin()
    treble = (f >= 6000) & (f <= 16000)
    for i, preset in enumerate(parse_sp_fnl(root / 'sp.fnl'), 1):
        db = gain(run, i - 1, f)
        f64 = abs(db - check_bands(*preset, f)).max()
        after = table['zone'] + db - db[mid].mean()
        error = after - table[f'target{i}']
        # the fit follows the rig up to 6 khz, its 7 khz peak moves from head to head
        rms = np.mean(error[f <= 6000] ** 2) ** .5
        cut = (db - preset[1])[treble].mean()
        print(i, 'peak dB', round(db.max(), 3), 'shape RMSE < 6k', round(rms, 3), '< 8k', round(np.mean(error[f < 8000] ** 2) ** .5, 3),
              '3.2k', round(error[dip], 2), '1.2k', round(error[scoop], 2), '7.1k', round(error[peak], 2), '6-16k EQ', round(cut, 2), 'f32 - f64', f'{f64:.5f}')
        assert db.max() < -.5 and rms <= .75 and abs(error[dip]) <= .83 and f64 < .01
        # the shelf reaches 7 khz, and neither the level match nor the shelf bends what lies below it
        assert error[peak] <= (3 if i == 2 else 4.35) and -3.75 <= cut <= -2.3
        assert error[scoop] > -.8 and (db - preset[1])[(f > 4000) & (f < 6000)].max() <= 2.2
        assert np.max(abs(after - table[f'after{i}'])) < .001
    if len(sys.argv) > 1:
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 2, figsize=(12, 7), sharex=True, sharey=True)
        for i, (ax, name) in enumerate(zip(axes.flat, ['IEF Neutral 2023', 'Harman OE 2018', 'Over-ear −1 dB/oct', 'Over-ear Crinacle Meta Preference']), 1):
            ax.semilogx(f, table['zone'], color='0.7', label='Zone')
            ax.semilogx(f, table[f'target{i}'], '--', label='target')
            ax.semilogx(f, table[f'after{i}'], label='EQ')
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
