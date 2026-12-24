import os
import ctypes as ct
from pathlib import Path
import sys
import tempfile
import subprocess

import numpy as np
from scipy.signal import sosfilt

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


def check():
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR')) as tmp:
        subprocess.run([sys.executable, 'verify/presets.py', str(root / 'sp.fnl'), str(Path(tmp) / 'testpresets.h')], cwd=root, check=True)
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

    t = np.arange(2 * FS) / FS
    sine = np.column_stack([np.sin(2 * np.pi * 1000 * t), np.zeros_like(t)])
    assert abs(level(sine) + 3) < .05
    assert abs(level(np.vstack((sine, sine * .01, sine))) - level(sine)) < .5
    for seed, kind in enumerate(('pink', 'iec', 'ltass')):
        x = reference(seed, kind)
        bypass = level(run(-1, x))
        errors = [level(run(i, x)) - bypass for i in range(4)]
        print(kind, seed, 'bypass LUFS', round(bypass, 4), 'differences LU', np.round(errors, 4))
        assert max(map(abs, errors)) <= .25
    impulse = np.zeros((65536, 2))
    impulse[0] = .5
    freq = np.fft.rfftfreq(len(impulse), 1 / FS)
    table = np.genfromtxt(root / 'verify/response.csv', delimiter=',', names=True)
    f = table['hz']
    mid = (f >= 300) & (f <= 1000)
    for i in range(4):
        db = 20 * np.log10(abs(np.fft.rfft(run(i, impulse)[:, 0])) / .5)
        shape = np.interp(f, freq, db)
        after = table['zone'] + shape - shape[mid].mean()
        rms = np.mean((after - table[f'target{i+1}'])[f < 8000] ** 2) ** .5
        print(i+1, 'peak dB', round(db.max(), 3), 'shape RMSE', round(rms, 3))
        assert db.max() < -.5 and rms < 1.5
        assert np.max(abs(after - table[f'after{i+1}'])) < .12
    if len(sys.argv) > 1:
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 2, figsize=(12, 7), sharex=True, sharey=True)
        for i, (ax, name) in enumerate(zip(axes.flat, ['IEF Neutral 2023', 'Harman OE 2018', 'JM-1 −1 dB/oct', 'IEF Preference 2025']), 1):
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
