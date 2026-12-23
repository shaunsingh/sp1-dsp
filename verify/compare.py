"""Compare matched-stimulus stereo WAVs or a pair of binaural impulse responses."""
import argparse
import hashlib
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import correlate, fftconvolve, welch

from match import FS, level, reference


def read(path):
    fs, x = wavfile.read(path)
    if fs != FS or x.ndim != 2 or x.shape[1] != 2:
        raise ValueError('need 48 kHz stereo')
    if x.dtype.kind == 'i':
        x = x.astype(float) / (1 << (8 * x.itemsize - 1))
    elif x.dtype.kind != 'f':
        raise ValueError('expected signed PCM or float')
    if not np.isfinite(x).all() or not x.any():
        raise ValueError('invalid or silent capture')
    print(path.name, hashlib.sha256(path.read_bytes()).hexdigest())
    return x.astype(float)


def cues(x):
    y = x - x.mean(axis=0)
    n = len(y) - 1
    c = correlate(y[:, 0], y[:, 1], method='fft')[n-48:n+49]
    scale = np.prod(np.linalg.norm(y, axis=0))
    if scale == 0:
        raise ValueError('need both ears for interaural cues')
    lag = np.argmax(abs(c))
    ild = 20 * np.log10(np.linalg.norm(y[:, 0]) / np.linalg.norm(y[:, 1]))
    return np.array([ild, (lag - 48) * 1e6 / FS, abs(c[lag]) / scale])


def compare(a, b):
    if a.shape != b.shape or len(a) < FS:
        raise ValueError('use identical, aligned stimulus windows of at least one second')
    offset = level(b) - level(a)
    if not np.isfinite(offset):
        raise ValueError('below loudness gate')
    a = a * 10 ** (offset / 20)
    print('gain dB', offset, 'matched LUFS', level(a), level(b))
    print('ILD L/R dB, L minus R lag us, IACC: candidate', cues(a), 'reference', cues(b))
    f, p = welch(np.column_stack((a, b)), FS, nperseg=8192, axis=0)
    for lo, hi in [(20, 250), (250, 2000), (2000, 8000), (8000, 20000)]:
        s = p[(f >= lo) & (f < hi)].sum(axis=0)
        print(lo, hi, 'candidate minus reference dB L/R', 10 * np.log10(s[:2] / s[2:]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate', type=Path)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--impulse', action='store_true')
    args = parser.parse_args()
    pair = [read(path) for path in (args.candidate, args.capture)]
    if args.impulse:
        pink = reference(1)[:, :1]
        pair = [fftconvolve(x, pink, axes=0)[:len(pink)] for x in pair]
    compare(*pair)
