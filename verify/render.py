import io
import os
from pathlib import Path
import runpy
import struct
import tempfile

import numpy as np
from scipy.io import wavfile

from match import level, reference

host = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'verify/bedwav.py'))


def fixture(channels, mask, bits=24, rate=48000, extra=b'', audio=None):
    stride = channels * 3
    if audio is None:
        audio = np.zeros((8241, channels))
        for ch in range(channels):
            audio[32 + 1024 * ch, ch] = .25
    pcm = np.rint(audio * 2**23).clip(-2**23, 2**23 - 1).astype('<i4')
    samples = pcm.view(np.uint8).reshape(-1, 4)[:, :3].tobytes() + extra
    fmt = struct.pack('<HHIIHHHHI16s', 65534, channels, rate, rate * stride, stride,
                      bits, 22, bits, mask, host['PCM'])
    chunks = b'fmt ' + struct.pack('<I', len(fmt)) + fmt + b'data' + struct.pack('<I', len(samples)) + samples
    return b'RIFF' + struct.pack('<I', len(chunks) + 4) + b'WAVE' + chunks


def render(lib, path, mode):
    with path.open('rb') as src, io.BytesIO() as dst:
        host['render'](lib, src, dst, mode)
        dst.seek(0)
        rate, lr = wavfile.read(dst)
    assert rate == 48000 and lr.dtype == np.float32 and lr.shape[1] == 2
    assert np.isfinite(lr).all()
    return lr


def check_routes(lib, path, mask, delays):
    # Independent expected first arrivals, including identical channel counts
    # whose side, rear and height pairs occupy different lanes.
    channels = len(delays)
    x = np.zeros((4099, channels))
    for ch, delay in enumerate(delays):
        x.fill(0)
        x[0, ch] = -.5
        path.write_bytes(fixture(channels, mask, audio=x))
        lr = render(lib, path, 'mid')
        if delay == 0:
            assert lr[0, 0] < 0 and np.array_equal(lr[:353, 0], lr[:353, 1])
            el, er = np.sum(lr[353:, 0] ** 2), np.sum(lr[353:, 1] ** 2)
            assert el > 0 and er > 0 and abs(10.0 * np.log10(el / er)) <= 0.20
        else:
            near, far = lr[:, ch % 2], lr[:, 1 - ch % 2]
            assert near[0] < 0 and not far[:delay].any() and far[delay] < 0
            assert np.linalg.norm(near[:256]) > np.linalg.norm(far[:256])
            if ch % 2 == 0:
                left = lr
            else:
                np.testing.assert_allclose(lr[:353], left[:353, ::-1], atol=1e-7, rtol=1e-6)
                el, er = np.sum(lr[353:] ** 2), np.sum(left[353:] ** 2)
                assert el > 0 and er > 0 and abs(10.0 * np.log10(el / er)) <= 0.20


def check_levels(lib, path, mask, channels):
    pink = reference(7)[:, 0]
    x = np.zeros((len(pink), channels))
    x[:, 2] = pink
    path.write_bytes(fixture(channels, mask, audio=x))
    center = level(render(lib, path, 'downmix'))
    for mode in ('near', 'mid', 'far'):
        lr = render(lib, path, mode)
        # decorrelated FDN tail intentionally reduces FC |IACC| while keeping balanced L/R energy
        e0, e1 = np.sum(lr[:, 0] ** 2), np.sum(lr[:, 1] ** 2)
        assert abs(10.0 * np.log10(e0 / e1)) <= 0.20
        corr = abs(np.dot(lr[:, 0], lr[:, 1]) / np.sqrt(e0 * e1))
        assert corr > 0.50 and corr < 1.0
        delta = level(lr) - center
        print(f'{mask:#x} {mode} center minus downmix: {delta:.4f} LU')
        assert abs(delta) <= 1.25
    # DC isolates the gain from the 120 Hz low-pass response.
    dc = np.zeros((4096, channels))
    dc[:, 3] = .25
    path.write_bytes(fixture(channels, mask, audio=dc))
    for mode in host['MODES']:
        lr = render(lib, path, mode)
        assert np.array_equal(lr[:, 0], lr[:, 1])
        gain = 20 * np.log10(lr[-512:, 0].mean() / .25)
        assert abs(gain - 3.5) < .02, (mode, gain)
    # Correlated full-scale bass across all channels must survive float export.
    x[:] = np.sin(2 * np.pi * 50 * np.arange(len(x))[:, None] / 48000)
    path.write_bytes(fixture(channels, mask, audio=x))
    for mode in host['MODES']:
        lr = render(lib, path, mode)
        if mode == 'downmix':
            np.testing.assert_allclose(lr[:, 0], lr[:, 1], atol=1e-6, rtol=1e-6)
        else:
            np.testing.assert_allclose(lr[:353, 0], lr[:353, 1], atol=1e-6, rtol=1e-6)
            e0, e1 = np.sum(lr[353:, 0] ** 2), np.sum(lr[353:, 1] ** 2)
            # single-tone 50 Hz excites distinct FDN delay modes (up to ~1.7 dB in 7.1 far); bound to 2.0 dB
            imb = 10.0 * np.log10(e0 / e1)
            assert abs(imb) <= 2.0, (mode, imb)
        peak = np.max(abs(lr))
        print(f'{mask:#x} {mode} coherent 50 Hz peak: {20*np.log10(peak):.3f} dBFS')
        assert peak > 1

with tempfile.TemporaryDirectory(dir=os.environ['TMPDIR']) as work:
    lib = host['build'](work)
    path = Path(work) / 'fixture.wav'
    valid = fixture(6, 0x60f)
    def corrupt(offset):
        return valid[:offset] + bytes([valid[offset] ^ 1]) + valid[offset+1:]
    for bad in [fixture(2, 3), fixture(8, 0), fixture(8, 0x60f), fixture(6, 0x60f, bits=16),
                b'RIFF', fixture(6, 0x3f), fixture(8, 0x360f),
                *(corrupt(i) for i in (20, 28, 32, 36, 38, 44)),
                fixture(6, 0x60f, rate=44100), fixture(6, 0x60f, extra=b'xx'), fixture(6, 0x60f)[:-2]]:
        path.write_bytes(bad)
        with path.open('rb') as src:
            try:
                host['parse'](src)
            except ValueError:
                continue
            raise AssertionError('accepted invalid bed')
    beds = {}
    for mask, delays in [(0x60f, [11, 11, 0, 0, 27, 27]),
                         (0x63f, [11, 11, 0, 0, 12, 12, 27, 27]),
                         (0x560f, [11, 11, 0, 0, 27, 27, 21, 21])]:
        channels = len(delays)
        check_routes(lib, path, mask, delays)
        check_levels(lib, path, mask, channels)
        path.write_bytes(fixture(channels, mask))
        for mode in host['MODES']:
            lr = render(lib, path, mode)
            assert len(lr) == 8241 and np.max(abs(lr)) > .01
            beds[mask, mode] = lr
        assert not np.allclose(beds[mask, 'mid'], beds[mask, 'downmix'])
    assert not np.allclose(beds[0x63f, 'mid'], beds[0x560f, 'mid'])
    print('extensible PCM and float stereo WAV: PASS')
