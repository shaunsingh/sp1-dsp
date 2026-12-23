#!/usr/bin/env python3
"""Generate dsp/data/polyphase.h with Q30/Q31 coefficients or compare tap counts.

"""
import argparse
from pathlib import Path
import numpy as np

TAPS = 28
PHASES = 128
BETA = 7.9
FC = 0.985


def design_table(taps: int = TAPS, phases: int = PHASES, beta: float = BETA, fc: float = FC) -> np.ndarray:
    half = taps // 2
    table = np.zeros((phases + 1, taps), dtype=np.float64)
    for p in range(phases + 1):
        mu = p / float(phases)
        k = np.arange(taps, dtype=np.float64)
        # shift the window with the sinc for fractional delays
        dt = k - (half - 1) - mu
        u = dt / float(half)
        arg = np.maximum(0.0, 1.0 - u * u)
        win = np.i0(beta * np.sqrt(arg)) / np.i0(beta)
        h = fc * np.sinc(fc * dt) * win
        h /= np.sum(h)
        table[p] = h
    # project phase-dependent passband error away without changing mean voicing
    w = np.linspace(0, 20000 * np.pi / 24000, 401)
    a = np.exp(1j * np.outer(w, k - (half - 1)))
    shift = np.exp(1j * np.outer(w, np.arange(phases + 1) / phases))
    mean = (a @ table.T / shift).real.mean(axis=1)
    weight = np.where(w < np.pi * .65, 20., 1.)
    weight[0] = 10000
    def stack(x):
        x = x * weight[:, None]
        return np.vstack((x.real, x.imag))
    ridge = 135.
    table = np.linalg.lstsq(np.vstack((stack(a), ridge * np.eye(taps))),
                            np.vstack((stack(mean[:, None] * shift), ridge * table.T)),
                            rcond=None)[0].T
    return table.astype(np.float32)


def emit_header(table: np.ndarray, out_path: Path) -> None:
    phases = table.shape[0] - 1
    taps = table.shape[1]
    q0 = np.rint(table[:-1].astype(np.float64) * 1073741824.0).astype(np.int64)
    dq = np.rint((table[1:].astype(np.float64) - table[:-1].astype(np.float64)) * 2147483648.0).astype(np.int64)
    assert np.all((q0 >= -2147483648) & (q0 <= 2147483647))
    assert np.all((dq >= -2147483648) & (dq <= 2147483647))

    lines = [
        "#ifndef SP1_DATA_ASRC_H",
        "#define SP1_DATA_ASRC_H",
        "",
        "#include <stdint.h>",
        "",
        "// dc-normalized kaiser polyphase bank: {h_q30, dh_q31} pairs for smmlar",
        f"#define SP1_ASRC_TAPS   {taps}U",
        f"#define SP1_ASRC_PHASES {phases}U",
        "",
        "static const int32_t sp1_asrc_q30[SP1_ASRC_PHASES][SP1_ASRC_TAPS][2] = {",
    ]
    for p in range(phases):
        pairs = ", ".join(f"{{{int(q0[p, k])}, {int(dq[p, k])}}}" for k in range(taps))
        lines.append(f"    {{{pairs}}},")
    lines.append("};")
    lines.append("")
    lines.append("#endif")
    lines.append("")
    out_path.write_text("\n".join(lines), encoding="utf-8")


def compare(taps: int) -> None:
    from oracle import FS, measure_multitone_thdn_db
    from scipy.signal import freqz

    bank = design_table(taps)
    prototype = bank[:-1][::-1].T.ravel().astype(np.float64) / PHASES
    spacing = 5
    _, h = freqz(prototype, worN=int(FS * PHASES / (2 * spacing)))
    passband = h[20 // spacing:20000 // spacing + 1]
    ripple = np.max(np.abs(20 * np.log10(np.abs(passband))))

    # match the q32 phase and ordered f32 sums in the fir
    n = np.arange(256, 256 + 8192, dtype=np.uint64)
    worst = -np.inf
    for ppm in (0, -500, 500):
        ratio = 1 + ppm * 1e-6
        phase = n * round(ratio * 2**32)
        p = (phase >> 25) % PHASES
        frac = ((phase % 2**25) / 2**25).astype(np.float32)[:, None]
        coeff = bank[p] + frac * (bank[p + 1] - bank[p])
        t = ((phase >> 32).astype(np.int64)[:, None] - taps + np.arange(taps)) / FS
        for tones in ((1000,), (10000,), (997, 6011, 12007)):
            gain = 0.5 if len(tones) == 1 else 0.2
            x = sum(gain * np.sin(2 * np.pi * hz * t) for hz in tones)
            y = np.cumsum(x.astype(np.float32) * coeff, axis=1)[:, -1]
            worst = max(worst, measure_multitone_thdn_db(y, [hz * ratio for hz in tones]))
    verdict = "pass" if worst <= -94.0 and ripple <= 0.05 else "fail"
    print(f"{taps} taps: worst THD+N {worst:.4f} dB, ripple {ripple:.6f} dB ({verdict})")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compare", action="store_true")
    if parser.parse_args().compare:
        for taps in (24, 28):
            compare(taps)
        return
    out = Path(__file__).resolve().parent.parent / "dsp" / "data" / "polyphase.h"
    table = design_table()
    emit_header(table, out)
    dc_err = np.max(np.abs(np.sum(table.astype(np.float64), axis=1) - 1.0))
    print(f"Wrote {out} (max DC gain err = {dc_err:.2e})")


if __name__ == "__main__":
    main()
