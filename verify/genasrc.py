#!/usr/bin/env python3
"""Generate data/asrc.h or compare tap counts without writing the bank.

At 48 kHz and 128 phases, --compare measured worst THD+N and max
absolute gain error from 20 Hz to 20 kHz (5 Hz spacing):
    24 taps: -99.3568 dB, 0.130610 dB
    28 taps: -99.6194 dB, 0.034344 dB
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
    return table.astype(np.float32)


def emit_header(table: np.ndarray, out_path: Path) -> None:
    deltas = (table[1:] - table[:-1]).astype(np.float32)
    lines = [
        "#ifndef SP1_DATA_ASRC_H",
        "#define SP1_DATA_ASRC_H",
        "",
        "// dc-normalized kaiser sinc per phase",
        f"#define SP1_ASRC_TAPS   {table.shape[1]}U",
        f"#define SP1_ASRC_PHASES {table.shape[0] - 1}U",
        "",
        "static const float sp1_asrc_coeffs[SP1_ASRC_PHASES + 1U][SP1_ASRC_TAPS] = {",
    ]
    for p in range(table.shape[0]):
        vals = ", ".join(f"{float(v):+.9e}f" for v in table[p])
        lines.append(f"    {{{vals}}},")
    lines.append("};")
    lines.append("")
    lines.append("// forward diffs coeffs[p+1]-coeffs[p] for vldmia interp")
    lines.append("static const float sp1_asrc_deltas[SP1_ASRC_PHASES][SP1_ASRC_TAPS] = {")
    for p in range(deltas.shape[0]):
        vals = ", ".join(f"{float(v):+.9e}f" for v in deltas[p])
        lines.append(f"    {{{vals}}},")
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
    out = Path(__file__).resolve().parent.parent / "data" / "asrc.h"
    table = design_table()
    emit_header(table, out)
    dc_err = np.max(np.abs(np.sum(table.astype(np.float64), axis=1) - 1.0))
    print(f"Wrote {out} (max DC gain err = {dc_err:.2e})")


if __name__ == "__main__":
    main()
