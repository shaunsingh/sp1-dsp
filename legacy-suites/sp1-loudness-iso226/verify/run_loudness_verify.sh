#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${PYTHON_BIN:-/home/factory-user/.venv-loudness/bin/python}"
if [ ! -x "$PY" ]; then
    PY="$(command -v python3)"
fi

mkdir -p "$ROOT/build" "$ROOT/reports"

echo "================================================================"
echo "SP-1 ISO 226:2023 Dynamic Loudness — 4-Tier Verification Suite"
echo "================================================================"

echo "[Build] Compiling shared library (libsp1_loudness.so) with strict C11 flags..."
gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -O3 -fPIC -shared \
    "$ROOT/dsp/loudness.c" -o "$ROOT/build/libsp1_loudness.so"

echo "[Tier 1] Compiling & running C11 Unit + ASan/UBSan suite..."
gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -O1 -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    "$ROOT/dsp/loudness.c" "$ROOT/tests/test_loudness.c" -lm \
    -o "$ROOT/build/test_loudness"
"$ROOT/build/test_loudness"

echo ""
echo "[Tier 2] Running Float64 ISO 226:2023 Differential Oracle & Hypothesis..."
"$PY" "$ROOT/verify/verify_loudness.py"

echo ""
echo "[Tier 3] Running ARM Cortex-M4F Cross-Compile & Unicorn Cycle Benchmark..."
"$PY" "$ROOT/verify/m4f_loudness_bench.py"

echo ""
echo "[Tier 4] Generating 2-Panel Publication Chart..."
"$PY" "$ROOT/verify/plot_loudness_analysis.py"

echo ""
echo "================================================================"
echo "ALL 4 VERIFICATION TIERS PASSED!"
echo "================================================================"
