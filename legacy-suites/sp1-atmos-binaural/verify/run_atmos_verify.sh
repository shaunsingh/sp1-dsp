#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${PY:-/home/factory-user/.venv/bin/python}"

echo "=== [Tier 1] Compiling & running C11 unit suite with ASan + UBSan ==="
gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion \
    -fsanitize=address,undefined -fno-omit-frame-pointer -O2 \
    "$ROOT/dsp/atmos_binaural.c" "$ROOT/tests/test_atmos.c" \
    -lm -o /tmp/test_atmos_asan
/tmp/test_atmos_asan

echo ""
echo "=== [Tier 2] Running Float64 Psychoacoustic, KEMAR HRTF Oracle & Hypothesis ==="
"$PY" "$ROOT/verify/verify_atmos.py"

echo ""
echo "=== [Tier 3] Running ARM Cortex-M4F Cross-Compile & Unicorn Cycle Bench ==="
"$PY" "$ROOT/verify/m4f_atmos_bench.py"

echo ""
echo "=== [Tier 4] Generating 3-Panel Publication Chart ==="
"$PY" "$ROOT/verify/plot_atmos_analysis.py"

echo ""
echo "ALL 4 VERIFICATION TIERS PASSED!"
