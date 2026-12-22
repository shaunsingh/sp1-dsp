#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${PY:-/home/factory-user/.venv-spatial/bin/python}"

echo "=== [1/4] C11 Unit & ASan/UBSan Suite ==="
gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -O2 -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    "${ROOT}/dsp/spatial.c" "${ROOT}/tests/test_spatial.c" -lm -o /tmp/test_spatial
/tmp/test_spatial

echo ""
echo "=== [2/4] Float64 Psychoacoustic Oracle & Hypothesis Suite ==="
"${PY}" "${ROOT}/verify/verify_spatial.py"

echo ""
echo "=== [3/4] ARM Cortex-M4F Cross-Compile & Unicorn Cycle Benchmark ==="
"${PY}" "${ROOT}/verify/m4f_spatial_bench.py"

echo ""
echo "=== [4/4] Generate 3-Panel Analysis PNG Chart ==="
"${PY}" "${ROOT}/verify/plot_spatial_analysis.py"

echo ""
echo "=== ALL 4 SP-1 SPATIAL UPMIXER VERIFICATION TIERS PASSED ==="
