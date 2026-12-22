#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

PYTHON="${PYTHON:-$ROOT/.venv/bin/python}"
if [[ ! -x "$PYTHON" ]]; then
    PYTHON="python3"
fi

mkdir -p "$ROOT/build"

echo "=== [1/4] C11 Unit & Sanitizer Suite (ASan + UBSan) ==="
gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -O1 -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -Iinclude -Idsp \
    dsp/peq.c dsp/codec_math.c dsp/asrc.c dsp/stock_emmc_fmt.c \
    tests/c_unit/test_sp1_dsp.c -lm -o "$ROOT/build/test_sp1_dsp_san"
"$ROOT/build/test_sp1_dsp_san"

echo ""
echo "=== [2/4] Float64 SciPy Golden Differential Oracle ==="
"$PYTHON" "$ROOT/verify/oracle_p_true.py" --json-out "$ROOT/build/oracle_report.json"

echo ""
echo "=== [3/4] Hypothesis Property-Based & Stateful Model Tests ==="
"$PYTHON" "$ROOT/verify/prop_tests.py"

echo ""
echo "=== [4/4] ARM Cortex-M4F Cross-Compile & Unicorn Execution Benchmark ==="
"$PYTHON" "$ROOT/verify/m4f_bench/run_unicorn.py" --json-out "$ROOT/build/m4f_report.json"

echo ""
echo "=== ALL 4 VERIFICATION TIERS PASSED ==="
