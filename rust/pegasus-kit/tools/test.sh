#!/usr/bin/env bash
# 本機驗收（--network none）：
#   tools/test.sh compare [參數...]   驗收 b：C ABI 與 PyO3 的 step 輸出逐位元對照，結果寫 results/compare_capi.json
#   tools/test.sh py <指令...>        在同一環境跑任意指令
# 映像 ct1-pegrs-py:3.12-r1 與 pegasus-rs 第 1 級相同。本目錄唯讀掛在 /k（results/ 可寫），
# pegasus-rs 的 py/（PyO3 模組）唯讀掛在 /pyo3。
set -euo pipefail
source "$(dirname "$0")/env.sh"
test -f "$here/out/libpegasus_kit.so" || { echo "先跑 tools/build.sh" >&2; exit 1; }
test -f "$pegrs_dir/py/pegasus_rs.cpython-312-x86_64-linux-gnu.so" || { echo "先跑 pegasus-rs 的 tools/build.sh" >&2; exit 1; }
mkdir -p "$here/results"
what=${1:?用法：tools/test.sh compare|py ...}; shift
case $what in
  compare) cmd=(python3 -B tests/compare_capi.py --so /k/out/libpegasus_kit.so --out results/compare_capi.json "$@") ;;
  py) cmd=("$@") ;;
  *) echo "不認得：$what" >&2; exit 2 ;;
esac
exec timeout "${CT1_TIMEOUT:-1800}" docker run --rm --name "ct1-l2-test-$$-$RANDOM" \
  --network none --user "$(id -u):$(id -g)" "${DOCKER_LIMITS[@]}" \
  -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONPATH=/pyo3 -e PYTHONUNBUFFERED=1 \
  -v "$here":/k:ro -v "$here/results":/k/results -v "$pegrs_dir/py":/pyo3:ro \
  -w /k "$PY_IMG" "${cmd[@]}"
