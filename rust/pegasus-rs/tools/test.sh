#!/usr/bin/env bash
# 在 ct1-pegrs-py 容器內跑 Python 端驗收（--network none，只用容器內的 loopback）。
#   tools/test.sh compare [參數...]   驗收 1：與 Pegasus 原版逐步對拍
#   tools/test.sh mavlink [參數...]   驗收 2：MAVLink 位元組與 lockstep
#   tools/test.sh bench   [參數...]   驗收 3：每步耗時
#   tools/test.sh py <指令...>        在同一環境跑任意指令
# 掛載：本目錄唯讀掛在 /w（results/ 可寫），Pegasus 原始碼唯讀掛在 /pegasus。
# 映像不存在時先建：docker build -t ct1-pegrs-py:3.12-r1 -f docker/Dockerfile.py docker/
set -euo pipefail
source "$(dirname "$0")/env.sh"
test -d "$here/py" && test -d "$here/tests" && test -n "$pegasus_dir" && test -d "$pegasus_dir/pegasus/simulator/logic"
test -f "$here/py/pegasus_rs.cpython-312-x86_64-linux-gnu.so" || { echo "先跑 tools/build.sh" >&2; exit 1; }
mkdir -p "$here/results"
what=${1:?用法：tools/test.sh compare|mavlink|bench|py ...}; shift
case $what in
  compare) cmd=(python3 -B tests/compare.py --pegasus /pegasus --out results/compare.json "$@") ;;
  mavlink) cmd=(python3 -B tests/mavlink_test.py --pegasus /pegasus --out results/mavlink.json "$@") ;;
  bench) cmd=(python3 -B tests/bench.py --pegasus /pegasus --out results/bench.json "$@")
         # 本機是混合核心（P/E），基準測試固定在 CT1_CPUSET（預設 0-3，本機的 P 核）以降低變異
         DOCKER_LIMITS+=(--cpuset-cpus "${CT1_CPUSET:-0-3}") ;;
  py) cmd=("$@") ;;
  *) echo "不認得：$what" >&2; exit 2 ;;
esac
exec timeout "${CT1_TIMEOUT:-1800}" docker run --rm --name "ct1-pegrs-test-$$-$RANDOM" \
  --network none --user "$(id -u):$(id -g)" "${DOCKER_LIMITS[@]}" \
  -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONPATH=/w/py -e PYTHONUNBUFFERED=1 \
  -v "$here":/w:ro -v "$here/results":/w/results -v "$pegasus_dir":/pegasus:ro \
  -w /w "$PY_IMG" "${cmd[@]}"
