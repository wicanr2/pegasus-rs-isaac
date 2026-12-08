#!/usr/bin/env bash
# 在鎖版容器內建置 pegasus_rs，產出 py/pegasus_rs.cpython-312-x86_64-linux-gnu.so。
#   tools/build.sh            建置（--network none，crate 須已在 .cargo-home）
#   tools/build.sh --fetch    只抓 crate（開網路），依 Cargo.lock
#   tools/build.sh --test     跑 Rust 單元測試（不含 Python 介面）
# 掛載：rust/ 唯讀掛在 /w（mavlite 用 workspace 繼承，需要 rust/Cargo.toml），本目錄可寫掛在 /w/pegasus-rs。
set -euo pipefail
source "$(dirname "$0")/env.sh"
test -d "$rust_dir/mavlite" && test -f "$rust_dir/Cargo.toml" && test -d "$here/src"
mkdir -p "$here/.cargo-home" "$here/py"
mode=${1:-build}
net=none
[[ $mode == --fetch ]] && net=bridge
run() {
  timeout "${CT1_TIMEOUT:-1800}" docker run --rm --name "ct1-pegrs-build-$$-$RANDOM" \
    --network "$net" --user "$(id -u):$(id -g)" "${DOCKER_LIMITS[@]}" \
    -e CARGO_HOME=/w/pegasus-rs/.cargo-home -e CARGO_TARGET_DIR=/w/pegasus-rs/target -e HOME=/tmp \
    -e CARGO_TERM_COLOR=never \
    -e PYO3_CONFIG_FILE=/w/pegasus-rs/tools/pyo3-cp312.cfg -e PYO3_BUILD_EXTENSION_MODULE=1 \
    -v "$rust_dir":/w:ro -v "$here":/w/pegasus-rs -w /w/pegasus-rs "$RUST_IMG" "$@"
}
case $mode in
  --fetch) run cargo fetch --locked ;;
  --test) run cargo test --locked --offline --no-default-features ;;
  build)
    run sh -c '
      set -e
      rustc --version && cargo --version && ldd --version | head -1
      cargo build --release --locked --offline --lib
      cp target/release/libpegasus_rs.so py/pegasus_rs.cpython-312-x86_64-linux-gnu.so
      echo "需要的最高 GLIBC 版本：$(objdump -T py/pegasus_rs.cpython-312-x86_64-linux-gnu.so | grep -o "GLIBC_[0-9.]*" | sort -V | tail -1)"
      sha256sum py/pegasus_rs.cpython-312-x86_64-linux-gnu.so
    ' ;;
  *) echo "用法：tools/build.sh [--fetch|--test]" >&2; exit 2 ;;
esac
