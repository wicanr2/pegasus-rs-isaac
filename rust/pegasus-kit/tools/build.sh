#!/usr/bin/env bash
# 在鎖版容器內建置 pegasus-kit（pegasus-rs 第 2 級），產出 out/libpegasus_kit.so。
#   tools/build.sh             建置：Rust 核心（pegasus-rs feature capi，staticlib）加 C++ 薄殼，--network none
#   tools/build.sh --test      pegasus-rs 加 capi feature 的 Rust 單元測試，--network none
#   tools/build.sh --image     建建置映像 ct1-l2-build:gcc12-r1（apt 下載，開網路，只需一次）
#   tools/build.sh --fetch     下載 omni_physics packman 套件到 vendor/（開網路，只需一次）
# 掛載：rust/ 唯讀掛在 /w；pegasus-rs 可寫（target/capi 與 .cargo-home，兩者都不進版控）；只有 out/ 可寫。
# vendor/ 的兩個壓縮檔在容器內 /tmp 解開，不落地。
set -euo pipefail
source "$(dirname "$0")/env.sh"
mode=${1:-build}
mkdir -p "$here/out" "$here/vendor"

case $mode in
  --image)
    exec timeout 900 docker build --memory 4g -t "$BUILD_IMG" - < "$here/docker/Dockerfile.build" ;;
  --fetch)
    # 建置映像沒有 curl，用測試映像的 Python 標準庫下載，寫入前核對 sha256
    exec timeout 300 docker run --rm --name "ct1-l2-fetch-$$-$RANDOM" --network bridge --user "$(id -u):$(id -g)" \
      "${DOCKER_LIMITS[@]}" -v "$here/vendor":/v -e URL="$OMNI_PHYSICS_URL" -e NAME="$OMNI_PHYSICS_7Z" \
      -e SHA="$OMNI_PHYSICS_SHA256" "$PY_IMG" python3 -I -c '
import hashlib, os, urllib.request
d = urllib.request.urlopen(os.environ["URL"], timeout=60).read()
h = hashlib.sha256(d).hexdigest()
assert h == os.environ["SHA"], f"sha256 不符：{h}"
open("/v/" + os.environ["NAME"], "wb").write(d)
print(len(d), h)' ;;
esac

test -d "$rust_dir/mavlite" && test -f "$rust_dir/Cargo.toml" && test -d "$pegrs_dir/src" && test -d "$pegrs_dir/.cargo-home"
test -f "$here/src/pegasus_kit.cpp" && test -d "$here/include"
for f in "$KIT_INCLUDE_TGZ" "$OMNI_PHYSICS_7Z"; do
  test -f "$here/vendor/$f" || { echo "缺 vendor/$f（見 README「建置」）" >&2; exit 1; }
done

run() {
  timeout "${CT1_TIMEOUT:-1800}" docker run --rm --name "ct1-l2-build-$$-$RANDOM" \
    --network none --user "$(id -u):$(id -g)" "${DOCKER_LIMITS[@]}" \
    -e CARGO_HOME=/w/pegasus-rs/.cargo-home -e CARGO_TARGET_DIR=/w/pegasus-rs/target/capi -e HOME=/tmp \
    -e CARGO_TERM_COLOR=never \
    -e KIT_INCLUDE_TGZ="$KIT_INCLUDE_TGZ" -e KIT_INCLUDE_SHA256="$KIT_INCLUDE_SHA256" \
    -e OMNI_PHYSICS_7Z="$OMNI_PHYSICS_7Z" -e OMNI_PHYSICS_SHA256="$OMNI_PHYSICS_SHA256" \
    -v "$rust_dir":/w:ro -v "$pegrs_dir":/w/pegasus-rs -v "$here/out":/w/pegasus-kit/out \
    -w /w/pegasus-rs "$BUILD_IMG" "$@"
}

case $mode in
  --test) run cargo test --locked --offline --no-default-features --features capi ;;
  build)
    run bash -c '
      set -euo pipefail
      g++-12 --version | head -n 1; rustc --version; ldd --version | head -n 1
      v=/w/pegasus-kit/vendor
      echo "$KIT_INCLUDE_SHA256  $v/$KIT_INCLUDE_TGZ" | sha256sum -c --quiet
      echo "$OMNI_PHYSICS_SHA256  $v/$OMNI_PHYSICS_7Z" | sha256sum -c --quiet
      mkdir -p /tmp/kit /tmp/phys
      tar -xzf "$v/$KIT_INCLUDE_TGZ" -C /tmp/kit
      (cd /tmp/phys && 7zz x -y "$v/$OMNI_PHYSICS_7Z" > /dev/null)

      # Rust 核心：不含 PyO3，只開 capi；crate-type 由命令列指定，不改 Cargo.toml 的 cdylib/rlib
      cargo rustc --release --locked --offline --lib --no-default-features --features capi --crate-type staticlib \
        -- --print native-static-libs 2>&1 | grep -E "native-static-libs|Finished|error|warning" || true
      a=/w/pegasus-rs/target/capi/release/libpegasus_rs.a
      test -f "$a"

      # C++ 薄殼：C++17、只匯出 pegasus_kit_* 與 pegasus_core_*；-z defs 確保除 libc、libstdc++ 外沒有未解析符號
      # （carb 的 acquireFramework 在執行時以 dlsym 取得，不連結 libcarb.so）
      out=/w/pegasus-kit/out/libpegasus_kit.so
      g++-12 -std=c++17 -O2 -g1 -fPIC -shared -fvisibility=hidden -fno-strict-aliasing -Wall -Wextra -Wno-unused-parameter \
        -I/w/pegasus-kit/include -I/tmp/kit/include -I/tmp/phys/include \
        /w/pegasus-kit/src/pegasus_kit.cpp "$a" \
        -Wl,--version-script=/w/pegasus-kit/src/exports.map -Wl,-z,defs -Wl,--gc-sections -Wl,-soname,libpegasus_kit.so \
        -lgcc_s -lutil -lrt -lpthread -lm -ldl -lc -o "$out.tmp"
      mv "$out.tmp" "$out"
      echo "需要的最高 GLIBC：$(objdump -T "$out" | grep -o "GLIBC_[0-9.]*" | sort -V | tail -n 1)"
      echo "需要的最高 GLIBCXX：$(objdump -T "$out" | grep -o "GLIBCXX_[0-9.]*" | sort -V | tail -n 1)"
      echo "NEEDED：$(objdump -p "$out" | awk "/NEEDED/{printf \"%s \", \$2}")"
      echo "匯出：$(nm -D --defined-only "$out" | awk "{print \$3}" | grep -c "^pegasus_") 個 pegasus_* 符號，其他 $(nm -D --defined-only "$out" | awk "{print \$3}" | grep -vc "^pegasus_")"
      sha256sum "$a" "$out"
    ' ;;
  *) echo "用法：tools/build.sh [--test|--image|--fetch]" >&2; exit 2 ;;
esac
