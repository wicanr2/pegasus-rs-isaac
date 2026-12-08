# tools/*.sh 共用設定：鎖版映像與容器資源上限。以 source 載入。
# 建置：rust:1.99.1-slim-bookworm（Debian 12，glibc 2.36，低於 Isaac 6.2 容器的 2.39），以 digest 固定。
RUST_IMG=rust:1.99.1-slim-bookworm@sha256:24707e70a4f1e23d9a7b25202ec43126d28a52294b96aad5c670df1fd1f1d400
# 測試：docker/Dockerfile.py 建出的 Python 3.12 + numpy 2.3.1 + scipy 1.17.0 + pymavlink 2.4.50
PY_IMG=ct1-pegrs-py:3.12-r1
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)   # rust/pegasus-rs
rust_dir=$(cd "$here/.." && pwd)                         # rust/（mavlite 與其 workspace 設定，唯讀掛載）
pegasus_dir=$(cd "$here/../../drone/pegasus/pegasus.simulator" 2>/dev/null && pwd || true)
# 容器資源上限與日誌輪替
DOCKER_LIMITS=(--memory 8g --cpus 4 --pids-limit 512 --log-opt max-size=10m --log-opt max-file=3)
