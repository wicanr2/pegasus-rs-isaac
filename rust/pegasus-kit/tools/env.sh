# tools/*.sh 共用設定：鎖版映像、vendor 檔雜湊與容器資源上限。以 source 載入。
# 建置映像：docker/Dockerfile.build（rust:1.99.1-slim-bookworm 以 digest 固定，加 g++ 12.2.0、7zip），glibc 2.36。
BUILD_IMG=ct1-l2-build:gcc12-r1
# 測試映像：與 pegasus-rs 第 1 級相同（Python 3.12.16、numpy 2.3.1、scipy 1.17.0、pymavlink 2.4.50）
PY_IMG=ct1-pegrs-py:3.12-r1
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)   # rust/pegasus-kit
rust_dir=$(cd "$here/.." && pwd)                         # rust/（mavlite 的 workspace 設定，唯讀掛載）
pegrs_dir=$rust_dir/pegasus-rs
# Kit 核心標頭：Isaac 6.2 映像 /isaac-sim/kit/dev/include 打包
KIT_INCLUDE_TGZ=kit-dev-include.tgz
KIT_INCLUDE_SHA256=76548b968e6bf679f3b8ea0aa4a803e86925fd238769b2743df1950c181d0958
# 物理介面標頭：packman 套件 omni_physics，版本取自 IsaacSim v6.2.0 的 deps/omni-physics.packman.xml，
# 下載位址取自同版 tools/packman/config.packman.xml 的 cloudfront 遠端
OMNI_PHYSICS_7Z=omni_physics@110.4.4-71920476-release_omni_110.4-fb296f7d-manylinux_2_35_x86_64.7z
OMNI_PHYSICS_URL=https://d4i3qtqj3r0z5.cloudfront.net/$OMNI_PHYSICS_7Z
OMNI_PHYSICS_SHA256=ff53917b059db0620d64c9c787cdde7f7659c95dd9a252fef2bce914a6e3fac9
# 容器資源上限與日誌輪替
DOCKER_LIMITS=(--memory 8g --cpus 4 --pids-limit 512 --log-opt max-size=10m --log-opt max-file=3)
