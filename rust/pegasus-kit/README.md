# pegasus-kit：pegasus-rs 第 2 級（C++ 薄殼加 Rust 核心）

第 1 級（`../pegasus-rs`，PyO3 模組）把 Pegasus 每個物理步的計算搬進 Rust，但讀機身狀態、施力、設旋翼動畫仍在 Python 回呼裡經 `isaacsim.core.experimental.prims` 呼叫 tensor API。第 2 級把這些也移出 Python：`libpegasus_kit.so` 由 Python 以 ctypes 載入並呼叫一次 `pegasus_kit_attach`，之後在 Isaac Sim 6.2 程序內直接訂閱每個物理步，回呼裡讀狀態、經 C ABI 呼叫 Rust 核心、施力、設旋翼動畫，整個物理步不經過 Python。

## 架構

| 元件 | 位置 | 內容 |
|---|---|---|
| Rust 核心 | `../pegasus-rs`，feature `capi`（`src/capi.rs`） | 與第 1 級同一份 `core::Core`；以 `staticlib` 建置，不含 PyO3 |
| C++ 薄殼 | `src/pegasus_kit.cpp` | 取得 carb Framework、建 tensor view、訂閱物理步、回呼 |
| 共用程式庫 | `out/libpegasus_kit.so` | 薄殼加 Rust 核心，只匯出 `pegasus_kit_*` 與 `pegasus_core_*` |
| C 標頭 | `include/pegasus_core.h`、`include/pegasus_kit.h` | C ABI 宣告 |
| ctypes 綁定 | `py/pegasus_kit_ctypes.py` | 只用標準庫，Isaac 內與對拍測試共用 |
| Isaac 接法 | `../../drone/sitl/kit_impl.py`、`fly.py --impl kit` | 生成 Iris、移除 Python 物理回呼、attach、每幀查位置 |

### 每個物理步

回呼以 `omni::physics::IPhysicsSimulation::subscribePhysicsOnStepEvents(pre_step=true, order=0)` 訂閱，與 Python 的 `SimulationContext.add_physics_callback` 用同一個介面、同樣的參數。

| 第 1 級（`fly.py` 的 `RsMultirotor._physics_step`） | 第 2 級（`PegasusKit::onStep`） |
|---|---|
| `RigidPrim("/body").get_world_poses()`、`get_velocities()`，`.numpy()` 取 float32 | 機身 view 的 `getTransforms`（N×7，四元數 xyzw）、`getVelocities`（N×6），float 轉 double，四元數照 `[6, 3, 4, 5]` 排成 wxyz |
| `pegasus_rs.Core.step(dt, pos, quat, v, w)` | `pegasus_core_step(core, dt, pos, quat, v, w, &out)`；`dt` 是回呼收到的 float 轉 double |
| `RigidPrim([body, rotor0..3]).apply_forces_and_torques_at_pos(f, t, local_frame=True)` | 5 個剛體 view 各呼叫 `applyForcesAndTorquesAtPosition(f, t, NULL, idx, isGlobal=false)`；double 捨入成 float32 |
| `Articulation.set_dof_velocities(anim, dof_indices)` | `getDofVelocities`、改 joint0..3 四個 DOF、`setDofVelocities`、`setDofVelocityTargets`（Python 版內部也是這三步） |

simulation view 以 `TensorApi::createSimulationView(stage_id, "physx")` 建立後呼叫 `setSubspaceRoots("/")`，與 `SimulationManager` 相同。view 失效（`getValid()` 為 false）時整步略過並計數。

carb Framework 的取得：`dlopen("libcarb.so", RTLD_NOLOAD)` 取已載入的 libcarb，以 `dlsym` 取得 `acquireFramework`，回傳已存在的單例。本 `.so` 不連結 libcarb，在 Kit 之外也能載入（對拍測試用），只有 attach 會失敗。

不使用 `ISimulationView` 以 `std::vector<std::string>` 為參數的多載，以免依賴 Kit 編譯時的 libstdc++ 字串 ABI。代價是 5 個剛體各一個 view，每步 5 次施力呼叫，第 1 級是 1 次批次呼叫。

### C ABI

`pegasus_kit.h`：

| 函式 | 說明 |
|---|---|
| `pegasus_kit_attach(cfg, err, len)` | 建 view、Rust 核心（有連線設定時開始監聽）、訂閱物理步。失敗回傳 NULL，原因寫進 `err` |
| `pegasus_kit_detach(kit)` | 中止 lockstep 等待、取消訂閱、釋放 view、關閉連線 |
| `pegasus_kit_frame(kit, out)` | 最近一步讀到的機身位姿與速度、旋翼參考、回呼次數、dt 累加。每幀呼叫一次 |
| `pegasus_kit_stats(kit, out)`、`pegasus_kit_reset_stats(kit)` | C++ 端各段時間與 Rust 核心各段時間 |
| `pegasus_kit_core_status(kit, out)` | 連線與 lockstep 狀態，欄位同 PyO3 版 `status()` |
| `pegasus_kit_info(kit)` | attach 時的 view 路徑與 DOF 索引 |

`PegasusKitConfig` 的欄位：`stage_id`、`backend`、`body_paths[5]`（機身、rotor0..3）、`articulation_path`、`joint_names[4]`、`pre_step`、`order`、`use_fixed_reference` 與 `fixed_reference[4]`、`core`（`PegasusCoreConfig`）。

`pegasus_core.h`（Rust 端 `capi.rs`）：

| 函式 | 對應 PyO3 版 |
|---|---|
| `pegasus_core_default_config`、`pegasus_core_new`、`pegasus_core_free` | `Core(config)` |
| `pegasus_core_step` | `step`；回傳 0、1（四元數範數 0）、2（被中止）、-1（空指標）、-2（panic，已攔截） |
| `pegasus_core_set_rotor_reference`、`pegasus_core_status`、`pegasus_core_stats`、`pegasus_core_reset_stats`、`pegasus_core_close` | 同名方法 |
| `pegasus_core_request_abort` | 無；讓卡在 lockstep 等待的 step 在 50 ms 內返回，detach 用 |
| `pegasus_core_debug_sensor` | `debug_state()` 的 SensorMsg 與模擬真值，42 個數值，對拍用 |

`PegasusCoreConfig` 只開放 `latitude`、`longitude`、`altitude`、`noise`、`seed`、`profile`、`lockstep`、`connection`、`baud`、`lockstep_timeout_s`。其餘設定（感測器參數、推力曲線、阻力係數等）用預設值，與 PyO3 版不給該鍵時相同。`fly.py` 只用到 `connection`、`baud`、`lockstep`、`profile`。

### 剖析

`fly.py --impl kit --profile` 的 `fly.json` 格式比照 `--impl rs`：

| 鍵 | kit 模式的內容 |
|---|---|
| `per_sim_second_ms.read_state` | C++ 回呼內 `getTransforms`、`getVelocities` 與轉換 |
| `per_sim_second_ms.rs_compute` | `pegasus_core_step` 扣掉 `mavlink_wait` |
| `per_sim_second_ms.apply` | 5 次施力與 DOF 速度的讀、寫、寫目標 |
| `per_sim_second_ms.mavlink_wait` | Rust 核心的 `mavlink_wait` 段，lockstep 時大多是等 PX4 |
| `python_compute` | 上面三段的和（沿用 rs 的鍵名；kit 模式下這三段都不在 Python 執行） |
| `rs_core_per_sim_second_ms` | Rust 核心各段 |
| `kit_per_sim_second_ms` | `read_state`、`rs_step`、`apply` 與整個回呼 `callback` |
| `kit_counters` | 略過、讀取失敗、施力失敗、step 錯誤的次數 |

## 建置

所有步驟在容器內執行，工作目錄 `rust/pegasus-kit`。

| 步驟 | 指令 | 網路 |
|---|---|---|
| 建置映像（只需一次） | `tools/build.sh --image` | 開 |
| 下載物理介面標頭（只需一次） | `tools/build.sh --fetch` | 開 |
| Rust 單元測試（含 capi，15 項） | `tools/build.sh --test` | 關 |
| 建置 `out/libpegasus_kit.so` | `tools/build.sh` | 關 |
| 驗收 b：C ABI 與 PyO3 逐位元對照 | `tools/test.sh compare` | 關 |

- 建置映像 `ct1-l2-build:gcc12-r1`（`docker/Dockerfile.build`）：基底 `rust:1.99.1-slim-bookworm` 以 digest 固定，與第 1 級相同；加裝 `g++-12=12.2.0-14+deb12u1`、`libstdc++-12-dev=12.2.0-14+deb12u1`、`7zip=22.01+really26.02+dfsg-0+deb12u1`。glibc 2.36，低於 Isaac 6.2 容器的 2.39。
- Rust 核心以 `cargo rustc --release --locked --offline --lib --no-default-features --features capi --crate-type staticlib` 建置，target 在 `../pegasus-rs/target/capi`，沿用 pegasus-rs 的 `Cargo.lock` 與 `.cargo-home`，沒有新增依賴。crate-type 由命令列指定，第 1 級的 `Cargo.toml` 只多一個 feature。
- C++：`g++-12 -std=c++17 -O2 -fPIC -shared -fvisibility=hidden`，以 `src/exports.map` 只匯出 `pegasus_kit_*` 與 `pegasus_core_*`，`-Wl,-z,defs` 確保沒有未解析符號。
- 產物最高需求 `GLIBC_2.34`、`GLIBCXX_3.4.21`；NEEDED 只有 libgcc_s、libstdc++、libm、libc、ld-linux。
- vendor 檔（不進版控，`.gitignore` 已列）在容器內 `/tmp` 解開，建置前核對 sha256：

| 檔案 | 來源 | sha256 |
|---|---|---|
| `vendor/kit-dev-include.tgz` | Isaac 6.2 映像 `/isaac-sim/kit/dev/include` 打包（Kit 核心 `carb`、`omni` 標頭） | `76548b968e6bf679f3b8ea0aa4a803e86925fd238769b2743df1950c181d0958` |
| `vendor/omni_physics@110.4.4-71920476-release_omni_110.4-fb296f7d-manylinux_2_35_x86_64.7z` | `https://d4i3qtqj3r0z5.cloudfront.net/omni_physics@110.4.4-71920476-release_omni_110.4-fb296f7d-manylinux_2_35_x86_64.7z`，65,994 bytes | `ff53917b059db0620d64c9c787cdde7f7659c95dd9a252fef2bce914a6e3fac9` |

`kit-dev-include.tgz` 的頂層目錄是 `include/`，內含 `carb/`、`omni/`。可以這樣從 Isaac 6.2 映像打包：

```sh
docker run --rm --network none --entrypoint tar nvcr.io/nvidia/isaac-sim:6.2.0 \
  -czf - -C /isaac-sim/kit/dev include > vendor/kit-dev-include.tgz
```

自行打包的壓縮檔 sha256 會與上表不同（tar 與 gzip 的中繼資料不同），要把 `tools/env.sh` 的 `KIT_INCLUDE_SHA256` 改成自己檔案的值。

omni_physics 的版本取自 IsaacSim GitHub repo tag `v6.2.0` 的 `deps/omni-physics.packman.xml`（`110.4.4-71920476-release_omni_110.4-fb296f7d-${platform_target_abi}`，Linux 為 `manylinux_2_35_x86_64`），下載位址取自同版 `tools/packman/config.packman.xml` 的 cloudfront 遠端。CDN 回應的 ETag `fc73848c5bd860ca840d31f8e1f953b2` 等於檔案的 MD5。套件只有標頭與授權檔，物理介面標頭在 `include/omni/physics/{simulation,tensors}/`。

## 驗收結果

量測日期 2026-12-07。驗收 a、c 在測試主機（Intel Core i7-14700、RTX 2000 Ada 16 GB）執行，`out/libpegasus_kit.so` sha256 `334dc15b94025ff512c77ceeba70e5529528fc934a934762d180364ff4e6fe51`（`tools/build.sh` 重建兩次相同）。

### a. Town01 加 PX4 SITL 飛完航線（P2）

條件是根目錄 README 的 P2：Isaac 內以 `drone/sitl/fly.py --impl kit --fc px4 --scene town01 --spawn 168 -62 0.07 --profile` 執行，PX4 v1.18.0 SITL lockstep，`drone/sitl/mission_px4.py` 上傳並執行航線。

21:36 到 21:41 依序跑 kit、kit、rs、rs、kit，條件相同（rs 的前綴改成 `l2ref-rs`）。五次開跑時 `nvidia-smi --query-compute-apps` 都沒有列出行程。

| 收據 | 實作 | mission | 真值最高 | 高於 1.5 m 時的東西向 × 南北向範圍 |
|---|---|---|---|---|
| `profkit-P2-20261207-213636` | kit | PASS，7 個航點 | 2.082 m | 5.235 × 5.180 m |
| `profkit-P2-20261207-213754` | kit | PASS | 2.097 m | 5.217 × 5.204 m |
| `profkit-P2-20261207-214054` | kit | PASS | 2.101 m | 5.261 × 5.192 m |
| `l2ref-rs-P2-20261207-213854` | rs | PASS | 2.103 m | 5.234 × 5.187 m |
| `l2ref-rs-P2-20261207-213958` | rs | PASS | 2.101 m | 5.229 × 5.184 m |

- kit 三次的 `fly.json` 都有 `profile`。lockstep 逾時 0；HIL_ACTUATOR_CONTROLS 12,215 則；物理步回呼 12,241 次，Rust step 也是 12,241 次；略過、讀取失敗、施力失敗、step 錯誤都是 0。

另有煙霧測試：空地、不接飛控、四個旋翼固定 700 rad/s（沒有控制器，機身翻覆後落地），6 模擬秒。kit（`l2-smoke-kit-20261207-213226`）與 rs（`l2-smoke-rs-20261207-213420`）的 375 個渲染幀，`frames.csv` 的模擬時間與位置（小數 4 位）全部相同。

### b. C ABI 與 PyO3 的 step 輸出逐位元相同

`tools/test.sh compare`（開發用筆電 Intel Core Ultra 7 165U，結果 `results/compare_capi.json`）。每組 10,000 步，輸入是隨機的 float32 位姿與速度，旋翼參考每 50 步隨機換一次（-200 到 1,300 rad/s）。

| 組別 | 設定 | forces、torques、rotor_anim 不同的步數 | SensorMsg 與模擬真值 42 欄位不同的步數 | status 不同 |
|---|---|---|---|---|
| noise_off | 雜訊關 | 0 | 0 | 0 |
| noise_on_seed42 | 雜訊開，種子 42 | 0 | 0 | 0 |
| noise_on_seed7_origin_taipei | 雜訊開，種子 7，原點 25.0330、121.5654、10 m | 0 | 0 | 0 |

- 比較的是 64 位元樣式，不是容差。
- 零範數四元數：PyO3 丟 `ValueError`，訊息 ``Found zero norm quaternions in `quat`.``；C ABI 回傳 1。
- Rust 核心 `step` 段每次平均：C ABI 0.815 到 1.425 µs，PyO3（含參數轉換與輸出陣列）1.383 到 2.068 µs。

### c. P2 的即時率、每幀耗時與各段時間

| 收據 | 實作 | 即時率 | 每幀平均 | 每幀 p95 | 每模擬秒牆鐘 | Pegasus 每模擬秒 | 其中等待 PX4 |
|---|---|---|---|---|---|---|---|
| `profkit-P2-20261207-213636` | kit | 1.995 | 7.975 ms | 9.817 ms | 498.4 ms | 6.15 ms | 0.90 ms |
| `profkit-P2-20261207-213754` | kit | 1.973 | 8.069 ms | 9.661 ms | 504.4 ms | 5.82 ms | 0.89 ms |
| `profkit-P2-20261207-214054` | kit | 1.968 | 8.083 ms | 10.010 ms | 505.2 ms | 7.18 ms | 1.38 ms |
| `l2ref-rs-P2-20261207-213854` | rs | 1.849 | 8.618 ms | 10.707 ms | 538.7 ms | 212.48 ms | 1.05 ms |
| `l2ref-rs-P2-20261207-213958` | rs | 1.931 | 8.247 ms | 9.894 ms | 515.4 ms | 209.08 ms | 1.00 ms |

- 即時率是模擬 48.972 s 除以牆鐘。每幀統計去掉前 10% 的幀。「每模擬秒」從第 5 模擬秒起算，共 43.968 模擬秒、10,992 個物理步。
- 「Pegasus 每模擬秒」是 `profile.per_sim_second_ms.python_total`：read_state、rs_compute、apply 加等待 PX4。kit 模式下這些都在 C++ 回呼內量，不在 Python 執行。
- GPU 平均使用率 43.8% 到 46.3%，VRAM 峰值 1,386 到 1,524 MiB。

每個物理步的各段平均（每模擬秒的值除以 250 步）：

| 段 | kit（3 次） | rs（2 次） |
|---|---|---|
| 讀狀態 `read_state` | 0.90 到 1.10 µs | 371.8 到 377.8 µs |
| Rust 計算 `rs_compute`（不含等待） | 12.8 到 15.3 µs | 20.6 到 21.5 µs |
| 其中 MAVLink 編碼與送出（`mavlink_send`） | 9.8 到 11.6 µs | 13.1 到 13.8 µs |
| 等待 PX4 `mavlink_wait` | 3.5 到 5.5 µs | 4.0 到 4.2 µs |
| 施力與旋翼動畫 `apply` | 6.0 到 6.8 µs | 439.9 到 446.4 µs |
| 整個回呼（kit 的 `callback`） | 23.3 到 28.7 µs | |

rs 的 `rs_compute` 是 Python 量到的 `Core.step` 時間扣掉等待，含 PyO3 轉換；kit 的是 `pegasus_core_step` 扣掉等待。

第 2 級把 Pegasus 每模擬秒的時間從 209 到 212 ms 降到 5.8 到 7.2 ms，但每模擬秒的牆鐘只從平均 527.0 ms 降到 502.7 ms，即時率從平均 1.890 升到 1.979。rs 的 profile 算出 Pegasus 佔每模擬秒牆鐘 39% 到 41%，依 1 ÷ (1 − p) 上限是 1.65 到 1.68 倍；實測約 1.05 倍。Pegasus 每模擬秒少了約 205 ms，牆鐘只少約 24 ms；空地煙霧測試也一樣，少了 182 ms，牆鐘幾乎不變（kit 477.8 ms、rs 478.3 ms）。由此推論第 1 級的 Pegasus 時間大多不在決定牆鐘的路徑上，例如與渲染或其他執行緒重疊。之後的渲染解析度掃描量到原因：渲染管線與物理、Python 重疊執行，1280 × 720 時每幀不會低於渲染管線的約 8.4 ms，見根目錄 README 的「渲染解析度掃描」。

## 與第 1 級的差異

| 項目 | 第 1 級（`--impl rs`） | 第 2 級（`--impl kit`） |
|---|---|---|
| 物理步回呼 | Python 函式，經 `SimulationContext.add_physics_callback` | C++ lambda，經 `IPhysicsSimulation::subscribePhysicsOnStepEvents`，參數相同（pre_step、order 0） |
| 讀狀態 | `RigidPrim.get_world_poses`、`get_velocities`，warp 陣列轉 numpy | `IRigidBodyView::getTransforms`、`getVelocities` 寫進固定緩衝區 |
| Rust 呼叫 | PyO3，numpy 陣列轉換，回傳三個新陣列 | C ABI，固定大小的結構 |
| 施力 | 1 次批次呼叫（5 個剛體一個 view），每次建 3 個 warp 陣列 | 5 次呼叫（每個剛體一個 view），緩衝區重複使用 |
| 旋翼動畫 | `Articulation.set_dof_velocities` | 同樣的讀、寫、寫目標三步 |
| lockstep 等待 | 釋放 GIL，Ctrl-C 丟 `KeyboardInterrupt` | 不涉及 GIL；SIGINT 不會中斷等待，detach 以 `pegasus_core_request_abort` 中止 |
| Python 每幀的工作 | 讀 `vehicle.state.position`、`status()` | 一次 `pegasus_kit_frame`（ctypes） |
| `vehicle.state` | 只更新 `position` | 只更新 `position`（取自 C++ 快照） |
| 設定 | PyO3 的完整設定字典 | 只開放常用鍵，見「C ABI」 |
| 計算結果 | | 同樣輸入下 step 輸出逐位元相同（驗收 b） |

kit 模式仍有一個每步執行的 Python 回呼：`SimulationContext` 自己的 post-step `_physics_timer_callback_fn`（累加 `world.current_time`）。它不屬於 Pegasus，三種實作都有。

## 第 1 級回歸

- `../pegasus-rs/tools/build.sh --test`：13 項通過。
- `../pegasus-rs/tools/test.sh compare`：三組 float64 最大相對誤差 6.483e-12、8.616e-13、2.921e-13，整數欄位全相等，與第 1 級 README 的數字相同。
- 加了 `capi` feature 後以預設 feature 重建的 `.so`，sha256 `bc24fbec42b1b7cbf2557bddf9c355b1a341b62478dcd44ff69168916c42ba76`，與 `py/` 內原檔逐位元相同，所以沒有替換。

## 未完成與未驗證

- P2 跑了 3 輪，P1、P3、P4 各 1 輪（`../../docs/results/rust-kit-plugin.json`）。HITL（序列埠連線）沒有用 kit 跑過。
- PX4 飛行下沒有逐幀對照 kit 與 rs 的軌跡。同一實作重跑，最終位置也差到 3 cm（rs 兩次 -62.0283、-62.0039），所以只比航點與範圍。
- Ctrl-C（SIGINT）不會中斷 C++ 回呼裡的 lockstep 等待，要等逾時或 detach。

## 檔案

| 路徑 | 內容 |
|---|---|
| `src/pegasus_kit.cpp` | C++ 薄殼 |
| `src/exports.map` | 匯出符號清單 |
| `include/pegasus_core.h`、`include/pegasus_kit.h` | C 標頭 |
| `py/pegasus_kit_ctypes.py` | ctypes 綁定 |
| `docker/Dockerfile.build` | 建置映像 |
| `tools/env.sh`、`tools/build.sh`、`tools/test.sh` | 建置與測試 |
| `tests/compare_capi.py` | 驗收 b |
| `results/compare_capi.json` | 驗收 b 結果 |
| `out/libpegasus_kit.so` | 產物（不進版控） |
| `vendor/` | Kit 與物理介面標頭壓縮檔（不進版控） |
