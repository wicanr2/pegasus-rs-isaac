# pegasus-rs-isaac

Pegasus Simulator v5.1.0 移植到 Isaac Sim 6.2，並把 Pegasus 每個物理步的計算改寫成 Rust（`pegasus-rs`）。在 Town01 場景、1280 × 720 渲染、PX4 v1.18.0 SITL lockstep 的條件下，每幀從 14.19 ms 降到 8.38 ms，即時率從 1.17 升到 1.98。改寫後物理步回呼每幀只剩 0.09 ms，每幀時間近似渲染管線；解析度到 1920 × 1080 以上，三種實作的每幀時間接近，由渲染決定。改用 CARLA 原本模型與材質的 Town01 時，渲染管線從 9.74 ms 升到 13.86 ms（同時段量測），kit 的即時率 1.19。同一份 Rust 核心也直接接上 CARLA 1.0（UE 5.8）：剛體在 Rust 內積分，CARLA 只渲染，PX4 SITL 照樣飛完同一條航線。

![Town01 加 pegasus-rs 第 1 級，PX4 SITL 飛航線](docs/images/sitl-town01-rs-t30s.png)

## 問題

Isaac Sim 加 Pegasus 飛 PX4 四旋翼時，Pegasus 預設物理 250 Hz、渲染 60 Hz。每個渲染幀約含 4 個物理步，要維持即時，整幀要在 16.7 ms 內完成。一幀的時間分成四部分：

| 部分 | 每幀做什麼 | 改寫成 Rust 有沒有用 |
| --- | --- | --- |
| 渲染 | RTX 渲染場景與相機 | 沒有，本來就在 GPU 與 C++ |
| 物理 | PhysX 推進約 4 步，Pegasus 預設在 CPU 執行 | 沒有，本來就是 C++ |
| Pegasus Python | 每個物理步讀機身狀態、算四個旋翼的推力與機身阻力並施力、算 IMU、GPS、氣壓計、磁力計，再用 pymavlink 編碼送出 | 有 |
| 等待 PX4 | lockstep 下每個物理步都等 PX4 回傳 `HIL_ACTUATOR_CONTROLS` 才繼續 | 沒有，取決於 PX4 的計算與通訊延遲 |

假設四部分依序執行，Python 佔每幀的比例是 p 時，Python 降到零最多快 1 ÷ (1 − p) 倍。量測結果顯示渲染與其他三部分重疊執行，實際上限比這個低，見「渲染解析度掃描」。

## 架構

![三種實作的每個物理步](docs/images/architecture.svg)

| 實作 | `fly.py --impl` | 物理步回呼 | 讀機身狀態、施力 | 感測器、推力與阻力、MAVLink |
| --- | --- | --- | --- | --- |
| 移植後的 Pegasus | `py` | Python | Python，`isaacsim.core.experimental.prims` | Python（numpy、pymavlink） |
| 第 1 級：PyO3 模組 | `rs` | Python | Python，同上 | Rust，`pegasus_rs.Core.step` |
| 第 2 級：Kit 原生外掛 | `kit` | C++，`IPhysicsSimulation::subscribePhysicsOnStepEvents` | C++，tensor view | Rust，同一份核心經 C ABI 呼叫 |

- 第 1 級（[rust/pegasus-rs](rust/pegasus-rs/README.md)）：Python 回呼每個物理步呼叫一次 `Core.step`。Isaac 的讀寫留在 Python。
- 第 2 級（[rust/pegasus-kit](rust/pegasus-kit/README.md)）：Python 只在開始時以 ctypes 載入 `libpegasus_kit.so` 並呼叫一次 `pegasus_kit_attach`。之後整個物理步由 C++ 薄殼處理，不經過 Python。Isaac 6.2 映像沒有物理介面的 C++ 標頭，也沒有編譯器；標頭取自 packman 套件 `omni_physics` 110.4.4，版本依 IsaacSim v6.2.0 的 `deps/omni-physics.packman.xml`。
- 移植後的 Pegasus（[drone/pegasus](drone/pegasus/UPSTREAM.md)）：Isaac 6.2 已移除 `dynamic_control` 與 `omni.isaac.*`，讀狀態與施力改用 `isaacsim.core.experimental.prims` 的批次 API，四個物理回呼併成一個。這個 repo 的第一個 commit 是上游原版，第二個 commit 含移植的修改，`git log -p -- drone/pegasus` 可看差異。
- Isaac 端的進入點是 [drone/sitl/fly.py](drone/sitl/fly.py)：載入場景與 Iris，依 `--impl` 選實作，記錄每幀耗時，`--profile` 時記錄各段時間，`--video` 時存追蹤相機影格。
- CARLA 端的進入點是 [carla/fly_carla.py](carla/fly_carla.py)：`pegasus_rs.Core` 加上 Rust 剛體積分（[rigid.rs](rust/pegasus-rs/src/rigid.rs)），每幀把位姿送給 CARLA，CARLA 以同步模式渲染。見「CARLA UE 直接接 pegasus-rs」。

## 量測條件

- 測試主機：Intel Core i7-14700、RTX 2000 Ada 16 GB，NVIDIA 驅動 595.99.02。
- 軟體：Isaac Sim 6.2.0（`nvcr.io/nvidia/isaac-sim:6.2.0` 加 pymavlink 2.4.50）、PX4 v1.18.0 SITL（commit `935addf1d6bec6e955b155494a52e7eb4b750eb3`，機架 `gazebo-classic_iris`）、Iris 四旋翼。
- 量測用的執行腳本把 Isaac 容器限制在 6 個 CPU，`fly.py` 的 `limit_cpu_threads` 也是 6。
- 物理 250 Hz、渲染 60 Hz（Pegasus 預設），一台 1280 × 720 RTX 相機（Kit 視埠），解析度掃描除外。
- 航線：起飛到 2 m、懸停 10 s、飛邊長 5 m 的方形（北、東、南、西）、降落，由 [drone/sitl/mission_px4.py](drone/sitl/mission_px4.py) 經 MAVLink 上傳給 PX4。
- 每幀指 1/60 s 模擬時間，含一次渲染與約 4 個物理步。每幀時間從第 5 模擬秒起算。
- 主機的 `nvidia-smi` 每 0.5 s 記錄 VRAM、GPU 使用率與功耗。每輪開跑前 GPU 上沒有其他行程。
- 每個條件跑 1 到 4 輪，表中是多輪平均；VRAM 是多輪中的最高值。

| 條件 | 場景 | 渲染 | 飛控 | 回答的問題 |
| --- | --- | --- | --- | --- |
| P1 | 空地 | 開 | PX4 SITL，lockstep | 基準 |
| P2 | Town01 USD | 開 | PX4 SITL，lockstep | 主要條件 |
| P3 | Town01 USD | 關，只跑物理 | PX4 SITL，lockstep | 不渲染時的 CPU 路徑 |
| P4 | Town01 USD | 開 | 不接飛控，旋翼固定轉速 | 去掉等待 PX4 |

Town01 USD 是從 CARLA 1.0 的 Town01 自行轉出的簡化場景：OpenDRIVE 產生的路面網格（路面 33,430 個三角形、標線 66,528 個）加 6,783 個環境物件外框方塊，不含 CARLA 原本的模型與材質。另一版用 CARLA 原本的模型、材質與貼圖，結果見「CARLA 資產版 Town01」一節。

## 實驗結果

### 每幀拆解（P1 到 P4）

單位 ms。資料來源 [docs/results/profile-pegasus.json](docs/results/profile-pegasus.json) 與 [docs/results/rust-kit-plugin.json](docs/results/rust-kit-plugin.json)。

| 條件 | 實作 | 輪數 | 每幀平均 | 每幀 p95 | 即時率 | 即時率相對 py | 回呼內計算 | 等待 PX4 | VRAM 峰值 | GPU 使用率 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| P1 空地 | py | 1 | 13.31 | 19.48 | 1.25 | 1 | 7.82 | 0.36 | 1,364 MiB | 42.5% |
| P1 空地 | rs | 1 | 9.79 | 15.36 | 1.71 | 1.374 | 3.65 | 0.04 | 1,492 MiB | 54.5% |
| P1 空地 | kit | 1 | 8.07 | 12.30 | 2.05 | 1.647 | 0.09 | 0.02 | 1,504 MiB | 60.2% |
| P2 Town01 | py | 2 | 14.19 | 19.94 | 1.17 | 1 | 8.36 | 0.38 | 1,487 MiB | 43.5% |
| P2 Town01 | rs | 4 | 8.81 | 12.06 | 1.88 | 1.611 | 3.53 | 0.02 | 1,756 MiB | 58.6% |
| P2 Town01 | kit | 3 | 8.38 | 12.20 | 1.98 | 1.691 | 0.09 | 0.02 | 1,495 MiB | 61.3% |
| P3 Town01 不渲染 | py | 1 | 12.27 | 15.60 | 1.35 | 1 | 8.07 | 0.37 | 1,444 MiB | 1.0% |
| P3 Town01 不渲染 | rs | 1 | 6.85 | 8.26 | 2.40 | 1.778 | 3.51 | 0.02 | 1,412 MiB | 1.5% |
| P3 Town01 不渲染 | kit | 1 | 3.45 | 5.29 | 4.76 | 3.521 | 0.11 | 0.02 | 1,700 MiB | 0.1% |
| P4 Town01 固定推力 | py | 2 | 12.58 | 17.66 | 1.32 | 1 | 6.98 | 0 | 1,229 MiB | 21.3% |
| P4 Town01 固定推力 | rs | 2 | 8.90 | 11.92 | 1.87 | 1.415 | 3.49 | 0 | 1,485 MiB | 24.3% |
| P4 Town01 固定推力 | kit | 1 | 8.33 | 11.58 | 1.99 | 1.509 | 0.04 | 0 | 1,229 MiB | 21.7% |

- 即時率是模擬秒數除以牆鐘秒數。即時率相對 py 取自 JSON 的 `realtime_speedup_vs_py`。
- 回呼內計算：py 是 Pegasus Python；rs 是 Isaac 讀寫的 Python 部分加 Rust 核心（含 PyO3 轉換）；kit 是 C++ 回呼的讀取、Rust、施力。都扣掉等待 PX4。
- 等待 PX4 在 py 含 pymavlink 的收訊解析；rs 與 kit 只計純等待，約 0.02 ms。
- P3 每幀扣掉回呼內計算與等待 PX4，是 PhysX 與 Kit 更新迴圈：py 3.83、rs 3.32、kit 3.32 ms。

P2 的 py 每幀中，Pegasus Python 佔 8.36 ms（59%）：讀狀態 2.41、感測器 2.42、推力阻力與施力 2.18、交給 backend 0.82、MAVLink 送出 0.34 ms。第 1 級把回呼內計算降到 3.53 ms，其中 Rust 核心含 PyO3 轉換 0.09 ms，其餘是 Python 端的 Isaac 讀取與施力；py-spy 顯示這段集中在 `RigidPrim.apply_forces_and_torques_at_pos`（31%）、`get_world_poses`（30%）與 warp 陣列的 `__getitem__`（29%）。第 2 級把這段也移出 Python，每個物理步的 C++ 回呼 26.6 µs：讀取 1.1、Rust 含等待 PX4 18.9、施力 6.7 µs。

### 渲染解析度掃描

P2 改變 Kit 視埠解析度（`fly.py --res`），每幀平均，單位 ms：

| 解析度 | py | rs | kit | kit 的 GPU 使用率 | kit 的 VRAM 峰值 |
| --- | --- | --- | --- | --- | --- |
| 640 × 360 | 13.70 | 8.58 | 5.16 | 43.3% | 1,259 MiB |
| 1280 × 720 | 14.19 | 8.81 | 8.38 | 61.3% | 1,495 MiB |
| 1920 × 1080 | 16.62 | 16.78 | 16.86 | 75.7% | 1,828 MiB |
| 2560 × 1440 | 28.96 | 31.07 | 28.95 | 84.6% | 2,411 MiB |

- 三種實作在 1920 × 1080 以上每幀接近（16.62 到 16.86 ms、28.95 到 31.07 ms），這時每幀由渲染決定，改寫 Pegasus 沒有差別。
- kit 不渲染（P3）每幀 3.45 ms，開渲染（P2）是 8.38 ms。多出的 4.9 ms 遠大於 py 與 rs 開渲染後多出的約 1.9 ms。渲染管線與物理、Python 重疊執行，CPU 路徑短於渲染管線時，主執行緒等渲染。
- 每幀近似兩條路徑取較長者：CPU 路徑（物理、Pegasus、等待 PX4，加主執行緒約 1.9 ms 的渲染開銷）與渲染管線。kit 的 CPU 路徑最短，它的 P2 每幀近似渲染管線：1280 × 720 是 8.38 ms，1920 × 1080 是 16.86 ms。
- p = 59% 時 1 ÷ (1 − p) 是 2.43 倍，這是四部分依序執行的假設。因為重疊，1280 × 720 時 py 改寫的實際上限是每幀降到渲染管線為止，約 14.19 ÷ 8.38 = 1.69 倍，kit 已達到。
- 1280 × 720 時 kit 的 GPU 使用率 61.3%。以使用率乘每幀估計，渲染管線 8.38 ms 中 GPU 忙約 5.1 ms，其餘是渲染端的 CPU 工作或等待。
- 640 × 360 到 2560 × 1440 的 VRAM 峰值 1.2 到 2.4 GB。

### CARLA 資產版 Town01

另一版 Town01 從 CARLA 1.0 內容包擷取 Town01_Opt 原本的網格、材質、貼圖與擺放，轉成 USD：約 146 萬個三角形，原始關卡的 7,670 個擺放轉出 7,669 個（缺天空球，以天光取代）。用途是看場景複雜度對每幀的影響，並和 CARLA（UE 5.8）在同一視角比較渲染。擷取與轉換工具不在這個 repo。

![同視角對照：左 CARLA 1.0 Epic，右 Isaac 6.2 RTX](docs/images/town01-carla-compare.jpg)

左欄 CARLA 1.0（Epic 畫質，ClearNoon 天氣），右欄 Isaac 6.2（RTX 預設設定），1280 × 720、水平視角 90°，由上而下是起飛點斜視、起飛點朝東、起飛點朝北、俯視、市區。Isaac 沒有 CARLA 的雲、霧與遠山：遠山輪廓由 UE 材質在著色器內產生，打包版的材質沒有節點圖可轉。地形只用一種草地貼圖，路面貼花沒有轉。Isaac 畫面中的灰色小方塊是落地測試丟下的方塊。

只渲染、不飛行，起飛點斜視，600 幀。兩邊都把每一幀影像交到用戶端：CARLA 是同步模式下 `world.tick()` 到用戶端收到影格（含 TCP 傳輸），Isaac 是 `world.step(render=True)` 加 rgb 標註器取像。

| | CARLA 1.0 Epic | Isaac 6.2 RTX |
| --- | --- | --- |
| 每幀平均 | 29.82 ms | 33.99 ms |
| 每幀 p50 | 27.33 ms | 33.85 ms |
| 每幀 p95 | 51.96 ms | 35.88 ms |
| VRAM 峰值 | 11,808 MiB | 3,882 MiB |

PX4 SITL 飛同一條航線，P2 與 P3 的條件同上。方塊版在同一時段重跑當對照。

| 每幀（ms） | 方塊版 P2 | CARLA 資產版 P2 | 方塊版 P3 | CARLA 資產版 P3 |
| --- | --- | --- | --- | --- |
| py | 21.01 | 19.27 | 16.16 | 16.23 |
| rs | 12.94 | 14.44 | 9.27 | 9.44 |
| kit | 9.74 | 13.86 | 4.84 | 4.55 |

- 不渲染時兩個場景每幀相同，CARLA 資產版的三角網格碰撞體沒有拖慢 PhysX。
- 開渲染後差在渲染管線：kit 的 P2 每幀近似渲染管線，從 9.74 ms 升到 13.86 ms，仍在 16.67 ms 內。rs 的 CPU 路徑約 9.4 ms，也被渲染管線卡住，所以 rs 與 kit 只差 0.6 ms。
- CARLA 資產版 P2 的即時率：py 0.87、rs 1.15、kit 1.19；VRAM 峰值 3,168 到 3,179 MiB，方塊版 1,380 到 1,512 MiB。
- 這組在 2026-12-08 量測，主機上有其他人的 CPU 工作（負載 4 到 6），Python 版的物理回呼計算是 9.9 到 11.1 ms，上面「每幀拆解」表是 8.36 ms。所以本節只比同時段的數字，不和上面的表混用。每輪開跑前 GPU 上沒有其他行程。

資料在 [sitl-town01-carla.json](docs/results/sitl-town01-carla.json) 與 [town01-carla-assets.json](docs/results/town01-carla-assets.json)。

### CARLA UE 直接接 pegasus-rs

同一份 Rust 核心改接 CARLA 1.0（UE 5.8）的 Town01_Opt。CARLA 沒有多旋翼的物理，剛體改在 Rust 內積分（[rigid.rs](rust/pegasus-rs/src/rigid.rs)：半隱式 Euler，每個物理步 4 個子步，地面以平面處理）；CARLA 以同步模式每秒 60 幀，只負責渲染。[carla/fly_carla.py](carla/fly_carla.py) 每幀依序：

1. `Core.advance`：跑完這一幀的約 4 個物理步。每步算感測值送給 PX4、等 PX4 回覆馬達命令，再換算成力與力矩並積分剛體。
2. 以一次 `client.apply_batch` 送出機身與追蹤相機的位姿。
3. `world.tick()`。
4. 有相機時，等這一幀的影像送到用戶端。

| 參數 | 值 | 來源 |
| --- | --- | --- |
| 質量 | 1.62 kg | Isaac 懸停時 Σ kf·ω² ÷ g，ω 為 665.0、698.4、669.6、693.7 rad/s |
| 慣量、旋翼位置 | Pegasus 的 Iris 參數 | 推力施在旋翼位置，力矩 r × F；反扭矩加在偏航軸 |
| 質心 | 機身原點 | Isaac 懸停時力矩不平衡不超過 0.02 N·m |

座標換算是 ENU (e, n, u) = CARLA (x, −y, z)。CARLA 1.0 的道具沒有無人機，機身以白色塑膠袋道具 `static.prop.plasticbag` 代替。

三輪都飛完同一條航線，lockstep 逾時 0 次：

| 收據 | 設定 | 真值最高 | 方形（東 × 北） | 角點最小距離 |
| --- | --- | --- | --- | --- |
| `carla-fly-cam-20261208-142909` | 追蹤相機 1280 × 720，每幀等影像 | 2.06 m | 5.20 × 5.19 m | 0.10 到 0.15 m |
| `carla-fly-norender-20261208-143307` | 無相機，`no_rendering_mode` | 2.05 m | 5.24 × 5.20 m | 0.09 到 0.14 m |
| `carla-fly-video-20261208-143451` | 追蹤相機加錄影 | 2.04 m | 5.21 × 5.22 m | 0.10 到 0.14 m |

每幀耗時（模擬 5 s 之後，ms）：

| 收據 | 每幀平均 | p95 | advance | 送位姿 | tick | 等影像 | 換算即時率 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 追蹤相機 | 25.33 | 49.89 | 0.56 | 0.15 | 1.13 | 23.50 | 0.66 |
| 不渲染 | 0.85 | 3.32 | 0.28 | | 0.52 | | 19.6 |
| 錄影 | 25.70 | 51.57 | 0.69 | | 1.18 | 23.68 | 0.65 |

- `advance` 內 Rust 核心每幀 0.55 ms，其中等待 PX4 0.45 ms；剛體積分加其他不到 0.01 ms。
- 追蹤相機時，每幀 93% 在等影像送到用戶端。CARLA 的 VRAM 峰值 11,690 MiB。

Isaac 在 CARLA 資產版 Town01、同一條航線，追蹤相機 1280 × 720 也每幀讀回影像（`fly.py --chase-readback`，不存檔），口徑相同：

| 組合 | 每幀平均 | p95 | 換算即時率 | VRAM 峰值 |
| --- | --- | --- | --- | --- |
| CARLA ＋ pegasus-rs（Rust 積分） | 25.33 ms | 49.89 ms | 0.66 | 11,690 MiB |
| Isaac ＋ kit | 27.74 ms | 50.54 ms | 0.60 | 3,649 MiB |
| Isaac ＋ rs | 29.22 ms | 68.30 ms | 0.57 | 3,649 MiB |

這組量測時主機上有他人的 CPU 工作，CARLA 三輪開始時負載 5.2 到 10.0，Isaac 兩輪 7.2 到 7.9；GPU 上沒有其他行程。只比同時段的數字。資料在 [carla-ue-pegasus-rs.json](docs/results/carla-ue-pegasus-rs.json)。

### 計算結果的對照

| 對照 | 方法 | 結果 | 資料 |
| --- | --- | --- | --- |
| Rust 核心對原版 Python | 原版的 State、Multirotor、四個感測器與 backend 在容器內執行，Isaac 以假模組替代；三組各 10,000 步隨機輸入 | float64 最大相對誤差 6.483e-12、8.616e-13、2.921e-13，整數欄位全相等；推力、力矩、旋翼動畫逐位元相同 | [compare.json](rust/pegasus-rs/results/compare.json) |
| MAVLink 位元組 | 原版 backend 與 Rust 核心各接一個假 PX4，同種子、lockstep，600 步 | HIL_SENSOR、HIL_GPS 共 1,198 框的原始位元組全部相同 | [mavlink.json](rust/pegasus-rs/results/mavlink.json) |
| C ABI 對 PyO3 | 同一份 Rust 核心經 C ABI 與經 PyO3 各跑三組，每組 10,000 步 | forces、torques、rotor_anim、SensorMsg 與模擬真值 42 欄位、status 不同的步數都是 0，比較 64 位元樣式 | [compare_capi.json](rust/pegasus-kit/results/compare_capi.json) |
| 單步耗時（離線） | 開發用筆電 Intel Core Ultra 7 165U，不連 PX4，10,000 步 × 3 輪 | 原版 Python 每步平均 522.77 µs，Rust 2.36 µs | [bench.json](rust/pegasus-rs/results/bench.json) |

另外，以這個 repo 的原始碼在容器內重建兩個產物，sha256 與量測時使用的相同：`pegasus_rs.cpython-312-x86_64-linux-gnu.so` 是 `d295bba842aed89fbf544899bb2ff41b72b1c1a3230d60b8bf64469c96a076ba`（含 `rigid.rs`，CARLA 飛行用這一版），加入 `rigid.rs` 之前是 `bc24fbec42b1b7cbf2557bddf9c355b1a341b62478dcd44ff69168916c42ba76`（commit `4a7d4ba` 的原始碼重建可得）；`libpegasus_kit.so` 是 `334dc15b94025ff512c77ceeba70e5529528fc934a934762d180364ff4e6fe51`，加入 `rigid.rs` 前後相同。

### 飛行準確度

PX4 SITL 每次都飛完航線並在降落後 disarm。以 Isaac 的機身真值計算，原點是起飛點。角點最小距離是軌跡到北、東北、東三個角點（高度 2 m）的最小 3D 距離。

| 實作 | 條件 | 收據 | 真值最高 | 飛行範圍 東西 × 南北 | 角點最小距離 北、東北、東 |
| --- | --- | --- | --- | --- | --- |
| py | P2 | `prof-P2-20261207-205903` | 2.066 m | 5.243 × 5.225 m | 0.138、0.100、0.118 m |
| py | P2 | `profpy2-P2-20261207-211430` | 2.105 m | 5.233 × 5.180 m | 0.162、0.121、0.115 m |
| rs | P2 | `profrs-P2-20261207-210925` | 2.088 m | 5.224 × 5.157 m | 0.163、0.169、0.116 m |
| rs | P2 | `profrs2-P2-20261207-211542` | 2.099 m | 5.237 × 5.188 m | 0.154、0.157、0.115 m |
| rs | Town01 錄影 | `sitl-town01-rs-20261207-212636` | 2.092 m | 5.228 × 5.202 m | 0.152、0.145、0.120 m |
| kit | P2 | `profkit-P2-20261207-213636` | 2.082 m | 5.235 × 5.180 m | 0.149、0.156、0.114 m |
| kit | P2 | `profkit-P2-20261207-213754` | 2.097 m | 5.217 × 5.204 m | 0.146、0.141、0.103 m |
| kit | P2 | `profkit-P2-20261207-214054` | 2.101 m | 5.261 × 5.192 m | 0.130、0.151、0.105 m |
| kit | P1 | `profkitb-P1-20261207-214645` | 2.107 m | 5.217 × 5.218 m | 0.133、0.162、0.110 m |
| kit | P3 | `profkitb-P3-20261207-214738` | 2.099 m | 5.218 × 5.234 m | 0.152、0.157、0.117 m |

三種實作的角點最小距離都在 0.10 到 0.17 m。kit 的物理步回呼次數等於 Rust step 次數（P2 每輪 12,241 次），lockstep 逾時、讀取失敗、施力失敗都是 0。同一實作重跑，最終位置也差到 3 cm，所以只比航點與範圍，沒有逐幀比對軌跡。資料在 [rust-hotpath.json](docs/results/rust-hotpath.json)、[rust-kit-plugin.json](docs/results/rust-kit-plugin.json) 與 [sitl-town01-rs.json](docs/results/sitl-town01-rs.json)。

### 序列埠 HITL 的送出成本

同一套 Pegasus 也可以經序列埠接飛控板：NUCLEO-F767ZI 跑自寫的 Rust 飛控韌體，經 ST-LINK 虛擬序列埠 921600 baud 交換 HIL 訊息，不 lockstep。韌體不在這個 repo。不錄影、開剖析時：

| 實作 | 即時率 | MAVLink 送出，每模擬秒 | 真值最高 | 角點最小距離 |
| --- | --- | --- | --- | --- |
| py | 0.82 | 389.8 ms | 2.077 m | 0.058 到 0.066 m |
| rs | 1.89 | 2.4 ms | 2.079 m | 0.054 到 0.060 m |

pymavlink 以 `serial.Serial(device, 1200, timeout=0, ...)` 開序列埠，沒設 `write_timeout`。pyserial 3.5 在這種設定下每次寫完都以 `select` 等序列埠再次可寫，Python 版每個物理步分別送 HIL_SENSOR 與 HIL_GPS，每次都在這裡等。`pegasus-rs` 把同一步的框合成一次寫出，不等可寫。資料在 [hitl-serial-profile.json](docs/results/hitl-serial-profile.json)。kit 沒有跑過序列埠 HITL。

## 影片

錄影時追蹤相機每 2 個渲染幀存一張 1280 × 720 影格，以 30 fps 編碼，影片時間約等於模擬時間。錄影的即時率含取像與 JPEG 編碼，不能和上面的剖析數字比較。kit 沒有錄影。

| 影片 | 場景 | Pegasus 實作 | 飛控 | 收據 | 航線結果 |
| --- | --- | --- | --- | --- | --- |
| [sitl-town01-carla-cruise.mp4](docs/videos/sitl-town01-carla-cruise.mp4) | CARLA 資產版 Town01，俯視，高度 40 m 巡航全鎮 | rs（第 1 級） | PX4 v1.18.0 SITL，lockstep | `sitl-town01-carla-cruise-20261208-144440` | 11 個航點全部到達，水平航程 1,993 m，降落點離起飛點 0.034 m |
| [carla-ue-pegasus-rs.mp4](docs/videos/carla-ue-pegasus-rs.mp4) | CARLA 1.0（UE 5.8）Town01_Opt，Epic，機身以道具代替 | rs 核心加 Rust 剛體積分 | PX4 v1.18.0 SITL，lockstep | `carla-fly-video-20261208-143451` | 真值最高 2.04 m，方形 5.21 × 5.22 m，角點最小距離 0.10 到 0.14 m |
| [sitl-town01-carla.mp4](docs/videos/sitl-town01-carla.mp4) | CARLA 資產版 Town01，起飛點 ENU (168, −62)，機身改白色 | rs（第 1 級） | PX4 v1.18.0 SITL，lockstep | `sitl-town01-carla-video-20261208-131420` | 真值最高 2.22 m，方形 5.20 × 5.21 m，角點最小距離 0.20 到 0.23 m |
| [sitl-town01-rs.mp4](docs/videos/sitl-town01-rs.mp4) | Town01，起飛點 ENU (168, −62) | rs（第 1 級） | PX4 v1.18.0 SITL，lockstep | `sitl-town01-rs-20261207-212636` | 真值最高 2.09 m，方形 5.23 × 5.20 m，角點最小距離 0.12 到 0.15 m |
| [sitl-empty.mp4](docs/videos/sitl-empty.mp4) | 空地 | py | PX4 v1.18.0 SITL，lockstep | `sitl-empty-20261207-201825` | 真值最高 2.11 m，方形 5.21 × 5.20 m |
| [rust-fc-sitl.mp4](docs/videos/rust-fc-sitl.mp4) | 空地 | py | 自寫 Rust 飛控的主機版，經 TCP 4560，lockstep，航線內建在飛控 | `rust-fc-sitl-20261207-203526` | 真值最高 2.08 m，方形 5.17 × 5.17 m，角點最小距離 0.055 到 0.062 m |
| [drone-hitl.mp4](docs/videos/drone-hitl.mp4) | 空地 | py | NUCLEO-F767ZI 上的 Rust 飛控韌體，序列埠 HITL，航線內建在飛控 | `drone-hitl-20261207-204323` | 真值最高 2.08 m，方形 5.18 × 5.17 m，角點最小距離 0.052 到 0.056 m |

後兩支的飛控是自寫的 Rust 程式，原始碼不在這個 repo；Isaac 端都是移植後的 Python 版 Pegasus。

### CARLA 資產版 Town01 俯視巡航，pegasus-rs 第 1 級，PX4 SITL

<p>
<img src="docs/images/sitl-town01-carla-cruise-t60s.jpg" width="32%" alt="俯視巡航，第 60 秒，北側道路">
<img src="docs/images/sitl-town01-carla-cruise-t150s.jpg" width="32%" alt="俯視巡航，第 150 秒，南側道路">
<img src="docs/images/sitl-town01-carla-cruise-t250s.jpg" width="32%" alt="俯視巡航，第 250 秒，東側道路">
</p>

第 60、150、250 秒。設定如下：

- 航線 [drone/sitl/routes/town01-cruise.json](drone/sitl/routes/town01-cruise.json)：11 個航點取自 `Town01.xodr` 的道路參考線，從起飛點爬到 40 m，繞外圈道路一圈，再走中段道路回起飛點降落。任務腳本以 `MAV_CMD_DO_CHANGE_SPEED` 把地速設成 10 m/s。
- 主畫面：機身正上方 35 m 往下拍，畫面上方朝北（`--chase-mode topdown`）。
- 右上角：機上相機，480 × 270，朝前下傾 30°（`--onboard-cam 480 270`）。
- 右下角：開錄前在 320 m 高拍一張全鎮俯視當小地圖，橘線是軌跡（`--overview --inset-map`）。

巡航段的水平速度中位數 9.28 m/s，含轉角前的減速。錄影時每兩幀讀回兩台相機並合成小地圖，即時率 0.42。這一輪 PX4 v1.18.0 在懸停項目結束時，回報的是緊接其後的 DO_CHANGE_SPEED 序號；任務腳本把兩者任一回報都算到達。資料在 [sitl-town01-carla-cruise.json](docs/results/sitl-town01-carla-cruise.json)。

### CARLA 1.0 UE，pegasus-rs 加 Rust 剛體積分，PX4 SITL

<p>
<img src="docs/images/carla-ue-pegasus-rs-t12s.jpg" width="48%" alt="CARLA 1.0 Town01_Opt，第 12 秒，機身以白色塑膠袋道具代替">
<img src="docs/images/carla-ue-pegasus-rs-t30s.jpg" width="48%" alt="CARLA 1.0 Town01_Opt，第 30 秒，沿方形航線飛行">
</p>

第 12、30 秒。CARLA 1.0 Epic 畫質、ClearNoon 天氣，機身以 `static.prop.plasticbag` 代替，旋翼不轉。錄影時即時率 0.55（整輪，含伺服器載入）。

### CARLA 資產版 Town01，pegasus-rs 第 1 級，PX4 SITL

<p>
<img src="docs/images/sitl-town01-carla-t8s.jpg" width="32%" alt="CARLA 資產版 Town01，第 8 秒，人行道上的起飛點">
<img src="docs/images/sitl-town01-carla-t30s.jpg" width="32%" alt="CARLA 資產版 Town01，第 30 秒，沿方形航線飛行">
<img src="docs/images/sitl-town01-carla-t42s.jpg" width="32%" alt="CARLA 資產版 Town01，第 42 秒，飛行中">
</p>

第 8、30、42 秒。Iris 原本的深色機身在路面上不易辨識，`fly.py --body-color` 預設改成白色。錄影時即時率 0.49。

### Town01，pegasus-rs 第 1 級，PX4 SITL

<p>
<img src="docs/images/sitl-town01-rs-t12s.png" width="32%" alt="Town01，第 12 秒，懸停在路面上方">
<img src="docs/images/sitl-town01-rs-t30s.png" width="32%" alt="Town01，第 30 秒，沿方形航線飛行">
<img src="docs/images/sitl-town01-rs-t40s.png" width="32%" alt="Town01，第 40 秒，經過方塊建物旁">
</p>

第 12、30、40 秒。

### 空地，Python 版 Pegasus，PX4 SITL

<p>
<img src="docs/images/sitl-empty-t10s.png" width="48%" alt="空地，第 10 秒，爬升中，地面有機影">
<img src="docs/images/sitl-empty-t34s.png" width="48%" alt="空地，第 34 秒，沿方形航線飛行">
</p>

第 10、34 秒。橘色柱是航線四角外側 1 m 的標記，不參與碰撞。

### 空地，Python 版 Pegasus，Rust 飛控主機版

<p>
<img src="docs/images/rust-fc-sitl-t13s.png" width="48%" alt="空地，第 13 秒，起飛">
<img src="docs/images/rust-fc-sitl-t30s.png" width="48%" alt="空地，第 30 秒，沿方形航線飛行">
</p>

第 13、30 秒。

### 空地，Python 版 Pegasus，Rust 飛控韌體 HITL

<p>
<img src="docs/images/drone-hitl-t13s.png" width="48%" alt="空地，第 13 秒，起飛">
<img src="docs/images/drone-hitl-t30s.png" width="48%" alt="空地，第 30 秒，沿方形航線飛行">
</p>

第 13、30 秒。

## 建置與執行

需求：Linux、Docker、NVIDIA 驅動與 NVIDIA Container Toolkit，GPU 要符合 Isaac Sim 6.2 的需求。所有建置與測試都在容器內進行。

### 映像

```sh
docker build -t ct1-isaac:6.2.0-mav drone/isaac            # Isaac 6.2 加 pymavlink、pyserial、py-spy
docker build --build-arg JOBS=8 -t ct1-px4-sitl:v1.18.0 drone/px4
docker build -t ct1-mav:2.4.50 drone/sitl/mav               # 任務腳本與影片編碼
```

### pegasus-rs 與 pegasus-kit

```sh
# 第 1 級：產出 rust/pegasus-rs/py/pegasus_rs.cpython-312-x86_64-linux-gnu.so
rust/pegasus-rs/tools/build.sh --fetch      # 依 Cargo.lock 下載 crate（開網路）
rust/pegasus-rs/tools/build.sh --test       # Rust 單元測試
rust/pegasus-rs/tools/build.sh
(cd rust/pegasus-rs && docker build -t ct1-pegrs-py:3.12-r1 -f docker/Dockerfile.py docker/)
rust/pegasus-rs/tools/test.sh compare       # 與原版 Pegasus 對拍

# 第 2 級：產出 rust/pegasus-kit/out/libpegasus_kit.so
rust/pegasus-kit/tools/build.sh --image     # 建置映像（g++ 12、7zip）
rust/pegasus-kit/tools/build.sh --fetch     # 下載 omni_physics 標頭並核對 sha256
# vendor/kit-dev-include.tgz 要從 Isaac 6.2 映像打包，見 rust/pegasus-kit/README.md
rust/pegasus-kit/tools/build.sh
rust/pegasus-kit/tools/test.sh compare      # C ABI 與 PyO3 逐位元對照
```

### 飛一次 P2

PX4 SITL、任務腳本、Isaac 三個容器以 host 網路互連：Pegasus 在 TCP 4560 等 PX4 連入，任務腳本在 UDP 14540 收 PX4 的訊息。下面的指令整理自量測用的執行腳本，參數相同。

```sh
REPO=$PWD
OUT=$PWD/receipts/p2-kit
ASSETS=/path/to/town01        # 內含 town01.usda；空地（--scene empty）不需要
mkdir -p "$OUT" "$PWD/cache/isaac/home" "$PWD/cache/isaac/portable"

# 1. PX4 SITL
docker run --rm -d --name px4-sitl --network host --user "$(id -u):$(id -g)" \
  --tmpfs /work:rw,exec,size=256m,mode=1777 -w /work -e HOME=/work \
  -e PX4_SIM_MODEL=gazebo-classic_iris ct1-px4-sitl:v1.18.0 \
  /px4/build/px4_sitl_default/bin/px4 -d /px4/build/px4_sitl_default/etc -s etc/init.d-posix/rcS -w /work

# 2. 任務腳本：等 PX4 就緒、上傳航線、arm；結束時寫 $OUT/mission_done
docker run --rm -d --name px4-mission --network host --user "$(id -u):$(id -g)" \
  -v "$REPO/drone/sitl":/app:ro -v "$OUT":/out ct1-mav:2.4.50 \
  python3 -I /app/mission_px4.py --out /out

# 3. Isaac 加 Pegasus；看到 mission_done 後結束
docker run --rm --init --network host --gpus all --shm-size 2g --cpus 6 --memory 20g \
  --user "$(id -u):$(id -g)" --group-add 1234 --workdir /tmp --tmpfs /tmp:rw,exec,size=4g \
  -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=N -e HOME=/cache/home -e XDG_CACHE_HOME=/cache/xdg \
  -e PEGASUS_SKIP_NVIDIA_ASSETS=1 -e WARP_CACHE_PATH=/cache/warp -e ISAAC_THREADS=6 -e MPLCONFIGDIR=/tmp/mpl \
  -v "$REPO":/repo:ro -v "$OUT":/out -v "$PWD/cache/isaac":/cache -v "$ASSETS":/assets:ro \
  --entrypoint /isaac-sim/python.sh ct1-isaac:6.2.0-mav /repo/drone/sitl/fly.py \
  --out /out --portable-root /cache/portable --fc px4 --done-file mission_done \
  --impl kit --scene town01 --town01-usd /assets/town01.usda --spawn 168 -62 0.07 \
  --profile --duration 150

docker stop px4-sitl
```

- `--impl py|rs|kit` 選實作；`--no-render` 是 P3；`--fc fixed` 不接飛控，是 P4；`--res W H` 改渲染解析度；`--video` 存追蹤相機影格到 `$OUT/video/`。
- 以非 `isaac-sim` 使用者執行時，SimulationApp 預設的 portable 模式要寫映像內的 `/isaac-sim/kit` 而失敗；帶 `--portable-root` 後改寫到掛載的快取目錄。
- `PEGASUS_SKIP_NVIDIA_ASSETS=1` 讓 Pegasus 匯入時不查 NVIDIA 資產伺服器，Isaac 容器可以不開對外網路。
- 輸出：`fly.json`（即時率、每幀統計、剖析）、`frames.csv`（每幀牆鐘與真值位置）、`mission.json`、`traj.csv`。
- 影格編碼：`docker run --rm --network none --user "$(id -u):$(id -g)" -v "$OUT":/out ct1-mav:2.4.50 ffmpeg -framerate 30 -i /out/video/%06d.jpg -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p /out/video.mp4`。
- 彙整：[drone/sitl/summarize.py](drone/sitl/summarize.py) 把一次飛行整理成結果 JSON，[drone/sitl/summarize_profile.py](drone/sitl/summarize_profile.py) 彙整多輪剖析，用法見檔頭。GPU 數字來自主機上另跑的 `nvidia-smi --query-gpu=timestamp,memory.used,utilization.gpu,power.draw --format=csv,noheader,nounits -lms 500 > $OUT/gpu.csv`。

### CARLA 上飛一次

CARLA 伺服器、PX4 SITL、任務腳本、CARLA 用戶端四個容器。Town01_Opt 在 CARLA 1.0 的 AdditionalMaps 內容包裡，伺服器以 `-carla-packs` 唯讀掛載。

```sh
REPO=$PWD
OUT=$PWD/receipts/carla-fly
PACKS=/path/to/packs          # 內含解開的 AdditionalMaps/（AdditionalMaps_1.0.tar.gz）
mkdir -p "$OUT" build/carla-client

# 用戶端映像：carla wheel 取自伺服器映像
cp carla/client/Dockerfile build/carla-client/
docker run --rm --network none --user "$(id -u):$(id -g)" -v "$PWD/build/carla-client":/out \
  --entrypoint bash carlasim/carla:1.0 -c "cp PythonAPI/carla/dist/carla-1.0-cp312-cp312-linux_x86_64.whl /out/"
docker build -t ct1-carla-client:1.0 build/carla-client

# 1. CARLA 伺服器，RPC 只開在 127.0.0.1
docker run -d --rm --name carla --gpus all -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -p 127.0.0.1:2000-2002:2000-2002 -v "$PACKS":/packs:ro \
  carlasim/carla:1.0 bash CarlaUnreal.sh -RenderOffScreen -nosound -quality-level=Epic -carla-packs=/packs

# 2. PX4 SITL 與任務腳本：同「飛一次 P2」的第 1、2 步

# 3. 用戶端：pegasus-rs 算感測器、推力、MAVLink 並積分剛體；CARLA 同步模式 60 Hz 只渲染
docker run --rm --network host --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONUNBUFFERED=1 \
  --tmpfs /tmp:rw,size=1g,mode=1777 \
  -v "$REPO/carla":/app:ro -v "$REPO/rust/pegasus-rs/py":/pegrs:ro -v "$OUT":/out \
  ct1-carla-client:1.0 python3 -I /app/fly_carla.py --out /out --pegasus-rs /pegrs --tm-port 8123

docker stop carla px4-sitl
```

- `--camera none --no-rendering` 不渲染；`--video` 錄追蹤相機到 `$OUT/video.mp4`；`--list-props` 列出道具，`--gallery a,b,c` 把道具排成一列拍一張比較圖，這兩項不需要 PX4。
- 輸出：`fly.json`（伺服器版本、地面高度、每幀拆解、`pegasus-rs` 狀態）與 `frames.csv`。彙整用 [carla/summarize_fly.py](carla/summarize_fly.py)。
- Isaac 的對照：`fly.py` 加 `--chase-readback`，追蹤相機每幀讀回影像、不存檔。
- 俯視巡航：任務腳本加 `--route /app/routes/town01-cruise.json --alt 40 --speed 10 --hover 3 --timeout 2400`；`fly.py` 加 `--video --chase-mode topdown --overview --inset-map --onboard-cam 480 270 --duration 600`。彙整用 [drone/sitl/summarize_cruise.py](drone/sitl/summarize_cruise.py)。

## 限制

- 主要量測用的 Town01 USD 是簡化場景。換成 CARLA 原本的模型與材質後，1280 × 720 的渲染管線從 9.74 ms 升到 13.86 ms（同時段量測）；其他場景要重量，量法是用 `--impl kit` 跑 P2，kit 的 CPU 路徑很短，每幀就近似渲染管線。
- 兩版 Town01 USD 與轉檔工具都不在這個 repo。沒有 USD 時可以跑空地（`--scene empty`，P1）。
- 只在一台測試主機量測，每個條件 1 到 4 輪。
- kit 沒有跑過序列埠 HITL，也沒有錄影。kit 的 lockstep 等待不會被 Ctrl-C 中斷，要等逾時或 detach。
- 離線單步耗時是在開發用筆電量的，絕對值會隨負載與時脈變動。
- Pegasus 只以 standalone 方式使用（`fly.py` 直接匯入），Kit 擴充的 UI 沒有移植。
- 影片中的 Rust 飛控（主機版與飛控板韌體）不在這個 repo。
- CARLA 端的剛體只和地面平面接觸，不和建物、樹木碰撞；機身是 CARLA 的道具，外觀與 Iris 不同。

## 目錄

| 路徑 | 內容 |
| --- | --- |
| `rust/pegasus-rs/` | 第 1 級：Rust 核心與 PyO3 介面，feature `capi` 提供 C ABI |
| `rust/pegasus-kit/` | 第 2 級：C++ 薄殼、C 標頭、ctypes 綁定 |
| `rust/mavlite/` | MAVLink 編解碼（no_std），`pegasus-rs` 以 path 依賴使用 |
| `drone/pegasus/` | Pegasus Simulator v5.1.0 與移植到 Isaac 6.2 的修改 |
| `drone/sitl/` | Isaac 端進入點 `fly.py`、`kit_impl.py`、剖析 `prof.py`、任務腳本、航線 `routes/`、彙整工具 |
| `carla/` | CARLA 用戶端 `fly_carla.py`、彙整 `summarize_fly.py`、用戶端映像的 Dockerfile |
| `drone/isaac/`、`drone/px4/`、`drone/sitl/mav/` | 映像的 Dockerfile |
| `docs/results/` | 量測結果 JSON |
| `docs/videos/`、`docs/images/` | 影片、截圖、架構圖 |

## 授權

這個 repo 自己的程式碼採 BSD-3-Clause，見 [LICENSE](LICENSE)；`rust/mavlite` 沿用 MIT（`rust/Cargo.toml`）。`drone/pegasus/` 保留上游的 [LICENSE](drone/pegasus/LICENSE)，移植的修改同樣採 BSD-3-Clause。

| 第三方 | 授權 | 在這個 repo 的形式 |
| --- | --- | --- |
| [Pegasus Simulator](https://github.com/PegasusSimulator/PegasusSimulator) v5.1.0（commit `644da37`） | BSD-3-Clause | `drone/pegasus/` 收錄 `extensions/pegasus.simulator/`，不含展示場景與圖示；`rust/pegasus-rs` 依它改寫 |
| [PX4 Autopilot](https://github.com/PX4/PX4-Autopilot) v1.18.0 | BSD-3-Clause | 不含原始碼，`drone/px4/Dockerfile` 建置時下載。`rust/pegasus-rs/src/geo_tables.rs` 的地磁表（WMM2018）由 Pegasus 的 `geo_mag_utils.py` 轉出，該檔註明表格與 PX4 SITL gazebo 的實作一致 |
| Isaac Sim 6.2 | NVIDIA 授權 | 不含任何檔案，執行時使用 `nvcr.io/nvidia/isaac-sim:6.2.0` 映像 |
| Kit 核心標頭、`omni_physics` 110.4.4 標頭 | NVIDIA 授權 | 不含，建置第 2 級時自行取得；來源與 sha256 見 [rust/pegasus-kit/README.md](rust/pegasus-kit/README.md) |
| [MAVLink](https://github.com/mavlink/mavlink) 訊息定義（commit `3c74ee3`） | MIT | `rust/mavlite/defs/*.xml`，`rust/mavlite/src/generated.rs` 由此產生 |
| pymavlink 2.4.50、pyserial 3.5 | LGPL-3.0、BSD-3-Clause | 不含，映像建置時以 pip 安裝 |
| [CARLA](https://github.com/carla-simulator/carla) 1.0 Town01 | CARLA 專屬素材採 CC-BY（CARLA README 未註明版本）；程式採 MIT | 不含 USD、網格與貼圖，也不含 CARLA 的 Python 用戶端（建置用戶端映像時從 `carlasim/carla:1.0` 取出）。`docs/images/town01-carla-compare.jpg` 左欄與 `carla-ue-pegasus-rs` 的影格與影片是 CARLA 1.0 的渲染畫面；右欄、`sitl-town01-carla` 與 `sitl-town01-carla-cruise` 的影格與影片是 CARLA 素材轉成 USD 後在 Isaac 渲染的畫面，材質與天空有改動，差異見「CARLA 資產版 Town01」一節。素材出處：CARLA Simulator |
