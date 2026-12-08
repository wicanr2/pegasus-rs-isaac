# pegasus-rs 第 1 級：PyO3 模組 `pegasus_rs`

把 Pegasus Simulator v5.1.0（本 repo 移植到 Isaac Sim 6.2 的版本，`drone/pegasus/pegasus.simulator/pegasus/simulator/logic/`）每個物理步的 Python 計算搬進 Rust：狀態換算、推力曲線、線性阻力、IMU、GPS、氣壓計、磁力計、PX4 MAVLink 收送與 lockstep。Isaac 的讀寫（tensor API 取位姿速度、施力、設旋翼 joint 速度）留在 Python。

## 建置與測試

所有步驟都在容器內執行，工作目錄 `rust/pegasus-rs`。

| 步驟 | 指令 | 網路 |
|---|---|---|
| 抓 crate（只在 `Cargo.lock` 變動後） | `tools/build.sh --fetch` | 開 |
| Rust 單元測試（13 項） | `tools/build.sh --test` | 關 |
| 建置 `.so` | `tools/build.sh` | 關 |
| 建測試映像（只需一次） | `docker build -t ct1-pegrs-py:3.12-r1 -f docker/Dockerfile.py docker/` | 開 |
| 驗收 1：與原版逐步對拍 | `tools/test.sh compare` | 關 |
| 驗收 2：MAVLink 位元組與 lockstep | `tools/test.sh mavlink` | 關 |
| 驗收 3：每步耗時 | `tools/test.sh bench` | 關 |

- 建置映像 `rust:1.99.1-slim-bookworm`，以 digest 固定（`tools/env.sh`）。Debian 12 的 glibc 是 2.36。產出的 `.so` 需要的最高符號版本是 `GLIBC_2.34`，低於 Isaac 6.2 容器的 2.39。
- 依賴版本以 `=` 釘死並附 `Cargo.lock`：pyo3 0.30.1、numpy（rust-numpy）0.30.0、libc 0.2.191，加上 path 依賴 `../mavlite`。
- 本目錄自成 workspace。`CARGO_HOME` 是 `.cargo-home/`，target 是 `target/`，兩者都在根目錄 `.gitignore` 內。`rust/` 以唯讀掛載。
- 建置時不需要 Python 直譯器：`tools/pyo3-cp312.cfg` 經 `PYO3_CONFIG_FILE` 指定 CPython 3.12。
- 測試映像 `ct1-pegrs-py:3.12-r1`：Python 3.12.16，套件 numpy 2.3.1、scipy 1.17.0、pymavlink 2.4.50，與 Isaac 6.2 容器相同，見 `docker/requirements.txt`。
- 測試容器把本目錄唯讀掛在 `/w`，只有 `results/` 可寫。Pegasus 原始碼唯讀掛在 `/pegasus`。

### 產物

`py/pegasus_rs.cpython-312-x86_64-linux-gnu.so`。設 `PYTHONPATH=rust/pegasus-rs/py` 後 `import pegasus_rs`。

檔名用 cp312，沒有用 abi3。Isaac 6.2 只帶 Python 3.12，不需要跨版本相容。非 abi3 建置可以用 CPython 的非 Limited API 快速路徑。abi3 版沒有量過，兩者差多少不知道。

## 介面

```python
import pegasus_rs
core = pegasus_rs.Core({"connection": "tcpin:localhost:4560", "lockstep": True})
forces, torques, rotor_anim = core.step(dt, pos_enu, quat_wxyz, lin_vel_enu, ang_vel_enu)
```

| 方法 | 說明 |
|---|---|
| `Core(config=None)` | 建立核心並開始監聽。設定鍵見下表，不認得的鍵丟 `ValueError`。 |
| `step(dt, pos_enu, quat_wxyz, lin_vel_enu, ang_vel_enu)` | 一個物理步，依原版 `_physics_step` 的順序。輸入可以是 float32 或 float64 的 numpy 陣列（元素個數 3、4、3、3，形狀不限），也可以是 Python 序列。回傳 `forces (5,3)`、`torques (5,3)`、`rotor_anim (4,)`，都是 float64。 |
| `stats()` | `{段名: {"ns": 累計奈秒, "calls": 次數}}`。段名見下文。 |
| `reset_stats()` | 各段歸零。 |
| `status()` | 連線與 lockstep 狀態，見下文。 |
| `set_rotor_reference([4])` | 直接指定旋翼參考（rad/s），相當於 `backend.input_reference()`。不連線時用來對拍與做基準測試。 |
| `close()` | 關閉連線、釋放埠，相當於原版 `backend.stop()`。關閉後不能重連，要重連就建新的 `Core`。 |
| `debug_state()` | State、各感測器最近一次輸出、SensorMsg、模擬真值、推力曲線的內部值。對拍用，每次呼叫都建 dict，不要放在每步的熱路徑。 |

`step` 的輸出與原版 `multirotor.update` 一致：

- `forces[0]` 是機身的線性阻力，`torques[0] = [0, 0, 偏航力矩]`。
- `forces[1..4] = [0, 0, 推力]`，每個旋翼沿自身 z 軸。
- 全部以剛體自身座標表示，直接交給 `apply_forces_and_torques_at_pos(forces, torques, local_frame=True)`。
- `rotor_anim` 是 joint0 到 joint3 的角速度，`reshape(1, 4)` 後交給 `set_dof_velocities`。

`step` 的錯誤：

- 四元數範數為 0 時丟 `ValueError("Found zero norm quaternions in `quat`.")`，與 scipy 相同。
- lockstep 等待中收到 SIGINT 時丟 `KeyboardInterrupt`。等待以 50 ms 為一段，每段之間檢查一次訊號。

### 設定鍵

預設值與原版相同（`MultirotorConfig`、各感測器的 `config.get` 預設、`PX4MavlinkBackendConfig`）。

| 鍵 | 預設 | 說明 |
|---|---|---|
| `latitude`、`longitude`、`altitude` | 38.736832、-9.137977、90.0 | 原點，度與公尺，同 `PegasusInterface` 預設 |
| `connection` | `"tcpin:localhost:4560"` | `"tcpin:<ip>:<port>"`、序列埠路徑 `"/dev/ttyACM0"`（或 `"serial:/dev/..."`），或 `None` 表示不連線 |
| `baud` | 115200 | 序列埠鮑率 |
| `lockstep` | True | |
| `lockstep_timeout` | None | 秒。None 時與原版相同，無限等待 |
| `noise` | True | False 時所有雜訊與偏差為 0，不抽亂數 |
| `seed` | None | 0 到 2³²−1。None 時由 `getrandom` 取種子 |
| `profile` | True | False 時不量各段時間，`stats()` 只有 `calls` |
| `input_offset`、`input_scaling`、`zero_position_armed` | [0]×4、[1000]×4、[100]×4 | 旋翼參考 = (controls + offset) × scaling + zero |
| `sysid`、`compid` | 255、0 | pymavlink `mavlink_connection` 預設 |
| `num_rotors` | 4 | 只支援 4 |
| `drag` | [0.5, 0.3, 0.0] | 線性阻力係數 |
| `thrust_curve` | `rotor_constant` [8.54858e-6]×4、`rolling_moment_coefficient` [1e-6]×4、`rot_dir` [-1, -1, 1, 1]、`min_rotor_velocity` [0]×4、`max_rotor_velocity` [1100]×4 | 同 `QuadraticThrustCurve` |
| `imu` | `update_rate` 250、`gyroscope{noise_density, random_walk, bias_correlation_time, turn_on_bias_sigma}`、`accelerometer{...}` | 同 `IMU` |
| `gps` | `update_rate` 250、`fix_type`、`eph`、`epv`、`sattelites_visible`、`gps_xy_random_walk` 等 | 同 `GPS`，鍵名照抄原版拼字 |
| `barometer` | `update_rate` 250、`temperature_msl`、`pressure_msl`、`lapse_rate`、`air_density_msl`、`absolute_zero`、`drift_pa_per_sec` | 同 `Barometer` |
| `magnetometer` | `update_rate` 250、`noise_density`、`random_walk`、`bias_correlation_time` | 同 `Magnetometer` |

### `stats()` 的段

| 段 | 內容 |
|---|---|
| `state` | `update_state` 的 Isaac 讀取以外部分：四元數正規化、機身速度、角速度、加速度差分 |
| `dynamics` | 推力曲線、阻力、旋翼動畫 |
| `mavlink_wait` | 收訊：等第一個 HEARTBEAT 時的非阻塞讀取、`poll_mavlink_messages`（含 lockstep 阻塞） |
| `mavlink_send` | HEARTBEAT、HIL_SENSOR、HIL_GPS 的編碼與寫出 |
| `sensors` | 氣壓計、IMU、磁力計、GPS 與 `update_*_data` |
| `sim_state` | `backend.update_state`（模擬真值） |
| `step` | 整個 `Core.step`，含 PyO3 參數轉換與輸出陣列建立 |

### `status()` 的鍵

`received_first_heartbeat`、`received_first_actuator`、`received_actuator`、`rotor_reference`、`rotor_velocity`、`last_mode`、`lockstep`、`current_utime`、`steps`、`actuator_messages`、`heartbeats_sent`、`lockstep_timeouts`、`noise`、`connection`、`connected`。有連線設定時另有 `port`（實際監聽埠，設 `tcpin:...:0` 時由系統指定）、`seq`、`rx_bytes`、`rx_messages`、`tx_messages`、`tx_bytes`、`tx_dropped`、`accepts`、`disconnects`、`io_errors`、`crc_errors`、`unknown_messages`。

### 在 Isaac 內替換 `_physics_step`

接法如下。Isaac 6.2 內實際使用的版本是 `drone/sitl/fly.py` 的 `RsMultirotor._physics_step`，另外加了剖析計時、`vehicle.state.position` 更新與 `Articulation` 的延遲建立。

```python
def _physics_step(self, dt):
    body = self.rigid_prim("/body")
    positions, orientations = body.get_world_poses()
    lin, ang = body.get_velocities()
    f, t, anim = self._core.step(dt, positions.numpy()[0], orientations.numpy()[0],
                                 lin.numpy()[0], ang.numpy()[0])
    prims = self._get_batch_prims()
    if prims is not None:
        prims.apply_forces_and_torques_at_pos(f, t, local_frame=True)
        self._articulation.set_dof_velocities(anim.reshape(1, 4), dof_indices=self._joint_indices)
```

- 原版在 `backend.update`（lockstep 阻塞）之前施力。上例在 `step` 回傳後施力，兩者都在同一個物理回呼內，施加的力相同。
- `Core` 不啟動 PX4。PX4 SITL 照舊由 Python 的 `PX4LaunchTool` 啟動。
- `Core` 不更新 Python 的 `vehicle.state`。還有其他程式讀 `vehicle.state`（例如相機、ROS 2 backend）時，要另外處理。
- timeline 停止再播放時，原版會 `stop()` 再 `start()` backend。這裡要 `close()` 後建新的 `Core`。

## Python 與 Rust 的對應

| 原版（`logic/` 下） | Rust |
|---|---|
| `vehicles/vehicle.py` `Vehicle._physics_step` | `core::Core::step` |
| `vehicles/vehicle.py` `Vehicle.update_state`（Isaac 讀取以外） | `state::State::update` |
| `state.py` `State.get_attitude_ned_frd` 等五個換算 | `state::State::attitude_ned_frd`、`linear_body_velocity_ned_frd`、`linear_velocity_ned`、`angular_velocity_frd`、`linear_acceleration_ned` |
| `rotations.py` 與 scipy `Rotation`（from_quat、inv、`*`、apply、as_matrix） | `rot::normalize`、`conj`、`compose`、`matrix`、`apply`、`apply_inv`、`Frames` |
| `vehicles/multirotor.py` `Multirotor.update`（施力組裝） | `core::Core::step` 內，輸出 `StepOut` |
| `vehicles/multirotor.py` `handle_propeller_visuals` | `dynamics::propeller_visuals` |
| `thrusters/quadratic_thrust_curve.py` `set_input_reference`、`update` | `dynamics::QuadraticThrustCurve::set_input_reference`、`update` |
| `dynamics/linear_drag.py` `LinearDrag.update` | `dynamics::LinearDrag::update` |
| `vehicles/vehicle.py` `update_sensors` | `core::Core::step` 內，順序 Barometer、IMU、Magnetometer、GPS |
| `sensors/sensor.py` `Sensor.update_at_rate` | `sensors::RateGate::tick` |
| `sensors/imu.py` `IMU.update` | `sensors::Imu::update` |
| `sensors/gps.py` `GPS.update` | `sensors::Gps::update` |
| `sensors/barometer.py` `Barometer.update` | `sensors::Barometer::update` |
| `sensors/magnetometer.py` `Magnetometer.update` | `sensors::Magnetometer::update` |
| `sensors/geo_mag_utils.py` 查表、`get_mag_*`、`reprojection` | `geo::table_data`、`mag_declination`、`mag_inclination`、`mag_strength`、`reprojection`；表格由 `tools/gen_geo_tables.py` 從原檔產生 `src/geo_tables.rs` |
| `np.random.randn`、`np.random.rand`（舊式全域 RandomState） | `rng::NpRandom`（MT19937 與 `legacy_gauss`），`rng::Noise` |
| `backends/px4_mavlink_backend.py` `SensorMsg` | `backend::SensorMsg`、`backend::SimState` |
| `PX4MavlinkBackend.update_imu_data`、`update_gps_data`、`update_bar_data`、`update_mag_data` | `backend::Px4Backend` 同名方法 |
| `PX4MavlinkBackend.update_state` | `backend::Px4Backend::update_state` |
| `PX4MavlinkBackend.update`、`wait_for_first_hearbeat`、`poll_mavlink_messages` | `backend::Px4Backend::update`、`wait_for_first_heartbeat`、`poll_mavlink_messages`、`recv_blocking` |
| `PX4MavlinkBackend.handle_control`、`ThrusterControl.update_input_reference` | `backend::Px4Backend::handle_control` |
| `PX4MavlinkBackend.send_heartbeat`、`send_sensor_msgs`、`send_gps_msgs` | `backend::Px4Backend` 同名方法 |
| pymavlink `mavtcpin`、`mavserial`、`recv_match`、`mav.*_send` | `link::Link`（`open`、`recv_msg`、`queue`、`flush`），編解碼用 `../mavlite` |
| `PX4MavlinkBackend.start`、`stop` | `Core(config)`、`close()`；不啟動 PX4 |

沒有搬的部分：`update_vision_data`、`send_vision_msgs`、`send_ground_truth`（原版 `update` 不呼叫）、`update_graphical_sensor`、`force_and_torques_to_velocities`（非 PX4 控制器才用）、PX4 自動啟動。

## 照抄的原版行為

以下行為看起來像錯誤，但都照原版保留，程式內有註解。對拍以這些行為為準。

1. IMU 陀螺儀偏差的一階相關時間用的是加速度計的 `bias_correlation_time`（300 s），不是陀螺儀的 1,000 s。
2. IMU 加速度計偏差的隨機遊走用 `np.random.rand()`（均勻分布），不是 `randn()`；而且算出的偏差沒有加到輸出。
3. HIL_SENSOR 的 `temperature` 欄位填的是 GPS 高度（`SensorMsg.altitude`，單位 mm），不是氣壓計溫度。
4. 旋翼參考 = controls × 1000 + 100，推力曲線再限制在 0 到 1,100 rad/s。
5. HIL_ACTUATOR_CONTROLS 的 `mode` 含 armed 位元（128）時採用命令，否則旋翼參考歸零。這是本 repo 移植版的位元判斷；v5.1.0 原版要求 `mode == 129`。
6. 收到第一個 HEARTBEAT 之前不送任何資料，期間收到的其他訊息丟棄。HEARTBEAT 每秒一次，依牆鐘時間。
7. lockstep：收到第一則致動命令之後，每步阻塞到收到下一則 HIL_ACTUATOR_CONTROLS。不 lockstep 時把佇列讀空、採用最後一則（本 repo 移植版的改法）。
8. 已收過 IMU 資料、這一步卻沒有新的 IMU 資料時，整個 `backend.update` 略過，不收也不送。
9. 感測器在 `backend.update` 之後才更新，所以第 k 步送出的是第 k−1 步算出的感測值；第 k 步的推力用的是第 k−1 步採用的旋翼參考。
10. `update_at_rate` 把累積的時間當成 `dt` 傳給感測器。
11. 加速度是速度對前一步的差分除以 `dt`，第一步以零速度為前值。
12. 氣壓計的 Box–Muller 用 `2·randn() − 1` 當均勻亂數；`noise=False` 時第二個亂數取 0。
13. 氣壓計把 `drift_pa_per_sec`（速率）直接加到氣壓上，沒有累積。預設 0，不影響輸出。
14. GPS 高度是 `z + 原點高度 − 位置雜訊 z + 偏差 z`，雜訊項是減號。
15. GPS 速度雜訊每步照抽亂數但沒有用上，影響亂數序列；`cog` 固定 0。
16. GPS 的 `latitude_gt`、`longitude_gt` 是弧度，`sim_lat`、`sim_lon` 卻乘 1e7 當成度。
17. `get_linear_body_velocity_ned_frd` 換算的是加速度，不是速度，只影響 `sim_ind_airspeed`。
18. 模擬真值（`sim_*`）只更新不送出：原版沒有呼叫 `send_ground_truth`，HIL_STATE_QUATERNION 不會出現。
19. 地磁表查詢用 `int(x / 10) * 10`，向零截斷。經緯度為負時取到靠近 0 那一側的格點，插值權重又被限制在 0 到 1，結果是該格點的值，不是內插值。預設原點經度 -9.137977 就是這種情況。
20. `struct.pack` 失敗（例如數值超出欄位範圍）時原版吞掉例外、不送該則訊息、序號不遞增；這裡相同。

## 與原版不同處

| 項目 | 原版 | 這裡 | 原因 |
|---|---|---|---|
| 檔名 | 要求 `pegasus_rs.abi3.so` | `pegasus_rs.cpython-312-x86_64-linux-gnu.so` | 目標只有 Python 3.12，見「產物」 |
| 額外方法 | 無 | `set_rotor_reference`、`close`、`debug_state`、`reset_stats` | 對拍、測試與換場景需要 |
| 不連線模式 | 無 | `connection=None` | 對拍與基準測試不經 MAVLink |
| lockstep 逾時 | 無限等待 | 預設同原版；可設 `lockstep_timeout` | PX4 停掉時不讓 Isaac 永遠卡住 |
| `stats()` 格式 | 無 | 巢狀 dict，多一段 `step` | 分出 PyO3 轉換的成本 |
| MAVLink 版本 | 沒設 `MAVLINK20` 時先用 v1；收到的第一個位元組是 v2 起始碼（253）時改用 v2（pymavlink `auto_mavlink_version`） | 一律 v2 | 原版收到第一個 HEARTBEAT 之前不送資料，對方先送 v2 時兩者相同。對拍時 Python 端設 `MAVLINK20=1` |
| 送出 | 每則訊息一次 `send`；非阻塞 socket 緩衝滿時丟例外、可能只送出半個框 | 同一步的框合成一次寫出；緩衝滿時最多等 1 s 寫完 | 減少系統呼叫；不讓框被截斷 |
| NaN 或超出 i64 的值轉整數 | `int()` 丟例外，整步中斷 | 飽和轉換（NaN 為 0） | 物理步不因一個壞值中斷；正常輸入不會走到 |
| 旋翼數 | 可設 | 固定 4 | Iris |
| 輸入 dtype | float32 輸入時部分運算在 float32 進行（NumPy 2 的 NEP 50 規則） | 一律轉 float64 計算 | 見下節 |
| `cog` | 算出後丟棄，輸出 0 | 不算，輸出 0 | 結果相同 |

### float32 輸入

Isaac tensor API 的 `.numpy()` 回傳 float32。NumPy 2 採 NEP 50：float32 陣列與 Python float 運算，結果仍是 float32。原版因此在 float32 下算出部分中間值，例如位置換經緯度、氣壓、GPS 高度、第 2 步起的加速度。`Core` 一律以 float64 計算。

對拍的 `noise_off_f32_informative` 一組量到這個差異，不列入 1e-9 的驗收：

- 純量最大相對誤差 3.815e-4，出現在 `sensor_msg.ymag`。該步 ymag 是 -3.28e-6，磁場向量的大小約 0.45。以向量最大分量為分母時，磁場的最大相對誤差是 4.2e-8。
- 10,000 步中整數欄位差 1 個最小單位的次數：`sim_lat` 558、`sim_alt` 39、`sensor_msg.altitude` 22、`sim_acceleration` 16，其餘三個欄位各 1 次。
- 推力、力矩、旋翼動畫不受影響，阻力的最大相對誤差 2.2e-15。

## 驗收結果

量測日期 2026-12-07，開發用筆電 Intel Core Ultra 7 165U。結果檔在 `results/`。Isaac 內的實測見根目錄 README。

### 1. 與原版逐步對拍（`results/compare.json`）

原版的 State、Multirotor 施力、四個感測器、backend 的 `update_sensor` 與 `update_state` 在容器內執行，Isaac 與 carb 以假模組替代，原始碼不改（`tests/pegasus_ref.py`）。每組 10,000 步，輸入是隨機的位姿、速度與旋翼參考（含負值、0、超過 1,100），dt = 1/250 s。誤差是每個向量或純量的 max|rust − python| ÷ max|python|。

| 組別 | 輸入 | 最大相對誤差 | 出現欄位 | 整數欄位不相等 |
|---|---|---|---|---|
| noise_off_f64 | float64，雜訊關 | 6.483e-12 | `sensor_msg.xgyro` | 0 |
| noise_on_seed42_f64 | float64，雜訊開，種子 42 | 8.616e-13 | `sensor_msg.xgyro` | 0 |
| noise_on_rates_f64 | float64，雜訊開，IMU 100 Hz、GPS 10 Hz、氣壓 50 Hz、磁力 75 Hz | 2.921e-13 | `sensor_msg.zacc` | 0 |

- 三組都低於 1e-9，判定通過。
- 推力、力矩、旋翼動畫逐位元相同。阻力 `forces[0]` 的最大相對誤差 1.24e-15，來自 scipy 的 BLAS 矩陣乘與 Rust 的累加次序不同。
- 6.483e-12 出現在數值很小的分量：該步 xgyro 原版 1.531205181725049e-05、Rust 1.531205181715123e-05，絕對差 9.9e-17。同一向量的 z 分量是 -14.73。
- 雜訊開啟時與原版的 `np.random.seed(seed)` 逐位元同序：Rust 重現 MT19937 與 `legacy_gauss`，抽亂數的順序也照原版（氣壓計、IMU、磁力計、GPS）。

### 2. MAVLink（`results/mavlink.json`）

假 PX4 是 pymavlink 的 tcp 用戶端（`tests/mavlink_test.py`）。六項全部通過。

| 項目 | 內容 | 結果 |
|---|---|---|
| A 位元組對照 | 原版 `PX4MavlinkBackend` 與 `Core` 各接一個假 PX4，雜訊開、同種子、lockstep，600 步。HEARTBEAT 之前先送一則致動命令。每步回 HIL_ACTUATOR_CONTROLS（mode 129、1、193 混合） | 兩邊各 1,199 框；HIL_SENSOR、HIL_GPS 共 1,198 框的原始位元組全部相同（含序號、sysid 255、compid 0、CRC）；HEARTBEAT 欄位相同；旋翼參考 600 步全相同；力的最大相對誤差 3.1e-16；另跑 3,000 步（含 3 個 HEARTBEAT）6,001 框，5,998 框位元組相同 |
| B lockstep 與 GIL | 假 PX4 在同一行程的另一個 Python 執行緒，收到 HIL_SENSOR 後等 2 ms 再回命令，500 步 | 逾時 0；每步恰好採用 1 則命令；500 步的旋翼參考都等於該則 controls × 1000 + 100（mode 無 armed 位元時為 0）；推力都等於 k·clip(上一步參考)²；每步平均 2.196 ms、最短 2.127 ms；等待期間另一個 Python 執行緒以 1,798 Hz 持續執行，表示等待時有釋放 GIL |
| C 不 lockstep | 每步前送 3 則命令，200 步，與原版並排 | Rust 與原版每步都採用最後一則，每步讀到 3 則 |
| D 第一個 HEARTBEAT | HEARTBEAT 之前跑 20 步，再送一則命令與 HEARTBEAT | 之前兩邊都沒送任何框；HEARTBEAT 前的命令被丟棄，參考仍為 0；下一步兩邊都送出 HEARTBEAT、HIL_SENSOR、HIL_GPS |
| E 序列埠 | 以 pty 代替 ST-LINK 虛擬序列埠，921600 baud | 收到 HEARTBEAT、HIL_SENSOR、HIL_GPS，回送的命令換算正確，逾時 0 |
| F 逾時與中斷 | `lockstep_timeout=0.2` 時假 PX4 不回；無限等待時 0.3 s 後送 SIGINT | 0.200 s 後逾時、計數 1；0.300 s 後丟出 `KeyboardInterrupt` |

### 3. 每步耗時（`results/bench.json`）

`tests/bench.py`，每種情境 Python 與 Rust 交替各跑 3 輪，每輪 10,000 步，輸入是 float32 陣列。容器限 4 CPU，固定在 CPU 0 到 3（筆電兩個 P 核的四個執行緒）。下表取 3 輪的中位數。

| 情境 | 原版 Python 平均 | 原版 p95 | Rust 平均 | Rust p95 | 平均比 |
|---|---|---|---|---|---|
| offline（不連線） | 522.77 µs | 582.33 µs | 2.36 µs | 2.97 µs | 222 倍 |
| mavlink（tcpin，不 lockstep） | 604.09 µs | 682.18 µs | 9.52 µs | 11.18 µs | 63 倍 |

- offline：Python 用原版 `_physics_step` 搭不收送的 backend（`update_sensor`、`update_state` 照跑），Rust 用 `connection=None`。
- mavlink：另一個行程的假 PX4 先送 HEARTBEAT，之後每 4 ms 送一則命令，收到的資料全丟。每步多了收訊與送出 HIL_SENSOR、HIL_GPS。不測 lockstep，因為 lockstep 的每步時間由 PX4 回應決定。
- Python 的時間含假 Isaac 物件的呼叫。這些呼叫另外量得平均 5.09 µs、p95 5.45 µs，可自行扣除。真 Isaac 的 tensor API 呼叫成本不在此列。
- Rust 的時間含 PyO3 參數轉換與三個輸出陣列的建立。
- 同一天稍早的一次執行，offline Python 平均 451.71 µs、Rust 2.04 µs，比例相近。筆電的絕對值會隨負載與時脈變動。

各段平均（offline 最後一輪，每次呼叫）：

| 段 | 原版 Python（µs/步） | Rust（µs/次） |
|---|---|---|
| 狀態（`update_state` 對 `state`） | 62.24 | 0.041 |
| 施力與 backend（`update` 對 `dynamics`） | 30.09 | 0.037 |
| 感測器（`update_sensors` 對 `sensors`） | 333.08 | 0.988 |
| 模擬真值（`update_sim_state` 對 `sim_state`） | 113.22 | 0.080 |
| 整步（Rust `step`，含 PyO3） | | 1.722 |

mavlink 情境下 Rust 的 `mavlink_send` 平均 4.28 µs、`mavlink_wait` 0.49 µs，`step` 8.01 µs。

## 檔案

| 路徑 | 內容 |
|---|---|
| `Cargo.toml`、`Cargo.lock` | 自成 workspace，依賴釘版 |
| `src/lib.rs` | 模組總覽 |
| `src/core.rs` | `_physics_step` 順序 |
| `src/state.rs`、`src/rot.rs` | 狀態與座標換算 |
| `src/dynamics.rs` | 推力曲線、阻力、旋翼動畫 |
| `src/sensors.rs`、`src/geo.rs`、`src/geo_tables.rs` | 四個感測器與地磁表 |
| `src/rng.rs` | numpy 舊式亂數 |
| `src/backend.rs`、`src/link.rs` | PX4 MAVLink backend 與 tcpin、序列埠 |
| `src/stats.rs` | 各段計時 |
| `src/py.rs` | PyO3 介面 |
| `src/capi.rs` | 第 2 級（`../pegasus-kit`）用的 C ABI，feature `capi` |
| `tools/env.sh`、`tools/build.sh`、`tools/test.sh`、`tools/pyo3-cp312.cfg` | 建置與測試 |
| `tools/gen_geo_tables.py` | 由 `geo_mag_utils.py` 產生 `src/geo_tables.rs` |
| `docker/Dockerfile.py`、`docker/requirements.txt` | 測試映像 |
| `tests/pegasus_ref.py` | 在 Isaac 之外載入原版 Pegasus |
| `tests/compare.py`、`tests/mavlink_test.py`、`tests/bench.py` | 驗收 1 到 3 |
| `results/*.json` | 驗收結果 |
