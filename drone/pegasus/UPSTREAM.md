# Pegasus Simulator 上游來源

- repo：https://github.com/PegasusSimulator/PegasusSimulator
- tag `v5.1.0`，commit `644da37e9d5268e5f9a34e78bdcfd57a8bab82b4`
- 授權：BSD-3-Clause，見同目錄 `LICENSE`
- 收錄 `extensions/pegasus.simulator/`，不含 `pegasus/simulator/assets/Worlds/`（48 MB 的展示場景）與 `data/`（圖示）。
- 本目錄的第一個 commit 是原版內容，之後的 commit 是移植到 Isaac 6.2 的修改，用 `git log -p -- drone/pegasus` 可看差異。

## 移植到 Isaac 6.2 的修改

以 standalone 方式使用（`drone/sitl/fly.py` 直接匯入），不啟用 Kit 擴充，所以 `extension.toml` 未改。

| 檔案 | 修改 | 原因 |
|---|---|---|
| `__init__.py` | 匯入 `extension` 失敗時略過 | 擴充介面依賴已移除的 `omni.isaac.*` |
| `params.py` | `PEGASUS_SKIP_NVIDIA_ASSETS=1` 時不查 NVIDIA 資產伺服器 | 匯入時會對外連線，容器預設無網路 |
| `vehicles/vehicle.py` | 讀狀態、施力改用 `isaacsim.core.experimental.prims.RigidPrim`；四個物理回呼併成一個 `_physics_step` | `dynamic_control` 已移除；Isaac 6.2 的 `add_physics_callback` 多個訂閱時每步只呼叫最後註冊的函式（呼叫次數等於訂閱數） |
| `vehicles/multirotor.py` | 機身阻力、偏航力矩與四個旋翼推力合成一次批次 `apply_forces_and_torques_at_pos`；旋翼動畫用 `Articulation.set_dof_velocities`；tensor 視圖失效時重建或略過該步 | 同上，並減少 Python 到 PhysX 的呼叫次數 |
| `backends/px4_mavlink_backend.py` | 可用 `connection_string`、`connection_baud` 指定序列埠；armed 判斷改成位元檢查；不等 lockstep 時把佇列讀空 | HITL 經序列埠連飛控板；原版要求 `mode` 剛好等於 129；原版每步只讀一則，佇列會累積 |
| `graphs/ros2_camera_graph.py` | `Camera` 改從 `isaacsim.sensors.camera` 匯入 | `omni.isaac.sensor` 已移除 |

Isaac 6.2 的 timeline 事件沒有觸發 `Vehicle.sim_start_stop`，`fly.py` 在 timeline 開始播放後自行呼叫一次。
