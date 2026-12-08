//! pegasus-rs 第 1 級：把 Pegasus Simulator v5.1.0（drone/pegasus 移植到 Isaac Sim 6.2 的版本）
//! 每個物理步的 Python 計算搬進 Rust。Isaac 的讀寫（tensor API 讀位姿速度、施力）留在 Python。
//!
//! 模組與原版 Python 檔的對應：
//! - `state`：logic/state.py、vehicles/vehicle.py 的 update_state
//! - `rot`：scipy Rotation 子集與 logic/rotations.py
//! - `geo`：sensors/geo_mag_utils.py
//! - `sensors`：sensors/{sensor,imu,gps,barometer,magnetometer}.py
//! - `dynamics`：thrusters/quadratic_thrust_curve.py、dynamics/linear_drag.py、multirotor.py 的施力組裝與旋翼動畫
//! - `backend`、`link`：backends/px4_mavlink_backend.py 與 pymavlink 連線
//! - `rng`：numpy 舊式全域亂數
//! - `core`：vehicle.py `_physics_step` 的整體順序
//! - `rigid`：沒有物理引擎時（CARLA）的剛體積分，原版沒有對應
//! - `py`：PyO3 介面（feature `python`）

pub mod backend;
pub mod core;
pub mod dynamics;
pub mod geo;
pub mod link;
pub mod rigid;
pub mod rng;
pub mod rot;
pub mod sensors;
pub mod state;
pub mod stats;

#[cfg(feature = "python")]
mod py;

/// 第 2 級（pegasus-kit）的 C ABI，見 capi.rs。
#[cfg(feature = "capi")]
pub mod capi;
