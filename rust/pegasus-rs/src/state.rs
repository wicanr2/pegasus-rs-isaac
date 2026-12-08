//! state.py 的 State 與 vehicle.py 的 `update_state`。

use crate::rot::{self, Frames, M3, Quat, V3};

/// 載具狀態，座標慣例同 Pegasus：世界 ENU、機身 FLU，四元數 [x, y, z, w]。
#[derive(Clone, Copy, Debug)]
pub struct State {
    /// 世界座標位置（m）。
    pub position: V3,
    /// 機身 FLU 相對世界 ENU 的姿態，[x, y, z, w]，保留 Isaac 給的原值（未正規化）。
    pub attitude: Quat,
    /// 機身座標速度 [u, v, w]。
    pub linear_body_velocity: V3,
    /// 世界座標速度。
    pub linear_velocity: V3,
    /// 機身座標角速度 [p, q, r]。
    pub angular_velocity: V3,
    /// 世界座標加速度，由前後兩步速度差分。
    pub linear_acceleration: V3,
    /// `Rotation.from_quat(attitude)` 正規化後的四元數與矩陣，供各感測器共用。
    pub q: Quat,
    pub r: M3,
}

impl Default for State {
    fn default() -> Self {
        let q = [0.0, 0.0, 0.0, 1.0];
        Self {
            position: [0.0; 3],
            attitude: q,
            linear_body_velocity: [0.0; 3],
            linear_velocity: [0.0; 3],
            angular_velocity: [0.0; 3],
            linear_acceleration: [0.0; 3],
            q,
            r: rot::matrix(q),
        }
    }
}

/// 四元數範數為 0，scipy 在此會丟 ValueError。
#[derive(Debug, Clone, Copy)]
pub struct ZeroQuat;

impl State {
    /// vehicle.py `update_state`：由 Isaac 讀回的世界位姿與速度更新狀態。
    /// quat_wxyz 是 Isaac 的 (w, x, y, z)；ang_vel 是世界座標角速度。
    pub fn update(&mut self, dt: f64, pos: V3, quat_wxyz: Quat, lin_vel: V3, ang_vel: V3) -> Result<(), ZeroQuat> {
        let attitude = [quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]];
        let q = rot::normalize(attitude).ok_or(ZeroQuat)?;
        let r = rot::matrix(q);
        // 原版：linear_acceleration = (np.array(linear_vel) - self._state.linear_velocity) / dt
        let acc = [
            (lin_vel[0] - self.linear_velocity[0]) / dt,
            (lin_vel[1] - self.linear_velocity[1]) / dt,
            (lin_vel[2] - self.linear_velocity[2]) / dt,
        ];
        self.position = pos;
        self.attitude = attitude;
        self.q = q;
        self.r = r;
        self.linear_velocity = lin_vel;
        self.linear_body_velocity = rot::apply_inv(&r, lin_vel);
        self.angular_velocity = rot::apply_inv(&r, ang_vel);
        self.linear_acceleration = acc;
        Ok(())
    }

    /// `get_attitude_ned_frd`：(ENU→NED * 姿態) * FLU→FRD，回傳 [x, y, z, w]。
    pub fn attitude_ned_frd(&self, f: &Frames) -> Quat {
        rot::compose(rot::compose(f.q_enu_ned, self.q), f.q_flu_frd)
    }

    /// `get_linear_body_velocity_ned_frd`。原版怪癖：名稱是機身速度，實際轉的是 linear_acceleration。
    pub fn linear_body_velocity_ned_frd(&self, f: &Frames) -> V3 {
        let acc_body_flu = rot::apply_inv(&self.r, self.linear_acceleration);
        rot::apply(&f.m_flu_frd, acc_body_flu)
    }

    /// `get_linear_velocity_ned`。
    pub fn linear_velocity_ned(&self, f: &Frames) -> V3 {
        rot::apply(&f.m_enu_ned, self.linear_velocity)
    }

    /// `get_angular_velocity_frd`。
    pub fn angular_velocity_frd(&self, f: &Frames) -> V3 {
        rot::apply(&f.m_flu_frd, self.angular_velocity)
    }

    /// `get_linear_acceleration_ned`。
    pub fn linear_acceleration_ned(&self, f: &Frames) -> V3 {
        rot::apply(&f.m_enu_ned, self.linear_acceleration)
    }
}
