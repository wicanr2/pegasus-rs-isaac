//! thrusters/quadratic_thrust_curve.py、dynamics/linear_drag.py 與 multirotor.py 的施力組裝、旋翼動畫。

use crate::state::State;

/// 旋翼數。Pegasus 的 Iris 與預設 MultirotorConfig 都是 4，介面的輸出形狀 (5, 3) 也依此固定。
pub const NUM_ROTORS: usize = 4;

#[derive(Clone, Copy, Debug)]
pub struct ThrustConfig {
    pub rotor_constant: [f64; NUM_ROTORS],
    pub rolling_moment_coefficient: [f64; NUM_ROTORS],
    pub rot_dir: [f64; NUM_ROTORS],
    pub min_rotor_velocity: [f64; NUM_ROTORS],
    pub max_rotor_velocity: [f64; NUM_ROTORS],
}

impl Default for ThrustConfig {
    /// quadratic_thrust_curve.py 的預設值（MultirotorConfig 用 QuadraticThrustCurve() 不帶參數）。
    fn default() -> Self {
        Self {
            rotor_constant: [8.54858e-6; NUM_ROTORS],
            rolling_moment_coefficient: [1e-6; NUM_ROTORS],
            rot_dir: [-1.0, -1.0, 1.0, 1.0],
            min_rotor_velocity: [0.0; NUM_ROTORS],
            max_rotor_velocity: [1100.0; NUM_ROTORS],
        }
    }
}

/// QuadraticThrustCurve：瞬時模型，旋翼轉速只做上下限截斷，推力 = k·ω²。
#[derive(Clone, Debug)]
pub struct QuadraticThrustCurve {
    pub cfg: ThrustConfig,
    pub input_reference: [f64; NUM_ROTORS],
    pub velocity: [f64; NUM_ROTORS],
    pub force: [f64; NUM_ROTORS],
    pub rolling_moment: f64,
}

impl QuadraticThrustCurve {
    pub fn new(cfg: ThrustConfig) -> Self {
        Self {
            cfg,
            input_reference: [0.0; NUM_ROTORS],
            velocity: [0.0; NUM_ROTORS],
            force: [0.0; NUM_ROTORS],
            rolling_moment: 0.0,
        }
    }

    pub fn set_input_reference(&mut self, r: [f64; NUM_ROTORS]) {
        self.input_reference = r;
    }

    pub fn update(&mut self) {
        let c = &self.cfg;
        let mut rolling_moment = 0.0;
        for i in 0..NUM_ROTORS {
            // np.maximum(min, np.minimum(ref, max))
            let v = np_maximum(c.min_rotor_velocity[i], np_minimum(self.input_reference[i], c.max_rotor_velocity[i]));
            self.velocity[i] = v;
            self.force[i] = c.rotor_constant[i] * (v * v);
            rolling_moment += c.rolling_moment_coefficient[i] * (v * v) * c.rot_dir[i];
        }
        self.rolling_moment = rolling_moment;
    }
}

/// np.minimum：任一為 NaN 時回傳 NaN（Rust f64::min 會忽略 NaN）。
#[inline]
fn np_minimum(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() { f64::NAN } else { a.min(b) }
}

#[inline]
fn np_maximum(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() { f64::NAN } else { a.max(b) }
}

/// LinearDrag：機身座標阻力 = −diag(d)·v_body。
#[derive(Clone, Copy, Debug)]
pub struct LinearDrag {
    pub coefficients: [f64; 3],
}

impl LinearDrag {
    pub fn update(&self, st: &State) -> [f64; 3] {
        let v = st.linear_body_velocity;
        let d = self.coefficients;
        [-(d[0] * v[0]), -(d[1] * v[1]), -(d[2] * v[2])]
    }
}

/// multirotor.py `handle_propeller_visuals`：0 < 推力 < 0.1 N 慢轉（5），推力 ≥ 0.1 N 快轉（100），否則停止；乘上轉向。
pub fn propeller_visuals(force: &[f64; NUM_ROTORS], rot_dir: &[f64; NUM_ROTORS]) -> [f64; NUM_ROTORS] {
    let mut vel = [0.0; NUM_ROTORS];
    for i in 0..NUM_ROTORS {
        let f = force[i];
        if 0.0 < f && f < 0.1 {
            vel[i] = 5.0 * rot_dir[i];
        } else if 0.1 <= f {
            vel[i] = 100.0 * rot_dir[i];
        }
    }
    vel
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thrust_clips_and_squares() {
        let mut t = QuadraticThrustCurve::new(ThrustConfig::default());
        t.set_input_reference([1200.0, 500.0, -3.0, 0.0]);
        t.update();
        assert_eq!(t.velocity, [1100.0, 500.0, 0.0, 0.0]);
        assert_eq!(t.force[0], 8.54858e-6 * 1100.0 * 1100.0);
        // 轉向 [-1, -1, 1, 1]
        let m = 1e-6 * (1100.0 * 1100.0) * -1.0 + 1e-6 * (500.0 * 500.0) * -1.0;
        assert_eq!(t.rolling_moment, m);
    }
}
