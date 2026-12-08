//! 沒有物理引擎時的剛體積分，給 CARLA 用。
//!
//! Isaac 版由 PhysX 積分 `Core::step` 算出的力；CARLA 1.0 沒有無人機物理，打包版也不能匯入 Iris，
//! 所以在這裡積分，CARLA 只拿位姿去渲染。力的施加方式照 Pegasus 在 Isaac 的作法：
//! - `forces[0]`（線性阻力）施在機身原點，機身 FLU 座標。
//! - `forces[1..=4]`（推力，只有 z 分量）施在各旋翼原點。旋翼只繞自身 z 軸轉，方向與機身相同。
//! - `torques[0]`（偏航反扭矩）施在機身，機身 FLU 座標。
//!
//! 質心取機身原點。2026-12-08 Isaac 收據 `sitl-town01-carla-video-20261208-131420` 懸停時（模擬第 19.21 s）
//! 的旋翼轉速 665.0、698.4、669.6、693.7 rad/s，對機身原點的俯仰與滾轉力矩差 0.02 N·m 以下，換算質心偏離約 1 mm。
//!
//! 積分是半隱式 Euler，每步分 `substeps` 個子步。地面是 z = `ground_z` 的平面（機身原點的靜止高度）：
//! 不穿地，觸地時速度與角速度歸零；推力不足以離地時姿態放平並保留偏航。不和建物碰撞。

use crate::core::StepOut;
use crate::dynamics::NUM_ROTORS;
use crate::rot::{self, Quat, V3};

#[derive(Clone, Debug)]
pub struct BodyConfig {
    /// 總質量（kg）。預設 1.62：上述收據懸停時四顆旋翼推力和 15.90 N 除以 g。iris.usd 只標了機身 1.5 kg。
    pub mass: f64,
    /// 機身 FLU 的轉動慣量對角（kg·m²），iris.usd 機身的值；旋翼的慣量未計入。
    pub inertia: V3,
    /// 旋翼原點在機身 FLU 的位置（m），iris.usd，次序同 Pegasus 的旋翼編號。
    pub rotor_pos_flu: [V3; NUM_ROTORS],
    pub gravity: f64,
    /// 機身原點觸地時的世界 z（ENU，m）。
    pub ground_z: f64,
    pub substeps: u32,
}

impl Default for BodyConfig {
    fn default() -> Self {
        Self {
            mass: 1.62,
            inertia: [0.029125, 0.029125, 0.055225],
            rotor_pos_flu: [
                [0.138, -0.2067, 0.023],
                [-0.1251, 0.2188, 0.023],
                [0.138, 0.2026, 0.023],
                [-0.1242, -0.2223, 0.023],
            ],
            gravity: 9.80665,
            ground_z: 0.0,
            substeps: 4,
        }
    }
}

/// 剛體狀態：位置與速度為世界 ENU，姿態 q 是機身 FLU 到世界 ENU，[x, y, z, w]；角速度是機身 FLU。
#[derive(Clone, Copy, Debug)]
pub struct Body {
    pub pos: V3,
    pub vel: V3,
    pub q: Quat,
    pub w_body: V3,
    pub on_ground: bool,
}

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// 繞 z 軸 yaw（rad）的四元數 [x, y, z, w]。
pub fn yaw_quat(yaw: f64) -> Quat {
    [0.0, 0.0, (yaw * 0.5).sin(), (yaw * 0.5).cos()]
}

/// FLU 到 ENU 姿態的偏航角（rad）。
pub fn yaw_of(q: Quat) -> f64 {
    let [x, y, z, w] = q;
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

impl Body {
    /// 靜止在 (x, y, ground_z)，偏航 yaw（rad，ENU 由 +x 逆時針）。
    pub fn at_rest(x: f64, y: f64, yaw: f64, cfg: &BodyConfig) -> Self {
        Self { pos: [x, y, cfg.ground_z], vel: [0.0; 3], q: yaw_quat(yaw), w_body: [0.0; 3], on_ground: true }
    }

    /// Isaac 慣例的 (w, x, y, z)，給 `Core::step`。
    pub fn quat_wxyz(&self) -> [f64; 4] {
        [self.q[3], self.q[0], self.q[1], self.q[2]]
    }

    /// 世界座標角速度，給 `Core::step`（Isaac 的 get_angular_velocities 也是世界座標）。
    pub fn ang_vel_world(&self) -> V3 {
        rot::apply(&rot::matrix(self.q), self.w_body)
    }

    /// 機身座標的合力與合力矩（FLU）。
    pub fn wrench(cfg: &BodyConfig, out: &StepOut) -> (V3, V3) {
        let mut f = out.forces[0];
        let mut t = out.torques[0];
        for i in 0..NUM_ROTORS {
            let fi = out.forces[i + 1];
            f = add(f, fi);
            t = add(t, add(out.torques[i + 1], cross(cfg.rotor_pos_flu[i], fi)));
        }
        (f, t)
    }

    /// 以 out 的力積分 dt 秒。力在這段時間內不變，與 PhysX 在兩次 Pegasus 回呼之間的作法相同。
    pub fn integrate(&mut self, cfg: &BodyConfig, out: &StepOut, dt: f64) {
        let (fb, tb) = Self::wrench(cfg, out);
        let n = cfg.substeps.max(1);
        let h = dt / n as f64;
        let j = cfg.inertia;
        for _ in 0..n {
            let m = rot::matrix(self.q);
            let a = add(scale(rot::apply(&m, fb), 1.0 / cfg.mass), [0.0, 0.0, -cfg.gravity]);
            let w = self.w_body;
            let jw = [w[0] * j[0], w[1] * j[1], w[2] * j[2]];
            let gyro = cross(w, jw);
            let wd = [(tb[0] - gyro[0]) / j[0], (tb[1] - gyro[1]) / j[1], (tb[2] - gyro[2]) / j[2]];
            self.vel = add(self.vel, scale(a, h));
            self.pos = add(self.pos, scale(self.vel, h));
            self.w_body = add(self.w_body, scale(wd, h));
            self.q = integrate_quat(self.q, self.w_body, h);
            if self.pos[2] <= cfg.ground_z && (self.vel[2] <= 0.0 || self.on_ground) {
                let lifting = a[2] > 0.0 && self.vel[2] > 0.0;
                if !lifting {
                    self.pos[2] = cfg.ground_z;
                    self.vel = [0.0; 3];
                    self.w_body = [0.0; 3];
                    self.q = yaw_quat(yaw_of(self.q));
                    self.on_ground = true;
                    continue;
                }
            }
            if self.pos[2] > cfg.ground_z + 1e-4 {
                self.on_ground = false;
            }
        }
    }
}

/// q ⊗ exp(w h / 2)，w 是機身角速度。
fn integrate_quat(q: Quat, w: V3, h: f64) -> Quat {
    let wn = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
    let th = wn * h;
    if th < 1e-12 {
        return q;
    }
    let s = (th * 0.5).sin() / wn;
    let dq = [w[0] * s, w[1] * s, w[2] * s, (th * 0.5).cos()];
    rot::compose(q, dq)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn thrust_out(f: [f64; NUM_ROTORS]) -> StepOut {
        let mut o = StepOut::default();
        for i in 0..NUM_ROTORS {
            o.forces[i + 1] = [0.0, 0.0, f[i]];
        }
        o
    }

    #[test]
    fn rests_when_thrust_below_weight() {
        let cfg = BodyConfig { ground_z: 0.3, ..Default::default() };
        let mut b = Body::at_rest(1.0, 2.0, 0.5, &cfg);
        let o = thrust_out([3.0; 4]);
        for _ in 0..250 {
            b.integrate(&cfg, &o, 0.004);
        }
        assert_eq!(b.pos, [1.0, 2.0, 0.3]);
        assert!(b.on_ground);
        // 每個子步的滾轉、俯仰在放平前會讓偏航有二階的微小變化
        assert!((yaw_of(b.q) - 0.5).abs() < 1e-6, "{}", yaw_of(b.q));
    }

    #[test]
    fn climbs_with_excess_thrust() {
        let cfg = BodyConfig::default();
        let mut b = Body::at_rest(0.0, 0.0, 0.0, &cfg);
        let per = cfg.mass * cfg.gravity / 4.0 * 1.1;
        let o = thrust_out([per; 4]);
        // 力矩對機身原點不平衡（前後旋翼的 x 不對稱），只看 0.1 s 內的升速
        for _ in 0..25 {
            b.integrate(&cfg, &o, 0.004);
        }
        let expect = 0.1 * cfg.gravity * 0.1;
        assert!(!b.on_ground);
        assert!((b.vel[2] - expect).abs() < 0.02 * expect, "{:?}", b.vel);
    }

    #[test]
    fn free_fall_matches_gravity() {
        let cfg = BodyConfig { substeps: 8, ..Default::default() };
        let mut b = Body::at_rest(0.0, 0.0, 0.0, &cfg);
        b.pos[2] = 10.0;
        b.on_ground = false;
        let o = StepOut::default();
        for _ in 0..250 {
            b.integrate(&cfg, &o, 0.004);
        }
        assert!((b.vel[2] + cfg.gravity).abs() < 1e-9);
        assert!((b.pos[2] - (10.0 - 0.5 * cfg.gravity)).abs() < 0.01, "{}", b.pos[2]);
    }

    #[test]
    fn rotor_moment_signs() {
        // 右側（FLU −y）旋翼推力較大時右側抬起，FLU 下是繞 +x 的負力矩
        let cfg = BodyConfig::default();
        let (_, t) = Body::wrench(&cfg, &thrust_out([5.0, 4.0, 4.0, 5.0]));
        assert!(t[0] < 0.0, "{t:?}");
        // 前側旋翼（0、2）較大時，繞 +y 的力矩為負：機頭抬起
        let (_, t) = Body::wrench(&cfg, &thrust_out([5.0, 4.0, 5.0, 4.0]));
        assert!(t[1] < 0.0, "{t:?}");
    }

    #[test]
    fn yaw_rate_integrates() {
        let cfg = BodyConfig::default();
        let mut b = Body::at_rest(0.0, 0.0, 0.0, &cfg);
        b.pos[2] = 5.0;
        b.on_ground = false;
        b.w_body = [0.0, 0.0, 1.0];
        let o = StepOut::default();
        for _ in 0..250 {
            b.integrate(&cfg, &o, 0.004);
        }
        assert!((yaw_of(b.q) - 1.0).abs() < 1e-9, "{}", yaw_of(b.q));
        let wv = b.ang_vel_world();
        assert!((wv[2] - 1.0).abs() < 1e-12);
    }
}
