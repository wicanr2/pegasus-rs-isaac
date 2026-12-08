//! Core：一個 Pegasus 多旋翼的完整物理步（Isaac 讀寫以外的部分）。
//!
//! 順序照 vehicle.py `_physics_step`：
//! 1. update_state：由 Isaac 讀回的位姿速度換算狀態。
//! 2. update（multirotor.py）：旋翼參考取自 backend → 推力曲線 → 阻力 → 組裝施力 → 旋翼動畫 → backend.update（MAVLink 收送）。
//! 3. update_sensors：氣壓計、IMU、磁力計、GPS（MultirotorConfig 預設次序），有新資料就交給 backend.update_sensor。
//! 4. update_sim_state：backend.update_state。
//!
//! 注意：第 2 步送出的感測資料是上一步第 3 步產生的，與原版相同。

use crate::backend::{BackendConfig, Interrupted, Px4Backend, Waiter};
use crate::dynamics::{LinearDrag, NUM_ROTORS, QuadraticThrustCurve, ThrustConfig, propeller_visuals};
use crate::rng::Noise;
use crate::rot::Frames;
use crate::sensors::{
    Barometer, BarometerConfig, Gps, GpsConfig, Imu, ImuConfig, Magnetometer, MagnetometerConfig,
};
use crate::state::State;
use crate::stats::{Stats, now_if};

#[derive(Clone, Debug)]
pub struct CoreConfig {
    /// 世界原點（PegasusInterface 的 global_coordinates，預設取自 Pegasus configs.yaml）。
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
    /// false 時所有雜訊與偏差為 0。
    pub noise: bool,
    /// numpy 全域亂數的種子；None 時取作業系統熵。
    pub seed: Option<u32>,
    pub imu: ImuConfig,
    pub gps: GpsConfig,
    pub barometer: BarometerConfig,
    pub magnetometer: MagnetometerConfig,
    pub thrust: ThrustConfig,
    /// LinearDrag 係數（MultirotorConfig 預設 [0.50, 0.30, 0.0]）。
    pub drag: [f64; 3],
    pub backend: BackendConfig,
    /// 是否量各段耗時。
    pub profile: bool,
}

impl Default for CoreConfig {
    fn default() -> Self {
        Self {
            latitude: 38.736832,
            longitude: -9.137977,
            altitude: 90.0,
            noise: true,
            seed: None,
            imu: ImuConfig::default(),
            gps: GpsConfig::default(),
            barometer: BarometerConfig::default(),
            magnetometer: MagnetometerConfig::default(),
            thrust: ThrustConfig::default(),
            drag: [0.50, 0.30, 0.0],
            backend: BackendConfig::default(),
            profile: true,
        }
    }
}

/// step 的輸出：剛體自身座標的力與力矩，列 0 機身、列 1 到 4 旋翼；以及旋翼動畫的 joint 角速度。
#[derive(Clone, Copy, Debug, Default)]
pub struct StepOut {
    pub forces: [[f64; 3]; NUM_ROTORS + 1],
    pub torques: [[f64; 3]; NUM_ROTORS + 1],
    pub rotor_anim: [f64; NUM_ROTORS],
}

#[derive(Debug)]
pub enum StepError {
    /// 四元數範數為 0（scipy from_quat 會丟 ValueError）。
    ZeroQuaternion,
    /// 等待 PX4 時被中止（Python 端有待處理的訊號）。
    Interrupted,
}

impl From<Interrupted> for StepError {
    fn from(_: Interrupted) -> Self {
        StepError::Interrupted
    }
}

pub struct Core {
    pub cfg: CoreConfig,
    pub frames: Frames,
    pub state: State,
    pub thrust: QuadraticThrustCurve,
    pub drag: LinearDrag,
    pub barometer: Barometer,
    pub imu: Imu,
    pub magnetometer: Magnetometer,
    pub gps: Gps,
    pub noise: Noise,
    pub backend: Px4Backend,
    pub stats: Stats,
    pub last: StepOut,
    pub steps: u64,
}

impl Core {
    pub fn new(cfg: CoreConfig) -> std::io::Result<Self> {
        let seed = cfg.seed.unwrap_or_else(crate::rng::os_seed);
        Ok(Self {
            frames: Frames::new(),
            state: State::default(),
            thrust: QuadraticThrustCurve::new(cfg.thrust),
            drag: LinearDrag { coefficients: cfg.drag },
            barometer: Barometer::new(cfg.barometer, cfg.altitude),
            imu: Imu::new(cfg.imu),
            magnetometer: Magnetometer::new(cfg.magnetometer, cfg.latitude, cfg.longitude),
            gps: Gps::new(cfg.gps, cfg.latitude, cfg.longitude, cfg.altitude),
            noise: Noise::new(cfg.noise, seed),
            backend: Px4Backend::new(cfg.backend.clone())?,
            stats: Stats::default(),
            last: StepOut::default(),
            steps: 0,
            cfg,
        })
    }

    /// 一個物理步。pos、lin_vel、ang_vel 為世界 ENU；quat_wxyz 為 Isaac 的 (w, x, y, z)。
    pub fn step<W: Waiter>(
        &mut self,
        dt: f64,
        pos: [f64; 3],
        quat_wxyz: [f64; 4],
        lin_vel: [f64; 3],
        ang_vel: [f64; 3],
        w: &mut W,
    ) -> Result<StepOut, StepError> {
        let profile = self.cfg.profile;
        let t0 = now_if(profile);

        // 1. update_state
        self.state.update(dt, pos, quat_wxyz, lin_vel, ang_vel).map_err(|_| StepError::ZeroQuaternion)?;
        let t1 = self.stats.state.lap(t0);

        // 2. update：推力、阻力、施力組裝、旋翼動畫
        self.thrust.set_input_reference(self.backend.input_reference());
        self.thrust.update();
        let drag = self.drag.update(&self.state);
        let mut out = StepOut::default();
        out.forces[0] = drag;
        for i in 0..NUM_ROTORS {
            out.forces[i + 1][2] = self.thrust.force[i];
        }
        out.torques[0][2] = self.thrust.rolling_moment;
        out.rotor_anim = propeller_visuals(&self.thrust.force, &self.cfg.thrust.rot_dir);
        self.stats.dynamics.lap(t1);

        // 2'. backend.update（內部自行計時 mavlink_wait、mavlink_send）
        let r = self.backend.update(dt, w, &mut self.stats, profile);
        r?;
        let t2 = now_if(profile);

        // 3. update_sensors（MultirotorConfig 預設次序：Barometer、IMU、Magnetometer、GPS）
        if let Some(d) = self.barometer.update(&self.state, dt, &mut self.noise) {
            self.backend.update_bar_data(&d);
        }
        if let Some(d) = self.imu.update(&self.state, dt, &self.frames, &mut self.noise) {
            self.backend.update_imu_data(&d);
        }
        if let Some(d) = self.magnetometer.update(&self.state, dt, &self.frames, &mut self.noise) {
            self.backend.update_mag_data(&d);
        }
        if let Some(d) = self.gps.update(&self.state, dt, &mut self.noise) {
            self.backend.update_gps_data(&d);
        }
        let t3 = self.stats.sensors.lap(t2);

        // 4. update_sim_state
        self.backend.update_state(&self.state, &self.frames);
        self.stats.sim_state.lap(t3);

        self.steps += 1;
        self.last = out;
        Ok(out)
    }

    /// 不連線模式下指定旋翼參考（rad/s，未截斷），相當於 backend.input_reference() 的回傳值。
    /// 連線模式下也可用，但下一則 HIL_ACTUATOR_CONTROLS 會覆寫。
    pub fn set_rotor_reference(&mut self, r: [f64; NUM_ROTORS]) {
        self.backend.rotor_reference = r;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::NoWaiter;

    fn offline(noise: bool) -> Core {
        let mut cfg = CoreConfig { noise, seed: Some(7), ..Default::default() };
        cfg.backend.endpoint = None;
        Core::new(cfg).unwrap()
    }

    #[test]
    fn hover_forces() {
        let mut c = offline(false);
        c.set_rotor_reference([600.0, 600.0, 600.0, 600.0]);
        let o = c.step(0.004, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0], [0.0; 3], [0.0; 3], &mut NoWaiter).unwrap();
        for i in 1..=4 {
            assert_eq!(o.forces[i], [0.0, 0.0, 8.54858e-6 * 600.0 * 600.0]);
        }
        // 轉向 [-1, -1, 1, 1] 相消
        assert_eq!(o.torques[0][2], 0.0);
        assert_eq!(o.rotor_anim, [-100.0, -100.0, 100.0, 100.0]);
    }

    #[test]
    fn imu_reads_gravity_at_rest() {
        let mut c = offline(false);
        for _ in 0..3 {
            c.step(0.004, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0], [0.0; 3], [0.0; 3], &mut NoWaiter).unwrap();
        }
        // FRD 機身靜止時加速度計讀到 -g（z 向下）
        let a = c.imu.out.linear_acceleration;
        assert!(a[0].abs() < 1e-12 && a[1].abs() < 1e-12 && (a[2] + 9.80665).abs() < 1e-12);
        assert_eq!(c.backend.sensor.fix_type, 3);
    }

    #[test]
    fn zero_quaternion_is_error() {
        let mut c = offline(false);
        let r = c.step(0.004, [0.0; 3], [0.0; 4], [0.0; 3], [0.0; 3], &mut NoWaiter);
        assert!(matches!(r, Err(StepError::ZeroQuaternion)));
    }
}
