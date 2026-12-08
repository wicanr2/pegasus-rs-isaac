//! sensors/{sensor,imu,gps,barometer,magnetometer}.py。
//!
//! 每個感測器照原版逐行改寫，運算次序（左結合）與原版相同，雜訊抽樣次序也相同，
//! 讓雜訊開啟時以同一種子也能與 Python 版逐步對拍。

use crate::geo::{self, GRAVITY_NORM, GRAVITY_VECTOR};
use crate::rng::Noise;
use crate::rot::{self, Frames, Quat, V3};
use crate::state::State;

/// sensor.py `update_at_rate` 裝飾器：累計時間達到週期（或第一次）才更新，
/// 並把累計時間（不是本步 dt）傳給感測器。
#[derive(Clone, Copy, Debug)]
pub struct RateGate {
    pub period: f64,
    pub first: bool,
    pub total: f64,
}

impl RateGate {
    pub fn new(rate_hz: f64) -> Self {
        Self { period: 1.0 / rate_hz, first: true, total: 0.0 }
    }

    #[inline]
    pub fn tick(&mut self, dt: f64) -> Option<f64> {
        self.total += dt;
        if self.total >= self.period || self.first {
            let t = self.total;
            self.first = false;
            self.total = 0.0;
            Some(t)
        } else {
            None
        }
    }
}

// ---------------------------------------------------------------- IMU

#[derive(Clone, Copy, Debug)]
pub struct ImuConfig {
    pub update_rate: f64,
    pub gyro_noise_density: f64,
    pub gyro_random_walk: f64,
    pub gyro_bias_correlation_time: f64,
    pub gyro_turn_on_bias_sigma: f64,
    pub accel_noise_density: f64,
    pub accel_random_walk: f64,
    pub accel_bias_correlation_time: f64,
    pub accel_turn_on_bias_sigma: f64,
}

impl Default for ImuConfig {
    /// imu.py 的預設值。
    fn default() -> Self {
        Self {
            update_rate: 250.0,
            gyro_noise_density: 0.0003393695767766752,
            gyro_random_walk: 3.878509448876288E-05,
            gyro_bias_correlation_time: 1.0E3,
            gyro_turn_on_bias_sigma: 0.008726646259971648,
            accel_noise_density: 0.004,
            accel_random_walk: 0.006,
            accel_bias_correlation_time: 300.0,
            accel_turn_on_bias_sigma: 0.196,
        }
    }
}

/// IMU 輸出（PX4 慣例：機身 FRD、世界 NED）。
#[derive(Clone, Copy, Debug)]
pub struct ImuOut {
    /// [x, y, z, w]
    pub orientation: Quat,
    pub angular_velocity: V3,
    pub linear_acceleration: V3,
}

#[derive(Clone, Debug)]
pub struct Imu {
    pub cfg: ImuConfig,
    pub gate: RateGate,
    pub gyroscope_bias: V3,
    pub accelerometer_bias: V3,
    pub prev_linear_velocity: V3,
    pub out: ImuOut,
}

impl Imu {
    pub fn new(cfg: ImuConfig) -> Self {
        Self {
            gate: RateGate::new(cfg.update_rate),
            cfg,
            gyroscope_bias: [0.0; 3],
            accelerometer_bias: [0.0; 3],
            prev_linear_velocity: [0.0; 3],
            out: ImuOut {
                orientation: [1.0, 0.0, 0.0, 0.0],
                angular_velocity: [0.0; 3],
                linear_acceleration: [0.0; 3],
            },
        }
    }

    pub fn update(&mut self, st: &State, dt: f64, f: &Frames, noise: &mut Noise) -> Option<ImuOut> {
        let dt = self.gate.tick(dt)?;
        let c = &self.cfg;

        // 原版怪癖：陀螺儀偏差的相關時間用的是加速度計的 bias_correlation_time
        let tau_g = c.accel_bias_correlation_time;
        let sigma_g_d = 1.0 / dt.sqrt() * c.gyro_noise_density;
        let sigma_b_g = c.gyro_random_walk;
        let sigma_b_g_d = (-sigma_b_g * sigma_b_g * tau_g / 2.0 * ((-2.0 * dt / tau_g).exp() - 1.0)).sqrt();
        let phi_g_d = (-1.0 / tau_g * dt).exp();

        let mut angular_velocity = [0.0; 3];
        for i in 0..3 {
            self.gyroscope_bias[i] = phi_g_d * self.gyroscope_bias[i] + sigma_b_g_d * noise.randn();
            angular_velocity[i] = st.angular_velocity[i] + sigma_g_d * noise.randn() + self.gyroscope_bias[i];
        }

        let tau_a = c.accel_bias_correlation_time;
        let sigma_a_d = 1.0 / dt.sqrt() * c.accel_noise_density;
        let sigma_b_a = c.accel_random_walk;
        let sigma_b_a_d = (-sigma_b_a * sigma_b_a * tau_a / 2.0 * ((-2.0 * dt / tau_a).exp() - 1.0)).sqrt();
        let phi_a_d = (-1.0 / tau_a * dt).exp();

        // 以世界座標速度差分求加速度，再扣重力
        let v = st.linear_velocity;
        let p = self.prev_linear_velocity;
        let acc_inertial = [
            (v[0] - p[0]) / dt - GRAVITY_VECTOR[0],
            (v[1] - p[1]) / dt - GRAVITY_VECTOR[1],
            (v[2] - p[2]) / dt - GRAVITY_VECTOR[2],
        ];
        self.prev_linear_velocity = v;
        let mut linear_acceleration = rot::apply_inv(&st.r, acc_inertial);

        for i in 0..3 {
            // 原版怪癖：加速度計偏差用 rand()（均勻分布）而不是 randn()，而且偏差沒有加到輸出
            self.accelerometer_bias[i] = phi_a_d * self.accelerometer_bias[i] + sigma_b_a_d * noise.rand();
            linear_acceleration[i] += sigma_a_d * noise.randn();
        }

        // 轉成 FRD-NED：ENU→NED * (姿態 * FLU→FRD)
        let attitude_frd_enu = rot::compose(st.q, f.q_flu_frd);
        let attitude_frd_ned = rot::compose(f.q_enu_ned, attitude_frd_enu);
        self.out = ImuOut {
            orientation: attitude_frd_ned,
            angular_velocity: rot::apply(&f.m_flu_frd, angular_velocity),
            linear_acceleration: rot::apply(&f.m_flu_frd, linear_acceleration),
        };
        Some(self.out)
    }
}

// ---------------------------------------------------------------- GPS

#[derive(Clone, Copy, Debug)]
pub struct GpsConfig {
    pub update_rate: f64,
    pub fix_type: f64,
    pub eph: f64,
    pub epv: f64,
    pub sattelites_visible: f64,
    pub gps_xy_random_walk: f64,
    pub gps_z_random_walk: f64,
    pub gps_xy_noise_density: f64,
    pub gps_z_noise_density: f64,
    pub gps_vxy_noise_density: f64,
    pub gps_vz_noise_density: f64,
    pub gps_correlation_time: f64,
}

impl Default for GpsConfig {
    /// gps.py 的預設值。
    fn default() -> Self {
        Self {
            update_rate: 250.0,
            fix_type: 3.0,
            eph: 1.0,
            epv: 1.0,
            sattelites_visible: 10.0,
            gps_xy_random_walk: 2.0,
            gps_z_random_walk: 4.0,
            gps_xy_noise_density: 2.0e-4,
            gps_z_noise_density: 4.0e-4,
            gps_vxy_noise_density: 0.2,
            gps_vz_noise_density: 0.4,
            gps_correlation_time: 60.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct GpsOut {
    /// 度
    pub latitude: f64,
    pub longitude: f64,
    /// m
    pub altitude: f64,
    pub eph: f64,
    pub epv: f64,
    pub speed: f64,
    pub velocity_north: f64,
    pub velocity_east: f64,
    pub velocity_down: f64,
    pub fix_type: f64,
    pub cog: f64,
    pub sattelites_visible: f64,
    /// 原版怪癖：真值經緯度是弧度，沒有轉成度
    pub latitude_gt: f64,
    pub longitude_gt: f64,
    pub altitude_gt: f64,
}

#[derive(Clone, Debug)]
pub struct Gps {
    pub cfg: GpsConfig,
    pub gate: RateGate,
    pub origin_lat: f64,
    pub origin_lon: f64,
    pub origin_alt: f64,
    pub random_walk_gps: V3,
    pub noise_gps_pos: V3,
    pub noise_gps_vel: V3,
    pub gps_bias: V3,
    pub out: GpsOut,
}

impl Gps {
    pub fn new(cfg: GpsConfig, origin_lat: f64, origin_lon: f64, origin_alt: f64) -> Self {
        Self {
            gate: RateGate::new(cfg.update_rate),
            cfg,
            origin_lat,
            origin_lon,
            origin_alt,
            random_walk_gps: [0.0; 3],
            noise_gps_pos: [0.0; 3],
            noise_gps_vel: [0.0; 3],
            gps_bias: [0.0; 3],
            out: GpsOut::default(),
        }
    }

    pub fn update(&mut self, st: &State, dt: f64, noise: &mut Noise) -> Option<GpsOut> {
        let dt = self.gate.tick(dt)?;
        let c = &self.cfg;

        self.random_walk_gps[0] = c.gps_xy_random_walk * dt.sqrt() * noise.randn();
        self.random_walk_gps[1] = c.gps_xy_random_walk * dt.sqrt() * noise.randn();
        self.random_walk_gps[2] = c.gps_z_random_walk * dt.sqrt() * noise.randn();

        self.noise_gps_pos[0] = c.gps_xy_noise_density * dt.sqrt() * noise.randn();
        self.noise_gps_pos[1] = c.gps_xy_noise_density * dt.sqrt() * noise.randn();
        self.noise_gps_pos[2] = c.gps_z_noise_density * dt.sqrt() * noise.randn();

        // 速度雜訊照樣抽樣（維持亂數次序），但原版沒有加到輸出
        self.noise_gps_vel[0] = c.gps_vxy_noise_density * dt.sqrt() * noise.randn();
        self.noise_gps_vel[1] = c.gps_vxy_noise_density * dt.sqrt() * noise.randn();
        self.noise_gps_vel[2] = c.gps_vz_noise_density * dt.sqrt() * noise.randn();

        for i in 0..3 {
            self.gps_bias[i] =
                self.gps_bias[i] + self.random_walk_gps[i] * dt - self.gps_bias[i] / c.gps_correlation_time;
        }

        let lat0 = self.origin_lat.to_radians();
        let lon0 = self.origin_lon.to_radians();
        let p = st.position;
        let pos_with_noise = [
            p[0] + self.noise_gps_pos[0] + self.gps_bias[0],
            p[1] + self.noise_gps_pos[1] + self.gps_bias[1],
            p[2] + self.noise_gps_pos[2] + self.gps_bias[2],
        ];
        let (latitude, longitude) = geo::reprojection(pos_with_noise, lat0, lon0);
        let (latitude_gt, longitude_gt) = geo::reprojection(p, lat0, lon0);

        let v = st.linear_velocity;
        let speed = (v[0] * v[0] + v[1] * v[1]).sqrt();
        // 原版算了 cog 但輸出固定為 0.0，這裡省略該段計算

        self.out = GpsOut {
            latitude: latitude.to_degrees(),
            longitude: longitude.to_degrees(),
            // 原版怪癖：高度是減去位置雜訊（不是加）再加偏差
            altitude: p[2] + self.origin_alt - self.noise_gps_pos[2] + self.gps_bias[2],
            eph: c.eph,
            epv: c.epv,
            speed,
            velocity_north: v[1],
            velocity_east: v[0],
            velocity_down: -v[2],
            fix_type: c.fix_type,
            cog: 0.0,
            sattelites_visible: c.sattelites_visible,
            latitude_gt,
            longitude_gt,
            altitude_gt: p[2] + self.origin_alt,
        };
        Some(self.out)
    }
}

// ---------------------------------------------------------------- 氣壓計

#[derive(Clone, Copy, Debug)]
pub struct BarometerConfig {
    pub update_rate: f64,
    pub temperature_msl: f64,
    pub pressure_msl: f64,
    pub lapse_rate: f64,
    pub air_density_msl: f64,
    pub absolute_zero: f64,
    pub drift_pa_per_sec: f64,
}

impl Default for BarometerConfig {
    /// barometer.py 的預設值。
    fn default() -> Self {
        Self {
            update_rate: 250.0,
            temperature_msl: 288.15,
            pressure_msl: 101325.0,
            lapse_rate: 0.0065,
            air_density_msl: 1.225,
            absolute_zero: -273.15,
            drift_pa_per_sec: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BarometerOut {
    /// hPa
    pub absolute_pressure: f64,
    /// m
    pub pressure_altitude: f64,
    /// °C
    pub temperature: f64,
}

#[derive(Clone, Debug)]
pub struct Barometer {
    pub cfg: BarometerConfig,
    pub gate: RateGate,
    pub origin_alt: f64,
    pub z_start: Option<f64>,
    pub rnd_use_last: bool,
    pub rnd_y2: f64,
    pub drift_pa: f64,
    pub out: BarometerOut,
}

impl Barometer {
    /// 原版建構時 origin_alt 預設 488，但 Vehicle 會以 PegasusInterface 的原點高度呼叫 initialize 覆寫。
    pub fn new(cfg: BarometerConfig, origin_alt: f64) -> Self {
        Self {
            gate: RateGate::new(cfg.update_rate),
            cfg,
            origin_alt,
            z_start: None,
            rnd_use_last: false,
            rnd_y2: 0.0,
            drift_pa: 0.0,
            out: BarometerOut::default(),
        }
    }

    pub fn update(&mut self, st: &State, dt: f64, noise: &mut Noise) -> Option<BarometerOut> {
        let dt = self.gate.tick(dt)?;
        let c = &self.cfg;

        let z_start = *self.z_start.get_or_insert(st.position[2]);
        let alt_rel = st.position[2] - z_start;
        let alt_amsl = self.origin_alt + alt_rel;
        let temperature_local = c.temperature_msl - c.lapse_rate * alt_amsl;
        let pressure_ratio = (c.temperature_msl / temperature_local).powf(5.2561);
        let absolute_pressure = c.pressure_msl / pressure_ratio;

        // 原版的極座標 Box–Muller。原版怪癖：x1、x2 取自 2·randn()−1（常態分布），不是均勻分布。
        // noise 關閉時不抽樣，雜訊為 0（照原版抽 0 會在 while 迴圈卡死）。
        let y1 = if !noise.enabled() {
            0.0
        } else if !self.rnd_use_last {
            let mut w = 1.0;
            let (mut x1, mut x2) = (0.0, 0.0);
            while w >= 1.0 {
                x1 = 2.0 * noise.randn() - 1.0;
                x2 = 2.0 * noise.randn() - 1.0;
                w = x1 * x1 + x2 * x2;
            }
            w = ((-2.0 * w.ln()) / w).sqrt();
            self.rnd_y2 = x2 * w;
            self.rnd_use_last = true;
            x1 * w
        } else {
            self.rnd_use_last = false;
            self.rnd_y2
        };

        let abs_pressure_noise = y1;
        self.drift_pa = self.drift_pa + c.drift_pa_per_sec * dt;
        // 原版怪癖：氣壓加的是漂移率 drift_pa_per_sec，不是累積的 drift_pa
        let absolute_pressure_noisy = absolute_pressure + abs_pressure_noise + c.drift_pa_per_sec;
        let absolute_pressure_noisy_hpa = absolute_pressure_noisy * 0.01;

        let density_ratio = (c.temperature_msl / temperature_local).powf(4.256);
        let air_density = c.air_density_msl / density_ratio;
        let pressure_altitude = alt_amsl - (abs_pressure_noise + self.drift_pa) / (GRAVITY_NORM * air_density);
        let temperature_celsius = temperature_local + c.absolute_zero;

        self.out = BarometerOut {
            absolute_pressure: absolute_pressure_noisy_hpa,
            pressure_altitude,
            temperature: temperature_celsius,
        };
        Some(self.out)
    }
}

// ---------------------------------------------------------------- 磁力計

#[derive(Clone, Copy, Debug)]
pub struct MagnetometerConfig {
    pub update_rate: f64,
    pub noise_density: f64,
    pub random_walk: f64,
    pub bias_correlation_time: f64,
}

impl Default for MagnetometerConfig {
    /// magnetometer.py 的預設值。
    fn default() -> Self {
        Self { update_rate: 250.0, noise_density: 0.4e-3, random_walk: 6.4e-6, bias_correlation_time: 6.0e2 }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MagnetometerOut {
    /// 機身 FRD，gauss
    pub magnetic_field: V3,
}

#[derive(Clone, Debug)]
pub struct Magnetometer {
    pub cfg: MagnetometerConfig,
    pub gate: RateGate,
    pub origin_lat: f64,
    pub origin_lon: f64,
    pub bias: V3,
    pub out: MagnetometerOut,
}

impl Magnetometer {
    pub fn new(cfg: MagnetometerConfig, origin_lat: f64, origin_lon: f64) -> Self {
        Self {
            gate: RateGate::new(cfg.update_rate),
            cfg,
            origin_lat,
            origin_lon,
            bias: [0.0; 3],
            out: MagnetometerOut::default(),
        }
    }

    pub fn update(&mut self, st: &State, dt: f64, f: &Frames, noise: &mut Noise) -> Option<MagnetometerOut> {
        let dt = self.gate.tick(dt)?;
        let c = &self.cfg;

        let (latitude, longitude) =
            geo::reprojection(st.position, self.origin_lat.to_radians(), self.origin_lon.to_radians());
        let (lat_d, lon_d) = (latitude.to_degrees(), longitude.to_degrees());
        let declination_rad = geo::mag_declination(lat_d, lon_d).to_radians();
        let inclination_rad = geo::mag_inclination(lat_d, lon_d).to_radians();
        let strength_ga = 0.01 * geo::mag_strength(lat_d, lon_d);

        let h = strength_ga * inclination_rad.cos();
        let z = inclination_rad.tan() * h;
        let x = h * declination_rad.cos();
        let y = h * declination_rad.sin();
        let magnetic_field_inertial = [x, y, z];

        // rot_body_to_world = ENU→NED * 姿態 * FLU→FRD.inv()；磁場用其反轉換轉到機身
        let rot_body_to_world = rot::compose(rot::compose(f.q_enu_ned, st.q), f.q_flu_frd_inv);
        let magnetic_field_body = rot::apply_inv(&rot::matrix(rot_body_to_world), magnetic_field_inertial);

        let tau = c.bias_correlation_time;
        let sigma_d = 1.0 / dt.sqrt() * c.noise_density;
        let sigma_b = c.random_walk;
        let sigma_b_d = (-sigma_b * sigma_b * tau / 2.0 * ((-2.0 * dt / tau).exp() - 1.0)).sqrt();
        let phi_d = (-1.0 / tau * dt).exp();

        let mut out = [0.0; 3];
        for i in 0..3 {
            self.bias[i] = phi_d * self.bias[i] + sigma_b_d * noise.randn();
            out[i] = magnetic_field_body[i] + sigma_d * noise.randn() + self.bias[i];
        }
        self.out = MagnetometerOut { magnetic_field: out };
        Some(self.out)
    }
}
