//! backends/px4_mavlink_backend.py 的 PX4MavlinkBackend（不含 PX4 自動啟動）。

use std::time::{Duration, Instant};

use mavlite::{Heartbeat, HilGps, HilSensor, Message};

use crate::dynamics::NUM_ROTORS;
use crate::link::{Endpoint, Link, poll_fd};
use crate::rot::Frames;
use crate::sensors::{BarometerOut, GpsOut, ImuOut, MagnetometerOut};
use crate::state::State;
use crate::stats::{Stats, now_if};

/// SensorSource 位元碼（原版常數）。
pub mod sensor_source {
    pub const ACCEL: u32 = 7;
    pub const GYRO: u32 = 56;
    pub const MAG: u32 = 448;
    pub const BARO: u32 = 6656;
    pub const DIFF_PRESS: u32 = 1024;
}

/// MAV_MODE_FLAG_SAFETY_ARMED。
pub const MODE_FLAG_SAFETY_ARMED: u8 = 128;

/// 阻塞等待時把控制權交回呼叫端的介面：Python 端在此釋放 GIL 並檢查訊號。
pub trait Waiter {
    /// 執行可能阻塞的系統呼叫。PyO3 端以 `Python::detach` 包住，等待期間不持有 GIL。
    fn blocking<R: Send>(&mut self, f: impl FnOnce() -> R + Send) -> R;
    /// 每段等待之後呼叫；回傳 true 表示要中止（例如 Python 收到 Ctrl-C）。
    fn should_abort(&mut self) -> bool;
}

/// 純 Rust 使用（測試、基準）：直接執行，不會中止。
pub struct NoWaiter;

impl Waiter for NoWaiter {
    fn blocking<R: Send>(&mut self, f: impl FnOnce() -> R + Send) -> R {
        f()
    }
    fn should_abort(&mut self) -> bool {
        false
    }
}

/// 等待中被中止。
#[derive(Debug, Clone, Copy)]
pub struct Interrupted;

/// Python `int(x)`：向 0 截斷。NaN 與無窮大在 Python 會丟例外，這裡飽和轉換（NaN 為 0）。
#[inline]
pub fn py_int(x: f64) -> i64 {
    x.trunc() as i64
}

/// struct.pack('f', x)：有限值捨入後溢位時 Python 丟 OverflowError（整則訊息不送）。
#[inline]
fn pack_f32(x: f64) -> Option<f32> {
    let y = x as f32;
    if y.is_infinite() && !x.is_infinite() { None } else { Some(y) }
}

/// SensorMsg：等待送出的感測資料。GPS 欄位是 Python int（已乘上比例並截斷）。
#[derive(Clone, Copy, Debug)]
pub struct SensorMsg {
    pub new_imu_data: bool,
    pub received_first_imu: bool,
    pub xacc: f64,
    pub yacc: f64,
    pub zacc: f64,
    pub xgyro: f64,
    pub ygyro: f64,
    pub zgyro: f64,
    pub new_bar_data: bool,
    pub abs_pressure: f64,
    pub pressure_alt: f64,
    pub temperature: f64,
    pub new_mag_data: bool,
    pub xmag: f64,
    pub ymag: f64,
    pub zmag: f64,
    pub new_press_data: bool,
    pub diff_pressure: f64,
    pub new_gps_data: bool,
    pub fix_type: i64,
    pub latitude_deg: i64,
    pub longitude_deg: i64,
    pub altitude: i64,
    pub eph: i64,
    pub epv: i64,
    pub velocity: i64,
    pub velocity_north: i64,
    pub velocity_east: i64,
    pub velocity_down: i64,
    pub cog: i64,
    pub satellites_visible: i64,
}

impl Default for SensorMsg {
    fn default() -> Self {
        Self {
            new_imu_data: false,
            received_first_imu: false,
            xacc: 0.0,
            yacc: 0.0,
            zacc: 0.0,
            xgyro: 0.0,
            ygyro: 0.0,
            zgyro: 0.0,
            new_bar_data: false,
            abs_pressure: 0.0,
            pressure_alt: 0.0,
            temperature: 0.0,
            new_mag_data: false,
            xmag: 0.0,
            ymag: 0.0,
            zmag: 0.0,
            new_press_data: false,
            diff_pressure: 0.0,
            new_gps_data: false,
            fix_type: 0,
            latitude_deg: -999,
            longitude_deg: -999,
            altitude: -999,
            eph: 1,
            epv: 1,
            velocity: 0,
            velocity_north: 0,
            velocity_east: 0,
            velocity_down: 0,
            cog: 0,
            satellites_visible: 0,
        }
    }
}

/// SensorMsg 的模擬真值部分（backend.update_state 與 GPS 真值）。原版只存不送（send_ground_truth 從未被呼叫）。
#[derive(Clone, Copy, Debug)]
pub struct SimState {
    pub new_sim_state: bool,
    /// [w, x, y, z]
    pub sim_attitude: [f64; 4],
    /// int(加速度 NED × 1000)
    pub sim_acceleration: [i64; 3],
    pub sim_angular_vel: [f64; 3],
    /// int(緯度弧度 × 1e7)；原版怪癖：真值經緯度沒有轉成度
    pub sim_lat: i64,
    pub sim_lon: i64,
    pub sim_alt: i64,
    pub sim_ind_airspeed: i64,
    pub sim_true_airspeed: i64,
    pub sim_velocity_inertial: [i64; 3],
}

impl Default for SimState {
    fn default() -> Self {
        Self {
            new_sim_state: false,
            sim_attitude: [1.0, 0.0, 0.0, 0.0],
            sim_acceleration: [0; 3],
            sim_angular_vel: [0.0; 3],
            sim_lat: 0,
            sim_lon: 0,
            sim_alt: 0,
            sim_ind_airspeed: 0,
            sim_true_airspeed: 0,
            sim_velocity_inertial: [0; 3],
        }
    }
}

#[derive(Clone, Debug)]
pub struct BackendConfig {
    /// None：不連線（不收送 MAVLink），旋翼參考由 set_rotor_reference 給，供對拍與基準測試。
    pub endpoint: Option<Endpoint>,
    pub lockstep: bool,
    /// lockstep 等待上限；None 與原版相同，無限等待。
    pub lockstep_timeout: Option<Duration>,
    pub input_offset: [f64; NUM_ROTORS],
    pub input_scaling: [f64; NUM_ROTORS],
    pub zero_position_armed: [f64; NUM_ROTORS],
    /// pymavlink mavutil 預設 source_system=255、source_component=0。
    pub sysid: u8,
    pub compid: u8,
}

impl Default for BackendConfig {
    fn default() -> Self {
        Self {
            endpoint: Some(Endpoint::TcpIn { host: "localhost".into(), port: 4560 }),
            lockstep: true,
            lockstep_timeout: None,
            input_offset: [0.0; NUM_ROTORS],
            input_scaling: [1000.0; NUM_ROTORS],
            zero_position_armed: [100.0; NUM_ROTORS],
            sysid: 255,
            compid: 0,
        }
    }
}

pub struct Px4Backend {
    pub cfg: BackendConfig,
    pub link: Option<Link>,
    pub sensor: SensorMsg,
    pub sim: SimState,
    /// ThrusterControl._input_reference（rad/s，未截斷）。
    pub rotor_reference: [f64; NUM_ROTORS],
    pub received_first_actuator: bool,
    pub received_actuator: bool,
    pub received_first_heartbeat: bool,
    last_heartbeat_sent: Option<Instant>,
    pub current_utime: i64,
    /// 狀態回報用
    pub last_mode: Option<u8>,
    pub actuator_messages: u64,
    pub heartbeats_sent: u64,
    pub lockstep_timeouts: u64,
}

impl Px4Backend {
    pub fn new(cfg: BackendConfig) -> std::io::Result<Self> {
        let link = match &cfg.endpoint {
            Some(ep) => Some(Link::open(ep, cfg.sysid, cfg.compid)?),
            None => None,
        };
        Ok(Self {
            cfg,
            link,
            sensor: SensorMsg::default(),
            sim: SimState::default(),
            rotor_reference: [0.0; NUM_ROTORS],
            received_first_actuator: false,
            received_actuator: false,
            received_first_heartbeat: false,
            last_heartbeat_sent: None,
            current_utime: 0,
            last_mode: None,
            actuator_messages: 0,
            heartbeats_sent: 0,
            lockstep_timeouts: 0,
        })
    }

    /// `input_reference()`。
    pub fn input_reference(&self) -> [f64; NUM_ROTORS] {
        self.rotor_reference
    }

    /// 關閉連線（原版 backend.stop）。
    pub fn close(&mut self) {
        self.link = None;
    }

    // ------------------------------------------------ 感測資料（update_sensor）

    pub fn update_imu_data(&mut self, d: &ImuOut) {
        let s = &mut self.sensor;
        s.xacc = d.linear_acceleration[0];
        s.yacc = d.linear_acceleration[1];
        s.zacc = d.linear_acceleration[2];
        s.xgyro = d.angular_velocity[0];
        s.ygyro = d.angular_velocity[1];
        s.zgyro = d.angular_velocity[2];
        s.new_imu_data = true;
        s.received_first_imu = true;
    }

    pub fn update_gps_data(&mut self, d: &GpsOut) {
        let s = &mut self.sensor;
        s.fix_type = py_int(d.fix_type);
        s.latitude_deg = py_int(d.latitude * 10000000.0);
        s.longitude_deg = py_int(d.longitude * 10000000.0);
        s.altitude = py_int(d.altitude * 1000.0);
        s.eph = py_int(d.eph);
        s.epv = py_int(d.epv);
        s.velocity = py_int(d.speed * 100.0);
        s.velocity_north = py_int(d.velocity_north * 100.0);
        s.velocity_east = py_int(d.velocity_east * 100.0);
        s.velocity_down = py_int(d.velocity_down * 100.0);
        s.cog = py_int(d.cog * 100.0);
        s.satellites_visible = py_int(d.sattelites_visible);
        s.new_gps_data = true;
        self.sim.sim_lat = py_int(d.latitude_gt * 10000000.0);
        self.sim.sim_lon = py_int(d.longitude_gt * 10000000.0);
        self.sim.sim_alt = py_int(d.altitude_gt * 1000.0);
    }

    pub fn update_bar_data(&mut self, d: &BarometerOut) {
        let s = &mut self.sensor;
        s.temperature = d.temperature;
        s.abs_pressure = d.absolute_pressure;
        s.pressure_alt = d.pressure_altitude;
        s.new_bar_data = true;
    }

    pub fn update_mag_data(&mut self, d: &MagnetometerOut) {
        let s = &mut self.sensor;
        s.xmag = d.magnetic_field[0];
        s.ymag = d.magnetic_field[1];
        s.zmag = d.magnetic_field[2];
        s.new_mag_data = true;
    }

    // ------------------------------------------------ 模擬真值（update_state）

    pub fn update_state(&mut self, st: &State, f: &Frames) {
        let att = st.attitude_ned_frd(f);
        let s = &mut self.sim;
        s.sim_attitude = [att[3], att[0], att[1], att[2]];
        s.sim_angular_vel = st.angular_velocity_frd(f);
        let acc = st.linear_acceleration_ned(f);
        s.sim_acceleration = [py_int(acc[0] * 1000.0), py_int(acc[1] * 1000.0), py_int(acc[2] * 1000.0)];
        let lin = st.linear_velocity_ned(f);
        s.sim_velocity_inertial = [py_int(lin[0] * 100.0), py_int(lin[1] * 100.0), py_int(lin[2] * 100.0)];
        // 原版怪癖：「指示空速」取的是機身 FRD 加速度的 x 分量
        let body = st.linear_body_velocity_ned_frd(f);
        s.sim_ind_airspeed = py_int(body[0] * 100.0);
        let norm = (lin[0] * lin[0] + lin[1] * lin[1] + lin[2] * lin[2]).sqrt();
        s.sim_true_airspeed = py_int(norm * 100.0);
        s.new_sim_state = true;
    }

    // ------------------------------------------------ 每步收送（update）

    /// `update(dt)`。收訊（含 lockstep 阻塞）計入 mavlink_wait，送出計入 mavlink_send。
    pub fn update<W: Waiter>(&mut self, dt: f64, w: &mut W, stats: &mut Stats, profile: bool) -> Result<(), Interrupted> {
        if self.link.is_none() {
            return Ok(());
        }
        if !self.received_first_heartbeat {
            let t0 = now_if(profile);
            self.wait_for_first_heartbeat();
            stats.mavlink_wait.lap(t0);
            return Ok(());
        }
        // 已收過 IMU 但這一步沒有新的 IMU 資料時整步略過（原版 while ... return）
        if self.sensor.received_first_imu && !self.sensor.new_imu_data {
            return Ok(());
        }
        let t0 = now_if(profile);
        let r = self.poll_mavlink_messages(w);
        let t1 = stats.mavlink_wait.lap(t0);
        r?;

        // 1 Hz HEARTBEAT（牆鐘時間，與原版 time.time() 相同）
        if self.last_heartbeat_sent.is_none_or(|t| t.elapsed() > Duration::from_secs(1)) {
            self.send_heartbeat();
            self.last_heartbeat_sent = Some(Instant::now());
        }
        self.current_utime += py_int(dt * 1000000.0);
        let utime = self.current_utime;
        self.send_sensor_msgs(utime);
        self.send_gps_msgs(utime);
        // 同一步的 HEARTBEAT、HIL_SENSOR、HIL_GPS 一次寫出
        self.link.as_mut().unwrap().flush();
        stats.mavlink_send.lap(t1);
        Ok(())
    }

    /// `wait_for_first_hearbeat`：非阻塞讀到 HEARTBEAT 為止，之前的其他訊息丟棄。
    fn wait_for_first_heartbeat(&mut self) {
        let link = self.link.as_mut().unwrap();
        while let Some(m) = link.recv_msg() {
            if let Message::Heartbeat(_) = m {
                self.received_first_heartbeat = true;
                return;
            }
        }
    }

    /// `poll_mavlink_messages`。lockstep 且已收過致動命令時阻塞到收到下一則 HIL_ACTUATOR_CONTROLS；
    /// 否則把目前佇列讀空。
    fn poll_mavlink_messages<W: Waiter>(&mut self, w: &mut W) -> Result<(), Interrupted> {
        let needs_wait = self.received_first_actuator && self.cfg.lockstep;
        self.received_actuator = false;
        loop {
            let msg = if needs_wait { self.recv_blocking(w)? } else { self.link.as_mut().unwrap().recv_msg() };
            if let Some(Message::HilActuatorControls(a)) = &msg {
                self.received_first_actuator = true;
                self.received_actuator = true;
                self.actuator_messages += 1;
                self.handle_control(&a.controls, a.mode);
            }
            if !needs_wait && msg.is_some() {
                continue;
            }
            if !needs_wait || self.received_actuator {
                break;
            }
            if msg.is_none() {
                // 只有設了 lockstep_timeout 才會走到：逾時，本步不等了
                self.lockstep_timeouts += 1;
                break;
            }
        }
        Ok(())
    }

    /// `recv_match(blocking=True)`：沒有訊息時以 poll 等待（每段 50 ms，同 pymavlink 的 select(0.05)），
    /// 等待期間經 Waiter 釋放 GIL，每段之後檢查是否中止。
    fn recv_blocking<W: Waiter>(&mut self, w: &mut W) -> Result<Option<Message>, Interrupted> {
        let deadline = self.cfg.lockstep_timeout.map(|d| Instant::now() + d);
        let link = self.link.as_mut().unwrap();
        loop {
            if let Some(m) = link.recv_msg() {
                return Ok(Some(m));
            }
            let mut chunk = Duration::from_millis(50);
            if let Some(dl) = deadline {
                let now = Instant::now();
                if now >= dl {
                    return Ok(None);
                }
                chunk = chunk.min(dl - now);
            }
            let fd = link.wait_fd();
            let _ = w.blocking(move || poll_fd(fd, libc::POLLIN, Some(chunk)));
            if w.should_abort() {
                return Err(Interrupted);
            }
        }
    }

    /// `handle_control`：mode 含 armed 位元（128）時換算旋翼參考，否則歸零。
    /// drone/pegasus 的移植版已把原版的 `mode == 129` 改成位元判斷，這裡照移植版。
    pub fn handle_control(&mut self, controls: &[f32; 16], mode: u8) {
        self.last_mode = Some(mode);
        if mode & MODE_FLAG_SAFETY_ARMED != 0 {
            for i in 0..NUM_ROTORS {
                self.rotor_reference[i] = (controls[i] as f64 + self.cfg.input_offset[i]) * self.cfg.input_scaling[i]
                    + self.cfg.zero_position_armed[i];
            }
        } else {
            self.rotor_reference = [0.0; NUM_ROTORS];
        }
    }

    fn send_heartbeat(&mut self) {
        // heartbeat_send(MAV_TYPE_GENERIC, MAV_AUTOPILOT_INVALID, 0, 0, 0)，pymavlink 的 mavlink_version 預設 3
        let hb = Heartbeat { custom_mode: 0, type_: 0, autopilot: 8, base_mode: 0, system_status: 0, mavlink_version: 3 };
        self.link.as_mut().unwrap().queue(&hb);
        self.heartbeats_sent += 1;
    }

    fn send_sensor_msgs(&mut self, utime: i64) {
        let s = &mut self.sensor;
        let mut fields: u32 = 0;
        if s.new_imu_data {
            fields |= sensor_source::ACCEL | sensor_source::GYRO;
            s.new_imu_data = false;
        }
        if s.new_mag_data {
            fields |= sensor_source::MAG;
            s.new_mag_data = false;
        }
        if s.new_bar_data {
            fields |= sensor_source::BARO;
            s.new_bar_data = false;
        }
        if s.new_press_data {
            fields |= sensor_source::DIFF_PRESS;
            s.new_press_data = false;
        }
        // 任一欄位打包失敗時原版的 try/except 讓整則不送，這裡相同
        let build = || -> Option<HilSensor> {
            Some(HilSensor {
                time_usec: u64::try_from(utime).ok()?,
                xacc: pack_f32(s.xacc)?,
                yacc: pack_f32(s.yacc)?,
                zacc: pack_f32(s.zacc)?,
                xgyro: pack_f32(s.xgyro)?,
                ygyro: pack_f32(s.ygyro)?,
                zgyro: pack_f32(s.zgyro)?,
                xmag: pack_f32(s.xmag)?,
                ymag: pack_f32(s.ymag)?,
                zmag: pack_f32(s.zmag)?,
                abs_pressure: pack_f32(s.abs_pressure)?,
                diff_pressure: pack_f32(s.diff_pressure)?,
                pressure_alt: pack_f32(s.pressure_alt)?,
                // 原版怪癖：temperature 欄位填的是 GPS 高度（mm，整數）
                temperature: pack_f32(s.altitude as f64)?,
                fields_updated: fields,
                id: 0,
            })
        };
        if let Some(m) = build() {
            self.link.as_mut().unwrap().queue(&m);
        }
    }

    fn send_gps_msgs(&mut self, utime: i64) {
        let s = &mut self.sensor;
        if !s.new_gps_data {
            return;
        }
        s.new_gps_data = false;
        let build = || -> Option<HilGps> {
            Some(HilGps {
                time_usec: u64::try_from(utime).ok()?,
                lat: i32::try_from(s.latitude_deg).ok()?,
                lon: i32::try_from(s.longitude_deg).ok()?,
                alt: i32::try_from(s.altitude).ok()?,
                eph: u16::try_from(s.eph).ok()?,
                epv: u16::try_from(s.epv).ok()?,
                vel: u16::try_from(s.velocity).ok()?,
                vn: i16::try_from(s.velocity_north).ok()?,
                ve: i16::try_from(s.velocity_east).ok()?,
                vd: i16::try_from(s.velocity_down).ok()?,
                cog: u16::try_from(s.cog).ok()?,
                fix_type: u8::try_from(s.fix_type).ok()?,
                satellites_visible: u8::try_from(s.satellites_visible).ok()?,
                id: 0,
                yaw: 0,
            })
        };
        if let Some(m) = build() {
            self.link.as_mut().unwrap().queue(&m);
        }
    }
}
