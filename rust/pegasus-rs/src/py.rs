//! PyO3 介面：Python 模組 `pegasus_rs`，類別 `Core`。

use std::time::Duration;

use numpy::{PyArray1, PyArray2, PyArrayDyn, PyArrayMethods, PyUntypedArrayMethods};
use pyo3::exceptions::{PyKeyboardInterrupt, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::backend::{Interrupted, Waiter};
use crate::core::{Core, CoreConfig, StepError};
use crate::dynamics::NUM_ROTORS;
use crate::link::Endpoint;
use crate::rigid::{Body, BodyConfig};
use crate::stats::{Stats, now_if};

// ------------------------------------------------------------------ 等待時釋放 GIL

struct PyWaiter<'py> {
    py: Python<'py>,
    err: Option<PyErr>,
}

impl Waiter for PyWaiter<'_> {
    fn blocking<R: Send>(&mut self, f: impl FnOnce() -> R + Send) -> R {
        self.py.detach(f)
    }

    fn should_abort(&mut self) -> bool {
        match self.py.check_signals() {
            Ok(()) => false,
            Err(e) => {
                self.err = Some(e);
                true
            }
        }
    }
}

// ------------------------------------------------------------------ 設定字典

/// 讀設定字典並記錄用過的鍵，結束時拒絕不認得的鍵（避免拼錯鍵名卻默默用預設值）。
struct Cfg<'py> {
    d: Bound<'py, PyDict>,
    path: String,
    used: Vec<&'static str>,
}

impl<'py> Cfg<'py> {
    fn new(d: Bound<'py, PyDict>, path: &str) -> Self {
        Self { d, path: path.to_string(), used: Vec::new() }
    }

    /// 取值；鍵不存在回傳 None，值為 Python None 回傳 Some(None)。
    fn raw(&mut self, key: &'static str) -> PyResult<Option<Option<Bound<'py, PyAny>>>> {
        self.used.push(key);
        Ok(self.d.get_item(key)?.map(|v| if v.is_none() { None } else { Some(v) }))
    }

    fn err(&self, key: &str, what: &str) -> PyErr {
        PyValueError::new_err(format!("設定 {}{} {}", self.path, key, what))
    }

    fn f64(&mut self, key: &'static str, out: &mut f64) -> PyResult<()> {
        if let Some(v) = self.raw(key)? {
            let v = v.ok_or_else(|| self.err(key, "不可為 None"))?;
            *out = v.extract::<f64>().map_err(|_| self.err(key, "要是數值"))?;
        }
        Ok(())
    }

    fn bool(&mut self, key: &'static str, out: &mut bool) -> PyResult<()> {
        if let Some(v) = self.raw(key)? {
            let v = v.ok_or_else(|| self.err(key, "不可為 None"))?;
            *out = v.extract::<bool>().map_err(|_| self.err(key, "要是 bool"))?;
        }
        Ok(())
    }

    fn arr<const N: usize>(&mut self, key: &'static str, out: &mut [f64; N]) -> PyResult<()> {
        if let Some(v) = self.raw(key)? {
            let v = v.ok_or_else(|| self.err(key, "不可為 None"))?;
            let x: Vec<f64> = v.extract().map_err(|_| self.err(key, "要是數值序列"))?;
            if x.len() != N {
                return Err(self.err(key, &format!("長度要是 {N}，收到 {}", x.len())));
            }
            out.copy_from_slice(&x);
        }
        Ok(())
    }

    fn sub(&mut self, key: &'static str) -> PyResult<Option<Cfg<'py>>> {
        match self.raw(key)? {
            None | Some(None) => Ok(None),
            Some(Some(v)) => {
                let d = v.cast_into::<PyDict>().map_err(|_| self.err(key, "要是 dict"))?;
                Ok(Some(Cfg::new(d, &format!("{}{}.", self.path, key))))
            }
        }
    }

    fn finish(self) -> PyResult<()> {
        for k in self.d.keys() {
            let k: String = k.extract().map_err(|_| PyValueError::new_err(format!("設定 {} 的鍵要是字串", self.path)))?;
            if !self.used.contains(&k.as_str()) {
                return Err(PyValueError::new_err(format!("設定 {}{} 不認得", self.path, k)));
            }
        }
        Ok(())
    }
}

fn parse_config(d: Option<Bound<'_, PyDict>>) -> PyResult<CoreConfig> {
    let mut c = CoreConfig::default();
    let Some(d) = d else { return Ok(c) };
    let mut t = Cfg::new(d, "");
    t.f64("latitude", &mut c.latitude)?;
    t.f64("longitude", &mut c.longitude)?;
    t.f64("altitude", &mut c.altitude)?;
    t.bool("noise", &mut c.noise)?;
    t.bool("profile", &mut c.profile)?;
    if let Some(v) = t.raw("seed")? {
        c.seed = match v {
            None => None,
            Some(v) => Some(v.extract::<u32>().map_err(|_| t.err("seed", "要是 0 到 2**32-1 的整數"))?),
        };
    }
    if let Some(v) = t.raw("num_rotors")? {
        let n: usize = v.ok_or_else(|| t.err("num_rotors", "不可為 None"))?.extract()?;
        if n != NUM_ROTORS {
            return Err(t.err("num_rotors", "只支援 4"));
        }
    }

    // MAVLink 後端
    let mut baud: u32 = 115200;
    if let Some(v) = t.raw("baud")? {
        baud = v.ok_or_else(|| t.err("baud", "不可為 None"))?.extract()?;
    }
    if let Some(v) = t.raw("connection")? {
        c.backend.endpoint = match v {
            None => None,
            Some(s) => {
                let s: String = s.extract().map_err(|_| t.err("connection", "要是字串或 None"))?;
                Some(Endpoint::parse(&s, baud).map_err(PyValueError::new_err)?)
            }
        };
    } else if let Some(Endpoint::Serial { baud: b, .. }) = &mut c.backend.endpoint {
        *b = baud;
    }
    t.bool("lockstep", &mut c.backend.lockstep)?;
    if let Some(v) = t.raw("lockstep_timeout")? {
        c.backend.lockstep_timeout = match v {
            None => None,
            Some(v) => {
                let s: f64 = v.extract()?;
                if !(s > 0.0 && s.is_finite()) {
                    return Err(t.err("lockstep_timeout", "要是正數秒數或 None"));
                }
                Some(Duration::from_secs_f64(s))
            }
        };
    }
    t.arr("input_offset", &mut c.backend.input_offset)?;
    t.arr("input_scaling", &mut c.backend.input_scaling)?;
    t.arr("zero_position_armed", &mut c.backend.zero_position_armed)?;
    if let Some(v) = t.raw("sysid")? {
        c.backend.sysid = v.ok_or_else(|| t.err("sysid", "不可為 None"))?.extract()?;
    }
    if let Some(v) = t.raw("compid")? {
        c.backend.compid = v.ok_or_else(|| t.err("compid", "不可為 None"))?.extract()?;
    }

    // 動力學
    t.arr("drag", &mut c.drag)?;
    if let Some(mut s) = t.sub("thrust_curve")? {
        if let Some(v) = s.raw("num_rotors")? {
            let n: usize = v.ok_or_else(|| s.err("num_rotors", "不可為 None"))?.extract()?;
            if n != NUM_ROTORS {
                return Err(s.err("num_rotors", "只支援 4"));
            }
        }
        let th = &mut c.thrust;
        s.arr("rotor_constant", &mut th.rotor_constant)?;
        s.arr("rolling_moment_coefficient", &mut th.rolling_moment_coefficient)?;
        s.arr("rot_dir", &mut th.rot_dir)?;
        s.arr("min_rotor_velocity", &mut th.min_rotor_velocity)?;
        s.arr("max_rotor_velocity", &mut th.max_rotor_velocity)?;
        s.finish()?;
    }

    // 感測器：鍵名與 Pegasus 各感測器的 config dict 相同
    if let Some(mut s) = t.sub("imu")? {
        let m = &mut c.imu;
        s.f64("update_rate", &mut m.update_rate)?;
        if let Some(mut g) = s.sub("gyroscope")? {
            g.f64("noise_density", &mut m.gyro_noise_density)?;
            g.f64("random_walk", &mut m.gyro_random_walk)?;
            g.f64("bias_correlation_time", &mut m.gyro_bias_correlation_time)?;
            g.f64("turn_on_bias_sigma", &mut m.gyro_turn_on_bias_sigma)?;
            g.finish()?;
        }
        if let Some(mut a) = s.sub("accelerometer")? {
            a.f64("noise_density", &mut m.accel_noise_density)?;
            a.f64("random_walk", &mut m.accel_random_walk)?;
            a.f64("bias_correlation_time", &mut m.accel_bias_correlation_time)?;
            a.f64("turn_on_bias_sigma", &mut m.accel_turn_on_bias_sigma)?;
            a.finish()?;
        }
        s.finish()?;
    }
    if let Some(mut s) = t.sub("gps")? {
        let g = &mut c.gps;
        s.f64("update_rate", &mut g.update_rate)?;
        s.f64("fix_type", &mut g.fix_type)?;
        s.f64("eph", &mut g.eph)?;
        s.f64("epv", &mut g.epv)?;
        s.f64("sattelites_visible", &mut g.sattelites_visible)?;
        s.f64("gps_xy_random_walk", &mut g.gps_xy_random_walk)?;
        s.f64("gps_z_random_walk", &mut g.gps_z_random_walk)?;
        s.f64("gps_xy_noise_density", &mut g.gps_xy_noise_density)?;
        s.f64("gps_z_noise_density", &mut g.gps_z_noise_density)?;
        s.f64("gps_vxy_noise_density", &mut g.gps_vxy_noise_density)?;
        s.f64("gps_vz_noise_density", &mut g.gps_vz_noise_density)?;
        s.f64("gps_correlation_time", &mut g.gps_correlation_time)?;
        s.finish()?;
    }
    if let Some(mut s) = t.sub("barometer")? {
        let b = &mut c.barometer;
        s.f64("update_rate", &mut b.update_rate)?;
        s.f64("temperature_msl", &mut b.temperature_msl)?;
        s.f64("pressure_msl", &mut b.pressure_msl)?;
        s.f64("lapse_rate", &mut b.lapse_rate)?;
        s.f64("air_density_msl", &mut b.air_density_msl)?;
        s.f64("absolute_zero", &mut b.absolute_zero)?;
        s.f64("drift_pa_per_sec", &mut b.drift_pa_per_sec)?;
        s.finish()?;
    }
    if let Some(mut s) = t.sub("magnetometer")? {
        let m = &mut c.magnetometer;
        s.f64("update_rate", &mut m.update_rate)?;
        s.f64("noise_density", &mut m.noise_density)?;
        s.f64("random_walk", &mut m.random_walk)?;
        s.f64("bias_correlation_time", &mut m.bias_correlation_time)?;
        s.finish()?;
    }
    t.finish()?;
    Ok(c)
}

// ------------------------------------------------------------------ 輸入向量

/// 讀長度 N 的向量：float64 或 float32 的 numpy 陣列（任意形狀，元素數要是 N），或一般數值序列。
fn read_vec<const N: usize>(obj: &Bound<'_, PyAny>, name: &str) -> PyResult<[f64; N]> {
    let mut out = [0.0; N];
    if let Ok(a) = obj.cast::<PyArrayDyn<f64>>() {
        if a.len() != N {
            return Err(PyValueError::new_err(format!("{name} 要有 {N} 個元素，收到 {}", a.len())));
        }
        // SAFETY: 持有 GIL、只讀，讀完前不呼叫任何 Python 程式碼
        match unsafe { a.as_slice() } {
            Ok(s) => out.copy_from_slice(s),
            Err(_) => {
                for (o, v) in out.iter_mut().zip(a.readonly().as_array().iter()) {
                    *o = *v;
                }
            }
        }
        return Ok(out);
    }
    if let Ok(a) = obj.cast::<PyArrayDyn<f32>>() {
        if a.len() != N {
            return Err(PyValueError::new_err(format!("{name} 要有 {N} 個元素，收到 {}", a.len())));
        }
        // SAFETY: 同上
        match unsafe { a.as_slice() } {
            Ok(s) => {
                for (o, v) in out.iter_mut().zip(s) {
                    *o = *v as f64;
                }
            }
            Err(_) => {
                for (o, v) in out.iter_mut().zip(a.readonly().as_array().iter()) {
                    *o = *v as f64;
                }
            }
        }
        return Ok(out);
    }
    let v: Vec<f64> = obj
        .extract()
        .map_err(|_| PyTypeError::new_err(format!("{name} 要是 float64/float32 的 numpy 陣列或數值序列")))?;
    if v.len() != N {
        return Err(PyValueError::new_err(format!("{name} 要有 {N} 個元素，收到 {}", v.len())));
    }
    out.copy_from_slice(&v);
    Ok(out)
}

// ------------------------------------------------------------------ 類別

/// Pegasus 一台多旋翼的物理步核心（Isaac 讀寫以外的全部計算與 MAVLink 收送）。
///
/// 用法：
///     core = pegasus_rs.Core({"connection": "tcpin:localhost:4560", "lockstep": True})
///     forces, torques, rotor_anim = core.step(dt, pos_enu, quat_wxyz, lin_vel_enu, ang_vel_enu)
///
/// forces、torques 為 (5, 3) float64，列 0 機身、列 1 到 4 旋翼，剛體自身座標，
/// 對應 apply_forces_and_torques_at_pos(..., local_frame=True)；rotor_anim 為 (4,) float64 旋翼 joint 角速度。
#[pyclass(name = "Core", module = "pegasus_rs")]
pub struct PyCore {
    core: Core,
    /// attach_body 之後才有：沒有物理引擎時（CARLA）由 Rust 積分剛體。
    body: Option<(BodyConfig, Body)>,
}

fn stats_dict<'py>(py: Python<'py>, s: &Stats) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    for (name, p) in s.entries() {
        let e = PyDict::new(py);
        e.set_item("ns", p.ns)?;
        e.set_item("calls", p.calls)?;
        d.set_item(name, e)?;
    }
    Ok(d)
}

#[pymethods]
impl PyCore {
    #[new]
    #[pyo3(signature = (config = None))]
    fn new(config: Option<Bound<'_, PyDict>>) -> PyResult<Self> {
        let cfg = parse_config(config)?;
        let core = Core::new(cfg)?;
        Ok(Self { core, body: None })
    }

    /// 一個物理步，回傳 (forces (5,3), torques (5,3), rotor_anim (4,))。
    /// lockstep 等待 PX4 時釋放 GIL；等待中收到 Ctrl-C 會丟 KeyboardInterrupt。
    #[allow(clippy::type_complexity)]
    fn step<'py>(
        &mut self,
        py: Python<'py>,
        dt: f64,
        pos_enu: &Bound<'py, PyAny>,
        quat_wxyz: &Bound<'py, PyAny>,
        lin_vel_enu: &Bound<'py, PyAny>,
        ang_vel_enu: &Bound<'py, PyAny>,
    ) -> PyResult<(Bound<'py, PyArray2<f64>>, Bound<'py, PyArray2<f64>>, Bound<'py, PyArray1<f64>>)> {
        let t0 = now_if(self.core.cfg.profile);
        let pos = read_vec::<3>(pos_enu, "pos_enu")?;
        let q = read_vec::<4>(quat_wxyz, "quat_wxyz")?;
        let v = read_vec::<3>(lin_vel_enu, "lin_vel_enu")?;
        let w = read_vec::<3>(ang_vel_enu, "ang_vel_enu")?;
        let mut waiter = PyWaiter { py, err: None };
        let out = match self.core.step(dt, pos, q, v, w, &mut waiter) {
            Ok(o) => o,
            Err(StepError::ZeroQuaternion) => {
                return Err(PyValueError::new_err("Found zero norm quaternions in `quat`."));
            }
            Err(StepError::Interrupted) => {
                return Err(waiter.err.take().unwrap_or_else(|| PyKeyboardInterrupt::new_err("等待 PX4 時中止")));
            }
        };
        // SAFETY: 新建的陣列在填滿前不會交給 Python
        let (f, tq, anim) = unsafe {
            let f = PyArray2::<f64>::new(py, [NUM_ROTORS + 1, 3], false);
            let tq = PyArray2::<f64>::new(py, [NUM_ROTORS + 1, 3], false);
            let anim = PyArray1::<f64>::new(py, [NUM_ROTORS], false);
            f.as_slice_mut().unwrap().copy_from_slice(out.forces.as_flattened());
            tq.as_slice_mut().unwrap().copy_from_slice(out.torques.as_flattened());
            anim.as_slice_mut().unwrap().copy_from_slice(&out.rotor_anim);
            (f, tq, anim)
        };
        self.core.stats.step.lap(t0);
        Ok((f, tq, anim))
    }

    /// 各段累計耗時與呼叫次數：{段名: {"ns": int, "calls": int}}。
    fn stats<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        stats_dict(py, &self.core.stats)
    }

    fn reset_stats(&mut self) {
        self.core.stats = Stats::default();
    }

    /// 連線與 lockstep 狀態。
    fn status<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let b = &self.core.backend;
        let d = PyDict::new(py);
        d.set_item("received_first_heartbeat", b.received_first_heartbeat)?;
        d.set_item("received_first_actuator", b.received_first_actuator)?;
        d.set_item("received_actuator", b.received_actuator)?;
        d.set_item("rotor_reference", PyList::new(py, b.rotor_reference)?)?;
        d.set_item("rotor_velocity", PyList::new(py, self.core.thrust.velocity)?)?;
        d.set_item("last_mode", b.last_mode)?;
        d.set_item("lockstep", b.cfg.lockstep)?;
        d.set_item("current_utime", b.current_utime)?;
        d.set_item("steps", self.core.steps)?;
        d.set_item("actuator_messages", b.actuator_messages)?;
        d.set_item("heartbeats_sent", b.heartbeats_sent)?;
        d.set_item("lockstep_timeouts", b.lockstep_timeouts)?;
        d.set_item("noise", self.core.noise.enabled())?;
        match &b.link {
            None => {
                d.set_item("connection", py.None())?;
                d.set_item("connected", false)?;
            }
            Some(l) => {
                d.set_item("connection", format!("{:?}", b.cfg.endpoint.as_ref().unwrap()))?;
                d.set_item("connected", l.connected())?;
                d.set_item("port", l.local_port())?;
                d.set_item("seq", l.seq())?;
                let s = l.stats;
                d.set_item("rx_bytes", s.rx_bytes)?;
                d.set_item("rx_messages", s.rx_messages)?;
                d.set_item("tx_messages", s.tx_messages)?;
                d.set_item("tx_bytes", s.tx_bytes)?;
                d.set_item("tx_dropped", s.tx_dropped)?;
                d.set_item("accepts", s.accepts)?;
                d.set_item("disconnects", s.disconnects)?;
                d.set_item("io_errors", s.io_errors)?;
                let p = l.parser_stats();
                d.set_item("crc_errors", p.crc_errors)?;
                d.set_item("unknown_messages", p.unknown)?;
            }
        }
        Ok(d)
    }

    /// 不連線模式下指定旋翼參考（rad/s），相當於 backend.input_reference()；對拍與基準測試用。
    fn set_rotor_reference(&mut self, reference: [f64; NUM_ROTORS]) {
        self.core.set_rotor_reference(reference);
    }

    /// 掛上 Rust 剛體積分（沒有物理引擎時用，例如 CARLA）。機身靜止在 (x, y, ground_z)，偏航 yaw（rad，ENU）。
    /// config 鍵：mass、inertia（3）、gravity、ground_z、substeps、rotor_pos_flu（4×3）；未給的取 rigid.rs 的預設。
    #[pyo3(signature = (x, y, yaw = 0.0, config = None))]
    fn attach_body(&mut self, x: f64, y: f64, yaw: f64, config: Option<Bound<'_, PyDict>>) -> PyResult<()> {
        let mut c = BodyConfig::default();
        if let Some(d) = config {
            let mut t = Cfg::new(d, "body.");
            t.f64("mass", &mut c.mass)?;
            t.arr("inertia", &mut c.inertia)?;
            t.f64("gravity", &mut c.gravity)?;
            t.f64("ground_z", &mut c.ground_z)?;
            if let Some(v) = t.raw("substeps")? {
                c.substeps = v.ok_or_else(|| t.err("substeps", "不可為 None"))?.extract().map_err(|_| t.err("substeps", "要是正整數"))?;
            }
            if let Some(v) = t.raw("rotor_pos_flu")? {
                let r: Vec<[f64; 3]> = v.ok_or_else(|| t.err("rotor_pos_flu", "不可為 None"))?.extract()
                    .map_err(|_| t.err("rotor_pos_flu", "要是 4 個 [x, y, z]"))?;
                if r.len() != NUM_ROTORS {
                    return Err(t.err("rotor_pos_flu", "要是 4 個 [x, y, z]"));
                }
                c.rotor_pos_flu.copy_from_slice(&r);
            }
            t.finish()?;
        }
        if !(c.mass > 0.0) || c.inertia.iter().any(|j| !(*j > 0.0)) || c.substeps == 0 {
            return Err(PyValueError::new_err("body：mass、inertia 要大於 0，substeps 至少 1"));
        }
        let b = Body::at_rest(x, y, yaw, &c);
        self.body = Some((c, b));
        Ok(())
    }

    /// 跑 n 個物理步：每步以目前剛體狀態呼叫 step（含 PX4 lockstep），再以算出的力積分 dt。
    /// 回傳 (pos_enu, quat_wxyz)，都是 tuple。等待 PX4 時釋放 GIL，Ctrl-C 丟 KeyboardInterrupt。
    #[allow(clippy::type_complexity)]
    fn advance(&mut self, py: Python<'_>, n: u32, dt: f64) -> PyResult<((f64, f64, f64), (f64, f64, f64, f64))> {
        let Some((cfg, body)) = self.body.as_mut() else {
            return Err(PyValueError::new_err("先呼叫 attach_body"));
        };
        let mut waiter = PyWaiter { py, err: None };
        for _ in 0..n {
            let t0 = now_if(self.core.cfg.profile);
            let out = match self.core.step(dt, body.pos, body.quat_wxyz(), body.vel, body.ang_vel_world(), &mut waiter) {
                Ok(o) => o,
                Err(StepError::ZeroQuaternion) => return Err(PyValueError::new_err("剛體四元數範數為 0")),
                Err(StepError::Interrupted) => {
                    return Err(waiter.err.take().unwrap_or_else(|| PyKeyboardInterrupt::new_err("等待 PX4 時中止")));
                }
            };
            body.integrate(cfg, &out, dt);
            self.core.stats.step.lap(t0);
        }
        let [x, y, z] = body.pos;
        let [qw, qx, qy, qz] = body.quat_wxyz();
        Ok(((x, y, z), (qw, qx, qy, qz)))
    }

    /// 剛體狀態：pos、vel（世界 ENU）、quat_wxyz（FLU 到 ENU）、ang_vel_body（FLU）、on_ground，以及 config。
    fn body_state<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let Some((c, b)) = self.body.as_ref() else {
            return Err(PyValueError::new_err("先呼叫 attach_body"));
        };
        let d = PyDict::new(py);
        d.set_item("pos", b.pos)?;
        d.set_item("vel", b.vel)?;
        d.set_item("quat_wxyz", b.quat_wxyz())?;
        d.set_item("ang_vel_body", b.w_body)?;
        d.set_item("on_ground", b.on_ground)?;
        let cfg = PyDict::new(py);
        cfg.set_item("mass", c.mass)?;
        cfg.set_item("inertia", c.inertia)?;
        cfg.set_item("gravity", c.gravity)?;
        cfg.set_item("ground_z", c.ground_z)?;
        cfg.set_item("substeps", c.substeps)?;
        cfg.set_item("rotor_pos_flu", c.rotor_pos_flu.to_vec())?;
        d.set_item("config", cfg)?;
        Ok(d)
    }

    /// 關閉 MAVLink 連線（釋放埠），相當於原版 backend.stop()。
    fn close(&mut self) {
        self.core.backend.close();
    }

    /// 內部狀態快照（對拍用）：State、各感測器最近一次輸出、SensorMsg、模擬真值。
    fn debug_state<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let c = &self.core;
        let d = PyDict::new(py);

        let st = PyDict::new(py);
        st.set_item("position", c.state.position)?;
        st.set_item("attitude", c.state.attitude)?;
        st.set_item("linear_velocity", c.state.linear_velocity)?;
        st.set_item("linear_body_velocity", c.state.linear_body_velocity)?;
        st.set_item("angular_velocity", c.state.angular_velocity)?;
        st.set_item("linear_acceleration", c.state.linear_acceleration)?;
        d.set_item("state", st)?;

        let imu = PyDict::new(py);
        imu.set_item("orientation", c.imu.out.orientation)?;
        imu.set_item("angular_velocity", c.imu.out.angular_velocity)?;
        imu.set_item("linear_acceleration", c.imu.out.linear_acceleration)?;
        imu.set_item("gyroscope_bias", c.imu.gyroscope_bias)?;
        imu.set_item("accelerometer_bias", c.imu.accelerometer_bias)?;
        d.set_item("imu", imu)?;

        let g = &c.gps.out;
        let gps = PyDict::new(py);
        gps.set_item("latitude", g.latitude)?;
        gps.set_item("longitude", g.longitude)?;
        gps.set_item("altitude", g.altitude)?;
        gps.set_item("eph", g.eph)?;
        gps.set_item("epv", g.epv)?;
        gps.set_item("speed", g.speed)?;
        gps.set_item("velocity_north", g.velocity_north)?;
        gps.set_item("velocity_east", g.velocity_east)?;
        gps.set_item("velocity_down", g.velocity_down)?;
        gps.set_item("fix_type", g.fix_type)?;
        gps.set_item("cog", g.cog)?;
        gps.set_item("sattelites_visible", g.sattelites_visible)?;
        gps.set_item("latitude_gt", g.latitude_gt)?;
        gps.set_item("longitude_gt", g.longitude_gt)?;
        gps.set_item("altitude_gt", g.altitude_gt)?;
        d.set_item("gps", gps)?;

        let baro = PyDict::new(py);
        baro.set_item("absolute_pressure", c.barometer.out.absolute_pressure)?;
        baro.set_item("pressure_altitude", c.barometer.out.pressure_altitude)?;
        baro.set_item("temperature", c.barometer.out.temperature)?;
        d.set_item("barometer", baro)?;

        let mag = PyDict::new(py);
        mag.set_item("magnetic_field", c.magnetometer.out.magnetic_field)?;
        d.set_item("magnetometer", mag)?;

        let s = &c.backend.sensor;
        let sm = PyDict::new(py);
        sm.set_item("xacc", s.xacc)?;
        sm.set_item("yacc", s.yacc)?;
        sm.set_item("zacc", s.zacc)?;
        sm.set_item("xgyro", s.xgyro)?;
        sm.set_item("ygyro", s.ygyro)?;
        sm.set_item("zgyro", s.zgyro)?;
        sm.set_item("abs_pressure", s.abs_pressure)?;
        sm.set_item("pressure_alt", s.pressure_alt)?;
        sm.set_item("temperature", s.temperature)?;
        sm.set_item("xmag", s.xmag)?;
        sm.set_item("ymag", s.ymag)?;
        sm.set_item("zmag", s.zmag)?;
        sm.set_item("fix_type", s.fix_type)?;
        sm.set_item("latitude_deg", s.latitude_deg)?;
        sm.set_item("longitude_deg", s.longitude_deg)?;
        sm.set_item("altitude", s.altitude)?;
        sm.set_item("eph", s.eph)?;
        sm.set_item("epv", s.epv)?;
        sm.set_item("velocity", s.velocity)?;
        sm.set_item("velocity_north", s.velocity_north)?;
        sm.set_item("velocity_east", s.velocity_east)?;
        sm.set_item("velocity_down", s.velocity_down)?;
        sm.set_item("cog", s.cog)?;
        sm.set_item("satellites_visible", s.satellites_visible)?;
        d.set_item("sensor_msg", sm)?;

        let m = &c.backend.sim;
        let sim = PyDict::new(py);
        sim.set_item("sim_attitude", m.sim_attitude)?;
        sim.set_item("sim_acceleration", m.sim_acceleration)?;
        sim.set_item("sim_angular_vel", m.sim_angular_vel)?;
        sim.set_item("sim_lat", m.sim_lat)?;
        sim.set_item("sim_lon", m.sim_lon)?;
        sim.set_item("sim_alt", m.sim_alt)?;
        sim.set_item("sim_ind_airspeed", m.sim_ind_airspeed)?;
        sim.set_item("sim_true_airspeed", m.sim_true_airspeed)?;
        sim.set_item("sim_velocity_inertial", m.sim_velocity_inertial)?;
        d.set_item("sim_state", sim)?;

        let th = PyDict::new(py);
        th.set_item("input_reference", c.thrust.input_reference)?;
        th.set_item("velocity", c.thrust.velocity)?;
        th.set_item("force", c.thrust.force)?;
        th.set_item("rolling_moment", c.thrust.rolling_moment)?;
        d.set_item("thrust", th)?;
        Ok(d)
    }
}

impl From<Interrupted> for PyErr {
    fn from(_: Interrupted) -> Self {
        PyKeyboardInterrupt::new_err("等待 PX4 時中止")
    }
}

/// Pegasus Simulator 物理步的 Rust 實作（pegasus-rs 第 1 級）。
#[pymodule(name = "pegasus_rs")]
pub mod pegasus_rs_module {
    use pyo3::prelude::*;

    #[pymodule_export]
    use super::PyCore;

    #[pymodule_init]
    fn init(m: &Bound<'_, PyModule>) -> PyResult<()> {
        m.add("__version__", env!("CARGO_PKG_VERSION"))?;
        Ok(())
    }
}
