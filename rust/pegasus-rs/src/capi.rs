//! C ABI（feature `capi`）：給 pegasus-kit（第 2 級）的 C++ 薄殼在 Isaac 的物理步回呼裡直接呼叫，不經過 Python。
//!
//! 計算全部沿用 `core::Core`，與 PyO3 介面（`py.rs`）共用同一份程式；這裡只做 C 型別轉換、錯誤碼與 panic 攔截。
//! 對應的 C 標頭是 `rust/pegasus-kit/include/pegasus_core.h`，兩邊的結構欄位順序要一致。
//!
//! 建置（不含 PyO3）：`cargo rustc --lib --no-default-features --features capi --crate-type staticlib`，
//! 見 `rust/pegasus-kit/tools/build.sh`。
//!
//! 執行緒：同一個 `PegasusCore` 不可同時在兩個執行緒呼叫，`pegasus_core_request_abort` 例外，可從任何執行緒呼叫。

use std::ffi::{CStr, c_char, c_int};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use crate::backend::Waiter;
use crate::core::{Core, CoreConfig, StepError};
use crate::dynamics::NUM_ROTORS;
use crate::link::Endpoint;
use crate::stats::{PhaseStat, Stats, now_if};

/// `pegasus_core_step` 的回傳碼。
pub const PEGASUS_OK: c_int = 0;
/// 四元數範數為 0（PyO3 版丟 `ValueError("Found zero norm quaternions in `quat`.")`）。
pub const PEGASUS_ERR_ZERO_QUATERNION: c_int = 1;
/// lockstep 等待中被 `pegasus_core_request_abort` 中止。
pub const PEGASUS_ERR_ABORTED: c_int = 2;
/// 參數是空指標。
pub const PEGASUS_ERR_NULL: c_int = -1;
/// Rust 端 panic（已攔截，不跨越 C 邊界）。
pub const PEGASUS_ERR_PANIC: c_int = -2;

/// 建立核心的設定。沒有列出的設定（感測器參數、推力曲線、阻力係數、input_offset 等）一律用預設值，
/// 與 PyO3 版不給該鍵時相同。
#[repr(C)]
pub struct PegasusCoreConfig {
    /// 世界原點（度、度、公尺）。
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
    /// false 時所有雜訊與偏差為 0，不抽亂數。
    pub noise: bool,
    /// true 時用 `seed`，否則由作業系統取種子。
    pub has_seed: bool,
    pub seed: u32,
    /// 是否量各段耗時（`pegasus_core_stats` 的 ns）。
    pub profile: bool,
    pub lockstep: bool,
    /// `"tcpin:<host>:<port>"`、序列埠路徑（可加 `serial:` 前綴），或 NULL 表示不連線。
    pub connection: *const c_char,
    pub baud: u32,
    /// lockstep 等待上限（秒）；小於等於 0 表示無限等待（原版行為）。
    pub lockstep_timeout_s: f64,
}

/// 一步的輸出：剛體自身座標，列 0 機身、列 1 到 4 旋翼；旋翼動畫是 joint0 到 joint3 的角速度。
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PegasusStepOut {
    pub forces: [[f64; 3]; NUM_ROTORS + 1],
    pub torques: [[f64; 3]; NUM_ROTORS + 1],
    pub rotor_anim: [f64; NUM_ROTORS],
}

/// 連線與 lockstep 狀態，欄位意義同 PyO3 版 `status()`。沒有的值以 -1 表示。
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PegasusCoreStatus {
    pub received_first_heartbeat: bool,
    pub received_first_actuator: bool,
    pub received_actuator: bool,
    pub lockstep: bool,
    pub noise: bool,
    /// 有連線設定（非 NULL）。
    pub has_link: bool,
    pub connected: bool,
    /// 最近一則 HIL_ACTUATOR_CONTROLS 的 mode；還沒收過為 -1。
    pub last_mode: i32,
    /// 實際監聽埠；沒有為 -1。
    pub port: i32,
    pub seq: i32,
    pub rotor_reference: [f64; NUM_ROTORS],
    pub rotor_velocity: [f64; NUM_ROTORS],
    pub current_utime: i64,
    pub steps: u64,
    pub actuator_messages: u64,
    pub heartbeats_sent: u64,
    pub lockstep_timeouts: u64,
    pub rx_bytes: u64,
    pub rx_messages: u64,
    pub tx_messages: u64,
    pub tx_bytes: u64,
    pub tx_dropped: u64,
    pub accepts: u64,
    pub disconnects: u64,
    pub io_errors: u64,
    pub crc_errors: u64,
    pub unknown_messages: u64,
}

/// 一段的累計耗時與呼叫次數。
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PegasusPhaseStat {
    pub ns: u64,
    pub calls: u64,
}

/// 段數；順序同 `Stats::entries`：state、dynamics、mavlink_wait、mavlink_send、sensors、sim_state、step。
/// `step` 在這裡是整個 `pegasus_core_step`（含輸入輸出轉換）。
pub const PEGASUS_NUM_PHASES: usize = 7;

/// 不透明控制代碼。
pub struct PegasusCore {
    core: Core,
    abort: AtomicBool,
}

/// 等待 PX4 時不釋放任何鎖，每段（最長 50 ms）之後檢查中止旗標。
struct CWaiter<'a> {
    abort: &'a AtomicBool,
}

impl Waiter for CWaiter<'_> {
    fn blocking<R: Send>(&mut self, f: impl FnOnce() -> R + Send) -> R {
        f()
    }
    fn should_abort(&mut self) -> bool {
        self.abort.load(Ordering::Relaxed)
    }
}

/// 把錯誤訊息寫進呼叫端的緩衝區（UTF-8、以 NUL 結尾、必要時截斷）。
unsafe fn write_err(buf: *mut c_char, len: usize, msg: &str) {
    if buf.is_null() || len == 0 {
        return;
    }
    let bytes = msg.as_bytes();
    let n = bytes.len().min(len - 1);
    // SAFETY: 呼叫端保證 buf 至少有 len 個位元組
    unsafe {
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), buf.cast::<u8>(), n);
        *buf.add(n) = 0;
    }
}

/// 以預設值填入設定（與 PyO3 版 `Core()` 不帶參數相同）。`connection` 指向靜態字串 `"tcpin:localhost:4560"`。
///
/// # Safety
/// `out` 要指向可寫的 `PegasusCoreConfig`。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_default_config(out: *mut PegasusCoreConfig) {
    if out.is_null() {
        return;
    }
    let d = CoreConfig::default();
    static DEFAULT_CONN: &[u8] = b"tcpin:localhost:4560\0";
    let c = PegasusCoreConfig {
        latitude: d.latitude,
        longitude: d.longitude,
        altitude: d.altitude,
        noise: d.noise,
        has_seed: false,
        seed: 0,
        profile: d.profile,
        lockstep: d.backend.lockstep,
        connection: DEFAULT_CONN.as_ptr().cast(),
        baud: 115200,
        lockstep_timeout_s: 0.0,
    };
    // SAFETY: 呼叫端保證 out 可寫
    unsafe { out.write(c) };
}

fn config_from_c(c: &PegasusCoreConfig) -> Result<CoreConfig, String> {
    let mut cfg = CoreConfig {
        latitude: c.latitude,
        longitude: c.longitude,
        altitude: c.altitude,
        noise: c.noise,
        seed: c.has_seed.then_some(c.seed),
        profile: c.profile,
        ..Default::default()
    };
    cfg.backend.lockstep = c.lockstep;
    cfg.backend.lockstep_timeout = if c.lockstep_timeout_s > 0.0 {
        if !c.lockstep_timeout_s.is_finite() {
            return Err("lockstep_timeout_s 要是有限的秒數".into());
        }
        Some(Duration::from_secs_f64(c.lockstep_timeout_s))
    } else {
        None
    };
    cfg.backend.endpoint = if c.connection.is_null() {
        None
    } else {
        // SAFETY: 呼叫端保證 connection 是以 NUL 結尾的字串
        let s = unsafe { CStr::from_ptr(c.connection) };
        let s = s.to_str().map_err(|_| "connection 不是 UTF-8".to_string())?;
        Some(Endpoint::parse(s, c.baud)?)
    };
    Ok(cfg)
}

/// 建立核心並開始監聽（有連線設定時）。失敗回傳 NULL，原因寫進 `err`。
///
/// # Safety
/// `cfg` 要指向有效的設定；`err` 為 NULL 或至少 `err_len` 位元組的緩衝區。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_new(
    cfg: *const PegasusCoreConfig,
    err: *mut c_char,
    err_len: usize,
) -> *mut PegasusCore {
    let r = catch_unwind(|| -> Result<Box<PegasusCore>, String> {
        // SAFETY: 呼叫端保證 cfg 有效
        let c = unsafe { cfg.as_ref() }.ok_or("cfg 是 NULL")?;
        let cfg = config_from_c(c)?;
        let core = Core::new(cfg).map_err(|e| format!("建立核心失敗：{e}"))?;
        Ok(Box::new(PegasusCore { core, abort: AtomicBool::new(false) }))
    });
    match r {
        Ok(Ok(b)) => Box::into_raw(b),
        Ok(Err(m)) => {
            // SAFETY: 見函式說明
            unsafe { write_err(err, err_len, &m) };
            std::ptr::null_mut()
        }
        Err(_) => {
            // SAFETY: 見函式說明
            unsafe { write_err(err, err_len, "pegasus_core_new panic") };
            std::ptr::null_mut()
        }
    }
}

/// 釋放核心（含關閉連線）。NULL 不做事。
///
/// # Safety
/// `core` 要是 `pegasus_core_new` 的回傳值，且之後不再使用。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_free(core: *mut PegasusCore) {
    if !core.is_null() {
        // SAFETY: 見函式說明
        let _ = catch_unwind(AssertUnwindSafe(|| drop(unsafe { Box::from_raw(core) })));
    }
}

/// 一個物理步，順序同原版 `_physics_step`。pos、lin_vel、ang_vel 為世界 ENU；quat_wxyz 為 (w, x, y, z)。
/// 回傳 `PEGASUS_OK` 時 `out` 有效；其他回傳碼時 `out` 不變。
///
/// # Safety
/// 指標要指向對應長度（3、4、3、3）的 f64 陣列與可寫的 `PegasusStepOut`。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_step(
    core: *mut PegasusCore,
    dt: f64,
    pos: *const f64,
    quat_wxyz: *const f64,
    lin_vel: *const f64,
    ang_vel: *const f64,
    out: *mut PegasusStepOut,
) -> c_int {
    if core.is_null() || pos.is_null() || quat_wxyz.is_null() || lin_vel.is_null() || ang_vel.is_null() || out.is_null() {
        return PEGASUS_ERR_NULL;
    }
    let r = catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: 見函式說明
        let pc = unsafe { &mut *core };
        let t0 = now_if(pc.core.cfg.profile);
        // SAFETY: 見函式說明
        let (p, q, v, w) = unsafe {
            (
                pos.cast::<[f64; 3]>().read_unaligned(),
                quat_wxyz.cast::<[f64; 4]>().read_unaligned(),
                lin_vel.cast::<[f64; 3]>().read_unaligned(),
                ang_vel.cast::<[f64; 3]>().read_unaligned(),
            )
        };
        let mut waiter = CWaiter { abort: &pc.abort };
        let rc = match pc.core.step(dt, p, q, v, w, &mut waiter) {
            Ok(o) => {
                let so = PegasusStepOut { forces: o.forces, torques: o.torques, rotor_anim: o.rotor_anim };
                // SAFETY: 見函式說明
                unsafe { out.write_unaligned(so) };
                PEGASUS_OK
            }
            Err(StepError::ZeroQuaternion) => PEGASUS_ERR_ZERO_QUATERNION,
            Err(StepError::Interrupted) => PEGASUS_ERR_ABORTED,
        };
        pc.core.stats.step.lap(t0);
        rc
    }));
    r.unwrap_or(PEGASUS_ERR_PANIC)
}

/// 直接指定旋翼參考（rad/s），相當於 `backend.input_reference()`；不連線時用（P4 固定推力、對拍）。
///
/// # Safety
/// `reference` 要指向 4 個 f64。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_set_rotor_reference(core: *mut PegasusCore, reference: *const f64) {
    if core.is_null() || reference.is_null() {
        return;
    }
    // SAFETY: 見函式說明
    let (pc, r) = unsafe { (&mut *core, reference.cast::<[f64; NUM_ROTORS]>().read_unaligned()) };
    pc.core.set_rotor_reference(r);
}

/// 連線與 lockstep 狀態。
///
/// # Safety
/// `out` 要可寫。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_status(core: *const PegasusCore, out: *mut PegasusCoreStatus) {
    if core.is_null() || out.is_null() {
        return;
    }
    // SAFETY: 見函式說明
    let c = unsafe { &(*core).core };
    let b = &c.backend;
    let mut s = PegasusCoreStatus {
        received_first_heartbeat: b.received_first_heartbeat,
        received_first_actuator: b.received_first_actuator,
        received_actuator: b.received_actuator,
        lockstep: b.cfg.lockstep,
        noise: c.noise.enabled(),
        has_link: b.cfg.endpoint.is_some(),
        connected: false,
        last_mode: b.last_mode.map_or(-1, i32::from),
        port: -1,
        seq: -1,
        rotor_reference: b.rotor_reference,
        rotor_velocity: c.thrust.velocity,
        current_utime: b.current_utime,
        steps: c.steps,
        actuator_messages: b.actuator_messages,
        heartbeats_sent: b.heartbeats_sent,
        lockstep_timeouts: b.lockstep_timeouts,
        ..Default::default()
    };
    if let Some(l) = &b.link {
        s.connected = l.connected();
        s.port = l.local_port().map_or(-1, i32::from);
        s.seq = i32::from(l.seq());
        let ls = l.stats;
        s.rx_bytes = ls.rx_bytes;
        s.rx_messages = ls.rx_messages;
        s.tx_messages = ls.tx_messages;
        s.tx_bytes = ls.tx_bytes;
        s.tx_dropped = ls.tx_dropped;
        s.accepts = ls.accepts;
        s.disconnects = ls.disconnects;
        s.io_errors = ls.io_errors;
        let p = l.parser_stats();
        s.crc_errors = u64::from(p.crc_errors);
        s.unknown_messages = u64::from(p.unknown);
    }
    // SAFETY: 見函式說明
    unsafe { out.write(s) };
}

/// 各段累計耗時，寫進 `out[0..PEGASUS_NUM_PHASES]`，回傳段數。`names` 不為 NULL 時另寫入各段名稱
/// （指向靜態字串，不需釋放）。
///
/// # Safety
/// `out` 要能寫 `PEGASUS_NUM_PHASES` 個元素；`names` 為 NULL 或同長度的指標陣列。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_stats(
    core: *const PegasusCore,
    out: *mut PegasusPhaseStat,
    names: *mut *const c_char,
) -> usize {
    if core.is_null() || out.is_null() {
        return 0;
    }
    static NAMES: [&[u8]; PEGASUS_NUM_PHASES] =
        [b"state\0", b"dynamics\0", b"mavlink_wait\0", b"mavlink_send\0", b"sensors\0", b"sim_state\0", b"step\0"];
    // SAFETY: 見函式說明
    let entries = unsafe { (*core).core.stats.entries() };
    for (i, (name, PhaseStat { ns, calls })) in entries.iter().enumerate() {
        debug_assert_eq!(&NAMES[i][..NAMES[i].len() - 1], name.as_bytes());
        // SAFETY: 見函式說明
        unsafe {
            out.add(i).write(PegasusPhaseStat { ns: *ns, calls: *calls });
            if !names.is_null() {
                names.add(i).write(NAMES[i].as_ptr().cast());
            }
        }
    }
    PEGASUS_NUM_PHASES
}

/// 各段歸零。
///
/// # Safety
/// `core` 要有效。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_reset_stats(core: *mut PegasusCore) {
    if !core.is_null() {
        // SAFETY: 見函式說明
        unsafe { (*core).core.stats = Stats::default() };
    }
}

/// 關閉 MAVLink 連線（釋放埠），相當於原版 `backend.stop()`。
///
/// # Safety
/// `core` 要有效。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_close(core: *mut PegasusCore) {
    if !core.is_null() {
        // SAFETY: 見函式說明
        unsafe { (*core).core.backend.close() };
    }
}

/// 要求正在 lockstep 等待的 `pegasus_core_step` 在下一段（最長 50 ms）結束時回傳 `PEGASUS_ERR_ABORTED`。
/// 旗標不會自動清除，之後每次等待都會立刻中止；可從任何執行緒呼叫。
///
/// # Safety
/// `core` 要有效。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_request_abort(core: *const PegasusCore) {
    if !core.is_null() {
        // SAFETY: 見函式說明
        unsafe { (*core).abort.store(true, Ordering::Relaxed) };
    }
}

/// 對拍用：SensorMsg 與模擬真值的數值欄位依固定順序轉成 f64 寫入 `out`（最多 `n` 個），回傳總欄位數。
/// 順序：xacc、yacc、zacc、xgyro、ygyro、zgyro、abs_pressure、pressure_alt、temperature、xmag、ymag、zmag、
/// fix_type、latitude_deg、longitude_deg、altitude、eph、epv、velocity、velocity_north、velocity_east、velocity_down、
/// cog、satellites_visible、sim_attitude[4]、sim_acceleration[3]、sim_angular_vel[3]、sim_lat、sim_lon、sim_alt、
/// sim_ind_airspeed、sim_true_airspeed、sim_velocity_inertial[3]。整數欄位的絕對值都在 2⁵³ 以內，轉 f64 不失真。
///
/// # Safety
/// `out` 為 NULL 或至少 `n` 個 f64。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pegasus_core_debug_sensor(core: *const PegasusCore, out: *mut f64, n: usize) -> usize {
    if core.is_null() {
        return 0;
    }
    // SAFETY: 見函式說明
    let c = unsafe { &(*core).core };
    let s = &c.backend.sensor;
    let m = &c.backend.sim;
    let mut v: Vec<f64> = vec![
        s.xacc,
        s.yacc,
        s.zacc,
        s.xgyro,
        s.ygyro,
        s.zgyro,
        s.abs_pressure,
        s.pressure_alt,
        s.temperature,
        s.xmag,
        s.ymag,
        s.zmag,
    ];
    v.extend(
        [
            s.fix_type,
            s.latitude_deg,
            s.longitude_deg,
            s.altitude,
            s.eph,
            s.epv,
            s.velocity,
            s.velocity_north,
            s.velocity_east,
            s.velocity_down,
            s.cog,
            s.satellites_visible,
        ]
        .map(|x| x as f64),
    );
    v.extend(m.sim_attitude);
    v.extend(m.sim_acceleration.map(|x| x as f64));
    v.extend(m.sim_angular_vel);
    v.extend([m.sim_lat, m.sim_lon, m.sim_alt, m.sim_ind_airspeed, m.sim_true_airspeed].map(|x| x as f64));
    v.extend(m.sim_velocity_inertial.map(|x| x as f64));
    if !out.is_null() {
        for (i, x) in v.iter().take(n).enumerate() {
            // SAFETY: 見函式說明
            unsafe { out.add(i).write(*x) };
        }
    }
    v.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn offline_cfg(seed: u32) -> PegasusCoreConfig {
        let mut c = std::mem::MaybeUninit::<PegasusCoreConfig>::uninit();
        // SAFETY: 填入後才讀
        let mut c = unsafe {
            pegasus_core_default_config(c.as_mut_ptr());
            c.assume_init()
        };
        c.connection = std::ptr::null();
        c.has_seed = true;
        c.seed = seed;
        c
    }

    /// C ABI 與直接呼叫 `Core::step` 的輸出逐位元相同。
    #[test]
    fn capi_matches_core() {
        let cfg = offline_cfg(42);
        let mut err = [0 as c_char; 256];
        // SAFETY: 測試內的指標都有效
        unsafe {
            let h = pegasus_core_new(&cfg, err.as_mut_ptr(), err.len());
            assert!(!h.is_null());
            let mut direct = Core::new(CoreConfig { seed: Some(42), ..Default::default() }.offline()).unwrap();
            let r = [650.0, 640.0, 655.0, 645.0];
            pegasus_core_set_rotor_reference(h, r.as_ptr());
            direct.set_rotor_reference(r);
            for k in 0..200 {
                let t = k as f64 * 0.01;
                let p = [t.sin(), t.cos(), 1.0 + 0.1 * t];
                let q = [0.99, 0.01 * t.sin(), 0.02, 0.03 * t.cos()];
                let v = [0.1 * t, -0.2, 0.3 * t.cos()];
                let w = [0.01, 0.02 * t, -0.03];
                let mut o = PegasusStepOut::default();
                let rc = pegasus_core_step(h, 0.004, p.as_ptr(), q.as_ptr(), v.as_ptr(), w.as_ptr(), &mut o);
                assert_eq!(rc, PEGASUS_OK);
                let d = direct.step(0.004, p, q, v, w, &mut crate::backend::NoWaiter).unwrap();
                for i in 0..=NUM_ROTORS {
                    for j in 0..3 {
                        assert_eq!(o.forces[i][j].to_bits(), d.forces[i][j].to_bits());
                        assert_eq!(o.torques[i][j].to_bits(), d.torques[i][j].to_bits());
                    }
                }
                for i in 0..NUM_ROTORS {
                    assert_eq!(o.rotor_anim[i].to_bits(), d.rotor_anim[i].to_bits());
                }
            }
            let mut st = PegasusCoreStatus::default();
            pegasus_core_status(h, &mut st);
            assert_eq!(st.steps, 200);
            assert!(!st.has_link);
            let n = pegasus_core_debug_sensor(h, std::ptr::null_mut(), 0);
            assert_eq!(n, 42);
            let mut ph = [PegasusPhaseStat::default(); PEGASUS_NUM_PHASES];
            assert_eq!(pegasus_core_stats(h, ph.as_mut_ptr(), std::ptr::null_mut()), PEGASUS_NUM_PHASES);
            assert_eq!(ph[6].calls, 200);
            pegasus_core_free(h);
        }
    }

    #[test]
    fn capi_errors() {
        let cfg = offline_cfg(1);
        let mut err = [0 as c_char; 128];
        // SAFETY: 測試內的指標都有效
        unsafe {
            let h = pegasus_core_new(&cfg, err.as_mut_ptr(), err.len());
            let z = [0.0; 4];
            let p = [0.0; 3];
            let mut o = PegasusStepOut::default();
            assert_eq!(pegasus_core_step(h, 0.004, p.as_ptr(), z.as_ptr(), p.as_ptr(), p.as_ptr(), &mut o), PEGASUS_ERR_ZERO_QUATERNION);
            assert_eq!(pegasus_core_step(h, 0.004, std::ptr::null(), z.as_ptr(), p.as_ptr(), p.as_ptr(), &mut o), PEGASUS_ERR_NULL);
            pegasus_core_free(h);

            let bad = c"udp:1.2.3.4:5";
            let mut c2 = offline_cfg(1);
            c2.connection = bad.as_ptr();
            assert!(pegasus_core_new(&c2, err.as_mut_ptr(), err.len()).is_null());
            let msg = CStr::from_ptr(err.as_ptr()).to_str().unwrap();
            assert!(msg.contains("不支援"), "{msg}");
        }
    }

    trait Offline {
        fn offline(self) -> Self;
    }
    impl Offline for CoreConfig {
        fn offline(mut self) -> Self {
            self.backend.endpoint = None;
            self
        }
    }
}
