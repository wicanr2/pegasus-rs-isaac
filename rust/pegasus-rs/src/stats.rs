//! 各段累計耗時，對應 Python 版剖析的分段。

use std::time::Instant;

#[derive(Clone, Copy, Debug, Default)]
pub struct PhaseStat {
    /// 累計耗時（ns）；profile 關閉時不累計。
    pub ns: u64,
    /// 呼叫次數；profile 關閉時照樣計數。
    pub calls: u64,
}

impl PhaseStat {
    /// 從 t0 量到現在並回傳現在時刻，供下一段接續使用。
    #[inline]
    pub fn lap(&mut self, t0: Option<Instant>) -> Option<Instant> {
        self.calls += 1;
        let t0 = t0?;
        let now = Instant::now();
        self.ns += now.duration_since(t0).as_nanos() as u64;
        Some(now)
    }
}

/// 段名與 Python 版 `_physics_step` 的對應：
/// - state：vehicle.update_state（不含 Isaac 讀取）
/// - dynamics：multirotor.update 的推力、阻力、施力組裝與旋翼動畫（不含 Isaac 施力）
/// - mavlink_wait：backend.update 的收訊，含等第一個 HEARTBEAT 與 lockstep 阻塞等待
/// - mavlink_send：backend.update 的 HEARTBEAT、HIL_SENSOR、HIL_GPS 送出
/// - sensors：vehicle.update_sensors（感測器與 backend.update_sensor）
/// - sim_state：vehicle.update_sim_state（backend.update_state）
/// - step：整個 step（含 PyO3 參數轉換與輸出陣列建立）
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub state: PhaseStat,
    pub dynamics: PhaseStat,
    pub mavlink_wait: PhaseStat,
    pub mavlink_send: PhaseStat,
    pub sensors: PhaseStat,
    pub sim_state: PhaseStat,
    pub step: PhaseStat,
}

impl Stats {
    pub fn entries(&self) -> [(&'static str, PhaseStat); 7] {
        [
            ("state", self.state),
            ("dynamics", self.dynamics),
            ("mavlink_wait", self.mavlink_wait),
            ("mavlink_send", self.mavlink_send),
            ("sensors", self.sensors),
            ("sim_state", self.sim_state),
            ("step", self.step),
        ]
    }
}

#[inline]
pub fn now_if(profile: bool) -> Option<Instant> {
    profile.then(Instant::now)
}
