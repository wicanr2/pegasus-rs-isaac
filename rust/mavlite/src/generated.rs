// 由 gen/gen_msgs.py 依 defs/ 的官方訊息定義產生，不要手改。
// 來源：https://github.com/mavlink/mavlink commit 3c74ee39f7312995fab26d5ecbf9152c200788dc
#![allow(clippy::all)]

use crate::MavMessage;

/// HEARTBEAT（id 0，定義於 minimal.xml）。欄位依線上順序排列。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heartbeat {
    /// 位移 0，uint32_t
    pub custom_mode: u32,
    /// 位移 4，uint8_t
    pub type_: u8,
    /// 位移 5，uint8_t
    pub autopilot: u8,
    /// 位移 6，uint8_t
    pub base_mode: u8,
    /// 位移 7，uint8_t
    pub system_status: u8,
    /// 位移 8，uint8_t
    pub mavlink_version: u8,
}

impl Default for Heartbeat {
    fn default() -> Self {
        Self {
            custom_mode: 0,
            type_: 0,
            autopilot: 0,
            base_mode: 0,
            system_status: 0,
            mavlink_version: 0,
        }
    }
}

impl MavMessage for Heartbeat {
    const ID: u32 = 0;
    const NAME: &'static str = "HEARTBEAT";
    const CRC_EXTRA: u8 = 50;
    const MIN_LEN: usize = 9;
    const MAX_LEN: usize = 9;

    fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0..4].copy_from_slice(&self.custom_mode.to_le_bytes());
        buf[4..5].copy_from_slice(&self.type_.to_le_bytes());
        buf[5..6].copy_from_slice(&self.autopilot.to_le_bytes());
        buf[6..7].copy_from_slice(&self.base_mode.to_le_bytes());
        buf[7..8].copy_from_slice(&self.system_status.to_le_bytes());
        buf[8..9].copy_from_slice(&self.mavlink_version.to_le_bytes());
        9
    }

    fn deserialize(payload: &[u8]) -> Self {
        let mut b = [0u8; 9];
        let n = if payload.len() < 9 { payload.len() } else { 9 };
        b[..n].copy_from_slice(&payload[..n]);
        let mut m = Self::default();
        m.custom_mode = u32::from_le_bytes(b[0..4].try_into().unwrap());
        m.type_ = u8::from_le_bytes(b[4..5].try_into().unwrap());
        m.autopilot = u8::from_le_bytes(b[5..6].try_into().unwrap());
        m.base_mode = u8::from_le_bytes(b[6..7].try_into().unwrap());
        m.system_status = u8::from_le_bytes(b[7..8].try_into().unwrap());
        m.mavlink_version = u8::from_le_bytes(b[8..9].try_into().unwrap());
        m
    }

    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        { let v = &self.custom_mode; f("custom_mode", 0, *v as i64 as u64); }
        { let v = &self.type_; f("type", 0, *v as i64 as u64); }
        { let v = &self.autopilot; f("autopilot", 0, *v as i64 as u64); }
        { let v = &self.base_mode; f("base_mode", 0, *v as i64 as u64); }
        { let v = &self.system_status; f("system_status", 0, *v as i64 as u64); }
        { let v = &self.mavlink_version; f("mavlink_version", 0, *v as i64 as u64); }
    }

    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {
        match name {
            "custom_mode" if idx == 0 => { self.custom_mode = bits as u32; true }
            "type" if idx == 0 => { self.type_ = bits as u8; true }
            "autopilot" if idx == 0 => { self.autopilot = bits as u8; true }
            "base_mode" if idx == 0 => { self.base_mode = bits as u8; true }
            "system_status" if idx == 0 => { self.system_status = bits as u8; true }
            "mavlink_version" if idx == 0 => { self.mavlink_version = bits as u8; true }
            _ => false,
        }
    }
}

/// ATTITUDE（id 30，定義於 common.xml）。欄位依線上順序排列。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Attitude {
    /// 位移 0，uint32_t
    pub time_boot_ms: u32,
    /// 位移 4，float
    pub roll: f32,
    /// 位移 8，float
    pub pitch: f32,
    /// 位移 12，float
    pub yaw: f32,
    /// 位移 16，float
    pub rollspeed: f32,
    /// 位移 20，float
    pub pitchspeed: f32,
    /// 位移 24，float
    pub yawspeed: f32,
}

impl Default for Attitude {
    fn default() -> Self {
        Self {
            time_boot_ms: 0,
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            rollspeed: 0.0,
            pitchspeed: 0.0,
            yawspeed: 0.0,
        }
    }
}

impl MavMessage for Attitude {
    const ID: u32 = 30;
    const NAME: &'static str = "ATTITUDE";
    const CRC_EXTRA: u8 = 39;
    const MIN_LEN: usize = 28;
    const MAX_LEN: usize = 28;

    fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0..4].copy_from_slice(&self.time_boot_ms.to_le_bytes());
        buf[4..8].copy_from_slice(&self.roll.to_le_bytes());
        buf[8..12].copy_from_slice(&self.pitch.to_le_bytes());
        buf[12..16].copy_from_slice(&self.yaw.to_le_bytes());
        buf[16..20].copy_from_slice(&self.rollspeed.to_le_bytes());
        buf[20..24].copy_from_slice(&self.pitchspeed.to_le_bytes());
        buf[24..28].copy_from_slice(&self.yawspeed.to_le_bytes());
        28
    }

    fn deserialize(payload: &[u8]) -> Self {
        let mut b = [0u8; 28];
        let n = if payload.len() < 28 { payload.len() } else { 28 };
        b[..n].copy_from_slice(&payload[..n]);
        let mut m = Self::default();
        m.time_boot_ms = u32::from_le_bytes(b[0..4].try_into().unwrap());
        m.roll = f32::from_le_bytes(b[4..8].try_into().unwrap());
        m.pitch = f32::from_le_bytes(b[8..12].try_into().unwrap());
        m.yaw = f32::from_le_bytes(b[12..16].try_into().unwrap());
        m.rollspeed = f32::from_le_bytes(b[16..20].try_into().unwrap());
        m.pitchspeed = f32::from_le_bytes(b[20..24].try_into().unwrap());
        m.yawspeed = f32::from_le_bytes(b[24..28].try_into().unwrap());
        m
    }

    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        { let v = &self.time_boot_ms; f("time_boot_ms", 0, *v as i64 as u64); }
        { let v = &self.roll; f("roll", 0, v.to_bits() as u64); }
        { let v = &self.pitch; f("pitch", 0, v.to_bits() as u64); }
        { let v = &self.yaw; f("yaw", 0, v.to_bits() as u64); }
        { let v = &self.rollspeed; f("rollspeed", 0, v.to_bits() as u64); }
        { let v = &self.pitchspeed; f("pitchspeed", 0, v.to_bits() as u64); }
        { let v = &self.yawspeed; f("yawspeed", 0, v.to_bits() as u64); }
    }

    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {
        match name {
            "time_boot_ms" if idx == 0 => { self.time_boot_ms = bits as u32; true }
            "roll" if idx == 0 => { self.roll = f32::from_bits(bits as u32); true }
            "pitch" if idx == 0 => { self.pitch = f32::from_bits(bits as u32); true }
            "yaw" if idx == 0 => { self.yaw = f32::from_bits(bits as u32); true }
            "rollspeed" if idx == 0 => { self.rollspeed = f32::from_bits(bits as u32); true }
            "pitchspeed" if idx == 0 => { self.pitchspeed = f32::from_bits(bits as u32); true }
            "yawspeed" if idx == 0 => { self.yawspeed = f32::from_bits(bits as u32); true }
            _ => false,
        }
    }
}

/// LOCAL_POSITION_NED（id 32，定義於 common.xml）。欄位依線上順序排列。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LocalPositionNed {
    /// 位移 0，uint32_t
    pub time_boot_ms: u32,
    /// 位移 4，float
    pub x: f32,
    /// 位移 8，float
    pub y: f32,
    /// 位移 12，float
    pub z: f32,
    /// 位移 16，float
    pub vx: f32,
    /// 位移 20，float
    pub vy: f32,
    /// 位移 24，float
    pub vz: f32,
}

impl Default for LocalPositionNed {
    fn default() -> Self {
        Self {
            time_boot_ms: 0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
            vx: 0.0,
            vy: 0.0,
            vz: 0.0,
        }
    }
}

impl MavMessage for LocalPositionNed {
    const ID: u32 = 32;
    const NAME: &'static str = "LOCAL_POSITION_NED";
    const CRC_EXTRA: u8 = 185;
    const MIN_LEN: usize = 28;
    const MAX_LEN: usize = 28;

    fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0..4].copy_from_slice(&self.time_boot_ms.to_le_bytes());
        buf[4..8].copy_from_slice(&self.x.to_le_bytes());
        buf[8..12].copy_from_slice(&self.y.to_le_bytes());
        buf[12..16].copy_from_slice(&self.z.to_le_bytes());
        buf[16..20].copy_from_slice(&self.vx.to_le_bytes());
        buf[20..24].copy_from_slice(&self.vy.to_le_bytes());
        buf[24..28].copy_from_slice(&self.vz.to_le_bytes());
        28
    }

    fn deserialize(payload: &[u8]) -> Self {
        let mut b = [0u8; 28];
        let n = if payload.len() < 28 { payload.len() } else { 28 };
        b[..n].copy_from_slice(&payload[..n]);
        let mut m = Self::default();
        m.time_boot_ms = u32::from_le_bytes(b[0..4].try_into().unwrap());
        m.x = f32::from_le_bytes(b[4..8].try_into().unwrap());
        m.y = f32::from_le_bytes(b[8..12].try_into().unwrap());
        m.z = f32::from_le_bytes(b[12..16].try_into().unwrap());
        m.vx = f32::from_le_bytes(b[16..20].try_into().unwrap());
        m.vy = f32::from_le_bytes(b[20..24].try_into().unwrap());
        m.vz = f32::from_le_bytes(b[24..28].try_into().unwrap());
        m
    }

    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        { let v = &self.time_boot_ms; f("time_boot_ms", 0, *v as i64 as u64); }
        { let v = &self.x; f("x", 0, v.to_bits() as u64); }
        { let v = &self.y; f("y", 0, v.to_bits() as u64); }
        { let v = &self.z; f("z", 0, v.to_bits() as u64); }
        { let v = &self.vx; f("vx", 0, v.to_bits() as u64); }
        { let v = &self.vy; f("vy", 0, v.to_bits() as u64); }
        { let v = &self.vz; f("vz", 0, v.to_bits() as u64); }
    }

    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {
        match name {
            "time_boot_ms" if idx == 0 => { self.time_boot_ms = bits as u32; true }
            "x" if idx == 0 => { self.x = f32::from_bits(bits as u32); true }
            "y" if idx == 0 => { self.y = f32::from_bits(bits as u32); true }
            "z" if idx == 0 => { self.z = f32::from_bits(bits as u32); true }
            "vx" if idx == 0 => { self.vx = f32::from_bits(bits as u32); true }
            "vy" if idx == 0 => { self.vy = f32::from_bits(bits as u32); true }
            "vz" if idx == 0 => { self.vz = f32::from_bits(bits as u32); true }
            _ => false,
        }
    }
}

/// COMMAND_LONG（id 76，定義於 common.xml）。欄位依線上順序排列。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CommandLong {
    /// 位移 0，float
    pub param1: f32,
    /// 位移 4，float
    pub param2: f32,
    /// 位移 8，float
    pub param3: f32,
    /// 位移 12，float
    pub param4: f32,
    /// 位移 16，float
    pub param5: f32,
    /// 位移 20，float
    pub param6: f32,
    /// 位移 24，float
    pub param7: f32,
    /// 位移 28，uint16_t
    pub command: u16,
    /// 位移 30，uint8_t
    pub target_system: u8,
    /// 位移 31，uint8_t
    pub target_component: u8,
    /// 位移 32，uint8_t
    pub confirmation: u8,
}

impl Default for CommandLong {
    fn default() -> Self {
        Self {
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: 0,
            target_system: 0,
            target_component: 0,
            confirmation: 0,
        }
    }
}

impl MavMessage for CommandLong {
    const ID: u32 = 76;
    const NAME: &'static str = "COMMAND_LONG";
    const CRC_EXTRA: u8 = 152;
    const MIN_LEN: usize = 33;
    const MAX_LEN: usize = 33;

    fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0..4].copy_from_slice(&self.param1.to_le_bytes());
        buf[4..8].copy_from_slice(&self.param2.to_le_bytes());
        buf[8..12].copy_from_slice(&self.param3.to_le_bytes());
        buf[12..16].copy_from_slice(&self.param4.to_le_bytes());
        buf[16..20].copy_from_slice(&self.param5.to_le_bytes());
        buf[20..24].copy_from_slice(&self.param6.to_le_bytes());
        buf[24..28].copy_from_slice(&self.param7.to_le_bytes());
        buf[28..30].copy_from_slice(&self.command.to_le_bytes());
        buf[30..31].copy_from_slice(&self.target_system.to_le_bytes());
        buf[31..32].copy_from_slice(&self.target_component.to_le_bytes());
        buf[32..33].copy_from_slice(&self.confirmation.to_le_bytes());
        33
    }

    fn deserialize(payload: &[u8]) -> Self {
        let mut b = [0u8; 33];
        let n = if payload.len() < 33 { payload.len() } else { 33 };
        b[..n].copy_from_slice(&payload[..n]);
        let mut m = Self::default();
        m.param1 = f32::from_le_bytes(b[0..4].try_into().unwrap());
        m.param2 = f32::from_le_bytes(b[4..8].try_into().unwrap());
        m.param3 = f32::from_le_bytes(b[8..12].try_into().unwrap());
        m.param4 = f32::from_le_bytes(b[12..16].try_into().unwrap());
        m.param5 = f32::from_le_bytes(b[16..20].try_into().unwrap());
        m.param6 = f32::from_le_bytes(b[20..24].try_into().unwrap());
        m.param7 = f32::from_le_bytes(b[24..28].try_into().unwrap());
        m.command = u16::from_le_bytes(b[28..30].try_into().unwrap());
        m.target_system = u8::from_le_bytes(b[30..31].try_into().unwrap());
        m.target_component = u8::from_le_bytes(b[31..32].try_into().unwrap());
        m.confirmation = u8::from_le_bytes(b[32..33].try_into().unwrap());
        m
    }

    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        { let v = &self.param1; f("param1", 0, v.to_bits() as u64); }
        { let v = &self.param2; f("param2", 0, v.to_bits() as u64); }
        { let v = &self.param3; f("param3", 0, v.to_bits() as u64); }
        { let v = &self.param4; f("param4", 0, v.to_bits() as u64); }
        { let v = &self.param5; f("param5", 0, v.to_bits() as u64); }
        { let v = &self.param6; f("param6", 0, v.to_bits() as u64); }
        { let v = &self.param7; f("param7", 0, v.to_bits() as u64); }
        { let v = &self.command; f("command", 0, *v as i64 as u64); }
        { let v = &self.target_system; f("target_system", 0, *v as i64 as u64); }
        { let v = &self.target_component; f("target_component", 0, *v as i64 as u64); }
        { let v = &self.confirmation; f("confirmation", 0, *v as i64 as u64); }
    }

    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {
        match name {
            "param1" if idx == 0 => { self.param1 = f32::from_bits(bits as u32); true }
            "param2" if idx == 0 => { self.param2 = f32::from_bits(bits as u32); true }
            "param3" if idx == 0 => { self.param3 = f32::from_bits(bits as u32); true }
            "param4" if idx == 0 => { self.param4 = f32::from_bits(bits as u32); true }
            "param5" if idx == 0 => { self.param5 = f32::from_bits(bits as u32); true }
            "param6" if idx == 0 => { self.param6 = f32::from_bits(bits as u32); true }
            "param7" if idx == 0 => { self.param7 = f32::from_bits(bits as u32); true }
            "command" if idx == 0 => { self.command = bits as u16; true }
            "target_system" if idx == 0 => { self.target_system = bits as u8; true }
            "target_component" if idx == 0 => { self.target_component = bits as u8; true }
            "confirmation" if idx == 0 => { self.confirmation = bits as u8; true }
            _ => false,
        }
    }
}

/// HIL_ACTUATOR_CONTROLS（id 93，定義於 common.xml）。欄位依線上順序排列。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HilActuatorControls {
    /// 位移 0，uint64_t
    pub time_usec: u64,
    /// 位移 8，uint64_t
    pub flags: u64,
    /// 位移 16，float[16]
    pub controls: [f32; 16],
    /// 位移 80，uint8_t
    pub mode: u8,
}

impl Default for HilActuatorControls {
    fn default() -> Self {
        Self {
            time_usec: 0,
            flags: 0,
            controls: [0.0; 16],
            mode: 0,
        }
    }
}

impl MavMessage for HilActuatorControls {
    const ID: u32 = 93;
    const NAME: &'static str = "HIL_ACTUATOR_CONTROLS";
    const CRC_EXTRA: u8 = 47;
    const MIN_LEN: usize = 81;
    const MAX_LEN: usize = 81;

    fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0..8].copy_from_slice(&self.time_usec.to_le_bytes());
        buf[8..16].copy_from_slice(&self.flags.to_le_bytes());
        for (i, v) in self.controls.iter().enumerate() {
            let o = 16 + i * 4;
            buf[o..o + 4].copy_from_slice(&v.to_le_bytes());
        }
        buf[80..81].copy_from_slice(&self.mode.to_le_bytes());
        81
    }

    fn deserialize(payload: &[u8]) -> Self {
        let mut b = [0u8; 81];
        let n = if payload.len() < 81 { payload.len() } else { 81 };
        b[..n].copy_from_slice(&payload[..n]);
        let mut m = Self::default();
        m.time_usec = u64::from_le_bytes(b[0..8].try_into().unwrap());
        m.flags = u64::from_le_bytes(b[8..16].try_into().unwrap());
        for i in 0..16 {
            let o = 16 + i * 4;
            m.controls[i] = f32::from_le_bytes(b[o..o + 4].try_into().unwrap());
        }
        m.mode = u8::from_le_bytes(b[80..81].try_into().unwrap());
        m
    }

    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        { let v = &self.time_usec; f("time_usec", 0, *v as i64 as u64); }
        { let v = &self.flags; f("flags", 0, *v as i64 as u64); }
        for (i, v) in self.controls.iter().enumerate() { f("controls", i, v.to_bits() as u64); }
        { let v = &self.mode; f("mode", 0, *v as i64 as u64); }
    }

    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {
        match name {
            "time_usec" if idx == 0 => { self.time_usec = bits as u64; true }
            "flags" if idx == 0 => { self.flags = bits as u64; true }
            "controls" if idx < 16 => { self.controls[idx] = f32::from_bits(bits as u32); true }
            "mode" if idx == 0 => { self.mode = bits as u8; true }
            _ => false,
        }
    }
}

/// HIL_SENSOR（id 107，定義於 common.xml）。欄位依線上順序排列。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HilSensor {
    /// 位移 0，uint64_t
    pub time_usec: u64,
    /// 位移 8，float
    pub xacc: f32,
    /// 位移 12，float
    pub yacc: f32,
    /// 位移 16，float
    pub zacc: f32,
    /// 位移 20，float
    pub xgyro: f32,
    /// 位移 24，float
    pub ygyro: f32,
    /// 位移 28，float
    pub zgyro: f32,
    /// 位移 32，float
    pub xmag: f32,
    /// 位移 36，float
    pub ymag: f32,
    /// 位移 40，float
    pub zmag: f32,
    /// 位移 44，float
    pub abs_pressure: f32,
    /// 位移 48，float
    pub diff_pressure: f32,
    /// 位移 52，float
    pub pressure_alt: f32,
    /// 位移 56，float
    pub temperature: f32,
    /// 位移 60，uint32_t
    pub fields_updated: u32,
    /// 位移 64，uint8_t（擴充）
    pub id: u8,
}

impl Default for HilSensor {
    fn default() -> Self {
        Self {
            time_usec: 0,
            xacc: 0.0,
            yacc: 0.0,
            zacc: 0.0,
            xgyro: 0.0,
            ygyro: 0.0,
            zgyro: 0.0,
            xmag: 0.0,
            ymag: 0.0,
            zmag: 0.0,
            abs_pressure: 0.0,
            diff_pressure: 0.0,
            pressure_alt: 0.0,
            temperature: 0.0,
            fields_updated: 0,
            id: 0,
        }
    }
}

impl MavMessage for HilSensor {
    const ID: u32 = 107;
    const NAME: &'static str = "HIL_SENSOR";
    const CRC_EXTRA: u8 = 108;
    const MIN_LEN: usize = 64;
    const MAX_LEN: usize = 65;

    fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0..8].copy_from_slice(&self.time_usec.to_le_bytes());
        buf[8..12].copy_from_slice(&self.xacc.to_le_bytes());
        buf[12..16].copy_from_slice(&self.yacc.to_le_bytes());
        buf[16..20].copy_from_slice(&self.zacc.to_le_bytes());
        buf[20..24].copy_from_slice(&self.xgyro.to_le_bytes());
        buf[24..28].copy_from_slice(&self.ygyro.to_le_bytes());
        buf[28..32].copy_from_slice(&self.zgyro.to_le_bytes());
        buf[32..36].copy_from_slice(&self.xmag.to_le_bytes());
        buf[36..40].copy_from_slice(&self.ymag.to_le_bytes());
        buf[40..44].copy_from_slice(&self.zmag.to_le_bytes());
        buf[44..48].copy_from_slice(&self.abs_pressure.to_le_bytes());
        buf[48..52].copy_from_slice(&self.diff_pressure.to_le_bytes());
        buf[52..56].copy_from_slice(&self.pressure_alt.to_le_bytes());
        buf[56..60].copy_from_slice(&self.temperature.to_le_bytes());
        buf[60..64].copy_from_slice(&self.fields_updated.to_le_bytes());
        buf[64..65].copy_from_slice(&self.id.to_le_bytes());
        65
    }

    fn deserialize(payload: &[u8]) -> Self {
        let mut b = [0u8; 65];
        let n = if payload.len() < 65 { payload.len() } else { 65 };
        b[..n].copy_from_slice(&payload[..n]);
        let mut m = Self::default();
        m.time_usec = u64::from_le_bytes(b[0..8].try_into().unwrap());
        m.xacc = f32::from_le_bytes(b[8..12].try_into().unwrap());
        m.yacc = f32::from_le_bytes(b[12..16].try_into().unwrap());
        m.zacc = f32::from_le_bytes(b[16..20].try_into().unwrap());
        m.xgyro = f32::from_le_bytes(b[20..24].try_into().unwrap());
        m.ygyro = f32::from_le_bytes(b[24..28].try_into().unwrap());
        m.zgyro = f32::from_le_bytes(b[28..32].try_into().unwrap());
        m.xmag = f32::from_le_bytes(b[32..36].try_into().unwrap());
        m.ymag = f32::from_le_bytes(b[36..40].try_into().unwrap());
        m.zmag = f32::from_le_bytes(b[40..44].try_into().unwrap());
        m.abs_pressure = f32::from_le_bytes(b[44..48].try_into().unwrap());
        m.diff_pressure = f32::from_le_bytes(b[48..52].try_into().unwrap());
        m.pressure_alt = f32::from_le_bytes(b[52..56].try_into().unwrap());
        m.temperature = f32::from_le_bytes(b[56..60].try_into().unwrap());
        m.fields_updated = u32::from_le_bytes(b[60..64].try_into().unwrap());
        m.id = u8::from_le_bytes(b[64..65].try_into().unwrap());
        m
    }

    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        { let v = &self.time_usec; f("time_usec", 0, *v as i64 as u64); }
        { let v = &self.xacc; f("xacc", 0, v.to_bits() as u64); }
        { let v = &self.yacc; f("yacc", 0, v.to_bits() as u64); }
        { let v = &self.zacc; f("zacc", 0, v.to_bits() as u64); }
        { let v = &self.xgyro; f("xgyro", 0, v.to_bits() as u64); }
        { let v = &self.ygyro; f("ygyro", 0, v.to_bits() as u64); }
        { let v = &self.zgyro; f("zgyro", 0, v.to_bits() as u64); }
        { let v = &self.xmag; f("xmag", 0, v.to_bits() as u64); }
        { let v = &self.ymag; f("ymag", 0, v.to_bits() as u64); }
        { let v = &self.zmag; f("zmag", 0, v.to_bits() as u64); }
        { let v = &self.abs_pressure; f("abs_pressure", 0, v.to_bits() as u64); }
        { let v = &self.diff_pressure; f("diff_pressure", 0, v.to_bits() as u64); }
        { let v = &self.pressure_alt; f("pressure_alt", 0, v.to_bits() as u64); }
        { let v = &self.temperature; f("temperature", 0, v.to_bits() as u64); }
        { let v = &self.fields_updated; f("fields_updated", 0, *v as i64 as u64); }
        { let v = &self.id; f("id", 0, *v as i64 as u64); }
    }

    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {
        match name {
            "time_usec" if idx == 0 => { self.time_usec = bits as u64; true }
            "xacc" if idx == 0 => { self.xacc = f32::from_bits(bits as u32); true }
            "yacc" if idx == 0 => { self.yacc = f32::from_bits(bits as u32); true }
            "zacc" if idx == 0 => { self.zacc = f32::from_bits(bits as u32); true }
            "xgyro" if idx == 0 => { self.xgyro = f32::from_bits(bits as u32); true }
            "ygyro" if idx == 0 => { self.ygyro = f32::from_bits(bits as u32); true }
            "zgyro" if idx == 0 => { self.zgyro = f32::from_bits(bits as u32); true }
            "xmag" if idx == 0 => { self.xmag = f32::from_bits(bits as u32); true }
            "ymag" if idx == 0 => { self.ymag = f32::from_bits(bits as u32); true }
            "zmag" if idx == 0 => { self.zmag = f32::from_bits(bits as u32); true }
            "abs_pressure" if idx == 0 => { self.abs_pressure = f32::from_bits(bits as u32); true }
            "diff_pressure" if idx == 0 => { self.diff_pressure = f32::from_bits(bits as u32); true }
            "pressure_alt" if idx == 0 => { self.pressure_alt = f32::from_bits(bits as u32); true }
            "temperature" if idx == 0 => { self.temperature = f32::from_bits(bits as u32); true }
            "fields_updated" if idx == 0 => { self.fields_updated = bits as u32; true }
            "id" if idx == 0 => { self.id = bits as u8; true }
            _ => false,
        }
    }
}

/// HIL_GPS（id 113，定義於 common.xml）。欄位依線上順序排列。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HilGps {
    /// 位移 0，uint64_t
    pub time_usec: u64,
    /// 位移 8，int32_t
    pub lat: i32,
    /// 位移 12，int32_t
    pub lon: i32,
    /// 位移 16，int32_t
    pub alt: i32,
    /// 位移 20，uint16_t
    pub eph: u16,
    /// 位移 22，uint16_t
    pub epv: u16,
    /// 位移 24，uint16_t
    pub vel: u16,
    /// 位移 26，int16_t
    pub vn: i16,
    /// 位移 28，int16_t
    pub ve: i16,
    /// 位移 30，int16_t
    pub vd: i16,
    /// 位移 32，uint16_t
    pub cog: u16,
    /// 位移 34，uint8_t
    pub fix_type: u8,
    /// 位移 35，uint8_t
    pub satellites_visible: u8,
    /// 位移 36，uint8_t（擴充）
    pub id: u8,
    /// 位移 37，uint16_t（擴充）
    pub yaw: u16,
}

impl Default for HilGps {
    fn default() -> Self {
        Self {
            time_usec: 0,
            lat: 0,
            lon: 0,
            alt: 0,
            eph: 0,
            epv: 0,
            vel: 0,
            vn: 0,
            ve: 0,
            vd: 0,
            cog: 0,
            fix_type: 0,
            satellites_visible: 0,
            id: 0,
            yaw: 0,
        }
    }
}

impl MavMessage for HilGps {
    const ID: u32 = 113;
    const NAME: &'static str = "HIL_GPS";
    const CRC_EXTRA: u8 = 124;
    const MIN_LEN: usize = 36;
    const MAX_LEN: usize = 39;

    fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0..8].copy_from_slice(&self.time_usec.to_le_bytes());
        buf[8..12].copy_from_slice(&self.lat.to_le_bytes());
        buf[12..16].copy_from_slice(&self.lon.to_le_bytes());
        buf[16..20].copy_from_slice(&self.alt.to_le_bytes());
        buf[20..22].copy_from_slice(&self.eph.to_le_bytes());
        buf[22..24].copy_from_slice(&self.epv.to_le_bytes());
        buf[24..26].copy_from_slice(&self.vel.to_le_bytes());
        buf[26..28].copy_from_slice(&self.vn.to_le_bytes());
        buf[28..30].copy_from_slice(&self.ve.to_le_bytes());
        buf[30..32].copy_from_slice(&self.vd.to_le_bytes());
        buf[32..34].copy_from_slice(&self.cog.to_le_bytes());
        buf[34..35].copy_from_slice(&self.fix_type.to_le_bytes());
        buf[35..36].copy_from_slice(&self.satellites_visible.to_le_bytes());
        buf[36..37].copy_from_slice(&self.id.to_le_bytes());
        buf[37..39].copy_from_slice(&self.yaw.to_le_bytes());
        39
    }

    fn deserialize(payload: &[u8]) -> Self {
        let mut b = [0u8; 39];
        let n = if payload.len() < 39 { payload.len() } else { 39 };
        b[..n].copy_from_slice(&payload[..n]);
        let mut m = Self::default();
        m.time_usec = u64::from_le_bytes(b[0..8].try_into().unwrap());
        m.lat = i32::from_le_bytes(b[8..12].try_into().unwrap());
        m.lon = i32::from_le_bytes(b[12..16].try_into().unwrap());
        m.alt = i32::from_le_bytes(b[16..20].try_into().unwrap());
        m.eph = u16::from_le_bytes(b[20..22].try_into().unwrap());
        m.epv = u16::from_le_bytes(b[22..24].try_into().unwrap());
        m.vel = u16::from_le_bytes(b[24..26].try_into().unwrap());
        m.vn = i16::from_le_bytes(b[26..28].try_into().unwrap());
        m.ve = i16::from_le_bytes(b[28..30].try_into().unwrap());
        m.vd = i16::from_le_bytes(b[30..32].try_into().unwrap());
        m.cog = u16::from_le_bytes(b[32..34].try_into().unwrap());
        m.fix_type = u8::from_le_bytes(b[34..35].try_into().unwrap());
        m.satellites_visible = u8::from_le_bytes(b[35..36].try_into().unwrap());
        m.id = u8::from_le_bytes(b[36..37].try_into().unwrap());
        m.yaw = u16::from_le_bytes(b[37..39].try_into().unwrap());
        m
    }

    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        { let v = &self.time_usec; f("time_usec", 0, *v as i64 as u64); }
        { let v = &self.lat; f("lat", 0, *v as i64 as u64); }
        { let v = &self.lon; f("lon", 0, *v as i64 as u64); }
        { let v = &self.alt; f("alt", 0, *v as i64 as u64); }
        { let v = &self.eph; f("eph", 0, *v as i64 as u64); }
        { let v = &self.epv; f("epv", 0, *v as i64 as u64); }
        { let v = &self.vel; f("vel", 0, *v as i64 as u64); }
        { let v = &self.vn; f("vn", 0, *v as i64 as u64); }
        { let v = &self.ve; f("ve", 0, *v as i64 as u64); }
        { let v = &self.vd; f("vd", 0, *v as i64 as u64); }
        { let v = &self.cog; f("cog", 0, *v as i64 as u64); }
        { let v = &self.fix_type; f("fix_type", 0, *v as i64 as u64); }
        { let v = &self.satellites_visible; f("satellites_visible", 0, *v as i64 as u64); }
        { let v = &self.id; f("id", 0, *v as i64 as u64); }
        { let v = &self.yaw; f("yaw", 0, *v as i64 as u64); }
    }

    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {
        match name {
            "time_usec" if idx == 0 => { self.time_usec = bits as u64; true }
            "lat" if idx == 0 => { self.lat = bits as i32; true }
            "lon" if idx == 0 => { self.lon = bits as i32; true }
            "alt" if idx == 0 => { self.alt = bits as i32; true }
            "eph" if idx == 0 => { self.eph = bits as u16; true }
            "epv" if idx == 0 => { self.epv = bits as u16; true }
            "vel" if idx == 0 => { self.vel = bits as u16; true }
            "vn" if idx == 0 => { self.vn = bits as i16; true }
            "ve" if idx == 0 => { self.ve = bits as i16; true }
            "vd" if idx == 0 => { self.vd = bits as i16; true }
            "cog" if idx == 0 => { self.cog = bits as u16; true }
            "fix_type" if idx == 0 => { self.fix_type = bits as u8; true }
            "satellites_visible" if idx == 0 => { self.satellites_visible = bits as u8; true }
            "id" if idx == 0 => { self.id = bits as u8; true }
            "yaw" if idx == 0 => { self.yaw = bits as u16; true }
            _ => false,
        }
    }
}

/// STATUSTEXT（id 253，定義於 common.xml）。欄位依線上順序排列。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Statustext {
    /// 位移 0，uint8_t
    pub severity: u8,
    /// 位移 1，char[50]
    pub text: [u8; 50],
    /// 位移 51，uint16_t（擴充）
    pub id: u16,
    /// 位移 53，uint8_t（擴充）
    pub chunk_seq: u8,
}

impl Default for Statustext {
    fn default() -> Self {
        Self {
            severity: 0,
            text: [0; 50],
            id: 0,
            chunk_seq: 0,
        }
    }
}

impl MavMessage for Statustext {
    const ID: u32 = 253;
    const NAME: &'static str = "STATUSTEXT";
    const CRC_EXTRA: u8 = 83;
    const MIN_LEN: usize = 51;
    const MAX_LEN: usize = 54;

    fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0..1].copy_from_slice(&self.severity.to_le_bytes());
        for (i, v) in self.text.iter().enumerate() {
            let o = 1 + i * 1;
            buf[o..o + 1].copy_from_slice(&v.to_le_bytes());
        }
        buf[51..53].copy_from_slice(&self.id.to_le_bytes());
        buf[53..54].copy_from_slice(&self.chunk_seq.to_le_bytes());
        54
    }

    fn deserialize(payload: &[u8]) -> Self {
        let mut b = [0u8; 54];
        let n = if payload.len() < 54 { payload.len() } else { 54 };
        b[..n].copy_from_slice(&payload[..n]);
        let mut m = Self::default();
        m.severity = u8::from_le_bytes(b[0..1].try_into().unwrap());
        for i in 0..50 {
            let o = 1 + i * 1;
            m.text[i] = u8::from_le_bytes(b[o..o + 1].try_into().unwrap());
        }
        m.id = u16::from_le_bytes(b[51..53].try_into().unwrap());
        m.chunk_seq = u8::from_le_bytes(b[53..54].try_into().unwrap());
        m
    }

    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        { let v = &self.severity; f("severity", 0, *v as i64 as u64); }
        for (i, v) in self.text.iter().enumerate() { f("text", i, *v as i64 as u64); }
        { let v = &self.id; f("id", 0, *v as i64 as u64); }
        { let v = &self.chunk_seq; f("chunk_seq", 0, *v as i64 as u64); }
    }

    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {
        match name {
            "severity" if idx == 0 => { self.severity = bits as u8; true }
            "text" if idx < 50 => { self.text[idx] = bits as u8; true }
            "id" if idx == 0 => { self.id = bits as u16; true }
            "chunk_seq" if idx == 0 => { self.chunk_seq = bits as u8; true }
            _ => false,
        }
    }
}

/// 本 crate 支援的訊息。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Message {
    Heartbeat(Heartbeat),
    Attitude(Attitude),
    LocalPositionNed(LocalPositionNed),
    CommandLong(CommandLong),
    HilActuatorControls(HilActuatorControls),
    HilSensor(HilSensor),
    HilGps(HilGps),
    Statustext(Statustext),
}

impl Message {
    /// 依訊息 id 解碼酬載；不認得的 id 回傳 None。
    pub fn decode(msgid: u32, payload: &[u8]) -> Option<Self> {
        Some(match msgid {
            0 => Message::Heartbeat(Heartbeat::deserialize(payload)),
            30 => Message::Attitude(Attitude::deserialize(payload)),
            32 => Message::LocalPositionNed(LocalPositionNed::deserialize(payload)),
            76 => Message::CommandLong(CommandLong::deserialize(payload)),
            93 => Message::HilActuatorControls(HilActuatorControls::deserialize(payload)),
            107 => Message::HilSensor(HilSensor::deserialize(payload)),
            113 => Message::HilGps(HilGps::deserialize(payload)),
            253 => Message::Statustext(Statustext::deserialize(payload)),
            _ => return None,
        })
    }

    pub fn id(&self) -> u32 {
        match self {
            Message::Heartbeat(_) => 0,
            Message::Attitude(_) => 30,
            Message::LocalPositionNed(_) => 32,
            Message::CommandLong(_) => 76,
            Message::HilActuatorControls(_) => 93,
            Message::HilSensor(_) => 107,
            Message::HilGps(_) => 113,
            Message::Statustext(_) => 253,
        }
    }

    /// 以欄位名走訪，見 MavMessage::visit。
    pub fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {
        match self {
            Message::Heartbeat(x) => x.visit(f),
            Message::Attitude(x) => x.visit(f),
            Message::LocalPositionNed(x) => x.visit(f),
            Message::CommandLong(x) => x.visit(f),
            Message::HilActuatorControls(x) => x.visit(f),
            Message::HilSensor(x) => x.visit(f),
            Message::HilGps(x) => x.visit(f),
            Message::Statustext(x) => x.visit(f),
        }
    }
}

/// 訊息 id 對應的 (CRC_EXTRA, 基本長度, 完整長度)；不認得的 id 回傳 None。
pub fn msg_info(msgid: u32) -> Option<(u8, usize, usize)> {
    match msgid {
        0 => Some((50, 9, 9)),
        30 => Some((39, 28, 28)),
        32 => Some((185, 28, 28)),
        76 => Some((152, 33, 33)),
        93 => Some((47, 81, 81)),
        107 => Some((108, 64, 65)),
        113 => Some((124, 36, 39)),
        253 => Some((83, 51, 54)),
        _ => None,
    }
}

/// 所有支援訊息的 (id, 名稱, CRC_EXTRA)。
pub const ALL: &[(u32, &str, u8)] = &[
    (0, "HEARTBEAT", 50),
    (30, "ATTITUDE", 39),
    (32, "LOCAL_POSITION_NED", 185),
    (76, "COMMAND_LONG", 152),
    (93, "HIL_ACTUATOR_CONTROLS", 47),
    (107, "HIL_SENSOR", 108),
    (113, "HIL_GPS", 124),
    (253, "STATUSTEXT", 83),
];
