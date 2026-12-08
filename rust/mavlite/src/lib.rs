//! mavlite：no_std 的 MAVLink 封包解析與編碼，只含 HIL 飛控用到的 8 則訊息。
//!
//! - 解析：逐位元組狀態機，收 v1（0xFE）與 v2（0xFD）框；v2 尾端被截斷的零位元組在解碼時補回。
//!   帶簽章的 v2 框（incompat_flags bit0）略過 13 位元組簽章，不驗證。
//! - 編碼：只送 v2，照規格截掉酬載尾端的零位元組（至少留 1 位元組），與 pymavlink 輸出逐位元組相同。
//! - 訊息結構、線上順序與 CRC_EXTRA 由 gen/gen_msgs.py 依官方 common.xml 產生（src/generated.rs）。
#![cfg_attr(not(test), no_std)]

mod generated;
pub use generated::*;

/// v1 起始位元組。
pub const STX_V1: u8 = 0xFE;
/// v2 起始位元組。
pub const STX_V2: u8 = 0xFD;
/// v2 incompat_flags：帶簽章。
pub const IFLAG_SIGNED: u8 = 0x01;
/// 簽章長度（link id 1 + 時間戳 6 + 簽章 6）。
pub const SIGNATURE_LEN: usize = 13;
/// 最大酬載長度。
pub const MAX_PAYLOAD: usize = 255;
/// v2 框最大長度：10 標頭 + 255 酬載 + 2 CRC + 13 簽章。
pub const MAX_FRAME: usize = 10 + MAX_PAYLOAD + 2 + SIGNATURE_LEN;

/// HIL_SENSOR.fields_updated 的位元（common.xml 的 HIL_SENSOR_UPDATED_FLAGS）。
pub mod hil_sensor_flags {
    pub const XACC: u32 = 1;
    pub const YACC: u32 = 2;
    pub const ZACC: u32 = 4;
    pub const XGYRO: u32 = 8;
    pub const YGYRO: u32 = 16;
    pub const ZGYRO: u32 = 32;
    pub const XMAG: u32 = 64;
    pub const YMAG: u32 = 128;
    pub const ZMAG: u32 = 256;
    pub const ABS_PRESSURE: u32 = 512;
    pub const DIFF_PRESSURE: u32 = 1024;
    pub const PRESSURE_ALT: u32 = 2048;
    pub const TEMPERATURE: u32 = 4096;
    pub const RESET: u32 = 1 << 31;
    pub const ACCEL: u32 = XACC | YACC | ZACC;
    pub const GYRO: u32 = XGYRO | YGYRO | ZGYRO;
    pub const MAG: u32 = XMAG | YMAG | ZMAG;
}

/// 一則訊息的編解碼介面，實作由 gen/gen_msgs.py 產生。
pub trait MavMessage: Sized {
    const ID: u32;
    const NAME: &'static str;
    const CRC_EXTRA: u8;
    /// 基本欄位長度（v1 酬載長度）。
    const MIN_LEN: usize;
    /// 含擴充欄位的完整長度。
    const MAX_LEN: usize;
    /// 依線上順序寫入 buf[..MAX_LEN]，回傳 MAX_LEN。
    fn serialize(&self, buf: &mut [u8]) -> usize;
    /// 解碼酬載；長度不足的部分視為 0（v2 截斷或 v1 無擴充欄位）。
    fn deserialize(payload: &[u8]) -> Self;
    /// 以欄位名走訪 (名稱, 陣列索引, 位元型樣)。
    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64));
    /// 以欄位名設值；名稱或索引不存在時回傳 false。
    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool;
}

/// X.25 CRC（CRC-16/MCRF4XX）累加一個位元組。
#[inline]
pub fn crc_accumulate(b: u8, crc: u16) -> u16 {
    let mut tmp = b ^ (crc as u8);
    tmp ^= tmp << 4;
    let t = tmp as u16;
    (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)
}

/// 對整段資料計算 X.25 CRC，初值 0xFFFF。
pub fn crc_calculate(data: &[u8]) -> u16 {
    data.iter().fold(0xFFFF, |c, &b| crc_accumulate(b, c))
}

/// 收到的一個完整框（已通過 CRC 檢查）。
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    /// 1 或 2。
    pub version: u8,
    pub incompat_flags: u8,
    pub compat_flags: u8,
    pub seq: u8,
    pub sysid: u8,
    pub compid: u8,
    pub msgid: u32,
    /// 線上實際長度（v2 可能已截斷）。
    pub len: u8,
    pub payload: [u8; MAX_PAYLOAD],
    pub signed: bool,
}

impl Frame {
    /// 線上收到的酬載（未補零）。
    pub fn payload(&self) -> &[u8] {
        &self.payload[..self.len as usize]
    }

    /// 解碼成訊息；酬載不足的尾端以 0 補回。
    pub fn message(&self) -> Option<Message> {
        Message::decode(self.msgid, self.payload())
    }
}

/// 解析統計，給上層判斷鏈路品質。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ParserStats {
    pub frames: u32,
    pub crc_errors: u32,
    /// 不認得的訊息 id：沒有 CRC_EXTRA 無法驗證，整框丟棄。
    pub unknown: u32,
    /// 長度不合（v1 長度不等於基本長度）或 incompat_flags 含不支援的位元。
    pub rejected: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Idle,
    Len,
    Incompat,
    Compat,
    Seq,
    Sys,
    Comp,
    MsgId0,
    MsgId1,
    MsgId2,
    Payload,
    Crc0,
    Crc1,
    Signature,
}

/// 逐位元組 MAVLink 解析器，不配置記憶體。
pub struct Parser {
    state: State,
    f: Frame,
    idx: usize,
    crc: u16,
    crc_rx: u16,
    sig_left: usize,
    pub stats: ParserStats,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    pub const fn new() -> Self {
        Self {
            state: State::Idle,
            f: Frame {
                version: 0,
                incompat_flags: 0,
                compat_flags: 0,
                seq: 0,
                sysid: 0,
                compid: 0,
                msgid: 0,
                len: 0,
                payload: [0; MAX_PAYLOAD],
                signed: false,
            },
            idx: 0,
            crc: 0xFFFF,
            crc_rx: 0,
            sig_left: 0,
            stats: ParserStats { frames: 0, crc_errors: 0, unknown: 0, rejected: 0 },
        }
    }

    /// 餵入一個位元組；湊滿一個通過 CRC 的框時回傳。
    pub fn push(&mut self, b: u8) -> Option<Frame> {
        use State::*;
        match self.state {
            Idle => {
                if b == STX_V1 || b == STX_V2 {
                    self.f.version = if b == STX_V2 { 2 } else { 1 };
                    self.f.incompat_flags = 0;
                    self.f.compat_flags = 0;
                    self.f.msgid = 0;
                    self.f.signed = false;
                    self.crc = 0xFFFF;
                    self.state = Len;
                }
            }
            Len => {
                self.f.len = b;
                self.idx = 0;
                self.crc = crc_accumulate(b, self.crc);
                self.state = if self.f.version == 2 { Incompat } else { Seq };
            }
            Incompat => {
                if b & !IFLAG_SIGNED != 0 {
                    // 不支援的 incompat 位元：多半是雜訊造成的假起始位元組，回到閒置並把這個位元組當新起點
                    self.stats.rejected += 1;
                    self.state = Idle;
                    return self.push(b);
                }
                self.f.incompat_flags = b;
                self.crc = crc_accumulate(b, self.crc);
                self.state = Compat;
            }
            Compat => {
                self.f.compat_flags = b;
                self.crc = crc_accumulate(b, self.crc);
                self.state = Seq;
            }
            Seq => {
                self.f.seq = b;
                self.crc = crc_accumulate(b, self.crc);
                self.state = Sys;
            }
            Sys => {
                self.f.sysid = b;
                self.crc = crc_accumulate(b, self.crc);
                self.state = Comp;
            }
            Comp => {
                self.f.compid = b;
                self.crc = crc_accumulate(b, self.crc);
                self.state = MsgId0;
            }
            MsgId0 => {
                self.f.msgid = b as u32;
                self.crc = crc_accumulate(b, self.crc);
                self.state = if self.f.version == 2 {
                    MsgId1
                } else if self.f.len == 0 {
                    Crc0
                } else {
                    Payload
                };
            }
            MsgId1 => {
                self.f.msgid |= (b as u32) << 8;
                self.crc = crc_accumulate(b, self.crc);
                self.state = MsgId2;
            }
            MsgId2 => {
                self.f.msgid |= (b as u32) << 16;
                self.crc = crc_accumulate(b, self.crc);
                self.state = if self.f.len == 0 { Crc0 } else { Payload };
            }
            Payload => {
                self.f.payload[self.idx] = b;
                self.idx += 1;
                self.crc = crc_accumulate(b, self.crc);
                if self.idx >= self.f.len as usize {
                    self.state = Crc0;
                }
            }
            Crc0 => {
                self.crc_rx = b as u16;
                self.state = Crc1;
            }
            Crc1 => {
                self.crc_rx |= (b as u16) << 8;
                if self.f.version == 2 && self.f.incompat_flags & IFLAG_SIGNED != 0 {
                    self.f.signed = true;
                    self.sig_left = SIGNATURE_LEN;
                    self.state = Signature;
                    return None;
                }
                self.state = Idle;
                return self.finish();
            }
            Signature => {
                self.sig_left -= 1;
                if self.sig_left == 0 {
                    self.state = Idle;
                    return self.finish();
                }
            }
        }
        None
    }

    fn finish(&mut self) -> Option<Frame> {
        let Some((extra, min_len, _max)) = msg_info(self.f.msgid) else {
            self.stats.unknown += 1;
            return None;
        };
        let crc = crc_accumulate(extra, self.crc);
        if crc != self.crc_rx {
            self.stats.crc_errors += 1;
            return None;
        }
        if self.f.version == 1 && self.f.len as usize != min_len {
            self.stats.rejected += 1;
            return None;
        }
        // 截斷的尾端在 payload() 之外；先清零，讓直接讀 payload 陣列的人也看到補回的 0
        let n = self.f.len as usize;
        self.f.payload[n..].fill(0);
        self.stats.frames += 1;
        Some(self.f)
    }
}

/// 把訊息編成 v2 框寫入 out，回傳框長度。酬載尾端的零位元組依規格截斷（至少留 1 位元組）。
pub fn encode_v2<M: MavMessage>(msg: &M, seq: u8, sysid: u8, compid: u8, out: &mut [u8; MAX_FRAME]) -> usize {
    let n = msg.serialize(&mut out[10..10 + M::MAX_LEN]);
    let mut len = n;
    while len > 1 && out[10 + len - 1] == 0 {
        len -= 1;
    }
    out[0] = STX_V2;
    out[1] = len as u8;
    out[2] = 0;
    out[3] = 0;
    out[4] = seq;
    out[5] = sysid;
    out[6] = compid;
    out[7] = (M::ID & 0xFF) as u8;
    out[8] = ((M::ID >> 8) & 0xFF) as u8;
    out[9] = ((M::ID >> 16) & 0xFF) as u8;
    let mut crc = crc_calculate(&out[1..10 + len]);
    crc = crc_accumulate(M::CRC_EXTRA, crc);
    out[10 + len] = (crc & 0xFF) as u8;
    out[11 + len] = (crc >> 8) as u8;
    12 + len
}

/// 編碼 Message 列舉中的任一訊息。
pub fn encode_message_v2(msg: &Message, seq: u8, sysid: u8, compid: u8, out: &mut [u8; MAX_FRAME]) -> usize {
    match msg {
        Message::Heartbeat(m) => encode_v2(m, seq, sysid, compid, out),
        Message::Attitude(m) => encode_v2(m, seq, sysid, compid, out),
        Message::LocalPositionNed(m) => encode_v2(m, seq, sysid, compid, out),
        Message::CommandLong(m) => encode_v2(m, seq, sysid, compid, out),
        Message::HilActuatorControls(m) => encode_v2(m, seq, sysid, compid, out),
        Message::HilSensor(m) => encode_v2(m, seq, sysid, compid, out),
        Message::HilGps(m) => encode_v2(m, seq, sysid, compid, out),
        Message::Statustext(m) => encode_v2(m, seq, sysid, compid, out),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_check_value() {
        // CRC-16/MCRF4XX 的標準核對值
        assert_eq!(crc_calculate(b"123456789"), 0x6F91);
    }

    #[test]
    fn roundtrip_hil_actuator_controls() {
        let mut m = HilActuatorControls::default();
        m.time_usec = 123_456;
        m.controls[0] = 0.5;
        m.controls[3] = 0.25;
        m.mode = 129;
        let mut buf = [0u8; MAX_FRAME];
        let n = encode_v2(&m, 7, 1, 1, &mut buf);
        let mut p = Parser::new();
        let mut got = None;
        for &b in &buf[..n] {
            if let Some(f) = p.push(b) {
                got = Some(f);
            }
        }
        let f = got.expect("沒有解出框");
        assert_eq!(f.seq, 7);
        assert_eq!(f.message(), Some(Message::HilActuatorControls(m)));
    }

    #[test]
    fn truncation_keeps_one_byte() {
        let m = HilActuatorControls::default();
        let mut buf = [0u8; MAX_FRAME];
        let n = encode_v2(&m, 0, 1, 1, &mut buf);
        assert_eq!(buf[1], 1);
        assert_eq!(n, 13);
        let mut p = Parser::new();
        let f = buf[..n].iter().filter_map(|&b| p.push(b)).next().unwrap();
        assert_eq!(f.message(), Some(Message::HilActuatorControls(m)));
    }

    #[test]
    fn bad_crc_and_garbage_are_skipped() {
        let mut m = Heartbeat::default();
        m.type_ = 2;
        let mut buf = [0u8; MAX_FRAME];
        let n = encode_v2(&m, 1, 1, 1, &mut buf);
        let mut stream = std::vec::Vec::new();
        stream.extend_from_slice(&[0x00, 0x13, 0xFD, 0x02]); // 雜訊，其中 0xFD 會開一個假框
        let mut bad = buf[..n].to_vec();
        bad[12] ^= 0xFF;
        stream.extend_from_slice(&bad);
        stream.extend_from_slice(&buf[..n]);
        stream.extend_from_slice(&buf[..n]);
        let mut p = Parser::new();
        let frames: std::vec::Vec<_> = stream.iter().filter_map(|&b| p.push(b)).collect();
        // 損毀的框丟棄，後面兩個完整框都要解出來，且不能解出錯誤內容
        assert_eq!(frames.len(), 2);
        for f in &frames {
            assert_eq!(f.message(), Some(Message::Heartbeat(m)));
        }
        assert!(p.stats.crc_errors >= 1);
    }

    #[test]
    fn unknown_msgid_is_dropped() {
        // 手工組一個 msgid 9999 的 v2 框
        let mut p = Parser::new();
        let frame = [0xFD, 1, 0, 0, 0, 1, 1, 0x0F, 0x27, 0, 0x55, 0x12, 0x34];
        for &b in &frame {
            assert!(p.push(b).is_none());
        }
        assert_eq!(p.stats.unknown, 1);
    }
}
