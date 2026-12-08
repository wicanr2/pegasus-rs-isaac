//! MAVLink 傳輸層：取代 pymavlink 的 `mavutil.mavlink_connection`。
//!
//! - `tcpin:<host>:<port>`：比照 pymavlink `mavtcpin`。建構時 bind + listen（非阻塞），
//!   每次讀取時若尚未有連線就嘗試 accept；連線設 TCP_NODELAY；對方關閉（EOF）或出錯時丟掉連線、回到等待 accept。
//!   沒有連線時寫出的資料直接丟棄，序號照樣遞增（pymavlink `mavtcpin.write` 與 `MAVLink.send` 的行為）。
//! - 序列埠：比照 pymavlink `mavserial`（pyserial，8N1、無流量控制、timeout=0）。以 termios 設成 raw 模式。
//!
//! 收訊用 mavlite 逐位元組解析；只認得 mavlite 支援的訊息，其餘丟棄。Pegasus 只處理 HEARTBEAT 與
//! HIL_ACTUATOR_CONTROLS，其他訊息原版收下後也是丟棄，行為相同。
//! 送出一律是 MAVLink v2；pymavlink 在收到 PX4 的第一個 v2 位元組後也會切到 v2 並從序號 0 重新開始。

use std::ffi::CString;
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream, ToSocketAddrs};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};
use std::time::Duration;

use mavlite::{MAX_FRAME, MavMessage, Message, Parser, encode_v2};

/// 連線設定字串解析後的結果。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Endpoint {
    TcpIn { host: String, port: u16 },
    Serial { path: String, baud: u32 },
}

impl Endpoint {
    /// `tcpin:<host>:<port>`，或序列埠路徑（可加 `serial:` 前綴）。
    pub fn parse(s: &str, baud: u32) -> Result<Self, String> {
        if let Some(rest) = s.strip_prefix("tcpin:") {
            let (host, port) = rest.rsplit_once(':').ok_or_else(|| format!("連線字串缺埠號：{s}"))?;
            let port: u16 = port.parse().map_err(|_| format!("埠號不是整數：{s}"))?;
            return Ok(Endpoint::TcpIn { host: host.to_string(), port });
        }
        let path = s.strip_prefix("serial:").unwrap_or(s);
        if path.starts_with('/') {
            return Ok(Endpoint::Serial { path: path.to_string(), baud });
        }
        Err(format!("不支援的連線字串：{s}（只支援 tcpin:<host>:<port> 或序列埠路徑）"))
    }
}

enum Transport {
    TcpIn { listener: TcpListener, stream: Option<TcpStream> },
    Serial { fd: OwnedFd },
}

/// 鏈路統計，給 status() 回報。
#[derive(Clone, Copy, Debug, Default)]
pub struct LinkStats {
    pub rx_bytes: u64,
    pub rx_messages: u64,
    pub tx_messages: u64,
    pub tx_bytes: u64,
    /// 沒有連線而丟棄的送出訊息數（序號仍遞增）。
    pub tx_dropped: u64,
    pub accepts: u64,
    pub disconnects: u64,
    pub io_errors: u64,
}

pub struct Link {
    tr: Transport,
    parser: Parser,
    buf: Box<[u8; 4096]>,
    start: usize,
    end: usize,
    seq: u8,
    pub sysid: u8,
    pub compid: u8,
    out: [u8; MAX_FRAME],
    pending: Vec<u8>,
    pending_msgs: u64,
    pub stats: LinkStats,
}

impl Link {
    pub fn open(ep: &Endpoint, sysid: u8, compid: u8) -> io::Result<Self> {
        let tr = match ep {
            Endpoint::TcpIn { host, port } => {
                let addr = (host.as_str(), *port)
                    .to_socket_addrs()?
                    .find(|a| a.is_ipv4())
                    .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, format!("無法解析 {host}")))?;
                let listener = TcpListener::bind(addr)?;
                listener.set_nonblocking(true)?;
                Transport::TcpIn { listener, stream: None }
            }
            Endpoint::Serial { path, baud } => Transport::Serial { fd: open_serial(path, *baud)? },
        };
        Ok(Self {
            tr,
            parser: Parser::new(),
            buf: Box::new([0u8; 4096]),
            start: 0,
            end: 0,
            seq: 0,
            sysid,
            compid,
            out: [0u8; MAX_FRAME],
            pending: Vec::with_capacity(512),
            pending_msgs: 0,
            stats: LinkStats::default(),
        })
    }

    /// tcpin 實際綁定的位址（埠號 0 時由系統指定，測試用）。
    pub fn local_port(&self) -> Option<u16> {
        match &self.tr {
            Transport::TcpIn { listener, .. } => listener.local_addr().ok().map(|a| a.port()),
            Transport::Serial { .. } => None,
        }
    }

    pub fn connected(&self) -> bool {
        match &self.tr {
            Transport::TcpIn { stream, .. } => stream.is_some(),
            Transport::Serial { .. } => true,
        }
    }

    pub fn seq(&self) -> u8 {
        self.seq
    }

    pub fn parser_stats(&self) -> mavlite::ParserStats {
        self.parser.stats
    }

    /// 非阻塞讀一批位元組進緩衝區，回傳讀到的位元組數（0 表示目前沒有資料）。
    fn fill(&mut self) -> usize {
        let buf = &mut self.buf[..];
        let n = match &mut self.tr {
            Transport::TcpIn { listener, stream } => {
                if stream.is_none() {
                    match listener.accept() {
                        Ok((s, _)) => {
                            let _ = s.set_nodelay(true);
                            if s.set_nonblocking(true).is_ok() {
                                *stream = Some(s);
                                self.stats.accepts += 1;
                            }
                        }
                        Err(_) => return 0,
                    }
                }
                let s = stream.as_mut().unwrap();
                match s.read(buf) {
                    Ok(0) => {
                        // EOF：對方關閉，回到等待 accept
                        *stream = None;
                        self.stats.disconnects += 1;
                        0
                    }
                    Ok(n) => n,
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::Interrupted => 0,
                    Err(_) => {
                        *stream = None;
                        self.stats.disconnects += 1;
                        self.stats.io_errors += 1;
                        0
                    }
                }
            }
            Transport::Serial { fd } => {
                // SAFETY: buf 是有效的可寫緩衝區
                let r = unsafe { libc::read(fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
                if r > 0 {
                    r as usize
                } else {
                    if r < 0 {
                        let e = io::Error::last_os_error();
                        if e.kind() != io::ErrorKind::WouldBlock && e.kind() != io::ErrorKind::Interrupted {
                            self.stats.io_errors += 1;
                        }
                    }
                    0
                }
            }
        };
        self.start = 0;
        self.end = n;
        self.stats.rx_bytes += n as u64;
        n
    }

    /// 非阻塞收一則訊息（pymavlink `recv_msg`）：先解析緩衝區內的位元組，用完再讀一批；沒有完整訊息時回傳 None。
    pub fn recv_msg(&mut self) -> Option<Message> {
        loop {
            while self.start < self.end {
                let b = self.buf[self.start];
                self.start += 1;
                if let Some(f) = self.parser.push(b)
                    && let Some(m) = f.message()
                {
                    self.stats.rx_messages += 1;
                    return Some(m);
                }
            }
            if self.fill() == 0 {
                return None;
            }
        }
    }

    /// 等待可讀的 fd：已連線時是連線本身，tcpin 尚未連線時是 listener（有新連線即可讀）。
    pub fn wait_fd(&self) -> RawFd {
        match &self.tr {
            Transport::TcpIn { listener, stream } => match stream {
                Some(s) => s.as_raw_fd(),
                None => listener.as_raw_fd(),
            },
            Transport::Serial { fd } => fd.as_raw_fd(),
        }
    }

    /// 編碼一則訊息排入送出緩衝，`flush` 時一次寫出。序號照樣遞增。
    /// 沒有連線時直接丟棄（pymavlink `mavtcpin.write` 在沒有連線時也是丟棄，序號仍遞增）。
    /// 原版每則訊息各一次 write；同一步的框合成一次 write，位元組串流相同，少幾次系統呼叫。
    pub fn queue<M: MavMessage>(&mut self, m: &M) {
        let n = encode_v2(m, self.seq, self.sysid, self.compid, &mut self.out);
        self.seq = self.seq.wrapping_add(1);
        if self.connected() {
            self.pending.extend_from_slice(&self.out[..n]);
            self.pending_msgs += 1;
        } else {
            self.stats.tx_dropped += 1;
        }
    }

    /// 寫出送出緩衝。寫入失敗時計錯；tcpin 對方已關閉時斷線、回到等待 accept。
    pub fn flush(&mut self) {
        if self.pending.is_empty() {
            return;
        }
        let data = &self.pending[..];
        let r = match &mut self.tr {
            Transport::TcpIn { stream, .. } => match stream {
                Some(s) => {
                    let r = write_all_nb(s.as_raw_fd(), data, |b| s.write(b));
                    if let Err(e) = &r
                        && matches!(e.kind(), io::ErrorKind::BrokenPipe | io::ErrorKind::ConnectionReset)
                    {
                        *stream = None;
                        self.stats.disconnects += 1;
                    }
                    r
                }
                None => Err(io::Error::from(io::ErrorKind::NotConnected)),
            },
            Transport::Serial { fd } => {
                let raw = fd.as_raw_fd();
                write_all_nb(raw, data, |b| {
                    // SAFETY: b 是有效的唯讀緩衝區
                    let w = unsafe { libc::write(raw, b.as_ptr().cast(), b.len()) };
                    if w < 0 { Err(io::Error::last_os_error()) } else { Ok(w as usize) }
                })
            }
        };
        match r {
            Ok(()) => {
                self.stats.tx_messages += self.pending_msgs;
                self.stats.tx_bytes += self.pending.len() as u64;
            }
            Err(_) => self.stats.io_errors += 1,
        }
        self.pending.clear();
        self.pending_msgs = 0;
    }

    /// 送出一則訊息（queue 後立即 flush）。
    pub fn send<M: MavMessage>(&mut self, m: &M) {
        self.queue(m);
        self.flush();
    }
}

/// 對非阻塞 fd 寫完整段資料：遇到 EAGAIN 就 poll 等可寫，最多等 1 s。
/// 原版 tcpin 的 socket 是非阻塞，送出緩衝滿時 `send` 丟例外、資料被丟棄（可能只送出半個框）；
/// 這裡改成等到寫完，避免框被截斷，但設上限，對方完全不讀時不會永久卡住物理步。
fn write_all_nb(fd: RawFd, mut data: &[u8], mut w: impl FnMut(&[u8]) -> io::Result<usize>) -> io::Result<()> {
    let deadline = std::time::Instant::now() + Duration::from_secs(1);
    while !data.is_empty() {
        match w(data) {
            Ok(0) => return Err(io::Error::new(io::ErrorKind::WriteZero, "寫入 0 位元組")),
            Ok(n) => data = &data[n..],
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                let now = std::time::Instant::now();
                if now >= deadline {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "送出緩衝持續滿載"));
                }
                poll_fd(fd, libc::POLLOUT, Some(deadline - now))?;
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

/// poll 單一 fd；回傳是否就緒。timeout None 表示無限等待。
pub fn poll_fd(fd: RawFd, events: libc::c_short, timeout: Option<Duration>) -> io::Result<bool> {
    let mut p = libc::pollfd { fd, events, revents: 0 };
    let ms = match timeout {
        None => -1,
        Some(d) => d.as_millis().min(i32::MAX as u128) as i32,
    };
    // SAFETY: p 是單一有效的 pollfd
    let r = unsafe { libc::poll(&mut p, 1, ms) };
    if r < 0 {
        let e = io::Error::last_os_error();
        if e.kind() == io::ErrorKind::Interrupted {
            return Ok(false);
        }
        return Err(e);
    }
    Ok(r > 0)
}

fn baud_const(baud: u32) -> Option<libc::speed_t> {
    Some(match baud {
        9600 => libc::B9600,
        19200 => libc::B19200,
        38400 => libc::B38400,
        57600 => libc::B57600,
        115200 => libc::B115200,
        230400 => libc::B230400,
        460800 => libc::B460800,
        500000 => libc::B500000,
        576000 => libc::B576000,
        921600 => libc::B921600,
        1000000 => libc::B1000000,
        1152000 => libc::B1152000,
        1500000 => libc::B1500000,
        2000000 => libc::B2000000,
        2500000 => libc::B2500000,
        3000000 => libc::B3000000,
        3500000 => libc::B3500000,
        4000000 => libc::B4000000,
        _ => return None,
    })
}

/// 開序列埠：raw、8N1、無流量控制、非阻塞，拉高 DTR/RTS 並清空輸入緩衝（pyserial 開埠時的預設動作）。
fn open_serial(path: &str, baud: u32) -> io::Result<OwnedFd> {
    let speed = baud_const(baud)
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, format!("不支援的 baud：{baud}")))?;
    let c = CString::new(path).map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "路徑含 NUL"))?;
    // SAFETY: c 是以 NUL 結尾的有效字串
    let raw = unsafe { libc::open(c.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC) };
    if raw < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: raw 是剛開啟、由本函式獨占的 fd
    let fd = unsafe { OwnedFd::from_raw_fd(raw) };
    // SAFETY: termios 為純資料結構，tcgetattr 會填滿
    let mut t: libc::termios = unsafe { std::mem::zeroed() };
    if unsafe { libc::tcgetattr(raw, &mut t) } != 0 {
        return Err(io::Error::last_os_error());
    }
    unsafe { libc::cfmakeraw(&mut t) };
    t.c_cflag |= libc::CLOCAL | libc::CREAD | libc::CS8;
    t.c_cflag &= !(libc::CRTSCTS | libc::CSTOPB | libc::PARENB);
    t.c_iflag &= !(libc::IXON | libc::IXOFF | libc::IXANY);
    t.c_cc[libc::VMIN] = 0;
    t.c_cc[libc::VTIME] = 0;
    unsafe {
        libc::cfsetispeed(&mut t, speed);
        libc::cfsetospeed(&mut t, speed);
    }
    if unsafe { libc::tcsetattr(raw, libc::TCSANOW, &t) } != 0 {
        return Err(io::Error::last_os_error());
    }
    // pty 等裝置不支援數據機控制線，失敗不影響收送
    let bits: libc::c_int = libc::TIOCM_DTR | libc::TIOCM_RTS;
    unsafe {
        libc::ioctl(raw, libc::TIOCMBIS, &bits);
        libc::tcflush(raw, libc::TCIFLUSH);
    }
    Ok(fd)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_endpoints() {
        assert_eq!(
            Endpoint::parse("tcpin:localhost:4560", 115200).unwrap(),
            Endpoint::TcpIn { host: "localhost".into(), port: 4560 }
        );
        assert_eq!(
            Endpoint::parse("/dev/ttyACM0", 921600).unwrap(),
            Endpoint::Serial { path: "/dev/ttyACM0".into(), baud: 921600 }
        );
        assert!(Endpoint::parse("udpin:0.0.0.0:14550", 0).is_err());
    }

    #[test]
    fn tcp_roundtrip() {
        let mut link = Link::open(&Endpoint::TcpIn { host: "127.0.0.1".into(), port: 0 }, 255, 0).unwrap();
        let port = link.local_port().unwrap();
        let mut c = TcpStream::connect(("127.0.0.1", port)).unwrap();
        let mut hb = mavlite::Heartbeat::default();
        hb.type_ = 2;
        let mut out = [0u8; MAX_FRAME];
        let n = encode_v2(&hb, 0, 1, 1, &mut out);
        c.write_all(&out[..n]).unwrap();
        let mut got = None;
        for _ in 0..200 {
            if let Some(m) = link.recv_msg() {
                got = Some(m);
                break;
            }
            poll_fd(link.wait_fd(), libc::POLLIN, Some(Duration::from_millis(10))).unwrap();
        }
        assert_eq!(got, Some(Message::Heartbeat(hb)));
        link.send(&hb);
        let mut back = [0u8; 64];
        c.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let k = c.read(&mut back).unwrap();
        assert_eq!(k, n);
        assert_eq!(back[4], 0); // 序號從 0 開始
        assert_eq!(back[5], 255);
    }
}
