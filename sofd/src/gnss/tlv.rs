//! Binary TLV transport over a Unix stream socket for virtual GNSS/SOF/PPS boards
//! (such as an `lpc4370sdr` receiver bridged by `sdrserver`).
//!
//! Keeping GNSS UART bytes in their own TLV records leaves UBX/NMEA encoding completely
//! opaque to the bridge and prevents interleaved SOF/PPS markers from splitting frames.
//!
//! Frame layout: `[tag: u8, flags: u8, len: u16 LE]` followed by `len` payload bytes.

use crate::daemon::Msg;
use anyhow::{anyhow, Context, Result};
use log::warn;
use serde::{Deserialize, Serialize};
use std::ffi::CString;
use std::io::{self, Read};
use std::os::fd::AsRawFd;
use std::os::unix::fs::PermissionsExt;
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Sender;
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

pub const HEADER_LEN: usize = 4;
pub const MAX_PAYLOAD: usize = u16::MAX as usize;
pub const MAX_USER_DATA: usize = 256;

// Client -> sofd
pub const TAG_HELLO: u8 = 0x01;
pub const TAG_UART_RX: u8 = 0x02;
pub const TAG_PPS: u8 = 0x03;
pub const TAG_SOF: u8 = 0x04;
pub const TAG_TICK_RATE: u8 = 0x05;

// sofd -> Client
pub const TAG_UART_TX: u8 = 0x10;
pub const TAG_SET_BAUD: u8 = 0x11;
pub const TAG_SET_DIV: u8 = 0x12;
pub const TAG_PPS_TIME: u8 = 0x13;

const HELLO_TIMEOUT: Duration = Duration::from_secs(2);

/// First TLV payload sent by a client right after connecting.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Hello {
    pub serial: String,
    /// Sysfs USB port path (e.g. `"1-1.3"`), resolved by `sofd` to its USB controller.
    pub port: String,
    #[serde(default)]
    pub platform: String,
    pub tick_hz: u32,
    /// Optional explicit controller ID (normally resolved from `port`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controller: Option<String>,
}

/// Decoded client -> `sofd` TLV frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum InFrame {
    Hello(Hello),
    UartRx(Vec<u8>),
    Pps { tick: u64, rx_idle_ms: u32, user_data: Vec<u8> },
    Sof { tick: u64, frame: u64 },
    TickRate(u32),
}

pub fn encode(tag: u8, payload: &[u8]) -> Vec<u8> {
    assert!(payload.len() <= MAX_PAYLOAD, "TLV payload exceeds u16::MAX");
    let mut out = Vec::with_capacity(HEADER_LEN + payload.len());
    out.push(tag);
    out.push(0);
    out.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    out.extend_from_slice(payload);
    out
}

pub fn encode_pps_time(tick: u64, utc_ns: i64, user_data: &[u8]) -> Vec<u8> {
    let mut payload = Vec::with_capacity(16 + user_data.len());
    payload.extend_from_slice(&tick.to_le_bytes());
    payload.extend_from_slice(&utc_ns.to_le_bytes());
    payload.extend_from_slice(user_data);
    encode(TAG_PPS_TIME, &payload)
}

#[cfg(test)]
pub fn encode_u32(tag: u8, val: u32) -> Vec<u8> {
    encode(tag, &val.to_le_bytes())
}

/// Incremental TLV decoder for stream sockets.
#[derive(Default)]
pub struct Decoder {
    buf: Vec<u8>,
}

impl Decoder {
    pub fn new() -> Self {
        Self { buf: Vec::with_capacity(4096) }
    }

    pub fn push(&mut self, data: &[u8]) -> io::Result<Vec<InFrame>> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        while let Some(frame) = self.next_frame()? {
            out.push(frame);
        }
        Ok(out)
    }

    pub fn next_frame(&mut self) -> io::Result<Option<InFrame>> {
        if self.buf.len() < HEADER_LEN {
            return Ok(None);
        }
        let tag = self.buf[0];
        let len = u16::from_le_bytes([self.buf[2], self.buf[3]]) as usize;
        if self.buf.len() < HEADER_LEN + len {
            return Ok(None);
        }
        let payload = &self.buf[HEADER_LEN..HEADER_LEN + len];
        let frame = parse_frame(tag, payload)?;
        self.buf.drain(..HEADER_LEN + len);
        Ok(Some(frame))
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }
}

fn parse_frame(tag: u8, p: &[u8]) -> io::Result<InFrame> {
    let invalid = |msg: String| io::Error::new(io::ErrorKind::InvalidData, msg);
    match tag {
        TAG_HELLO => {
            let h: Hello = serde_json::from_slice(p).map_err(|e| invalid(format!("bad HELLO JSON: {e}")))?;
            if h.serial.is_empty() || h.serial.contains(['/', '+', '#']) {
                return Err(invalid(format!("invalid HELLO serial {:?}", h.serial)));
            }
            if h.tick_hz == 0 {
                return Err(invalid("HELLO tick_hz must be non-zero".into()));
            }
            Ok(InFrame::Hello(h))
        }
        TAG_UART_RX => Ok(InFrame::UartRx(p.to_vec())),
        TAG_PPS => {
            if p.len() < 12 || p.len() - 12 > MAX_USER_DATA {
                return Err(invalid(format!(
                    "PPS payload length {} (expected 12..={})",
                    p.len(),
                    12 + MAX_USER_DATA
                )));
            }
            let tick = u64::from_le_bytes(p[0..8].try_into().unwrap());
            let rx_idle_ms = u32::from_le_bytes(p[8..12].try_into().unwrap());
            let user_data = p[12..].to_vec();
            Ok(InFrame::Pps { tick, rx_idle_ms, user_data })
        }
        TAG_SOF => {
            if p.len() != 16 {
                return Err(invalid(format!("SOF payload length {} (expected 16)", p.len())));
            }
            let tick = u64::from_le_bytes(p[0..8].try_into().unwrap());
            let frame = u64::from_le_bytes(p[8..16].try_into().unwrap());
            Ok(InFrame::Sof { tick, frame })
        }
        TAG_TICK_RATE => {
            if p.len() != 4 {
                return Err(invalid(format!("TICK_RATE payload length {} (expected 4)", p.len())));
            }
            let hz = u32::from_le_bytes(p[0..4].try_into().unwrap());
            if hz == 0 {
                return Err(invalid("TICK_RATE must be non-zero".into()));
            }
            Ok(InFrame::TickRate(hz))
        }
        other => Err(invalid(format!("unknown TLV tag 0x{other:02x}"))),
    }
}

/// Reads the initial `HELLO` frame from a newly accepted stream, returning any trailing
/// bytes that were already pipelined behind it.
fn read_hello(stream: &mut UnixStream) -> Result<(Hello, Vec<u8>)> {
    stream.set_nonblocking(false)?;
    stream.set_read_timeout(Some(Duration::from_millis(200)))?;
    let deadline = Instant::now() + HELLO_TIMEOUT;
    let mut dec = Decoder::new();
    let mut tmp = [0u8; 1024];
    loop {
        if Instant::now() >= deadline {
            return Err(anyhow!("timed out waiting for HELLO"));
        }
        match stream.read(&mut tmp) {
            Ok(0) => return Err(anyhow!("client closed before HELLO")),
            Ok(n) => {
                dec.buf.extend_from_slice(&tmp[..n]);
                if let Some(frame) = dec.next_frame()? {
                    return match frame {
                        InFrame::Hello(h) => Ok((h, dec.into_bytes())),
                        other => Err(anyhow!("expected HELLO frame first, got {other:?}")),
                    };
                }
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::TimedOut || e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e.into()),
        }
    }
}

fn lookup_gid(group: &str) -> Result<libc::gid_t> {
    let c = CString::new(group).context("socket_group contains NUL")?;
    // SAFETY: getgrnam_r uses our own buffer and valid pointers.
    let mut grp: libc::group = unsafe { std::mem::zeroed() };
    let mut buf = vec![0u8; 4096];
    let mut res: *mut libc::group = std::ptr::null_mut();
    let rc = unsafe { libc::getgrnam_r(c.as_ptr(), &mut grp, buf.as_mut_ptr().cast(), buf.len(), &mut res) };
    if rc != 0 || res.is_null() {
        return Err(anyhow!("unknown group '{group}'"));
    }
    Ok(grp.gr_gid)
}

/// Unix stream listener that accepts virtual GNSS board connections.
pub struct Listener {
    path: PathBuf,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Listener {
    pub fn start(path: &Path, group: Option<&str>, out: Sender<Msg>) -> Result<Self> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent).with_context(|| format!("creating {}", parent.display()))?;
            }
        }
        let _ = std::fs::remove_file(path);
        let listener = UnixListener::bind(path).with_context(|| format!("binding {}", path.display()))?;
        if let Some(g) = group {
            match lookup_gid(g) {
                Ok(gid) => {
                    let cpath = CString::new(path.to_string_lossy().as_bytes())?;
                    // SAFETY: valid C path; chown only updates group (-1 leaves owner unchanged).
                    if unsafe { libc::chown(cpath.as_ptr(), libc::uid_t::MAX, gid) } != 0 {
                        return Err(io::Error::last_os_error()).with_context(|| format!("chgrp {g} {}", path.display()));
                    }
                }
                Err(e) => warn!("gnss socket {}: {e:#}; keeping default group", path.display()),
            }
        }
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o660))
            .with_context(|| format!("chmod 0660 {}", path.display()))?;
        listener.set_nonblocking(true)?;

        let stop = Arc::new(AtomicBool::new(false));
        let s = stop.clone();
        let thread = std::thread::Builder::new().name("gnss-sock".into()).spawn(move || {
            let fd = listener.as_raw_fd();
            while !s.load(Ordering::Relaxed) {
                let mut p = libc::pollfd { fd, events: libc::POLLIN, revents: 0 };
                // SAFETY: one valid pollfd.
                let rc = unsafe { libc::poll(&mut p, 1, 100) };
                if rc <= 0 || p.revents & libc::POLLIN == 0 {
                    continue;
                }
                match listener.accept() {
                    Ok((mut stream, _)) => match read_hello(&mut stream) {
                        Ok((hello, leftover)) => {
                            if let Err(e) = stream.set_nonblocking(true) {
                                warn!("gnss socket: set_nonblocking: {e}");
                                continue;
                            }
                            if out.send(Msg::SocketBoard { hello, stream, leftover }).is_err() {
                                break;
                            }
                        }
                        Err(e) => warn!("gnss socket: rejecting connection: {e:#}"),
                    },
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::Interrupted => {}
                    Err(e) => warn!("gnss socket: accept: {e}"),
                }
            }
        })?;

        Ok(Self { path: path.to_path_buf(), stop, thread: Some(thread) })
    }
}

impl Drop for Listener {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        let _ = std::fs::remove_file(&self.path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::sync::mpsc;

    #[test]
    fn tlv_roundtrips_and_handles_partial_reads() {
        let hello = Hello {
            serial: "35ac63dc2d2d924f".into(),
            port: "1-1.3".into(),
            platform: "lpc4370sdr".into(),
            tick_hz: 1_280_000_000,
            controller: None,
        };
        let mut wire = Vec::new();
        wire.extend(encode(TAG_HELLO, &serde_json::to_vec(&hello).unwrap()));
        wire.extend(encode(TAG_UART_RX, b"\xb5\x62\x01\x03"));
        let mut pps = Vec::with_capacity(16);
        pps.extend_from_slice(&123_456_789u64.to_le_bytes());
        pps.extend_from_slice(&420u32.to_le_bytes());
        pps.extend_from_slice(b"meta");
        wire.extend(encode(TAG_PPS, &pps));
        let mut sof = [0u8; 16];
        sof[0..8].copy_from_slice(&123_456_999u64.to_le_bytes());
        sof[8..16].copy_from_slice(&9876u64.to_le_bytes());
        wire.extend(encode(TAG_SOF, &sof));
        wire.extend(encode_u32(TAG_TICK_RATE, 640_000_000));

        // Feed 3 bytes at a time to exercise partial header & payload reassembly.
        let mut dec = Decoder::new();
        let mut got = Vec::new();
        for chunk in wire.chunks(3) {
            got.extend(dec.push(chunk).unwrap());
        }
        assert_eq!(
            got,
            vec![
                InFrame::Hello(hello),
                InFrame::UartRx(b"\xb5\x62\x01\x03".to_vec()),
                InFrame::Pps { tick: 123_456_789, rx_idle_ms: 420, user_data: b"meta".to_vec() },
                InFrame::Sof { tick: 123_456_999, frame: 9876 },
                InFrame::TickRate(640_000_000),
            ]
        );
    }

    #[test]
    fn listener_accepts_hello_and_preserves_pipelined_frames() {
        let path = std::env::temp_dir().join(format!("sofd-tlv-test-{}.sock", std::process::id()));
        let (tx, rx) = mpsc::channel();
        let _listener = Listener::start(&path, None, tx).unwrap();

        let mut client = UnixStream::connect(&path).unwrap();
        let hello = Hello {
            serial: "35ac63dc2d2d924f".into(),
            port: "1-1.3".into(),
            platform: "lpc4370sdr".into(),
            tick_hz: 1_280_000_000,
            controller: Some("sim0".into()),
        };
        let mut msg = encode(TAG_HELLO, &serde_json::to_vec(&hello).unwrap());
        msg.extend(encode(TAG_UART_RX, b"$GNRMC\r\n"));
        client.write_all(&msg).unwrap();

        match rx.recv_timeout(Duration::from_secs(2)).unwrap() {
            Msg::SocketBoard { hello: got, leftover, .. } => {
                assert_eq!(got, hello);
                let mut dec = Decoder::new();
                assert_eq!(dec.push(&leftover).unwrap(), vec![InFrame::UartRx(b"$GNRMC\r\n".to_vec())]);
            }
            _ => panic!("expected SocketBoard"),
        }
    }

    #[test]
    fn encodes_pps_time_frame() {
        let tick = 0x0123_4567_89ab_cdefu64;
        let utc_ns = 1_798_409_155_000_000_000i64;
        let user = b"cookie-1234";
        let wire = encode_pps_time(tick, utc_ns, user);
        assert_eq!(wire.len(), HEADER_LEN + 16 + user.len());
        assert_eq!(wire[0], TAG_PPS_TIME);
        assert_eq!(wire[1], 0);
        assert_eq!(u16::from_le_bytes([wire[2], wire[3]]) as usize, 16 + user.len());
        assert_eq!(u64::from_le_bytes(wire[4..12].try_into().unwrap()), tick);
        assert_eq!(i64::from_le_bytes(wire[12..20].try_into().unwrap()), utc_ns);
        assert_eq!(&wire[20..], user);
    }
}
