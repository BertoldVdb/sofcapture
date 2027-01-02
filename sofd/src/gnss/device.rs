//! The tty of a sofgnss board, or the tty or I2C bus of a receiver, and the thread
//! that runs its session.

use super::gpio::Poller;
use super::pps::Pps;
use super::session::{Config, Output, Port, Session};
use super::timing::MIN_IDLE_MS;
use super::tlv::{self, InFrame};
use super::{Feed, Hub};
use crate::clock::{self, Ns};
use crate::daemon::{BoardOut, Msg};
use anyhow::{Context, Result};
use log::{info, warn};
use serde_json::json;
use std::collections::VecDeque;
use std::ffi::CString;
use std::io;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::os::unix::net::UnixStream;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Sender};
use std::sync::Arc;
use std::thread::JoinHandle;

const POLL_MS: i32 = 20;
static NEXT_ID: AtomicU64 = AtomicU64::new(1);

fn speed(baud: u32) -> io::Result<libc::speed_t> {
    Ok(match baud {
        4800 => libc::B4800,
        9600 => libc::B9600,
        19_200 => libc::B19200,
        38_400 => libc::B38400,
        57_600 => libc::B57600,
        115_200 => libc::B115200,
        230_400 => libc::B230400,
        460_800 => libc::B460800,
        921_600 => libc::B921600,
        _ => return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("unsupported baud {baud}"))),
    })
}

fn check(r: libc::c_int) -> io::Result<()> {
    if r < 0 { Err(io::Error::last_os_error()) } else { Ok(()) }
}

pub struct Tty {
    fd: OwnedFd,
    /// First write or baud error; ends the session.
    err: Option<io::Error>,
}

impl Tty {
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        let c = CString::new(path)?;
        // SAFETY: valid C string; the fd is owned right away.
        let fd = unsafe { libc::open(c.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC) };
        check(fd)?;
        // SAFETY: fd was just opened and is not owned elsewhere.
        let tty = Self { fd: unsafe { OwnedFd::from_raw_fd(fd) }, err: None };
        let fd = tty.fd.as_raw_fd();
        // SAFETY: termios is plain data; the calls only access it and fd.
        unsafe {
            check(libc::ioctl(fd, libc::TIOCEXCL))?;
            let mut t: libc::termios = std::mem::zeroed();
            check(libc::tcgetattr(fd, &mut t))?;
            libc::cfmakeraw(&mut t);
            t.c_cflag |= libc::CLOCAL | libc::CREAD;
            t.c_cflag &= !libc::CRTSCTS;
            t.c_cc[libc::VMIN] = 0;
            t.c_cc[libc::VTIME] = 0;
            check(libc::cfsetspeed(&mut t, speed(baud)?))?;
            check(libc::tcsetattr(fd, libc::TCSANOW, &t))?;
            // Input only: a new ttyACM echoes early bytes back to the device, and
            // flushing those in-flight writes locks up the Raspberry Pi's dwc_otg.
            check(libc::tcflush(fd, libc::TCIFLUSH))?;
        }
        Ok(tty)
    }

    /// Waits up to `timeout_ms` for data; Err once the device is gone.
    fn read(&mut self, buf: &mut [u8], timeout_ms: i32) -> io::Result<usize> {
        if let Some(e) = self.err.take() {
            return Err(e);
        }
        let mut p = libc::pollfd { fd: self.fd.as_raw_fd(), events: libc::POLLIN, revents: 0 };
        // SAFETY: one valid pollfd.
        if unsafe { libc::poll(&mut p, 1, timeout_ms) } < 0 {
            let e = io::Error::last_os_error();
            return if e.kind() == io::ErrorKind::Interrupted { Ok(0) } else { Err(e) };
        }
        if p.revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL) != 0 {
            return Err(io::Error::new(io::ErrorKind::BrokenPipe, "device disconnected"));
        }
        if p.revents & libc::POLLIN == 0 {
            return Ok(0);
        }
        // SAFETY: buf is valid for buf.len() bytes.
        let n = unsafe { libc::read(self.fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
        if n < 0 {
            let e = io::Error::last_os_error();
            return if e.kind() == io::ErrorKind::WouldBlock { Ok(0) } else { Err(e) };
        }
        Ok(n as usize)
    }

    fn try_write(&mut self, mut data: &[u8]) -> io::Result<()> {
        while !data.is_empty() {
            // SAFETY: data is valid for data.len() bytes.
            let n = unsafe { libc::write(self.fd.as_raw_fd(), data.as_ptr().cast(), data.len()) };
            if n >= 0 {
                data = &data[n as usize..];
                continue;
            }
            let e = io::Error::last_os_error();
            if e.kind() != io::ErrorKind::WouldBlock {
                return Err(e);
            }
            let mut p = libc::pollfd { fd: self.fd.as_raw_fd(), events: libc::POLLOUT, revents: 0 };
            // SAFETY: one valid pollfd.
            if unsafe { libc::poll(&mut p, 1, 1000) } == 0 {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "write to device timed out"));
            }
        }
        Ok(())
    }

    fn try_set_baud(&mut self, baud: u32) -> io::Result<()> {
        let fd = self.fd.as_raw_fd();
        // Let bytes queued at the old baud drain; tcdrain could block forever.
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(1);
        loop {
            let mut queued: libc::c_int = 0;
            // SAFETY: TIOCOUTQ writes one int.
            check(unsafe { libc::ioctl(fd, libc::TIOCOUTQ, &mut queued) })?;
            if queued == 0 {
                break;
            }
            if std::time::Instant::now() >= deadline {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "device does not take bytes (baud change)"));
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        // SAFETY: termios is plain data; the calls only access it and fd.
        unsafe {
            let mut t: libc::termios = std::mem::zeroed();
            check(libc::tcgetattr(fd, &mut t))?;
            check(libc::cfsetspeed(&mut t, speed(baud)?))?;
            check(libc::tcsetattr(fd, libc::TCSANOW, &t))
        }
    }
}

impl Port for Tty {
    fn write(&mut self, data: &[u8]) {
        if self.err.is_none() {
            self.err = self.try_write(data).err();
        }
    }

    fn set_baud(&mut self, baud: u32) {
        if self.err.is_none() {
            self.err = self.try_set_baud(baud).err();
        }
    }
}

/// u-blox receivers answer at this address unless set up otherwise.
pub const I2C_ADDR: u8 = 0x42;
/// Most bytes in one I2C transfer unless configured: some hosts take no more.
pub const I2C_MAX_TRANSFER: usize = 16;
/// The receiver is a slave, so its output is asked for this often.
const I2C_POLL_MS: u64 = 10;
/// Most bytes taken per poll, so pulses and the session are not kept waiting.
const I2C_READ_BYTES: usize = 256;
/// Polls that may fail in a row (the receiver does not answer while busy).
const I2C_MAX_FAILS: u32 = 100;
const I2C_WRITE_TRIES: u32 = 3;
/// Number of bytes waiting, high byte first, then the stream itself.
const REG_AVAILABLE: u8 = 0xFD;
const REG_STREAM: u8 = 0xFF;

/// One I2C transaction with the receiver: a write, then a read, either may be empty.
trait Bus {
    fn transfer(&mut self, write: &[u8], read: &mut [u8]) -> io::Result<()>;
}

struct I2cDev {
    fd: OwnedFd,
    addr: u16,
}

#[repr(C)]
struct I2cMsg {
    addr: u16,
    flags: u16,
    len: u16,
    buf: *mut u8,
}

#[repr(C)]
struct I2cRdwr {
    msgs: *mut I2cMsg,
    nmsgs: u32,
}

const I2C_RDWR: u32 = 0x0707;
const I2C_M_RD: u16 = 1;

impl Bus for I2cDev {
    fn transfer(&mut self, write: &[u8], read: &mut [u8]) -> io::Result<()> {
        let mut msgs = vec![];
        if !write.is_empty() {
            // The kernel only reads a write message's buffer.
            msgs.push(I2cMsg { addr: self.addr, flags: 0, len: write.len() as u16, buf: write.as_ptr().cast_mut() });
        }
        if !read.is_empty() {
            msgs.push(I2cMsg { addr: self.addr, flags: I2C_M_RD, len: read.len() as u16, buf: read.as_mut_ptr() });
        }
        let mut data = I2cRdwr { msgs: msgs.as_mut_ptr(), nmsgs: msgs.len() as u32 };
        // SAFETY: the messages point at buffers of their lengths, alive for the call.
        check(unsafe { libc::ioctl(self.fd.as_raw_fd(), I2C_RDWR as _, &mut data) })
    }
}

/// A u-blox receiver on an I2C bus (DDC). Its output is a byte stream read from
/// one register, the same frames as on a UART.
struct I2c<B = I2cDev> {
    bus: B,
    max: usize,
    fails: u32,
    /// First write error; ends the session.
    err: Option<io::Error>,
}

impl I2c {
    fn open(path: &str, addr: u8, max: usize) -> io::Result<Self> {
        let c = CString::new(path)?;
        // SAFETY: valid C string; the fd is owned right away.
        let fd = unsafe { libc::open(c.as_ptr(), libc::O_RDWR | libc::O_CLOEXEC) };
        check(fd)?;
        // SAFETY: fd was just opened and is not owned elsewhere.
        let bus = I2cDev { fd: unsafe { OwnedFd::from_raw_fd(fd) }, addr: addr.into() };
        let mut i2c = Self { bus, max, fails: 0, err: None };
        // Fails here if nothing answers at the address.
        i2c.available()?;
        Ok(i2c)
    }
}

impl<B: Bus> I2c<B> {
    fn available(&mut self) -> io::Result<usize> {
        let mut n = [0u8; 2];
        self.bus.transfer(&[REG_AVAILABLE], &mut n)?;
        Ok(u16::from_be_bytes(n) as usize)
    }

    fn try_read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let want = self.available()?.min(buf.len()).min(I2C_READ_BYTES);
        let mut got = 0;
        while got < want {
            let n = (want - got).min(self.max);
            self.bus.transfer(&[REG_STREAM], &mut buf[got..got + n])?;
            got += n;
        }
        Ok(got)
    }

    /// What is waiting, or after a pause nothing. Err once the receiver stays away.
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if let Some(e) = self.err.take() {
            return Err(e);
        }
        match self.try_read(buf) {
            Ok(n) if n > 0 => {
                self.fails = 0;
                return Ok(n);
            }
            Ok(_) => self.fails = 0,
            Err(e) => {
                self.fails += 1;
                if self.fails > I2C_MAX_FAILS {
                    return Err(e);
                }
            }
        }
        std::thread::sleep(std::time::Duration::from_millis(I2C_POLL_MS));
        Ok(0)
    }

    /// In transfers of at most `max` bytes and at least 2: the receiver takes a
    /// single byte as the register to read next.
    fn try_write(&mut self, mut data: &[u8]) -> io::Result<()> {
        while !data.is_empty() {
            let mut n = data.len().min(self.max);
            if data.len() - n == 1 {
                n -= 1;
            }
            let mut tries = 1;
            while let Err(e) = self.bus.transfer(&data[..n], &mut []) {
                if tries >= I2C_WRITE_TRIES {
                    return Err(e);
                }
                tries += 1;
                std::thread::sleep(std::time::Duration::from_millis(2));
            }
            data = &data[n..];
        }
        Ok(())
    }
}

impl<B: Bus> Port for I2c<B> {
    fn write(&mut self, data: &[u8]) {
        if data.len() < 2 {
            warn!("I2C: {} byte not sent, a transfer needs two", data.len());
        } else if self.err.is_none() {
            self.err = self.try_write(data).err();
        }
    }

    fn set_baud(&mut self, _baud: u32) {}
}

/// How a receiver is connected.
#[derive(Debug, Clone, PartialEq)]
pub enum Wire {
    Tty(String),
    I2c { bus: String, addr: u8, max_transfer: usize },
}

impl std::fmt::Display for Wire {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            Wire::Tty(p) => write!(f, "{p}"),
            Wire::I2c { bus, addr, .. } => write!(f, "{bus} address {addr:#04x}"),
        }
    }
}

/// The byte stream of a board or receiver.
enum Link {
    Tty(Tty),
    I2c(I2c),
}

impl Link {
    /// Waits a moment for data; Err once the device is gone.
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self {
            Link::Tty(t) => t.read(buf, POLL_MS),
            Link::I2c(i) => i.read(buf),
        }
    }

    fn port(&mut self) -> &mut dyn Port {
        match self {
            Link::Tty(t) => t,
            Link::I2c(i) => i,
        }
    }
}

/// Where a board is plugged in.
#[derive(Debug, Clone, PartialEq)]
pub struct BoardInfo {
    pub serial: String,
    pub tty: String,
    pub controller: String,
    pub port: String,
}

/// A session thread. Dropping it stops the thread and closes the tty.
struct Worker {
    stop: Arc<AtomicBool>,
    tx: Sender<Vec<u8>>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

pub struct Board {
    pub info: BoardInfo,
    /// Unique per session, so late messages from an old one can be ignored.
    pub id: u64,
    /// Its SOF tags. The daemon puts it in the hub while the board is its
    /// controller's GNSS reference.
    pub feed: Arc<Feed>,
    worker: Worker,
}

impl Board {
    /// Written as is; the device only forwards whole frames.
    pub fn send(&self, data: Vec<u8>) {
        let _ = self.worker.tx.send(data);
    }
}

/// Where a receiver's pulses come from.
#[derive(Debug, Clone)]
pub enum PpsSpec {
    Device(String),
    Gpio(u8),
}

impl std::fmt::Display for PpsSpec {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            PpsSpec::Device(p) => write!(f, "{p}"),
            PpsSpec::Gpio(n) => write!(f, "GPIO {n} (polled)"),
        }
    }
}

enum PulseSource {
    Device(Pps),
    Gpio(Poller),
}

impl PulseSource {
    /// A new edge: CLOCK_REALTIME, and CLOCK_MONOTONIC_RAW where it was read directly.
    fn fetch(&mut self) -> std::io::Result<Option<(Ns, Option<Ns>)>> {
        match self {
            PulseSource::Device(p) => Ok(p.fetch()?.map(|t| (t, None))),
            PulseSource::Gpio(g) => Ok(g.fetch()?.map(|e| (e.realtime_ns, Some(e.raw_ns)))),
        }
    }
}

/// A standalone PPS poller (`gnss.defaults.pps` / `pps_gpio`), feeding chrony
/// with `pulse = 1` when no GNSS receiver or sofgnss board owns the socket.
pub struct RawPps {
    pub id: u64,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for RawPps {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

pub fn spawn_raw_pps(spec: &PpsSpec, rt_prio: Option<i32>, out: &Sender<Msg>) -> Result<RawPps> {
    let mut src = match spec {
        PpsSpec::Device(path) => PulseSource::Device(Pps::open(path).with_context(|| format!("opening {path}"))?),
        PpsSpec::Gpio(n) => PulseSource::Gpio(Poller::start(*n, rt_prio).with_context(|| format!("polling GPIO {n}"))?),
    };
    let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
    let stop = Arc::new(AtomicBool::new(false));
    let s = stop.clone();
    let tx = out.clone();
    let label = spec.to_string();
    let thread = std::thread::Builder::new().name("raw-pps".into()).spawn(move || {
        while !s.load(Ordering::Relaxed) {
            let res = match &mut src {
                PulseSource::Device(p) => match p.fetch() {
                    Ok(Some(t)) => Ok(Some((t, t - clock::offset_from_raw(clock::realtime)))),
                    Ok(None) => {
                        std::thread::sleep(std::time::Duration::from_millis(50));
                        Ok(None)
                    }
                    Err(e) => Err(e),
                },
                PulseSource::Gpio(g) => g
                    .recv_timeout(std::time::Duration::from_millis(100))
                    .map(|opt| opt.map(|e| (e.realtime_ns, e.raw_ns))),
            };
            match res {
                Ok(Some((t_realtime_ns, raw_ns))) => {
                    if tx.send(Msg::RawPps { id, t_realtime_ns, raw_ns }).is_err() {
                        break;
                    }
                }
                Ok(None) => {}
                Err(e) => {
                    let _ = tx.send(Msg::RawPpsEnded { id, reason: format!("PPS ({label}): {e}") });
                    break;
                }
            }
        }
    })?;
    info!("raw PPS fallback on {spec}");
    Ok(RawPps { id, stop, thread: Some(thread) })
}

/// A receiver on a serial port, an I2C bus or its own USB port. Its pulses, if any,
/// come from a /dev/pps device or a polled GPIO.
pub struct Receiver {
    pub id: u64,
    worker: Worker,
}

impl Receiver {
    pub fn send(&self, data: Vec<u8>) {
        let _ = self.worker.tx.send(data);
    }
}

/// What a session thread needs besides its session.
struct Io {
    name: String,
    id: u64,
    link: Link,
    pps: Option<PulseSource>,
    /// Board sessions: their SOF tags.
    feed: Option<Arc<Feed>>,
}

fn start(io: Io, cfg: Config, out: &Sender<Msg>, done: impl FnOnce() + Send + 'static) -> Result<Worker> {
    let stop = Arc::new(AtomicBool::new(false));
    let (tx, rx) = mpsc::channel();
    let (s, o) = (stop.clone(), out.clone());
    let thread = std::thread::Builder::new().name(format!("gnss-{}", io.name)).spawn(move || {
        let (name, id) = (io.name.clone(), io.id);
        // Clean up even on panic, or the board is never reopened.
        let reason = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run(io, cfg, &rx, &o, &s)))
            .unwrap_or_else(|_| Some("board session panicked".into()));
        done();
        if let Some(r) = reason {
            let _ = o.send(Msg::Board { serial: name, id, out: BoardOut::Ended(r) });
        }
    });
    Ok(Worker { stop, tx, thread: Some(thread.context("starting board thread")?) })
}

/// SOF tags go to `Board::feed`, everything else to `out`. The session takes
/// its feed out of `hub` when it ends.
pub fn spawn(info: BoardInfo, cfg: Config, hub: &Hub, out: &Sender<Msg>) -> Result<Board> {
    let tty = Tty::open(&info.tty, cfg.initial_baud).with_context(|| format!("opening {}", info.tty))?;
    let feed = Arc::new(Feed::new(info.serial.clone()));
    let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
    let (h, c, fd) = (hub.clone(), info.controller.clone(), feed.clone());
    let io = Io { name: info.serial.clone(), id, link: Link::Tty(tty), pps: None, feed: Some(feed.clone()) };
    let worker = start(io, cfg, out, move || {
        let mut hub = h.lock().unwrap();
        if hub.get(&c).is_some_and(|f| Arc::ptr_eq(f, &fd)) {
            hub.remove(&c);
        }
    })?;
    info!("{}: board on {} ({}), controller {}", info.serial, info.tty, info.port, info.controller);
    Ok(Board { info, id, feed, worker })
}

/// Virtual board over a TLV Unix stream socket (e.g. an `lpc4370sdr` bridged by `sdrserver`).
pub fn spawn_tlv(
    info: BoardInfo,
    stream: UnixStream,
    leftover: Vec<u8>,
    tick_hz: u32,
    platform: String,
    cfg: Config,
    hub: &Hub,
    out: &Sender<Msg>,
) -> Result<Board> {
    let feed = Arc::new(Feed::new(info.serial.clone()));
    let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
    let (h, c, fd) = (hub.clone(), info.controller.clone(), feed.clone());
    let cfg = Config {
        tlv: true,
        initial_tick_hz: tick_hz,
        platform: Some(platform),
        firmware: super::session::FirmwareSet::default(),
        ..cfg
    };
    let stop = Arc::new(AtomicBool::new(false));
    let (tx, rx) = mpsc::channel();
    let (s, o) = (stop.clone(), out.clone());
    let name = info.serial.clone();
    let feed_for_thread = feed.clone();
    let thread = std::thread::Builder::new().name(format!("gnss-{name}")).spawn(move || {
        let reason = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            run_tlv(&name, id, stream, leftover, feed_for_thread, cfg, &rx, &o, &s)
        }))
        .unwrap_or_else(|_| Some("virtual board session panicked".into()));
        {
            let mut hub = h.lock().unwrap();
            if hub.get(&c).is_some_and(|f| Arc::ptr_eq(f, &fd)) {
                hub.remove(&c);
            }
        }
        if let Some(r) = reason {
            let _ = o.send(Msg::Board { serial: name, id, out: BoardOut::Ended(r) });
        }
    });
    let worker = Worker { stop, tx, thread: Some(thread.context("starting virtual board thread")?) };
    info!("{}: virtual board on {} ({}), controller {}", info.serial, info.tty, info.port, info.controller);
    Ok(Board { info, id, feed, worker })
}

/// Non-blocking Unix stream implementing `Port` via `sofd` -> client TLV frames.
struct TlvPort {
    stream: UnixStream,
    err: Option<io::Error>,
}

impl TlvPort {
    fn read(&mut self, buf: &mut [u8], timeout_ms: i32) -> io::Result<usize> {
        if let Some(e) = self.err.take() {
            return Err(e);
        }
        let mut p = libc::pollfd { fd: self.stream.as_raw_fd(), events: libc::POLLIN, revents: 0 };
        // SAFETY: one valid pollfd.
        if unsafe { libc::poll(&mut p, 1, timeout_ms) } < 0 {
            let e = io::Error::last_os_error();
            return if e.kind() == io::ErrorKind::Interrupted { Ok(0) } else { Err(e) };
        }
        if p.revents & (libc::POLLERR | libc::POLLNVAL) != 0 {
            return Err(io::Error::new(io::ErrorKind::BrokenPipe, "socket disconnected"));
        }
        if p.revents & libc::POLLIN == 0 {
            if p.revents & libc::POLLHUP != 0 {
                return Err(io::Error::new(io::ErrorKind::BrokenPipe, "socket closed"));
            }
            return Ok(0);
        }
        // SAFETY: buf is valid for buf.len() bytes.
        let n = unsafe { libc::read(self.stream.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
        if n == 0 {
            return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "socket closed"));
        }
        if n < 0 {
            let e = io::Error::last_os_error();
            return if e.kind() == io::ErrorKind::WouldBlock { Ok(0) } else { Err(e) };
        }
        Ok(n as usize)
    }

    fn try_write_raw(&mut self, mut data: &[u8]) -> io::Result<()> {
        while !data.is_empty() {
            // SAFETY: data is valid for data.len() bytes.
            let n = unsafe { libc::write(self.stream.as_raw_fd(), data.as_ptr().cast(), data.len()) };
            if n >= 0 {
                data = &data[n as usize..];
                continue;
            }
            let e = io::Error::last_os_error();
            if e.kind() != io::ErrorKind::WouldBlock {
                return Err(e);
            }
            let mut p = libc::pollfd { fd: self.stream.as_raw_fd(), events: libc::POLLOUT, revents: 0 };
            // SAFETY: one valid pollfd.
            if unsafe { libc::poll(&mut p, 1, 1000) } == 0 {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "write to virtual board timed out"));
            }
        }
        Ok(())
    }

    fn send_tlv(&mut self, tag: u8, payload: &[u8]) {
        if self.err.is_some() {
            return;
        }
        let mut rest = payload;
        loop {
            let chunk = rest.len().min(tlv::MAX_PAYLOAD);
            let wire = tlv::encode(tag, &rest[..chunk]);
            if let Err(e) = self.try_write_raw(&wire) {
                self.err = Some(e);
                return;
            }
            rest = &rest[chunk..];
            if rest.is_empty() {
                break;
            }
        }
    }
    fn send_pps_time(&mut self, tick: u64, utc_ns: i64, user_data: &[u8]) {
        if self.err.is_some() {
            return;
        }
        let wire = tlv::encode_pps_time(tick, utc_ns, user_data);
        if let Err(e) = self.try_write_raw(&wire) {
            self.err = Some(e);
        }
    }
}

impl Port for TlvPort {
    fn write(&mut self, data: &[u8]) {
        if !data.is_empty() {
            self.send_tlv(tlv::TAG_UART_TX, data);
        }
    }

    fn set_baud(&mut self, baud: u32) {
        self.send_tlv(tlv::TAG_SET_BAUD, &baud.to_le_bytes());
    }

    fn set_div(&mut self, div: u32) {
        self.send_tlv(tlv::TAG_SET_DIV, &div.to_le_bytes());
    }
}

#[allow(clippy::too_many_arguments)]
fn run_tlv(
    name: &str,
    id: u64,
    stream: UnixStream,
    leftover: Vec<u8>,
    feed: Arc<Feed>,
    cfg: Config,
    tx: &mpsc::Receiver<Vec<u8>>,
    out: &Sender<Msg>,
    stop: &AtomicBool,
) -> Option<String> {
    let now = clock::raw();
    let mut session = Session::new(cfg, String::new(), now);
    let mut port = TlvPort { stream, err: None };
    let mut dec = tlv::Decoder::new();
    let mut buf = [0u8; 4096];
    let mut o = Output::default();
    let send = |m: BoardOut| out.send(Msg::Board { serial: name.to_string(), id, out: m }).is_ok();

    let mut pending = leftover;
    while !stop.load(Ordering::Relaxed) {
        let frames = if !pending.is_empty() {
            let chunk = std::mem::take(&mut pending);
            match dec.push(&chunk) {
                Ok(f) => f,
                Err(e) => return Some(format!("TLV decode: {e}")),
            }
        } else {
            match port.read(&mut buf, POLL_MS) {
                Ok(0) => Vec::new(),
                Ok(n) => match dec.push(&buf[..n]) {
                    Ok(f) => f,
                    Err(e) => return Some(format!("TLV decode: {e}")),
                },
                Err(e) => return Some(e.to_string()),
            }
        };
        let now = clock::raw();
        for frame in frames {
            match frame {
                InFrame::Hello(_) => {}
                InFrame::UartRx(data) => session.on_bytes(&data, now, &mut port, &mut o),
                InFrame::Pps { tick, rx_idle_ms, user_data } => {
                    session.on_pulse_with_data(tick, rx_idle_ms, user_data, now, &mut o)
                }
                InFrame::Sof { tick, frame } => session.on_sof(tick, frame, now),
                InFrame::TickRate(hz) => session.on_tick_rate(hz),
            }
        }
        while let Ok(data) = tx.try_recv() {
            if session.accepts_tx() {
                port.write(&data);
            }
        }
        session.on_tick(now, &mut port, &mut o);
        for t in o.tags.drain(..) {
            feed.push(t);
        }
        for (tick, utc_ns, user_data) in o.pps_times.drain(..) {
            port.send_pps_time(tick, utc_ns, &user_data);
        }
        for ev in o.events.drain(..) {
            let m = if ev["event"] == "gnss_status" {
                let lock = if ev["locked"] == true { " locked" } else { "" };
                let msg = ev.get("message").map_or(String::new(), |m| format!(" {m}"));
                info!("{name}: {}{lock}{msg}", ev["state"]);
                BoardOut::Status(ev)
            } else if ev["event"] == "gnss_cal" {
                BoardOut::Cal(ev)
            } else if ev["event"] == "gnss_fix" {
                BoardOut::Fix(ev)
            } else {
                BoardOut::Pps(ev)
            };
            if !send(m) {
                return None;
            }
        }
        for (kind, f) in o.frames.drain(..) {
            if !send(BoardOut::Frame(kind, f)) {
                return None;
            }
        }
    }
    None
}

/// `rt_prio` is for the GPIO poller.
pub fn spawn_receiver(name: &str, wire: &Wire, pps: Option<&PpsSpec>, rt_prio: Option<i32>, cfg: Config, out: &Sender<Msg>) -> Result<Receiver> {
    let link = match wire {
        Wire::Tty(tty) => Link::Tty(Tty::open(tty, cfg.initial_baud).with_context(|| format!("opening {tty}"))?),
        Wire::I2c { bus, addr, max_transfer } => {
            Link::I2c(I2c::open(bus, *addr, *max_transfer).with_context(|| format!("opening {wire}"))?)
        }
    };
    let p = match pps {
        Some(PpsSpec::Device(path)) => Some(PulseSource::Device(Pps::open(path).with_context(|| format!("opening {path}"))?)),
        Some(PpsSpec::Gpio(n)) => Some(PulseSource::Gpio(Poller::start(*n, rt_prio).with_context(|| format!("polling GPIO {n}"))?)),
        None => None,
    };
    let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
    let io = Io { name: name.into(), id, link, pps: p, feed: None };
    let timing = match (pps, cfg.serial_delay_ns) {
        (Some(p), _) => format!("pulses from {p}"),
        (None, Some(d)) => format!("no pulses, epochs dated by their output ({} ms delay)", d / 1_000_000),
        (None, None) => "no pulses, data only".into(),
    };
    let i2c = matches!(wire, Wire::I2c { .. });
    let worker = start(io, Config { plain: true, pps: pps.is_some(), i2c, ..cfg }, out, || {})?;
    info!("{name}: receiver on {wire}, {timing}");
    Ok(Receiver { id, worker })
}

/// Bytes read this soon after a pulse may have arrived before it.
const PULSE_GUARD_NS: Ns = MIN_IDLE_MS as Ns * 1_000_000;

/// Orders kernel PPS edges against the bytes read from the receiver.
struct Pulses {
    /// CLOCK_REALTIME of the last read that returned bytes.
    last_rx: Ns,
    /// Recent pulses: raw tick and CLOCK_REALTIME.
    recent: VecDeque<(u64, Ns)>,
}

impl Pulses {
    /// Raw tick and line idle time of a pulse at realtime `t` (raw `raw` if read
    /// directly), given whether the bytes of this read are already counted.
    fn pulse(&mut self, t: Ns, raw: Option<Ns>, read_at: Ns, bytes_before: bool, n: usize) -> (u64, u32) {
        let idle = if !bytes_before && n > 0 && read_at - t < PULSE_GUARD_NS { 0 } else { t - self.last_rx };
        let tick = raw.unwrap_or_else(|| t - clock::offset_from_raw(clock::realtime)) as u64;
        if self.recent.len() == 4 {
            self.recent.pop_front();
        }
        self.recent.push_back((tick, t));
        (tick, (idle.max(0) / 1_000_000).min(u32::MAX as Ns) as u32)
    }

    fn realtime_of(&self, tick: u64) -> Option<Ns> {
        self.recent.iter().find(|p| p.0 == tick).map(|p| p.1)
    }
}

/// Runs the session until stopped (None) or the device fails (Some(reason)).
fn run(mut io: Io, cfg: Config, tx: &mpsc::Receiver<Vec<u8>>, out: &Sender<Msg>, stop: &AtomicBool) -> Option<String> {
    let now = clock::raw();
    let nonce = format!("sofd{:08x}", (now as u64 ^ std::process::id() as u64) as u32);
    let mut session = Session::new(cfg, nonce, now);
    let mut buf = [0u8; 4096];
    let mut o = Output::default();
    let mut pulses = Pulses { last_rx: clock::realtime(), recent: VecDeque::new() };
    let send = |m: BoardOut| out.send(Msg::Board { serial: io.name.clone(), id: io.id, out: m }).is_ok();
    while !stop.load(Ordering::Relaxed) {
        let n = match io.link.read(&mut buf) {
            Ok(n) => n,
            Err(e) => return Some(e.to_string()),
        };
        let (now, read_at) = (clock::raw(), clock::realtime());
        let edge = match io.pps.as_mut().map(|p| p.fetch()) {
            Some(Err(e)) => return Some(format!("PPS: {e}")),
            Some(Ok(t)) => t,
            None => None,
        };
        // An edge after this read: its bytes came first.
        let bytes_first = edge.is_none_or(|(t, _)| t >= read_at);
        if bytes_first && n > 0 {
            session.on_bytes(&buf[..n], now, io.link.port(), &mut o);
        }
        if let Some((t, raw)) = edge {
            let (tick, idle) = pulses.pulse(t, raw, read_at, bytes_first, n);
            session.on_pulse(tick, idle, now, &mut o);
        }
        if !bytes_first && n > 0 {
            session.on_bytes(&buf[..n], now, io.link.port(), &mut o);
        }
        if n > 0 {
            pulses.last_rx = read_at;
        }
        while let Ok(data) = tx.try_recv() {
            if session.accepts_tx() {
                io.link.port().write(&data);
            }
        }
        session.on_tick(now, io.link.port(), &mut o);
        for t in o.tags.drain(..) {
            if let Some(f) = &io.feed {
                f.push(t);
            }
        }
        for mut ev in o.events.drain(..) {
            let m = if ev["event"] == "gnss_status" {
                let lock = if ev["locked"] == true { " locked" } else { "" };
                let msg = ev.get("message").map_or(String::new(), |m| format!(" {m}"));
                info!("{}: {}{lock}{msg}", io.name, ev["state"]);
                BoardOut::Status(ev)
            } else if ev["event"] == "gnss_cal" {
                BoardOut::Cal(ev)
            } else if ev["event"] == "gnss_fix" {
                BoardOut::Fix(ev)
            } else {
                if io.pps.is_some() {
                    let t = ev["tick"].as_u64().and_then(|t| pulses.realtime_of(t));
                    ev["t_realtime_ns"] = json!(t);
                } else if ev["source"] == "serial" {
                    // The session dated it on the raw clock.
                    let t = ev["tick"].as_i64().map(|t| t + clock::offset_from_raw(clock::realtime));
                    ev["t_realtime_ns"] = json!(t);
                }
                BoardOut::Pps(ev)
            };
            if !send(m) {
                return None;
            }
        }
        for (kind, f) in o.frames.drain(..) {
            if !send(BoardOut::Frame(kind, f)) {
                return None;
            }
        }
        // Close the port before the device restarts (OTA,OK, START, BOOT): transfers
        // cancelled when it drops off the bus can lock up the Raspberry Pi's dwc_otg.
        if session.restarting() {
            return Some("device restarting".into());
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The receiver's side of the bus: an output stream and what was written.
    #[derive(Default)]
    struct FakeBus {
        stream: VecDeque<u8>,
        written: Vec<Vec<u8>>,
        reg: u8,
        /// Transfers that fail before one works.
        fail: u32,
        largest: usize,
    }

    impl Bus for FakeBus {
        fn transfer(&mut self, write: &[u8], read: &mut [u8]) -> io::Result<()> {
            if self.fail > 0 {
                self.fail -= 1;
                return Err(io::Error::from_raw_os_error(libc::EREMOTEIO));
            }
            self.largest = self.largest.max(write.len()).max(read.len());
            match write {
                [] => {}
                [reg] => self.reg = *reg,
                data => self.written.push(data.to_vec()),
            }
            for b in read {
                *b = match self.reg {
                    REG_AVAILABLE => (self.stream.len() >> 8) as u8,
                    0xFE => self.stream.len() as u8,
                    _ => self.stream.pop_front().unwrap_or(0xFF),
                };
                self.reg = self.reg.saturating_add(1);
            }
            Ok(())
        }
    }

    fn fake_i2c(max: usize) -> I2c<FakeBus> {
        I2c { bus: FakeBus::default(), max, fails: 0, err: None }
    }

    #[test]
    fn i2c_reads_what_is_waiting_in_small_transfers() {
        let mut i = fake_i2c(16);
        let mut buf = [0u8; 4096];
        assert_eq!(i.read(&mut buf).unwrap(), 0);
        let data: Vec<u8> = (0..600).map(|n| n as u8).collect();
        i.bus.stream.extend(&data);
        let mut got: Vec<u8> = vec![];
        while got.len() < data.len() {
            let n = i.read(&mut buf).unwrap();
            assert!(n > 0 && n <= I2C_READ_BYTES);
            got.extend(&buf[..n]);
        }
        assert_eq!(got, data);
        assert_eq!(i.bus.largest, 16);
        // Nothing waiting: no filler bytes are taken for data.
        assert_eq!(i.read(&mut buf).unwrap(), 0);
    }

    #[test]
    fn i2c_writes_never_end_in_a_single_byte() {
        for len in 2..70 {
            let mut i = fake_i2c(16);
            let data: Vec<u8> = (0..len).map(|n| n as u8).collect();
            i.write(&data);
            assert!(i.err.is_none());
            assert!(i.bus.written.iter().all(|w| (2..=16).contains(&w.len())), "{len}: {:?}", i.bus.written);
            assert_eq!(i.bus.written.concat(), data);
        }
        // 17 bytes: 15 and 2, not 16 and 1.
        let mut i = fake_i2c(16);
        i.write(&[0; 17]);
        assert_eq!(i.bus.written.iter().map(Vec::len).collect::<Vec<_>>(), [15, 2]);
        // A single byte would only move the read register.
        i.write(&[0xB5]);
        assert_eq!(i.bus.written.len(), 2);
    }

    #[test]
    fn i2c_rides_out_a_busy_receiver() {
        let mut i = fake_i2c(16);
        let mut buf = [0u8; 64];
        i.bus.stream.extend([1, 2, 3]);
        i.bus.fail = 5;
        let mut polls = 0;
        while i.read(&mut buf).unwrap() == 0 {
            polls += 1;
        }
        assert_eq!((polls, &buf[..3]), (5, &[1, 2, 3][..]));
        // A write is tried again, and a receiver that stays away ends the session.
        i.bus.fail = 2;
        i.write(&[1, 2, 3, 4]);
        assert!(i.err.is_none() && i.bus.written == [[1, 2, 3, 4]]);
        i.bus.fail = u32::MAX;
        assert!((0..=I2C_MAX_FAILS).any(|_| i.read(&mut buf).is_err()));
    }

    #[test]
    fn pulse_idle_time() {
        let ms = 1_000_000;
        let mut p = Pulses { last_rx: 1000 * ms, recent: VecDeque::new() };
        // Edge after the read: idle since the last bytes.
        assert_eq!(p.pulse(1700 * ms, None, 1690 * ms, true, 0).1, 700);
        // Bytes read just after the edge may have come before it.
        assert_eq!(p.pulse(2700 * ms, None, 2705 * ms, false, 20).1, 0);
        // Read well after the edge: the bytes came later.
        let (tick, idle) = p.pulse(3700 * ms, None, 3750 * ms, false, 20);
        assert_eq!(idle, 2700);
        assert_eq!(p.realtime_of(tick), Some(3700 * ms));
        // A polled edge brings its raw time.
        assert_eq!(p.pulse(4700 * ms, Some(42), 4690 * ms, true, 0).0, 42);
    }

    #[test]
    fn tlv_sends_pps_time_on_accepted_pulse() {
        use std::io::{Read, Write};
        use std::time::{Duration, Instant};

        let (mut client, server) = UnixStream::pair().unwrap();
        server.set_nonblocking(true).unwrap();
        client.set_read_timeout(Some(Duration::from_millis(50))).unwrap();

        let (tx, _rx) = mpsc::channel();
        let hub = Hub::default();
        let info = BoardInfo {
            serial: "test-tlv".into(),
            tty: "unix:1-1.3".into(),
            controller: "sim0".into(),
            port: "1-1.3".into(),
        };
        let tick_hz = 1_000_000u32;
        let _board = spawn_tlv(info, server, Vec::new(), tick_hz, "lpc4370sdr".into(), Config::default(), &hub, &tx).unwrap();

        let mut send_nav_and_tp = |week: u16, tow_s: u32, qerr_ps: i32, tick: u64, cookie: &[u8]| {
            let mut status = [0u8; 16];
            status[4] = 3; // 3D fix
            status[5] = 1; // gpsFixOk
            let nav = crate::gnss::ubx::frame(crate::gnss::ubx::NAV_STATUS, &status);
            let mut tp = [0u8; 16];
            tp[0..4].copy_from_slice(&(tow_s * 1000).to_le_bytes());
            tp[8..12].copy_from_slice(&qerr_ps.to_le_bytes());
            tp[12..14].copy_from_slice(&week.to_le_bytes());
            tp[14] = 0x03; // UTC timebase + UTC available
            let tim_tp = crate::gnss::ubx::frame(crate::gnss::ubx::TIM_TP, &tp);
            let mut wire = tlv::encode(tlv::TAG_UART_RX, &nav);
            wire.extend(tlv::encode(tlv::TAG_UART_RX, &tim_tp));
            let mut pps = Vec::with_capacity(12 + cookie.len());
            pps.extend_from_slice(&tick.to_le_bytes());
            pps.extend_from_slice(&200u32.to_le_bytes());
            pps.extend_from_slice(cookie);
            wire.extend(tlv::encode(tlv::TAG_PPS, &pps));
            client.write_all(&wire).unwrap();
        };

        // Pulse 1 seeds prev; Pulse 2 is accepted and echoes TAG_PPS_TIME + opaque user_data.
        let week = 2437u16;
        let tow0 = 345_600u32;
        send_nav_and_tp(week, tow0, 0, 1_000_000, b"pulse-1");
        send_nav_and_tp(week, tow0 + 1, -3_000, 2_000_000, b"pulse-2-user-data");

        let expected_utc = ((week as i64) * 604_800 + (tow0 as i64 + 1) + 315_964_800) * 1_000_000_000 + 3;
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut rx_buf = Vec::new();
        let mut tmp = [0u8; 512];
        let mut got = None;
        while Instant::now() < deadline && got.is_none() {
            match client.read(&mut tmp) {
                Ok(n) if n > 0 => rx_buf.extend_from_slice(&tmp[..n]),
                _ => {}
            }
            while rx_buf.len() >= tlv::HEADER_LEN {
                let tag = rx_buf[0];
                let len = u16::from_le_bytes([rx_buf[2], rx_buf[3]]) as usize;
                if rx_buf.len() < tlv::HEADER_LEN + len {
                    break;
                }
                let payload = rx_buf[tlv::HEADER_LEN..tlv::HEADER_LEN + len].to_vec();
                rx_buf.drain(..tlv::HEADER_LEN + len);
                if tag == tlv::TAG_PPS_TIME {
                    assert!(payload.len() >= 16);
                    let tick = u64::from_le_bytes(payload[0..8].try_into().unwrap());
                    let utc = i64::from_le_bytes(payload[8..16].try_into().unwrap());
                    got = Some((tick, utc, payload[16..].to_vec()));
                }
            }
        }
        assert_eq!(got, Some((2_000_000, expected_utc, b"pulse-2-user-data".to_vec())));
    }
}
