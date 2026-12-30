//! A PPS on a GPIO (Raspberry Pi BCM283x/BCM2711 or Xilinx Zynq-7000 PS7),
//! timed by polling the level register around each expected edge, as the
//! sampler times the frame counter. The kernel's PPS timestamp comes from its
//! interrupt, 4 to 20 us late. Polling brackets the edge to ~0.2 us on Pi 4
//! (~2 us on Zynq-7000) at <0.05 % of a core.

use crate::clock::{self, Ns};
use crate::mmio::Mmio;
use log::{debug, warn};
use std::ffi::CString;
use std::io;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;
use std::thread::JoinHandle;

const GPLEV0: usize = 0x34 / 4;
const ZYNQ_GPIO_BASE: u64 = 0xE000_A000;
const ZYNQ_GPIO_LEN: usize = 0x1000;
const ZYNQ_DATA_RO: [usize; 4] = [0x60, 0x64, 0x68, 0x6C];
/// The edge is looked for this far either side of its prediction.
const WINDOW_NS: Ns = 300_000;
/// Cap on the widened spin window right after coarse search catches an edge.
const MAX_FIRST_WINDOW_NS: Ns = 5_000_000;
/// Misses in a row before searching the whole second again.
const MAX_MISSES: u32 = 3;
/// Between reads while coarsely searching for the first edge (under SCHED_OTHER).
/// 2 ms catches any PPS pulse >= 4 ms while keeping idle CPU ~3% even on a
/// 150 MHz Cortex-A9 when no PPS signal is connected.
const SEARCH_STEP_NS: i64 = 2_000_000;
/// SCHED_FIFO priority without `sampler.rt_prio`.
const DEFAULT_PRIO: i32 = 60;

/// A rising edge: raw and realtime clock in the middle of the reads around it.
#[derive(Debug, Clone, Copy)]
pub struct Edge {
    pub raw_ns: Ns,
    pub realtime_ns: Ns,
}

enum Regs {
    /// Raspberry Pi BCM283x/BCM2711 via `/dev/gpiomem` (pins 0..=53).
    Bcm(*mut u32),
    /// Xilinx Zynq-7000 PS7 GPIO via `/dev/mem` at 0xE000A000 (MIO 0..=53, EMIO 54..=117).
    Zynq(Mmio),
}

// SAFETY: both variants hold read-only mappings that live as long as the enum.
unsafe impl Send for Regs {}

fn is_zynq7000() -> bool {
    std::fs::read("/sys/firmware/devicetree/base/compatible")
        .map(|b| b.split(|&c| c == 0).any(|s| s == b"xlnx,zynq-7000"))
        .unwrap_or(false)
}

impl Regs {
    fn open(pin: u8) -> io::Result<Self> {
        let path = CString::new("/dev/gpiomem").unwrap();
        // SAFETY: valid C string; the fd is closed after mapping.
        let fd = unsafe { libc::open(path.as_ptr(), libc::O_RDONLY | libc::O_SYNC | libc::O_CLOEXEC) };
        if fd >= 0 {
            if pin > 53 {
                // SAFETY: fd is ours.
                unsafe { libc::close(fd) };
                return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("BCM GPIO {pin} does not exist (0..=53)")));
            }
            // SAFETY: maps the 4 KB GPIO block read only; checked below.
            let p = unsafe { libc::mmap(std::ptr::null_mut(), 4096, libc::PROT_READ, libc::MAP_SHARED, fd, 0) };
            // SAFETY: fd is ours.
            unsafe { libc::close(fd) };
            if p == libc::MAP_FAILED {
                return Err(io::Error::last_os_error());
            }
            return Ok(Self::Bcm(p.cast()));
        }
        let gpiomem_err = io::Error::last_os_error();
        if is_zynq7000() {
            if pin > 117 {
                return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("Zynq GPIO {pin} does not exist (0..=117)")));
            }
            let mmio = Mmio::map(Path::new("/dev/mem"), ZYNQ_GPIO_BASE, ZYNQ_GPIO_LEN)
                .map_err(|e| io::Error::other(format!("{e:#}")))?;
            return Ok(Self::Zynq(mmio));
        }
        Err(gpiomem_err)
    }

    fn level(&self, pin: u8) -> bool {
        match self {
            Self::Bcm(base) => {
                // SAFETY: GPLEV0/1 lie inside the mapped block.
                let v = unsafe { std::ptr::read_volatile(base.add(GPLEV0 + pin as usize / 32)) };
                v & (1 << (pin % 32)) != 0
            }
            Self::Zynq(mmio) => {
                let (bank, bit) = zynq_bank_bit(pin);
                (mmio.read32(ZYNQ_DATA_RO[bank]) >> bit) & 1 != 0
            }
        }
    }
}

/// Maps Linux gpio0 pin number on Zynq-7000 to (DATA_x_RO bank, bit):
/// Bank 0: MIO 0..=31, Bank 1: MIO 32..=53, Bank 2: EMIO 54..=85, Bank 3: EMIO 86..=117.
fn zynq_bank_bit(pin: u8) -> (usize, u8) {
    if pin < 32 {
        (0, pin)
    } else if pin < 54 {
        (1, pin - 32)
    } else if pin < 86 {
        (2, pin - 54)
    } else {
        (3, pin - 86)
    }
}

impl Drop for Regs {
    fn drop(&mut self) {
        if let Self::Bcm(base) = self {
            // SAFETY: unmaps what open() mapped.
            unsafe { libc::munmap((*base).cast(), 4096) };
        }
    }
}

pub struct Poller {
    edges: Receiver<Edge>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Poller {
    pub fn start(pin: u8, rt_prio: Option<i32>) -> io::Result<Self> {
        if pin > 117 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("GPIO {pin} does not exist")));
        }
        let regs = Regs::open(pin)?;
        let (tx, rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let s = stop.clone();
        let prio = rt_prio.unwrap_or(DEFAULT_PRIO);
        let thread = std::thread::Builder::new().name(format!("pps-gpio{pin}")).spawn(move || run(&regs, pin, prio, &tx, &s))?;
        Ok(Self { edges: rx, stop, thread: Some(thread) })
    }

    /// The next edge since the last call, if any.
    pub fn fetch(&mut self) -> io::Result<Option<Edge>> {
        match self.edges.try_recv() {
            Ok(e) => Ok(Some(e)),
            Err(mpsc::TryRecvError::Empty) => Ok(None),
            Err(mpsc::TryRecvError::Disconnected) => Err(io::Error::other("GPIO poller ended")),
        }
    }

    /// Waits up to `timeout` for the next edge.
    pub fn recv_timeout(&mut self, timeout: std::time::Duration) -> io::Result<Option<Edge>> {
        match self.edges.recv_timeout(timeout) {
            Ok(e) => Ok(Some(e)),
            Err(mpsc::RecvTimeoutError::Timeout) => Ok(None),
            Err(mpsc::RecvTimeoutError::Disconnected) => Err(io::Error::other("GPIO poller ended")),
        }
    }
}

impl Drop for Poller {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Away from CPU 0, which takes the GPIO interrupt (pps-gpio on the same pin
/// stalls a poller there for 5 us right at the edge).
fn pin_to_last_cpu() {
    // SAFETY: cpu_set_t is plain data; the calls only read and write it.
    unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        if libc::sched_getaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &mut set) != 0 {
            return;
        }
        let Some(last) = (0..libc::CPU_SETSIZE as usize).rev().find(|&c| libc::CPU_ISSET(c, &set)) else { return };
        if last == 0 {
            return;
        }
        libc::CPU_ZERO(&mut set);
        libc::CPU_SET(last, &mut set);
        libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set);
    }
}

fn sleep_until_raw(raw: Ns) {
    let mono = raw + clock::offset_from_raw(clock::mono);
    clock::sleep_until_mono(mono);
}

fn run(regs: &Regs, pin: u8, prio: i32, out: &Sender<Edge>, stop: &AtomicBool) {
    // Probe SCHED_FIFO capability once so any warning is logged at startup,
    // then immediately drop back to SCHED_OTHER while searching so an absent
    // PPS signal can never starve kernel workers on the pinned CPU.
    let has_fifo = match crate::sampler::set_fifo(prio) {
        Ok(()) => {
            let _ = crate::sampler::set_other();
            true
        }
        Err(e) => {
            warn!("pps gpio{pin}: no SCHED_FIFO priority {prio} ({e}); edges may be lost to preemption");
            false
        }
    };
    pin_to_last_cpu();
    let mut in_fifo = false;
    let mut predicted: Option<Ns> = None;
    let mut window_ns = WINDOW_NS;
    let mut misses = 0;
    let mut ticks = clock::Ticks::new();
    let mut min_read = u64::MAX;
    while !stop.load(Ordering::Relaxed) {
        let Some(p) = predicted else {
            if in_fifo {
                let _ = crate::sampler::set_other();
                in_fifo = false;
            }
            // Coarse search under SCHED_OTHER: predicts the next edge (not reported).
            if let Some((mid_ns, half_err_ns)) = search(regs, pin, stop) {
                predicted = Some(mid_ns + 1_000_000_000);
                window_ns = (WINDOW_NS + half_err_ns).min(MAX_FIRST_WINDOW_NS);
            }
            continue;
        };
        if has_fifo && !in_fifo && crate::sampler::set_fifo(prio).is_ok() {
            in_fifo = true;
        }
        sleep_until_raw(p - window_ns);
        ticks.calibrate();
        let edge = spin(regs, pin, p + window_ns, &ticks, &mut min_read);
        match edge {
            Some(e) => {
                misses = 0;
                window_ns = WINDOW_NS;
                predicted = Some(e.raw_ns + 1_000_000_000);
                if out.send(e).is_err() {
                    return;
                }
            }
            None => {
                misses += 1;
                window_ns = WINDOW_NS;
                predicted = match predicted {
                    Some(p) if misses < MAX_MISSES => Some(p + 1_000_000_000),
                    _ => None,
                };
            }
        }
    }
}

/// Reads every SEARCH_STEP_NS for up to 1.5 s under SCHED_OTHER.
/// Returns `(mid_raw_ns, half_err_ns)` bracketing the first rising edge.
fn search(regs: &Regs, pin: u8, stop: &AtomicBool) -> Option<(Ns, Ns)> {
    let start = clock::raw();
    let end = start + 1_500_000_000;
    let mono_off = clock::offset_from_raw(clock::mono);
    let mut was_high = true;
    let mut prev_t = start;
    while !stop.load(Ordering::Relaxed) {
        let t = clock::raw();
        if t >= end {
            break;
        }
        let high = regs.level(pin);
        if high && !was_high {
            let dt = (t - prev_t).clamp(0, MAX_FIRST_WINDOW_NS);
            return Some((prev_t + dt / 2, dt / 2));
        }
        was_high = high;
        prev_t = t;
        clock::sleep_until_mono(clock::raw() + mono_off + SEARCH_STEP_NS);
    }
    None
}

/// Polls until a low-to-high step or `end`. The edge lies between the counter
/// read before the last low read and the one after the first high read.
fn spin(regs: &Regs, pin: u8, end: Ns, ticks: &clock::Ticks, min_read: &mut u64) -> Option<Edge> {
    let end = ticks.of_raw(end);
    let mut last_low = ticks.read();
    if regs.level(pin) {
        debug!("pps gpio{pin}: high at the window start");
        return None;
    }
    let slack = ticks.of_ns(1000);
    loop {
        let c0 = ticks.read();
        let high = regs.level(pin);
        let c1 = ticks.read();
        *min_read = (*min_read).min(c1 - c0);
        if high {
            if !ticks.is_valid() {
                debug!("pps gpio{pin}: counter rate changed during spin");
                return None;
            }
            let width = c1 - last_low;
            // Much longer than two reads: preempted in between, the edge is anywhere in there.
            if width > 4 * *min_read + slack {
                debug!("pps gpio{pin}: edge bracket {} ns, preempted", ticks.ns(width));
                return None;
            }
            let raw_ns = ticks.raw(last_low + width / 2);
            return Some(Edge { raw_ns, realtime_ns: raw_ns + clock::offset_from_raw(clock::realtime) });
        }
        last_low = c0;
        if c1 > end {
            debug!("pps gpio{pin}: no edge in the window");
            return None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zynq_pin_mapping() {
        assert_eq!(zynq_bank_bit(0), (0, 0));
        assert_eq!(zynq_bank_bit(31), (0, 31));
        assert_eq!(zynq_bank_bit(32), (1, 0));
        assert_eq!(zynq_bank_bit(53), (1, 21));
        assert_eq!(zynq_bank_bit(54), (2, 0));
        assert_eq!(zynq_bank_bit(84), (2, 30)); // EMIO 30 (LibreSDR / Fishball7020 1PPS)
        assert_eq!(zynq_bank_bit(85), (2, 31));
        assert_eq!(zynq_bank_bit(86), (3, 0));
        assert_eq!(zynq_bank_bit(117), (3, 31));
    }
}
