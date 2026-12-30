//! Host clocks. Timing uses CLOCK_MONOTONIC_RAW because NTP never slews it.

pub type Ns = i64;

#[inline]
fn gettime(clk: libc::clockid_t) -> Ns {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: valid out pointer; the clock ids used are always supported on Linux.
    unsafe { libc::clock_gettime(clk, &mut ts) };
    ts.tv_sec as Ns * 1_000_000_000 + ts.tv_nsec as Ns
}

#[inline]
pub fn raw() -> Ns {
    gettime(libc::CLOCK_MONOTONIC_RAW)
}

#[inline]
pub fn mono() -> Ns {
    gettime(libc::CLOCK_MONOTONIC)
}

#[inline]
pub fn realtime() -> Ns {
    gettime(libc::CLOCK_REALTIME)
}

/// `other - raw`, from the tightest of a few raw/other/raw reads.
pub fn offset_from_raw(other: fn() -> Ns) -> Ns {
    let mut best = (Ns::MAX, 0);
    for _ in 0..5 {
        let a = raw();
        let o = other();
        let b = raw();
        if b - a < best.0 {
            best = (b - a, o - (a + (b - a) / 2));
        }
    }
    best.1
}

/// CLOCK_REALTIME discipline state from adjtimex.
#[derive(Debug, Clone, serde::Serialize)]
pub struct RealtimeSync {
    /// STA_UNSYNC clear. chrony only clears it with `rtcsync`.
    pub kernel_synced: bool,
    /// Kernel frequency correction.
    pub freq_ppm: f64,
    /// Realtime rate vs. the raw clock (freq + tick); phase slews add up to `MAX_PHASE_SLEW_PPM`.
    pub slew_ppm: f64,
    pub est_error_ns: i64,
    pub max_error_ns: i64,
}

/// Fastest phase slew of the kernel PLL and adjtime().
pub const MAX_PHASE_SLEW_PPM: f64 = 500.0;

pub fn realtime_sync() -> Option<RealtimeSync> {
    // SAFETY: timex is plain data; modes = 0 makes adjtimex read-only.
    let mut tx: libc::timex = unsafe { std::mem::zeroed() };
    let state = unsafe { libc::adjtimex(&mut tx) };
    if state < 0 {
        return None;
    }
    Some(RealtimeSync {
        kernel_synced: state != libc::TIME_ERROR && tx.status & libc::STA_UNSYNC == 0,
        freq_ppm: tx.freq as f64 / 65536.0,
        // tick is µs per 10 ms tick, nominally 10000.
        slew_ppm: tx.freq as f64 / 65536.0 + (tx.tick as f64 - 10_000.0) * 100.0,
        est_error_ns: tx.esterror as i64 * 1000,
        max_error_ns: tx.maxerror as i64 * 1000,
    })
}

pub fn sleep_until_mono(t: Ns) {
    let ts = libc::timespec {
        tv_sec: (t / 1_000_000_000) as _,
        tv_nsec: (t % 1_000_000_000) as _,
    };
    loop {
        // SAFETY: valid timespec; remaining-time pointer may be null with TIMER_ABSTIME.
        let r = unsafe {
            libc::clock_nanosleep(libc::CLOCK_MONOTONIC, libc::TIMER_ABSTIME, &ts, std::ptr::null_mut())
        };
        if r != libc::EINTR {
            break;
        }
    }
}

/// Fast timestamps on CLOCK_MONOTONIC_RAW's scale, for bracketing register reads.
/// On aarch64: the ARM generic timer (`CNTVCT_EL0`, ~20 ns/read).
/// On 32-bit ARM Zynq-7000: the Cortex-A9 Global Timer (`0xF8F00200`, ~300 ns/read
/// at 150 MHz or ~80 ns at 600 MHz), tracking SLCR `ARM_CLK_CTRL` cpufreq divisors.
/// Elsewhere (or if `/dev/mem` isn't available): `CLOCK_MONOTONIC_RAW`.
pub struct Ticks {
    ns_per_tick: f64,
    offset: Option<f64>,
    /// Reference tick for relative conversion (avoids f64 precision loss).
    #[cfg(target_arch = "arm")]
    ref_tick: u64,
    /// Narrowest pairing seen, in ns.
    #[cfg_attr(not(any(target_arch = "aarch64", target_arch = "arm")), allow(dead_code))]
    best_width: Ns,
    #[cfg(target_arch = "arm")]
    zynq: Option<zynq_gt::GlobalTimer>,
}

#[cfg(target_arch = "aarch64")]
mod counter {
    /// Earlier loads have completed (a device register read too), and later
    /// instructions start after it.
    #[inline(always)]
    pub fn read() -> u64 {
        let v: u64;
        // SAFETY: CNTVCT_EL0 is readable at EL0 on Linux (the vDSO relies on it).
        unsafe { core::arch::asm!("dsb ld", "isb", "mrs {v}, cntvct_el0", "isb", v = out(reg) v, options(nostack)) };
        v
    }
    pub fn hz() -> u64 {
        let v: u64;
        // SAFETY: as above.
        unsafe { core::arch::asm!("mrs {v}, cntfrq_el0", v = out(reg) v, options(nomem, nostack)) };
        v
    }
}

#[cfg(target_arch = "arm")]
mod zynq_gt {
    use crate::mmio::Mmio;
    use std::path::Path;

    const GT_PAGE: u64 = 0xF8F0_0000;
    const GT_LO: usize = 0x200;
    const GT_HI: usize = 0x204;
    const GT_CTRL: usize = 0x208;

    const SLCR_PAGE: u64 = 0xF800_0000;
    const SLCR_ARM_PLL_CTRL: usize = 0x100;
    const SLCR_DDR_PLL_CTRL: usize = 0x104;
    const SLCR_IO_PLL_CTRL: usize = 0x108;
    const SLCR_ARM_CLK_CTRL: usize = 0x120;

    pub struct GlobalTimer {
        gt: Mmio,
        slcr: Mmio,
        ps_clk_hz: f64,
        /// Last calibrated (src, div, prescaler) tuple to detect cpufreq shifts.
        pub cal_key: (u32, u32, u32),
    }

    fn read_ps_clk_hz() -> Option<f64> {
        let compat = std::fs::read("/sys/firmware/devicetree/base/compatible").ok()?;
        if !compat.split(|&c| c == 0).any(|s| s == b"xlnx,zynq-7000") {
            return None;
        }
        let cs = std::fs::read_to_string("/sys/devices/system/clocksource/clocksource0/current_clocksource").ok()?;
        if cs.trim() != "arm_global_timer" {
            return None;
        }
        let bytes = std::fs::read("/sys/firmware/devicetree/base/axi/slcr@f8000000/clkc@100/ps-clk-frequency").ok()?;
        if bytes.len() < 4 {
            return None;
        }
        let hz = u32::from_be_bytes(bytes[..4].try_into().ok()?) as f64;
        (hz >= 1_000_000.0).then_some(hz)
    }

    impl GlobalTimer {
        pub fn open() -> Option<Self> {
            let ps_clk_hz = read_ps_clk_hz()?;
            let gt = Mmio::map(Path::new("/dev/mem"), GT_PAGE, 0x1000).ok()?;
            if gt.read32(GT_CTRL) & 1 == 0 {
                return None;
            }
            let slcr = Mmio::map(Path::new("/dev/mem"), SLCR_PAGE, 0x1000).ok()?;
            let mut s = Self { gt, slcr, ps_clk_hz, cal_key: (0, 0, 0) };
            // Sanity-check that the computed rate is positive.
            s.rate_and_key()?;
            s.cal_key = s.key();
            Some(s)
        }

        #[inline(always)]
        pub fn read(&self) -> u64 {
            loop {
                let hi1 = self.gt.read32(GT_HI);
                let lo = self.gt.read32(GT_LO);
                let hi2 = self.gt.read32(GT_HI);
                if hi1 == hi2 {
                    return ((hi1 as u64) << 32) | (lo as u64);
                }
            }
        }

        #[inline(always)]
        pub fn key(&self) -> (u32, u32, u32) {
            let clk = self.slcr.read32(SLCR_ARM_CLK_CTRL);
            let src = (clk >> 4) & 3;
            let div = (clk >> 8) & 0x3f;
            let presc = ((self.gt.read32(GT_CTRL) >> 8) & 0xff) + 1;
            (src, div, presc)
        }

        pub fn rate_and_key(&self) -> Option<(f64, (u32, u32, u32))> {
            let (src, div, presc) = self.key();
            if div == 0 {
                return None;
            }
            let pll_off = match src {
                0 | 1 => SLCR_ARM_PLL_CTRL,
                2 => SLCR_DDR_PLL_CTRL,
                _ => SLCR_IO_PLL_CTRL,
            };
            let fbdiv = (self.slcr.read32(pll_off) >> 12) & 0x7f;
            if fbdiv == 0 {
                return None;
            }
            // CPU_6x4x = ps_clk * fbdiv / div; CPU_3x2x (GT clock) = CPU_6x4x / 2.
            let gt_hz = (self.ps_clk_hz * fbdiv as f64) / (2.0 * div as f64 * presc as f64);
            Some((1e9 / gt_hz, (src, div, presc)))
        }
    }
}

impl Default for Ticks {
    fn default() -> Self {
        Self::new()
    }
}

impl Ticks {
    #[cfg(target_arch = "aarch64")]
    pub fn new() -> Self {
        let mut t = Self { ns_per_tick: 1e9 / counter::hz() as f64, offset: None, best_width: Ns::MAX };
        t.pair(20);
        t
    }

    #[cfg(target_arch = "arm")]
    pub fn new() -> Self {
        if let Some(gt) = zynq_gt::GlobalTimer::open() {
            let mut t = Self { ns_per_tick: 1.0, offset: None, ref_tick: 0, best_width: Ns::MAX, zynq: Some(gt) };
            t.pair(20);
            return t;
        }
        Self { ns_per_tick: 1.0, offset: Some(0.0), ref_tick: 0, best_width: 0, zynq: None }
    }

    #[cfg(not(any(target_arch = "aarch64", target_arch = "arm")))]
    pub fn new() -> Self {
        Self { ns_per_tick: 1.0, offset: Some(0.0), best_width: 0 }
    }

    #[cfg(target_arch = "aarch64")]
    #[inline(always)]
    pub fn read(&self) -> u64 {
        counter::read()
    }

    #[cfg(target_arch = "arm")]
    #[inline(always)]
    pub fn read(&self) -> u64 {
        match &self.zynq {
            Some(gt) => gt.read(),
            None => raw() as u64,
        }
    }

    #[cfg(not(any(target_arch = "aarch64", target_arch = "arm")))]
    #[inline(always)]
    pub fn read(&self) -> u64 {
        raw() as u64
    }

    /// False if the counter rate changed (e.g. cpufreq on Zynq) since `calibrate()`.
    #[inline(always)]
    pub fn is_valid(&self) -> bool {
        #[cfg(target_arch = "arm")]
        if let Some(gt) = &self.zynq {
            return gt.key() == gt.cal_key;
        }
        true
    }

    /// Refreshes the offset; call before each use.
    pub fn calibrate(&mut self) {
        #[cfg(any(target_arch = "aarch64", target_arch = "arm"))]
        self.pair(5);
    }

    /// The tightest of `n` counter reads between two raw clock reads, smoothed in.
    #[cfg(target_arch = "aarch64")]
    fn pair(&mut self, n: usize) {
        let mut best = (Ns::MAX, 0.0);
        for _ in 0..n {
            let a = raw();
            let c = counter::read();
            let b = raw();
            if b - a < best.0 {
                best = (b - a, (a + (b - a) / 2) as f64 - c as f64 * self.ns_per_tick);
            }
        }
        self.best_width = self.best_width.min(best.0);
        self.offset = Some(match self.offset {
            // A pairing much wider than the best was interrupted.
            Some(o) if best.0 > 3 * self.best_width => o,
            Some(o) if (o - best.1).abs() < 5_000.0 => o + (best.1 - o) * 0.02,
            _ => best.1,
        });
    }

    /// Zynq-7000 pairing: updates `ns_per_tick` if `cpufreq` changed `ARM_CLK_CTRL`.
    #[cfg(target_arch = "arm")]
    fn pair(&mut self, n: usize) {
        let Some(gt) = &mut self.zynq else { return };
        for _ in 0..3 {
            let Some((ns_per_tick, key)) = gt.rate_and_key() else { return };
            if key != gt.cal_key || self.offset.is_none() {
                gt.cal_key = key;
                self.ns_per_tick = ns_per_tick;
                self.best_width = Ns::MAX;
                self.offset = None;
            }
            let mut best = (Ns::MAX, 0u64, 0i64);
            for _ in 0..n {
                let a = raw();
                let c = gt.read();
                let b = raw();
                if b - a < best.0 {
                    best = (b - a, c, a + (b - a) / 2);
                }
            }
            if gt.key() != key {
                // cpufreq switched mid-pairing; retry with the new divisor.
                continue;
            }
            self.best_width = self.best_width.min(best.0);
            let delta_raw = best.2 as f64 - (best.1 as i128 - self.ref_tick as i128) as f64 * self.ns_per_tick;
            match self.offset {
                Some(_) if best.0 > 3 * self.best_width => {}
                Some(o) if (o - delta_raw).abs() < 5_000.0 => self.offset = Some(o + (delta_raw - o) * 0.05),
                _ => {
                    self.ref_tick = best.1;
                    self.offset = Some(best.2 as f64);
                }
            }
            return;
        }
    }

    pub fn raw(&self, t: u64) -> Ns {
        #[cfg(target_arch = "arm")]
        if self.zynq.is_some() {
            return (self.offset.unwrap_or(0.0) + (t as i128 - self.ref_tick as i128) as f64 * self.ns_per_tick).round() as Ns;
        }
        (self.offset.unwrap_or(0.0) + t as f64 * self.ns_per_tick).round() as Ns
    }

    pub fn of_raw(&self, raw: Ns) -> u64 {
        #[cfg(target_arch = "arm")]
        if self.zynq.is_some() {
            let dt = ((raw as f64 - self.offset.unwrap_or(0.0)) / self.ns_per_tick).round() as i128;
            return (self.ref_tick as i128 + dt).max(0) as u64;
        }
        ((raw as f64 - self.offset.unwrap_or(0.0)) / self.ns_per_tick).max(0.0) as u64
    }

    /// A duration in ticks, in ns.
    pub fn ns(&self, ticks: u64) -> Ns {
        (ticks as f64 * self.ns_per_tick).round() as Ns
    }

    /// A duration in ns, in ticks.
    pub fn of_ns(&self, ns: Ns) -> u64 {
        (ns as f64 / self.ns_per_tick).round().max(0.0) as u64
    }
}
