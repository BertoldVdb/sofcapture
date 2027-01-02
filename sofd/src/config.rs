//! The configuration file: HuJSON (JSON with comments and trailing commas).

use crate::gnss::framer::ubx_checksum;
use crate::gnss::session::SEARCH_BAUDS;
use crate::gnss::ubx::{self, Constellation, InitMessage};
use anyhow::{Context, Result};
use serde::{Deserialize, Deserializer};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

#[derive(Debug, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Config {
    /// Without it, sofd does not connect to a broker.
    pub mqtt: Option<Mqtt>,
    pub sampler: Sampler,
    pub gnss: Gnss,
    /// Per USB controller, by sofd's id (e.g. "0000:01:00.0").
    pub controllers: BTreeMap<String, ControllerOptions>,
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ControllerOptions {
    /// How long after the host sees the frame counter step the frame starts on the bus.
    /// Unset: the measured value for known controllers, else 0.
    pub counter_lead_ns: Option<i64>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mqtt {
    #[serde(default = "Mqtt::default_host")]
    pub host: String,
    #[serde(default = "Mqtt::default_port")]
    pub port: u16,
    /// Topic prefix; default `sofd/<hostname>`.
    pub prefix: Option<String>,
    /// Default `sofd-<hostname>`.
    pub client_id: Option<String>,
    pub username: Option<String>,
    pub password: Option<String>,
    /// Read the password from this file (trailing whitespace removed).
    pub password_file: Option<PathBuf>,
}

impl Mqtt {
    fn default_host() -> String {
        "localhost".into()
    }

    fn default_port() -> u16 {
        1883
    }
}

#[derive(Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Sampler {
    /// Samples in the rate/offset fit.
    pub window: usize,
    /// Span of GNSS tags in the model_gnss fit.
    pub gnss_window_s: f64,
    /// Run sampler threads SCHED_FIFO at this priority.
    pub rt_prio: Option<i32>,
    /// Pin sampler threads to this CPU.
    pub cpu: Option<usize>,
    /// Rate for boards' controllers and for requests that give none.
    pub default_rate_hz: f64,
    /// How often `model` is published, unless a client asks for more.
    pub model_hz: f64,
    /// Cap CPU wake-up latency while sampling (/dev/cpu_dma_latency).
    pub max_cpu_latency_us: Option<u32>,
    /// While sampling, use this cpufreq governor (on `cpu` if set, else all CPUs).
    pub cpu_governor: Option<String>,
}

impl Default for Sampler {
    fn default() -> Self {
        Self { window: 64, gnss_window_s: 6.0, rt_prio: None, cpu: None, default_rate_hz: 50.0, model_hz: 1.0, max_cpu_latency_us: None, cpu_governor: None }
    }
}

#[derive(Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Gnss {
    pub attach: Attach,
    /// u-blox modules on their own USB port, by name (USB serial, else `usb-<port>`).
    pub usb_receivers: Attach,
    pub defaults: BoardOptions,
    /// Per-serial overrides of `defaults`.
    pub boards: BTreeMap<String, BoardOptions>,
    /// MQTT clients allowed to act as GNSS reference, by client name. `*` allows any other.
    pub external: BTreeMap<String, External>,
    /// Receivers without a board, by name: on a serial port, or options for a USB module.
    pub receivers: BTreeMap<String, Receiver>,
    /// Optional Unix stream socket for virtual TLV GNSS/SOF/PPS boards (e.g. `/run/sofd/gnss.sock`).
    pub socket: Option<PathBuf>,
    /// Group name for `gnss.socket` (mode 0660), e.g. `"plugdev"`.
    pub socket_group: Option<String>,
}

impl Default for Gnss {
    fn default() -> Self {
        Self {
            attach: Attach::All,
            usb_receivers: Attach::None,
            defaults: BoardOptions::default(),
            boards: BTreeMap::new(),
            external: BTreeMap::new(),
            receivers: BTreeMap::new(),
            socket: None,
            socket_group: None,
        }
    }
}

/// A receiver without a sofgnss board. Unset options fall back to `gnss.defaults`.
/// Without `tty` and `i2c` these are the options of the USB module of that name.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Receiver {
    pub tty: String,
    /// An I2C bus device instead of a tty, with the receiver at `i2c_addr` (0x42).
    pub i2c: String,
    pub i2c_addr: Option<u8>,
    /// Most bytes per I2C transfer (16).
    pub i2c_max_transfer: Option<usize>,
    /// A /dev/pps device, or `pps_gpio`: a GPIO polled around each pulse.
    /// Unset falls back to `gnss.defaults`; `null` disables inherited pulses.
    #[serde(deserialize_with = "nullable")]
    pub pps: Option<Option<String>>,
    #[serde(deserialize_with = "nullable")]
    pub pps_gpio: Option<Option<u8>>,
    #[serde(deserialize_with = "nullable")]
    pub serial_delay_ns: Option<Option<i64>>,
    pub baud: Option<u32>,
    pub initial_baud: Option<u32>,
    pub configure: Option<bool>,
    pub strict: Option<bool>,
    pub leap_seconds: Option<i8>,
    pub constellations: Option<Vec<Constellation>>,
    #[serde(default, deserialize_with = "deserialize_ubx_valset")]
    pub ubx_valset: Option<BTreeMap<u32, Option<u64>>>,
    #[serde(default, deserialize_with = "deserialize_ubx_init")]
    pub ubx_init: Option<Vec<InitMessage>>,
    pub frames: Option<bool>,
    pub fix: Option<bool>,
    #[serde(deserialize_with = "nullable")]
    pub chrony: Option<Option<String>>,
}

impl Receiver {
    fn has_pulses(&self) -> bool {
        self.pps.as_ref().is_some_and(Option::is_some) || self.pps_gpio.is_some_and(|g| g.is_some())
    }

    /// Named by a tty or an I2C bus, not a USB module's options.
    pub fn is_wired(&self) -> bool {
        !self.tty.is_empty() || !self.i2c.is_empty()
    }

    fn options(&self) -> BoardOptions {
        BoardOptions {
            baud: self.baud,
            initial_baud: self.initial_baud,
            configure: self.configure,
            strict: self.strict,
            leap_seconds: self.leap_seconds,
            constellations: self.constellations.clone(),
            ubx_valset: self.ubx_valset.clone(),
            ubx_init: self.ubx_init.clone(),
            frames: self.frames,
            fix: self.fix,
            chrony: self.chrony.clone(),
            serial_delay_ns: self.serial_delay_ns,
            pps: self.pps.clone(),
            pps_gpio: self.pps_gpio,
            ..BoardOptions::default()
        }
    }
}

/// An MQTT client that may publish SOF tags (`controllers/<id>/ref/<client>`).
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct External {
    /// chrony SOCK refclock path fed from this reference.
    pub chrony: Option<PathBuf>,
    /// Subtracted from every tag's time.
    pub sof_delay_ns: i64,
}

/// Which sofgnss boards sofd uses.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum Attach {
    #[default]
    All,
    None,
    Serials(Vec<String>),
}

impl<'de> Deserialize<'de> for Attach {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Raw {
            Word(String),
            List(Vec<String>),
        }
        match Raw::deserialize(d)? {
            Raw::Word(w) if w == "all" => Ok(Attach::All),
            Raw::Word(w) if w == "none" => Ok(Attach::None),
            Raw::Word(w) => Err(serde::de::Error::custom(format!("attach: expected \"all\", \"none\" or a list of serials, got \"{w}\""))),
            Raw::List(l) => Ok(Attach::Serials(l)),
        }
    }
}

impl Attach {
    pub fn includes(&self, serial: &str) -> bool {
        match self {
            Attach::All => true,
            Attach::None => false,
            Attach::Serials(l) => l.iter().any(|s| s == serial),
        }
    }
}

/// Per-platform firmware image paths in config; `null` on a key clears a default.
#[derive(Debug, Clone, Default, Deserialize, PartialEq, Eq)]
#[serde(default, deny_unknown_fields)]
pub struct FirmwareOptions {
    #[serde(deserialize_with = "nullable")]
    pub stm32: Option<Option<PathBuf>>,
    #[serde(deserialize_with = "nullable")]
    pub esp32: Option<Option<PathBuf>>,
}

/// Resolved firmware image paths per board platform.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Firmware {
    pub stm32: Option<PathBuf>,
    pub esp32: Option<PathBuf>,
}

impl Firmware {
    pub fn for_board(&self, stm32: bool) -> Option<&Path> {
        if stm32 {
            self.stm32.as_deref()
        } else {
            self.esp32.as_deref()
        }
    }

    pub fn contains(&self, path: &Path) -> bool {
        self.stm32.as_deref() == Some(path) || self.esp32.as_deref() == Some(path)
    }
}

/// Unset fields fall back to `defaults`, then built-ins; `null` clears `chrony`, `firmware`
/// and `serial_delay_ns`.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct BoardOptions {
    pub baud: Option<u32>,
    pub initial_baud: Option<u32>,
    pub configure: Option<bool>,
    pub strict: Option<bool>,
    pub leap_seconds: Option<i8>,
    pub constellations: Option<Vec<Constellation>>,
    /// Extra u-blox 9/10 CFG-VALSET RAM items (`{"0x20910205": 1}`); `null` clears a default key.
    #[serde(default, deserialize_with = "deserialize_ubx_valset")]
    pub ubx_valset: Option<BTreeMap<u32, Option<u64>>>,
    /// Extra UBX frames sent on open during configuration (gen 5–10).
    #[serde(default, deserialize_with = "deserialize_ubx_init")]
    pub ubx_init: Option<Vec<InitMessage>>,
    pub frames: Option<bool>,
    pub fix: Option<bool>,
    pub div: Option<u32>,
    pub sof_delay_ns: Option<i64>,
    #[serde(deserialize_with = "nullable")]
    pub chrony: Option<Option<String>>,
    #[serde(deserialize_with = "nullable")]
    pub firmware: Option<Option<FirmwareOptions>>,
    /// Receivers without pulses: date each epoch by the arrival of the receiver's output,
    /// this much after the epoch.
    #[serde(deserialize_with = "nullable")]
    pub serial_delay_ns: Option<Option<i64>>,
    /// Default PPS source (`/dev/ppsN` or polled GPIO) for receivers without one
    /// and bare-PPS (`pulse=1`) fallback to chrony when no GNSS receiver is active.
    #[serde(deserialize_with = "nullable")]
    pub pps: Option<Option<String>>,
    #[serde(deserialize_with = "nullable")]
    pub pps_gpio: Option<Option<u8>>,
}

fn nullable<'de, D: Deserializer<'de>, T: Deserialize<'de>>(d: D) -> Result<Option<Option<T>>, D::Error> {
    Option::<T>::deserialize(d).map(Some)
}

fn parse_u32_int(s: &str) -> Result<u32, String> {
    let clean: String = s.chars().filter(|c| *c != '_' && !c.is_ascii_whitespace()).collect();
    if let Some(hex) = clean.strip_prefix("0x").or_else(|| clean.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).map_err(|e| format!("invalid hex u32 {s:?}: {e}"))
    } else {
        clean.parse::<u32>().map_err(|e| format!("invalid u32 {s:?}: {e}"))
    }
}

fn parse_u8_int(s: &str) -> Result<u8, String> {
    let clean: String = s.chars().filter(|c| *c != '_' && !c.is_ascii_whitespace()).collect();
    if let Some(hex) = clean.strip_prefix("0x").or_else(|| clean.strip_prefix("0X")) {
        u8::from_str_radix(hex, 16).map_err(|e| format!("invalid hex byte {s:?}: {e}"))
    } else if clean.len() == 2 && clean.chars().all(|c| c.is_ascii_hexdigit()) {
        u8::from_str_radix(&clean, 16).map_err(|e| format!("invalid hex byte {s:?}: {e}"))
    } else {
        clean.parse::<u8>().map_err(|e| format!("invalid byte {s:?}: {e}"))
    }
}

fn parse_hex_bytes(s: &str) -> Result<Vec<u8>, String> {
    let clean: String = s.chars().filter(|c| !c.is_ascii_whitespace() && *c != '_' && *c != ':').collect();
    if clean.len() % 2 != 0 {
        return Err(format!("hex string {s:?} must have an even number of digits"));
    }
    let mut out = Vec::with_capacity(clean.len() / 2);
    for i in (0..clean.len()).step_by(2) {
        let b = u8::from_str_radix(&clean[i..i + 2], 16).map_err(|e| format!("invalid hex in {s:?}: {e}"))?;
        out.push(b);
    }
    Ok(out)
}

fn encode_valset_value(key: u32, raw: serde_json::Value) -> Result<Option<u64>, String> {
    let size = ubx::valset_key_size(key).ok_or_else(|| format!("ubx_valset key 0x{key:08x} has invalid size nibble"))?;
    let is_bit = ((key >> 28) & 7) == 1;
    let check_u64 = |v: u64| -> Result<u64, String> {
        let max = if is_bit {
            1
        } else {
            match size {
                1 => u8::MAX as u64,
                2 => u16::MAX as u64,
                4 => u32::MAX as u64,
                _ => u64::MAX,
            }
        };
        if v > max {
            return Err(format!("ubx_valset 0x{key:08x}: value {v} out of range (max {max})"));
        }
        Ok(v)
    };
    let check_i64 = |v: i64| -> Result<u64, String> {
        if v >= 0 {
            return check_u64(v as u64);
        }
        if is_bit {
            return Err(format!("ubx_valset 0x{key:08x}: 1-bit key cannot be negative ({v})"));
        }
        let min = match size {
            1 => i8::MIN as i64,
            2 => i16::MIN as i64,
            4 => i32::MIN as i64,
            _ => i64::MIN,
        };
        if v < min {
            return Err(format!("ubx_valset 0x{key:08x}: signed value {v} out of range (min {min})"));
        }
        Ok(v as u64)
    };
    match raw {
        serde_json::Value::Null => Ok(None),
        serde_json::Value::Bool(b) => check_u64(u64::from(b)).map(Some),
        serde_json::Value::Number(n) => {
            if let Some(u) = n.as_u64() {
                check_u64(u).map(Some)
            } else if let Some(i) = n.as_i64() {
                check_i64(i).map(Some)
            } else {
                Err(format!("ubx_valset 0x{key:08x}: integer value expected, got {n}"))
            }
        }
        serde_json::Value::String(s) => {
            let clean: String = s.chars().filter(|c| *c != '_' && !c.is_ascii_whitespace()).collect();
            let v = if let Some(hex) = clean.strip_prefix("0x").or_else(|| clean.strip_prefix("0X")) {
                u64::from_str_radix(hex, 16).map_err(|e| format!("ubx_valset 0x{key:08x}: invalid hex {s:?}: {e}"))?
            } else {
                return Err(format!("ubx_valset 0x{key:08x}: expected integer, bool, null, or 0x hex string, got {s:?}"));
            };
            check_u64(v).map(Some)
        }
        other => Err(format!("ubx_valset 0x{key:08x}: expected integer, bool, null, or 0x hex string, got {other}")),
    }
}

fn deserialize_ubx_valset<'de, D: Deserializer<'de>>(d: D) -> Result<Option<BTreeMap<u32, Option<u64>>>, D::Error> {
    let raw: Option<BTreeMap<String, serde_json::Value>> = Option::deserialize(d)?;
    let Some(map) = raw else { return Ok(None) };
    let mut out = BTreeMap::new();
    for (k_str, v_val) in map {
        let key = parse_u32_int(&k_str).map_err(serde::de::Error::custom)?;
        let val = encode_valset_value(key, v_val).map_err(serde::de::Error::custom)?;
        if out.insert(key, val).is_some() {
            return Err(serde::de::Error::custom(format!("ubx_valset lists key 0x{key:08x} twice")));
        }
    }
    Ok(Some(out))
}

fn deserialize_ubx_init<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Vec<InitMessage>>, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum ByteVal {
        Num(u8),
        Str(String),
    }
    #[derive(Deserialize)]
    #[serde(deny_unknown_fields)]
    struct Obj {
        class: ByteVal,
        id: ByteVal,
        #[serde(default)]
        payload: String,
        #[serde(default)]
        pause: bool,
    }
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Entry {
        Hex(String),
        Obj(Obj),
    }
    let raw: Option<Vec<Entry>> = Option::deserialize(d)?;
    let Some(entries) = raw else { return Ok(None) };
    let mut out = Vec::with_capacity(entries.len());
    for entry in entries {
        match entry {
            Entry::Hex(s) => {
                let frame = parse_hex_bytes(&s).map_err(serde::de::Error::custom)?;
                if frame.len() < 8 || frame[0] != 0xB5 || frame[1] != 0x62 {
                    return Err(serde::de::Error::custom(format!("ubx_init raw frame must start with b5 62 and be at least 8 bytes: {s:?}")));
                }
                let plen = u16::from_le_bytes([frame[4], frame[5]]) as usize;
                if frame.len() != 8 + plen {
                    return Err(serde::de::Error::custom(format!(
                        "ubx_init frame length {} does not match UBX payload length {plen} (+8): {s:?}",
                        frame.len()
                    )));
                }
                let ck = ubx_checksum(&frame[2..frame.len() - 2]);
                if frame[frame.len() - 2..] != ck {
                    return Err(serde::de::Error::custom(format!("ubx_init frame has invalid UBX checksum: {s:?}")));
                }
                out.push(InitMessage { frame, pause: false });
            }
            Entry::Obj(o) => {
                let class = match o.class {
                    ByteVal::Num(n) => n,
                    ByteVal::Str(s) => parse_u8_int(&s).map_err(serde::de::Error::custom)?,
                };
                let id = match o.id {
                    ByteVal::Num(n) => n,
                    ByteVal::Str(s) => parse_u8_int(&s).map_err(serde::de::Error::custom)?,
                };
                let payload = parse_hex_bytes(&o.payload).map_err(serde::de::Error::custom)?;
                if payload.len() > u16::MAX as usize {
                    return Err(serde::de::Error::custom("ubx_init payload exceeds 65535 bytes"));
                }
                out.push(InitMessage { frame: ubx::frame((class, id), &payload), pause: o.pause });
            }
        }
    }
    Ok(Some(out))
}

/// Options of one board after merging.
#[derive(Debug, Clone, PartialEq)]
pub struct Board {
    /// Baud sofd switches the receiver to.
    pub baud: u32,
    /// Receiver's power-on baud; the only one used without `configure`.
    pub initial_baud: u32,
    pub configure: bool,
    /// Never fall back to NMEA ZDA, keep retrying the setup.
    pub strict: bool,
    /// GPS minus UTC until the receiver knows it.
    pub leap_seconds: Option<i8>,
    pub constellations: Option<Vec<Constellation>>,
    /// Extra u-blox 9/10 CFG-VALSET RAM items applied on open.
    pub ubx_valset: BTreeMap<u32, u64>,
    /// Extra UBX frames sent on open during configuration.
    pub ubx_init: Vec<InitMessage>,
    pub frames: bool,
    /// Publish a fix per navigation epoch.
    pub fix: bool,
    pub div: Option<u32>,
    pub sof_delay_ns: Option<i64>,
    /// chrony SOCK refclock path, `{serial}` substituted.
    pub chrony: Option<PathBuf>,
    pub firmware: Firmware,
    /// Receivers only: serial timing.
    pub serial_delay_ns: Option<i64>,
}

impl Gnss {
    pub fn board(&self, serial: &str) -> Board {
        Board { serial_delay_ns: None, ..self.merge(serial, self.boards.get(serial).cloned().unwrap_or_default()) }
    }

    /// Default PPS source from `gnss.defaults` (`pps` or `pps_gpio`), used as a
    /// bare-PPS fallback to chrony and inherited by receivers that don't override it.
    pub fn default_pps(&self) -> (Option<&str>, Option<u8>) {
        (self.defaults.pps.as_ref().and_then(Option::as_deref), self.defaults.pps_gpio.flatten())
    }

    /// Effective PPS source for receiver `name` (explicit override, else `gnss.defaults`).
    /// Setting `"pps": null` or `"pps_gpio": null` on a receiver disables inherited pulses.
    pub fn receiver_pps(&self, name: &str) -> (Option<String>, Option<u8>) {
        if let Some(r) = self.receivers.get(name) {
            if r.pps.is_some() || r.pps_gpio.is_some() {
                return (r.pps.clone().flatten(), r.pps_gpio.flatten());
            }
        }
        (self.defaults.pps.clone().flatten(), self.defaults.pps_gpio.flatten())
    }

    /// Board-only options (`div`, `sof_delay_ns`, `firmware`) don't apply.
    pub fn receiver(&self, name: &str) -> Board {
        let r = self.receivers.get(name);
        let b = self.merge(name, r.map(Receiver::options).unwrap_or_default());
        let explicit_pulses = r.is_some_and(Receiver::has_pulses);
        Board { div: None, sof_delay_ns: None, firmware: Firmware::default(), serial_delay_ns: b.serial_delay_ns.filter(|_| !explicit_pulses), ..b }
    }

    fn merge(&self, serial: &str, b: BoardOptions) -> Board {
        let d = &self.defaults;
        let mut ubx_valset = BTreeMap::new();
        if let Some(dm) = &d.ubx_valset {
            for (&k, &v) in dm {
                if let Some(v) = v {
                    ubx_valset.insert(k, v);
                }
            }
        }
        if let Some(bm) = &b.ubx_valset {
            for (&k, &v) in bm {
                match v {
                    Some(v) => {
                        ubx_valset.insert(k, v);
                    }
                    None => {
                        ubx_valset.remove(&k);
                    }
                }
            }
        }
        let firmware = match b.firmware {
            Some(None) => Firmware::default(),
            Some(Some(bf)) => {
                let df = d.firmware.as_ref().and_then(Option::as_ref);
                Firmware {
                    stm32: bf.stm32.or_else(|| df.and_then(|f| f.stm32.clone())).flatten(),
                    esp32: bf.esp32.or_else(|| df.and_then(|f| f.esp32.clone())).flatten(),
                }
            }
            None => match d.firmware.as_ref().and_then(Option::as_ref) {
                Some(df) => Firmware { stm32: df.stm32.clone().flatten(), esp32: df.esp32.clone().flatten() },
                None => Firmware::default(),
            },
        };
        Board {
            baud: b.baud.or(d.baud).unwrap_or(38_400),
            initial_baud: b.initial_baud.or(d.initial_baud).unwrap_or(9600),
            configure: b.configure.or(d.configure).unwrap_or(true),
            strict: b.strict.or(d.strict).unwrap_or(false),
            leap_seconds: b.leap_seconds.or(d.leap_seconds),
            constellations: b.constellations.or(d.constellations.clone()),
            ubx_valset,
            ubx_init: b.ubx_init.or(d.ubx_init.clone()).unwrap_or_default(),
            frames: b.frames.or(d.frames).unwrap_or(true),
            fix: b.fix.or(d.fix).unwrap_or(true),
            div: b.div.or(d.div),
            sof_delay_ns: b.sof_delay_ns.or(d.sof_delay_ns),
            chrony: b.chrony.or(d.chrony.clone()).flatten().map(|p| PathBuf::from(p.replace("{serial}", serial))),
            firmware,
            serial_delay_ns: b.serial_delay_ns.or(d.serial_delay_ns).flatten(),
        }
    }

    pub fn external(&self, client: &str) -> Option<&External> {
        self.external.get(client).or_else(|| self.external.get("*"))
    }
}

impl Config {
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        Self::parse(&text).with_context(|| format!("in {}", path.display()))
    }

    pub fn parse(text: &str) -> Result<Self> {
        let cfg: Config = serde_json::from_str(&strip_hujson(text))?;
        if let Some(m) = &cfg.mqtt {
            if m.prefix.as_deref().is_some_and(|p| p.is_empty() || p.ends_with('/') || p.contains(['+', '#'])) {
                anyhow::bail!("mqtt.prefix must be non-empty, without wildcards or a trailing '/'");
            }
        }
        cfg.validate()?;
        Ok(cfg)
    }

    /// Range checks serde can't express.
    fn validate(&self) -> Result<()> {
        let s = &self.sampler;
        let (lo, hi) = (crate::sampler::MIN_RATE_HZ, crate::sampler::MAX_RATE_HZ);
        if !(lo..=hi).contains(&s.default_rate_hz) {
            anyhow::bail!("sampler.default_rate_hz must be within {lo}..={hi}");
        }
        if !(lo..=hi).contains(&s.model_hz) {
            anyhow::bail!("sampler.model_hz must be within {lo}..={hi}");
        }
        if !(3..=100_000).contains(&s.window) {
            anyhow::bail!("sampler.window must be within 3..=100000");
        }
        if !(1.0..=600.0).contains(&s.gnss_window_s) {
            anyhow::bail!("sampler.gnss_window_s must be within 1..=600");
        }
        if s.cpu.is_some_and(|c| c >= libc::CPU_SETSIZE as usize) {
            anyhow::bail!("sampler.cpu must be below {}", libc::CPU_SETSIZE);
        }
        if s.rt_prio.is_some_and(|p| !(1..=99).contains(&p)) {
            anyhow::bail!("sampler.rt_prio must be within 1..=99");
        }
        for (id, c) in &self.controllers {
            if c.counter_lead_ns.is_some_and(|l| l.abs() > 2_000_000) {
                anyhow::bail!("controllers.{id}.counter_lead_ns must be within ±2 ms");
            }
        }
        if let Some(serial) = self.gnss.boards.iter().find_map(|(k, b)| b.serial_delay_ns.map(|_| k)) {
            anyhow::bail!("gnss.boards.{serial}.serial_delay_ns: boards have pulses, this is for receivers without");
        }
        if let Some(serial) = self.gnss.boards.iter().find_map(|(k, b)| (b.pps.is_some() || b.pps_gpio.is_some()).then_some(k)) {
            anyhow::bail!("gnss.boards.{serial}: pps and pps_gpio are for receivers/defaults, not sofgnss boards");
        }
        let d_pps = self.gnss.defaults.pps.as_ref().and_then(Option::as_deref);
        let d_gpio = self.gnss.defaults.pps_gpio.flatten();
        if (d_pps.is_some() && d_gpio.is_some()) || d_pps.is_some_and(str::is_empty) {
            anyhow::bail!("gnss.defaults: give at most one of pps or pps_gpio (non-empty)");
        }
        if d_gpio.is_some_and(|n| n > 117) {
            anyhow::bail!("gnss.defaults.pps_gpio must be a GPIO number (0-117)");
        }
        for (name, r) in &self.gnss.receivers {
            if name.is_empty() || name.contains(['/', '+', '#']) {
                anyhow::bail!("gnss.receivers: name {name:?} must be non-empty, without '/' or wildcards");
            }
            if self.gnss.boards.contains_key(name) {
                anyhow::bail!("gnss.receivers.{name}: also a board in gnss.boards");
            }
            let pulses = r.has_pulses();
            if !r.tty.is_empty() && !r.i2c.is_empty() {
                anyhow::bail!("gnss.receivers.{name}: give tty or i2c, not both");
            }
            if r.i2c.is_empty() && (r.i2c_addr.is_some() || r.i2c_max_transfer.is_some()) {
                anyhow::bail!("gnss.receivers.{name}: i2c_addr and i2c_max_transfer need i2c");
            }
            if r.i2c_addr.is_some_and(|a| !(0x08..=0x77).contains(&a)) {
                anyhow::bail!("gnss.receivers.{name}.i2c_addr must be 8..119 (0x08..0x77)");
            }
            // A lone trailing byte must be avoidable, and i2c-dev takes 8192 per message.
            if r.i2c_max_transfer.is_some_and(|m| !(4..=8192).contains(&m)) {
                anyhow::bail!("gnss.receivers.{name}.i2c_max_transfer must be 4..8192");
            }
            let r_pps = r.pps.as_ref().and_then(Option::as_deref);
            let r_gpio = r.pps_gpio.flatten();
            if (r_pps.is_some() && r_gpio.is_some()) || r_pps.is_some_and(str::is_empty) {
                anyhow::bail!("gnss.receivers.{name}: give at most one of pps or pps_gpio");
            }
            if r.serial_delay_ns.flatten().is_some() && pulses {
                anyhow::bail!("gnss.receivers.{name}.serial_delay_ns is for receivers without pulses");
            }
            if r_gpio.is_some_and(|n| n > 117) {
                anyhow::bail!("gnss.receivers.{name}.pps_gpio must be a GPIO number (0-117)");
            }
        }
        let receivers = self.gnss.receivers.iter().map(|(k, r)| (format!("gnss.receivers.{k}"), r.options(), self.gnss.receiver(k)));
        let boards = (self.gnss.boards.iter().map(|(k, b)| (format!("gnss.boards.{k}"), b.clone(), self.gnss.board(k))))
            .chain([("gnss.defaults".to_string(), self.gnss.defaults.clone(), self.gnss.board(""))])
            .chain(receivers);
        for (what, b, merged) in boards {
            if b.serial_delay_ns.flatten().is_some_and(|d| !(0..=1_000_000_000).contains(&d)) {
                anyhow::bail!("{what}.serial_delay_ns must be within 0..=1000000000");
            }
            if merged.strict && !merged.configure {
                anyhow::bail!("{what}: strict needs configure");
            }
            if let Some(c) = &b.constellations {
                // Pulses are labelled on the GPS grid, with its leap seconds.
                if !c.contains(&Constellation::Gps) {
                    anyhow::bail!("{what}.constellations must include \"gps\"");
                }
                if c.iter().enumerate().any(|(i, g)| c[..i].contains(g)) {
                    anyhow::bail!("{what}.constellations lists one twice");
                }
            }
            if b.leap_seconds.is_some_and(|l| !(0..=60).contains(&l)) {
                anyhow::bail!("{what}.leap_seconds must be within 0..=60");
            }
            if b.div.is_some_and(|d| !(1..=1_000_000).contains(&d)) {
                anyhow::bail!("{what}.div must be within 1..=1000000");
            }
            for (name, baud) in [("baud", b.baud), ("initial_baud", b.initial_baud)] {
                if baud.is_some_and(|r| !SEARCH_BAUDS.contains(&r)) {
                    let mut rates = SEARCH_BAUDS;
                    rates.sort();
                    anyhow::bail!("{what}.{name} must be one of {rates:?}");
                }
            }
        }
        let delays = (self.gnss.boards.iter().map(|(k, b)| (format!("gnss.boards.{k}"), b.sof_delay_ns)))
            .chain([("gnss.defaults".to_string(), self.gnss.defaults.sof_delay_ns)])
            .chain(self.gnss.external.iter().map(|(k, e)| (format!("gnss.external.{k}"), Some(e.sof_delay_ns))));
        for (what, d) in delays {
            if d.is_some_and(|d| d.abs() > 1_000_000_000) {
                anyhow::bail!("{what}.sof_delay_ns must be within ±1 s");
            }
        }
        Ok(())
    }
}

/// Comments and trailing commas become spaces, so error positions still match.
pub fn strip_hujson(s: &str) -> String {
    let mut b: Vec<u8> = s.as_bytes().to_vec();
    let (mut i, mut in_str) = (0, false);
    // Pending comma: blanked if a closing bracket comes next.
    let mut comma: Option<usize> = None;
    while i < b.len() {
        let c = b[i];
        if in_str {
            match c {
                b'\\' => i += 1,
                b'"' => in_str = false,
                _ => {}
            }
            i += 1;
            continue;
        }
        match (c, b.get(i + 1)) {
            (b'/', Some(b'/')) => {
                while i < b.len() && b[i] != b'\n' {
                    b[i] = b' ';
                    i += 1;
                }
                continue;
            }
            (b'/', Some(b'*')) => {
                let end = (i + 2..b.len().saturating_sub(1)).find(|&j| b[j] == b'*' && b[j + 1] == b'/');
                let end = end.map_or(b.len(), |j| j + 2);
                for x in &mut b[i..end] {
                    if *x != b'\n' {
                        *x = b' ';
                    }
                }
                i = end;
                continue;
            }
            (b'}' | b']', _) => {
                if let Some(j) = comma.take() {
                    b[j] = b' ';
                }
            }
            (b',', _) => comma = Some(i),
            (b'"', _) => {
                in_str = true;
                comma = None;
            }
            (c, _) if !c.is_ascii_whitespace() => comma = None,
            _ => {}
        }
        i += 1;
    }
    String::from_utf8(b).expect("only ASCII bytes were replaced")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hujson() {
        let s = "{\n // c\n \"a\": \"x//y\", /* b,\n */ \"l\": [1, 2,],\n}";
        let v: serde_json::Value = serde_json::from_str(&strip_hujson(s)).unwrap();
        assert_eq!(v, serde_json::json!({"a": "x//y", "l": [1, 2]}));
        assert_eq!(strip_hujson(r#"{"a":"\",}"}"#), r#"{"a":"\",}"}"#);
    }

    #[test]
    fn board_merging() {
        let c = Config::parse(
            r#"{
              "gnss": {
                "attach": ["A1"],
                "defaults": {
                  "chrony": "/run/chrony.{serial}.sock",
                  "initial_baud": 115200,
                  "firmware": { "stm32": "/stm32.bin", "esp32": "/esp32.bin" }
                },
                "boards": {
                  "A1": { "baud": 115200, "chrony": null },
                  "B2": { "firmware": null },
                  "C3": { "firmware": { "stm32": null, "esp32": "/esp32-alt.bin" } }
                },
                "external": { "app": { "chrony": "/run/c.sock", "sof_delay_ns": 40 }, "other": {} },
              },
            }"#,
        )
        .unwrap();
        assert!(c.mqtt.is_none());
        assert_eq!(c.gnss.attach, Attach::Serials(vec!["A1".into()]));
        let a = c.gnss.board("A1");
        assert_eq!(
            (a.baud, a.initial_baud, a.chrony, a.firmware),
            (
                115_200,
                115_200,
                None,
                Firmware { stm32: Some(PathBuf::from("/stm32.bin")), esp32: Some(PathBuf::from("/esp32.bin")) },
            )
        );
        let b = c.gnss.board("B2");
        assert_eq!((b.baud, b.chrony.as_deref(), b.firmware), (38_400, Some(Path::new("/run/chrony.B2.sock")), Firmware::default()));
        let c3 = c.gnss.board("C3");
        assert_eq!(c3.firmware, Firmware { stm32: None, esp32: Some(PathBuf::from("/esp32-alt.bin")) });
        // Legacy single-string firmware is rejected cleanly.
        assert!(Config::parse(r#"{"gnss":{"defaults":{"firmware":"/fw.bin"}}}"#).is_err());
        assert_eq!(c.gnss.external["app"].chrony.as_deref(), Some(Path::new("/run/c.sock")));
        assert_eq!((c.gnss.external["app"].sof_delay_ns, c.gnss.external["other"].chrony.is_none()), (40, true));
        assert!(c.gnss.external("sdrrx").is_none());
        let c = Config::parse(
            r#"{"gnss":{"defaults":{"chrony":"/run/c.{serial}.sock","div":10,"baud":115200},
                "receivers":{"ttyS0":{"tty":"/dev/ttyS0","pps":"/dev/pps0","initial_baud":38400}}}}"#,
        )
        .unwrap();
        let r = c.gnss.receiver("ttyS0");
        assert_eq!((r.baud, r.initial_baud, r.div, r.chrony.as_deref()), (115_200, 38_400, None, Some(Path::new("/run/c.ttyS0.sock"))));
        assert_eq!(c.gnss.receivers["ttyS0"].pps.as_ref().and_then(Option::as_deref), Some("/dev/pps0"));
        let c = Config::parse(r#"{"gnss":{"receivers":{"g":{"tty":"/dev/ttyAMA3","pps_gpio":20}}}}"#).unwrap();
        assert_eq!(c.gnss.receivers["g"].pps_gpio, Some(Some(20)));
        let c = Config::parse(r#"{"gnss":{"receivers":{"i":{"i2c":"/dev/i2c-1","i2c_addr":67,"i2c_max_transfer":32,"pps_gpio":20}}}}"#).unwrap();
        let r = &c.gnss.receivers["i"];
        assert_eq!((r.i2c.as_str(), r.i2c_addr, r.i2c_max_transfer, r.is_wired()), ("/dev/i2c-1", Some(67), Some(32), true));
        // Default PPS in gnss.defaults (including Zynq GPIO 84) + per-receiver override & opt-out.
        let c = Config::parse(
            r#"{"gnss":{"defaults":{"pps_gpio":84,"serial_delay_ns":38000000,"chrony":"/run/c.sock"},
                "receivers":{"a":{"tty":"/dev/ttyS0"},"b":{"tty":"/dev/ttyS1","pps_gpio":null},"c":{"pps":"/dev/pps0"}}}}"#,
        )
        .unwrap();
        assert_eq!(c.gnss.default_pps(), (None, Some(84)));
        assert_eq!(c.gnss.receiver_pps("a"), (None, Some(84)));
        assert_eq!(c.gnss.receiver_pps("usb-1-1"), (None, Some(84)));
        assert_eq!(c.gnss.receiver_pps("b"), (None, None));
        assert_eq!(c.gnss.receiver_pps("c"), (Some("/dev/pps0".into()), None));
        assert_eq!(c.gnss.receiver("a").serial_delay_ns, Some(38_000_000));
        assert_eq!(c.gnss.receiver("c").serial_delay_ns, None);
        // Without pulses, and the options of a USB module.
        let c = Config::parse(
            r#"{"gnss":{"usb_receivers":"all","defaults":{"chrony":"/run/c.sock"},
                "receivers":{"u":{"tty":"/dev/ttyS1"},"usb-1-1.3":{"serial_delay_ns":45000000,"baud":115200}}}}"#,
        )
        .unwrap();
        assert_eq!(c.gnss.usb_receivers, Attach::All);
        assert_eq!((c.gnss.receivers["u"].pps.is_none(), c.gnss.receivers["u"].pps_gpio), (true, None));
        let u = c.gnss.receiver("usb-1-1.3");
        assert_eq!((u.serial_delay_ns, u.baud, u.chrony.as_deref()), (Some(45_000_000), 115_200, Some(Path::new("/run/c.sock"))));
        assert_eq!(c.gnss.receiver("other").serial_delay_ns, None);
        // A default delay is for every receiver without pulses.
        let c = Config::parse(
            r#"{"gnss":{"defaults":{"serial_delay_ns":38000000},"receivers":{"p":{"tty":"/dev/ttyS0","pps":"/dev/pps0"},
                "t":{"tty":"/dev/ttyS1"},"a":{"serial_delay_ns":5},"off":{"serial_delay_ns":null}}}}"#,
        )
        .unwrap();
        let delay = |n| c.gnss.receiver(n).serial_delay_ns;
        assert_eq!((delay("usb-1-4"), delay("t"), delay("a"), delay("off"), delay("p")), (Some(38_000_000), Some(38_000_000), Some(5), None, None));
        assert_eq!(c.gnss.board("A").serial_delay_ns, None);
        let c = Config::parse(r#"{"controllers":{"0000:01:00.0":{"counter_lead_ns":128000}}}"#).unwrap();
        assert_eq!(c.controllers["0000:01:00.0"].counter_lead_ns, Some(128_000));
        let c = Config::parse(r#"{"gnss":{"defaults":{"constellations":["gps","galileo","beidou"]},"boards":{"A":{"constellations":["gps"]}}}}"#).unwrap();
        assert_eq!(c.gnss.board("B").constellations, Some(vec![Constellation::Gps, Constellation::Galileo, Constellation::Beidou]));
        assert_eq!(c.gnss.board("A").constellations, Some(vec![Constellation::Gps]));
        let c = Config::parse(r#"{"gnss":{"external":{"*":{"sof_delay_ns":5},"app":{}}}}"#).unwrap();
        assert_eq!((c.gnss.external("sdrrx").unwrap().sof_delay_ns, c.gnss.external("app").unwrap().sof_delay_ns), (5, 0));
        assert_eq!(Config::parse("{}").unwrap().gnss.attach, Attach::All);
        assert_eq!(Config::parse("{}").unwrap().gnss.usb_receivers, Attach::None);
        assert_eq!(Config::default().gnss.usb_receivers, Attach::None);
        assert!(Config::parse(r#"{"gnss":{"attach":"some"}}"#).is_err());
        assert!(Config::parse(r#"{"mqtt":{"prefix":"a/#"}}"#).is_err());
        for bad in [
            r#"{"sampler":{"default_rate_hz":0}}"#,
            r#"{"sampler":{"default_rate_hz":5000}}"#,
            r#"{"sampler":{"model_hz":0}}"#,
            r#"{"sampler":{"window":2}}"#,
            r#"{"sampler":{"gnss_window_s":0.5}}"#,
            r#"{"gnss":{"defaults":{"strict":true,"configure":false}}}"#,
            r#"{"gnss":{"defaults":{"leap_seconds":-1}}}"#,
            r#"{"controllers":{"0000:01:00.0":{"counter_lead_ns":3000000}}}"#,
            r#"{"gnss":{"defaults":{"constellations":["galileo"]}}}"#,
            r#"{"gnss":{"defaults":{"constellations":["gps","gps"]}}}"#,
            r#"{"gnss":{"defaults":{"constellations":["gps","navic"]}}}"#,
            r#"{"gnss":{"defaults":{"constellations":[]}}}"#,
            r#"{"gnss":{"defaults":{"pps":"/dev/pps0","pps_gpio":84}}}"#,
            r#"{"gnss":{"defaults":{"pps":""}}}"#,
            r#"{"gnss":{"defaults":{"pps_gpio":118}}}"#,
            r#"{"gnss":{"boards":{"A":{"pps_gpio":84}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"tty":"/dev/ttyS0","pps":""}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"tty":"/dev/ttyS0","i2c":"/dev/i2c-1"}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"tty":"/dev/ttyS0","i2c_addr":66}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"i2c_max_transfer":16}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"i2c":"/dev/i2c-1","i2c_addr":3}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"i2c":"/dev/i2c-1","i2c_max_transfer":3}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"tty":"/dev/ttyS0","pps":"/dev/pps0","serial_delay_ns":0}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"serial_delay_ns":-1}}}}"#,
            r#"{"gnss":{"defaults":{"serial_delay_ns":2000000000}}}"#,
            r#"{"gnss":{"boards":{"A":{"serial_delay_ns":0}}}}"#,
            r#"{"gnss":{"usb_receivers":"some"}}"#,
            r#"{"gnss":{"receivers":{"a":{"tty":"/dev/ttyS0","pps":"/dev/pps0","pps_gpio":20}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"tty":"/dev/ttyS0","pps_gpio":118}}}}"#,
            r#"{"gnss":{"receivers":{"a/b":{"tty":"/dev/ttyS0","pps":"/dev/pps0"}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"tty":"/dev/ttyS0","pps":"/dev/pps0","div":5}}}}"#,
            r#"{"gnss":{"receivers":{"a":{"tty":"/dev/ttyS0","pps":"/dev/pps0","baud":1234}}}}"#,
            r#"{"gnss":{"boards":{"a":{}},"receivers":{"a":{"tty":"/dev/ttyS0","pps":"/dev/pps0"}}}}"#,
            r#"{"gnss":{"defaults":{"strict":true},"boards":{"A":{"configure":false}}}}"#,
            r#"{"sampler":{"cpu":5000}}"#,
            r#"{"sampler":{"rt_prio":0}}"#,
            r#"{"gnss":{"defaults":{"sof_delay_ns":2000000000}}}"#,
            r#"{"gnss":{"external":{"a":{"sof_delay_ns":-2000000000}}}}"#,
            r#"{"gnss":{"defaults":{"div":0}}}"#,
            r#"{"gnss":{"boards":{"A1":{"div":1000001}}}}"#,
            r#"{"gnss":{"defaults":{"baud":12345}}}"#,
            r#"{"gnss":{"boards":{"A1":{"initial_baud":1200}}}}"#,
        ] {
            assert!(Config::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn ubx_valset_and_init_parsing() {
        let c = Config::parse(
            r#"{
              "gnss": {
                "defaults": {
                  "ubx_valset": {
                    "0x20910205": 1,
                    "0x1031001F": true,
                    "0x30050002": -50
                  },
                  "ubx_init": [
                    { "class": "0x06", "id": "0x01", "payload": "01 22 01" },
                    "b5 62 0a 04 00 00 0e 34"
                  ]
                },
                "boards": {
                  "A1": {
                    "ubx_valset": { "0x20910205": null, "0x40050004": "0x000186a0" },
                    "ubx_init": []
                  }
                }
              }
            }"#,
        )
        .unwrap();
        let def = c.gnss.board("OTHER");
        assert_eq!(def.ubx_valset.get(&0x2091_0205), Some(&1));
        assert_eq!(def.ubx_valset.get(&0x1031_001F), Some(&1));
        assert_eq!(def.ubx_valset.get(&0x3005_0002), Some(&(-50i64 as u64)));
        assert_eq!(def.ubx_init.len(), 2);
        assert_eq!(def.ubx_init[0].frame, ubx::frame((0x06, 0x01), &[0x01, 0x22, 0x01]));
        assert_eq!(def.ubx_init[1].frame, ubx::frame(ubx::MON_VER, &[]));

        let a1 = c.gnss.board("A1");
        assert!(!a1.ubx_valset.contains_key(&0x2091_0205));
        assert_eq!(a1.ubx_valset.get(&0x1031_001F), Some(&1));
        assert_eq!(a1.ubx_valset.get(&0x4005_0004), Some(&100_000));
        assert!(a1.ubx_init.is_empty());

        for bad in [
            r#"{"gnss":{"defaults":{"ubx_valset":{"0x00910205":1}}}}"#,       // size nibble 0
            r#"{"gnss":{"defaults":{"ubx_valset":{"0x80910205":1}}}}"#,       // bit 31 set
            r#"{"gnss":{"defaults":{"ubx_valset":{"0x20910205":256}}}}"#,     // > u8::MAX
            r#"{"gnss":{"defaults":{"ubx_valset":{"0x1031001F":2}}}}"#,       // 1-bit > 1
            r#"{"gnss":{"defaults":{"ubx_valset":{"0x1031001F":-1}}}}"#,      // 1-bit negative
            r#"{"gnss":{"defaults":{"ubx_valset":{"0x20910205":-129}}}}"#,    // < i8::MIN
            r#"{"gnss":{"defaults":{"ubx_init":["b5 62 0a 04 00 00 00 00"]}}}"#, // bad checksum
            r#"{"gnss":{"defaults":{"ubx_init":["00 00 0a 04 00 00 0e 34"]}}}"#, // bad sync
            r#"{"gnss":{"defaults":{"ubx_init":["b5 62 0a 04 01 00 0e 34"]}}}"#, // wrong len
        ] {
            assert!(Config::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn example_file_parses() {
        let c = Config::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("sofd.example.hujson")).unwrap();
        assert_eq!(c.mqtt.unwrap().port, 1883);
        assert_eq!(c.gnss.board("X").initial_baud, 9600);
    }
}
