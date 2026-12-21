//! The simulated boat of the hardware-in-the-loop bench (D-047), shared by
//! the HIL tests. coxswain-sim runs it in real time on the bench host and
//! talks to the board only through the board's own interfaces:
//!
//! - what its GNSS and heading sensors measure goes as NMEA 0183 over UDP,
//!   from the host's bench address to the board's `nmea0183_udp` bus, as a
//!   receiver behind an NMEA-to-UDP gateway would send it; each fix carries
//!   this host's UTC, which the board sets its clock from (D-044);
//! - with an actuator link, it reads the board's `$CXOUT` lines from the
//!   ST-LINK's virtual COM port, turns each channel's microseconds back
//!   into thrust or rudder angle (what the ESC and servo would do), drives
//!   the simulated hull with them, and reports its battery voltage back as
//!   `$CXPWR` once a second, as the actuator MCU would.

use std::fs::File;
use std::io::{Read, Write};
use std::net::UdpSocket;
use std::path::PathBuf;
use std::process::Command;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use coxswain_contract::{
    ActuatorOutputs, BodyVelocity, BoundedList, GeoPoint, MeasurementKind, ModelParams, SensorId,
    Timestamp, VesselState,
};
use coxswain_drivers::actuator_serial::PwmChannel;
use coxswain_manifest::{BusKind, CompiledManifest};
use coxswain_sim::{GnssModel, HeadingModel, Simulator};

/// Where the board listens (hil.toml) and the bench host sends from.
pub const BOARD: &str = "10.10.20.2:10110";
pub const HOST: &str = "10.10.20.1:0";

pub const ORIGIN: GeoPoint = GeoPoint {
    lat_rad: 57.6747_f64 * std::f64::consts::PI / 180.0,
    lon_rad: 11.9058_f64 * std::f64::consts::PI / 180.0,
};
pub const HEADING_DEG: f64 = 30.0;
/// The simulated battery, above hil.toml's low-voltage line.
pub const VOLTAGE_V: f64 = 12.6;

pub fn checksum(body: &str) -> u8 {
    body.bytes().fold(0, |acc, b| acc ^ b)
}

pub fn sentence(body: &str) -> String {
    format!("${body}*{:02X}\r\n", checksum(body))
}

/// NMEA's `ddmm.mmmmm` (latitude, 2 degree digits) or `dddmm.mmmmm`.
fn deg_min(value_deg: f64, deg_digits: usize, pos: char, neg: char) -> String {
    let hemi = if value_deg >= 0.0 { pos } else { neg };
    let magnitude = value_deg.abs();
    let deg = magnitude.floor();
    let min = (magnitude - deg) * 60.0;
    format!("{:0w$}{min:08.5},{hemi}", deg as u32, w = deg_digits)
}

/// This host's UTC as NMEA's `hhmmss.ss` and `ddmmyy`.
pub fn utc_fields(at: SystemTime) -> (String, String) {
    let since = at.duration_since(UNIX_EPOCH).unwrap();
    let (days, secs) = (since.as_secs() / 86_400, since.as_secs() % 86_400);
    let centis = since.subsec_millis() / 10;
    let time = format!(
        "{:02}{:02}{:02}.{centis:02}",
        secs / 3600,
        secs / 60 % 60,
        secs % 60
    );
    // Civil from days (Howard Hinnant's algorithm), March-based years.
    let z = days as i64 + 719_468;
    let (era, doe) = (z.div_euclid(146_097), z.rem_euclid(146_097));
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    (time, format!("{day:02}{month:02}{:02}", year % 100))
}

/// A measurement as the receiver would have sent it: GGA for a fix (HDOP
/// such that the driver's HDOP x UERE gives back its std) and, with it, an
/// RMC giving the time (no speed or course: the estimator's inputs stay the
/// fix and the heading); HDT for a heading.
fn nmea(kind: &MeasurementKind) -> Option<String> {
    match *kind {
        MeasurementKind::GnssPosition { position, std_m } => {
            let hdop = std_m / coxswain_drivers::gnss0183::DEFAULT_UERE_M;
            let (time, date) = utc_fields(SystemTime::now());
            let lat = deg_min(position.lat_rad.to_degrees(), 2, 'N', 'S');
            let lon = deg_min(position.lon_rad.to_degrees(), 3, 'E', 'W');
            Some(
                sentence(&format!(
                    "GPGGA,{time},{lat},{lon},1,10,{hdop:.2},10.0,M,0.0,M,,"
                )) + &sentence(&format!("GPRMC,{time},A,{lat},{lon},,,{date},,,A")),
            )
        }
        MeasurementKind::Heading { heading_rad, .. } => Some(sentence(&format!(
            "GPHDT,{:.2},T",
            heading_rad.to_degrees().rem_euclid(360.0)
        ))),
        _ => None,
    }
}

/// The ST-LINK's virtual COM port: `COXSWAIN_H753_VCP`, else the one
/// STLINK interface under /dev/serial/by-id.
pub fn vcp_path() -> PathBuf {
    if let Some(path) = std::env::var_os("COXSWAIN_H753_VCP") {
        return path.into();
    }
    std::fs::read_dir("/dev/serial/by-id")
        .expect("no /dev/serial/by-id: is the board plugged in?")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .find(|p| p.to_string_lossy().contains("STLINK"))
        .expect("no ST-LINK virtual COM port; set COXSWAIN_H753_VCP")
}

/// Opens the virtual COM port raw at `baud`, reads never blocking, and
/// throws away whatever a previous run left in it.
pub fn open_vcp(baud: u32) -> File {
    let path = vcp_path();
    let status = Command::new("stty")
        .arg("-F")
        .arg(&path)
        .args([&baud.to_string(), "raw", "-echo", "min", "0", "time", "0"])
        .status()
        .expect("run stty");
    assert!(status.success(), "stty on {path:?} failed");
    let mut port = File::options()
        .read(true)
        .write(true)
        .open(&path)
        .unwrap_or_else(|e| panic!("open {path:?}: {e}"));
    let mut sink = [0u8; 4096];
    while port.read(&mut sink).map(|n| n > 0).unwrap_or(false) {}
    port
}

/// The physical output a PWM channel's microseconds stand for: the
/// inverse of coxswain-drivers' rendering, what the far end's ESC or servo
/// makes of the pulse.
pub fn physical(ch: &PwmChannel, us: u16) -> f64 {
    let (low, high) = if ch.reversed {
        (ch.us_max, ch.us_min)
    } else {
        (ch.us_min, ch.us_max)
    };
    let (c, us, low, high) = (ch.us_center as f64, us as f64, low as f64, high as f64);
    if (us - c) * (high - c) > 0.0 {
        (us - c) / (high - c) * ch.max_pos
    } else if (us - c) * (low - c) > 0.0 {
        -(us - c) / (low - c) * ch.max_neg
    } else {
        0.0
    }
}

/// One `$CXOUT` line from the board, when it came.
#[derive(Clone, Debug)]
pub struct OutLine {
    pub at: Instant,
    pub us: Vec<u16>,
}

/// What the plant saw and sent, once it stops.
#[derive(Debug, Default)]
pub struct PlantReport {
    pub sentences: u64,
    pub lines: Vec<OutLine>,
    /// Lines that were not well-formed `$CXOUT` with a good checksum and
    /// one field per channel, verbatim.
    pub bad_lines: Vec<String>,
    pub power_reports: u32,
    /// Where the boat was, every 100 ms.
    pub track: Vec<(Instant, VesselState)>,
}

/// The actuator side of the plant: the port and the channel table to read
/// it with.
struct Link {
    port: File,
    channels: Vec<PwmChannel>,
    effectors: usize,
    buf: Vec<u8>,
    next_power: Instant,
}

impl Link {
    /// Every complete line read so far, applied to the hull.
    fn poll(&mut self, sim: &mut Simulator, report: &mut PlantReport) {
        let mut chunk = [0u8; 1024];
        while let Ok(n) = self.port.read(&mut chunk) {
            if n == 0 {
                break;
            }
            self.buf.extend_from_slice(&chunk[..n]);
        }
        while let Some(end) = self.buf.iter().position(|&b| b == b'\n') {
            let raw: Vec<u8> = self.buf.drain(..=end).collect();
            let line = String::from_utf8_lossy(&raw).trim().to_string();
            match self.parse(&line) {
                Some(us) => {
                    let mut values = vec![0.0; self.effectors];
                    for (ch, &us) in self.channels.iter().zip(&us) {
                        values[ch.effector_index] = physical(ch, us);
                    }
                    sim.apply_outputs(&ActuatorOutputs {
                        t: sim.now(),
                        values: BoundedList::from_slice(&values).unwrap(),
                    });
                    report.lines.push(OutLine {
                        at: Instant::now(),
                        us,
                    });
                }
                None => report.bad_lines.push(line),
            }
        }
    }

    fn parse(&self, line: &str) -> Option<Vec<u16>> {
        let (body, sum) = line.strip_prefix('$')?.split_once('*')?;
        if u8::from_str_radix(sum, 16).ok()? != checksum(body) {
            return None;
        }
        let mut fields = body.split(',');
        if fields.next()? != "CXOUT" {
            return None;
        }
        let us: Vec<u16> = fields.map(|f| f.parse().ok()).collect::<Option<_>>()?;
        (us.len() == self.channels.len()).then_some(us)
    }

    fn report_power(&mut self, sim: &Simulator, report: &mut PlantReport) {
        if Instant::now() < self.next_power {
            return;
        }
        self.next_power += Duration::from_secs(1);
        let line = sentence(&format!("CXPWR,{:.1}", sim.voltage()));
        if self.port.write_all(line.as_bytes()).is_ok() {
            report.power_reports += 1;
        }
    }
}

/// The running boat; `stop` ends it and returns what it saw.
pub struct Plant {
    stop: Arc<AtomicBool>,
    thread: JoinHandle<PlantReport>,
}

impl Plant {
    pub fn stop(self) -> PlantReport {
        self.stop.store(true, Ordering::Relaxed);
        self.thread.join().unwrap()
    }
}

/// Starts the boat at rest at `ORIGIN`, heading `HEADING_DEG`: GNSS at
/// 5 Hz with 0.5 m noise, heading at 10 Hz with 0.2 deg. With
/// `actuators`, it also reads the manifest's one `actuator_uart` bus from
/// the virtual COM port and drives the hull with it.
pub fn start(manifest: &CompiledManifest, actuators: bool) -> Plant {
    let ModelParams::Fossen3Dof(params) = manifest.config.estimator.model else {
        panic!("hil.toml's estimator is fossen_3dof");
    };
    let id = |name: &str| -> SensorId {
        manifest
            .sensors
            .iter()
            .find(|s| s.name.as_str() == name)
            .unwrap_or_else(|| panic!("no sensor {name} in hil.toml"))
            .id
    };
    let mut sim = Simulator::new(&params, ORIGIN, Timestamp::from_nanos(0), 1).unwrap();
    sim.set_truth(
        HEADING_DEG.to_radians(),
        BodyVelocity {
            surge_mps: 0.0,
            sway_mps: 0.0,
            yaw_rate_radps: 0.0,
        },
    );
    sim.set_effectors(manifest.config.effectors.as_slice());
    sim.set_voltage(VOLTAGE_V);
    sim.add_gnss(id("sim_gnss"), GnssModel::new(5.0, 0.5));
    sim.add_heading(
        id("sim_heading"),
        HeadingModel::new(10.0, 0.2_f64.to_radians()),
    );
    let mut link = actuators.then(|| {
        let bus = manifest
            .buses
            .iter()
            .find(|b| b.kind == BusKind::ActuatorUart)
            .expect("an actuator_uart bus in hil.toml");
        Link {
            port: open_vcp(bus.rate),
            channels: coxswain_drivers::manifest::serial_channels(manifest, bus.id.as_str())
                .as_slice()
                .to_vec(),
            effectors: manifest.config.effectors.len(),
            buf: Vec::new(),
            next_power: Instant::now(),
        }
    });
    let stop = Arc::new(AtomicBool::new(false));
    let stopped = stop.clone();
    let thread = std::thread::spawn(move || {
        let socket = UdpSocket::bind(HOST).expect("bind the bench host's address");
        let step = Duration::from_millis(20);
        let mut next = Instant::now();
        let mut report = PlantReport::default();
        let mut steps = 0u64;
        while !stopped.load(Ordering::Relaxed) {
            if steps.is_multiple_of(5) {
                report.track.push((Instant::now(), sim.truth()));
            }
            steps += 1;
            if let Some(link) = link.as_mut() {
                link.poll(&mut sim, &mut report);
                link.report_power(&sim, &mut report);
            }
            for m in sim.step(step) {
                if let Some(line) = nmea(&m.kind) {
                    // Before the board's network is up, nobody listens.
                    if socket.send_to(line.as_bytes(), BOARD).is_ok() {
                        report.sentences += line.matches('$').count() as u64;
                    }
                }
            }
            next += step;
            std::thread::sleep(next.saturating_duration_since(Instant::now()));
        }
        report
    });
    Plant { stop, thread }
}

/// Metres between two points, flat-earth: they are metres apart.
pub fn distance_m(lat_a: f64, lon_a: f64, lat_b: f64, lon_b: f64) -> f64 {
    let r = 6_371_000.0;
    let dn = (lat_a - lat_b).to_radians() * r;
    let de = (lon_a - lon_b).to_radians() * r * lat_a.to_radians().cos();
    dn.hypot(de)
}
