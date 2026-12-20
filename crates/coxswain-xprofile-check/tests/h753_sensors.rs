//! Sensors into the conn node, hardware in the loop (TASKS Phase 8): the
//! bench host plays the boat. coxswain-sim runs it in real time and sends
//! what its GNSS and heading sensors measure as NMEA 0183 over UDP, from
//! the host's bench address to the board's port, as a receiver behind an
//! NMEA-to-UDP gateway would. The board runs the HIL manifest (tests/
//! hil.toml), whose only bus is that one.
//!
//! What it checks, through the hosted Observer: the board says it is
//! listening; the position failsafe of a node with no fix clears once the
//! fixes come, as a `conn_event`; the estimator reports healthy; and the
//! fused state the board publishes is where the simulated boat is.
//!
//! Opt-in like h753_keelson: `COXSWAIN_H753_PROBE=1` and
//! `COXSWAIN_H753_ETH=1`, and zenohd on PATH. Rewrites program flash and
//! both manifest banks.

mod common;
use common::{
    BANK_A, BANK_B, BENCH_ZENOH_ENDPOINT as ENDPOINT, Content, Zenohd, blob, build_h753_bench_bin,
    require_h753_eth, run_on_h753, scratch_dir, write_bank,
};

use std::net::UdpSocket;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use coxswain_contract::{
    BodyVelocity, ConnState, GeoPoint, MeasurementKind, ModelParams, SensorId, Timestamp,
};
use coxswain_keelson::{ConnEventCause, Failsafe, Observer, StateUpdate};
use coxswain_sim::{GnssModel, HeadingModel, Simulator};

const HIL: &str = include_str!("hil.toml");
const TIMEOUT: Duration = Duration::from_secs(60);
const EXIT_AFTER_TICKS: u32 = 200;
/// Where the board listens (hil.toml) and the bench host sends from.
const BOARD: &str = "10.10.20.2:10110";
const HOST: &str = "10.10.20.1:0";

const ORIGIN: GeoPoint = GeoPoint {
    lat_rad: 57.6747_f64 * std::f64::consts::PI / 180.0,
    lon_rad: 11.9058_f64 * std::f64::consts::PI / 180.0,
};
const HEADING_DEG: f64 = 30.0;

fn checksum(body: &str) -> u8 {
    body.bytes().fold(0, |acc, b| acc ^ b)
}

fn sentence(body: &str) -> String {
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

/// A measurement as the receiver would have sent it: GGA for a fix (HDOP
/// such that the driver's HDOP x UERE gives back its std), HDT for a
/// heading.
fn nmea(kind: &MeasurementKind) -> Option<String> {
    match *kind {
        MeasurementKind::GnssPosition { position, std_m } => {
            let hdop = std_m / coxswain_drivers::gnss0183::DEFAULT_UERE_M;
            Some(sentence(&format!(
                "GPGGA,120000.00,{},{},1,10,{hdop:.2},10.0,M,0.0,M,,",
                deg_min(position.lat_rad.to_degrees(), 2, 'N', 'S'),
                deg_min(position.lon_rad.to_degrees(), 3, 'E', 'W'),
            )))
        }
        MeasurementKind::Heading { heading_rad, .. } => Some(sentence(&format!(
            "GPHDT,{:.2},T",
            heading_rad.to_degrees().rem_euclid(360.0)
        ))),
        _ => None,
    }
}

/// The boat, in real time until `stop`: the sim stepped every 20 ms, each
/// measurement sent as its own datagram the moment it is due.
fn plant(
    manifest: &coxswain_manifest::CompiledManifest,
    stop: Arc<AtomicBool>,
) -> std::thread::JoinHandle<u64> {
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
    sim.add_gnss(id("sim_gnss"), GnssModel::new(5.0, 0.5));
    sim.add_heading(
        id("sim_heading"),
        HeadingModel::new(10.0, 0.2_f64.to_radians()),
    );
    std::thread::spawn(move || {
        let socket = UdpSocket::bind(HOST).expect("bind the bench host's address");
        let step = Duration::from_millis(20);
        let mut next = Instant::now();
        let mut sent = 0;
        while !stop.load(Ordering::Relaxed) {
            for m in sim.step(step) {
                if let Some(line) = nmea(&m.kind) {
                    // Before the board's network is up, nobody listens.
                    if socket.send_to(line.as_bytes(), BOARD).is_ok() {
                        sent += 1;
                    }
                }
            }
            next += step;
            std::thread::sleep(next.saturating_duration_since(Instant::now()));
        }
        sent
    })
}

/// Metres between two points, flat-earth: they are metres apart.
fn distance_m(lat_a: f64, lon_a: f64, lat_b: f64, lon_b: f64) -> f64 {
    let r = 6_371_000.0;
    let dn = (lat_a - lat_b).to_radians() * r;
    let de = (lon_a - lon_b).to_radians() * r * lat_a.to_radians().cos();
    dn.hypot(de)
}

#[test]
fn simulated_gnss_and_heading_over_udp_bring_the_estimator_up() {
    let Some(()) = require_h753_eth("h753_sensors") else {
        return;
    };

    let manifest = coxswain_manifest::compile(HIL).unwrap();
    let base = manifest.keelson.base_path.as_str().to_string();
    let entity = manifest.vessel_id.as_str().to_string();
    let dir = scratch_dir("h753_sensors");
    write_bank(&dir, "bank_a.bin", BANK_A, &Content::Blob(blob(HIL)));
    write_bank(&dir, "bank_b.bin", BANK_B, &Content::Erased);
    let elf = build_h753_bench_bin(
        "conn",
        &[(
            "COXSWAIN_CONN_EXIT_AFTER_TICKS",
            &EXIT_AFTER_TICKS.to_string(),
        )],
    );

    let (_zenohd, client) = Zenohd::start(ENDPOINT);
    let mut observer = Observer::new(client, &base, &entity);
    let health = observer.subscribe_health().unwrap();
    let events = observer.subscribe_conn_events().unwrap();
    let states = observer.subscribe_state().unwrap();
    let logs = observer.subscribe_logs().unwrap();

    let stop = Arc::new(AtomicBool::new(false));
    let plant = plant(&manifest, stop.clone());
    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    // No fix at the first tick: the position failsafe, as on any node
    // without sensors. Then the fixes arrive and it clears.
    let cleared = loop {
        let e = events
            .recv_timeout(TIMEOUT)
            .expect("the position failsafe never cleared");
        if e.cause == ConnEventCause::Failsafe && e.failsafe == Failsafe::None {
            break e;
        }
        assert_eq!(
            (e.cause, e.failsafe),
            (ConnEventCause::Failsafe, Failsafe::PositionDegraded),
            "{e:?}"
        );
    };
    assert_eq!(cleared.conn, ConnState::Unheld);
    assert!(!cleared.armed);

    // The fused state, under coxswain/estimator, where the boat is.
    let (mut position, mut heading) = (None, None);
    let deadline = Instant::now() + TIMEOUT;
    while position.is_none() || heading.is_none() {
        let remaining = deadline
            .checked_duration_since(Instant::now())
            .expect("no fused state from the board");
        match states.recv_timeout(remaining).expect("no fused state") {
            StateUpdate::Position {
                source_id,
                lat_deg,
                lon_deg,
                ..
            } if source_id == "coxswain/estimator" => position = Some((lat_deg, lon_deg)),
            StateUpdate::Heading {
                source_id,
                heading_deg,
                ..
            } if source_id == "coxswain/estimator" => heading = Some(heading_deg),
            _ => {}
        }
    }
    let (lat, lon) = position.unwrap();
    let off_m = distance_m(
        lat,
        lon,
        ORIGIN.lat_rad.to_degrees(),
        ORIGIN.lon_rad.to_degrees(),
    );
    let heading_err = (heading.unwrap() - HEADING_DEG).abs();
    eprintln!("h753_sensors: fused position {off_m:.2} m off, heading {heading_err:.2} deg off");
    // GNSS at 0.5 m 1-sigma and 5 Hz, heading at 0.2 deg and 10 Hz.
    assert!(off_m < 2.0, "fused position {off_m:.2} m from the boat");
    assert!(heading_err < 1.0, "fused heading {heading_err:.2} deg off");

    let update = health.recv_timeout(TIMEOUT).expect("no entity_health");
    assert!(!update.armed, "{update:?}");

    let (status, raw) = board_run.join().unwrap();
    stop.store(true, Ordering::Relaxed);
    let sent = plant.join().unwrap();
    assert!(
        status.success(),
        "conn exited with {status:?}; raw output:\n{raw}"
    );
    eprintln!("h753_sensors: the plant sent {sent} sentences");
    if let Some(timing) = raw.lines().find(|l| l.contains("TIMING ")) {
        eprintln!("h753_sensors: {}", timing.trim());
    }
    let lines: Vec<String> = logs.try_iter().map(|l| l.message).collect();
    assert!(
        raw.contains("LOG info bus sim_udp: listening on UDP 10110"),
        "raw output:\n{raw}"
    );
    assert!(
        !raw.contains("measurement rejected")
            && !raw.contains("sentence rejected")
            && !raw.contains("queue full")
            && !raw.contains("not the pinned sender"),
        "raw output:\n{raw}"
    );
    // The estimator is healthy on RTT too: nominal, no failsafe.
    assert!(
        raw.lines()
            .any(|l| l.contains("level=nominal failsafe=none")),
        "raw output:\n{raw}\nlog lines: {lines:#?}"
    );
}
