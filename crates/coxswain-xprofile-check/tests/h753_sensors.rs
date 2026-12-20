//! Sensors into the conn node, hardware in the loop (TASKS Phase 8): the
//! bench host plays the boat. coxswain-sim runs it in real time and sends
//! what its GNSS and heading sensors measure as NMEA 0183 over UDP, from
//! the host's bench address to the board's port, as a receiver behind an
//! NMEA-to-UDP gateway would (tests/common/hil.rs). The board runs the HIL
//! manifest (tests/hil.toml); its actuator link is h753_outputs' to check.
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

use std::time::{Duration, Instant};

use common::hil::{self, HEADING_DEG, ORIGIN, distance_m};
use coxswain_contract::ConnState;
use coxswain_keelson::{ConnEventCause, Failsafe, Observer, StateUpdate};

const HIL: &str = include_str!("hil.toml");
const TIMEOUT: Duration = Duration::from_secs(60);
const EXIT_AFTER_TICKS: u32 = 200;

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

    let plant = hil::start(&manifest, false);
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
    let sent = plant.stop().sentences;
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
