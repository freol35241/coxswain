//! The conn node's wall clock from GNSS (D-044), hardware in the loop: the
//! simulated receiver's RMC carries this host's UTC (tests/common/hil.rs),
//! and GNSS outranks NTP.
//!
//! The board runs the HIL manifest with an SNTP server added, one that is
//! an hour wrong. What it checks: the board first takes NTP's time (its
//! `entity_health` says `ntp` and stamps an hour ahead); once the plant
//! sends fixes, GNSS replaces it at once, though NTP's offset is fresh
//! (the health says `gnss`, the stamps are this host's time), and stays.
//!
//! Opt-in like h753_sensors: `COXSWAIN_H753_PROBE=1` and
//! `COXSWAIN_H753_ETH=1`, and zenohd on PATH. Rewrites program flash and
//! both manifest banks.

mod common;
use common::{
    BANK_A, BANK_B, BENCH_ZENOH_ENDPOINT as ENDPOINT, Content, Zenohd, blob, build_h753_bench_bin,
    require_h753_eth, run_on_h753, scratch_dir, sntp_server, unix_now_s, write_bank,
};

use std::net::UdpSocket;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, UNIX_EPOCH};

use common::hil::{self, utc_fields};
use coxswain_keelson::keys::{self, COXSWAIN, subject};
use coxswain_keelson::proto::{core as kcore, keelson};
use prost::Message;
use zenoh::Wait;

const HIL: &str = include_str!("hil.toml");
const SNTP: &str = "10.10.20.1:12324";
/// How wrong the bench's SNTP server is.
const NTP_OFFSET_S: f64 = 3600.0;
const EXIT_AFTER_TICKS: u32 = 400;
const TIMEOUT: Duration = Duration::from_secs(60);
/// Bench link, same host: a stamp further off than this is not the source.
const STAMP_TOLERANCE_S: f64 = 1.0;

fn manifest() -> String {
    format!(
        "{HIL}\n[keelson]\nconnect = \"{ENDPOINT}\"\n\n[conn_node.network]\n\
         address = \"10.10.20.2/24\"\nntp = \"{SNTP}\"\n"
    )
}

/// The next `entity_health` whose clock says something other than
/// unsynced: its clock detail, and its stamp minus this host's time.
fn next_synced(
    sub: &zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>,
) -> (String, f64) {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        let sample = sub
            .recv_timeout(left)
            .expect("subscriber closed")
            .expect("no synced entity_health");
        let received_at = unix_now_s();
        let envelope = kcore::Envelope::decode(sample.payload().to_bytes().as_ref()).unwrap();
        let health = keelson::EntityHealth::decode(envelope.payload.as_slice()).unwrap();
        let clock = health
            .sources
            .iter()
            .find(|s| s.name == "conn_node")
            .and_then(|s| s.subjects.iter().find(|s| s.name == "clock"))
            .and_then(|s| s.checks.first())
            .map(|c| c.detail.clone())
            .expect("conn_node/clock check");
        if clock != "unsynced" {
            let at = envelope.enclosed_at.unwrap();
            let stamp = at.seconds as f64 + f64::from(at.nanos) * 1e-9;
            return (clock, stamp - received_at);
        }
    }
}

#[test]
fn utc_fields_are_nmea_time_and_date() {
    let at = |s: u64, ms: u64| UNIX_EPOCH + Duration::from_millis(s * 1000 + ms);
    assert_eq!(
        utc_fields(at(1_797_841_800, 250)),
        ("083000.25".into(), "211226".into())
    );
    assert_eq!(
        utc_fields(at(1_709_164_799, 999)),
        ("235959.99".into(), "280224".into())
    );
    assert_eq!(
        utc_fields(at(1_709_164_800, 0)),
        ("000000.00".into(), "290224".into())
    );
}

#[test]
fn gnss_time_outranks_ntp_on_nucleo_h753() {
    let Some(()) = require_h753_eth("h753_gnss_time") else {
        return;
    };

    let source = manifest();
    let compiled = coxswain_manifest::compile(&source).unwrap();
    let base = compiled.keelson.base_path.as_str().to_string();
    let entity = compiled.vessel_id.as_str().to_string();
    let dir = scratch_dir("h753_gnss_time");
    write_bank(&dir, "bank_a.bin", BANK_A, &Content::Blob(blob(&source)));
    write_bank(&dir, "bank_b.bin", BANK_B, &Content::Erased);
    let elf = build_h753_bench_bin(
        "conn",
        &[(
            "COXSWAIN_CONN_EXIT_AFTER_TICKS",
            &EXIT_AFTER_TICKS.to_string(),
        )],
    );

    let stop = Arc::new(());
    let socket = UdpSocket::bind(SNTP).expect("bind the bench SNTP port");
    let server = {
        let stop = stop.clone();
        let peers = Arc::new(Mutex::new(Vec::new()));
        std::thread::spawn(move || sntp_server(socket, peers, stop, NTP_OFFSET_S))
    };

    let (_zenohd, client) = Zenohd::start(ENDPOINT);
    let sub = client
        .declare_subscriber(keys::pubsub_key(
            &base,
            &entity,
            subject::ENTITY_HEALTH,
            COXSWAIN,
        ))
        .wait()
        .unwrap();
    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    // No receiver yet: NTP's time, an hour ahead.
    let (clock, off) = next_synced(&sub);
    eprintln!("h753_gnss_time: first synced by {clock}, stamp {off:+.3} s off this host");
    assert_eq!(clock, "ntp");
    assert!(
        (off - NTP_OFFSET_S).abs() < STAMP_TOLERANCE_S,
        "stamp {off:.3} s off, not NTP's {NTP_OFFSET_S} s"
    );

    // The receiver comes up: GNSS replaces the fresh NTP offset.
    let plant = hil::start(&compiled, false);
    let (clock, off) = loop {
        let (clock, off) = next_synced(&sub);
        if clock != "ntp" {
            break (clock, off);
        }
    };
    eprintln!("h753_gnss_time: then {clock}, stamp {off:+.3} s off this host");
    assert_eq!(clock, "gnss");
    assert!(off.abs() < STAMP_TOLERANCE_S, "stamp {off:.3} s off");

    // And keeps it: every later sample says gnss, on this host's time.
    let mut later = 0;
    let until = Instant::now() + Duration::from_secs(8);
    while Instant::now() < until {
        let (clock, off) = next_synced(&sub);
        assert_eq!(clock, "gnss");
        assert!(off.abs() < STAMP_TOLERANCE_S, "stamp {off:.3} s off");
        later += 1;
    }
    assert!(later >= 5, "{later} samples in 8 s");

    let (status, raw) = board_run.join().unwrap();
    plant.stop();
    drop(stop);
    server.join().unwrap();
    assert!(
        status.success(),
        "conn exited with {status:?}; raw output:\n{raw}"
    );
    assert!(raw.contains("CLOCK ntp synced"), "raw output:\n{raw}");
    let line = raw
        .lines()
        .find(|l| l.contains("CLOCK gnss synced"))
        .unwrap_or_else(|| panic!("no GNSS sync; raw output:\n{raw}"));
    let step_ms: f64 = line
        .rsplit("step_ms=")
        .next()
        .and_then(|s| s.split_whitespace().next())
        .and_then(|s| s.parse().ok())
        .unwrap_or_else(|| panic!("{line}"));
    eprintln!("h753_gnss_time: {}", line.trim());
    assert!(
        (step_ms + NTP_OFFSET_S * 1000.0).abs() < STAMP_TOLERANCE_S * 1000.0,
        "{line}"
    );
    assert_eq!(
        raw.matches("CLOCK gnss synced").count(),
        1,
        "said once, not per sentence; raw output:\n{raw}"
    );
    assert!(
        raw.contains("LOG info clock: synced by GNSS, was ntp, step"),
        "raw output:\n{raw}"
    );
    if let Some(timing) = raw.lines().find(|l| l.contains("TIMING ")) {
        eprintln!("h753_gnss_time: {}", timing.trim());
    }
}
