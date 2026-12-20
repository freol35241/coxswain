//! A station commands the conn node over Keelson, hardware in the loop
//! (TASKS Phase 8, D-041, D-047): the loop closed in behaviour. The bench
//! host's helm station (hosted's own `StationClient`, as any station would
//! use) takes the conn with throttle and steering streams, arms, and
//! drives; the board's supervisor, allocation and actuator link move the
//! simulated boat (tests/common/hil.rs), whose sensors feed the board back.
//!
//! What it checks:
//! - the board refuses what it should, with hosted's codes: a stranger, an
//!   owner with no streams (no liveliness here), arming before the conn;
//! - take, arm and the streams move the boat forward and turn her;
//! - when the streams go silent the owner is lost, and the outputs go back
//!   to zero demand.
//!
//! Opt-in like h753_sensors: `COXSWAIN_H753_PROBE=1`,
//! `COXSWAIN_H753_ETH=1`, and zenohd on PATH. Rewrites program flash and
//! both manifest banks.

mod common;
use common::{
    BANK_A, BANK_B, BENCH_ZENOH_ENDPOINT as ENDPOINT, Content, Zenohd, blob, build_h753_bench_bin,
    require_h753_eth, run_on_h753, scratch_dir, write_bank,
};

use std::time::{Duration, Instant};

use coxswain_contract::{ClaimantId, ConnState};
use coxswain_keelson::proto::keelson::interfaces::vehicle_control::ControlAxis;
use coxswain_keelson::rpc::{Caller, Code};
use coxswain_keelson::{
    ConnEventCause, ControlAxisName, Error, Failsafe, Observer, StationClient, mapping,
};

use common::hil::{self, distance_m};

const HIL: &str = include_str!("hil.toml");
const TIMEOUT: Duration = Duration::from_secs(60);
const EXIT_AFTER_TICKS: u32 = 450;
/// hil.toml's station.
const HELM: &str = "bench-host/helm";
const HELM_ID: ClaimantId = ClaimantId(2);
const THROTTLE: &str = "thrust_pct";
const STEERING: &str = "rudder_pct";

fn refusal<T: std::fmt::Debug>(r: Result<T, Error>) -> (Code, String) {
    match r {
        Err(Error::Refused { code, why }) => (code, why),
        other => panic!("not refused: {other:?}"),
    }
}

fn streams() -> coxswain_keelson::proto::keelson::interfaces::vehicle_control::ControlAxisMapping {
    let axis = |subject: &str| ControlAxis {
        entity_id: "bench-host".into(),
        subject: subject.into(),
        source_id: "helm".into(),
        ..Default::default()
    };
    mapping([
        (ControlAxisName::Throttle, axis(THROTTLE)),
        (ControlAxisName::Steering, axis(STEERING)),
    ])
}

#[test]
fn a_station_takes_the_conn_and_drives_the_simulated_boat() {
    let Some(()) = require_h753_eth("h753_helm") else {
        return;
    };

    let manifest = coxswain_manifest::compile(HIL).unwrap();
    let base = manifest.keelson.base_path.as_str().to_string();
    let entity = manifest.vessel_id.as_str().to_string();
    let dir = scratch_dir("h753_helm");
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
    let mut observer = Observer::new(client.clone(), &base, &entity);
    let events = observer.subscribe_conn_events().unwrap();
    let helm =
        StationClient::new(client.clone(), &base, &entity, Caller::parse(HELM).unwrap()).unwrap();
    let stranger = StationClient::new(
        client.clone(),
        &base,
        &entity,
        Caller::parse("bench-host/stranger").unwrap(),
    )
    .unwrap();

    let plant = hil::start(&manifest, true);
    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    // The position failsafe clears once the fixes come: then the board is
    // up and serving.
    loop {
        let e = events
            .recv_timeout(TIMEOUT)
            .expect("the position failsafe never cleared");
        if e.cause == ConnEventCause::Failsafe && e.failsafe == Failsafe::None {
            break;
        }
    }

    // Refusals, with hosted's codes.
    let (code, why) = refusal(stranger.take_control(Some(streams())));
    assert_eq!(code, Code::PermissionDenied, "{why}");
    assert_eq!(why, "caller is not declared");
    let (code, why) = refusal(helm.take_control(None));
    assert_eq!(code, Code::InvalidState, "{why}");
    assert!(why.contains("nothing would show it lost"), "{why}");
    let (code, why) = refusal(helm.arm(true));
    assert_eq!(code, Code::PermissionDenied, "{why}");

    // Take with streams, and keep them coming from now: their silence is
    // what loses the owner.
    let state = helm.take_control(Some(streams())).unwrap();
    assert_eq!(state.owner.map(|o| o.caller).as_deref(), Some(HELM));
    let publish_until = |end: Instant, throttle: f32, steering: f32| {
        while Instant::now() < end {
            helm.publish_percent(THROTTLE, throttle).unwrap();
            helm.publish_percent(STEERING, steering).unwrap();
            std::thread::sleep(Duration::from_millis(100));
        }
    };
    publish_until(Instant::now() + Duration::from_millis(500), 0.0, 0.0);
    let armed = helm.arm(true).unwrap();
    assert_eq!(armed.result, 1, "arm: {armed:?}");
    let drive_from = Instant::now();
    publish_until(drive_from + Duration::from_secs(12), 60.0, 15.0);
    let drive_to = Instant::now();

    // Silence: the owner is lost, and the conn with it.
    let lost = loop {
        let e = events
            .recv_timeout(Duration::from_secs(5))
            .expect("the conn was not lost after the streams went silent");
        if e.conn == ConnState::Unheld && e.previous_holder == Some(HELM_ID) {
            break e;
        }
    };
    let silent_from = drive_to;
    std::thread::sleep(Duration::from_secs(2));

    let (status, raw) = board_run.join().unwrap();
    let report = plant.stop();
    assert!(
        status.success(),
        "conn exited with {status:?}; raw output:\n{raw}"
    );
    eprintln!(
        "h753_helm: conn lost by {:?} / {:?}",
        lost.cause, lost.failsafe
    );

    // The boat moved and turned while driven.
    let at = |when: Instant| {
        report
            .track
            .iter()
            .min_by_key(|(t, _)| t.max(&when).duration_since(*t.min(&when)))
            .expect("no track")
            .1
    };
    let (start, end) = (at(drive_from), at(drive_to));
    // Along the way she went, which a turn does not shorten.
    let moved: f64 = report
        .track
        .windows(2)
        .filter(|w| w[0].0 >= drive_from && w[1].0 <= drive_to)
        .map(|w| {
            let (a, b) = (w[0].1.pose.position, w[1].1.pose.position);
            distance_m(
                a.lat_rad.to_degrees(),
                a.lon_rad.to_degrees(),
                b.lat_rad.to_degrees(),
                b.lon_rad.to_degrees(),
            )
        })
        .sum();
    let turned = (end.pose.heading_rad - start.pose.heading_rad)
        .to_degrees()
        .rem_euclid(360.0);
    let turned = if turned > 180.0 {
        turned - 360.0
    } else {
        turned
    };
    let top_speed = report
        .track
        .iter()
        .map(|(_, s)| s.velocity.surge_mps)
        .fold(0.0, f64::max);
    eprintln!(
        "h753_helm: driven 12 s: moved {moved:.1} m, turned {turned:.1} deg, top surge {top_speed:.2} m/s; {} lines",
        report.lines.len()
    );
    assert!(moved > 5.0, "moved only {moved:.1} m");
    // How much, not which way: at these speeds, under the rudder's 0.5 m/s
    // floor, the example hull turns against the yaw demand in the
    // simulator alone too (allocation and coxswain-sim, no board), so the
    // direction is the model's to answer for, not this link's.
    assert!(turned.abs() > 10.0, "turned only {turned:.1} deg");

    // The thruster was driven, and back at zero demand once the owner was
    // lost (the far end centres on silence, but the board must not rely
    // on it).
    let driven = report
        .lines
        .iter()
        .filter(|l| l.at > drive_from && l.at < drive_to)
        .any(|l| l.us[0] > 1550);
    assert!(driven, "no thrust on the wire while driven");
    let settled = silent_from + Duration::from_secs(3);
    let after: Vec<_> = report.lines.iter().filter(|l| l.at > settled).collect();
    assert!(!after.is_empty(), "no lines after the owner was lost");
    assert!(
        after.iter().all(|l| l.us == [1500, 1500]),
        "not zero demand after the owner was lost: {:?}",
        after.iter().find(|l| l.us != [1500, 1500])
    );

    assert!(
        raw.contains("LOG info call control_ownership/take from bench-host/helm: done"),
        "raw output:\n{raw}"
    );
    assert!(
        raw.contains("LOG info streams: throttle from"),
        "raw output:\n{raw}"
    );
    if let Some(timing) = raw.lines().find(|l| l.contains("TIMING ")) {
        eprintln!("h753_helm: {}", timing.trim());
    }
}
