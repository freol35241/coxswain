//! The conn node's encoding against the hosted adapter's, byte for byte:
//! coxswain-keelson (prost) builds the reference message for the same
//! inputs, and this crate must produce exactly its encoding.

use std::time::{Duration, SystemTime, UNIX_EPOCH};

use coxswain_contract::{
    ArmingState, ClaimantId, ConnState, EstimatorHealth, HealthLevel, Setpoint,
};
use coxswain_keelson::proto::{core as kcore, coxswain as cx, keelson};
use coxswain_keelson::{Failsafe, IoHealth, SupervisorHealth, health_message, log_message};
use coxswain_keelson_wire::{
    ClockSource, ClockStatus, ConnCause, ConnChange, ConnNodeHealth, Level, WallTime, Writer,
    conn_event, conn_state, entity_health, log, manifest_info, pubsub_key, seal,
};
use coxswain_supervisor::{Directive, FailsafeCause};
use prost::Message;

const T: WallTime = WallTime {
    seconds: 1_766_145_600,
    nanos: 123_456_789,
};

fn t_wall() -> SystemTime {
    UNIX_EPOCH + Duration::new(T.seconds as u64, T.nanos as u32)
}

fn envelope(payload: Vec<u8>) -> Vec<u8> {
    kcore::Envelope {
        enclosed_at: Some(prost_types::Timestamp {
            seconds: T.seconds,
            nanos: T.nanos,
        }),
        payload,
    }
    .encode_to_vec()
}

fn sealed(
    body: impl FnOnce(&mut Writer<'_>) -> Result<(), coxswain_keelson_wire::Overflow>,
) -> Vec<u8> {
    let mut buf = [0u8; 2048];
    let n = seal(&mut buf, T, body).expect("fits");
    buf[..n].to_vec()
}

fn failsafe_wire(f: Option<FailsafeCause>) -> Failsafe {
    match f {
        None => Failsafe::None,
        Some(FailsafeCause::Stop) => Failsafe::Stop,
        Some(FailsafeCause::CriticalVoltage) => Failsafe::CriticalVoltage,
        Some(FailsafeCause::PositionDegraded) => Failsafe::PositionDegraded,
        Some(FailsafeCause::GeofenceBreach) => Failsafe::GeofenceBreach,
        Some(FailsafeCause::ClaimantLost) => Failsafe::ClaimantLost,
    }
}

fn directive(
    conn: ConnState,
    arming: ArmingState,
    failsafe: Option<FailsafeCause>,
    flags: (bool, bool, bool),
) -> Directive {
    Directive {
        setpoint: Setpoint::Idle,
        arming,
        conn,
        failsafe,
        low_voltage: flags.0,
        power_stale: flags.1,
        stop_silent: flags.2,
    }
}

/// The conn_node source as prost would build it.
fn conn_node_source(node: &ConnNodeHealth<'_>) -> keelson::SourceHealth {
    let nominal = keelson::HealthLevel::HealthNominal as i32;
    let degraded = keelson::HealthLevel::HealthDegraded as i32;
    let clock_level = if node.clock.source == ClockSource::Unsynced {
        degraded
    } else {
        nominal
    };
    let mode_level = if node.safe_mode { degraded } else { nominal };
    let holdover = if node.clock.holdover { " holdover" } else { "" };
    keelson::SourceHealth {
        name: "conn_node".into(),
        level: clock_level.min(mode_level),
        subjects: vec![
            keelson::SubjectHealth {
                name: "clock".into(),
                level: clock_level,
                measured_publication_rate_hz: 0.0,
                checks: vec![keelson::CheckResult {
                    name: "source".into(),
                    level: clock_level,
                    detail: format!("{}{holdover}", node.clock.source.name()),
                }],
            },
            keelson::SubjectHealth {
                name: "mode".into(),
                level: mode_level,
                measured_publication_rate_hz: 0.0,
                checks: vec![keelson::CheckResult {
                    name: "mode".into(),
                    level: mode_level,
                    detail: node.mode.into(),
                }],
            },
        ],
    }
}

fn health_case(h: EstimatorHealth, d: Directive, node: ConnNodeHealth<'_>) {
    let mut reference = health_message(
        t_wall(),
        &h,
        &d.conn,
        d.arming,
        SupervisorHealth {
            low_voltage: d.low_voltage,
            power_stale: d.power_stale,
            failsafe: failsafe_wire(d.failsafe),
            stop_silent: d.stop_silent,
        },
        IoHealth::default(),
    );
    reference.sources.push(conn_node_source(&node));
    let ours = sealed(|w| entity_health(w, T, &h, &d, &node));
    assert_eq!(
        ours,
        envelope(reference.encode_to_vec()),
        "{h:?} {d:?} {node:?}"
    );
}

fn estimator(level: HealthLevel, stale: (bool, bool, bool), std: (f64, f64)) -> EstimatorHealth {
    EstimatorHealth {
        level,
        position_std_m: std.0,
        heading_std_rad: std.1,
        gnss_stale: stale.0,
        heading_stale: stale.1,
        yaw_rate_stale: stale.2,
        fix: None,
    }
}

#[test]
fn entity_health_matches_the_hosted_encoding() {
    let unsynced = ClockStatus {
        source: ClockSource::Unsynced,
        holdover: false,
    };
    let gnss_holdover = ClockStatus {
        source: ClockSource::Gnss,
        holdover: true,
    };
    let normal = ConnNodeHealth {
        clock: unsynced,
        mode: "normal",
        safe_mode: false,
    };
    let safe = ConnNodeHealth {
        clock: gnss_holdover,
        mode: "safe reason=watchdog-reset",
        safe_mode: true,
    };
    let held = ConnState::Held(ClaimantId(3));

    // A node with no sensors, as on the bench.
    health_case(
        estimator(
            HealthLevel::Fault,
            (true, true, true),
            (f64::INFINITY, f64::NAN),
        ),
        directive(
            ConnState::Unheld,
            ArmingState::Disarmed,
            Some(FailsafeCause::PositionDegraded),
            (false, false, false),
        ),
        normal,
    );
    // Healthy, held, armed.
    health_case(
        estimator(HealthLevel::Nominal, (false, false, false), (0.8, 0.0123)),
        directive(held, ArmingState::Armed, None, (false, false, false)),
        normal,
    );
    // Every supervisor flag set, every failsafe cause.
    for f in [
        FailsafeCause::Stop,
        FailsafeCause::CriticalVoltage,
        FailsafeCause::GeofenceBreach,
        FailsafeCause::ClaimantLost,
    ] {
        health_case(
            estimator(HealthLevel::Degraded, (false, true, false), (12.5, 0.5)),
            directive(held, ArmingState::Disarmed, Some(f), (true, true, true)),
            safe,
        );
    }
}

#[test]
fn conn_state_matches_the_hosted_encoding() {
    for (conn, arming) in [
        (ConnState::Unheld, ArmingState::Disarmed),
        (ConnState::Held(ClaimantId(0)), ArmingState::Disarmed),
        (ConnState::Held(ClaimantId(700)), ArmingState::Armed),
    ] {
        let (held, holder) = match conn {
            ConnState::Unheld => (false, 0),
            ConnState::Held(id) => (true, u32::from(id.0)),
        };
        let reference = cx::ConnStateMsg {
            held,
            holder,
            armed: arming == ArmingState::Armed,
        };
        let ours = sealed(|w| conn_state(w, conn, arming));
        assert_eq!(
            ours,
            envelope(reference.encode_to_vec()),
            "{conn:?} {arming:?}"
        );
    }
}

#[test]
fn manifest_info_matches_the_hosted_encoding() {
    let sha: [u8; 32] = core::array::from_fn(|i| (i * 37) as u8);
    for (revision, self_sufficient) in [(0, false), (7, true), (u32::MAX, true)] {
        let reference = cx::ManifestInfo {
            sha256: sha.to_vec(),
            revision,
            self_sufficient,
            io_source: "buses".into(),
        };
        let ours = sealed(|w| manifest_info(w, &sha, revision, self_sufficient));
        assert_eq!(ours, envelope(reference.encode_to_vec()));
    }
}

#[test]
fn keys_match_the_hosted_keys() {
    let ours = pubsub_key::<96>("keelson", "vessel-1", "entity_health", "coxswain").unwrap();
    assert_eq!(
        ours.as_str(),
        coxswain_keelson::keys::pubsub_key("keelson", "vessel-1", "entity_health", "coxswain")
    );
    assert!(pubsub_key::<8>("keelson", "vessel-1", "entity_health", "coxswain").is_err());
}

#[test]
fn a_short_buffer_is_an_error_not_a_panic() {
    let h = estimator(HealthLevel::Fault, (true, true, true), (1.0, 1.0));
    let d = directive(
        ConnState::Unheld,
        ArmingState::Disarmed,
        None,
        (false, false, false),
    );
    let node = ConnNodeHealth {
        clock: ClockStatus {
            source: ClockSource::Unsynced,
            holdover: false,
        },
        mode: "normal",
        safe_mode: false,
    };
    let full = sealed(|w| entity_health(w, T, &h, &d, &node)).len();
    for size in 0..full {
        let mut buf = vec![0u8; size];
        assert!(seal(&mut buf, T, |w| entity_health(w, T, &h, &d, &node)).is_err());
    }
}

#[test]
fn conn_event_matches_the_hosted_encoding() {
    use coxswain_keelson::ConnEventCause as Wire;
    let causes = [
        (ConnCause::Granted, Wire::Granted),
        (ConnCause::Preempted, Wire::Preempted),
        (ConnCause::Released, Wire::Released),
        (ConnCause::HandedOver, Wire::HandedOver),
        (ConnCause::HolderLost, Wire::HolderLost),
        (ConnCause::Armed, Wire::Armed),
        (ConnCause::Disarmed, Wire::Disarmed),
        (ConnCause::Stopped, Wire::Stopped),
        (ConnCause::Failsafe, Wire::Failsafe),
    ];
    let failsafes = [
        None,
        Some(FailsafeCause::Stop),
        Some(FailsafeCause::CriticalVoltage),
        Some(FailsafeCause::PositionDegraded),
        Some(FailsafeCause::GeofenceBreach),
        Some(FailsafeCause::ClaimantLost),
    ];
    let holders = [
        (ConnState::Unheld, None),
        (ConnState::Held(ClaimantId(2)), Some(ClaimantId(0))),
        (ConnState::Held(ClaimantId(0)), Some(ClaimantId(700))),
    ];
    for (cause, wire) in causes {
        for failsafe in failsafes {
            for (conn, previous_holder) in holders {
                for arming in [ArmingState::Disarmed, ArmingState::Armed] {
                    let change = ConnChange {
                        conn,
                        arming,
                        previous_holder,
                        cause,
                        failsafe,
                    };
                    let (held, holder) = match conn {
                        ConnState::Unheld => (false, 0),
                        ConnState::Held(id) => (true, u32::from(id.0)),
                    };
                    let reference = cx::ConnEventMsg {
                        held,
                        holder,
                        armed: arming == ArmingState::Armed,
                        had_holder: previous_holder.is_some(),
                        previous_holder: previous_holder.map_or(0, |id| u32::from(id.0)),
                        cause: wire as i32,
                        failsafe: failsafe_wire(failsafe) as i32,
                    };
                    let ours = sealed(|w| conn_event(w, &change));
                    assert_eq!(ours, envelope(reference.encode_to_vec()), "{change:?}");
                }
            }
        }
    }
}

#[test]
fn log_matches_the_hosted_encoding() {
    use coxswain_keelson::proto::foxglove::log::Level as Reference;
    let levels = [
        (Level::Debug, Reference::Debug),
        (Level::Info, Reference::Info),
        (Level::Warning, Reference::Warning),
        (Level::Error, Reference::Error),
        (Level::Fatal, Reference::Fatal),
    ];
    let logged = WallTime {
        seconds: 1_766_145_590,
        nanos: 7,
    };
    let logged_wall = UNIX_EPOCH + Duration::new(logged.seconds as u64, logged.nanos as u32);
    // Empty strings and a zero line are omitted, as proto3 omits them.
    let lines = [
        (
            "uplink up tcp/10.10.20.1:7447",
            "conn_node",
            "src/bin/conn.rs",
            471,
        ),
        ("", "", "", 0),
        ("ünïcode", "hosted", "", u32::MAX),
    ];
    for (level, reference_level) in levels {
        for (message, name, file, line) in lines {
            let reference = log_message(logged_wall, reference_level, message, name, file, line);
            let ours = sealed(|w| log(w, logged, level, message, name, file, line));
            assert_eq!(
                ours,
                envelope(reference.encode_to_vec()),
                "{level:?} {message:?}"
            );
        }
    }
}

#[test]
fn state_matches_the_hosted_encoding() {
    use coxswain_contract::{BodyVelocity, GeoPoint, Pose, Timestamp, VesselState};
    use coxswain_keelson::state_messages;
    use coxswain_keelson_wire::{heading_true_north_deg, location_fix};
    let mut covariance = [[0.0; 6]; 6];
    covariance[0][0] = 1.5;
    covariance[1][1] = 2.25;
    covariance[0][1] = -0.25;
    covariance[1][0] = -0.25;
    for (lat, lon, psi) in [
        (57.7, 11.9, 0.3),
        (-33.9, -151.2, -0.1),
        (0.0, 0.0, 0.0),
        (12.0, 0.0, 7.0),
        (1.0, 2.0, -6.4),
    ] {
        let s = VesselState {
            t: Timestamp::from_nanos(5),
            pose: Pose {
                position: GeoPoint {
                    lat_rad: f64::to_radians(lat),
                    lon_rad: f64::to_radians(lon),
                },
                heading_rad: psi,
            },
            velocity: BodyVelocity {
                surge_mps: 1.0,
                sway_mps: 0.0,
                yaw_rate_radps: 0.0,
            },
            covariance,
        };
        let (fix, heading) = state_messages(t_wall(), &s);
        assert_eq!(
            sealed(|w| location_fix(w, T, &s)),
            envelope(fix.encode_to_vec()),
            "{lat} {lon}"
        );
        assert_eq!(
            sealed(|w| heading_true_north_deg(w, T, &s)),
            envelope(heading.encode_to_vec()),
            "{psi}"
        );
    }
}
