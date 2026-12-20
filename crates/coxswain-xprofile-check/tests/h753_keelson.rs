//! The conn node's Keelson telemetry on the real NUCLEO-H753ZI (D-043,
//! D-044), read the way any Keelson consumer of a hosted vessel reads it.
//!
//! The board, commissioned with the example manifest, publishes through
//! zenohd on the bench link; this test subscribes with coxswain-keelson's
//! `Observer` and decodes the rest with its protobuf types. What it checks:
//! the hosted reader accepts the board's `entity_health`; the board's
//! estimator, supervisor and conn_node sources say what a node with no
//! sensors should; the clock reports unsynced and stamps uptime from the
//! epoch; `conn_state` and `manifest` match the manifest written; the
//! one conn change a sensorless node makes, the position failsafe at its
//! first tick, arrives as a `conn_event` once the uplink is up, stamped
//! with the time it happened; and the node's log (D-046): the lines logged
//! before the uplink was up arrive once it is, in order and stamped when
//! logged, and the debug line the manifest's default level leaves out does
//! not, though RTT has it.
//!
//! Opt-in like h753_net: `COXSWAIN_H753_PROBE=1` and `COXSWAIN_H753_ETH=1`,
//! and zenohd on PATH. Rewrites program flash and both manifest banks.

mod common;
use common::{
    BANK_A, BANK_B, BENCH_ZENOH_ENDPOINT as ENDPOINT, Content, EXAMPLE, Zenohd, blob,
    build_h753_bench_bin, require_h753_eth, run_on_h753, scratch_dir, write_bank,
};

use std::time::{Duration, UNIX_EPOCH};

use coxswain_contract::ConnState;
use coxswain_keelson::keys::{self, COXSWAIN, subject};
use coxswain_keelson::proto::foxglove::log::Level;
use coxswain_keelson::proto::{core as kcore, coxswain as cx, keelson};
use coxswain_keelson::{ConnEventCause, Failsafe, LogUpdate, Observer};
use prost::Message;
use zenoh::Wait;

const FIRST_TIMEOUT: Duration = Duration::from_secs(60);
/// Long enough to flash, boot, connect and publish a few times.
const EXIT_AFTER_TICKS: u32 = 150;

/// The next sample on `sub`, opened from its envelope: (enclosed_at
/// seconds, payload).
fn next(
    sub: &zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>,
    what: &str,
) -> (i64, Vec<u8>) {
    let sample = sub
        .recv_timeout(FIRST_TIMEOUT)
        .expect("subscriber closed")
        .unwrap_or_else(|| panic!("no {what} from the board"));
    let envelope = kcore::Envelope::decode(sample.payload().to_bytes().as_ref())
        .unwrap_or_else(|e| panic!("{what}: not a core.Envelope: {e}"));
    let enclosed_at = envelope
        .enclosed_at
        .unwrap_or_else(|| panic!("{what}: envelope without enclosed_at"));
    (enclosed_at.seconds, envelope.payload)
}

fn check<'a>(health: &'a keelson::EntityHealth, source: &str, check: &str) -> &'a str {
    health
        .sources
        .iter()
        .find(|s| s.name == source)
        .and_then(|s| {
            s.subjects
                .iter()
                .flat_map(|subj| &subj.checks)
                .find(|c| c.name == check)
        })
        .map(|c| c.detail.as_str())
        .unwrap_or_else(|| panic!("no {source}/{check} check in {health:?}"))
}

#[test]
fn keelson_telemetry_from_nucleo_h753_reads_like_a_hosted_vessel() {
    let Some(()) = require_h753_eth("h753_keelson") else {
        return;
    };

    let blob = blob(EXAMPLE);
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    let base = manifest.keelson.base_path.as_str().to_string();
    let entity = manifest.vessel_id.as_str().to_string();

    let dir = scratch_dir("h753_keelson");
    write_bank(&dir, "bank_a.bin", BANK_A, &Content::Blob(blob.clone()));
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
    let health_updates = observer.subscribe_health().unwrap();
    let conn_events = observer.subscribe_conn_events().unwrap();
    let logs = observer.subscribe_logs().unwrap();
    let sub = |subj: &str| {
        client
            .declare_subscriber(keys::pubsub_key(&base, &entity, subj, COXSWAIN))
            .wait()
            .unwrap()
    };
    let health_sub = sub(subject::ENTITY_HEALTH);
    let conn_sub = sub(subject::CONN_STATE);
    let manifest_sub = sub(subject::MANIFEST);

    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    // The hosted reader takes the board's health as a vessel's.
    let update = health_updates
        .recv_timeout(FIRST_TIMEOUT)
        .expect("the hosted Observer never accepted the board's entity_health");
    assert!(!update.armed && !update.low_voltage, "{update:?}");

    let (enclosed_at, payload) = next(&health_sub, "entity_health");
    let health = keelson::EntityHealth::decode(payload.as_slice()).unwrap();
    let names: Vec<&str> = health.sources.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(
        names,
        ["estimator", "supervisor", "conn_node"],
        "{health:?}"
    );
    // No sensors: the estimator is in fault, so the supervisor fails safe
    // on position, with nobody holding the conn.
    assert_eq!(health.level, keelson::HealthLevel::HealthCritical as i32);
    assert_eq!(check(&health, "supervisor", "conn"), "unheld");
    assert_eq!(check(&health, "supervisor", "arming"), "disarmed");
    assert_eq!(
        check(&health, "supervisor", "failsafe"),
        "position_degraded"
    );
    assert_eq!(check(&health, "conn_node", "mode"), "normal");
    // D-044: no time source on the bench, so uptime from the epoch.
    assert_eq!(check(&health, "conn_node", "source"), "unsynced");
    assert!(
        (0..3600).contains(&enclosed_at),
        "an unsynced stamp is uptime, not {enclosed_at} s"
    );

    let (_, payload) = next(&conn_sub, "conn_state");
    let conn = cx::ConnStateMsg::decode(payload.as_slice()).unwrap();
    assert_eq!(
        conn,
        cx::ConnStateMsg {
            held: false,
            holder: 0,
            armed: false
        }
    );

    let (_, payload) = next(&manifest_sub, "manifest");
    let info = cx::ManifestInfo::decode(payload.as_slice()).unwrap();
    assert_eq!(
        info,
        cx::ManifestInfo {
            sha256: coxswain_manifest::manifest_hash(&blob).to_vec(),
            revision: manifest.revision,
            self_sufficient: manifest.conn_node.self_sufficient,
            io_source: "buses".into(),
        }
    );

    // The first tick finds no position: one change, the failsafe. It
    // happens before the network is up and is published once it is.
    let event = conn_events
        .recv_timeout(FIRST_TIMEOUT)
        .expect("no conn_event from the board");
    assert_eq!(
        (
            event.conn,
            event.armed,
            event.previous_holder,
            event.cause,
            event.failsafe
        ),
        (
            ConnState::Unheld,
            false,
            None,
            ConnEventCause::Failsafe,
            Failsafe::PositionDegraded
        ),
        "{event:?}"
    );
    let event_s = event
        .enclosed_at
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs_f64();
    eprintln!(
        "h753_keelson: conn_event stamped {event_s:.3} s of uptime, first health {enclosed_at} s"
    );
    assert!(
        event_s < enclosed_at as f64,
        "stamped {event_s} s: when it happened, the first tick, not when it was sent"
    );
    assert!(
        conn_events.recv_timeout(Duration::from_secs(3)).is_err(),
        "a second conn_event, with nothing changing"
    );

    // The log, up to the uplink coming up: all logged before it was.
    let mut lines: Vec<LogUpdate> = Vec::new();
    while !lines
        .last()
        .is_some_and(|l| l.message.starts_with("uplink up"))
    {
        lines.push(
            logs.recv_timeout(FIRST_TIMEOUT)
                .unwrap_or_else(|_| panic!("no uplink-up log line; got {lines:#?}")),
        );
    }
    // The example's buses: none is one this firmware wires yet, and each
    // says so, once, between the network line and the first tick.
    let (bus_lines, lines): (Vec<LogUpdate>, Vec<LogUpdate>) = lines
        .into_iter()
        .partition(|l| l.message.starts_with("bus "));
    let said: Vec<&str> = bus_lines
        .iter()
        .map(|l| {
            assert_eq!(l.level, Level::Warning, "{l:?}");
            assert!(l.message.ends_with("not opened"), "{l:?}");
            l.message["bus ".len()..].split(':').next().unwrap()
        })
        .collect();
    let declared: Vec<&str> = manifest.buses.iter().map(|b| b.id.as_str()).collect();
    assert_eq!(said, declared, "{bus_lines:#?}");
    let hash = coxswain_manifest::manifest_hash(&blob);
    let hash8: String = hash[..4].iter().map(|b| format!("{b:02x}")).collect();
    let got: Vec<(Level, &str)> = lines
        .iter()
        .map(|l| (l.level, l.message.as_str()))
        .collect();
    assert_eq!(
        got,
        [
            (
                Level::Info,
                format!(
                    "boot: reset {}, manifest bank A revision {} hash {hash8}, mode normal",
                    lines[0]
                        .message
                        .split_once("reset ")
                        .and_then(|(_, rest)| rest.split_once(','))
                        .map_or("?", |(cause, _)| cause),
                    manifest.revision
                )
                .as_str()
            ),
            (
                Level::Info,
                "network 10.10.20.2/24 (factory), router tcp/10.10.20.1:7447"
            ),
            (
                Level::Warning,
                "conn failsafe: unheld, disarmed, failsafe position_degraded"
            ),
            (Level::Info, "uplink up tcp/10.10.20.1:7447"),
        ],
        "{lines:#?}"
    );
    for pair in lines.windows(2) {
        assert!(pair[0].logged_at <= pair[1].logged_at, "{pair:#?}");
    }
    for l in &lines {
        assert_eq!(l.name, "coxswain-conn-h753");
        assert!(l.file.ends_with("conn.rs") && l.line > 0, "{l:?}");
        assert!(l.logged_at <= l.enclosed_at, "{l:?}");
    }
    let up = &lines[3];
    eprintln!(
        "h753_keelson: boot logged {:.3} s, uplink up {:.3} s, sent {:.3} s",
        lines[0]
            .logged_at
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs_f64(),
        up.logged_at
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs_f64(),
        lines[0]
            .enclosed_at
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs_f64(),
    );
    assert!(
        lines[0].logged_at < lines[0].enclosed_at,
        "the boot line was sent when logged, not held until the uplink"
    );

    let (status, raw) = board_run.join().unwrap();
    assert!(
        status.success(),
        "conn exited with {status:?}; raw output:\n{raw}"
    );
    assert!(
        !raw.contains("UPLINK payload over")
            && !raw.contains("UPLINK invalid key")
            && !raw.contains("EVENT dropped"),
        "raw output:\n{raw}"
    );
    // RTT has every line, the debug one the bus did not get included.
    assert!(raw.contains("LOG debug watchdog"), "raw output:\n{raw}");
}
