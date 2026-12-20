//! Router-backed integration: the hosted binary, a real zenohd, and a
//! scripted claimant (TASKS Phase 5, MVP exit).
//!
//! Test 1 walks the full grant/revoke/failsafe scenario over the wire.
//! Test 2 is the D-008 kill test: zenohd dies mid-scenario and the vessel's
//! own stdout status lines are the evidence that the loop kept its deadlines
//! and the vessel held station.
//!
//! Requires zenohd on PATH (devcontainer and CI both install the pinned
//! release via .devcontainer/postCreate.sh).

use std::io::{BufRead, BufReader};
use std::net::TcpListener;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{self, Receiver};
use std::time::{Duration, Instant};

#[path = "common/station.rs"]
mod station;

use coxswain_contract::{ClaimantId, ConnState, GeoPoint};
use coxswain_hosted::mission::waypoint;
use coxswain_keelson::proto::core::Envelope;
use coxswain_keelson::proto::foxglove::log::Level as LogLevel;
use coxswain_keelson::proto::keelson::emergency_stop_state::State;
use coxswain_keelson::proto::keelson::interfaces::ErrorResponse;
use coxswain_keelson::proto::keelson::interfaces::common::CommandResult;
use coxswain_keelson::proto::keelson::interfaces::emergency_stop::StopRequest;
use coxswain_keelson::proto::keelson::interfaces::vehicle_control::ControlAxis;
use coxswain_keelson::proto::keelson::{CurrentMissionItem, EmergencyStopState, Mission};
use coxswain_keelson::rpc::Code;
use coxswain_keelson::{
    ConnEventCause, ControlAxisName, Error, Failsafe, Observer, StateUpdate, StationClient, mapping,
};
use coxswain_model::LocalFrame;
use prost::Message;
use zenoh::Wait;
use zenoh::query::{ConsolidationMode, QueryTarget};

/// Not Keelson's default, so every test here also checks that the manifest's
/// `[keelson] base_path` reaches the keys (D-038).
const BASE_PATH: &str = "cox_it/fleet";
const VESSEL_ID: &str = "example-vessel-01";
const CLAIMANT: ClaimantId = ClaimantId(7);

/// Bring-up bound: session readiness, RPC retries, arm retries. Generous for
/// shared CI runners; each loop exits as soon as its condition holds.
const BRING_UP: Duration = Duration::from_secs(30);

const EXAMPLE: &str = include_str!("../../coxswain-manifest/tests/example.toml");
const SEED: &[u8] = include_bytes!("../../coxswain-manifest/tests/test_key.seed");

// ------------------------------------------------------------ status lines

/// One parsed status line from the vessel's stdout (the binary's 1 Hz JSON).
#[derive(Clone, Debug)]
struct Status {
    t_s: f64,
    conn: String,
    armed: bool,
    failsafe: Option<String>,
    lat_deg: Option<f64>,
    lon_deg: Option<f64>,
    surge_mps: Option<f64>,
    interval_max_ms: f64,
}

impl Status {
    fn position(&self) -> Option<GeoPoint> {
        Some(GeoPoint {
            lat_rad: self.lat_deg?.to_radians(),
            lon_rad: self.lon_deg?.to_radians(),
        })
    }
}

/// The status format is flat and its string values ("held:7",
/// "ClaimantLost") contain neither commas nor braces, so a raw scan is
/// enough; a JSON dependency for nine fields is not.
fn json_field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let pattern = format!("\"{key}\":");
    let start = line.find(&pattern)? + pattern.len();
    let rest = &line[start..];
    Some(rest[..rest.find([',', '}'])?].trim())
}

fn parse_status(line: &str) -> Option<Status> {
    let num = |key: &str| -> Option<f64> { json_field(line, key)?.parse().ok() };
    let opt_num = |key: &str| -> Option<f64> {
        match json_field(line, key) {
            Some("null") | None => None,
            Some(raw) => raw.parse().ok(),
        }
    };
    let string = |key: &str| -> Option<String> {
        Some(json_field(line, key)?.trim_matches('"').to_string())
    };
    Some(Status {
        t_s: num("t_s")?,
        conn: string("conn")?,
        armed: json_field(line, "armed")? == "true",
        failsafe: match json_field(line, "failsafe")? {
            "null" => None,
            raw => Some(raw.trim_matches('"').to_string()),
        },
        lat_deg: opt_num("lat_deg"),
        lon_deg: opt_num("lon_deg"),
        surge_mps: opt_num("surge_mps"),
        interval_max_ms: num("interval_max_ms")?,
    })
}

fn dist_m(a: GeoPoint, b: GeoPoint) -> f64 {
    let (n, e) = LocalFrame::new(a).to_local(b);
    n.hypot(e)
}

// ---------------------------------------------------------------- harness

struct TempDir(PathBuf);

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Compile the Example vessel with the checked-in test seed, geofence
/// disabled: the example ring is in Gothenburg harbour and the sim would
/// start on its first vertex, i.e. on the boundary; the fence has its own
/// closed-loop scenario and buys nothing here. conn_grant_default stays
/// "none" as authored. `keelson` is appended to its `[keelson]` section.
fn build_blob(keelson: &str) -> (Vec<u8>, String) {
    let anchor = "enabled = true";
    assert!(EXAMPLE.contains(anchor), "geofence anchor moved");
    let source = EXAMPLE.replace(anchor, "enabled = false");
    let source = format!("{source}\n[keelson]\nbase_path = \"{BASE_PATH}\"\n{keelson}\n");
    assert!(source.contains("conn_grant_default      = \"none\""));
    let source = source + station::STATION_TOML;
    let manifest = coxswain_manifest::compile(&source).expect("patched example compiles");
    let seed: [u8; 32] = SEED.try_into().expect("seed file is 32 bytes");
    let blob = coxswain_manifest::write(&manifest, &seed);
    let pubkey_hex: String = coxswain_manifest::public_key(&seed)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    (blob, pubkey_hex)
}

/// A free TCP port by bind-then-drop: each test claims its own port and
/// zenohd binds it immediately after, so a collision would need an unrelated
/// process grabbing exactly this port in the gap. Good enough for CI.
fn free_port() -> u16 {
    TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port()
}

fn client_config(endpoint: &str) -> zenoh::Config {
    let mut config = zenoh::Config::default();
    // Hermetic: this session talks to its test's router and nothing else.
    config
        .insert_json5("scouting/multicast/enabled", "false")
        .unwrap();
    config
        .insert_json5("scouting/gossip/enabled", "false")
        .unwrap();
    config.insert_json5("mode", "\"client\"").unwrap();
    config
        .insert_json5("connect/endpoints", &format!("[\"{endpoint}\"]"))
        .unwrap();
    config
}

struct Harness {
    endpoint: String,
    zenohd: Child,
    vessel: Child,
    status_rx: Receiver<Status>,
    _tmp: TempDir,
}

impl Harness {
    fn spawn(name: &str) -> Self {
        Self::spawn_with(name, "")
    }

    /// With `keelson` added to the manifest's `[keelson]` section.
    fn spawn_with(name: &str, keelson: &str) -> Self {
        let dir = std::env::temp_dir().join(format!(
            "coxswain-int-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let tmp = TempDir(dir);
        let (blob, pubkey_hex) = build_blob(keelson);
        let blob_path = tmp.0.join("example.cxmanifest");
        std::fs::write(&blob_path, &blob).unwrap();

        let port = free_port();
        let endpoint = format!("tcp/127.0.0.1:{port}");
        let zenohd = Command::new("zenohd")
            .args(["--listen", &endpoint, "--no-multicast-scouting"])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .expect("zenohd on PATH (see .devcontainer/postCreate.sh)");

        // Readiness: client-mode open fails fast while the router is still
        // coming up, so retry until one succeeds.
        let deadline = Instant::now() + BRING_UP;
        loop {
            match zenoh::open(client_config(&endpoint)).wait() {
                Ok(session) => {
                    session.close().wait().unwrap();
                    break;
                }
                Err(e) => {
                    assert!(Instant::now() < deadline, "zenohd never became ready: {e}");
                    std::thread::sleep(Duration::from_millis(100));
                }
            }
        }

        // The vessel, stdout piped into a parser thread. Stderr is inherited
        // so a boot failure shows up in the test log.
        let mut vessel = Command::new(env!("CARGO_BIN_EXE_coxswain-hosted"))
            .args([
                "--manifest",
                blob_path.to_str().unwrap(),
                "--pubkey",
                &pubkey_hex,
                "--connect",
                &endpoint,
            ])
            .stdout(Stdio::piped())
            .spawn()
            .expect("spawn coxswain-hosted");
        let stdout = vessel.stdout.take().unwrap();
        let (tx, status_rx) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if let Some(status) = parse_status(&line)
                    && tx.send(status).is_err()
                {
                    break;
                }
            }
        });

        Self {
            endpoint,
            zenohd,
            vessel,
            status_rx,
            _tmp: tmp,
        }
    }

    fn client_session(&self) -> zenoh::Session {
        zenoh::open(client_config(&self.endpoint)).wait().unwrap()
    }

    /// Drain status lines for a wall-clock duration.
    fn collect_for(&self, duration: Duration) -> Vec<Status> {
        let deadline = Instant::now() + duration;
        let mut out = Vec::new();
        while let Some(remaining) = deadline.checked_duration_since(Instant::now()) {
            match self.status_rx.recv_timeout(remaining) {
                Ok(status) => out.push(status),
                Err(_) => break,
            }
        }
        out
    }

    /// First status line matching the predicate, panicking at the timeout.
    fn wait_for(&self, timeout: Duration, what: &str, pred: impl Fn(&Status) -> bool) -> Status {
        let deadline = Instant::now() + timeout;
        loop {
            let remaining = deadline
                .checked_duration_since(Instant::now())
                .unwrap_or_else(|| panic!("timed out waiting for {what}"));
            match self.status_rx.recv_timeout(remaining) {
                Ok(status) if pred(&status) => return status,
                Ok(_) => {}
                Err(_) => panic!("timed out waiting for {what}"),
            }
        }
    }
}

impl Drop for Harness {
    fn drop(&mut self) {
        let _ = self.vessel.kill();
        let _ = self.vessel.wait();
        let _ = self.zenohd.kill();
        let _ = self.zenohd.wait();
    }
}

// -------------------------------------------------------------- station

/// The station, owning the armed vessel.
fn bring_up(h: &Harness) -> StationClient {
    let client = station::station(h.client_session(), BASE_PATH, VESSEL_ID);
    station::own(&client);
    station::arm(&client);
    client
}

fn refusal<T: std::fmt::Debug>(result: Result<T, Error>) -> Code {
    match result {
        Err(Error::Refused { code, .. }) => code,
        other => panic!("not refused: {other:?}"),
    }
}

// ------------------------------------------------------------------ tests

/// Grant, drive, lose the claimant, re-grant: the full supervisor flow over
/// a real router.
#[test]
fn grant_revoke_failsafe_end_to_end() {
    let h = Harness::spawn("grant");
    let client = bring_up(&h);

    // Drive north for 20 s; the estimator's status lines must show the conn
    // held, the vessel armed, and the plant actually moving. Nothing is sent
    // meanwhile: the station's token alone keeps the conn.
    client.set_cruise_speed(1.5).unwrap();
    assert_eq!(client.set_heading(0.0).unwrap(), CommandResult::Accepted);
    let transit = h.collect_for(Duration::from_secs(20));
    let first_pos = transit
        .iter()
        .find_map(Status::position)
        .expect("no position during transit");
    let last = transit.last().expect("no status lines during transit");
    assert_eq!(last.conn, "held:7", "conn not held during transit");
    assert!(last.armed, "not armed during transit");
    assert!(
        last.surge_mps.unwrap_or(0.0) > 0.5,
        "surge {:?} m/s did not climb",
        last.surge_mps
    );
    let moved = dist_m(first_pos, last.position().unwrap());
    assert!(moved > 10.0, "moved only {moved:.1} m in 20 s");

    // Streams drive her too, bypassing guidance's control law but not the
    // supervisor or arming.
    client
        .set_mapping(mapping([(
            ControlAxisName::Throttle,
            ControlAxis {
                entity_id: "roc".into(),
                subject: "joystick_y_pct".into(),
                source_id: "console".into(),
                ..Default::default()
            },
        )]))
        .unwrap();
    assert_eq!(refusal(client.set_heading(90.0)), Code::InvalidState);
    let end = Instant::now() + Duration::from_secs(8);
    while Instant::now() < end {
        client.publish_percent("joystick_y_pct", 75.0).unwrap();
        std::thread::sleep(Duration::from_millis(100));
    }
    let direct = h.collect_for(Duration::from_millis(1));
    let direct_last = direct.last().expect("no status lines under streams");
    assert_eq!(direct_last.conn, "held:7", "conn not held under streams");
    assert!(direct_last.armed, "not armed under streams");
    assert!(
        direct_last.surge_mps.unwrap_or(0.0) > 1.8,
        "surge {:?} m/s: the stream did not push her past the order",
        direct_last.surge_mps
    );

    // Silence. The token is still there, but streams speak for themselves:
    // within claimant_heartbeat (1 s) the supervisor revokes the conn and
    // latches ClaimantLost; the 1 Hz status cadence adds observation slack.
    let lost = h.wait_for(Duration::from_secs(6), "ClaimantLost", |s| {
        s.conn == "unheld" && s.failsafe.as_deref() == Some("ClaimantLost")
    });

    // The failsafe station-keep brakes and settles: over the next 30 s the
    // position stabilizes to meter-scale drift across the last 5 s. Braking
    // from the stream's 3.5 m/s it overshoots the hold point by about 5 m
    // and loops back, settled 20 to 25 s after the loss (diary 2026-12-12).
    let settle = h.collect_for(Duration::from_secs(30));
    let t_end = settle.last().expect("no status lines while settling").t_s;
    let last5: Vec<GeoPoint> = settle
        .iter()
        .filter(|s| s.t_s >= t_end - 5.0)
        .filter_map(Status::position)
        .collect();
    assert!(last5.len() >= 4, "too few positions in the last 5 s");
    let mut drift: f64 = 0.0;
    for a in &last5 {
        for b in &last5 {
            drift = drift.max(dist_m(*a, *b));
        }
    }
    println!(
        "revoke: lost at t={:.0} s, drift over last 5 s {:.2} m",
        lost.t_s, drift
    );
    assert!(drift < 5.0, "drift {drift:.2} m over the last 5 s");

    // Re-grant after revocation works over the wire; the fresh grant is what
    // clears the latched failsafe.
    client.request_control(None).unwrap();
    let back = h.wait_for(Duration::from_secs(5), "re-grant", |s| s.conn == "held:7");
    assert_eq!(back.failsafe, None);
}

/// One call to `emergency_stop/v1` on every executor, as a stopper makes it.
fn emergency(
    session: &zenoh::Session,
    procedure: &str,
    request_id: &str,
) -> Vec<Result<EmergencyStopState, ErrorResponse>> {
    let request = StopRequest {
        request_id: request_id.into(),
    };
    let replies = session
        .get(format!(
            "{BASE_PATH}/@v0/{VESSEL_ID}/@rpc/emergency_stop/v1/{procedure}/**"
        ))
        .target(QueryTarget::All)
        .consolidation(ConsolidationMode::None)
        .payload(request.encode_to_vec())
        .timeout(Duration::from_secs(5))
        .wait()
        .unwrap();
    let mut out = Vec::new();
    while let Ok(reply) = replies.recv() {
        out.push(match reply.result() {
            Ok(s) => Ok(EmergencyStopState::decode(s.payload().to_bytes().as_ref()).unwrap()),
            Err(e) => Err(ErrorResponse::decode(e.payload().to_bytes().as_ref()).unwrap()),
        });
    }
    out
}

/// Keelson's emergency stop stops a vessel under way without touching the
/// conn, holds until the reset that names it, and re-arms nothing (D-041).
#[test]
fn emergency_stop_end_to_end() {
    let h = Harness::spawn("estop");
    let client = bring_up(&h);
    let session = h.client_session();
    let states = session
        .declare_subscriber(format!(
            "{BASE_PATH}/@v0/{VESSEL_ID}/pubsub/emergency_stop_state/coxswain"
        ))
        .wait()
        .unwrap();
    client.set_cruise_speed(1.5).unwrap();
    client.set_heading(0.0).unwrap();
    h.wait_for(BRING_UP, "under way", |s| {
        s.armed && s.surge_mps.unwrap_or(0.0) > 0.5
    });

    // A stranger may stop her.
    let replies = emergency(&session, "stop", "s-1");
    let latched = EmergencyStopState {
        state: State::Latched as i32,
        request_id: "s-1".into(),
    };
    assert_eq!(replies, [Ok(latched.clone())]);
    // The owner keeps the conn and may do nothing with it.
    let stopped = h.wait_for(Duration::from_secs(5), "stopped", |s| !s.armed);
    assert_eq!(stopped.failsafe.as_deref(), Some("Stop"));
    let later = h.collect_for(Duration::from_secs(3));
    assert!(later.iter().all(|s| !s.armed && s.conn == "held:7"));
    assert_eq!(refusal(client.arm(true)), Code::InvalidState);

    // Everyone reading the bus sees it latched.
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let remaining = deadline
            .checked_duration_since(Instant::now())
            .expect("no latched state");
        let Ok(Some(sample)) = states.recv_timeout(remaining) else {
            continue;
        };
        let envelope = Envelope::decode(sample.payload().to_bytes().as_ref()).unwrap();
        if EmergencyStopState::decode(envelope.payload.as_slice()).unwrap() == latched {
            break;
        }
    }

    // A stranger may not let her go again, nor may anyone by another name.
    let replies = emergency(&session, "reset", "s-1");
    assert_eq!(
        replies[0].as_ref().unwrap_err().code,
        Code::PermissionDenied as i32
    );
    let reset = |id: &str| {
        client.call::<EmergencyStopState>(
            "emergency_stop/v1",
            "reset",
            &StopRequest {
                request_id: id.into(),
            },
        )
    };
    assert_eq!(refusal(reset("another")), Code::InvalidState);
    assert_eq!(refusal(client.arm(true)), Code::InvalidState);
    assert_eq!(reset("s-1").unwrap().state, State::Clear as i32);
    let after = h.collect_for(Duration::from_secs(3));
    assert!(after.iter().all(|s| !s.armed), "a reset re-arms nothing");
    assert_eq!(after.last().unwrap().failsafe, None);
    assert_eq!(station::try_arm(&client).0, CommandResult::Accepted);
    // The order the stop ended stays ended.
    let idle = h.collect_for(Duration::from_secs(4));
    assert!(idle.last().unwrap().armed);
    assert!(idle.last().unwrap().surge_mps.unwrap() < 0.5);
}

/// Fused state goes out under the `coxswain` producer, as
/// `coxswain/estimator`, so a Keelson consumer can attribute it to the
/// producer whose liveliness tokens the vessel declares.
/// Conn changes arrive as events with their cause (D-038).
#[test]
fn conn_events_end_to_end() {
    let h = Harness::spawn("events");
    let mut observer = Observer::new(h.client_session(), BASE_PATH, VESSEL_ID);
    let events = observer.subscribe_conn_events().unwrap();
    let client = bring_up(&h);

    let next = |what: &str| {
        events
            .recv_timeout(BRING_UP)
            .unwrap_or_else(|_| panic!("no conn_event: {what}"))
    };
    let armed = loop {
        let e = next("armed");
        if e.cause == ConnEventCause::Armed {
            break e;
        }
    };
    assert_eq!(armed.conn, ConnState::Held(CLAIMANT));
    assert!(armed.armed);

    client.release_control(None).unwrap();
    let gone = next("released");
    assert_eq!(gone.cause, ConnEventCause::Released);
    assert_eq!(gone.conn, ConnState::Unheld);
    assert_eq!(gone.previous_holder, Some(CLAIMANT));
    // Released while armed: the vessel holds station on its own authority.
    let lost = next("claimant-lost failsafe");
    assert_eq!(
        (lost.cause, lost.failsafe),
        (ConnEventCause::Failsafe, Failsafe::ClaimantLost)
    );

    // A station that only gave orders and goes: its token goes with it.
    client.request_control(None).unwrap();
    assert_eq!(next("granted").cause, ConnEventCause::Granted);
    drop(client);
    let lost = loop {
        let e = next("holder lost");
        if e.cause != ConnEventCause::Failsafe {
            break e;
        }
    };
    assert_eq!(lost.cause, ConnEventCause::HolderLost);
    assert_eq!(lost.conn, ConnState::Unheld);
}

/// The vessel's log reaches the bus (D-046): a line per conn change, each
/// stamped with when it was logged.
#[test]
fn logs_end_to_end() {
    let h = Harness::spawn("logs");
    let mut observer = Observer::new(h.client_session(), BASE_PATH, VESSEL_ID);
    let logs = observer.subscribe_logs().unwrap();
    let _client = bring_up(&h);

    let armed = loop {
        let line = logs.recv_timeout(BRING_UP).expect("no log line");
        if line.message.starts_with("conn armed") {
            break line;
        }
    };
    assert_eq!(
        armed.message,
        format!("conn armed: held by {}, armed", CLAIMANT.0)
    );
    assert_eq!(armed.level, LogLevel::Info);
    assert_eq!(armed.name, "coxswain-hosted");
    assert!(armed.file.ends_with("main.rs"), "{}", armed.file);
    assert!(armed.line > 0);
    assert!(armed.logged_at <= armed.enclosed_at);
}

/// Below the manifest's `log_level` nothing is published (D-046).
#[test]
fn log_level_filters_the_bus() {
    let h = Harness::spawn_with("log-level", "log_level = \"warning\"");
    let mut observer = Observer::new(h.client_session(), BASE_PATH, VESSEL_ID);
    let logs = observer.subscribe_logs().unwrap();
    let client = bring_up(&h);
    // Released while armed: an info line, then a failsafe warning.
    client.release_control(None).unwrap();
    loop {
        let line = logs.recv_timeout(BRING_UP).expect("no claimant-lost line");
        assert!(line.level >= LogLevel::Warning, "{line:?}");
        if line.message.contains("failsafe claimant_lost") {
            assert!(
                line.message.starts_with("conn failsafe: unheld"),
                "{line:?}"
            );
            break;
        }
    }
}

/// A route uploaded and started over the bus moves her, and says which step
/// she is on (D-041).
#[test]
fn route_end_to_end() {
    let h = Harness::spawn("route");
    let client = bring_up(&h);
    let session = h.client_session();
    let items = session
        .declare_subscriber(format!(
            "{BASE_PATH}/@v0/{VESSEL_ID}/pubsub/current_mission_item/coxswain"
        ))
        .wait()
        .unwrap();
    let here = h
        .wait_for(BRING_UP, "a position", |s| s.position().is_some())
        .position()
        .unwrap();
    let frame = LocalFrame::new(here);
    let at = |n, e| {
        let p = frame.to_geo(n, e);
        waypoint(p.lat_rad.to_degrees(), p.lon_rad.to_degrees())
    };
    let mission = Mission {
        items: vec![at(12.0, 0.0), at(200.0, 0.0)],
    };
    client.set_cruise_speed(1.5).unwrap();
    let up = client.upload_mission(&mission).unwrap();
    assert_eq!(up.result(), CommandResult::Accepted);
    assert!(items.try_recv().unwrap().is_none(), "nothing runs yet");
    let started = client.start_mission(0).unwrap();
    assert_eq!(started.result(), CommandResult::Accepted);
    let mut seen = Vec::new();
    let deadline = Instant::now() + BRING_UP;
    while seen.last() != Some(&1) {
        let remaining = deadline
            .checked_duration_since(Instant::now())
            .unwrap_or_else(|| panic!("saw only {seen:?}"));
        if let Ok(Some(sample)) = items.recv_timeout(remaining) {
            let envelope = Envelope::decode(sample.payload().to_bytes().as_ref()).unwrap();
            let item = CurrentMissionItem::decode(envelope.payload.as_slice()).unwrap();
            assert_eq!(item.total_items, 2);
            assert_eq!(item.item, Some(mission.items[item.seq as usize]));
            if seen.last() != Some(&item.seq) {
                seen.push(item.seq);
            }
        }
    }
    assert_eq!(seen, [0, 1]);
}

#[test]
fn fused_state_is_published_under_the_coxswain_producer() {
    let h = Harness::spawn("fused_source");
    let mut observer = Observer::new(h.client_session(), BASE_PATH, VESSEL_ID);
    let rx = observer.subscribe_state().unwrap();
    let deadline = Instant::now() + BRING_UP;
    let (mut position, mut heading) = (false, false);
    while !(position && heading) {
        assert!(
            Instant::now() < deadline,
            "no fused state under coxswain/estimator (position {position}, heading {heading})"
        );
        match rx.recv_timeout(Duration::from_millis(500)) {
            Ok(StateUpdate::Position { source_id, .. }) if source_id == "coxswain/estimator" => {
                position = true;
            }
            Ok(StateUpdate::Heading { source_id, .. }) if source_id == "coxswain/estimator" => {
                heading = true;
            }
            _ => {}
        }
    }
}

/// D-008 as an assertion: kill the router mid-scenario and the vessel holds
/// station on its own authority without missing a tick deadline.
#[test]
fn d008_kill_zenohd_vessel_holds_station() {
    let mut h = Harness::spawn("d008");
    let client = bring_up(&h);

    // Station-keep at the current estimated position and let it settle.
    let here = h
        .wait_for(Duration::from_secs(10), "a position", |s| {
            s.position().is_some()
        })
        .position()
        .unwrap();
    client
        .set_target(here.lat_rad.to_degrees(), here.lon_rad.to_degrees())
        .unwrap();
    let settled = h.collect_for(Duration::from_secs(10));
    let hold = settled
        .iter()
        .rev()
        .find_map(Status::position)
        .expect("no position while settling");

    // SIGKILL the router, not the vessel (D-008: kill Keelson, vessel holds
    // station).
    h.zenohd.kill().unwrap();
    h.zenohd.wait().unwrap();

    // The vessel's stdout is the only channel left; 15 s of it carries the
    // whole claim.
    let after = h.collect_for(Duration::from_secs(15));
    assert!(
        after.len() >= 10,
        "only {} status lines in 15 s after the kill: loop stalled or died",
        after.len()
    );
    let mut max_radius: f64 = 0.0;
    let mut max_interval: f64 = 0.0;
    for s in &after {
        if let Some(p) = s.position() {
            max_radius = max_radius.max(dist_m(hold, p));
        }
        max_interval = max_interval.max(s.interval_max_ms);
    }
    println!("d008: max hold radius {max_radius:.2} m, max tick interval {max_interval:.0} ms");
    // Holding station: the estimate stays near the pre-kill hold point.
    assert!(max_radius < 5.0, "drifted {max_radius:.2} m off station");
    // No missed tick deadline; 500 ms is the generous fixed bound per TASKS
    // (jitter comparisons are flaky on shared runners).
    assert!(
        max_interval <= 500.0,
        "tick interval reached {max_interval:.0} ms"
    );
    // Conn interpretation: the supervisor never yields authority anywhere.
    // The owner's token goes with the link, so the supervisor revokes the conn
    // itself and holds station under ClaimantLost; with the router dead no
    // claimant can take it back.
    let last = after.last().unwrap();
    assert_eq!(last.conn, "unheld");
    assert_eq!(last.failsafe.as_deref(), Some("ClaimantLost"));
    // Still alive; the harness kills it on drop.
    assert!(
        h.vessel.try_wait().unwrap().is_none(),
        "vessel process exited"
    );
}
