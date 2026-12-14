//! Control ownership (D-041) over a real session, against the core, with the
//! test holding the clock. The whole binary and a router are
//! `integration_zenoh.rs`'s.

use std::time::{Duration, Instant, SystemTime};

use coxswain_contract::{
    AUTONOMY, ClaimantId, ConnState, GeoPoint, Measurement, MeasurementKind, ModelParams, SensorId,
    Setpoint, StopSource, Timestamp, VesselState,
};
use coxswain_hosted::control::{Control, FullHelm, Setup, Station};
use coxswain_hosted::mission::waypoint;
use coxswain_hosted::{Axes, Core, TickOutput, Trigger};
use coxswain_keelson::proto::keelson::control_ownership_event::Kind;
use coxswain_keelson::proto::keelson::control_ownership_state::axis::Input;
use coxswain_keelson::proto::keelson::interfaces::common::CommandResult;
use coxswain_keelson::proto::keelson::interfaces::control_ownership as own;
use coxswain_keelson::proto::keelson::interfaces::vehicle_control::{
    ControlAxis, ControlAxisMapping,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_lifecycle::{
    EmergencyStopRequest, EmergencyStopResponse, SetModeRequest, SetModeResponse,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_mission::{
    ClearMissionRequest, ClearMissionResponse,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_navigation as nav;
use coxswain_keelson::proto::keelson::mission_item::Step;
use coxswain_keelson::proto::keelson::{
    ChangeSpeed, ControlOwnershipEvent, ControlOwnershipState, Mission, MissionItem,
};
use coxswain_keelson::rpc::{Caller, Code, caller_attachment};
use coxswain_keelson::{
    CommandServer, ControlAxisName, EmergencyLatch, Error, Event, Presence, StationClient, mapping,
};
use coxswain_model::LocalFrame;
use coxswain_sim::{GnssModel, HeadingModel, Simulator, YawRateModel};
use prost::Message;
use zenoh::Wait;

const BASE: &str = "cox_test";
const VESSEL: &str = "vessel";
const RC: ClaimantId = ClaimantId(1);
const A: ClaimantId = ClaimantId(7);
const B: ClaimantId = ClaimantId(8);
const HIGH: ClaimantId = ClaimantId(9);

const EXAMPLE: &str = include_str!("../../coxswain-manifest/tests/example.toml");

fn isolated_session() -> zenoh::Session {
    let mut config = zenoh::Config::default();
    for key in ["scouting/multicast/enabled", "scouting/gossip/enabled"] {
        config.insert_json5(key, "false").unwrap();
    }
    zenoh::open(config).wait().unwrap()
}

fn caller(text: &str) -> Caller {
    Caller::parse(text).unwrap()
}

/// Stations `roc/a` and `roc/b` at priority 0, `roc/high` at 10, RC at 100.
struct Rig {
    session: zenoh::Session,
    server: CommandServer,
    latch: EmergencyLatch,
    control: Control,
    core: Core,
    now_ms: u64,
}

impl Rig {
    fn new() -> Self {
        Self::with(|_| {}, "none")
    }

    fn with(change: impl FnOnce(&mut Setup), grant: &str) -> Self {
        let source = EXAMPLE.replace(
            "conn_grant_default      = \"none\"",
            &format!("conn_grant_default      = \"{grant}\""),
        ) + "\n[[claimant]]\nname = \"high\"\nid = 9\npriority = 10\n";
        let manifest = coxswain_manifest::compile(&source).unwrap();
        let session = isolated_session();
        let mut core = Core::new(&manifest.config);
        core.register(RC, ts(0)).unwrap();
        let server = CommandServer::new(&session, BASE, VESSEL).unwrap();
        let station = |id, name: &str, may_reset| Station {
            id,
            caller: caller(name),
            may_reset,
        };
        let mut setup = Setup {
            base_path: BASE.into(),
            vessel_id: VESSEL.into(),
            stations: vec![
                station(A, "roc/a", true),
                station(B, "roc/b", false),
                station(HIGH, "roc/high", false),
            ],
            rc: Some(RC),
            full_helm: Some(FullHelm {
                surge_n: 100.0,
                yaw_nm: 50.0,
            }),
            claimant_heartbeat: Duration::from_secs(1),
        };
        change(&mut setup);
        let callers: Vec<Caller> = setup.stations.iter().map(|s| s.caller.clone()).collect();
        let presence = Presence::watch(&session, BASE, &callers).unwrap();
        let control = Control::new(
            setup,
            server.streams(),
            presence,
            &mut core,
            ts(0),
            SystemTime::now(),
        )
        .unwrap();
        Self {
            session,
            server,
            latch: EmergencyLatch::new(),
            control,
            core,
            now_ms: 0,
        }
    }

    fn client(&self, name: &str) -> StationClient {
        StationClient::new(self.session.clone(), BASE, VESSEL, caller(name)).unwrap()
    }

    /// What the hosted loop does with the bus.
    fn poll(&mut self) {
        let now = ts(self.now_ms);
        let wall = SystemTime::now();
        self.control.keep_alive(&mut self.core, now);
        for event in self.server.poll() {
            match event {
                Event::Command(c) => {
                    let latched = self.latch.is_latched();
                    self.control.handle(c, &mut self.core, latched, now, wall);
                }
                Event::Sample(s) => self.control.sample(&s, &mut self.core, now),
                Event::Emergency(call) => {
                    let control = &self.control;
                    if let Some(engaged) = self.latch.handle(call, |c| control.may_reset(c)) {
                        self.core.stop_report(StopSource::External, engaged, now);
                        self.control.after(Trigger::Stop, &self.core, wall);
                    }
                }
            }
        }
    }

    /// A loop pass at `ms`, tick included.
    fn tick(&mut self, ms: u64) -> TickOutput {
        self.now_ms = ms;
        self.poll();
        let out = self.core.tick(ts(ms));
        self.control
            .after_tick(&out, &self.core, ts(ms), SystemTime::now());
        self.latch.answer_stops();
        out
    }

    /// Makes a call while the loop runs, with the clock standing still.
    fn call<T: Send>(&mut self, f: impl FnOnce() -> T + Send) -> T {
        std::thread::scope(|scope| {
            let call = scope.spawn(f);
            while !call.is_finished() {
                self.poll();
                self.latch.answer_stops();
                std::thread::sleep(Duration::from_millis(1));
            }
            call.join().unwrap()
        })
    }

    /// Has `client` own the conn.
    fn give(&mut self, client: &StationClient) {
        self.seen(client);
        self.call(|| client.request_control(None)).unwrap();
    }

    /// Waits until the vessel has seen the client's token: until then it is
    /// refused.
    fn seen(&mut self, client: &StationClient) {
        // A request that is refused changes nothing but for the token check.
        for _ in 0..200 {
            let refused = self.call(|| {
                client.call::<ControlOwnershipState>(
                    "control_ownership/v1",
                    "take",
                    &own::TakeControl {
                        request_id: unique(),
                        group: "motion".into(),
                        to: "roc/nobody".into(),
                        ..Default::default()
                    },
                )
            });
            assert_eq!(code(refused), Code::Unsupported);
            if self.control.is_live(client.caller()) {
                self.control.take_events();
                return;
            }
        }
        panic!("token never seen");
    }

    /// Gives the vessel a position and a heading.
    fn locate(&mut self) {
        let measure = |sensor, kind| Measurement {
            sensor: SensorId(sensor),
            t: ts(0),
            kind,
        };
        let position = MeasurementKind::GnssPosition {
            position: home(),
            std_m: 1.0,
        };
        self.core.ingest(&measure(0, position)).unwrap();
        let heading = MeasurementKind::Heading {
            heading_rad: 0.0,
            std_rad: 0.01,
        };
        self.core.ingest(&measure(3, heading)).unwrap();
        self.tick(0);
    }

    fn state(&self) -> ControlOwnershipState {
        self.control.state(&self.core, ts(self.now_ms))
    }

    fn owner(&self) -> Option<String> {
        self.state().owner.map(|h| h.caller)
    }

    fn events(&mut self) -> Vec<ControlOwnershipEvent> {
        self.control.take_events()
    }

    fn kinds(&mut self) -> Vec<Kind> {
        self.events().iter().map(|e| e.kind()).collect()
    }
}

/// Inside the example manifest's geofence.
fn home() -> GeoPoint {
    GeoPoint {
        lat_rad: 57.6747_f64.to_radians(),
        lon_rad: 11.9058_f64.to_radians(),
    }
}

fn ts(ms: u64) -> Timestamp {
    Timestamp::from_nanos(ms * 1_000_000)
}

fn unique() -> String {
    use std::sync::atomic::{AtomicU64, Ordering};
    static N: AtomicU64 = AtomicU64::new(0);
    format!("u{}", N.fetch_add(1, Ordering::Relaxed))
}

fn code<T: std::fmt::Debug>(result: Result<T, Error>) -> Code {
    match result {
        Err(Error::Refused { code, .. }) => code,
        other => panic!("not refused: {other:?}"),
    }
}

fn throttle() -> ControlAxisMapping {
    mapping([(
        ControlAxisName::Throttle,
        ControlAxis {
            entity_id: "roc".into(),
            subject: "joystick_y_pct".into(),
            source_id: "a".into(),
            ..Default::default()
        },
    )])
}

/// One raw call to `request`, from whoever `name` says or nobody.
fn raw_request(
    session: &zenoh::Session,
    name: Option<&str>,
    request_id: &str,
    group: &str,
    mapping: Option<ControlAxisMapping>,
) -> Result<ControlOwnershipState, Code> {
    let request = own::RequestControl {
        request_id: request_id.into(),
        group: group.into(),
        mapping,
        ..Default::default()
    };
    let mut get = session
        .get(format!(
            "{BASE}/@v0/{VESSEL}/@rpc/control_ownership/v1/request/coxswain"
        ))
        .payload(request.encode_to_vec())
        .timeout(Duration::from_secs(5));
    if let Some(name) = name {
        get = get.attachment(caller_attachment(&caller(name), Some("carl")));
    }
    let reply = get.wait().unwrap().recv().unwrap();
    match reply.into_result() {
        Ok(s) => Ok(ControlOwnershipState::decode(s.payload().to_bytes().as_ref()).unwrap()),
        Err(e) => {
            let e = coxswain_keelson::proto::keelson::interfaces::ErrorResponse::decode(
                e.payload().to_bytes().as_ref(),
            )
            .unwrap();
            Err(Code::try_from(e.code).unwrap())
        }
    }
}

// --------------------------------------------------------------- ownership

#[test]
fn a_free_vessel_goes_to_the_first_declared_caller_to_ask() {
    let mut rig = Rig::new();
    let session = rig.session.clone();
    let s = &session;
    for (name, id, group, expected) in [
        (None, "x", "motion", Code::PermissionDenied),
        (Some("roc/c"), "x", "motion", Code::PermissionDenied),
        (Some("roc/a"), "", "motion", Code::InvalidArgument),
        (Some("roc/a"), "x", "limits", Code::InvalidArgument),
    ] {
        let got = rig.call(move || raw_request(s, name, id, group, None));
        assert_eq!(got.unwrap_err(), expected, "{name:?} {id:?} {group}");
    }
    // Strangers and malformed calls leave no trace.
    assert!(rig.events().is_empty());
    // Orders only, and nothing to show the station alive.
    let got = rig.call(move || raw_request(s, Some("roc/a"), "y", "motion", None));
    assert_eq!(got.unwrap_err(), Code::InvalidState);
    assert_eq!(rig.kinds(), [Kind::Refused]);
    assert_eq!(rig.owner(), None);

    let a = rig.client("roc/a");
    rig.seen(&a);
    // The same call again: what refused it has passed.
    let got = rig.call(move || raw_request(s, Some("roc/a"), "y", "motion", None));
    let owner = got.unwrap().owner.unwrap();
    assert_eq!((&*owner.caller, &*owner.operator), ("roc/a", "carl"));
    assert_eq!(rig.core.conn(), ConnState::Held(A));
    let events = rig.events();
    assert_eq!(events.len(), 1);
    assert_eq!(events[0].kind(), Kind::Handover);
    assert_eq!(events[0].request_id, "y");
    assert_eq!(events[0].by, events[0].to);
    assert_eq!(events[0].from, None);
}

/// A request never preempts, whatever the rank; the owner consents by
/// releasing to the requester.
#[test]
fn a_request_waits_for_the_owner() {
    let mut rig = Rig::new();
    let (a, high, b) = (
        rig.client("roc/a"),
        rig.client("roc/high"),
        rig.client("roc/b"),
    );
    rig.give(&a);
    rig.seen(&high);
    rig.seen(&b);

    let state = rig.call(|| high.request_control(None)).unwrap();
    assert_eq!(state.owner.unwrap().caller, "roc/a");
    let pending = state.pending.unwrap();
    assert_eq!(pending.requester.unwrap().caller, "roc/high");
    assert_eq!(
        code(rig.call(|| b.request_control(None))),
        Code::InvalidState
    );
    assert_eq!(
        code(rig.call(|| high.release_control(None))),
        Code::InvalidState
    );
    // Only to the one who asked.
    let to_b = caller("roc/b");
    assert_eq!(
        code(rig.call(|| a.release_control(Some(&to_b)))),
        Code::InvalidState
    );
    rig.events();

    let to = caller("roc/high");
    let state = rig.call(|| a.release_control(Some(&to))).unwrap();
    assert_eq!(state.owner.unwrap().caller, "roc/high");
    assert_eq!(state.pending, None);
    assert_eq!(rig.core.conn(), ConnState::Held(HIGH));
    let events = rig.events();
    assert_eq!(events.len(), 1);
    assert_eq!(events[0].kind(), Kind::Handover);
    assert_eq!(events[0].from.as_ref().unwrap().caller, "roc/a");
    assert_eq!(events[0].by.as_ref().unwrap().caller, "roc/a");
    assert_eq!(events[0].request_id, pending.request_id);
}

/// A requester that has gone must not be handed a vessel.
#[test]
fn no_handover_to_a_requester_that_has_gone() {
    let mut rig = Rig::new();
    let (a, b) = (rig.client("roc/a"), rig.client("roc/b"));
    rig.give(&a);
    rig.seen(&b);
    rig.call(|| b.request_control(None)).unwrap();
    let to = b.caller().clone();
    drop(b);
    while rig.control.is_live(&to) {
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(
        code(rig.call(|| a.release_control(Some(&to)))),
        Code::InvalidState
    );
    assert_eq!(rig.owner().as_deref(), Some("roc/a"));
}

#[test]
fn a_request_is_declined_cancelled_or_expires() {
    let mut rig = Rig::new();
    let (a, b) = (rig.client("roc/a"), rig.client("roc/b"));
    rig.give(&a);
    rig.seen(&b);
    let pending = |rig: &mut Rig| {
        let state = rig.call(|| b.request_control(None)).unwrap();
        rig.events();
        state.pending.unwrap().request_id
    };

    let id = pending(&mut rig);
    let decline = |id: &str| own::DeclineRequest {
        request_id: unique(),
        group: "motion".into(),
        pending_request_id: id.into(),
        reason: "busy".into(),
    };
    let call = |c: &StationClient, m: own::DeclineRequest| {
        c.call::<ControlOwnershipState>("control_ownership/v1", "decline", &m)
    };
    assert_eq!(
        code(rig.call(|| call(&b, decline(&id)))),
        Code::InvalidState
    );
    assert_eq!(
        code(rig.call(|| call(&a, decline("no")))),
        Code::InvalidState
    );
    rig.events();
    let state = rig.call(|| call(&a, decline(&id))).unwrap();
    assert_eq!(state.pending, None);
    let events = rig.events();
    assert_eq!(events[0].kind(), Kind::Declined);
    assert_eq!((&*events[0].request_id, &*events[0].reason), (&*id, "busy"));

    let id = pending(&mut rig);
    let cancel = own::CancelRequest {
        request_id: unique(),
        group: "motion".into(),
        pending_request_id: id,
    };
    let call = |c: &StationClient, m: own::CancelRequest| {
        c.call::<ControlOwnershipState>("control_ownership/v1", "cancel", &m)
    };
    let mine = cancel.clone();
    assert_eq!(code(rig.call(|| call(&a, mine))), Code::InvalidState);
    rig.events();
    let mut again = cancel;
    again.request_id = unique();
    rig.call(|| call(&b, again)).unwrap();
    assert_eq!(rig.kinds(), [Kind::Cancelled]);

    pending(&mut rig);
    rig.tick(29_000);
    assert!(rig.state().pending.is_some());
    rig.tick(30_000);
    assert_eq!(rig.state().pending, None);
    assert_eq!(rig.kinds(), [Kind::Expired]);

    // Any other change of owner ends it too.
    pending(&mut rig);
    rig.call(|| a.release_control(None)).unwrap();
    assert_eq!(rig.kinds(), [Kind::Release, Kind::Expired]);
    assert_eq!(rig.owner(), None);
}

#[test]
fn take_is_by_rank() {
    let mut rig = Rig::new();
    let (a, b, high) = (
        rig.client("roc/a"),
        rig.client("roc/b"),
        rig.client("roc/high"),
    );
    rig.give(&a);
    rig.seen(&b);
    rig.seen(&high);
    assert_eq!(
        code(rig.call(|| b.take_control(None))),
        Code::PermissionDenied
    );
    rig.events();
    rig.call(|| high.take_control(None)).unwrap();
    assert_eq!(rig.owner().as_deref(), Some("roc/high"));
    let events = rig.events();
    assert_eq!(events[0].kind(), Kind::Takeover);
    assert_eq!(events[0].from.as_ref().unwrap().caller, "roc/a");
    assert_eq!(
        code(rig.call(|| a.take_control(None))),
        Code::PermissionDenied
    );
    assert_eq!(
        code(rig.call(|| high.take_control(None))),
        Code::InvalidState
    );
    let allow = own::AllowTakeover {
        request_id: unique(),
        group: "motion".into(),
        allowed: true,
    };
    assert_eq!(
        code(rig.call(|| high.call::<ControlOwnershipState>(
            "control_ownership/v1",
            "allow_takeover",
            &allow
        ))),
        Code::Unsupported
    );
}

#[test]
fn a_repeated_call_changes_nothing() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.seen(&a);
    let session = rig.session.clone();
    let s = &session;
    let first = rig.call(move || raw_request(s, Some("roc/a"), "same", "motion", None));
    rig.events();
    let second = rig.call(move || raw_request(s, Some("roc/a"), "same", "motion", None));
    assert_eq!(first.unwrap(), second.unwrap());
    assert!(rig.events().is_empty());
    // Not even when it has been undone since; the answer says how things are.
    rig.call(|| a.release_control(None)).unwrap();
    let third = rig.call(move || raw_request(s, Some("roc/a"), "same", "motion", None));
    assert_eq!(third.unwrap().owner, None);
    rig.give(&a);
    // Another caller's is another call.
    let b = rig.client("roc/b");
    rig.seen(&b);
    let other = rig.call(move || raw_request(s, Some("roc/b"), "same", "motion", None));
    assert_eq!(other.unwrap().pending.unwrap().request_id, "same");
}

#[test]
fn an_order_giver_is_lost_with_its_token() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    rig.events();
    for s in 1..5 {
        rig.tick(s * 1_000);
        assert_eq!(rig.core.conn(), ConnState::Held(A));
    }
    let who = a.caller().clone();
    drop(a);
    while rig.control.is_live(&who) {
        std::thread::sleep(Duration::from_millis(5));
    }
    rig.tick(5_000);
    assert_eq!(rig.core.conn(), ConnState::Held(A));
    rig.tick(5_001);
    assert_eq!(rig.owner(), None);
    assert_eq!(rig.kinds(), [Kind::Reflex]);
}

#[test]
fn rc_is_named_and_takes_over() {
    let mut rig = Rig::with(|_| {}, "none");
    let a = rig.client("roc/a");
    rig.give(&a);
    rig.call(|| a.set_mapping(throttle())).unwrap();
    rig.events();
    // RC is at priority 100 in the example manifest.
    rig.core.request_conn(RC, Axes::ALL, ts(1)).unwrap();
    rig.control
        .after(Trigger::Request, &rig.core, SystemTime::now());
    assert_eq!(rig.owner().as_deref(), Some("vessel/coxswain/rc"));
    assert_eq!(rig.kinds(), [Kind::Takeover]);
    // Its sticks are streams, but not the bus's.
    let inputs: Vec<_> = rig.state().axes.iter().map(|a| a.input()).collect();
    assert_eq!(inputs, [Input::None, Input::None]);
    // The old owner's stream neither steers as RC nor keeps it alive.
    rig.core
        .sample(RC, coxswain_hosted::Axis::Yaw, 0.0, ts(900));
    rig.now_ms = 900;
    a.publish_percent("joystick_y_pct", 50.0).unwrap();
    std::thread::sleep(Duration::from_millis(100));
    rig.poll();
    rig.tick(1_100);
    assert_eq!(rig.kinds(), [Kind::Reflex]);
}

/// The boot holder proves itself alive if the manifest names its caller, and
/// is on its own if not.
#[test]
fn the_boot_holder_has_to_prove_itself() {
    let with_caller = |setup: &mut Setup| {
        setup.stations.push(Station {
            id: AUTONOMY,
            caller: caller("vessel/nav"),
            may_reset: false,
        });
    };
    let mut rig = Rig::with(with_caller, "autonomy");
    assert_eq!(rig.owner().as_deref(), Some("vessel/nav"));
    rig.tick(1_000);
    assert_eq!(rig.core.conn(), ConnState::Held(AUTONOMY));
    rig.tick(1_001);
    assert_eq!(rig.core.conn(), ConnState::Unheld);

    let mut rig = Rig::with(|_| {}, "autonomy");
    assert_eq!(rig.owner().as_deref(), Some("vessel/coxswain/autonomy"));
    rig.tick(60_000);
    assert_eq!(rig.core.conn(), ConnState::Held(AUTONOMY));
}

// ------------------------------------------------------------------- stop

#[test]
fn a_latched_stop_refuses_every_act() {
    let mut rig = Rig::new();
    let (a, high) = (rig.client("roc/a"), rig.client("roc/high"));
    rig.give(&a);
    rig.seen(&high);
    // The deprecated stop, into the same latch.
    let response: EmergencyStopResponse = rig
        .call(|| {
            a.call(
                "vehicle_lifecycle/v1",
                "emergency_stop",
                &EmergencyStopRequest::default(),
            )
        })
        .unwrap();
    assert_eq!(response.result(), CommandResult::Accepted);
    let latched = rig.latch.state().request_id;
    assert!(!latched.is_empty());

    assert_eq!(
        code(rig.call(|| high.take_control(None))),
        Code::InvalidState
    );
    assert_eq!(
        code(rig.call(|| a.release_control(None))),
        Code::InvalidState
    );
    assert_eq!(code(rig.call(|| a.arm(true))), Code::InvalidState);
    assert_eq!(code(rig.call(|| a.set_heading(1.0))), Code::InvalidState);
    assert_eq!(
        code(rig.call(|| a.set_mapping(throttle()))),
        Code::InvalidState
    );
    assert_eq!(rig.owner().as_deref(), Some("roc/a"));

    // The manifest lets A reset, not HIGH.
    let reset = |c: &StationClient| {
        c.call::<coxswain_keelson::proto::keelson::EmergencyStopState>(
            "emergency_stop/v1",
            "reset",
            &coxswain_keelson::proto::keelson::interfaces::emergency_stop::ResetRequest {
                request_id: latched.clone(),
            },
        )
    };
    assert_eq!(code(rig.call(|| reset(&high))), Code::PermissionDenied);
    rig.call(|| reset(&a)).unwrap();
    rig.call(|| a.set_heading(1.0)).unwrap();
}

#[test]
fn anyone_resets_where_no_caller_is_declared() {
    let rig = Rig::with(|s| s.stations.clear(), "none");
    assert!(rig.control.may_reset(None));
    let rig = Rig::new();
    assert!(!rig.control.may_reset(None));
    assert!(rig.control.may_reset(Some(&caller("roc/a"))));
    assert!(!rig.control.may_reset(Some(&caller("roc/b"))));
}

// ------------------------------------------------------------------- acts

#[test]
fn only_the_owner_acts() {
    let mut rig = Rig::new();
    let (a, b, stranger) = (
        rig.client("roc/a"),
        rig.client("roc/b"),
        rig.client("roc/stranger"),
    );
    rig.give(&a);
    rig.events();
    assert_eq!(
        code(rig.call(|| stranger.arm(true))),
        Code::PermissionDenied
    );
    assert!(rig.events().is_empty(), "strangers are not recorded");
    assert_eq!(
        code(rig.call(|| b.set_heading(1.0))),
        Code::PermissionDenied
    );
    assert_eq!(
        code(rig.call(|| b.set_mapping(throttle()))),
        Code::PermissionDenied
    );
    let events = rig.events();
    assert_eq!(events.len(), 2);
    assert_eq!(events[0].kind(), Kind::Refused);
    assert_eq!(events[0].by.as_ref().unwrap().caller, "roc/b");
    assert!(
        events[0].reason.starts_with("set_steering_order"),
        "{}",
        events[0].reason
    );

    // No tick yet, so no estimate to arm on.
    let response = rig.call(|| a.arm(true)).unwrap();
    assert_eq!(response.result(), CommandResult::TemporarilyRejected);
    let mode: SetModeResponse = rig
        .call(|| {
            a.call(
                "vehicle_lifecycle/v1",
                "set_mode",
                &SetModeRequest::default(),
            )
        })
        .unwrap();
    assert_eq!(mode.result(), CommandResult::Unsupported);
}

fn steering(order: nav::SteeringOrder) -> nav::SetSteeringOrderRequest {
    nav::SetSteeringOrderRequest {
        timestamp: None,
        order: Some(order),
    }
}

#[test]
fn headings_and_speeds_make_an_order() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    // At a speed she has to know where from.
    let target = nav::NavigationTarget {
        latitude: 57.0,
        longitude: 11.0,
        ground_speed_mps: Some(2.0),
        ..Default::default()
    };
    let go = || {
        a.call::<nav::NavigationTargetResponse>(
            "vehicle_navigation/v1",
            "set_navigation_target",
            &target,
        )
    };
    assert_eq!(code(rig.call(go)), Code::InvalidState);
    rig.locate();
    let heading = |deg: f64, speed_mps| {
        Some(Setpoint::HeadingSpeed {
            heading_rad: deg.to_radians(),
            speed_mps,
        })
    };
    // A heading alone is held at rest.
    rig.call(|| a.set_heading(90.0)).unwrap();
    assert_eq!(rig.core.standing_order(), heading(90.0, 0.0));
    rig.call(|| a.set_cruise_speed(2.0)).unwrap();
    assert_eq!(rig.core.standing_order(), heading(90.0, 2.0));
    rig.call(|| a.set_heading(10.0)).unwrap();
    assert_eq!(rig.core.standing_order(), heading(10.0, 2.0));
    // A position, at the cruise speed.
    rig.call(|| a.set_target(57.0, 11.0)).unwrap();
    let Some(Setpoint::FollowPath { path, speed_mps }) = rig.core.standing_order() else {
        panic!("{:?}", rig.core.standing_order());
    };
    assert_eq!((path.len(), speed_mps), (2, 2.0));
    assert!((path.as_slice()[1].lat_rad - 57.0_f64.to_radians()).abs() < 1e-12);

    // Refused or unsupported, the order in force stays.
    let order = rig.core.standing_order();
    let call = |o: nav::SteeringOrder| {
        a.call::<nav::SetSteeringOrderResponse>(
            "vehicle_navigation/v1",
            "set_steering_order",
            &steering(o),
        )
    };
    use nav::steering_order::{Frame, Turn};
    let good = nav::SteeringOrder {
        frame: Some(Frame::HeadingDeg(1.0)),
        ..Default::default()
    };
    for (o, why) in [
        (nav::SteeringOrder::default(), "no frame"),
        (
            nav::SteeringOrder {
                frame: Some(Frame::HeadingDeg(360.0)),
                ..good
            },
            "range",
        ),
        (
            nav::SteeringOrder {
                frame: Some(Frame::HeadingDeg(f64::NAN)),
                ..good
            },
            "nan",
        ),
        (
            nav::SteeringOrder {
                turn: Some(Turn::RateOfTurnDegps(0.0)),
                ..good
            },
            "turn",
        ),
    ] {
        assert_eq!(code(rig.call(|| call(o))), Code::InvalidArgument, "{why}");
    }
    for o in [
        nav::SteeringOrder {
            frame: Some(Frame::CourseOverGroundDeg(1.0)),
            ..good
        },
        nav::SteeringOrder {
            turn: Some(Turn::TurnRadiusM(50.0)),
            ..good
        },
        nav::SteeringOrder {
            turn_direction: nav::TurnDirection::Port as i32,
            ..good
        },
    ] {
        let response = rig.call(|| call(o)).unwrap();
        assert_eq!(response.result(), CommandResult::Unsupported, "{o:?}");
    }
    for speed in [-1.0, f32::NAN, f32::INFINITY] {
        assert_eq!(
            code(rig.call(|| a.set_cruise_speed(speed))),
            Code::InvalidArgument
        );
    }
    for (lat, lon) in [(91.0, 0.0), (0.0, 181.0), (f64::NAN, 0.0)] {
        assert_eq!(
            code(rig.call(|| a.set_target(lat, lon))),
            Code::InvalidArgument
        );
    }
    assert_eq!(rig.core.standing_order(), order);
}

/// A speed is part of an order, so it goes when an order would.
#[test]
fn a_cruise_speed_ends_with_the_order() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    let speed = |rig: &mut Rig| {
        rig.call(|| a.set_heading(90.0)).unwrap();
        match rig.core.standing_order() {
            Some(Setpoint::HeadingSpeed { speed_mps, .. }) => speed_mps,
            other => panic!("{other:?}"),
        }
    };
    rig.call(|| a.set_cruise_speed(3.0)).unwrap();
    assert_eq!(speed(&mut rig), 3.0);

    rig.call(|| a.arm(false)).unwrap();
    assert_eq!(speed(&mut rig), 0.0, "disarmed");

    rig.call(|| a.set_cruise_speed(3.0)).unwrap();
    rig.core.stop_report(StopSource::Rc, true, ts(0));
    assert_eq!(
        code(rig.call(|| a.set_cruise_speed(4.0))),
        Code::InvalidState
    );
    rig.core.stop_report(StopSource::Rc, false, ts(0));
    assert_eq!(speed(&mut rig), 0.0, "stopped");

    rig.call(|| a.set_cruise_speed(3.0)).unwrap();
    rig.call(|| a.release_control(None)).unwrap();
    rig.call(|| a.request_control(None)).unwrap();
    assert_eq!(speed(&mut rig), 0.0, "released");
}

// ---------------------------------------------------------------- streams

#[test]
fn streams_steer_for_their_owner_only() {
    let mut rig = Rig::new();
    let (a, high) = (rig.client("roc/a"), rig.client("roc/high"));
    // Streams prove a station alive, and orders do not.
    let mut tokenless = Rig::new();
    let session = tokenless.session.clone();
    let s = &session;
    let got =
        tokenless.call(move || raw_request(s, Some("roc/a"), "x", "motion", Some(throttle())));
    assert_eq!(got.unwrap().owner.unwrap().caller, "roc/a");

    let state = rig.call(|| a.request_control(Some(throttle()))).unwrap();
    let axis = |state: &ControlOwnershipState, name: &str| {
        let axis = state.axes.iter().find(|a| a.name == name).unwrap();
        (axis.input(), axis.source_key.clone())
    };
    let key = "cox_test/@v0/roc/pubsub/joystick_y_pct/a".to_string();
    assert_eq!(axis(&state, "throttle"), (Input::Live, key.clone()));
    assert_eq!(axis(&state, "steering"), (Input::None, String::new()));
    let in_force: ControlAxisMapping = rig
        .call(|| high.call("vehicle_control/v1", "get_control_mapping", &()))
        .unwrap();
    assert_eq!(in_force, throttle());
    assert_eq!(code(rig.call(|| a.set_heading(1.0))), Code::InvalidState);
    assert_eq!(
        code(rig.call(|| a.set_cruise_speed(1.0))),
        Code::InvalidState
    );
    rig.tick(0);
    rig.events();

    // Samples keep it, and they are what does: the token is there throughout.
    let feed = |rig: &mut Rig, ms: u64| {
        rig.now_ms = ms;
        a.publish_percent("joystick_y_pct", 50.0).unwrap();
        // Until it has arrived, as the clock stands still.
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            rig.poll();
            let state = rig.state();
            let throttle = state.axes.iter().find(|a| a.name == "throttle").unwrap();
            if throttle.input() == Input::Live {
                break;
            }
            assert!(Instant::now() < deadline, "no sample");
        }
        rig.tick(ms)
    };
    for ms in [900, 1_800] {
        feed(&mut rig, ms);
        assert_eq!(rig.core.conn(), ConnState::Held(A));
    }
    rig.tick(2_301);
    assert_eq!(axis(&rig.state(), "throttle"), (Input::Stale, key));
    feed(&mut rig, 2_400);
    assert_eq!(rig.kinds(), [Kind::Stale, Kind::Live]);
    rig.tick(3_401);
    assert_eq!(rig.owner(), None);
    assert_eq!(*rig.kinds().last().unwrap(), Kind::Reflex);

    // The old streams do not steer for the next owner.
    rig.give(&high);
    let in_force: ControlAxisMapping = rig
        .call(|| high.call("vehicle_control/v1", "get_control_mapping", &()))
        .unwrap();
    assert!(in_force.axes.is_empty());
    rig.call(|| high.set_heading(1.0)).unwrap();
}

/// A take and a sample in one pass: the sample came over streams since
/// disconnected, and must not count as the new owner's.
#[test]
fn a_sample_in_flight_over_a_take_does_not_count() {
    let mut rig = Rig::new();
    let (a, high) = (rig.client("roc/a"), rig.client("roc/high"));
    rig.seen(&high);
    rig.call(|| a.request_control(Some(throttle()))).unwrap();
    a.publish_percent("joystick_y_pct", 50.0).unwrap();
    let sample = loop {
        match rig.server.poll().into_iter().next() {
            Some(Event::Sample(s)) => break s,
            Some(_) => panic!("not a sample"),
            None => std::thread::sleep(Duration::from_millis(1)),
        }
    };
    rig.call(|| high.take_control(Some(throttle()))).unwrap();
    rig.now_ms = 600;
    rig.control.sample(&sample, &mut rig.core, ts(600));
    rig.tick(600);
    let state = rig.state();
    let axis = state.axes.iter().find(|a| a.name == "throttle").unwrap();
    assert_eq!(axis.input(), Input::Stale);
}

#[test]
fn bad_mappings_change_nothing() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    rig.call(|| a.set_heading(1.0)).unwrap();
    let mut wild = throttle();
    wild.axes.get_mut("throttle").unwrap().source_id = "*".into();
    assert_eq!(
        code(rig.call(|| a.set_mapping(wild))),
        Code::InvalidArgument
    );
    assert!(rig.core.standing_order().is_some());

    let mut rig = Rig::with(|s| s.full_helm = None, "none");
    let a = rig.client("roc/a");
    rig.give(&a);
    assert_eq!(
        code(rig.call(|| a.set_mapping(throttle()))),
        Code::Unsupported
    );
}

/// A joystick that outlives its station cannot keep it in control once a stop
/// has disconnected it.
#[test]
fn a_stop_leaves_no_stream_keeping_a_dead_station() {
    let mut rig = Rig::new();
    let session = rig.session.clone();
    let s = &session;
    rig.call(move || raw_request(s, Some("roc/a"), "x", "motion", Some(throttle())))
        .unwrap();
    rig.core.stop_report(StopSource::External, true, ts(0));
    rig.core.stop_report(StopSource::External, false, ts(0));
    rig.control
        .after(Trigger::Stop, &rig.core, SystemTime::now());
    // Another process, publishing on.
    let joystick = keelson_sample(50.0);
    for ms in [400, 800, 1_200] {
        rig.now_ms = ms;
        session
            .put("cox_test/@v0/roc/pubsub/joystick_y_pct/a", joystick.clone())
            .wait()
            .unwrap();
        std::thread::sleep(Duration::from_millis(50));
        rig.tick(ms);
    }
    assert_eq!(rig.core.conn(), ConnState::Unheld);
}

fn keelson_sample(percent: f32) -> Vec<u8> {
    use coxswain_keelson::proto::{core::Envelope, keelson::TimestampedFloat};
    Envelope {
        enclosed_at: Some(coxswain_keelson::wall_to_proto(SystemTime::now())),
        payload: TimestampedFloat {
            value: percent,
            ..Default::default()
        }
        .encode_to_vec(),
    }
    .encode_to_vec()
}

/// What a deflection demands, on an armed vessel: percent of `[helm]`, the
/// throttle as surge and the steering as yaw.
#[test]
fn deflections_demand_their_share_of_full_helm() {
    let mut rig = Rig::new();
    rig.locate();
    let a = rig.client("roc/a");
    let mut both = throttle();
    both.axes.insert(
        "steering".into(),
        ControlAxis {
            subject: "joystick_x_pct".into(),
            invert: true,
            ..both.axes["throttle"].clone()
        },
    );
    rig.call(|| a.request_control(Some(both))).unwrap();
    let armed = rig.call(|| a.arm(true)).unwrap();
    assert_eq!(armed.result(), CommandResult::Accepted, "{}", armed.detail);
    let expected = Setpoint::DirectEffort(coxswain_contract::ForceDemand {
        surge_n: 50.0,
        sway_n: 0.0,
        yaw_nm: -10.0,
    });
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        a.publish_percent("joystick_y_pct", 50.0).unwrap();
        a.publish_percent("joystick_x_pct", 20.0).unwrap();
        std::thread::sleep(Duration::from_millis(5));
        let d = rig.tick(0).directive;
        if d.setpoint == expected {
            break;
        }
        assert!(Instant::now() < deadline, "{d:?}");
    }
}

// ----------------------------------------------------------------- routes

/// `north_m`, `east_m` of home.
fn at(north_m: f64, east_m: f64) -> MissionItem {
    let p = LocalFrame::new(home()).to_geo(north_m, east_m);
    waypoint(p.lat_rad.to_degrees(), p.lon_rad.to_degrees())
}

fn speed(speed_mps: f64) -> MissionItem {
    MissionItem {
        autocontinue: true,
        step: Some(Step::ChangeSpeed(ChangeSpeed { speed_mps })),
    }
}

fn mission(items: &[MissionItem]) -> Mission {
    Mission {
        items: items.to_vec(),
    }
}

fn path_of(rig: &Rig) -> Option<(usize, f64)> {
    match rig.core.standing_order() {
        Some(Setpoint::FollowPath { path, speed_mps }) => Some((path.len(), speed_mps)),
        _ => None,
    }
}

#[test]
fn a_route_starts_only_when_told() {
    let mut rig = Rig::new();
    let (a, b) = (rig.client("roc/a"), rig.client("roc/b"));
    rig.give(&a);
    rig.seen(&b);
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);
    let first = mission(&[speed(1.0), at(50.0, 0.0), at(50.0, 50.0)]);
    let m = &first;
    assert_eq!(
        code(rig.call(|| b.upload_mission(m))),
        Code::PermissionDenied
    );
    let up = rig.call(|| a.upload_mission(m)).unwrap();
    assert_eq!(up.result(), CommandResult::Accepted);
    assert_eq!(rig.core.standing_order(), None);
    let got: Mission = rig
        .call(|| b.call("vehicle_mission/v1", "download_mission", &()))
        .unwrap();
    assert_eq!(got, first);
    // Disarmed, and nowhere yet.
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);
    rig.locate();
    rig.call(|| a.arm(true)).unwrap();
    let started = rig.call(|| a.start_mission(0)).unwrap();
    assert_eq!(started.seq_actual, 1);
    assert_eq!(path_of(&rig), Some((3, 1.0)));
    assert_eq!(code(rig.call(|| a.start_mission(3))), Code::InvalidArgument);
    assert_eq!(
        code(rig.call(|| b.start_mission(0))),
        Code::PermissionDenied
    );

    // A new one is stored, and a bad one is not.
    let second = mission(&[speed(2.0), at(10.0, 0.0)]);
    let m = &second;
    rig.call(|| a.upload_mission(m)).unwrap();
    let bad = mission(&[at(10.0, 0.0), speed(1.0)]);
    let m = &bad;
    let up = rig.call(|| a.upload_mission(m)).unwrap();
    assert_eq!(up.result(), CommandResult::Unsupported);
    assert!(up.detail.starts_with("item 1"), "{}", up.detail);
    let empty = Mission::default();
    let m = &empty;
    assert_eq!(
        code(rig.call(|| a.upload_mission(m))),
        Code::InvalidArgument
    );
    let long = mission(&vec![at(10.0, 0.0); 16]);
    let m = &long;
    let up = rig.call(|| a.upload_mission(m)).unwrap();
    assert_eq!(up.result(), CommandResult::Failed);
    assert_eq!(path_of(&rig), Some((3, 1.0)), "the old one is still run");
    rig.call(|| a.start_mission(0)).unwrap();
    assert_eq!(path_of(&rig), Some((2, 2.0)));

    let clear = || {
        a.call::<ClearMissionResponse>(
            "vehicle_mission/v1",
            "clear_mission",
            &ClearMissionRequest::default(),
        )
    };
    // A target is a path too, and not the route.
    rig.call(|| a.set_target(57.7, 11.9)).unwrap();
    rig.call(|| a.set_cruise_speed(1.0)).unwrap();
    let order = rig.core.standing_order();
    assert!(path_of(&rig).is_some());
    rig.call(clear).unwrap();
    assert_eq!(rig.core.standing_order(), order);

    // Clearing ends the route.
    rig.call(|| a.upload_mission(&second)).unwrap();
    rig.call(|| a.start_mission(0)).unwrap();
    rig.call(clear).unwrap();
    assert_eq!(rig.core.standing_order(), Some(Setpoint::Idle));
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);
    rig.call(|| a.set_heading(10.0)).unwrap();
    let order = rig.core.standing_order();
    rig.call(clear).unwrap();
    assert_eq!(rig.core.standing_order(), order);
}

/// A route starts on an armed vessel only, so it starts where she is when
/// it starts, and arming does not set her off on one.
#[test]
fn a_route_starts_only_when_armed() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    rig.locate();
    let m = &mission(&[speed(1.0), at(50.0, 0.0)]);
    rig.call(|| a.upload_mission(m)).unwrap();
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);
    assert_eq!(rig.core.standing_order(), None);
    rig.call(|| a.arm(true)).unwrap();
    assert_eq!(rig.core.standing_order(), None, "arming starts nothing");
    rig.call(|| a.start_mission(0)).unwrap();
    assert_eq!(path_of(&rig), Some((2, 1.0)));
}

/// Without a speed of its own a route takes the cruise speed, and it needs
/// one.
#[test]
fn a_route_needs_a_speed() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    rig.locate();
    rig.call(|| a.arm(true)).unwrap();
    let m = &mission(&[at(50.0, 0.0)]);
    rig.call(|| a.upload_mission(m)).unwrap();
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);
    rig.call(|| a.set_cruise_speed(1.5)).unwrap();
    rig.call(|| a.start_mission(0)).unwrap();
    assert_eq!(path_of(&rig), Some((2, 1.5)));
}

/// Nor while a failsafe holds her, or a stop: the route would set off when
/// it cleared, from where she was when it was started.
#[test]
fn a_route_does_not_start_under_a_failsafe() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    rig.locate();
    rig.call(|| a.arm(true)).unwrap();
    let m = &mission(&[speed(1.0), at(50.0, 0.0)]);
    rig.call(|| a.upload_mission(m)).unwrap();

    // No position for a minute.
    let mut out = rig.tick(100);
    for ms in (1_000..=60_000).step_by(1_000) {
        out = rig.tick(ms);
    }
    assert_eq!(out.directive.arming, coxswain_contract::ArmingState::Armed);
    assert!(out.directive.failsafe.is_some());
    let refused = rig.call(|| a.start_mission(0));
    assert!(format!("{refused:?}").contains("failsafe"), "{refused:?}");
    assert_eq!(code(refused), Code::InvalidState);
    assert_eq!(rig.core.standing_order(), None);

    rig.core.stop_report(StopSource::Rc, true, ts(60_000));
    let refused = rig.call(|| a.start_mission(0));
    assert!(format!("{refused:?}").contains("stopped"), "{refused:?}");
}

/// A path is followed at 0.1 m/s or more. A route does not start slower, a
/// target asked for at zero is approached at guidance's own speed, and a
/// path in force is not slowed below it: neither to stand near still while
/// under way, nor to be turned into a hold she runs to faster.
#[test]
fn a_path_needs_a_speed_it_moves_at() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    rig.locate();
    rig.call(|| a.arm(true)).unwrap();
    let m = &mission(&[at(50.0, 0.0)]);
    rig.call(|| a.upload_mission(m)).unwrap();

    // Steering alone leaves a heading at rest in force.
    rig.call(|| a.set_heading(10.0)).unwrap();
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);
    rig.call(|| a.set_cruise_speed(0.0)).unwrap();
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);
    rig.call(|| a.set_cruise_speed(0.05)).unwrap();
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);

    let p = LocalFrame::new(home()).to_geo(40.0, 0.0);
    let target = |speed: Option<f32>| nav::NavigationTarget {
        latitude: p.lat_rad.to_degrees(),
        longitude: p.lon_rad.to_degrees(),
        ground_speed_mps: speed,
        ..Default::default()
    };
    let hold = Some(Setpoint::StationKeep { position: p });
    let t = &target(Some(0.0));
    let _: nav::NavigationTargetResponse = rig
        .call(|| a.call("vehicle_navigation/v1", "set_navigation_target", t))
        .unwrap();
    assert_eq!(rig.core.standing_order(), hold);
    let t = &target(Some(0.05));
    let slow = rig.call(|| {
        a.call::<nav::NavigationTargetResponse>("vehicle_navigation/v1", "set_navigation_target", t)
    });
    assert_eq!(code(slow), Code::InvalidArgument);
    let t = &target(Some(1.0));
    let _: nav::NavigationTargetResponse = rig
        .call(|| a.call("vehicle_navigation/v1", "set_navigation_target", t))
        .unwrap();
    assert_eq!(path_of(&rig), Some((2, 1.0)));
    for slow in [0.0, 0.05] {
        assert_eq!(
            code(rig.call(|| a.set_cruise_speed(slow))),
            Code::InvalidArgument
        );
        assert_eq!(path_of(&rig), Some((2, 1.0)));
    }

    rig.call(|| a.start_mission(0)).unwrap();
    for slow in [0.0, 0.05] {
        assert_eq!(
            code(rig.call(|| a.set_cruise_speed(slow))),
            Code::InvalidArgument
        );
        assert_eq!(path_of(&rig), Some((2, 1.0)));
    }
}

#[test]
fn a_stopped_route_stays_stopped_and_stored() {
    let mut rig = Rig::new();
    let a = rig.client("roc/a");
    rig.give(&a);
    rig.locate();
    rig.call(|| a.arm(true)).unwrap();
    let m = &mission(&[speed(1.0), at(50.0, 0.0)]);
    rig.call(|| a.upload_mission(m)).unwrap();
    rig.call(|| a.start_mission(0)).unwrap();
    rig.core.stop_report(StopSource::Rc, true, ts(0));
    rig.core.stop_report(StopSource::Rc, false, ts(0));
    assert_eq!(rig.core.standing_order(), None);
    // A stop disarms; the route waits for arming again.
    assert_eq!(rig.core.arming(), coxswain_contract::ArmingState::Disarmed);
    assert_eq!(code(rig.call(|| a.start_mission(0))), Code::InvalidState);
    rig.call(|| a.arm(true)).unwrap();
    rig.call(|| a.start_mission(0)).unwrap();
    assert_eq!(path_of(&rig), Some((2, 1.0)));
}

/// The plant, driven by what the core commands.
struct Sea {
    sim: Simulator,
    track: Vec<VesselState>,
    /// The step of the route at each change.
    items: Vec<Option<u32>>,
}

impl Sea {
    fn new() -> Self {
        let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
        let ModelParams::Fossen3Dof(params) = manifest.config.estimator.model else {
            panic!("the example has a model");
        };
        let mut sim = Simulator::new(&params, home(), ts(0), 1).unwrap();
        sim.add_gnss(SensorId(0), GnssModel::new(5.0, 0.2));
        sim.add_heading(SensorId(3), HeadingModel::new(10.0, 0.005));
        sim.add_yaw_rate(SensorId(1), YawRateModel::new(20.0, 0.005));
        Self {
            sim,
            track: Vec::new(),
            items: Vec::new(),
        }
    }

    fn sail(&mut self, rig: &mut Rig, seconds: f64, mut done: impl FnMut(&Self) -> bool) {
        for _ in 0..(seconds * 10.0) as usize {
            for m in self.sim.step(Duration::from_millis(100)) {
                rig.core.ingest(&m).unwrap();
            }
            let out = rig.tick(self.sim.now().as_nanos() / 1_000_000);
            self.sim.apply_command(&out.command);
            self.track.push(self.sim.truth());
            let item = rig.control.current_mission_item().map(|i| i.seq);
            if self.items.last() != Some(&item) {
                self.items.push(item);
            }
            if done(self) {
                return;
            }
        }
    }

    /// Closest she came to a point, metres.
    fn closest(&self, north_m: f64, east_m: f64) -> f64 {
        let frame = LocalFrame::new(home());
        self.track
            .iter()
            .map(|s| {
                let (n, e) = frame.to_local(s.pose.position);
                (n - north_m).hypot(e - east_m)
            })
            .fold(f64::INFINITY, f64::min)
    }

    fn surge(&self) -> f64 {
        self.sim.truth().velocity.surge_mps
    }

    /// `a` owns an armed vessel.
    fn depart(&mut self, rig: &mut Rig, a: &StationClient) {
        self.sail(rig, 1.0, |_| false);
        rig.give(a);
        let armed = rig.call(|| a.arm(true)).unwrap();
        assert_eq!(armed.result(), CommandResult::Accepted, "{}", armed.detail);
    }
}

/// She goes to every waypoint, the first included, and holds at the last.
/// Neither another speed nor a failsafe on the way makes her start over.
#[test]
fn a_route_is_sailed_to_the_end() {
    let mut rig = Rig::new();
    let mut sea = Sea::new();
    let a = rig.client("roc/a");
    sea.depart(&mut rig, &a);
    // Round a square and back past where she began, so that starting over
    // would show. The first waypoint is off the line to the second.
    let points = [
        (0.0, 40.0),
        (40.0, 40.0),
        (40.0, 0.0),
        (0.0, 0.0),
        (-40.0, 0.0),
    ];
    let mut items = vec![speed(1.5)];
    items.extend(points.map(|(n, e)| at(n, e)));
    let m = &mission(&items);
    rig.call(|| a.upload_mission(m)).unwrap();
    rig.call(|| a.start_mission(0)).unwrap();

    sea.sail(&mut rig, 200.0, |s| s.items.last() == Some(&Some(3)));
    sea.sail(&mut rig, 10.0, |_| false);
    assert!((1.2..1.8).contains(&sea.surge()), "{:.2} m/s", sea.surge());
    rig.call(|| a.set_cruise_speed(1.0)).unwrap();
    sea.sail(&mut rig, 5.0, |_| false);
    assert!((0.7..1.3).contains(&sea.surge()), "{:.2} m/s", sea.surge());

    // No position for a while.
    sea.sim.set_dropout(SensorId(0), true);
    sea.sail(&mut rig, 10.0, |s| s.items.last() == Some(&None));
    assert_eq!(sea.items.last(), Some(&None));
    sea.sim.set_dropout(SensorId(0), false);

    sea.sail(&mut rig, 400.0, |_| false);
    for (n, e) in points {
        let d = sea.closest(n, e);
        assert!(d < 7.0, "({n}, {e}) passed at {d:.1} m");
    }
    let seqs: Vec<u32> = sea.items.iter().flatten().copied().collect();
    assert_eq!(seqs, [1, 2, 3, 3, 4, 5]);
    let (n, e) = LocalFrame::new(home()).to_local(sea.sim.truth().pose.position);
    assert!((n + 40.0).hypot(e) < 7.0, "holding at ({n:.1}, {e:.1})");
}

#[test]
fn a_target_is_reached_at_the_speed_asked_for() {
    let mut rig = Rig::new();
    let mut sea = Sea::new();
    let a = rig.client("roc/a");
    sea.depart(&mut rig, &a);
    // Slower than guidance's own approach to a point.
    let p = LocalFrame::new(home()).to_geo(40.0, 0.0);
    let target = &nav::NavigationTarget {
        latitude: p.lat_rad.to_degrees(),
        longitude: p.lon_rad.to_degrees(),
        ground_speed_mps: Some(1.0),
        ..Default::default()
    };
    let response: nav::NavigationTargetResponse = rig
        .call(|| a.call("vehicle_navigation/v1", "set_navigation_target", target))
        .unwrap();
    assert_eq!(response.result(), CommandResult::Accepted);
    sea.sail(&mut rig, 20.0, |_| false);
    assert!((0.7..1.3).contains(&sea.surge()), "{:.2} m/s", sea.surge());
    sea.sail(&mut rig, 60.0, |_| false);
    let (n, e) = LocalFrame::new(home()).to_local(sea.sim.truth().pose.position);
    assert!((n - 40.0).hypot(e) < 7.0, "holding at ({n:.1}, {e:.1})");
}
