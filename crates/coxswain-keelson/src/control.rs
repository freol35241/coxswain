//! The Keelson interfaces that command the vessel (D-041): they take and give
//! up the conn, arm, order, and connect streams. This module moves bytes.
//! Calls and stream samples arrive through [`crate::CommandServer::poll`],
//! and the hosted loop decides.

use std::collections::HashSet;
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};

use prost::Message;
use zenoh::Wait;
use zenoh::pubsub::Subscriber;
use zenoh::sample::SampleKind;

use crate::command::Event;
use crate::convert::open;
use crate::emergency_stop::EmergencyCall;
use crate::error::{Error, or_abort};
use crate::keys::{self, COXSWAIN};
use crate::proto::keelson::interfaces::control_ownership::{
    AllowTakeover, CancelRequest, DeclineRequest, ReleaseControl, RequestControl, TakeControl,
};
use crate::proto::keelson::interfaces::vehicle_control::{ControlAxis, ControlAxisMapping};
use crate::proto::keelson::interfaces::vehicle_lifecycle::ArmRequest;
use crate::proto::keelson::interfaces::vehicle_mission::SetCurrentWaypointRequest;
use crate::proto::keelson::interfaces::vehicle_navigation::{
    NavigationTarget, SetCruiseSpeedRequest, SetSteeringOrderRequest,
};
use crate::proto::keelson::{Mission, TimestampedFloat};
use crate::rpc::{self, Call, Caller, Code};

pub(crate) const CONTROL_OWNERSHIP: &str = "control_ownership/v1";
pub(crate) const VEHICLE_CONTROL: &str = "vehicle_control/v1";
pub(crate) const VEHICLE_LIFECYCLE: &str = "vehicle_lifecycle/v1";
pub(crate) const VEHICLE_MISSION: &str = "vehicle_mission/v1";
pub(crate) const VEHICLE_NAVIGATION: &str = "vehicle_navigation/v1";

/// The one control group: owning it is holding the conn.
pub const GROUP: &str = "motion";

#[derive(Clone, Debug)]
pub enum Ownership {
    Request(RequestControl),
    Decline(DeclineRequest),
    Cancel(CancelRequest),
    Release(ReleaseControl),
    AllowTakeover(AllowTakeover),
    Take(TakeControl),
}

impl Ownership {
    pub fn request_id(&self) -> &str {
        match self {
            Self::Request(r) => &r.request_id,
            Self::Decline(r) => &r.request_id,
            Self::Cancel(r) => &r.request_id,
            Self::Release(r) => &r.request_id,
            Self::AllowTakeover(r) => &r.request_id,
            Self::Take(r) => &r.request_id,
        }
    }

    pub fn group(&self) -> &str {
        match self {
            Self::Request(r) => &r.group,
            Self::Decline(r) => &r.group,
            Self::Cancel(r) => &r.group,
            Self::Release(r) => &r.group,
            Self::AllowTakeover(r) => &r.group,
            Self::Take(r) => &r.group,
        }
    }
}

#[derive(Clone, Debug)]
pub enum Request {
    Ownership(Ownership),
    Arm(bool),
    SetMode,
    SetMapping(ControlAxisMapping),
    GetMapping,
    Target(NavigationTarget),
    CruiseSpeed(SetCruiseSpeedRequest),
    Steering(SetSteeringOrderRequest),
    UploadMission(Mission),
    DownloadMission,
    ClearMission,
    SetCurrentWaypoint(u32),
}

/// A decoded call, to be answered through `call`.
pub struct Command {
    pub procedure: &'static str,
    pub request: Request,
    pub call: Call,
}

#[derive(Copy, Clone)]
enum Route {
    Command(fn(&Call) -> Result<Request, Error>),
    /// The deprecated `vehicle_lifecycle/v1/emergency_stop`.
    EmergencyStop,
}

type Procedure = (&'static str, Route);

const OWNERSHIP_PROCEDURES: [Procedure; 6] = [
    ("request", Route::Command(|c| own(c, Ownership::Request))),
    ("decline", Route::Command(|c| own(c, Ownership::Decline))),
    ("cancel", Route::Command(|c| own(c, Ownership::Cancel))),
    ("release", Route::Command(|c| own(c, Ownership::Release))),
    (
        "allow_takeover",
        Route::Command(|c| own(c, Ownership::AllowTakeover)),
    ),
    ("take", Route::Command(|c| own(c, Ownership::Take))),
];

const CONTROL_PROCEDURES: [Procedure; 2] = [
    (
        "set_control_mapping",
        Route::Command(|c| c.request().map(Request::SetMapping)),
    ),
    (
        "get_control_mapping",
        Route::Command(|_| Ok(Request::GetMapping)),
    ),
];

const LIFECYCLE_PROCEDURES: [Procedure; 3] = [
    (
        "arm",
        Route::Command(|c| c.request().map(|r: ArmRequest| Request::Arm(r.arm))),
    ),
    ("set_mode", Route::Command(|_| Ok(Request::SetMode))),
    ("emergency_stop", Route::EmergencyStop),
];

const NAVIGATION_PROCEDURES: [Procedure; 3] = [
    (
        "set_navigation_target",
        Route::Command(|c| c.request().map(Request::Target)),
    ),
    (
        "set_cruise_speed",
        Route::Command(|c| c.request().map(Request::CruiseSpeed)),
    ),
    (
        "set_steering_order",
        Route::Command(|c| c.request().map(Request::Steering)),
    ),
];

const MISSION_PROCEDURES: [Procedure; 4] = [
    (
        "upload_mission",
        Route::Command(|c| c.request().map(Request::UploadMission)),
    ),
    (
        "download_mission",
        Route::Command(|_| Ok(Request::DownloadMission)),
    ),
    (
        "clear_mission",
        Route::Command(|_| Ok(Request::ClearMission)),
    ),
    (
        "set_current_waypoint",
        Route::Command(|c| {
            c.request()
                .map(|r: SetCurrentWaypointRequest| Request::SetCurrentWaypoint(r.seq))
        }),
    ),
];

fn own<M: Message + Default>(call: &Call, wrap: fn(M) -> Ownership) -> Result<Request, Error> {
    Ok(Request::Ownership(wrap(call.request()?)))
}

/// Serves the interfaces, sending each well-formed call to `events`.
pub(crate) fn serve(
    session: &zenoh::Session,
    base_path: &str,
    entity_id: &str,
    events: &Sender<Event>,
) -> Result<Vec<rpc::Interface>, Error> {
    let interfaces: [(&str, &[Procedure]); 5] = [
        (CONTROL_OWNERSHIP, &OWNERSHIP_PROCEDURES),
        (VEHICLE_CONTROL, &CONTROL_PROCEDURES),
        (VEHICLE_LIFECYCLE, &LIFECYCLE_PROCEDURES),
        (VEHICLE_MISSION, &MISSION_PROCEDURES),
        (VEHICLE_NAVIGATION, &NAVIGATION_PROCEDURES),
    ];
    interfaces
        .iter()
        .map(|(interface, procedures)| {
            let handlers = procedures.iter().map(|&(procedure, route)| {
                let events = events.clone();
                let handler = move |call: Call| {
                    let event = match route {
                        Route::EmergencyStop => Event::Emergency(EmergencyCall::legacy(call)),
                        Route::Command(decode) => match decode(&call) {
                            Ok(request) => Event::Command(Command {
                                procedure,
                                request,
                                call,
                            }),
                            Err(_) => {
                                call.refuse(Code::InvalidArgument, "malformed request");
                                return;
                            }
                        },
                    };
                    let _ = events.send(event);
                };
                (procedure, handler)
            });
            rpc::serve(session, base_path, entity_id, interface, handlers)
        })
        .collect()
}

/// The control axes a stream may be connected to.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ControlAxisName {
    Steering,
    Throttle,
}

impl ControlAxisName {
    pub const ALL: [Self; 2] = [Self::Steering, Self::Throttle];

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Steering => "steering",
            Self::Throttle => "throttle",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
struct MappedAxis {
    name: ControlAxisName,
    key: String,
    unipolar: bool,
    invert: bool,
}

/// A checked `ControlAxisMapping`: known axes, exact streams.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mapping {
    proto: ControlAxisMapping,
    axes: Vec<MappedAxis>,
}

impl Mapping {
    /// `Err` says what is wrong with it. An absent mapping is an empty one.
    pub fn parse(
        proto: Option<ControlAxisMapping>,
        base_path: &str,
        vessel_id: &str,
    ) -> Result<Self, String> {
        let proto = proto.unwrap_or_default();
        let mut axes = Vec::new();
        for (name, axis) in &proto.axes {
            let Some(name) = ControlAxisName::ALL
                .into_iter()
                .find(|n| n.as_str() == name.as_str())
            else {
                return Err(format!("unknown axis {name:?}: steering and throttle only"));
            };
            let entity = if axis.entity_id.is_empty() {
                vessel_id
            } else {
                &axis.entity_id
            };
            if !exact(entity) || !exact(&axis.source_id) || !exact(&axis.subject) {
                return Err(format!(
                    "axis {}: name one exact stream, without wildcards",
                    name.as_str()
                ));
            }
            // Never silent, so an owner steering by it would never be lost.
            if entity == vessel_id && axis.source_id.split('/').next() == Some(COXSWAIN) {
                return Err(format!(
                    "axis {}: the vessel does not steer by its own telemetry",
                    name.as_str()
                ));
            }
            if axis.subject.contains('/') {
                return Err(format!("axis {}: subject is one chunk", name.as_str()));
            }
            axes.push(MappedAxis {
                name,
                key: keys::pubsub_key(base_path, entity, &axis.subject, &axis.source_id),
                unipolar: axis.unipolar,
                invert: axis.invert,
            });
        }
        Ok(Self { proto, axes })
    }

    pub fn proto(&self) -> &ControlAxisMapping {
        &self.proto
    }

    pub fn is_empty(&self) -> bool {
        self.axes.is_empty()
    }

    /// The key of the stream mapped to `axis`.
    pub fn source_key(&self, axis: ControlAxisName) -> Option<&str> {
        self.axes
            .iter()
            .find(|a| a.name == axis)
            .map(|a| a.key.as_str())
    }
}

/// Key chunks naming one thing: no wildcard, verbatim chunk or separator
/// zenoh reserves.
fn exact(text: &str) -> bool {
    text.split('/').all(|chunk| {
        !chunk.is_empty() && !chunk.starts_with('@') && !chunk.contains(['*', '$', '?', '#'])
    })
}

/// A full deflection is 100 either way, whatever the publisher sends.
fn deflection(axis: &MappedAxis, percent: f32) -> f64 {
    let low = if axis.unipolar { 0.0 } else { -100.0 };
    let value = f64::from(percent).clamp(low, 100.0) / 100.0;
    if axis.invert { -value } else { value }
}

/// One sample of a connected stream.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AxisSample {
    connection: u64,
    pub axis: ControlAxisName,
    /// -1 to 1. Never NaN.
    pub value: f64,
}

/// The streams connected now.
pub struct Streams {
    session: zenoh::Session,
    events: Sender<Event>,
    /// Which connection a queued sample came over.
    connection: u64,
    subscribers: Vec<Subscriber<()>>,
}

impl Streams {
    pub(crate) fn new(session: &zenoh::Session, events: Sender<Event>) -> Self {
        Self {
            session: session.clone(),
            events,
            connection: 0,
            subscribers: Vec::new(),
        }
    }

    pub fn disconnect(&mut self) {
        self.subscribers.clear();
        self.connection += 1;
    }

    /// Connects `mapping` in place of what was connected. On failure nothing
    /// is.
    pub fn connect(&mut self, mapping: &Mapping) -> Result<(), Error> {
        self.disconnect();
        let mut subscribers = Vec::new();
        for axis in &mapping.axes {
            let events = self.events.clone();
            let connection = self.connection;
            let mapped = axis.clone();
            let subscriber = self
                .session
                .declare_subscriber(&axis.key)
                .callback(or_abort(move |sample: zenoh::sample::Sample| {
                    let Ok((_, payload)) = open(&sample.payload().to_bytes()) else {
                        return;
                    };
                    let Ok(float) = TimestampedFloat::decode(payload.as_slice()) else {
                        return;
                    };
                    if float.value.is_finite() {
                        let _ = events.send(Event::Sample(AxisSample {
                            connection,
                            axis: mapped.name,
                            value: deflection(&mapped, float.value),
                        }));
                    }
                }))
                .wait()?;
            subscribers.push(subscriber);
        }
        self.subscribers = subscribers;
        Ok(())
    }

    /// Whether a sample came over the streams connected now, rather than ones
    /// since disconnected.
    pub fn is_current(&self, sample: &AxisSample) -> bool {
        sample.connection == self.connection
    }
}

/// Which stations have a source-level liveliness token (Keelson §5.1).
pub struct Presence {
    stations: Vec<(Caller, Arc<Mutex<HashSet<String>>>)>,
    _subscribers: Vec<Subscriber<()>>,
}

impl Presence {
    /// A token names its producer, which may be shorter than the caller's
    /// `source_id`: any prefix of it counts.
    pub fn watch(
        session: &zenoh::Session,
        base_path: &str,
        callers: &[Caller],
    ) -> Result<Self, Error> {
        let mut stations = Vec::new();
        let mut subscribers = Vec::new();
        for caller in callers {
            let live = Arc::new(Mutex::new(HashSet::new()));
            for token in token_keys(base_path, caller) {
                let live = live.clone();
                let subscriber = session
                    .liveliness()
                    .declare_subscriber(&token)
                    .history(true)
                    .callback(or_abort({
                        let token = token.clone();
                        move |sample: zenoh::sample::Sample| {
                            // The token's `*` also matches as a wildcard here.
                            if sample.key_expr().as_str() != token {
                                return;
                            }
                            let mut live = live.lock().expect("no panic under this lock");
                            match sample.kind() {
                                SampleKind::Put => live.insert(token.clone()),
                                SampleKind::Delete => live.remove(&token),
                            };
                        }
                    }))
                    .wait()?;
                subscribers.push(subscriber);
            }
            stations.push((caller.clone(), live));
        }
        Ok(Self {
            stations,
            _subscribers: subscribers,
        })
    }

    pub fn is_live(&self, caller: &Caller) -> bool {
        self.stations
            .iter()
            .any(|(c, live)| c == caller && !live.lock().expect("no panic").is_empty())
    }
}

fn token_keys(base_path: &str, caller: &Caller) -> Vec<String> {
    let (entity, source) = caller.entity_and_source();
    let chunks: Vec<&str> = source.split('/').collect();
    (1..=chunks.len())
        .map(|n| keys::source_token_key(base_path, entity, &chunks[..n].join("/")))
        .collect()
}

/// The mapping of `axes` to percent streams, as a station writes it.
pub fn mapping(
    axes: impl IntoIterator<Item = (ControlAxisName, ControlAxis)>,
) -> ControlAxisMapping {
    ControlAxisMapping {
        axes: axes
            .into_iter()
            .map(|(name, axis)| (name.as_str().to_string(), axis))
            .collect(),
        ..ControlAxisMapping::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whole_interfaces_are_served() {
        let names = |p: &[Procedure]| p.iter().map(|(name, _)| *name).collect::<Vec<_>>();
        for (interface, proto, served) in [
            (
                CONTROL_OWNERSHIP,
                include_str!("../protos/interfaces/ControlOwnership.proto"),
                names(&OWNERSHIP_PROCEDURES),
            ),
            (
                VEHICLE_CONTROL,
                include_str!("../protos/interfaces/VehicleControl.proto"),
                names(&CONTROL_PROCEDURES),
            ),
            (
                VEHICLE_LIFECYCLE,
                include_str!("../protos/interfaces/VehicleLifecycle.proto"),
                names(&LIFECYCLE_PROCEDURES),
            ),
            (
                VEHICLE_MISSION,
                include_str!("../protos/interfaces/VehicleMission.proto"),
                names(&MISSION_PROCEDURES),
            ),
            (
                VEHICLE_NAVIGATION,
                include_str!("../protos/interfaces/VehicleNavigation.proto"),
                names(&NAVIGATION_PROCEDURES),
            ),
        ] {
            rpc::assert_whole_interface(interface, proto, &served);
        }
    }

    fn axis(entity: &str, subject: &str, source: &str) -> ControlAxis {
        ControlAxis {
            entity_id: entity.into(),
            subject: subject.into(),
            source_id: source.into(),
            ..ControlAxis::default()
        }
    }

    #[test]
    fn mapping_names_exact_streams() {
        let parse = |name: &str, a: ControlAxis| {
            Mapping::parse(
                Some(ControlAxisMapping {
                    axes: [(name.to_string(), a)].into(),
                    ..Default::default()
                }),
                "base",
                "vessel",
            )
        };
        let ok = parse("throttle", axis("", "joystick_y_pct", "pad/0")).unwrap();
        assert_eq!(
            ok.source_key(ControlAxisName::Throttle),
            Some("base/@v0/vessel/pubsub/joystick_y_pct/pad/0")
        );
        assert_eq!(ok.source_key(ControlAxisName::Steering), None);
        let ok = parse("steering", axis("roc", "joystick_x_pct", "pad")).unwrap();
        assert_eq!(
            ok.source_key(ControlAxisName::Steering),
            Some("base/@v0/roc/pubsub/joystick_x_pct/pad")
        );
        for (name, bad) in [
            ("thruster/bow", axis("", "s", "p")),
            ("steering", axis("", "s", "")),
            ("steering", axis("", "", "p")),
            ("steering", axis("*", "s", "p")),
            ("steering", axis("", "*", "p")),
            ("steering", axis("", "s", "p/**")),
            ("steering", axis("", "s", "p/")),
            ("steering", axis("", "s", "p/@target/x")),
            ("steering", axis("", "s/t", "p")),
            ("steering", axis("", "s", "coxswain")),
            ("steering", axis("vessel", "s", "coxswain/gnss")),
        ] {
            assert!(parse(name, bad.clone()).is_err(), "{name} {bad:?}");
        }
        assert!(Mapping::parse(None, "base", "vessel").unwrap().is_empty());
    }

    #[test]
    fn deflections() {
        let axis = |unipolar, invert| MappedAxis {
            name: ControlAxisName::Throttle,
            key: String::new(),
            unipolar,
            invert,
        };
        assert_eq!(deflection(&axis(false, false), 50.0), 0.5);
        assert_eq!(deflection(&axis(false, true), 50.0), -0.5);
        assert_eq!(deflection(&axis(false, false), -900.0), -1.0);
        assert_eq!(deflection(&axis(true, false), -10.0), 0.0);
        assert_eq!(deflection(&axis(true, false), 100.0), 1.0);
    }

    #[test]
    fn a_token_may_be_shorter_than_the_caller() {
        let caller = Caller::parse("roc/console/2").unwrap();
        assert_eq!(
            token_keys("base", &caller),
            ["base/@v0/roc/*/console", "base/@v0/roc/*/console/2"]
        );
    }
}
