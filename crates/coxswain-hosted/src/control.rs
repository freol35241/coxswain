//! Keelson's control ownership and what its owner may do, on the supervisor
//! (D-041). The supervisor decides who holds the conn. This keeps what
//! Keelson needs beside that: which caller is which claimant, the request
//! waiting for consent, the streams connected, and what to publish.

use core::time::Duration;
use std::collections::VecDeque;
use std::time::SystemTime;

use coxswain_contract::{
    AUTONOMY, ArmingState, BoundedList, ClaimantId, ConnState, GeoPoint, Setpoint, Timestamp,
};
use coxswain_keelson::proto::keelson::control_ownership_event::Kind;
use coxswain_keelson::proto::keelson::control_ownership_state::{self, Axis as AxisState};
use coxswain_keelson::proto::keelson::interfaces::common::CommandResult;
use coxswain_keelson::proto::keelson::interfaces::control_ownership::{
    ReleaseControl, RequestControl, TakeControl,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_control::{
    ControlAxisMapping, ControlAxisMappingAck,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_lifecycle::{
    ArmResponse, SetModeResponse,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_mission::{
    ClearMissionResponse, MissionUploadResponse, SetCurrentWaypointResponse,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_navigation::{
    NavigationTarget, NavigationTargetResponse, SetCruiseSpeedRequest, SetCruiseSpeedResponse,
    SetSteeringOrderRequest, SetSteeringOrderResponse, SpeedFrame, TurnDirection, steering_order,
};
use coxswain_keelson::proto::keelson::{
    ControlOwnershipEvent, ControlOwnershipState, CurrentMissionItem, Holder, Mission,
};
use coxswain_keelson::rpc::{Call, Caller, Code};
use coxswain_keelson::{
    AxisSample, Command, ControlAxisName, GROUP, Mapping, Ownership, Presence, Request, Streams,
    wall_to_proto,
};

use crate::mission::{MAX_WAYPOINTS, MIN_PATH_SPEED_MPS, MissionError, Route, Run};
use crate::{
    ArmError, Axes, Axis, ClaimError, ConnCause, ConnChange, ConnWatch, Core, FailsafeCause,
    HelmError, Input, TickOutput, Trigger,
};

/// How long a request may wait for the owner's consent.
const REQUEST_TIMEOUT: Duration = Duration::from_secs(30);

/// Calls remembered, so that a repeated call changes nothing.
const REPLAYS_KEPT: usize = 64;

/// A claimant that commands over Keelson.
#[derive(Clone, Debug)]
pub struct Station {
    pub id: ClaimantId,
    pub caller: Caller,
    pub may_reset: bool,
}

/// What a full deflection of a stream demands.
#[derive(Copy, Clone, Debug)]
pub struct FullHelm {
    pub surge_n: f64,
    pub yaw_nm: f64,
}

pub struct Setup {
    pub base_path: String,
    pub vessel_id: String,
    pub stations: Vec<Station>,
    /// The RC claimant, if the manifest has one.
    pub rc: Option<ClaimantId>,
    /// `None`: no streams from the bus.
    pub full_helm: Option<FullHelm>,
    /// When a silent owner is lost, for the record.
    pub claimant_heartbeat: Duration,
}

struct Refusal(Code, String);

fn refuse<T>(code: Code, why: impl Into<String>) -> Result<T, Refusal> {
    Err(Refusal(code, why.into()))
}

struct Pending {
    id: ClaimantId,
    requester: Holder,
    request_id: String,
    expires_at: SystemTime,
    deadline: Timestamp,
    mapping: Mapping,
}

/// What a change of owner is recorded with, beyond what the supervisor knows.
#[derive(Default)]
struct Cause {
    by: Option<Holder>,
    to: Option<Holder>,
    request_id: String,
    reason: String,
}

pub struct Control {
    setup: Setup,
    streams: Streams,
    presence: Presence,
    watch: ConnWatch,
    owner: Option<Holder>,
    since: SystemTime,
    pending: Option<Pending>,
    /// The streams the owner asked for. What is in force is the core's to
    /// say: a stop ends the connection, not the stream.
    mapping: Mapping,
    inputs: [(Input, SystemTime); 2],
    /// A cruise speed, and the core's count of ended orders when it was set.
    /// It is part of an order and ends with one.
    cruise: Option<(f64, u32)>,
    /// The route uploaded last.
    route: Option<Route>,
    /// The route started last. Being followed only while its path is the order
    /// in force.
    run: Option<Run>,
    current_item: Option<CurrentMissionItem>,
    /// Where the vessel is.
    here: Option<GeoPoint>,
    /// The failsafe in force at the last tick, which overrides any order.
    failsafe: Option<FailsafeCause>,
    /// Calls that had their effect. One that was refused had none, and is
    /// judged again when repeated: its token may have arrived since.
    granted: VecDeque<(&'static str, String, ClaimantId)>,
    changes: Vec<ConnChange>,
    events: Vec<ControlOwnershipEvent>,
}

impl Control {
    /// Registers every station with the core. One that holds the conn at
    /// boot has to prove itself alive from now.
    pub fn new(
        setup: Setup,
        streams: Streams,
        presence: Presence,
        core: &mut Core,
        now: Timestamp,
        wall: SystemTime,
    ) -> Result<Self, ClaimError> {
        for station in &setup.stations {
            if station.id == AUTONOMY {
                core.heartbeat(station.id, now)?;
            } else {
                core.register(station.id, now)?;
            }
        }
        let mut control = Self {
            setup,
            streams,
            presence,
            watch: ConnWatch::new(core.conn(), core.arming()),
            owner: None,
            since: wall,
            pending: None,
            mapping: Mapping::default(),
            inputs: [(Input::None, wall); 2],
            cruise: None,
            route: None,
            run: None,
            current_item: None,
            here: None,
            failsafe: None,
            granted: VecDeque::new(),
            changes: Vec::new(),
            events: Vec::new(),
        };
        if let ConnState::Held(id) = core.conn() {
            control.owner = Some(control.holder(id));
        }
        Ok(control)
    }

    /// Whether `caller` may clear an emergency stop. Anyone may if the
    /// manifest names no callers, which is Keelson's rule.
    pub fn may_reset(&self, caller: Option<&Caller>) -> bool {
        self.setup.stations.is_empty() || self.station(caller).is_some_and(|s| s.may_reset)
    }

    /// Whether `caller`'s liveliness token is there.
    pub fn is_live(&self, caller: &Caller) -> bool {
        self.presence.is_live(caller)
    }

    /// Every loop pass: a station's token keeps its claimant alive, where its
    /// streams do not have to (D-041).
    pub fn keep_alive(&self, core: &mut Core, now: Timestamp) {
        for station in &self.setup.stations {
            if self.presence.is_live(&station.caller) {
                let _ = core.heartbeat(station.id, now);
            }
        }
    }

    /// One sample of the owner's streams.
    pub fn sample(&mut self, sample: &AxisSample, core: &mut Core, now: Timestamp) {
        let (ConnState::Held(id), Some(full)) = (core.conn(), self.setup.full_helm) else {
            return;
        };
        if !self.streams.is_current(sample) {
            return;
        }
        let (axis, full) = match sample.axis {
            ControlAxisName::Throttle => (Axis::Surge, full.surge_n),
            ControlAxisName::Steering => (Axis::Yaw, full.yaw_nm),
        };
        core.sample(id, axis, sample.value * full, now);
    }

    /// Acts on one call and answers it. `latched`: the emergency stop is.
    pub fn handle(
        &mut self,
        command: Command,
        core: &mut Core,
        latched: bool,
        now: Timestamp,
        wall: SystemTime,
    ) {
        let Command {
            procedure,
            request,
            call,
        } = command;
        match request {
            Request::GetMapping => call.reply(&self.mapping_in_force(core)),
            Request::DownloadMission => {
                let route = self.route.as_ref();
                call.reply(&route.map(|r| r.mission().clone()).unwrap_or_default());
            }
            Request::SetMode => call.reply(&SetModeResponse {
                result: CommandResult::Unsupported as i32,
                detail: "no modes".into(),
                ..Default::default()
            }),
            Request::Ownership(request) => {
                self.ownership(procedure, request, call, core, latched, now, wall);
            }
            _ => match self.act(request, &call, core, latched, now, wall) {
                Ok(reply) => reply.send(call),
                Err(Refusal(code, why)) => {
                    let why = format!("{procedure}: {why}");
                    self.record_refusal(&call, "", &why);
                    call.refuse(code, &why);
                }
            },
        }
    }

    /// After something other than a call was applied to the core.
    pub fn after(&mut self, trigger: Trigger, core: &Core, wall: SystemTime) {
        self.after_caused(trigger, core, wall, Cause::default());
    }

    /// After a core tick.
    pub fn after_tick(&mut self, out: &TickOutput, core: &Core, now: Timestamp, wall: SystemTime) {
        if let Some(state) = &out.state {
            self.here = Some(state.pose.position);
        }
        self.failsafe = out.directive.failsafe;
        self.current_item = match (self.running(core), out.leg) {
            (Some(run), Some(leg)) => Some(run.item(leg)),
            _ => None,
        };
        if let Some(change) = self.watch.after_tick(&out.directive) {
            self.record(change, wall, Cause::default());
        }
        if self.pending.as_ref().is_some_and(|p| now >= p.deadline) {
            self.expire("timed out");
        }
        for (i, name) in ControlAxisName::ALL.into_iter().enumerate() {
            let input = self.input(core, name, now);
            let previous = self.inputs[i].0;
            if input == previous {
                continue;
            }
            self.inputs[i] = (input, wall);
            let kind = match (previous, input) {
                (_, Input::Stale) => Kind::Stale,
                (Input::Stale, Input::Live) => Kind::Live,
                _ => continue,
            };
            self.events.push(ControlOwnershipEvent {
                group: GROUP.into(),
                kind: kind as i32,
                reason: name.as_str().into(),
                ..Default::default()
            });
        }
    }

    /// Conn changes since the last call, for Coxswain's own `conn_event`.
    pub fn take_changes(&mut self) -> Vec<ConnChange> {
        std::mem::take(&mut self.changes)
    }

    /// The step of the route being followed.
    pub fn current_mission_item(&self) -> Option<&CurrentMissionItem> {
        self.current_item.as_ref()
    }

    pub fn take_events(&mut self) -> Vec<ControlOwnershipEvent> {
        std::mem::take(&mut self.events)
    }

    pub fn state(&self, core: &Core, now: Timestamp) -> ControlOwnershipState {
        use control_ownership_state::axis::{Input as WireInput, OnStale};
        let axes = ControlAxisName::ALL
            .into_iter()
            .enumerate()
            .map(|(i, name)| {
                let input = self.input(core, name, now);
                AxisState {
                    name: name.as_str().into(),
                    source_key: match input {
                        Input::None => String::new(),
                        _ => self.mapping.source_key(name).unwrap_or_default().into(),
                    },
                    input: match input {
                        Input::None => WireInput::None,
                        Input::Live => WireInput::Live,
                        Input::Stale => WireInput::Stale,
                    } as i32,
                    input_since: Some(wall_to_proto(self.inputs[i].1)),
                    on_stale: OnStale::Neutral as i32,
                }
            })
            .collect();
        ControlOwnershipState {
            group: GROUP.into(),
            owner: self.owner.clone(),
            since: Some(wall_to_proto(self.since)),
            takeover_allowed: false,
            pending: self
                .pending
                .as_ref()
                .map(|p| control_ownership_state::Pending {
                    requester: Some(p.requester.clone()),
                    request_id: p.request_id.clone(),
                    expires_at: Some(wall_to_proto(p.expires_at)),
                }),
            axes,
            fallback_owner: None,
            fallback_after_s: self.setup.claimant_heartbeat.as_secs_f32(),
        }
    }

    // ------------------------------------------------------------- who

    fn station(&self, caller: Option<&Caller>) -> Option<&Station> {
        let caller = caller?;
        self.setup.stations.iter().find(|s| s.caller == *caller)
    }

    /// A claimant as Keelson names it. RC and an autonomy without a caller
    /// are Coxswain's own.
    fn holder(&self, id: ClaimantId) -> Holder {
        let own = |source: &str| format!("{}/coxswain/{source}", self.setup.vessel_id);
        let caller = if let Some(s) = self.setup.stations.iter().find(|s| s.id == id) {
            s.caller.as_str().to_string()
        } else if self.setup.rc == Some(id) {
            own("rc")
        } else if id == AUTONOMY {
            own("autonomy")
        } else {
            own(&format!("claimant_{}", id.0))
        };
        Holder {
            caller,
            ..Default::default()
        }
    }

    fn caller_holder(&self, id: ClaimantId, call: &Call) -> Holder {
        Holder {
            operator: call.operator().unwrap_or_default().to_string(),
            ..self.holder(id)
        }
    }

    /// An owner that only gives orders needs its token; streams speak for
    /// themselves.
    fn check_alive(&self, id: ClaimantId, mapping: &Mapping) -> Result<(), Refusal> {
        let live = || {
            self.setup
                .stations
                .iter()
                .any(|s| s.id == id && self.presence.is_live(&s.caller))
        };
        if mapping.is_empty() && !live() {
            return refuse(
                Code::InvalidState,
                "no liveliness token for the caller and no streams: nothing would show it lost",
            );
        }
        Ok(())
    }

    // --------------------------------------------------------- ownership

    #[allow(clippy::too_many_arguments)]
    fn ownership(
        &mut self,
        procedure: &'static str,
        request: Ownership,
        call: Call,
        core: &mut Core,
        latched: bool,
        now: Timestamp,
        wall: SystemTime,
    ) {
        let request_id = request.request_id().to_string();
        // Not recorded or published: a stranger could flood either.
        if request_id.is_empty() {
            return call.refuse(Code::InvalidArgument, "request_id is required");
        }
        if request.group() != GROUP {
            return call.refuse(Code::InvalidArgument, "unknown group");
        }
        let Some(id) = self.station(call.caller()).map(|s| s.id) else {
            return call.refuse(Code::PermissionDenied, "caller is not declared");
        };
        let repeated = self
            .granted
            .iter()
            .any(|(p, r, who)| *p == procedure && *r == request_id && *who == id);
        if !repeated {
            let result = if latched {
                refuse(Code::InvalidState, "emergency stop latched")
            } else {
                self.transfer(request, id, &call, core, now, wall)
            };
            if let Err(Refusal(code, why)) = result {
                let why = format!("{procedure}: {why}");
                self.record_refusal(&call, &request_id, &why);
                return call.refuse(code, &why);
            }
            if self.granted.len() == REPLAYS_KEPT {
                self.granted.pop_front();
            }
            self.granted.push_back((procedure, request_id, id));
        }
        call.reply(&self.state(core, now));
    }

    fn transfer(
        &mut self,
        request: Ownership,
        id: ClaimantId,
        call: &Call,
        core: &mut Core,
        now: Timestamp,
        wall: SystemTime,
    ) -> Result<(), Refusal> {
        let by = self.caller_holder(id, call);
        let owner = match core.conn() {
            ConnState::Held(owner) => Some(owner),
            ConnState::Unheld => None,
        };
        let owner_only = || match owner {
            Some(owner) if owner == id => Ok(()),
            _ => refuse(Code::InvalidState, "caller is not the owner"),
        };
        match request {
            Ownership::Request(RequestControl {
                request_id,
                mapping,
                timeout_s,
                ..
            }) => {
                if owner == Some(id) {
                    return refuse(Code::InvalidState, "already the owner");
                }
                let mapping = self.parse(mapping)?;
                self.check_alive(id, &mapping)?;
                if owner.is_none() {
                    return self.grant(id, mapping, core, now, wall, by, request_id, String::new());
                }
                if self.pending.is_some() {
                    return refuse(Code::InvalidState, "another request is pending");
                }
                let timeout = Duration::try_from_secs_f32(timeout_s)
                    .ok()
                    .filter(|t| !t.is_zero() && *t <= REQUEST_TIMEOUT)
                    .unwrap_or(REQUEST_TIMEOUT);
                self.pending = Some(Pending {
                    id,
                    requester: by,
                    request_id,
                    expires_at: wall + timeout,
                    deadline: Timestamp::from_nanos(
                        now.as_nanos().saturating_add(timeout.as_nanos() as u64),
                    ),
                    mapping,
                });
                Ok(())
            }
            Ownership::Take(TakeControl {
                request_id,
                to,
                mapping,
                reason,
                ..
            }) => {
                if !to.is_empty() && to != by.caller {
                    return refuse(Code::Unsupported, "a caller takes control for itself only");
                }
                if owner == Some(id) {
                    return refuse(Code::InvalidState, "already the owner");
                }
                let mapping = self.parse(mapping)?;
                self.check_alive(id, &mapping)?;
                self.grant(id, mapping, core, now, wall, by, request_id, reason)
            }
            Ownership::Release(ReleaseControl { request_id, to, .. }) => {
                owner_only()?;
                if to.is_empty() {
                    let _ = core.release_conn(id);
                    let cause = Cause {
                        by: Some(by),
                        request_id,
                        ..Default::default()
                    };
                    self.after_caused(Trigger::Release, core, wall, cause);
                    return Ok(());
                }
                let Some(pending) = self.pending.take_if(|p| p.requester.caller == to) else {
                    return refuse(Code::InvalidState, format!("{to} has no pending request"));
                };
                if let Err(refusal) = self.check_alive(pending.id, &pending.mapping) {
                    self.pending = Some(pending);
                    return Err(refusal);
                }
                let axes = axes_of(&pending.mapping);
                if let Err(e) = core.hand_over(id, pending.id, axes, now) {
                    self.pending = Some(pending);
                    return Err(claim_refusal(e));
                }
                let cause = Cause {
                    by: Some(by),
                    to: Some(pending.requester),
                    request_id: pending.request_id,
                    ..Default::default()
                };
                self.after_caused(Trigger::HandOver, core, wall, cause);
                self.install(pending.mapping);
                Ok(())
            }
            Ownership::Decline(r) => {
                owner_only()?;
                let Some(pending) = self
                    .pending
                    .take_if(|p| p.request_id == r.pending_request_id)
                else {
                    return refuse(Code::InvalidState, "no such pending request");
                };
                self.events.push(ControlOwnershipEvent {
                    group: GROUP.into(),
                    kind: Kind::Declined as i32,
                    by: Some(by),
                    request_id: pending.request_id,
                    reason: r.reason,
                    ..Default::default()
                });
                Ok(())
            }
            Ownership::Cancel(r) => {
                let Some(pending) = self
                    .pending
                    .take_if(|p| p.request_id == r.pending_request_id && p.id == id)
                else {
                    return refuse(Code::InvalidState, "no such pending request");
                };
                self.events.push(ControlOwnershipEvent {
                    group: GROUP.into(),
                    kind: Kind::Cancelled as i32,
                    by: Some(by),
                    request_id: pending.request_id,
                    ..Default::default()
                });
                Ok(())
            }
            Ownership::AllowTakeover(_) => {
                owner_only()?;
                refuse(Code::Unsupported, "takeover is always by rank or consent")
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn grant(
        &mut self,
        id: ClaimantId,
        mapping: Mapping,
        core: &mut Core,
        now: Timestamp,
        wall: SystemTime,
        by: Holder,
        request_id: String,
        reason: String,
    ) -> Result<(), Refusal> {
        core.request_conn(id, axes_of(&mapping), now)
            .map_err(claim_refusal)?;
        let cause = Cause {
            to: Some(by.clone()),
            by: Some(by),
            request_id,
            reason,
        };
        self.after_caused(Trigger::Request, core, wall, cause);
        self.install(mapping);
        Ok(())
    }

    // -------------------------------------------------------------- acts

    fn act(
        &mut self,
        request: Request,
        call: &Call,
        core: &mut Core,
        latched: bool,
        now: Timestamp,
        wall: SystemTime,
    ) -> Result<Reply, Refusal> {
        let id = match self.station(call.caller()) {
            Some(s) if core.conn() == ConnState::Held(s.id) => s.id,
            _ => return refuse(Code::PermissionDenied, "caller is not the owner"),
        };
        if latched {
            return refuse(Code::InvalidState, "emergency stop latched");
        }
        match request {
            Request::Arm(arm) => {
                let (result, trigger) = if arm {
                    (core.arm(id), Trigger::Arm)
                } else {
                    (core.disarm(id), Trigger::Disarm)
                };
                self.after(trigger, core, wall);
                let (result, detail) = arm_result(result);
                Ok(Reply::Arm(ArmResponse {
                    result: result as i32,
                    detail: detail.into(),
                    ..Default::default()
                }))
            }
            Request::SetMapping(proto) => {
                let mapping = self.parse(Some(proto))?;
                core.connect(id, axes_of(&mapping), now)
                    .map_err(helm_refusal)?;
                self.install(mapping);
                Ok(Reply::Mapping)
            }
            Request::Target(target) => {
                let (result, detail) = self.target(id, &target, core)?;
                Ok(Reply::Target(NavigationTargetResponse {
                    result: result as i32,
                    detail: detail.into(),
                    ..Default::default()
                }))
            }
            Request::CruiseSpeed(speed) => {
                let (result, detail) = self.cruise_speed(id, &speed, core)?;
                Ok(Reply::CruiseSpeed(SetCruiseSpeedResponse {
                    result: result as i32,
                    detail: detail.into(),
                    ..Default::default()
                }))
            }
            Request::Steering(order) => {
                let (result, detail) = self.steering(id, &order, core)?;
                Ok(Reply::Steering(SetSteeringOrderResponse {
                    result: result as i32,
                    detail: detail.into(),
                    ..Default::default()
                }))
            }
            Request::UploadMission(mission) => {
                let (result, detail) = self.upload(mission)?;
                Ok(Reply::Upload(MissionUploadResponse {
                    result: result as i32,
                    detail,
                    ..Default::default()
                }))
            }
            Request::ClearMission => {
                if self.running(core).is_some() {
                    core.order(id, Setpoint::Idle).map_err(helm_refusal)?;
                }
                self.route = None;
                self.run = None;
                Ok(Reply::ClearMission(ClearMissionResponse {
                    result: CommandResult::Accepted as i32,
                    ..Default::default()
                }))
            }
            Request::SetCurrentWaypoint(seq) => {
                let seq_actual = self.start_route(id, seq, core)?;
                Ok(Reply::Waypoint(SetCurrentWaypointResponse {
                    result: CommandResult::Accepted as i32,
                    seq_actual,
                    ..Default::default()
                }))
            }
            Request::GetMapping
            | Request::SetMode
            | Request::DownloadMission
            | Request::Ownership(_) => {
                unreachable!("answered in handle")
            }
        }
    }

    fn target(&self, id: ClaimantId, t: &NavigationTarget, core: &mut Core) -> OrderResult {
        if !(t.latitude.abs() <= 90.0 && t.longitude.abs() <= 180.0) {
            return refuse(Code::InvalidArgument, "no such position");
        }
        if t.yaw_deg.is_some() {
            return Ok(unsupported("no heading on arrival"));
        }
        let speed = match t.ground_speed_mps {
            Some(v) => Some(speed(v)?),
            None => self.cruise(core),
        };
        let position = GeoPoint {
            lat_rad: t.latitude.to_radians(),
            lon_rad: t.longitude.to_radians(),
        };
        order(core, id, self.to_target(position, speed)?)
    }

    fn cruise_speed(
        &mut self,
        id: ClaimantId,
        r: &SetCruiseSpeedRequest,
        core: &mut Core,
    ) -> OrderResult {
        let new = speed(r.speed_mps)?;
        if SpeedFrame::try_from(r.speed_frame) != Ok(SpeedFrame::OverGround) {
            return Ok(unsupported("speed over ground only"));
        }
        if core.stopped() {
            return Err(helm_refusal(HelmError::Stopped));
        }
        if core.connected(id) {
            return Err(helm_refusal(HelmError::Streaming));
        }
        let changed = match core.standing_order() {
            Some(Setpoint::HeadingSpeed { heading_rad, .. }) => Some(Setpoint::HeadingSpeed {
                heading_rad,
                speed_mps: new,
            }),
            Some(Setpoint::FollowPath { path, .. }) if new >= MIN_PATH_SPEED_MPS => {
                Some(Setpoint::FollowPath {
                    path,
                    speed_mps: new,
                })
            }
            // Slower, a route or a target sits near still while reported
            // under way. Turned into a hold at the target instead, zero would
            // send her there at guidance's own speed, faster than before.
            Some(Setpoint::FollowPath { .. }) => {
                return refuse(Code::InvalidArgument, "a path needs at least 0.1 m/s");
            }
            Some(Setpoint::StationKeep { position }) => Some(self.to_target(position, Some(new))?),
            _ => None,
        };
        if let Some(sp) = changed {
            core.order(id, sp).map_err(helm_refusal)?;
        }
        self.cruise = Some((new, core.orders_ended()));
        Ok(ACCEPTED)
    }

    fn steering(
        &self,
        id: ClaimantId,
        r: &SetSteeringOrderRequest,
        core: &mut Core,
    ) -> OrderResult {
        let Some(o) = &r.order else {
            return refuse(Code::InvalidArgument, "no order");
        };
        match o.turn {
            Some(
                steering_order::Turn::RateOfTurnDegps(v) | steering_order::Turn::TurnRadiusM(v),
            ) if !(v.is_finite() && v > 0.0) => {
                return refuse(Code::InvalidArgument, "a turn is greater than zero");
            }
            _ => {}
        }
        let heading_deg = match o.frame {
            None => return refuse(Code::InvalidArgument, "no heading or course"),
            Some(steering_order::Frame::CourseOverGroundDeg(deg)) => Err(deg),
            Some(steering_order::Frame::HeadingDeg(deg)) => Ok(deg),
        };
        let (Ok(deg) | Err(deg)) = heading_deg;
        if !(0.0..360.0).contains(&deg) {
            return refuse(Code::InvalidArgument, "degrees from 0 to below 360");
        }
        let Ok(deg) = heading_deg else {
            return Ok(unsupported("a heading, not a course over ground"));
        };
        if o.turn.is_some() {
            return Ok(unsupported("no rate or radius of turn"));
        }
        if TurnDirection::try_from(o.turn_direction) != Ok(TurnDirection::Shortest) {
            return Ok(unsupported("turns the shorter way only"));
        }
        let sp = Setpoint::HeadingSpeed {
            heading_rad: deg.to_radians(),
            // Steering only: without a speed she holds the heading at rest.
            speed_mps: self.speed_in_force(core).unwrap_or(0.0),
        };
        order(core, id, sp)
    }

    /// To a position and hold there: at `speed`, or at guidance's own when
    /// there is none or it is zero.
    fn to_target(&self, position: GeoPoint, speed: Option<f64>) -> Result<Setpoint, Refusal> {
        let Some(speed_mps) = speed.filter(|s| *s > 0.0) else {
            return Ok(Setpoint::StationKeep { position });
        };
        if speed_mps < MIN_PATH_SPEED_MPS {
            return refuse(Code::InvalidArgument, "a path needs at least 0.1 m/s");
        }
        // A path of one point is a station-keep: its speed would be ignored.
        Ok(Setpoint::FollowPath {
            path: BoundedList::from_slice(&[self.here()?, position]).expect("two points fit"),
            speed_mps,
        })
    }

    fn here(&self) -> Result<GeoPoint, Refusal> {
        self.here
            .ok_or_else(|| Refusal(Code::InvalidState, "no position yet".into()))
    }

    // ------------------------------------------------------------ routes

    /// The route being followed, if one is.
    fn running(&self, core: &Core) -> Option<&Run> {
        let run = self.run.as_ref()?;
        match core.standing_order() {
            Some(Setpoint::FollowPath { path, .. }) if path == run.path => Some(run),
            _ => None,
        }
    }

    fn upload(&mut self, mission: Mission) -> Result<(CommandResult, String), Refusal> {
        match Route::parse(mission) {
            Ok(route) => {
                self.route = Some(route);
                Ok((CommandResult::Accepted, String::new()))
            }
            Err(MissionError::Invalid(why)) => refuse(Code::InvalidArgument, why),
            Err(MissionError::Unsupported(what)) => Ok((CommandResult::Unsupported, what)),
            Err(MissionError::TooLong) => Ok((
                CommandResult::Failed,
                format!("at most {MAX_WAYPOINTS} waypoints"),
            )),
        }
    }

    /// Follows the stored route from its item `seq`, from where the vessel is.
    fn start_route(&mut self, id: ClaimantId, seq: u32, core: &mut Core) -> Result<u32, Refusal> {
        let Some(route) = &self.route else {
            return refuse(Code::InvalidState, "no route");
        };
        if core.stopped() {
            return Err(helm_refusal(HelmError::Stopped));
        }
        // Started while it could not take effect, a route would set off later,
        // from wherever she was when it was started: on arming, or when a
        // failsafe clears.
        if core.arming() != ArmingState::Armed {
            return refuse(Code::InvalidState, "arm first");
        }
        if let Some(cause) = self.failsafe {
            return refuse(Code::InvalidState, format!("failsafe in force: {cause:?}"));
        }
        let Some(run) = route.start(seq, self.here()?) else {
            return refuse(Code::InvalidArgument, "no waypoint from there on");
        };
        let Some(speed_mps) = route
            .speed_mps()
            .or_else(|| self.speed_in_force(core))
            .filter(|s| *s >= MIN_PATH_SPEED_MPS)
        else {
            return refuse(
                Code::InvalidState,
                "no speed of 0.1 m/s or more: in the route or set_cruise_speed",
            );
        };
        let sp = Setpoint::FollowPath {
            path: run.path,
            speed_mps,
        };
        core.order(id, sp).map_err(helm_refusal)?;
        let seq = run.item(0).seq;
        self.run = Some(run);
        Ok(seq)
    }

    fn cruise(&self, core: &Core) -> Option<f64> {
        self.cruise
            .filter(|(_, ended)| *ended == core.orders_ended())
            .map(|(speed, _)| speed)
    }

    /// The speed a new heading or route keeps: the cruise speed, or that of
    /// the order in force. None at rest.
    fn speed_in_force(&self, core: &Core) -> Option<f64> {
        match core.standing_order() {
            Some(
                Setpoint::HeadingSpeed { speed_mps, .. } | Setpoint::FollowPath { speed_mps, .. },
            ) => Some(speed_mps),
            _ => self.cruise(core),
        }
        .filter(|s| *s > 0.0)
    }

    // ----------------------------------------------------------- streams

    fn parse(&self, proto: Option<ControlAxisMapping>) -> Result<Mapping, Refusal> {
        let mapping = Mapping::parse(proto, &self.setup.base_path, &self.setup.vessel_id)
            .map_err(|why| Refusal(Code::InvalidArgument, why))?;
        if !mapping.is_empty() && self.setup.full_helm.is_none() {
            return refuse(Code::Unsupported, "this vessel takes no streams");
        }
        Ok(mapping)
    }

    /// Subscribes to what the core has just connected. Failing that, the
    /// streams stay silent, go stale, and cost the owner the conn.
    fn install(&mut self, mapping: Mapping) {
        if let Err(e) = self.streams.connect(&mapping) {
            eprintln!("coxswain-hosted: connecting streams failed (continuing): {e}");
        }
        self.mapping = mapping;
    }

    fn input(&self, core: &Core, axis: ControlAxisName, now: Timestamp) -> Input {
        // RC's sticks are streams too, but not on the bus.
        if self.mapping.source_key(axis).is_none() {
            return Input::None;
        }
        let axis = match axis {
            ControlAxisName::Throttle => Axis::Surge,
            ControlAxisName::Steering => Axis::Yaw,
        };
        core.input(axis, now)
    }

    fn mapping_in_force(&self, core: &Core) -> ControlAxisMapping {
        match core.conn() {
            ConnState::Held(id) if core.connected(id) => self.mapping.proto().clone(),
            _ => ControlAxisMapping::default(),
        }
    }

    // ---------------------------------------------------------- recording

    fn after_caused(&mut self, trigger: Trigger, core: &Core, wall: SystemTime, cause: Cause) {
        if let Some(change) = self.watch.after(trigger, core.conn(), core.arming()) {
            self.record(change, wall, cause);
        }
    }

    fn record(&mut self, change: ConnChange, wall: SystemTime, cause: Cause) {
        self.changes.push(change);
        let after = match change.conn {
            ConnState::Held(id) => Some(id),
            ConnState::Unheld => None,
        };
        if after == change.previous_holder {
            return;
        }
        let kind = match change.cause {
            ConnCause::Granted | ConnCause::HandedOver => Kind::Handover,
            ConnCause::Preempted => Kind::Takeover,
            ConnCause::Released => Kind::Release,
            _ => Kind::Reflex,
        };
        let to = after.map(|id| cause.to.unwrap_or_else(|| self.holder(id)));
        let from = std::mem::replace(&mut self.owner, to.clone());
        self.since = wall;
        self.streams.disconnect();
        self.mapping = Mapping::default();
        self.events.push(ControlOwnershipEvent {
            group: GROUP.into(),
            kind: kind as i32,
            from,
            to,
            by: cause.by,
            request_id: cause.request_id,
            reason: cause.reason,
        });
        if let Some(pending) = &self.pending {
            if after == Some(pending.id) {
                self.pending = None;
            } else {
                self.expire("control moved");
            }
        }
    }

    fn expire(&mut self, reason: &str) {
        if let Some(pending) = self.pending.take() {
            self.events.push(ControlOwnershipEvent {
                group: GROUP.into(),
                kind: Kind::Expired as i32,
                request_id: pending.request_id,
                reason: reason.into(),
                ..Default::default()
            });
        }
    }

    /// Strangers are not recorded: they could flood the history.
    fn record_refusal(&mut self, call: &Call, request_id: &str, why: &str) {
        let Some(id) = self.station(call.caller()).map(|s| s.id) else {
            return;
        };
        let by = self.caller_holder(id, call);
        self.events.push(ControlOwnershipEvent {
            group: GROUP.into(),
            kind: Kind::Refused as i32,
            by: Some(by),
            request_id: request_id.into(),
            reason: why.into(),
            ..Default::default()
        });
    }
}

enum Reply {
    Arm(ArmResponse),
    Mapping,
    Target(NavigationTargetResponse),
    CruiseSpeed(SetCruiseSpeedResponse),
    Steering(SetSteeringOrderResponse),
    Upload(MissionUploadResponse),
    ClearMission(ClearMissionResponse),
    Waypoint(SetCurrentWaypointResponse),
}

impl Reply {
    fn send(self, call: Call) {
        match self {
            Self::Arm(r) => call.reply(&r),
            Self::Mapping => call.reply(&ControlAxisMappingAck {}),
            Self::Target(r) => call.reply(&r),
            Self::CruiseSpeed(r) => call.reply(&r),
            Self::Steering(r) => call.reply(&r),
            Self::Upload(r) => call.reply(&r),
            Self::ClearMission(r) => call.reply(&r),
            Self::Waypoint(r) => call.reply(&r),
        }
    }
}

type OrderResult = Result<(CommandResult, &'static str), Refusal>;

const ACCEPTED: (CommandResult, &str) = (CommandResult::Accepted, "");

fn unsupported(why: &'static str) -> (CommandResult, &'static str) {
    (CommandResult::Unsupported, why)
}

fn order(core: &mut Core, id: ClaimantId, sp: Setpoint) -> OrderResult {
    core.order(id, sp).map_err(helm_refusal)?;
    Ok(ACCEPTED)
}

fn speed(mps: f32) -> Result<f64, Refusal> {
    if mps.is_finite() && mps >= 0.0 {
        Ok(f64::from(mps))
    } else {
        refuse(Code::InvalidArgument, "a speed is at least zero")
    }
}

fn axes_of(mapping: &Mapping) -> Axes {
    Axes {
        surge: mapping.source_key(ControlAxisName::Throttle).is_some(),
        yaw: mapping.source_key(ControlAxisName::Steering).is_some(),
    }
}

fn claim_refusal(e: ClaimError) -> Refusal {
    match e {
        ClaimError::ConnHeld => Refusal(
            Code::PermissionDenied,
            "caller does not rank above the owner".into(),
        ),
        ClaimError::Stopped => Refusal(Code::InvalidState, "stopped".into()),
        ClaimError::NotHolder => Refusal(Code::InvalidState, "caller is not the owner".into()),
        ClaimError::AlreadyRegistered
        | ClaimError::RegistryFull
        | ClaimError::Unregistered
        | ClaimError::Permanent => Refusal(Code::Internal, format!("{e:?}")),
    }
}

fn helm_refusal(e: HelmError) -> Refusal {
    let why = match e {
        HelmError::NotHolder => "caller is not the owner",
        HelmError::Stopped => "stopped",
        HelmError::Streaming => "streams are connected; disconnect them first",
    };
    Refusal(Code::InvalidState, why.into())
}

/// `DENIED` is for what waiting will not fix.
fn arm_result(result: Result<(), ArmError>) -> (CommandResult, &'static str) {
    match result {
        Ok(()) => ACCEPTED,
        Err(ArmError::EstimatorNotReady) => {
            (CommandResult::TemporarilyRejected, "estimator not ready")
        }
        Err(ArmError::PositionDegraded) => {
            (CommandResult::TemporarilyRejected, "position degraded")
        }
        Err(ArmError::PowerStale) => (CommandResult::TemporarilyRejected, "power report stale"),
        Err(ArmError::VoltageLow) => (CommandResult::Denied, "voltage low"),
        Err(ArmError::Stopped) => (CommandResult::Denied, "stopped"),
        Err(ArmError::NotHolder) => (CommandResult::Denied, "caller is not the owner"),
    }
}
