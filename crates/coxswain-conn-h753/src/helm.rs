//! Commands from the bus (D-041): a declared station takes the conn, arms,
//! and steers by its streams, over the same Keelson interfaces hosted
//! serves, judged by the same rules (coxswain-core's `command`).
//!
//! Two halves, one per executor. The uplink decodes each call into an owned
//! [`Call`] and the stream samples into [`Sample`]s; the control loop owns
//! the core, so [`Helm`] applies them there, between ticks, and hands back
//! an [`Answer`] for the uplink to encode.
//!
//! What this node does not do yet, and refuses rather than pretends:
//! - **No liveliness.** zenoh-nostd cannot watch tokens, so an owner must
//!   connect streams: their silence is what shows it lost (D-041's stream
//!   rule; `check_alive` with no token). Orders-only owners are refused.
//! - **No consent.** A request while another station holds the conn would
//!   wait for its consent on hosted; here it is refused, and the conn moves
//!   by rank (`take`) or by release only.
//! - **No orders or missions**: the navigation and mission interfaces are
//!   refused as unsupported, as is `set_mode`.
//! - **No operator**: the attachment's `operator` is not kept.

// No heap to box into: a call, its answer and its refusal are moved once
// each, so their size costs a copy, not a lint's worth of concern.
#![allow(clippy::result_large_err, clippy::large_enum_variant)]

use core::fmt::Write;

use coxswain_contract::{AUTONOMY, ClaimantId, ConnState, Timestamp};
use coxswain_core::command::{self, Code, ControlAxisName, FullHelm, Refusal, Why, check_axis};
use coxswain_core::{ClaimError, Core, Input};
use coxswain_keelson_wire::command::{
    self as wire, AxisInput, AxisWire, MappingWire, OwnershipProcedure,
};
use coxswain_keelson_wire::{Text, Trigger, WallTime, pubsub_key};
use coxswain_manifest::CompiledManifest;

/// The longest caller, request id and stream key this node keeps.
pub const CALLER_MAX: usize = 64;
pub const ID_MAX: usize = 64;
pub const KEY_MAX: usize = 160;
/// A refusal's text.
pub const WHY_MAX: usize = 160;

pub type Caller = Text<CALLER_MAX>;
pub type Reason = Text<WHY_MAX>;

/// A call refused: by a shared rule, or with a text of this node's own.
enum Denial {
    Rule(Refusal),
    Text(Code, Reason),
}

impl From<Refusal> for Denial {
    fn from(r: Refusal) -> Self {
        Self::Rule(r)
    }
}

/// Copies `s` if it fits.
fn text<const N: usize>(s: &str) -> Option<Text<N>> {
    let mut t = Text::new();
    t.write_str(s).ok()?;
    Some(t)
}

// ---------------------------------------------------------------- calls

/// One connected axis: the stream it reads and how.
#[derive(Clone)]
pub struct StreamAxis {
    pub name: ControlAxisName,
    pub key: Text<KEY_MAX>,
    pub unipolar: bool,
    pub invert: bool,
    entity_id: Text<CALLER_MAX>,
    subject: Text<CALLER_MAX>,
    source_id: Text<CALLER_MAX>,
}

/// A checked mapping, owned: at most one stream per axis.
#[derive(Clone, Default)]
pub struct Mapping {
    pub axes: [Option<StreamAxis>; 2],
    min_interval_s: f32,
    max_axis_age_s: f32,
}

impl Mapping {
    pub fn is_empty(&self) -> bool {
        self.axes.iter().all(Option::is_none)
    }

    pub fn axis(&self, name: ControlAxisName) -> Option<&StreamAxis> {
        self.axes.iter().flatten().find(|a| a.name == name)
    }

    fn connects(&self) -> coxswain_core::Axes {
        command::axes(
            self.axis(ControlAxisName::Throttle).is_some(),
            self.axis(ControlAxisName::Steering).is_some(),
        )
    }

    /// The mapping as a station wrote it, for `get_control_mapping`.
    pub fn encode(
        &self,
        w: &mut coxswain_keelson_wire::Writer<'_>,
    ) -> Result<(), coxswain_keelson_wire::Overflow> {
        let mut m = MappingWire::default();
        for a in self.axes.iter().flatten() {
            let _ = m.put(AxisWire {
                name: a.name.as_str(),
                entity_id: a.entity_id.as_str(),
                subject: a.subject.as_str(),
                source_id: a.source_id.as_str(),
                unipolar: a.unipolar,
                invert: a.invert,
            });
        }
        m.min_interval_s = self.min_interval_s;
        m.max_axis_age_s = self.max_axis_age_s;
        wire::control_axis_mapping(w, &m)
    }
}

/// Checks a decoded mapping as hosted does, and keeps it. The error is the
/// text hosted refuses it with.
pub fn mapping(m: &MappingWire<'_>, base_path: &str, vessel_id: &str) -> Result<Mapping, Reason> {
    let mut out = Mapping {
        min_interval_s: m.min_interval_s,
        max_axis_age_s: m.max_axis_age_s,
        ..Mapping::default()
    };
    for a in m.axes() {
        let entity = if a.entity_id.is_empty() {
            vessel_id
        } else {
            a.entity_id
        };
        let name = check_axis(a.name, entity, a.subject, a.source_id, vessel_id).map_err(|e| {
            let mut why = Reason::new();
            let _ = e.fmt_with(a.name, &mut why);
            why
        })?;
        let too_long = || {
            Text::truncated(format_args!(
                "axis {}: too long for this node",
                name.as_str()
            ))
        };
        let axis = StreamAxis {
            name,
            key: pubsub_key(base_path, entity, a.subject, a.source_id).map_err(|_| too_long())?,
            unipolar: a.unipolar,
            invert: a.invert,
            entity_id: text(a.entity_id).ok_or_else(too_long)?,
            subject: text(a.subject).ok_or_else(too_long)?,
            source_id: text(a.source_id).ok_or_else(too_long)?,
        };
        let slot = match name {
            ControlAxisName::Steering => 0,
            ControlAxisName::Throttle => 1,
        };
        out.axes[slot] = Some(axis);
    }
    Ok(out)
}

/// A call, decoded and owned, for the control loop.
pub enum Call {
    Ownership {
        procedure: OwnershipProcedure,
        caller: Option<Caller>,
        request_id: Text<ID_MAX>,
        motion: bool,
        to: Caller,
        mapping: Result<Mapping, Reason>,
    },
    Arm {
        caller: Option<Caller>,
        arm: bool,
    },
    SetMapping {
        caller: Option<Caller>,
        mapping: Result<Mapping, Reason>,
    },
    GetMapping,
}

impl Call {
    /// The procedure's name, as a refusal starts.
    pub fn procedure(&self) -> &'static str {
        match self {
            Self::Ownership { procedure, .. } => match procedure {
                OwnershipProcedure::Request => "request",
                OwnershipProcedure::Decline => "decline",
                OwnershipProcedure::Cancel => "cancel",
                OwnershipProcedure::Release => "release",
                OwnershipProcedure::AllowTakeover => "allow_takeover",
                OwnershipProcedure::Take => "take",
            },
            Self::Arm { .. } => "arm",
            Self::SetMapping { .. } => "set_control_mapping",
            Self::GetMapping => "get_control_mapping",
        }
    }
}

/// `ControlOwnershipState`, owned.
#[derive(Clone)]
pub struct State {
    pub owner: Option<Caller>,
    pub since: WallTime,
    pub axes: [(ControlAxisName, Text<KEY_MAX>, AxisInput, WallTime); 2],
    pub fallback_after_s: f32,
}

impl State {
    pub fn encode(
        &self,
        w: &mut coxswain_keelson_wire::Writer<'_>,
    ) -> Result<(), coxswain_keelson_wire::Overflow> {
        let axis = |i: usize| {
            let (name, key, input, since) = &self.axes[i];
            wire::AxisStateWire {
                name: name.as_str(),
                source_key: key.as_str(),
                input: *input,
                input_since: *since,
            }
        };
        wire::ownership_state(
            w,
            &wire::OwnershipStateWire {
                owner: self.owner.as_ref().map(|c| wire::HolderWire {
                    caller: c.as_str(),
                    operator: "",
                }),
                since: self.since,
                axes: [axis(0), axis(1)],
                fallback_after_s: self.fallback_after_s,
            },
        )
    }
}

/// What the uplink answers a call with.
pub enum Answer {
    State(State),
    Arm { result: i32, detail: &'static str },
    MappingAck,
    Mapping(Mapping),
    Refused { code: Code, why: Reason },
}

/// One stream sample, deflection already applied: -1 to 1.
#[derive(Copy, Clone, Debug)]
pub struct Sample {
    pub connection: u32,
    pub axis: ControlAxisName,
    pub value: f64,
}

// ----------------------------------------------------------------- helm

/// Calls the control loop has granted, so that a repeated one changes
/// nothing.
const REPLAYS_KEPT: usize = 16;

/// The command bookkeeping beside the core, on the control loop.
pub struct Helm {
    stations: &'static [coxswain_manifest::StationEntry],
    vessel_id: &'static str,
    rc: Option<ClaimantId>,
    full: Option<FullHelm>,
    fallback_after_s: f32,
    mapping: Mapping,
    /// Bumped on every change of streams: a sample from before is dropped.
    connection: u32,
    owner: Option<ClaimantId>,
    since: WallTime,
    inputs: [(Input, WallTime); 2],
    granted: [Option<(OwnershipProcedure, Text<ID_MAX>, ClaimantId)>; REPLAYS_KEPT],
    next_replay: usize,
}

impl Helm {
    /// Registers every station with the core, as hosted does. One that
    /// holds the conn at boot has to prove itself alive from now.
    pub fn new(
        manifest: &'static CompiledManifest,
        core: &mut Core,
        now: Timestamp,
        wall: WallTime,
    ) -> Result<Self, ClaimError> {
        for s in manifest.stations.as_slice() {
            let id = ClaimantId(s.id);
            if id == AUTONOMY {
                core.heartbeat(id, now)?;
            } else {
                core.register(id, now)?;
            }
        }
        let owner = match core.conn() {
            ConnState::Held(id) => Some(id),
            ConnState::Unheld => None,
        };
        Ok(Self {
            stations: manifest.stations.as_slice(),
            vessel_id: manifest.vessel_id.as_str(),
            rc: manifest
                .rc
                .and_then(|rc| rc.claimant)
                .map(|c| ClaimantId(c.id)),
            full: manifest.helm.map(|h| FullHelm {
                surge_n: h.max_surge_n,
                yaw_nm: h.max_yaw_nm,
            }),
            fallback_after_s: manifest.config.supervisor.claimant_heartbeat.as_secs_f32(),
            mapping: Mapping::default(),
            connection: 0,
            owner,
            since: wall,
            inputs: [(Input::None, wall); 2],
            granted: Default::default(),
            next_replay: 0,
        })
    }

    /// The streams to subscribe to, and the connection they belong to.
    pub fn streams(&self) -> (u32, &Mapping) {
        (self.connection, &self.mapping)
    }

    fn station(&self, caller: Option<&Caller>) -> Option<ClaimantId> {
        let caller = caller?.as_str();
        self.stations
            .iter()
            .find(|s| s.caller.as_str() == caller)
            .map(|s| ClaimantId(s.id))
    }

    /// A claimant as Keelson names it, as hosted's `holder`.
    fn holder(&self, id: ClaimantId) -> Caller {
        if let Some(s) = self.stations.iter().find(|s| ClaimantId(s.id) == id) {
            return text(s.caller.as_str()).unwrap_or_default();
        }
        let own = |source: core::fmt::Arguments<'_>| {
            Caller::truncated(format_args!("{}/coxswain/{}", self.vessel_id, source))
        };
        if self.rc == Some(id) {
            own(format_args!("rc"))
        } else if id == AUTONOMY {
            own(format_args!("autonomy"))
        } else {
            own(format_args!("claimant_{}", id.0))
        }
    }

    /// Acts on one call. With a trigger, the conn or the arming may have
    /// moved: the caller runs its `ConnWatch` on it, and on a change calls
    /// [`Helm::conn_changed`] as after a tick.
    pub fn handle(
        &mut self,
        call: Call,
        core: &mut Core,
        now: Timestamp,
        wall: WallTime,
    ) -> (Answer, Option<Trigger>) {
        let procedure = call.procedure();
        let refused = |d: Denial| match d {
            Denial::Rule(r) => Answer::Refused {
                code: r.code,
                why: Reason::truncated(format_args!("{procedure}: {}", r.why)),
            },
            Denial::Text(code, why) => Answer::Refused {
                code,
                why: Reason::truncated(format_args!("{procedure}: {}", why.as_str())),
            },
        };
        let bare = |code: Code, why: Why| Answer::Refused {
            code,
            why: Reason::truncated(format_args!("{why}")),
        };
        match call {
            Call::GetMapping => {
                let in_force = match core.conn() {
                    ConnState::Held(id) if core.connected(id) => self.mapping.clone(),
                    _ => Mapping::default(),
                };
                (Answer::Mapping(in_force), None)
            }
            Call::Ownership {
                procedure: p,
                caller,
                request_id,
                motion,
                to,
                mapping,
            } => {
                // Hosted's order: these three are answered bare.
                if request_id.as_str().is_empty() {
                    return (bare(Code::InvalidArgument, Why::RequestIdRequired), None);
                }
                if !motion {
                    return (bare(Code::InvalidArgument, Why::UnknownGroup), None);
                }
                let Some(id) = self.station(caller.as_ref()) else {
                    return (bare(Code::PermissionDenied, Why::NotDeclared), None);
                };
                let repeated = self.granted.iter().flatten().any(|(gp, gr, who)| {
                    *gp == p && gr.as_str() == request_id.as_str() && *who == id
                });
                let mut trigger = None;
                if !repeated {
                    match self.transfer(p, id, caller.as_ref(), &to, mapping, core, now, wall) {
                        Ok(t) => trigger = t,
                        Err(d) => return (refused(d), None),
                    }
                    self.granted[self.next_replay] = Some((p, request_id, id));
                    self.next_replay = (self.next_replay + 1) % REPLAYS_KEPT;
                }
                (Answer::State(self.state(core, now)), trigger)
            }
            Call::Arm { caller, arm } => {
                let id = match self.station(caller.as_ref()) {
                    Some(id) if core.conn() == ConnState::Held(id) => id,
                    _ => return (refused(not_owner(Code::PermissionDenied).into()), None),
                };
                let (result, trigger) = if arm {
                    (core.arm(id), Trigger::Arm)
                } else {
                    (core.disarm(id), Trigger::Disarm)
                };
                let (result, detail) = command::arm_result(result);
                (
                    Answer::Arm {
                        result: result.wire(),
                        detail,
                    },
                    Some(trigger),
                )
            }
            Call::SetMapping { caller, mapping } => {
                let id = match self.station(caller.as_ref()) {
                    Some(id) if core.conn() == ConnState::Held(id) => id,
                    _ => return (refused(not_owner(Code::PermissionDenied).into()), None),
                };
                let mapping = match self.parse(mapping) {
                    Ok(m) => m,
                    Err(d) => return (refused(d), None),
                };
                if let Err(e) = core.connect(id, mapping.connects(), now) {
                    return (refused(command::helm_refusal(e).into()), None);
                }
                self.install(mapping);
                (Answer::MappingAck, None)
            }
        }
    }

    /// Ok(trigger) if the conn may have moved.
    #[allow(clippy::too_many_arguments)]
    fn transfer(
        &mut self,
        p: OwnershipProcedure,
        id: ClaimantId,
        caller: Option<&Caller>,
        to: &Caller,
        mapping: Result<Mapping, Reason>,
        core: &mut Core,
        now: Timestamp,
        wall: WallTime,
    ) -> Result<Option<Trigger>, Denial> {
        use OwnershipProcedure as P;
        let owner = match core.conn() {
            ConnState::Held(owner) => Some(owner),
            ConnState::Unheld => None,
        };
        match p {
            P::Request | P::Take => {
                if p == P::Take
                    && !to.as_str().is_empty()
                    && Some(to.as_str()) != caller.map(|c| c.as_str())
                {
                    return Err(Refusal {
                        code: Code::Unsupported,
                        why: Why::TakesForItselfOnly,
                    }
                    .into());
                }
                command::not_owner_yet(owner, id)?;
                let mapping = self.parse(mapping)?;
                // No liveliness on this node: only streams show an owner
                // lost.
                command::check_alive(!mapping.is_empty(), false)?;
                if p == P::Request && owner.is_some() {
                    return Err(Denial::Text(
                        Code::Unsupported,
                        Reason::truncated(format_args!(
                            "another station holds the conn, and this node does not ask for its consent: take control by rank"
                        )),
                    ));
                }
                core.request_conn(id, mapping.connects(), now)
                    .map_err(command::claim_refusal)?;
                // As hosted: the move ends the old streams, then the new
                // owner's go in.
                self.conn_changed(core, wall);
                self.install(mapping);
                Ok(Some(Trigger::Request))
            }
            P::Release => {
                command::owner_only(owner, id)?;
                if !to.as_str().is_empty() {
                    // No request ever waits here (no consent on this node).
                    return Err(Denial::Text(
                        Code::InvalidState,
                        Reason::truncated(format_args!("{} has no pending request", to.as_str())),
                    ));
                }
                let _ = core.release_conn(id);
                self.conn_changed(core, wall);
                Ok(Some(Trigger::Release))
            }
            P::Decline => {
                command::owner_only(owner, id)?;
                Err(no_pending().into())
            }
            P::Cancel => Err(no_pending().into()),
            P::AllowTakeover => {
                command::owner_only(owner, id)?;
                Err(Refusal {
                    code: Code::Unsupported,
                    why: Why::TakeoverByRankOrConsent,
                }
                .into())
            }
        }
    }

    fn parse(&self, mapping: Result<Mapping, Reason>) -> Result<Mapping, Denial> {
        let mapping = mapping.map_err(|why| Denial::Text(Code::InvalidArgument, why))?;
        if !mapping.is_empty() && self.full.is_none() {
            return Err(Refusal {
                code: Code::Unsupported,
                why: Why::TakesNoStreams,
            }
            .into());
        }
        Ok(mapping)
    }

    fn install(&mut self, mapping: Mapping) {
        self.mapping = mapping;
        self.connection = self.connection.wrapping_add(1);
    }

    /// After any change the watch reports, and after a call that moved the
    /// conn: a new owner starts with no streams, as on hosted.
    pub fn conn_changed(&mut self, core: &Core, wall: WallTime) {
        let owner = match core.conn() {
            ConnState::Held(id) => Some(id),
            ConnState::Unheld => None,
        };
        if owner != self.owner {
            self.owner = owner;
            self.since = wall;
            self.install(Mapping::default());
        }
    }

    /// One sample of the owner's streams.
    pub fn sample(&self, s: Sample, core: &mut Core, now: Timestamp) {
        let (ConnState::Held(id), Some(full)) = (core.conn(), self.full) else {
            return;
        };
        if s.connection != self.connection {
            return;
        }
        let (axis, demand) = command::demand(s.axis, s.value, full);
        core.sample(id, axis, demand, now);
    }

    /// After every tick: when each axis's input last changed.
    pub fn after_tick(&mut self, core: &Core, now: Timestamp, wall: WallTime) {
        for (i, name) in ControlAxisName::ALL.into_iter().enumerate() {
            let input = self.input(core, name, now);
            if input != self.inputs[i].0 {
                self.inputs[i] = (input, wall);
            }
        }
    }

    fn input(&self, core: &Core, axis: ControlAxisName, now: Timestamp) -> Input {
        if self.mapping.axis(axis).is_none() {
            return Input::None;
        }
        core.input(axis.axis(), now)
    }

    pub fn state(&self, core: &Core, now: Timestamp) -> State {
        let axis = |i: usize, name: ControlAxisName| {
            let input = self.input(core, name, now);
            let key = match input {
                Input::None => Text::new(),
                _ => self
                    .mapping
                    .axis(name)
                    .map(|a| a.key.clone())
                    .unwrap_or_default(),
            };
            let input = match input {
                Input::None => AxisInput::None,
                Input::Live => AxisInput::Live,
                Input::Stale => AxisInput::Stale,
            };
            (name, key, input, self.inputs[i].1)
        };
        State {
            owner: self.owner.map(|id| self.holder(id)),
            since: self.since,
            axes: [
                axis(0, ControlAxisName::Steering),
                axis(1, ControlAxisName::Throttle),
            ],
            fallback_after_s: self.fallback_after_s,
        }
    }
}

fn not_owner(code: Code) -> Refusal {
    Refusal {
        code,
        why: Why::NotOwner,
    }
}

fn no_pending() -> Refusal {
    Refusal {
        code: Code::InvalidState,
        why: Why::NoPendingRequest,
    }
}

// --------------------------------------------------------------- uplink

use core::cell::{RefCell, UnsafeCell};

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, with_timeout};
use zenoh_nostd::session::zenoh::keyexpr;
use zenoh_nostd::session::{FixedCapacityQueryableQuery, Session, Subscriber};

use crate::uplink::Config;

/// Calls to the control loop, each with its number, and their answers.
pub static CALLS: Channel<CriticalSectionRawMutex, (u32, Call), 1> = Channel::new();
pub static ANSWERS: Channel<CriticalSectionRawMutex, (u32, Answer), 1> = Channel::new();
/// Stream samples to the control loop.
pub static SAMPLES: Channel<CriticalSectionRawMutex, Sample, SAMPLE_QUEUE> = Channel::new();
pub const SAMPLE_QUEUE: usize = 16;
/// The streams the control loop wants: set by it, read by the uplink when
/// signalled and on every new session.
pub static STREAMS: Mutex<CriticalSectionRawMutex, RefCell<(u32, Mapping)>> =
    Mutex::new(RefCell::new((
        u32::MAX,
        Mapping {
            axes: [None, None],
            min_interval_s: 0.0,
            max_axis_age_s: 0.0,
        },
    )));
pub static STREAMS_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// How long the uplink waits for the control loop's answer: a tick or two.
const ANSWER_TIMEOUT: Duration = Duration::from_secs(1);

/// The query as the uplink keeps it: key, parameters, payload and
/// attachment copied out of the session's buffer.
type Query = FixedCapacityQueryableQuery<Config, KEY_MAX, 16, 512>;

/// Queries waiting for `serve`. A query borrows the session, which is not
/// `Sync`, so this is only ever touched from the uplink task: the
/// session's run loop pushes, `serve` pops, and the uplink empties it with
/// [`drop_queries`] before it closes the session.
struct UplinkOnly(Channel<NoopRawMutex, Query, 2>);

// SAFETY: every access is from the uplink task, on the thread-mode
// executor (see the type's doc); the interrupt executor never touches it.
unsafe impl Sync for UplinkOnly {}

static QUERIES: UplinkOnly = UplinkOnly(Channel::new());

/// Before the session closes: no query may outlive it.
pub fn drop_queries() {
    QUERIES.0.clear();
}

/// The control loop, after a call: publishes its streams if they changed.
pub fn publish_streams(helm: &Helm) {
    let (connection, mapping) = helm.streams();
    let changed = STREAMS.lock(|s| {
        let mut s = s.borrow_mut();
        if s.0 == connection {
            return false;
        }
        *s = (connection, mapping.clone());
        true
    });
    if changed {
        STREAMS_CHANGED.signal(());
    }
}

/// A stream key, kept for a subscriber that may only borrow `'static`.
struct KeySlot(UnsafeCell<([u8; KEY_MAX], usize)>);

// SAFETY: only the uplink's `serve` touches the slots (see `set`).
unsafe impl Sync for KeySlot {}

static STREAM_KEYS: [KeySlot; 2] = [
    KeySlot(UnsafeCell::new(([0; KEY_MAX], 0))),
    KeySlot(UnsafeCell::new(([0; KEY_MAX], 0))),
];

impl KeySlot {
    /// # Safety
    ///
    /// No subscriber declared with this slot's previous key may still be
    /// declared, nor the session that declared it open.
    unsafe fn set(&'static self, key: &str) -> &'static str {
        // SAFETY: nothing borrows the old key (the caller's contract).
        let slot = unsafe { &mut *self.0.get() };
        slot.0[..key.len()].copy_from_slice(key.as_bytes());
        slot.1 = key.len();
        // `key` was a &str, so the copy is UTF-8.
        core::str::from_utf8(&slot.0[..slot.1]).unwrap_or("")
    }
}

/// Where a log line from here goes: the firmware's own log.
pub type Log = fn(coxswain_keelson_wire::Level, core::fmt::Arguments<'_>);

/// Serves the command interfaces and the owner's streams for as long as
/// the session lives. `rpc_key` is `{base}/@v0/{vessel}/@rpc/**`.
pub async fn serve(
    session: &'static Session<'static, Config>,
    rpc_key: &'static str,
    base_path: &'static str,
    vessel_id: &'static str,
    log: Log,
) {
    use coxswain_keelson_wire::Level;
    let Ok(ke) = keyexpr::new(rpc_key) else {
        log(Level::Error, format_args!("commands: bad key {rpc_key}"));
        return;
    };
    let declared = session
        .declare_queryable(ke)
        .callback_sync(move |q| {
            // Too big for this node, or the queue full: never answered,
            // and the caller times out, as on any lost reply.
            if let Ok(owned) = Query::try_from((q, session)) {
                let _ = QUERIES.0.try_send(owned);
            }
        })
        .finish()
        .await;
    if declared.is_err() {
        log(Level::Error, format_args!("commands: queryable refused"));
        return;
    }
    log(Level::Info, format_args!("commands: serving {rpc_key}"));
    let mut subscribers: [Option<Subscriber<'static, 'static, Config>>; 2] = [None, None];
    // A new session has none of the old one's subscribers.
    STREAMS_CHANGED.signal(());
    let mut seq = 0u32;
    loop {
        match select(QUERIES.0.receive(), STREAMS_CHANGED.wait()).await {
            Either::First(mut q) => {
                seq = seq.wrapping_add(1);
                answer(&mut q, seq, base_path, vessel_id, log).await;
                let _ = q.finalize().await;
            }
            Either::Second(()) => {
                for s in subscribers.iter_mut() {
                    if let Some(s) = s.take() {
                        let _ = s.undeclare().await;
                    }
                }
                let (connection, mapping) = STREAMS.lock(|s| s.borrow().clone());
                for (i, axis) in mapping.axes.iter().enumerate() {
                    let Some(axis) = axis else { continue };
                    // SAFETY: every subscriber was undeclared above, and
                    // the previous session's died with it.
                    let key = unsafe { STREAM_KEYS[i].set(axis.key.as_str()) };
                    let Ok(ke) = keyexpr::new(key) else {
                        log(Level::Warning, format_args!("streams: bad key {key}"));
                        continue;
                    };
                    let (name, unipolar, invert) = (axis.name, axis.unipolar, axis.invert);
                    let declared = session
                        .declare_subscriber(ke)
                        .callback_sync(move |sample| {
                            let Ok(percent) = wire::open_float(sample.payload()) else {
                                return;
                            };
                            if percent.is_finite() {
                                let _ = SAMPLES.try_send(Sample {
                                    connection,
                                    axis: name,
                                    value: command::deflection(percent, unipolar, invert),
                                });
                            }
                        })
                        .finish()
                        .await;
                    match declared {
                        Ok(s) => {
                            subscribers[i] = Some(s);
                            log(
                                Level::Info,
                                format_args!("streams: {} from {key}", name.as_str()),
                            );
                        }
                        Err(_) => log(
                            Level::Warning,
                            format_args!("streams: subscribing to {key} refused"),
                        ),
                    }
                }
            }
        }
    }
}

/// `ErrorResponse.Code.UNAVAILABLE`, for a control loop that did not answer.
const UNAVAILABLE: i32 = 7;

/// Decodes one call, has the control loop decide, and replies.
async fn answer(q: &mut Query, seq: u32, base_path: &str, vessel_id: &str, log: Log) {
    use coxswain_keelson_wire::Level;
    let mut key = Text::<KEY_MAX>::new();
    let _ = key.write_str(q.keyexpr().as_str());
    let key = key;
    // {base}/@v0/{vessel}/@rpc/{interface}/{version}/{procedure}/{responder}
    let mut prefix = Text::<KEY_MAX>::new();
    let _ = write!(prefix, "{base_path}/@v0/{vessel_id}/@rpc/");
    let Some(rest) = key.as_str().strip_prefix(prefix.as_str()) else {
        return;
    };
    let mut chunks = rest.split('/');
    let (Some(interface), Some(version), Some(procedure), Some(responder), None) = (
        chunks.next(),
        chunks.next(),
        chunks.next(),
        chunks.next(),
        chunks.next(),
    ) else {
        return;
    };
    // Another responder's procedure; a wildcard query may match both.
    if responder != coxswain_keelson_wire::COXSWAIN {
        return;
    }
    let caller = q
        .attachment()
        .and_then(wire::attachment_caller)
        .and_then(text::<CALLER_MAX>);
    let payload = q.payload().unwrap_or(&[]);
    let mut buf = [0u8; 512];
    let mut w = coxswain_keelson_wire::Writer::new(&mut buf);
    let call = match decode(
        interface,
        version,
        procedure,
        payload,
        caller.clone(),
        base_path,
        vessel_id,
    ) {
        Ok(call) => call,
        Err((code, why)) => {
            let _ = wire::error_response(&mut w, code, why.as_str());
            let _ = q.err(q.keyexpr(), w.as_bytes()).await;
            log(
                Level::Info,
                format_args!("call {interface}/{procedure}: refused, {}", why.as_str()),
            );
            return;
        }
    };
    if CALLS.try_send((seq, call)).is_err() {
        // One at a time: the only way here is a control loop that never
        // took the last one.
        let _ = wire::error_response(&mut w, UNAVAILABLE, "the control loop is not taking calls");
        let _ = q.err(q.keyexpr(), w.as_bytes()).await;
        return;
    }
    let answer = with_timeout(ANSWER_TIMEOUT, async {
        loop {
            let (n, answer) = ANSWERS.receive().await;
            if n == seq {
                return answer;
            }
        }
    })
    .await;
    let caller_name = caller.as_ref().map_or("(no caller)", |c| c.as_str());
    let encoded = match &answer {
        Ok(Answer::State(s)) => s.encode(&mut w).map(|_| true),
        Ok(Answer::Arm { result, detail }) => {
            wire::arm_response(&mut w, *result, detail).map(|_| true)
        }
        Ok(Answer::MappingAck) => Ok(true),
        Ok(Answer::Mapping(m)) => m.encode(&mut w).map(|_| true),
        Ok(Answer::Refused { code, why }) => {
            wire::error_response(&mut w, code.wire(), why.as_str()).map(|_| false)
        }
        Err(_) => {
            // Taken back, so it cannot act late.
            let _ = CALLS.try_receive();
            wire::error_response(&mut w, UNAVAILABLE, "the control loop did not answer")
                .map(|_| false)
        }
    };
    match encoded {
        Ok(true) => {
            let _ = q.reply(q.keyexpr(), w.as_bytes()).await;
            log(
                Level::Info,
                format_args!("call {interface}/{procedure} from {caller_name}: done"),
            );
        }
        Ok(false) => {
            let _ = q.err(q.keyexpr(), w.as_bytes()).await;
            let why = match &answer {
                Ok(Answer::Refused { why, .. }) => why.as_str(),
                _ => "the control loop did not answer",
            };
            log(
                Level::Info,
                format_args!("call {interface}/{procedure} from {caller_name}: refused, {why}"),
            );
        }
        Err(_) => {
            log(
                Level::Error,
                format_args!(
                    "call {interface}/{procedure}: reply over {} bytes",
                    buf.len()
                ),
            );
        }
    }
}

/// The call a query makes, or the refusal it gets without one.
fn decode(
    interface: &str,
    version: &str,
    procedure: &str,
    payload: &[u8],
    caller: Option<Caller>,
    base_path: &str,
    vessel_id: &str,
) -> Result<Call, (i32, Reason)> {
    let malformed = || {
        (
            Code::InvalidArgument.wire(),
            Reason::truncated(format_args!("malformed request")),
        )
    };
    let unsupported = || {
        (
            Code::Unsupported.wire(),
            Reason::truncated(format_args!("{procedure}: not served on the conn node yet")),
        )
    };
    if version != "v1" {
        return Err(unsupported());
    }
    match (interface, procedure) {
        ("control_ownership", p) => {
            let Some(p) = OwnershipProcedure::parse(p) else {
                return Err(unsupported());
            };
            let c = wire::decode_ownership(p, payload).map_err(|_| malformed())?;
            let request_id = text(c.request_id).ok_or((
                Code::InvalidArgument.wire(),
                Reason::truncated(format_args!("request_id over {ID_MAX} bytes")),
            ))?;
            Ok(Call::Ownership {
                procedure: p,
                caller,
                request_id,
                motion: c.group == wire::GROUP,
                to: Text::truncated(format_args!("{}", c.to)),
                mapping: mapping(&c.mapping, base_path, vessel_id),
            })
        }
        ("vehicle_control", "set_control_mapping") => {
            let m = wire::decode_mapping(payload).map_err(|_| malformed())?;
            Ok(Call::SetMapping {
                caller,
                mapping: mapping(&m, base_path, vessel_id),
            })
        }
        ("vehicle_control", "get_control_mapping") => Ok(Call::GetMapping),
        ("vehicle_lifecycle", "arm") => Ok(Call::Arm {
            caller,
            arm: wire::decode_arm(payload).map_err(|_| malformed())?,
        }),
        _ => Err(unsupported()),
    }
}
