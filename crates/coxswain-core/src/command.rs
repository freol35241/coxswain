//! The rules a station's commands are judged by (D-041), for every profile:
//! what a call is refused with and why, which streams a mapping may name,
//! what a stream sample demands, and what arming answers. Hosted's Keelson
//! adapter and the conn node both decide with these, so a station gets the
//! same answer from either; the protocol around them (decoding, replying,
//! bookkeeping) is each profile's own.

use core::fmt;

use coxswain_contract::ClaimantId;

use crate::{ArmError, Axes, Axis, ClaimError, HelmError};

/// Keelson's `ErrorResponse.Code`, the ones a command is refused with.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Code {
    InvalidArgument,
    InvalidState,
    PermissionDenied,
    Internal,
    Unsupported,
}

impl Code {
    /// The value on the wire (`ErrorResponse.Code`).
    pub fn wire(self) -> i32 {
        match self {
            Self::InvalidArgument => 2,
            Self::InvalidState => 4,
            Self::PermissionDenied => 5,
            Self::Internal => 8,
            Self::Unsupported => 9,
        }
    }
}

/// Why a call was refused. `Display` is the text the station reads.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Why {
    RequestIdRequired,
    UnknownGroup,
    NotDeclared,
    AlreadyOwner,
    NotOwner,
    /// An owner with no liveliness token and no streams: nothing would
    /// show it lost.
    NothingShowsItLost,
    TakesNoStreams,
    OutRanked,
    Stopped,
    StreamsConnected,
    EmergencyStopLatched,
    NoPendingRequest,
    TakesForItselfOnly,
    TakeoverByRankOrConsent,
    Axis(AxisError),
    /// A supervisor error no call should be able to cause.
    Internal(ClaimError),
}

impl fmt::Display for Why {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::RequestIdRequired => "request_id is required",
            Self::UnknownGroup => "unknown group",
            Self::NotDeclared => "caller is not declared",
            Self::AlreadyOwner => "already the owner",
            Self::NotOwner => "caller is not the owner",
            Self::NothingShowsItLost => {
                "no liveliness token for the caller and no streams: nothing would show it lost"
            }
            Self::TakesNoStreams => "this vessel takes no streams",
            Self::OutRanked => "caller does not rank above the owner",
            Self::Stopped => "stopped",
            Self::StreamsConnected => "streams are connected; disconnect them first",
            Self::EmergencyStopLatched => "emergency stop latched",
            Self::NoPendingRequest => "no such pending request",
            Self::TakesForItselfOnly => "a caller takes control for itself only",
            Self::TakeoverByRankOrConsent => "takeover is always by rank or consent",
            Self::Axis(e) => return e.fmt(f),
            Self::Internal(e) => return write!(f, "{e:?}"),
        })
    }
}

/// A refused call: the code and the reason.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Refusal {
    pub code: Code,
    pub why: Why,
}

pub fn refuse<T>(code: Code, why: Why) -> Result<T, Refusal> {
    Err(Refusal { code, why })
}

/// A claim the supervisor refused.
pub fn claim_refusal(e: ClaimError) -> Refusal {
    let (code, why) = match e {
        ClaimError::ConnHeld => (Code::PermissionDenied, Why::OutRanked),
        ClaimError::Stopped => (Code::InvalidState, Why::Stopped),
        ClaimError::NotHolder => (Code::InvalidState, Why::NotOwner),
        ClaimError::AlreadyRegistered
        | ClaimError::RegistryFull
        | ClaimError::Unregistered
        | ClaimError::Permanent => (Code::Internal, Why::Internal(e)),
    };
    Refusal { code, why }
}

/// A helm change the supervisor refused.
pub fn helm_refusal(e: HelmError) -> Refusal {
    let why = match e {
        HelmError::NotHolder => Why::NotOwner,
        HelmError::Stopped => Why::Stopped,
        HelmError::Streaming => Why::StreamsConnected,
    };
    Refusal {
        code: Code::InvalidState,
        why,
    }
}

/// Whether an owner could be shown lost: by its liveliness token (`live`),
/// or by its streams going silent. One that only gives orders needs its
/// token; streams speak for themselves.
pub fn check_alive(has_streams: bool, live: bool) -> Result<(), Refusal> {
    if !has_streams && !live {
        return refuse(Code::InvalidState, Why::NothingShowsItLost);
    }
    Ok(())
}

/// Request and take: the caller must not already hold the conn.
pub fn not_owner_yet(owner: Option<ClaimantId>, id: ClaimantId) -> Result<(), Refusal> {
    if owner == Some(id) {
        return refuse(Code::InvalidState, Why::AlreadyOwner);
    }
    Ok(())
}

/// Release, decline, allow takeover: the caller must hold the conn.
pub fn owner_only(owner: Option<ClaimantId>, id: ClaimantId) -> Result<(), Refusal> {
    match owner {
        Some(owner) if owner == id => Ok(()),
        _ => refuse(Code::InvalidState, Why::NotOwner),
    }
}

/// Keelson's `CommandResult`, as an arm call is answered.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CommandResult {
    Accepted,
    TemporarilyRejected,
    Denied,
}

impl CommandResult {
    /// The value on the wire (`keelson.interfaces.common.CommandResult`).
    pub fn wire(self) -> i32 {
        match self {
            Self::Accepted => 1,
            Self::TemporarilyRejected => 2,
            Self::Denied => 3,
        }
    }
}

/// What an arm or disarm call is answered with.
pub fn arm_result(result: Result<(), ArmError>) -> (CommandResult, &'static str) {
    match result {
        Ok(()) => (CommandResult::Accepted, ""),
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

// ------------------------------------------------------------- streams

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

    /// The supervisor's axis this one drives.
    pub fn axis(self) -> Axis {
        match self {
            Self::Throttle => Axis::Surge,
            Self::Steering => Axis::Yaw,
        }
    }
}

/// What is wrong with one axis of a mapping.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AxisError {
    /// Not steering or throttle. Holds nothing: the text quotes the name,
    /// which [`AxisError::fmt_with`] is given.
    Unknown,
    NotExact(ControlAxisName),
    OwnTelemetry(ControlAxisName),
    SubjectChunks(ControlAxisName),
}

impl fmt::Display for AxisError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unknown => f.write_str("unknown axis: steering and throttle only"),
            Self::NotExact(a) => write!(
                f,
                "axis {}: name one exact stream, without wildcards",
                a.as_str()
            ),
            Self::OwnTelemetry(a) => write!(
                f,
                "axis {}: the vessel does not steer by its own telemetry",
                a.as_str()
            ),
            Self::SubjectChunks(a) => write!(f, "axis {}: subject is one chunk", a.as_str()),
        }
    }
}

impl AxisError {
    /// The text, with an unknown axis's name quoted as hosted always has.
    pub fn fmt_with(&self, name: &str, f: &mut dyn fmt::Write) -> fmt::Result {
        match self {
            Self::Unknown => write!(f, "unknown axis {name:?}: steering and throttle only"),
            e => write!(f, "{e}"),
        }
    }
}

/// Checks one axis of a mapping: a known axis, naming one exact stream that
/// is not the vessel's own telemetry. `entity` is the axis's entity with
/// the vessel's own already put in for an empty one.
pub fn check_axis(
    name: &str,
    entity: &str,
    subject: &str,
    source_id: &str,
    vessel_id: &str,
) -> Result<ControlAxisName, AxisError> {
    let Some(axis) = ControlAxisName::ALL
        .into_iter()
        .find(|n| n.as_str() == name)
    else {
        return Err(AxisError::Unknown);
    };
    if !exact(entity) || !exact(source_id) || !exact(subject) {
        return Err(AxisError::NotExact(axis));
    }
    // Never silent, so an owner steering by it would never be lost.
    if entity == vessel_id && source_id.split('/').next() == Some(COXSWAIN) {
        return Err(AxisError::OwnTelemetry(axis));
    }
    if subject.contains('/') {
        return Err(AxisError::SubjectChunks(axis));
    }
    Ok(axis)
}

/// The source id the vessel publishes its own telemetry under.
const COXSWAIN: &str = "coxswain";

/// Key chunks naming one thing: no wildcard, verbatim chunk or separator
/// zenoh reserves.
pub fn exact(text: &str) -> bool {
    text.split('/').all(|chunk| {
        !chunk.is_empty() && !chunk.starts_with('@') && !chunk.contains(['*', '$', '?', '#'])
    })
}

/// The axes a mapping connects.
pub fn axes(throttle: bool, steering: bool) -> Axes {
    Axes {
        surge: throttle,
        yaw: steering,
    }
}

/// A full deflection is 100 either way, whatever the publisher sends:
/// -1 to 1, never NaN for a finite `percent`.
pub fn deflection(percent: f32, unipolar: bool, invert: bool) -> f64 {
    let low = if unipolar { 0.0 } else { -100.0 };
    let value = f64::from(percent).clamp(low, 100.0) / 100.0;
    if invert { -value } else { value }
}

/// What a full deflection of a stream demands.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FullHelm {
    pub surge_n: f64,
    pub yaw_nm: f64,
}

/// The demand one sample makes: its axis, and `value` (-1 to 1) of a full
/// deflection.
pub fn demand(axis: ControlAxisName, value: f64, full: FullHelm) -> (Axis, f64) {
    let full = match axis {
        ControlAxisName::Throttle => full.surge_n,
        ControlAxisName::Steering => full.yaw_nm,
    };
    (axis.axis(), value * full)
}
