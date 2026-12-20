//! TOML -> validation -> CompiledManifest. Host side only.
//!
//! Validation stops at the first error; a commissioning tool run per fix is
//! acceptable, and first-error keeps every rule a plain early return.

use std::collections::{HashMap, HashSet};
use std::time::Duration;

use coxswain_contract::{
    AUTONOMY, BoundedList, ClaimantId, ClaimantPriority, ConnGrantDefault, EffectorConfig,
    EffectorId, EffectorKind, EstimatorConfig, Fossen3DofParams, GeoPoint, GeofenceAction,
    GeofenceConfig, License, MAX_EFFECTORS, MAX_STOP_SOURCES, ModelParams, SensorConfig, SensorId,
    SensorRole, StopSource, StopSourceConfig, SupervisorConfig, VesselConfig,
};
use coxswain_cyphal::{NODE_ID_MAX, SUBJECT_ID_MAX};

use crate::toml_model::{
    BusKindToml, BusToml, ChecksumToml, ClaimantToml, ConnGrantToml, EffectorOutputToml,
    EffectorToml, EstimatorToml, FailsafeToml, FunctionToml, GeofenceActionToml, GeofenceToml,
    LicenseToml, LogLevelToml, ManifestToml, PwmCalibrationToml, RcToml, RoleToml, SensorToml,
};
use crate::types::{
    ActuatorFailsafe, ActuatorFunction, ActuatorNodeEntry, BusEntry, BusKind, ChecksumMode,
    CompiledManifest, ConnNodeEntry, EffectorEntry, EffectorOutput, FixedStr32, HelmEntry,
    KeelsonEntry, LogLevel, NetworkEntry, Nmea0183Quirks, Nmea2000Quirks, PwmCalibration,
    RcClaimantEntry, RcEntry, SCHEMA_VERSION, SensorEntry, SocketV4, StationEntry,
};

/// Board profiles (D-016): the ports a manifest may reference. A sensor's
/// `pps` input counts as a port. The "hosted" profile allows any port.
/// `uart5` added alongside `uart4`/`uart7` for the RC receiver link
/// (D-025): a third UART on the same H753 reference, distinct from the
/// GNSS and legacy-instrument ports. `usart3` is the NUCLEO's ST-LINK
/// virtual COM port, which the HIL bench's actuator link rides (D-047).
const BOARD_PROFILES: &[(&str, &[&str])] = &[(
    "nucleo-h753zi",
    &[
        "can1", "can2", "uart4", "uart5", "uart7", "usart3", "spi1", "eth0", "pps1",
    ],
)];
const BOARD_HOSTED: &str = "hosted";

/// Per-role staleness defaults, milliseconds. This is the estimator's Phase 2
/// answer landing per D-022; a 0183 quirk table's `max_age_ms` overrides the
/// default for that sensor, and a general per-sensor field is v0.4 business
/// (schema doc, open questions).
const MAX_AGE_GNSS_MS: u64 = 3000;
const MAX_AGE_HEADING_MS: u64 = 1000; // heading and compass alike
const MAX_AGE_IMU_MS: u64 = 500;
const MAX_AGE_OTHER_MS: u64 = 5000;

/// Plausibility window for `[effector.pwm]` microsecond fields (D-027).
/// Standard RC PWM is 1000-2000 us; the window leaves headroom for
/// nonstandard servos while still catching swapped or garbage values.
const PWM_US_MIN: u16 = 500;
const PWM_US_MAX: u16 = 2500;

/// `supervisor.power_stale_after_ms` default when the field is absent.
const POWER_STALE_AFTER_DEFAULT_MS: u64 = 3000;

/// `crsf_uart` bus `baud` default: CRSF's real link rate, not a POSIX
/// `Bxxxx` rate (termios2/BOTHER territory, see coxswain-hosted's
/// `serial::open_serial`).
const CRSF_BAUD_DEFAULT: u32 = 420_000;

/// CRSF carries 16 channels; every RC channel index must be strictly below
/// this (D-025).
const RC_CHANNEL_COUNT: u16 = 16;

/// The fields `estimator.params` must carry for `fossen_3dof`.
const FOSSEN_FIELDS: [&str; 8] = [
    "mass_kg",
    "izz_kg_m2",
    "x_udot",
    "y_vdot",
    "n_rdot",
    "x_u",
    "y_v",
    "n_r",
];

/// The fields it may carry besides (D-042); absent is zero, the model
/// without them.
const FOSSEN_OPTIONAL_FIELDS: [&str; 7] =
    ["x_g_m", "y_rdot", "n_vdot", "y_uv", "y_ur", "n_uv", "n_ur"];

/// The conn node's control tick (coxswain-hosted's period, the H7 loop's).
const CONTROL_TICK_MS: u32 = 100;
/// The STM32H7's IWDG at its slowest: 4096 counts at LSI/256 (32 kHz).
const WATCHDOG_MAX_MS: u32 = 32_768;

#[derive(Debug, PartialEq)]
pub enum ValidateError {
    UnsupportedSchemaVersion(u16),
    /// `[keelson].base_path` would not make a well-formed key prefix:
    /// empty, an empty or `@` chunk, or a zenoh special character (D-038).
    KeelsonBasePathInvalid {
        base_path: String,
    },
    /// `[keelson].connect` is not an endpoint (D-045): `why` says how.
    KeelsonConnectInvalid {
        connect: String,
        why: &'static str,
    },
    /// `[conn_node.network]` is declared but `[keelson].connect` is not:
    /// the node would have a network and nowhere to publish.
    KeelsonConnectRequired,
    /// `[conn_node.network]` on the hosted profile, where the OS owns the
    /// network.
    NetworkOnHosted,
    /// A `[conn_node.network]` field does not parse or is not usable.
    NetworkInvalid {
        field: &'static str,
        value: String,
        why: &'static str,
    },
    UnknownBoard(String),
    /// `conn_node.watchdog_ms` is not longer than the control tick, or longer
    /// than the reference H7's independent watchdog can count.
    WatchdogOutOfRange(u32),
    PortNotOnProfile {
        owner: String,
        port: String,
        board: String,
    },
    DuplicatePort {
        port: String,
    },
    DuplicateBusId(String),
    DuplicateSensorId(String),
    DuplicateActuatorId(String),
    /// D-025: two `[[claimant]]` entries declare the same runtime
    /// `ClaimantId`.
    DuplicateClaimantId(u16),
    /// A `[[claimant]]`'s `caller` or `may_reset` (D-041).
    Claimant {
        id: u16,
        why: &'static str,
    },
    /// Callers are declared and none may clear an emergency stop (D-041).
    NobodyMayReset,
    /// Autonomy holds the conn at boot under no caller: nobody could give it
    /// up for it, and it is never lost (D-041).
    BootHolderHasNoCaller,
    /// `[helm]` maxima must be strictly positive and finite.
    HelmMaximumNotPositive {
        field: &'static str,
    },
    /// Below `STREAM_STALE_MIN_MS` a live stream would look stale, and past `claimant_heartbeat_ms`
    /// the owner is lost first (D-041).
    StreamStaleOutOfRange {
        stream_stale_ms: u64,
        claimant_heartbeat_ms: u64,
    },
    /// D-029: a manifest declares actuation with both `[[effector]]` and
    /// `[[actuator_node]]`. They are mutually exclusive: an allocator vessel
    /// declares effectors, a direct-drive vessel declares actuator nodes.
    ActuationDoublyDeclared,
    UnknownBus {
        owner: String,
        bus: String,
    },
    UnknownEstimatorSensor {
        list: &'static str,
        sensor: String,
    },
    EstimatorSensorNotInnerLoop {
        list: &'static str,
        sensor: String,
    },
    EstimatorSensorWrongRole {
        list: &'static str,
        sensor: String,
    },
    /// A sensor listed twice in one estimator fusion set. The sets are
    /// unordered inner_loop licensing lists, inverse-variance weighted by
    /// declared std (D-032), so a duplicate would double-count that sensor.
    EstimatorSensorDuplicated {
        list: &'static str,
        sensor: String,
    },
    /// role = "ais" caps at enrichment (D-014).
    AisMustBeEnrichment {
        sensor: String,
    },
    UnknownModel(String),
    ParamsShape {
        model: &'static str,
        detail: String,
    },
    /// Well formed, but the model refuses them: inertia that is not
    /// positive, or damping that does not damp (D-042).
    ParamsRejected(String),
    GeofenceTooFewVertices {
        got: usize,
    },
    GeofenceNotClosed,
    GeofenceDegenerate,
    GeofenceSelfIntersecting,
    DuplicateNodeId {
        bus: String,
        node_id: u16,
    },
    /// Inner-loop promotion on a network bus requires source_ip pinning (D-014).
    InnerLoopUdpUnpinned {
        sensor: String,
        bus: String,
    },
    /// Inner-loop promotion on a network bus requires segment = "conn" (D-014).
    InnerLoopUdpBadSegment {
        sensor: String,
        bus: String,
    },
    /// A `keelson` bus must author `[bus.keelson] entity` (D-034).
    KeelsonEntityMissing {
        bus: String,
    },
    /// A `keelson` bus's entity must not be the vessel's own (D-034): the
    /// vessel entity carries Coxswain's telemetry, which would be ingested.
    KeelsonEntityIsVessel {
        bus: String,
    },
    /// The `keelson` bus kind exists only on the hosted profile (D-034).
    KeelsonBusNotHosted {
        bus: String,
    },
    /// `self_sufficient = true`, but this inner_loop sensor or effector sits
    /// on an external bus (D-034).
    SelfSufficiencyViolated {
        culprit: String,
        bus: String,
    },
    /// `self_sufficient = false`, but no inner_loop sensor or effector sits on
    /// an external bus (D-034): the declaration must match exactly.
    SelfSufficiencyUnderclaimed,
    BadSourceIp {
        bus: String,
        ip: String,
    },
    StringTooLong {
        field: &'static str,
        value: String,
    },
    TooMany {
        what: &'static str,
        max: usize,
    },
    /// "azimuth" and "sail" are schema-visible effector kinds, rejected
    /// until implemented (D-026).
    EffectorKindNotImplemented {
        effector: String,
        kind: &'static str,
    },
    UnknownEffectorKind(String),
    /// A kind-specific geometry/limit field was absent for the effector's
    /// `kind`.
    EffectorFieldMissing {
        effector: String,
        field: &'static str,
    },
    /// An effector's `bus` names a bus that is not `actuator_uart` or `pwm`
    /// (D-027: not every bus kind is an output).
    EffectorBusWrongKind {
        effector: String,
        bus: String,
    },
    DuplicateEffectorChannel {
        bus: String,
        channel: u16,
    },
    /// `[effector.pwm]` field outside the 500..=2500 us plausibility window.
    EffectorCalibrationRange {
        effector: String,
        field: &'static str,
        us: u16,
    },
    /// `[effector.pwm]` fields not in strict `us_min < us_center < us_max`
    /// order.
    EffectorCalibrationOrder {
        effector: String,
    },
    /// A geometry or coefficient field is NaN or infinite (mirrors
    /// `coxswain_allocation::ConfigError::NonFinite`).
    EffectorNonFinite {
        effector: String,
    },
    /// A limit, effectiveness, or the rudder's low-speed floor that must be
    /// strictly positive is zero or negative (mirrors
    /// `coxswain_allocation::ConfigError::NonPositiveLimit`).
    EffectorNonPositiveLimit {
        effector: String,
    },
    /// A `pwm` bus on the hosted profile: no failsafe path survives
    /// conn-process death on Linux (D-027).
    PwmBusOnHosted {
        bus: String,
    },
    /// `[rc].bus` names a bus that is not `crsf_uart` (D-025).
    RcBusWrongKind {
        bus: String,
    },
    /// Two of `[rc]`'s channel fields (kill, and takeover/surge/yaw under
    /// `[rc.claimant]`) name the same channel.
    RcDuplicateChannel {
        channel: u16,
    },
    /// An `[rc]` channel field is >= 16, the CRSF channel count.
    RcChannelOutOfRange {
        channel: u16,
    },
    /// `[rc].switch_low_us` is not strictly below `switch_high_us`.
    RcSwitchBoundsInverted,
    /// `[rc.claimant].max_surge_n` or `max_yaw_nm` is not strictly positive and
    /// finite.
    RcMaximumNotPositive {
        field: &'static str,
    },
    /// `[rc.claimant].id` names a `ClaimantId` with no matching `[[claimant]]`
    /// entry, so the RC would silently fall to the default priority 0 instead
    /// of its intended preemption priority (D-025).
    RcClaimantUnknown {
        claimant: u16,
    },
    /// Per output bus, `[[effector]]` channels must be exactly `0..n` with
    /// no gaps: they are positional on the wire (compile-time graduation of
    /// the hosted profile's boot check).
    EffectorChannelGap {
        bus: String,
        expected: u16,
        found: u16,
    },
    /// An effector sets an output-wiring field its bus kind does not use
    /// (D-029): a serial field on a `cyphal_can` effector, or a Cyphal field
    /// on an `actuator_uart`/`pwm` effector.
    EffectorFieldUnexpected {
        effector: String,
        field: &'static str,
    },
    /// A Cyphal node id or subject id is outside the wire range (D-029).
    CyphalIdRange {
        owner: String,
        field: &'static str,
        value: u16,
        max: u16,
    },
    /// A `cyphal_can` bus carries effectors but declares no `node_id`, the
    /// conn node's own id it transmits from (D-029).
    BusNodeIdMissing {
        bus: String,
    },
    /// A `[bus.<kind>]` sub-table is authored for a kind other than the bus's
    /// own `kind` (D-030): the discriminant-gated fields live only under the
    /// matching kind's sub-table.
    BusSubtableUnexpected {
        bus: String,
        sub: &'static str,
    },
    /// A `[sensor.<role>]` or `[sensor.<transport>]` sub-table is authored for
    /// a role other than the sensor's own, or a transport other than the one
    /// its bus kind selects (D-030).
    SensorSubtableUnexpected {
        sensor: String,
        sub: &'static str,
    },
    /// A `[effector.<kind>]` geometry sub-table is authored for a kind other
    /// than the effector's own `kind` (D-030).
    EffectorSubtableUnexpected {
        effector: String,
        sub: &'static str,
    },
    /// A `cyphal_can` effector's `report_tolerance` is not strictly positive
    /// and finite (D-029).
    EffectorToleranceNotPositive {
        effector: String,
    },
}

impl std::fmt::Display for ValidateError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::KeelsonConnectInvalid { connect, why } => {
                write!(f, "keelson.connect {connect:?}: {why}")
            }
            Self::KeelsonConnectRequired => write!(
                f,
                "[conn_node.network] is declared, so keelson.connect is required: the router \
                 the node publishes to"
            ),
            Self::NetworkOnHosted => write!(
                f,
                "[conn_node.network] on board \"hosted\": the OS owns the network there"
            ),
            Self::NetworkInvalid { field, value, why } => {
                write!(f, "conn_node.network.{field} = {value:?}: {why}")
            }
            Self::KeelsonBasePathInvalid { base_path } => {
                write!(
                    f,
                    "keelson.base_path {base_path:?} is not a valid key prefix: \
                     non-empty chunks separated by '/', none starting with '@', and none of \
                     '*', '$', '?', '#'"
                )
            }
            Self::UnsupportedSchemaVersion(v) => {
                write!(
                    f,
                    "schema_version {v} unsupported, this tool compiles version {SCHEMA_VERSION}"
                )
            }
            Self::UnknownBoard(b) => write!(f, "unknown conn_node.board profile {b:?}"),
            Self::WatchdogOutOfRange(ms) => write!(
                f,
                "conn_node.watchdog_ms = {ms} out of range: must be longer than the \
                 {CONTROL_TICK_MS} ms control tick and at most {WATCHDOG_MAX_MS} ms"
            ),
            Self::PortNotOnProfile { owner, port, board } => {
                write!(
                    f,
                    "{owner:?} claims port {port:?}, not on board profile {board:?}"
                )
            }
            Self::DuplicatePort { port } => {
                write!(f, "physical port {port:?} claimed by more than one bus")
            }
            Self::DuplicateBusId(id) => write!(f, "duplicate bus id {id:?}"),
            Self::DuplicateSensorId(id) => write!(f, "duplicate sensor id {id:?}"),
            Self::DuplicateActuatorId(id) => write!(f, "duplicate actuator_node id {id:?}"),
            Self::StreamStaleOutOfRange {
                stream_stale_ms,
                claimant_heartbeat_ms,
            } => write!(
                f,
                "stream_stale_ms {stream_stale_ms} must be at least {STREAM_STALE_MIN_MS} and at most \
                 claimant_heartbeat_ms {claimant_heartbeat_ms}"
            ),
            Self::Claimant { id, why } => write!(f, "claimant {id}: {why}"),
            Self::NobodyMayReset => write!(
                f,
                "claimants declare a caller but none has may_reset, so nobody could clear an \
                 emergency stop"
            ),
            Self::BootHolderHasNoCaller => write!(
                f,
                "conn_grant_default is \"autonomy\" and other claimants have a caller, so claimant \
                 0 needs one too: nobody could ask it for the conn"
            ),
            Self::HelmMaximumNotPositive { field } => {
                write!(f, "helm.{field} must be strictly positive and finite")
            }
            Self::DuplicateClaimantId(id) => write!(f, "duplicate claimant id {id}"),
            Self::ActuationDoublyDeclared => {
                write!(
                    f,
                    "a manifest declares actuation with [[effector]] or [[actuator_node]], not \
                     both; they are mutually exclusive (D-029)"
                )
            }
            Self::UnknownBus { owner, bus } => {
                write!(f, "{owner:?} references undeclared bus {bus:?}")
            }
            Self::UnknownEstimatorSensor { list, sensor } => {
                write!(f, "estimator.{list} references unknown sensor {sensor:?}")
            }
            Self::EstimatorSensorNotInnerLoop { list, sensor } => {
                write!(
                    f,
                    "estimator.{list} references {sensor:?}, which is not licensed inner_loop"
                )
            }
            Self::EstimatorSensorWrongRole { list, sensor } => {
                write!(
                    f,
                    "estimator.{list} references {sensor:?}, whose role does not fit"
                )
            }
            Self::EstimatorSensorDuplicated { list, sensor } => {
                write!(f, "estimator.{list} lists {sensor:?} more than once")
            }
            Self::AisMustBeEnrichment { sensor } => {
                write!(
                    f,
                    "sensor {sensor:?}: role \"ais\" caps at license \"enrichment\" (D-014)"
                )
            }
            Self::UnknownModel(m) => write!(f, "unknown estimator.model {m:?}"),
            Self::ParamsRejected(why) => {
                write!(f, "estimator.params rejected by the model: {why}")
            }
            Self::ParamsShape { model, detail } => {
                write!(
                    f,
                    "estimator.params does not match model {model:?}: {detail}"
                )
            }
            Self::GeofenceTooFewVertices { got } => {
                write!(
                    f,
                    "geofence polygon has {got} vertices, a closed ring needs at least 4"
                )
            }
            Self::GeofenceNotClosed => {
                write!(
                    f,
                    "geofence polygon is not closed (first vertex must equal last)"
                )
            }
            Self::GeofenceDegenerate => write!(f, "geofence polygon has zero area"),
            Self::GeofenceSelfIntersecting => write!(f, "geofence polygon self-intersects"),
            Self::DuplicateNodeId { bus, node_id } => {
                write!(f, "node id {node_id} appears twice on bus {bus:?}")
            }
            Self::InnerLoopUdpUnpinned { sensor, bus } => {
                write!(
                    f,
                    "inner_loop sensor {sensor:?} on network bus {bus:?} requires source_ip \
                     pinning; unpinned listening caps at enrichment (D-014)"
                )
            }
            Self::InnerLoopUdpBadSegment { sensor, bus } => {
                write!(
                    f,
                    "inner_loop sensor {sensor:?} on network bus {bus:?} requires segment = \
                     \"conn\"; the path must not traverse anything above the conn node (D-014)"
                )
            }
            Self::BadSourceIp { bus, ip } => {
                write!(f, "bus {bus:?}: source_ip {ip:?} is not an IPv4 address")
            }
            Self::StringTooLong { field, value } => {
                write!(f, "{field} {value:?} exceeds 32 bytes")
            }
            Self::TooMany { what, max } => write!(f, "too many {what}, the blob holds {max}"),
            Self::EffectorKindNotImplemented { effector, kind } => {
                write!(
                    f,
                    "effector {effector:?}: kind {kind:?} is schema-visible but not implemented \
                     (D-026)"
                )
            }
            Self::UnknownEffectorKind(k) => write!(f, "unknown effector kind {k:?}"),
            Self::EffectorFieldMissing { effector, field } => {
                write!(f, "effector {effector:?} is missing field {field:?}")
            }
            Self::EffectorBusWrongKind { effector, bus } => {
                write!(
                    f,
                    "effector {effector:?} references bus {bus:?}, which is not an output bus \
                     (actuator_uart, pwm, cyphal_can, or keelson)"
                )
            }
            Self::DuplicateEffectorChannel { bus, channel } => {
                write!(f, "channel {channel} appears twice on bus {bus:?}")
            }
            Self::EffectorCalibrationRange {
                effector,
                field,
                us,
            } => {
                write!(
                    f,
                    "effector {effector:?}: {field} = {us} us outside the plausibility window \
                     {PWM_US_MIN}..={PWM_US_MAX}"
                )
            }
            Self::EffectorCalibrationOrder { effector } => {
                write!(
                    f,
                    "effector {effector:?}: pwm calibration must satisfy us_min < us_center < \
                     us_max"
                )
            }
            Self::EffectorNonFinite { effector } => {
                write!(
                    f,
                    "effector {effector:?}: a geometry or limit field is not finite"
                )
            }
            Self::EffectorNonPositiveLimit { effector } => {
                write!(
                    f,
                    "effector {effector:?}: a limit, effectiveness, or speed floor is not \
                     strictly positive"
                )
            }
            Self::KeelsonEntityMissing { bus } => {
                write!(
                    f,
                    "bus {bus:?}: kind \"keelson\" needs [bus.keelson] entity (D-034)"
                )
            }
            Self::KeelsonEntityIsVessel { bus } => {
                write!(
                    f,
                    "bus {bus:?}: [bus.keelson] entity is the vessel's own; it would ingest \
                     Coxswain's own telemetry (D-034)"
                )
            }
            Self::KeelsonBusNotHosted { bus } => {
                write!(
                    f,
                    "bus {bus:?}: kind \"keelson\" exists only on the hosted profile (D-034)"
                )
            }
            Self::SelfSufficiencyViolated { culprit, bus } => {
                write!(
                    f,
                    "[conn_node] self_sufficient = true, but {culprit:?} sits on external bus \
                     {bus:?} (D-034)"
                )
            }
            Self::SelfSufficiencyUnderclaimed => {
                write!(
                    f,
                    "[conn_node] self_sufficient = false, but no inner_loop sensor or effector \
                     sits on an external bus; the declaration must match (D-034)"
                )
            }
            Self::PwmBusOnHosted { bus } => {
                write!(
                    f,
                    "bus {bus:?}: kind \"pwm\" is refused on the hosted profile, no failsafe \
                     path survives conn-process death on Linux (D-027)"
                )
            }
            Self::RcBusWrongKind { bus } => {
                write!(f, "rc references bus {bus:?}, which is not crsf_uart")
            }
            Self::RcDuplicateChannel { channel } => {
                write!(
                    f,
                    "rc: channel {channel} is assigned to more than one function"
                )
            }
            Self::RcChannelOutOfRange { channel } => {
                write!(
                    f,
                    "rc: channel {channel} is out of range, CRSF carries {RC_CHANNEL_COUNT} \
                     channels (0..{RC_CHANNEL_COUNT})"
                )
            }
            Self::RcSwitchBoundsInverted => {
                write!(f, "rc: switch_low_us must be strictly below switch_high_us")
            }
            Self::RcMaximumNotPositive { field } => {
                write!(
                    f,
                    "rc.claimant.{field} must be strictly positive and finite"
                )
            }
            Self::RcClaimantUnknown { claimant } => {
                write!(
                    f,
                    "rc: claimant {claimant} has no matching [[claimant]] entry, so it would run \
                     at default priority 0 (D-025)"
                )
            }
            Self::EffectorChannelGap {
                bus,
                expected,
                found,
            } => {
                write!(
                    f,
                    "bus {bus:?}: effector channels must be contiguous from 0 (found channel \
                     {found} at position {expected})"
                )
            }
            Self::EffectorFieldUnexpected { effector, field } => {
                write!(
                    f,
                    "effector {effector:?} sets field {field:?}, which its bus kind does not use"
                )
            }
            Self::CyphalIdRange {
                owner,
                field,
                value,
                max,
            } => {
                write!(
                    f,
                    "{owner:?}: {field} = {value} is outside the Cyphal range 0..={max}"
                )
            }
            Self::BusNodeIdMissing { bus } => {
                write!(
                    f,
                    "cyphal_can bus {bus:?} carries effectors but declares no node_id (the conn \
                     node's own id it transmits from)"
                )
            }
            Self::BusSubtableUnexpected { bus, sub } => {
                write!(
                    f,
                    "bus {bus:?} authors [bus.{sub}], which its kind does not use"
                )
            }
            Self::SensorSubtableUnexpected { sensor, sub } => {
                write!(
                    f,
                    "sensor {sensor:?} authors [sensor.{sub}], which its role or bus kind does \
                     not use"
                )
            }
            Self::EffectorSubtableUnexpected { effector, sub } => {
                write!(
                    f,
                    "effector {effector:?} authors [effector.{sub}], which its kind does not use"
                )
            }
            Self::EffectorToleranceNotPositive { effector } => {
                write!(
                    f,
                    "effector {effector:?}: report_tolerance must be strictly positive and finite"
                )
            }
        }
    }
}

impl std::error::Error for ValidateError {}

#[derive(Debug)]
pub enum CompileError {
    Toml(toml::de::Error),
    Invalid(ValidateError),
}

impl std::fmt::Display for CompileError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Toml(e) => write!(f, "TOML parse error: {e}"),
            Self::Invalid(e) => write!(f, "invalid manifest: {e}"),
        }
    }
}

impl std::error::Error for CompileError {}

/// Parse, validate, and compile a manifest TOML source.
pub fn compile(source: &str) -> Result<CompiledManifest, CompileError> {
    let parsed: ManifestToml = toml::from_str(source).map_err(CompileError::Toml)?;
    build(&parsed).map_err(CompileError::Invalid)
}

/// Validation only; identical checks, result discarded.
pub fn validate(source: &str) -> Result<(), CompileError> {
    compile(source).map(|_| ())
}

fn fx(field: &'static str, s: &str) -> Result<FixedStr32, ValidateError> {
    FixedStr32::new(s).ok_or_else(|| ValidateError::StringTooLong {
        field,
        value: s.to_string(),
    })
}

/// `Ok(None)` means any port is allowed (the hosted profile).
fn board_ports(board: &str) -> Result<Option<&'static [&'static str]>, ValidateError> {
    if board == BOARD_HOSTED {
        return Ok(None);
    }
    BOARD_PROFILES
        .iter()
        .find(|(name, _)| *name == board)
        .map(|(_, ports)| Some(*ports))
        .ok_or_else(|| ValidateError::UnknownBoard(board.to_string()))
}

/// Two control ticks on either profile: a sample is judged a tick at a time,
/// so any less makes a stream that misses one tick flicker to neutral.
const STREAM_STALE_MIN_MS: u64 = 200;

/// Keelson's own default base path.
const KEELSON_BASE_PATH_DEFAULT: &str = "keelson";

/// Non-empty chunks, none a verbatim (`@`) chunk, no zenoh wildcard or
/// reserved character.
fn valid_base_path(base_path: &str) -> bool {
    base_path.split('/').all(|chunk| {
        !chunk.is_empty() && !chunk.starts_with('@') && !chunk.contains(['*', '$', '?', '#'])
    })
}

fn build_keelson(m: &ManifestToml) -> Result<KeelsonEntry, ValidateError> {
    let section = m.keelson.as_ref();
    let base_path = section
        .and_then(|k| k.base_path.as_deref())
        .unwrap_or(KEELSON_BASE_PATH_DEFAULT);
    if !valid_base_path(base_path) {
        return Err(ValidateError::KeelsonBasePathInvalid {
            base_path: base_path.to_string(),
        });
    }
    let connect = match section.and_then(|k| k.connect.as_deref()) {
        None => None,
        Some(connect) => {
            let invalid = |why| ValidateError::KeelsonConnectInvalid {
                connect: connect.to_string(),
                why,
            };
            // zenoh's `<protocol>/<address>`; the address is the
            // protocol's business, checked further only where the conn
            // node dials it (build_network).
            match connect.split_once('/') {
                Some((proto, addr))
                    if !proto.is_empty()
                        && proto.bytes().all(|b| b.is_ascii_lowercase())
                        && !addr.is_empty() => {}
                _ => return Err(invalid("not a zenoh endpoint <protocol>/<address>")),
            }
            Some(FixedStr32::new(connect).ok_or_else(|| invalid("longer than 32 bytes"))?)
        }
    };
    let log_level = match section.and_then(|k| k.log_level) {
        None => LogLevel::default(),
        Some(LogLevelToml::Debug) => LogLevel::Debug,
        Some(LogLevelToml::Info) => LogLevel::Info,
        Some(LogLevelToml::Warning) => LogLevel::Warning,
        Some(LogLevelToml::Error) => LogLevel::Error,
    };
    Ok(KeelsonEntry {
        base_path: fx("keelson.base_path", base_path)?,
        connect,
        log_level,
    })
}

/// `a.b.c.d`, decimal, no leading zeros beyond a lone `0`.
fn parse_ipv4(s: &str) -> Option<[u8; 4]> {
    let mut out = [0u8; 4];
    let mut parts = s.split('.');
    for byte in &mut out {
        let part = parts.next()?;
        if part.is_empty()
            || part.len() > 3
            || (part.len() > 1 && part.starts_with('0'))
            || !part.bytes().all(|b| b.is_ascii_digit())
        {
            return None;
        }
        *byte = part.parse().ok()?;
    }
    parts.next().is_none().then_some(out)
}

/// `a.b.c.d:port`, or `a.b.c.d` with `default_port`.
fn parse_socket(s: &str, default_port: Option<u16>) -> Option<SocketV4> {
    let (ip, port) = match s.split_once(':') {
        Some((ip, port)) => {
            if !port.bytes().all(|b| b.is_ascii_digit()) {
                return None;
            }
            (ip, port.parse().ok().filter(|&p| p != 0)?)
        }
        None => (s, default_port?),
    };
    Some(SocketV4 {
        ip: parse_ipv4(ip)?,
        port,
    })
}

const NTP_PORT: u16 = 123;

fn build_network(
    m: &ManifestToml,
    connect: Option<&str>,
) -> Result<Option<NetworkEntry>, ValidateError> {
    let Some(net) = m.conn_node.network.as_ref() else {
        return Ok(None);
    };
    if m.conn_node.board == BOARD_HOSTED {
        return Err(ValidateError::NetworkOnHosted);
    }
    let invalid = |field, value: &str, why| ValidateError::NetworkInvalid {
        field,
        value: value.to_string(),
        why,
    };

    let (address, prefix_len) = net
        .address
        .split_once('/')
        .and_then(|(ip, len)| Some((parse_ipv4(ip)?, len.parse::<u8>().ok()?)))
        .ok_or_else(|| invalid("address", &net.address, "not a.b.c.d/prefix"))?;
    if !(8..=30).contains(&prefix_len) {
        return Err(invalid(
            "address",
            &net.address,
            "prefix must be 8 to 30: room for a host and a server",
        ));
    }
    let mask = u32::MAX << (32 - prefix_len);
    let subnet = |ip: [u8; 4]| u32::from_be_bytes(ip) & mask;
    let host = |ip: [u8; 4]| u32::from_be_bytes(ip) & !mask;
    if host(address) == 0 || host(address) == !mask {
        return Err(invalid(
            "address",
            &net.address,
            "the subnet's network or broadcast address",
        ));
    }
    let on_subnet = |ip: [u8; 4]| {
        subnet(ip) == subnet(address) && host(ip) != 0 && host(ip) != !mask && ip != address
    };

    let gateway = match net.gateway.as_deref() {
        None => None,
        Some(g) => {
            let ip = parse_ipv4(g).ok_or_else(|| invalid("gateway", g, "not a.b.c.d"))?;
            if !on_subnet(ip) {
                return Err(invalid(
                    "gateway",
                    g,
                    "not another host on the node's subnet",
                ));
            }
            Some(ip)
        }
    };
    // A server is reachable on the subnet, or anywhere but the node's own
    // address and subnet edges through a gateway.
    let reachable = |ip: [u8; 4]| {
        on_subnet(ip) || (gateway.is_some() && subnet(ip) != subnet(address) && ip != [0; 4])
    };

    let ntp = match net.ntp.as_deref() {
        None => None,
        Some(s) => {
            let socket = parse_socket(s, Some(NTP_PORT))
                .ok_or_else(|| invalid("ntp", s, "not a.b.c.d or a.b.c.d:port"))?;
            if !reachable(socket.ip) {
                return Err(invalid(
                    "ntp",
                    s,
                    "not on the node's subnet and no gateway leads off it",
                ));
            }
            Some(socket)
        }
    };

    // The node dials the router itself: a TCP endpoint it can reach.
    let connect = connect.ok_or(ValidateError::KeelsonConnectRequired)?;
    let router = connect
        .strip_prefix("tcp/")
        .and_then(|addr| parse_socket(addr, None))
        .ok_or_else(|| ValidateError::KeelsonConnectInvalid {
            connect: connect.to_string(),
            why: "the conn node dials tcp/<a.b.c.d>:<port> (no resolver, TCP only)",
        })?;
    if !reachable(router.ip) {
        return Err(ValidateError::KeelsonConnectInvalid {
            connect: connect.to_string(),
            why: "not on the conn node's subnet and no gateway leads off it",
        });
    }

    Ok(Some(NetworkEntry {
        address,
        prefix_len,
        gateway,
        ntp,
    }))
}

fn build(m: &ManifestToml) -> Result<CompiledManifest, ValidateError> {
    if m.manifest.schema_version != SCHEMA_VERSION {
        return Err(ValidateError::UnsupportedSchemaVersion(
            m.manifest.schema_version,
        ));
    }

    // D-029: effectors (the allocator path) and actuator_nodes (direct drive)
    // are mutually exclusive ways to declare actuation. A whole-manifest
    // structural rule, so it is checked before the per-table validation.
    if !m.effectors.is_empty() && !m.actuator_nodes.is_empty() {
        return Err(ValidateError::ActuationDoublyDeclared);
    }

    let board = m.conn_node.board.as_str();
    let allowed_ports = board_ports(board)?;

    let watchdog_ms = m.conn_node.watchdog_ms;
    if !(CONTROL_TICK_MS < watchdog_ms && watchdog_ms <= WATCHDOG_MAX_MS) {
        return Err(ValidateError::WatchdogOutOfRange(watchdog_ms));
    }
    let port_allowed = |port: &str| allowed_ports.is_none_or(|list| list.contains(&port));

    // Bus ids unique; ports on the profile; no duplicate physical port claims.
    let mut bus_ids: HashSet<&str> = HashSet::new();
    let mut ports: HashSet<&str> = HashSet::new();
    for bus in &m.buses {
        if !bus_ids.insert(&bus.id) {
            return Err(ValidateError::DuplicateBusId(bus.id.clone()));
        }
        // D-030: only the [bus.<kind>] sub-table matching `kind` may be
        // authored. Checked before node-id collection so a stray Cyphal
        // sub-table cannot masquerade as a claim.
        bus_subtable_guard(bus)?;
        // D-034, ahead of the port checks: a keelson bus names no physical
        // port, so its own errors are the ones worth reporting.
        if bus.kind == BusKindToml::Keelson {
            if board != BOARD_HOSTED {
                return Err(ValidateError::KeelsonBusNotHosted {
                    bus: bus.id.clone(),
                });
            }
            let Some(keelson) = bus.keelson.as_ref() else {
                return Err(ValidateError::KeelsonEntityMissing {
                    bus: bus.id.clone(),
                });
            };
            if keelson.entity == m.manifest.vessel_id {
                return Err(ValidateError::KeelsonEntityIsVessel {
                    bus: bus.id.clone(),
                });
            }
        }
        if !port_allowed(&bus.port) {
            return Err(ValidateError::PortNotOnProfile {
                owner: bus.id.clone(),
                port: bus.port.clone(),
                board: board.to_string(),
            });
        }
        // A keelson bus claims no physical port; several may name the same
        // placeholder ("zenoh").
        if bus.kind != BusKindToml::Keelson && !ports.insert(&bus.port) {
            return Err(ValidateError::DuplicatePort {
                port: bus.port.clone(),
            });
        }
        // D-027: direct PWM has no failsafe path that survives conn-process
        // death on the hosted profile.
        if bus.kind == BusKindToml::Pwm && board == BOARD_HOSTED {
            return Err(ValidateError::PwmBusOnHosted {
                bus: bus.id.clone(),
            });
        }
    }
    let bus_by_id: HashMap<&str, &BusToml> = m.buses.iter().map(|b| (b.id.as_str(), b)).collect();

    // Sensor and actuator ids unique.
    let mut sensor_ids: HashSet<&str> = HashSet::new();
    for sensor in &m.sensors {
        if !sensor_ids.insert(&sensor.id) {
            return Err(ValidateError::DuplicateSensorId(sensor.id.clone()));
        }
    }
    let mut actuator_ids: HashSet<&str> = HashSet::new();
    for node in &m.actuator_nodes {
        if !actuator_ids.insert(&node.id) {
            return Err(ValidateError::DuplicateActuatorId(node.id.clone()));
        }
    }
    let mut claimant_ids: HashSet<u16> = HashSet::new();
    for claimant in &m.claimants {
        if !claimant_ids.insert(claimant.id) {
            return Err(ValidateError::DuplicateClaimantId(claimant.id));
        }
    }

    // Every bus reference names a declared bus; the sub-tables match the role
    // and bus kind (D-030); pps inputs sit on the profile.
    for sensor in &m.sensors {
        let Some(bus) = bus_by_id.get(sensor.bus.as_str()) else {
            return Err(ValidateError::UnknownBus {
                owner: sensor.id.clone(),
                bus: sensor.bus.clone(),
            });
        };
        sensor_subtable_guard(sensor, bus.kind)?;
        if let Some(pps) = sensor.gnss.as_ref().map(|g| &g.pps)
            && !port_allowed(pps)
        {
            return Err(ValidateError::PortNotOnProfile {
                owner: sensor.id.clone(),
                port: pps.clone(),
                board: board.to_string(),
            });
        }
    }
    for node in &m.actuator_nodes {
        if !bus_by_id.contains_key(node.bus.as_str()) {
            return Err(ValidateError::UnknownBus {
                owner: node.id.clone(),
                bus: node.bus.clone(),
            });
        }
    }

    // role = "ais" caps at enrichment (D-014).
    for sensor in &m.sensors {
        if sensor.role == RoleToml::Ais && sensor.license == LicenseToml::InnerLoop {
            return Err(ValidateError::AisMustBeEnrichment {
                sensor: sensor.id.clone(),
            });
        }
    }

    // Network-bus rules (D-014): inner-loop promotion over nmea0183_udp needs
    // a pinned sender and a declared conn segment; anything else caps at
    // enrichment, so an explicit inner_loop declaration is an error.
    for sensor in &m.sensors {
        if sensor.license != LicenseToml::InnerLoop {
            continue;
        }
        let bus = bus_by_id[sensor.bus.as_str()];
        if bus.kind != BusKindToml::Nmea0183Udp {
            continue;
        }
        let udp = bus.nmea0183_udp.as_ref();
        if udp.and_then(|u| u.source_ip.as_ref()).is_none() {
            return Err(ValidateError::InnerLoopUdpUnpinned {
                sensor: sensor.id.clone(),
                bus: bus.id.clone(),
            });
        }
        if udp.and_then(|u| u.segment.as_deref()) != Some("conn") {
            return Err(ValidateError::InnerLoopUdpBadSegment {
                sensor: sensor.id.clone(),
                bus: bus.id.clone(),
            });
        }
    }

    // Cyphal node ids unique per bus: sensors, actuator nodes, the conn node's
    // own id on each cyphal_can bus, and Cyphal effector nodes, all together
    // (D-029). A Cyphal sub-table on a non-cyphal bus is rejected by the
    // sub-table guards above; here only cyphal_can conn/effector ids join the
    // set.
    let mut node_ids: HashSet<(&str, u16)> = HashSet::new();
    let sensor_claims = m
        .sensors
        .iter()
        .filter_map(|s| s.cyphal.as_ref().map(|c| (s.bus.as_str(), c.node_id)));
    let actuator_claims = m.actuator_nodes.iter().map(|n| (n.bus.as_str(), n.node_id));
    let conn_claims = m.buses.iter().filter_map(|b| {
        b.cyphal_can
            .as_ref()
            .and_then(|c| c.node_id)
            .map(|id| (b.id.as_str(), id))
    });
    let effector_claims = m.effectors.iter().filter_map(|e| {
        let bus = bus_by_id.get(e.bus.as_str())?;
        (bus.kind == BusKindToml::CyphalCan)
            .then_some(e.output.node_id.map(|id| (e.bus.as_str(), id)))
            .flatten()
    });
    for (bus, node_id) in sensor_claims
        .chain(actuator_claims)
        .chain(conn_claims)
        .chain(effector_claims)
    {
        if !node_ids.insert((bus, node_id)) {
            return Err(ValidateError::DuplicateNodeId {
                bus: bus.to_string(),
                node_id,
            });
        }
    }

    // Estimator lists: known sensors, licensed inner_loop, right role family.
    let sensor_by_name: HashMap<&str, (u16, &SensorToml)> = m
        .sensors
        .iter()
        .enumerate()
        .map(|(i, s)| (s.id.as_str(), (i as u16, s)))
        .collect();
    let estimator = EstimatorConfig {
        model: model_params(&m.estimator)?,
        gnss: id_list(
            "gnss",
            &m.estimator.gnss,
            &[RoleToml::Gnss],
            &sensor_by_name,
        )?,
        imu: id_list("imu", &m.estimator.imu, &[RoleToml::Imu], &sensor_by_name)?,
        heading: id_list(
            "heading",
            &m.estimator.heading,
            &[RoleToml::Heading, RoleToml::Compass],
            &sensor_by_name,
        )?,
    };

    let (stream_stale_ms, claimant_heartbeat_ms) = (
        m.supervisor.stream_stale_ms,
        m.supervisor.claimant_heartbeat_ms,
    );
    if !(STREAM_STALE_MIN_MS..=claimant_heartbeat_ms).contains(&stream_stale_ms) {
        return Err(ValidateError::StreamStaleOutOfRange {
            stream_stale_ms,
            claimant_heartbeat_ms,
        });
    }
    let supervisor = SupervisorConfig {
        claimant_heartbeat: Duration::from_millis(claimant_heartbeat_ms),
        stream_stale_after: Duration::from_millis(stream_stale_ms),
        conn_grant_default: match m.supervisor.conn_grant_default {
            ConnGrantToml::None => ConnGrantDefault::None,
            ConnGrantToml::Autonomy => ConnGrantDefault::Autonomy,
        },
        position_degraded_after: Duration::from_millis(m.supervisor.position_degraded_after_ms),
        low_voltage_v: m.supervisor.low_voltage_v,
        critical_voltage_v: m.supervisor.critical_voltage_v,
        power_stale_after: Duration::from_millis(
            m.supervisor
                .power_stale_after_ms
                .unwrap_or(POWER_STALE_AFTER_DEFAULT_MS),
        ),
        geofence: build_geofence(m.supervisor.geofence.as_ref())?,
        claimant_priorities: claimant_priorities(&m.claimants)?,
        stop_sources: stop_sources(m.rc.as_ref()),
    };

    // Blob tables and the per-sensor trust declarations.
    let mut buses: BoundedList<BusEntry, 8> = BoundedList::new();
    for bus in &m.buses {
        buses
            .push(bus_entry(bus)?)
            .map_err(|_| ValidateError::TooMany {
                what: "buses",
                max: 8,
            })?;
    }

    let mut sensors: BoundedList<SensorEntry, 16> = BoundedList::new();
    let mut sensor_configs: BoundedList<SensorConfig, 16> = BoundedList::new();
    for (i, s) in m.sensors.iter().enumerate() {
        let too_many = |_| ValidateError::TooMany {
            what: "sensors",
            max: 16,
        };
        let (entry, config) = sensor_entry(SensorId(i as u16), s)?;
        sensors.push(entry).map_err(too_many)?;
        sensor_configs.push(config).map_err(too_many)?;
    }

    let mut actuator_nodes: BoundedList<ActuatorNodeEntry, 8> = BoundedList::new();
    for (i, node) in m.actuator_nodes.iter().enumerate() {
        let entry = ActuatorNodeEntry {
            id: i as u16,
            name: fx("actuator_node.id", &node.id)?,
            node_id: node.node_id,
            bus: fx("actuator_node.bus", &node.bus)?,
            function: match node.function {
                FunctionToml::Thruster => ActuatorFunction::Thruster,
                FunctionToml::Rudder => ActuatorFunction::Rudder,
            },
            failsafe: match node.failsafe {
                FailsafeToml::ZeroThrust => ActuatorFailsafe::ZeroThrust,
                FailsafeToml::Amidships => ActuatorFailsafe::Amidships,
            },
            heartbeat_timeout_ms: node.heartbeat_timeout_ms,
        };
        actuator_nodes
            .push(entry)
            .map_err(|_| ValidateError::TooMany {
                what: "actuator_nodes",
                max: 8,
            })?;
    }

    // Effector table (D-026/D-027): bus exists and is an output kind,
    // channel unique per bus, kind resolved (or rejected), geometry/limits
    // finite and positive, pwm calibration ordered and in-window. An empty
    // table is valid and means tau-direct legacy behavior (the contract
    // convention); Cyphal-actuated vessels keep using `[[actuator_node]]`
    // without an effector table until Phase 7/9 allocation wiring lands.
    let mut effectors: BoundedList<EffectorEntry, MAX_EFFECTORS> = BoundedList::new();
    let mut effector_configs: BoundedList<EffectorConfig, MAX_EFFECTORS> = BoundedList::new();
    let mut effector_channels: HashSet<(&str, u16)> = HashSet::new();
    for (i, e) in m.effectors.iter().enumerate() {
        let Some(bus) = bus_by_id.get(e.bus.as_str()) else {
            return Err(ValidateError::UnknownBus {
                owner: e.id.clone(),
                bus: e.bus.clone(),
            });
        };
        if !matches!(
            bus.kind,
            BusKindToml::ActuatorUart
                | BusKindToml::Pwm
                | BusKindToml::CyphalCan
                | BusKindToml::Keelson
        ) {
            return Err(ValidateError::EffectorBusWrongKind {
                effector: e.id.clone(),
                bus: e.bus.clone(),
            });
        }

        let kind = effector_kind(&e.id, e)?;
        effector_finite_and_positive(&e.id, &kind)?;
        let output = effector_output(&e.id, &e.output, bus.kind)?;

        // Channel uniqueness applies to serial outputs only; a Cyphal effector
        // is addressed by subject, not channel (D-029).
        if let EffectorOutput::Serial { channel, .. } = output
            && !effector_channels.insert((e.bus.as_str(), channel))
        {
            return Err(ValidateError::DuplicateEffectorChannel {
                bus: e.bus.clone(),
                channel,
            });
        }

        let too_many = |_| ValidateError::TooMany {
            what: "effectors",
            max: MAX_EFFECTORS,
        };
        effectors
            .push(EffectorEntry {
                id: EffectorId(i as u16),
                name: fx("effector.id", &e.id)?,
                bus: fx("effector.bus", &e.bus)?,
                output,
            })
            .map_err(too_many)?;
        effector_configs
            .push(EffectorConfig {
                id: EffectorId(i as u16),
                kind,
            })
            .map_err(too_many)?;
    }

    // A cyphal_can bus that carries effectors needs the conn node's own id to
    // transmit from (D-029); the per-bus node-id uniqueness check above already
    // covered it when present.
    for bus in &m.buses {
        if bus.kind == BusKindToml::CyphalCan
            && bus.cyphal_can.as_ref().and_then(|c| c.node_id).is_none()
            && m.effectors.iter().any(|e| e.bus == bus.id)
        {
            return Err(ValidateError::BusNodeIdMissing {
                bus: bus.id.clone(),
            });
        }
    }

    // Channel contiguity, per serial output bus: channels must be exactly
    // 0..n, no gaps. Positional on the wire ($CXOUT's fields are field i for
    // channel i); graduates the hosted profile's boot check into a typed
    // compile-time error. Cyphal effectors carry no channel, so they do not
    // participate (D-029).
    let mut channels_by_bus: HashMap<&str, Vec<u16>> = HashMap::new();
    for e in &m.effectors {
        let is_serial = bus_by_id
            .get(e.bus.as_str())
            .is_some_and(|b| matches!(b.kind, BusKindToml::ActuatorUart | BusKindToml::Pwm));
        if is_serial && let Some(channel) = e.output.channel {
            channels_by_bus
                .entry(e.bus.as_str())
                .or_default()
                .push(channel);
        }
    }
    for (bus, mut channels) in channels_by_bus {
        channels.sort_unstable();
        for (expected, &channel) in channels.iter().enumerate() {
            if channel != expected as u16 {
                return Err(ValidateError::EffectorChannelGap {
                    bus: bus.to_string(),
                    expected: expected as u16,
                    found: channel,
                });
            }
        }
    }

    self_sufficiency(m, &bus_by_id)?;

    let rc = build_rc(m.rc.as_ref(), &bus_by_id, &claimant_ids)?;
    let stations = stations(m)?;
    let helm = build_helm(m)?;
    let keelson = build_keelson(m)?;
    let network = build_network(m, keelson.connect.as_ref().map(FixedStr32::as_str))?;

    Ok(CompiledManifest {
        schema_version: m.manifest.schema_version,
        vessel_id: fx("manifest.vessel_id", &m.manifest.vessel_id)?,
        keelson,
        name: fx("manifest.name", &m.manifest.name)?,
        revision: m.manifest.revision,
        conn_node: ConnNodeEntry {
            board: fx("conn_node.board", board)?,
            watchdog_ms: m.conn_node.watchdog_ms,
            self_sufficient: m.conn_node.self_sufficient,
            network,
        },
        config: VesselConfig {
            sensors: sensor_configs,
            estimator,
            supervisor,
            effectors: effector_configs,
        },
        buses,
        sensors,
        actuator_nodes,
        effectors,
        rc,
        stations,
        helm,
    })
}

fn id_list(
    list: &'static str,
    names: &[String],
    roles: &[RoleToml],
    sensor_by_name: &HashMap<&str, (u16, &SensorToml)>,
) -> Result<BoundedList<SensorId, 4>, ValidateError> {
    let mut ids: BoundedList<SensorId, 4> = BoundedList::new();
    for name in names {
        let Some((index, sensor)) = sensor_by_name.get(name.as_str()) else {
            return Err(ValidateError::UnknownEstimatorSensor {
                list,
                sensor: name.clone(),
            });
        };
        if sensor.license != LicenseToml::InnerLoop {
            return Err(ValidateError::EstimatorSensorNotInnerLoop {
                list,
                sensor: name.clone(),
            });
        }
        if !roles.contains(&sensor.role) {
            return Err(ValidateError::EstimatorSensorWrongRole {
                list,
                sensor: name.clone(),
            });
        }
        if ids.contains(&SensorId(*index)) {
            return Err(ValidateError::EstimatorSensorDuplicated {
                list,
                sensor: name.clone(),
            });
        }
        ids.push(SensorId(*index))
            .map_err(|_| ValidateError::TooMany {
                what: "estimator sensors per list",
                max: 4,
            })?;
    }
    Ok(ids)
}

/// D-025: `id` is authored directly, not compiler-assigned (see
/// `ClaimantToml`'s doc comment), so this is a straight copy plus the
/// capacity check every other blob table gets.
/// The declared stop sources (D-037). An `[rc]` table always declares its
/// kill channel as one; Keelson `safety_state` joins with its consumer.
fn stop_sources(rc: Option<&RcToml>) -> BoundedList<StopSourceConfig, MAX_STOP_SOURCES> {
    let mut sources = BoundedList::new();
    if let Some(rc) = rc {
        // One source, one slot: MAX_STOP_SOURCES has a slot per variant.
        let _ = sources.push(StopSourceConfig {
            source: StopSource::Rc,
            stop_on_silence: rc.stop_on_silence,
        });
    }
    sources
}

fn claimant_priorities(
    claimants: &[ClaimantToml],
) -> Result<BoundedList<ClaimantPriority, 8>, ValidateError> {
    let mut priorities: BoundedList<ClaimantPriority, 8> = BoundedList::new();
    for c in claimants {
        priorities
            .push(ClaimantPriority {
                id: ClaimantId(c.id),
                priority: c.priority,
            })
            .map_err(|_| ValidateError::TooMany {
                what: "claimants",
                max: 8,
            })?;
    }
    Ok(priorities)
}

/// Keelson's `{entity_id}/{source_id}`: at least two chunks of lowercase
/// letters, digits, `_`, `-` and `.`.
fn valid_caller(caller: &str) -> bool {
    caller.contains('/')
        && caller.split('/').all(|chunk| {
            !chunk.is_empty()
                && chunk
                    .bytes()
                    .all(|b| matches!(b, b'a'..=b'z' | b'0'..=b'9' | b'_' | b'-' | b'.'))
        })
}

/// The claimants that command over Keelson (D-041).
fn stations(m: &ManifestToml) -> Result<BoundedList<StationEntry, 8>, ValidateError> {
    let rc = m.rc.as_ref().and_then(|rc| rc.claimant.as_ref());
    // Coxswain's own identity, whose liveliness token is always there: a
    // claimant under it would never be lost.
    let own = format!("{}/coxswain", m.manifest.vessel_id);
    let mut callers = HashSet::new();
    let mut stations = BoundedList::new();
    // The supervisor registers these beside `AUTONOMY`, and RC.
    let mut registered = 1 + usize::from(rc.is_some());
    for c in &m.claimants {
        let err = |why| ValidateError::Claimant { id: c.id, why };
        let Some(caller) = c.caller.as_deref() else {
            if c.may_reset {
                return Err(err("may_reset needs a caller"));
            }
            continue;
        };
        if !valid_caller(caller) {
            return Err(err(
                "caller must be entity/source in lowercase letters, digits, '_', '-' and '.'",
            ));
        }
        if caller == own || caller.starts_with(&format!("{own}/")) {
            return Err(err("caller is the vessel's own"));
        }
        if !callers.insert(caller) {
            return Err(err("caller is another claimant's"));
        }
        if rc.is_some_and(|rc| rc.id == c.id) {
            return Err(err("the RC claimant cannot have a caller"));
        }
        registered += usize::from(ClaimantId(c.id) != AUTONOMY);
        let too_many = ValidateError::TooMany {
            what: "claimants",
            max: 8,
        };
        if registered > 8 {
            return Err(too_many);
        }
        stations
            .push(StationEntry {
                id: c.id,
                caller: fx("claimant.caller", caller)?,
                may_reset: c.may_reset,
            })
            .map_err(|_| too_many)?;
    }
    if !stations.is_empty() && !stations.iter().any(|s| s.may_reset) {
        return Err(ValidateError::NobodyMayReset);
    }
    if !stations.is_empty()
        && matches!(m.supervisor.conn_grant_default, ConnGrantToml::Autonomy)
        && !stations.iter().any(|s| ClaimantId(s.id) == AUTONOMY)
    {
        return Err(ValidateError::BootHolderHasNoCaller);
    }
    Ok(stations)
}

fn build_helm(m: &ManifestToml) -> Result<Option<HelmEntry>, ValidateError> {
    let Some(h) = &m.helm else { return Ok(None) };
    for (field, value) in [("max_surge_n", h.max_surge_n), ("max_yaw_nm", h.max_yaw_nm)] {
        if !(value.is_finite() && value > 0.0) {
            return Err(ValidateError::HelmMaximumNotPositive { field });
        }
    }
    Ok(Some(HelmEntry {
        max_surge_n: h.max_surge_n,
        max_yaw_nm: h.max_yaw_nm,
    }))
}

fn model_params(est: &EstimatorToml) -> Result<ModelParams, ValidateError> {
    match est.model.as_str() {
        "fossen_3dof" => {
            let Some(table) = &est.params else {
                return Err(ValidateError::ParamsShape {
                    model: "fossen_3dof",
                    detail: "params table required".to_string(),
                });
            };
            for key in table.keys() {
                if !FOSSEN_FIELDS.contains(&key.as_str())
                    && !FOSSEN_OPTIONAL_FIELDS.contains(&key.as_str())
                {
                    return Err(ValidateError::ParamsShape {
                        model: "fossen_3dof",
                        detail: format!("unexpected field {key:?}"),
                    });
                }
            }
            let number = |key: &'static str, value: &toml::Value| -> Result<f64, ValidateError> {
                match value {
                    toml::Value::Float(v) => Ok(*v),
                    toml::Value::Integer(v) => Ok(*v as f64),
                    _ => Err(ValidateError::ParamsShape {
                        model: "fossen_3dof",
                        detail: format!("field {key:?} is not a number"),
                    }),
                }
            };
            let get = |key: &'static str| -> Result<f64, ValidateError> {
                let value = table.get(key).ok_or_else(|| ValidateError::ParamsShape {
                    model: "fossen_3dof",
                    detail: format!("missing field {key:?}"),
                })?;
                number(key, value)
            };
            let optional = |key: &'static str| -> Result<f64, ValidateError> {
                table.get(key).map_or(Ok(0.0), |value| number(key, value))
            };
            let params = Fossen3DofParams {
                mass_kg: get("mass_kg")?,
                izz_kg_m2: get("izz_kg_m2")?,
                x_udot: get("x_udot")?,
                y_vdot: get("y_vdot")?,
                n_rdot: get("n_rdot")?,
                x_u: get("x_u")?,
                y_v: get("y_v")?,
                n_r: get("n_r")?,
                x_g_m: optional("x_g_m")?,
                y_rdot: optional("y_rdot")?,
                n_vdot: optional("n_vdot")?,
                y_uv: optional("y_uv")?,
                y_ur: optional("y_ur")?,
                n_uv: optional("n_uv")?,
                n_ur: optional("n_ur")?,
            };
            coxswain_model::Fossen3Dof::new(&params)
                .map_err(|e| ValidateError::ParamsRejected(format!("{e:?}")))?;
            Ok(ModelParams::Fossen3Dof(params))
        }
        // Accepted although the schema doc names only fossen_3dof: the
        // contract carries the variant, and the doc gains it in a later
        // revision.
        "constant_velocity" => {
            if est.params.is_some() {
                return Err(ValidateError::ParamsShape {
                    model: "constant_velocity",
                    detail: "takes no params table".to_string(),
                });
            }
            Ok(ModelParams::ConstantVelocity)
        }
        other => Err(ValidateError::UnknownModel(other.to_string())),
    }
}

/// Geofence checks apply when the fence is enabled: vertex count, closed
/// ring, nonzero area, simplicity. A disabled or absent fence compiles with
/// an empty ring; enabling it later is a re-commission anyway (D-013). The
/// duplicate closing vertex is dropped when compiled; TOML `[lon, lat]`
/// degrees become `GeoPoint` radians.
fn build_geofence(fence: Option<&GeofenceToml>) -> Result<GeofenceConfig, ValidateError> {
    let Some(fence) = fence else {
        return Ok(GeofenceConfig {
            enabled: false,
            action: GeofenceAction::Hold,
            ring: BoundedList::new(),
        });
    };
    let action = match fence.action {
        GeofenceActionToml::Hold => GeofenceAction::Hold,
        GeofenceActionToml::Return => GeofenceAction::Return,
        GeofenceActionToml::ZeroThrust => GeofenceAction::ZeroThrust,
    };
    if !fence.enabled {
        return Ok(GeofenceConfig {
            enabled: false,
            action,
            ring: BoundedList::new(),
        });
    }

    let polygon = &fence.polygon;
    if polygon.len() < 4 {
        return Err(ValidateError::GeofenceTooFewVertices { got: polygon.len() });
    }
    if polygon.first() != polygon.last() {
        return Err(ValidateError::GeofenceNotClosed);
    }
    let ring = &polygon[..polygon.len() - 1];
    if shoelace_area(ring) == 0.0 {
        return Err(ValidateError::GeofenceDegenerate);
    }
    if self_intersects(ring) {
        return Err(ValidateError::GeofenceSelfIntersecting);
    }

    let mut compiled: BoundedList<GeoPoint, 32> = BoundedList::new();
    for [lon_deg, lat_deg] in ring {
        compiled
            .push(GeoPoint {
                lat_rad: lat_deg.to_radians(),
                lon_rad: lon_deg.to_radians(),
            })
            .map_err(|_| ValidateError::TooMany {
                what: "geofence ring vertices",
                max: 32,
            })?;
    }
    Ok(GeofenceConfig {
        enabled: true,
        action,
        ring: compiled,
    })
}

/// Twice the signed area; zero means a degenerate (collinear or retraced)
/// ring. Exact zero suffices: near-zero collinear garbage falls to the
/// self-intersection check via its collinear-overlap cases.
fn shoelace_area(ring: &[[f64; 2]]) -> f64 {
    let mut sum = 0.0;
    for (i, a) in ring.iter().enumerate() {
        let b = &ring[(i + 1) % ring.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    sum
}

/// O(n^2) pairwise segment test over the ring's edges, adjacent edges
/// excepted. Any touching between non-adjacent edges counts as an
/// intersection: a simple ring has none.
fn self_intersects(ring: &[[f64; 2]]) -> bool {
    let n = ring.len();
    for i in 0..n {
        for j in (i + 1)..n {
            let adjacent = j == i + 1 || (i == 0 && j == n - 1);
            if adjacent {
                continue;
            }
            if segments_intersect(ring[i], ring[(i + 1) % n], ring[j], ring[(j + 1) % n]) {
                return true;
            }
        }
    }
    false
}

/// Cross product of (b - a) x (c - a): which side of a->b the point c lies on.
fn cross(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn on_segment(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    c[0] >= a[0].min(b[0])
        && c[0] <= a[0].max(b[0])
        && c[1] >= a[1].min(b[1])
        && c[1] <= a[1].max(b[1])
}

/// Segment intersection including collinear touching (CLRS 33.1).
fn segments_intersect(p1: [f64; 2], p2: [f64; 2], p3: [f64; 2], p4: [f64; 2]) -> bool {
    let d1 = cross(p3, p4, p1);
    let d2 = cross(p3, p4, p2);
    let d3 = cross(p1, p2, p3);
    let d4 = cross(p1, p2, p4);
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return true;
    }
    (d1 == 0.0 && on_segment(p3, p4, p1))
        || (d2 == 0.0 && on_segment(p3, p4, p2))
        || (d3 == 0.0 && on_segment(p1, p2, p3))
        || (d4 == 0.0 && on_segment(p1, p2, p4))
}

/// The `[bus.<kind>]` sub-table a bus kind uses (D-030), `None` for kinds that
/// gate no fields (`spi`, `i2c`, `pwm`).
fn bus_subtable(kind: BusKindToml) -> Option<&'static str> {
    match kind {
        BusKindToml::CyphalCan => Some("cyphal_can"),
        BusKindToml::Nmea2000Can => Some("nmea2000_can"),
        BusKindToml::Nmea0183Uart => Some("nmea0183_uart"),
        BusKindToml::Nmea0183Udp => Some("nmea0183_udp"),
        BusKindToml::Uart => Some("uart"),
        BusKindToml::ActuatorUart => Some("actuator_uart"),
        BusKindToml::CrsfUart => Some("crsf_uart"),
        BusKindToml::Keelson => Some("keelson"),
        BusKindToml::Spi | BusKindToml::I2c | BusKindToml::Pwm => None,
    }
}

/// D-030: a bus authors only the `[bus.<kind>]` sub-table matching its `kind`.
/// Any other populated sub-table is a placement error.
fn bus_subtable_guard(bus: &BusToml) -> Result<(), ValidateError> {
    let expected = bus_subtable(bus.kind);
    for (sub, present) in [
        ("cyphal_can", bus.cyphal_can.is_some()),
        ("nmea2000_can", bus.nmea2000_can.is_some()),
        ("nmea0183_uart", bus.nmea0183_uart.is_some()),
        ("nmea0183_udp", bus.nmea0183_udp.is_some()),
        ("uart", bus.uart.is_some()),
        ("actuator_uart", bus.actuator_uart.is_some()),
        ("crsf_uart", bus.crsf_uart.is_some()),
        ("keelson", bus.keelson.is_some()),
    ] {
        if present && expected != Some(sub) {
            return Err(ValidateError::BusSubtableUnexpected {
                bus: bus.id.clone(),
                sub,
            });
        }
    }
    Ok(())
}

fn bus_entry(bus: &BusToml) -> Result<BusEntry, ValidateError> {
    let node_id = match bus.cyphal_can.as_ref().and_then(|c| c.node_id) {
        None => None,
        Some(id) => {
            cyphal_id(&bus.id, "node_id", id, NODE_ID_MAX as u16)?;
            Some(id)
        }
    };
    let source_ip = match bus.nmea0183_udp.as_ref().and_then(|u| u.source_ip.as_ref()) {
        None => None,
        Some(ip) => Some(
            ip.parse::<std::net::Ipv4Addr>()
                .map_err(|_| ValidateError::BadSourceIp {
                    bus: bus.id.clone(),
                    ip: ip.clone(),
                })?
                .octets(),
        ),
    };
    // Only the sub-table matching `kind` is populated (bus_subtable_guard), so
    // at most one of these arms yields a value.
    let bitrate = bus
        .cyphal_can
        .as_ref()
        .and_then(|c| c.bitrate)
        .or_else(|| bus.nmea2000_can.as_ref().and_then(|c| c.bitrate));
    let baud = bus
        .nmea0183_uart
        .as_ref()
        .and_then(|u| u.baud)
        .or_else(|| bus.uart.as_ref().and_then(|u| u.baud))
        .or_else(|| bus.actuator_uart.as_ref().and_then(|u| u.baud))
        .or_else(|| bus.crsf_uart.as_ref().and_then(|u| u.baud));
    let checksum = bus
        .nmea0183_uart
        .as_ref()
        .and_then(|u| u.checksum)
        .or_else(|| bus.nmea0183_udp.as_ref().and_then(|u| u.checksum));
    let listen_port = bus.nmea0183_udp.as_ref().and_then(|u| u.listen_port);
    let segment = bus.nmea0183_udp.as_ref().and_then(|u| u.segment.as_ref());
    let listen_only = bus.nmea2000_can.as_ref().is_some_and(|c| c.mode.is_some());
    Ok(BusEntry {
        id: fx("bus.id", &bus.id)?,
        kind: match bus.kind {
            BusKindToml::CyphalCan => BusKind::CyphalCan,
            BusKindToml::Nmea2000Can => BusKind::Nmea2000Can,
            BusKindToml::Nmea0183Uart => BusKind::Nmea0183Uart,
            BusKindToml::Nmea0183Udp => BusKind::Nmea0183Udp,
            BusKindToml::Spi => BusKind::Spi,
            BusKindToml::I2c => BusKind::I2c,
            BusKindToml::Uart => BusKind::Uart,
            BusKindToml::ActuatorUart => BusKind::ActuatorUart,
            BusKindToml::Pwm => BusKind::Pwm,
            BusKindToml::CrsfUart => BusKind::CrsfUart,
            BusKindToml::Keelson => BusKind::Keelson,
        },
        port: fx("bus.port", &bus.port)?,
        rate: bitrate
            .or(baud)
            .unwrap_or(if bus.kind == BusKindToml::CrsfUart {
                CRSF_BAUD_DEFAULT
            } else {
                0
            }),
        listen_port: listen_port.unwrap_or(0),
        source_ip,
        segment: match segment {
            Some(s) => fx("bus.segment", s)?,
            None => FixedStr32::empty(),
        },
        checksum: match checksum {
            Some(ChecksumToml::Optional) => ChecksumMode::Optional,
            // Strict by default; permissiveness is a declared quirk.
            Some(ChecksumToml::Required) | None => ChecksumMode::Required,
        },
        listen_only,
        node_id,
        entity: match bus.keelson.as_ref() {
            Some(k) => fx("bus.keelson.entity", &k.entity)?,
            None => FixedStr32::empty(),
        },
    })
}

/// Whether a bus's path runs through something that can sit above the conn
/// node (D-034): evaluated per bus from kind, segment, and pinning. A
/// `keelson` bus always does; `nmea0183_udp` does unless it is pinned on the
/// conn segment (D-014); every other kind terminates at the conn node.
fn bus_is_external(bus: &BusToml) -> bool {
    match bus.kind {
        BusKindToml::Keelson => true,
        BusKindToml::Nmea0183Udp => {
            let udp = bus.nmea0183_udp.as_ref();
            let pinned = udp.is_some_and(|u| u.source_ip.is_some());
            let conn = udp.and_then(|u| u.segment.as_deref()) == Some("conn");
            !(pinned && conn)
        }
        _ => false,
    }
}

/// D-034: `[conn_node] self_sufficient` must equal "no inner_loop sensor and
/// no effector on an external bus", exactly. Enrichment sensors do not count.
/// Unknown bus references are reported by the table checks, not here.
fn self_sufficiency(
    m: &ManifestToml,
    bus_by_id: &HashMap<&str, &BusToml>,
) -> Result<(), ValidateError> {
    let external = |bus_id: &str| bus_by_id.get(bus_id).is_some_and(|b| bus_is_external(b));
    let culprit = m
        .sensors
        .iter()
        .filter(|s| s.license == LicenseToml::InnerLoop && external(&s.bus))
        .map(|s| (&s.id, &s.bus))
        .chain(
            m.effectors
                .iter()
                .filter(|e| external(&e.bus))
                .map(|e| (&e.id, &e.bus)),
        )
        .next();
    match (m.conn_node.self_sufficient, culprit) {
        (true, Some((id, bus))) => Err(ValidateError::SelfSufficiencyViolated {
            culprit: id.clone(),
            bus: bus.clone(),
        }),
        (false, None) => Err(ValidateError::SelfSufficiencyUnderclaimed),
        _ => Ok(()),
    }
}

/// A Cyphal node id or subject id must fit its wire range (D-029). The
/// constants come from coxswain-cyphal, the single source of truth for the
/// transport limits.
fn cyphal_id(owner: &str, field: &'static str, value: u16, max: u16) -> Result<(), ValidateError> {
    if value > max {
        return Err(ValidateError::CyphalIdRange {
            owner: owner.to_string(),
            field,
            value,
            max,
        });
    }
    Ok(())
}

fn role(r: RoleToml) -> SensorRole {
    match r {
        RoleToml::Gnss => SensorRole::Gnss,
        RoleToml::Imu => SensorRole::Imu,
        RoleToml::Compass => SensorRole::Compass,
        RoleToml::Heading => SensorRole::Heading,
        RoleToml::Wind => SensorRole::Wind,
        RoleToml::Depth => SensorRole::Depth,
        RoleToml::Ais => SensorRole::Ais,
        RoleToml::Power => SensorRole::Power,
        RoleToml::ActuatorFeedback => SensorRole::ActuatorFeedback,
    }
}

/// The `[sensor.<role>]` role-physics sub-table a role uses (D-030), `None`
/// for roles that gate no physics fields.
fn sensor_role_subtable(role: RoleToml) -> Option<&'static str> {
    match role {
        RoleToml::Gnss => Some("gnss"),
        RoleToml::Imu => Some("imu"),
        RoleToml::Compass => Some("compass"),
        _ => None,
    }
}

/// The `[sensor.<transport>]` quirk sub-table a bus kind selects (D-030),
/// `None` for bus kinds that carry no transport quirks.
fn sensor_transport_subtable(kind: BusKindToml) -> Option<&'static str> {
    match kind {
        BusKindToml::Nmea0183Uart | BusKindToml::Nmea0183Udp => Some("nmea0183"),
        BusKindToml::Nmea2000Can => Some("nmea2000"),
        BusKindToml::CyphalCan => Some("cyphal"),
        _ => None,
    }
}

/// D-030: a sensor authors only the role-physics sub-table matching its `role`
/// and the transport sub-table its bus kind selects. Any other populated
/// sub-table is a placement error.
fn sensor_subtable_guard(s: &SensorToml, bus_kind: BusKindToml) -> Result<(), ValidateError> {
    let unexpected = |sub: &'static str| ValidateError::SensorSubtableUnexpected {
        sensor: s.id.clone(),
        sub,
    };
    let role_expected = sensor_role_subtable(s.role);
    for (sub, present) in [
        ("gnss", s.gnss.is_some()),
        ("imu", s.imu.is_some()),
        ("compass", s.compass.is_some()),
    ] {
        if present && role_expected != Some(sub) {
            return Err(unexpected(sub));
        }
    }
    let transport_expected = sensor_transport_subtable(bus_kind);
    for (sub, present) in [
        ("cyphal", s.cyphal.is_some()),
        ("nmea0183", s.nmea0183.is_some()),
        ("nmea2000", s.nmea2000.is_some()),
    ] {
        if present && transport_expected != Some(sub) {
            return Err(unexpected(sub));
        }
    }
    Ok(())
}

fn sensor_entry(
    id: SensorId,
    s: &SensorToml,
) -> Result<(SensorEntry, SensorConfig), ValidateError> {
    let nmea0183 = match &s.nmea0183 {
        None => None,
        Some(q) => {
            let mut talkers: BoundedList<FixedStr32, 4> = BoundedList::new();
            for t in &q.talkers {
                talkers
                    .push(fx("sensor.nmea0183.talkers", t)?)
                    .map_err(|_| ValidateError::TooMany {
                        what: "nmea0183 talkers",
                        max: 4,
                    })?;
            }
            let mut sentences: BoundedList<FixedStr32, 8> = BoundedList::new();
            for sentence in &q.sentences {
                sentences
                    .push(fx("sensor.nmea0183.sentences", sentence)?)
                    .map_err(|_| ValidateError::TooMany {
                        what: "nmea0183 sentences",
                        max: 8,
                    })?;
            }
            Some(Nmea0183Quirks { talkers, sentences })
        }
    };
    let nmea2000 = match &s.nmea2000 {
        None => None,
        Some(q) => {
            let mut pgns: BoundedList<u32, 8> = BoundedList::new();
            for pgn in &q.pgns {
                pgns.push(*pgn).map_err(|_| ValidateError::TooMany {
                    what: "nmea2000 pgns",
                    max: 8,
                })?;
            }
            Some(Nmea2000Quirks {
                pgns,
                sources: match &q.sources {
                    Some(sources) => fx("sensor.nmea2000.sources", sources)?,
                    None => FixedStr32::empty(),
                },
            })
        }
    };

    // Staleness bound: the 0183 quirk table's max_age_ms where present, else
    // the per-role default from the constants block above.
    let default_ms = match s.role {
        RoleToml::Gnss => MAX_AGE_GNSS_MS,
        RoleToml::Heading | RoleToml::Compass => MAX_AGE_HEADING_MS,
        RoleToml::Imu => MAX_AGE_IMU_MS,
        _ => MAX_AGE_OTHER_MS,
    };
    let max_age_ms = s
        .nmea0183
        .as_ref()
        .and_then(|q| q.max_age_ms)
        .unwrap_or(default_ms);

    let license = match s.license {
        LicenseToml::InnerLoop => License::InnerLoop,
        LicenseToml::Enrichment => License::Enrichment,
    };

    let subject = match s.cyphal.as_ref().and_then(|c| c.subject) {
        None => None,
        Some(id) => {
            cyphal_id(&s.id, "subject", id, SUBJECT_ID_MAX)?;
            Some(id)
        }
    };
    let entry = SensorEntry {
        id,
        name: fx("sensor.id", &s.id)?,
        role: role(s.role),
        driver: fx("sensor.driver", &s.driver)?,
        bus: fx("sensor.bus", &s.bus)?,
        license,
        node_id: s.cyphal.as_ref().map(|c| c.node_id),
        subject,
        pps: match s.gnss.as_ref() {
            Some(g) => fx("sensor.gnss.pps", &g.pps)?,
            None => FixedStr32::empty(),
        },
        lever_arm_m: s.pos.unwrap_or([0.0; 3]),
        orientation: match s.imu.as_ref() {
            Some(i) => fx("sensor.imu.orientation", &i.orientation)?,
            None => FixedStr32::empty(),
        },
        declination_source: match s.compass.as_ref() {
            Some(c) => fx("sensor.compass.declination_source", &c.declination_source)?,
            None => FixedStr32::empty(),
        },
        declination_deg: s
            .compass
            .as_ref()
            .and_then(|c| c.declination_deg)
            .unwrap_or(0.0),
        nmea0183,
        nmea2000,
    };
    let config = SensorConfig {
        id,
        role: role(s.role),
        license,
        max_age: Duration::from_millis(max_age_ms),
        // z dropped (D-031); the estimator stays 3-DOF planar.
        lever_arm_m: [entry.lever_arm_m[0], entry.lever_arm_m[1]],
    };
    Ok((entry, config))
}

/// Resolves `effector.kind` and its `[effector.<kind>]` geometry sub-table
/// (D-030). "azimuth" and "sail" are schema-visible but rejected until
/// implemented (D-026); any other unrecognized string is the ordinary
/// unknown-kind error, the same pattern as `model_params`'s `UnknownModel`.
/// The kind's own geometry sub-table is required and the other kind's must be
/// absent; the sub-table's fields are non-optional, so serde has already
/// enforced them and their `pos` arity at parse time.
fn effector_kind(id: &str, e: &EffectorToml) -> Result<EffectorKind, ValidateError> {
    let missing = |sub: &'static str| ValidateError::EffectorFieldMissing {
        effector: id.to_string(),
        field: sub,
    };
    let unexpected = |sub: &'static str| ValidateError::EffectorSubtableUnexpected {
        effector: id.to_string(),
        sub,
    };
    match e.kind.as_str() {
        "fixed_thruster" => {
            if e.rudder.is_some() {
                return Err(unexpected("rudder"));
            }
            let g = e
                .fixed_thruster
                .as_ref()
                .ok_or_else(|| missing("fixed_thruster"))?;
            Ok(EffectorKind::FixedThruster {
                pos_x_m: g.pos[0],
                pos_y_m: g.pos[1],
                azimuth_rad: g.azimuth_rad,
                max_thrust_fwd_n: g.max_thrust_fwd_n,
                max_thrust_rev_n: g.max_thrust_rev_n,
            })
        }
        "rudder" => {
            if e.fixed_thruster.is_some() {
                return Err(unexpected("fixed_thruster"));
            }
            let g = e.rudder.as_ref().ok_or_else(|| missing("rudder"))?;
            Ok(EffectorKind::Rudder {
                pos_x_m: g.pos[0],
                side_force_n_per_rad_mps2: g.side_force_n_per_rad_mps2,
                max_angle_rad: g.max_angle_rad,
                min_effective_speed_mps: g.min_effective_speed_mps,
            })
        }
        "azimuth" => Err(ValidateError::EffectorKindNotImplemented {
            effector: id.to_string(),
            kind: "azimuth",
        }),
        "sail" => Err(ValidateError::EffectorKindNotImplemented {
            effector: id.to_string(),
            kind: "sail",
        }),
        other => Err(ValidateError::UnknownEffectorKind(other.to_string())),
    }
}

/// Resolves an effector's output wiring by its bus kind (D-029), reading the
/// `[effector.output]` sub-table (D-030): the serial arm
/// (`actuator_uart`/`pwm`) takes `channel` + `[effector.output.pwm]`, the
/// Cyphal arm (`cyphal_can`) takes `node_id` + the two subjects +
/// `report_tolerance`. Each arm requires its own fields and rejects the other
/// arm's. Called only for the output bus kinds; a non-output bus is rejected
/// before this.
fn effector_output(
    id: &str,
    o: &EffectorOutputToml,
    bus_kind: BusKindToml,
) -> Result<EffectorOutput, ValidateError> {
    let missing = |field: &'static str| ValidateError::EffectorFieldMissing {
        effector: id.to_string(),
        field,
    };
    let unexpected = |field: &'static str| ValidateError::EffectorFieldUnexpected {
        effector: id.to_string(),
        field,
    };
    match bus_kind {
        BusKindToml::ActuatorUart | BusKindToml::Pwm => {
            for (field, present) in [
                ("node_id", o.node_id.is_some()),
                ("command_subject", o.command_subject.is_some()),
                ("feedback_subject", o.feedback_subject.is_some()),
                ("report_tolerance", o.report_tolerance.is_some()),
            ] {
                if present {
                    return Err(unexpected(field));
                }
            }
            let channel = o.channel.ok_or_else(|| missing("channel"))?;
            let pwm = pwm_calibration(id, o.pwm.as_ref().ok_or_else(|| missing("pwm"))?)?;
            Ok(EffectorOutput::Serial { channel, pwm })
        }
        BusKindToml::CyphalCan => {
            for (field, present) in [("channel", o.channel.is_some()), ("pwm", o.pwm.is_some())] {
                if present {
                    return Err(unexpected(field));
                }
            }
            let node_id = o.node_id.ok_or_else(|| missing("node_id"))?;
            let command_subject = o
                .command_subject
                .ok_or_else(|| missing("command_subject"))?;
            let feedback_subject = o
                .feedback_subject
                .ok_or_else(|| missing("feedback_subject"))?;
            let report_tolerance = o
                .report_tolerance
                .ok_or_else(|| missing("report_tolerance"))?;
            cyphal_id(id, "node_id", node_id, NODE_ID_MAX as u16)?;
            cyphal_id(id, "command_subject", command_subject, SUBJECT_ID_MAX)?;
            cyphal_id(id, "feedback_subject", feedback_subject, SUBJECT_ID_MAX)?;
            if !(report_tolerance.is_finite() && report_tolerance > 0.0) {
                return Err(ValidateError::EffectorToleranceNotPositive {
                    effector: id.to_string(),
                });
            }
            Ok(EffectorOutput::Cyphal {
                node_id,
                command_subject,
                feedback_subject,
                report_tolerance,
            })
        }
        // D-034: the effector's name is the source id; nothing to wire.
        BusKindToml::Keelson => {
            for (field, present) in [
                ("channel", o.channel.is_some()),
                ("pwm", o.pwm.is_some()),
                ("node_id", o.node_id.is_some()),
                ("command_subject", o.command_subject.is_some()),
                ("feedback_subject", o.feedback_subject.is_some()),
                ("report_tolerance", o.report_tolerance.is_some()),
            ] {
                if present {
                    return Err(unexpected(field));
                }
            }
            Ok(EffectorOutput::Keelson)
        }
        _ => unreachable!("effector_output called only for output bus kinds"),
    }
}

/// Mirrors `coxswain_allocation::ConfigError`'s conditions exactly, so a bad
/// effector table fails at compile time rather than at the allocator's boot
/// self-test.
fn effector_finite_and_positive(id: &str, kind: &EffectorKind) -> Result<(), ValidateError> {
    let non_finite = || ValidateError::EffectorNonFinite {
        effector: id.to_string(),
    };
    let non_positive = || ValidateError::EffectorNonPositiveLimit {
        effector: id.to_string(),
    };
    match *kind {
        EffectorKind::FixedThruster {
            pos_x_m,
            pos_y_m,
            azimuth_rad,
            max_thrust_fwd_n,
            max_thrust_rev_n,
        } => {
            if ![
                pos_x_m,
                pos_y_m,
                azimuth_rad,
                max_thrust_fwd_n,
                max_thrust_rev_n,
            ]
            .iter()
            .all(|v| v.is_finite())
            {
                return Err(non_finite());
            }
            if !(max_thrust_fwd_n > 0.0 && max_thrust_rev_n > 0.0) {
                return Err(non_positive());
            }
        }
        EffectorKind::Rudder {
            pos_x_m,
            side_force_n_per_rad_mps2,
            max_angle_rad,
            min_effective_speed_mps,
        } => {
            if ![
                pos_x_m,
                side_force_n_per_rad_mps2,
                max_angle_rad,
                min_effective_speed_mps,
            ]
            .iter()
            .all(|v| v.is_finite())
            {
                return Err(non_finite());
            }
            // min_effective_speed_mps is a divisor floor in the allocator:
            // strictly positive, not merely non-negative.
            if !(side_force_n_per_rad_mps2 > 0.0
                && max_angle_rad > 0.0
                && min_effective_speed_mps > 0.0)
            {
                return Err(non_positive());
            }
        }
    }
    Ok(())
}

/// `[effector.pwm]`: strict ordering and the 500..=2500 us plausibility
/// window (D-027).
fn pwm_calibration(id: &str, p: &PwmCalibrationToml) -> Result<PwmCalibration, ValidateError> {
    for (field, us) in [
        ("us_min", p.us_min),
        ("us_center", p.us_center),
        ("us_max", p.us_max),
    ] {
        if !(PWM_US_MIN..=PWM_US_MAX).contains(&us) {
            return Err(ValidateError::EffectorCalibrationRange {
                effector: id.to_string(),
                field,
                us,
            });
        }
    }
    if !(p.us_min < p.us_center && p.us_center < p.us_max) {
        return Err(ValidateError::EffectorCalibrationOrder {
            effector: id.to_string(),
        });
    }
    Ok(PwmCalibration {
        us_min: p.us_min,
        us_center: p.us_center,
        us_max: p.us_max,
        reversed: p.reversed,
    })
}

/// Compiles `[rc]` (D-025, D-037): the vessel's RC hand controller, absent
/// when the manifest declares none (`[rc]` is optional and, being a single
/// TOML table rather than an array-of-tables, at most one by construction).
/// `bus` must reference a declared `crsf_uart` bus; the channel fields in
/// use must be distinct and each below CRSF's channel count; `switch_low_us`
/// must be strictly below `switch_high_us`. With `[rc.claimant]`, its `id`
/// must name a declared `[[claimant]]` and both force/moment maxima must be
/// strictly positive and finite.
fn build_rc(
    rc: Option<&RcToml>,
    bus_by_id: &HashMap<&str, &BusToml>,
    claimant_ids: &HashSet<u16>,
) -> Result<Option<RcEntry>, ValidateError> {
    let Some(rc) = rc else {
        return Ok(None);
    };
    let Some(bus) = bus_by_id.get(rc.bus.as_str()) else {
        return Err(ValidateError::UnknownBus {
            owner: "rc".to_string(),
            bus: rc.bus.clone(),
        });
    };
    if bus.kind != BusKindToml::CrsfUart {
        return Err(ValidateError::RcBusWrongKind {
            bus: rc.bus.clone(),
        });
    }

    if let Some(c) = &rc.claimant {
        // The RC's priority lives in [[claimant]], keyed by this id (D-025).
        // An id with no entry there is not priority 0 by intent, it is an
        // authoring slip: the RC would silently lose preemption to whatever
        // outranks 0.
        if !claimant_ids.contains(&c.id) {
            return Err(ValidateError::RcClaimantUnknown { claimant: c.id });
        }
    }

    let mut channels = vec![rc.kill_channel];
    if let Some(c) = &rc.claimant {
        channels.extend([c.takeover_channel, c.surge_channel, c.yaw_channel]);
    }
    for &channel in &channels {
        if channel >= RC_CHANNEL_COUNT {
            return Err(ValidateError::RcChannelOutOfRange { channel });
        }
    }
    let mut seen: HashSet<u16> = HashSet::new();
    for &channel in &channels {
        if !seen.insert(channel) {
            return Err(ValidateError::RcDuplicateChannel { channel });
        }
    }

    if !(rc.switch_low_us < rc.switch_high_us) {
        return Err(ValidateError::RcSwitchBoundsInverted);
    }

    let claimant = match &rc.claimant {
        None => None,
        Some(c) => {
            for (field, value) in [("max_surge_n", c.max_surge_n), ("max_yaw_nm", c.max_yaw_nm)] {
                if !(value.is_finite() && value > 0.0) {
                    return Err(ValidateError::RcMaximumNotPositive { field });
                }
            }
            Some(RcClaimantEntry {
                id: c.id,
                takeover_channel: c.takeover_channel,
                surge_channel: c.surge_channel,
                yaw_channel: c.yaw_channel,
                stick_deadband_us: c.stick_deadband_us,
                max_surge_n: c.max_surge_n,
                max_yaw_nm: c.max_yaw_nm,
            })
        }
    };

    Ok(Some(RcEntry {
        bus: fx("rc.bus", &rc.bus)?,
        kill_channel: rc.kill_channel,
        switch_low_us: rc.switch_low_us,
        switch_high_us: rc.switch_high_us,
        claimant,
    }))
}
