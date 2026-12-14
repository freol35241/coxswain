//! The vessel config the manifest compiles onto (D-022). Estimator and
//! supervisor consume this and never TOML.

use core::time::Duration;

use crate::bounded::BoundedList;
use crate::conn::ClaimantId;
use crate::effector::{EffectorConfig, MAX_EFFECTORS};
use crate::geo::GeoPoint;

/// Declared trust level of a sensor. `InnerLoop` may be fused and participates
/// in failsafe logic; `Enrichment` is pass-through to Keelson only.
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum License {
    InnerLoop,
    Enrichment,
}

#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SensorRole {
    Gnss,
    Imu,
    Compass,
    Heading,
    Wind,
    Depth,
    Ais,
    Power,
    ActuatorFeedback,
}

/// Integer sensor identity, same rationale as `ClaimantId`; the manifest
/// compiler assigns ids from the TOML string ids.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorId(pub u16);

/// Per-sensor trust declaration. Staleness semantics (`max_age`) are
/// provisional per D-022 and firm up with the estimator.
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorConfig {
    pub id: SensorId,
    pub role: SensorRole,
    pub license: License,
    pub max_age: Duration,
    /// Body-frame planar offset from the model reference point, `[x, y]`
    /// (D-031); `z` is dropped, honest to the 3-DOF planar model.
    pub lever_arm_m: [f64; 2],
}

// Dead-tail filler for BoundedList only; the values carry no meaning. Kept a
// manual impl so License and SensorRole themselves get no Default.
impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            id: SensorId(0),
            role: SensorRole::Gnss,
            license: License::Enrichment,
            max_age: Duration::ZERO,
            lever_arm_m: [0.0, 0.0],
        }
    }
}

/// Mirrors docs/manifest-schema.md [estimator.params]. SNAME convention,
/// body origin midship. The last seven are D-042's: zero is the model
/// without them, so `..Default::default()` reads as "not identified".
#[derive(Copy, Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Fossen3DofParams {
    pub mass_kg: f64,
    /// About the origin, midship: with `x_g_m` off zero, it includes
    /// `mass_kg * x_g_m^2`.
    pub izz_kg_m2: f64,
    pub x_udot: f64,
    pub y_vdot: f64,
    pub n_rdot: f64,
    /// Linear damping at rest.
    pub x_u: f64,
    pub y_v: f64,
    pub n_r: f64,
    /// Centre of gravity ahead of the origin, metres.
    pub x_g_m: f64,
    /// Sway-yaw added mass. The model couples by their mean: an ideal fluid
    /// makes them equal (D-042).
    pub y_rdot: f64,
    pub n_vdot: f64,
    /// Sway-yaw damping per m/s of surge ahead: the hull's lift, less the
    /// added-mass Coriolis part the model already carries (D-042).
    pub y_uv: f64,
    pub y_ur: f64,
    pub n_uv: f64,
    pub n_ur: f64,
}

/// Discriminant mirrors `estimator.model`; opaque versioned params per D-018.
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ModelParams {
    Fossen3Dof(Fossen3DofParams),
    /// Constant-velocity process model, no coefficients. The system
    /// identification campaign is parked, so this fallback must stay
    /// selectable per vessel.
    ConstantVelocity,
}

/// Which model and which promoted sensors. The heading list is fusion
/// priority order, provisional (schema open question 1).
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EstimatorConfig {
    pub model: ModelParams,
    pub gnss: BoundedList<SensorId, 4>,
    pub imu: BoundedList<SensorId, 4>,
    pub heading: BoundedList<SensorId, 4>,
}

#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum GeofenceAction {
    Hold,
    Return,
    ZeroThrust,
}

/// Closed-ring validity is the manifest compiler's check, not enforced here.
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GeofenceConfig {
    pub enabled: bool,
    pub action: GeofenceAction,
    pub ring: BoundedList<GeoPoint, 32>,
}

#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ConnGrantDefault {
    None,
    Autonomy,
}

/// Per-claimant conn preemption priority (D-025): higher wins. A request
/// from a registered claimant preempts the current holder only if its
/// priority is strictly greater; a claimant absent from this list is
/// priority 0. The supervisor compares the integer only and never special-
/// cases which claimant it belongs to.
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ClaimantPriority {
    pub id: ClaimantId,
    pub priority: u8,
}

// Dead-tail filler for BoundedList only, as for SensorConfig.
impl Default for ClaimantPriority {
    fn default() -> Self {
        Self {
            id: ClaimantId(0),
            priority: 0,
        }
    }
}

/// A source the supervisor accepts a stop from (D-037). A stop is not a
/// claim: it disarms whoever holds the conn and refuses arming while engaged.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum StopSource {
    /// The RC kill channel, conn-terminated.
    #[default]
    Rc,
    /// An emergency stop from above the conn node, through an external
    /// interface (D-041). Never declared: it reports when there is a stop,
    /// so it has no silence to judge.
    External,
}

/// A declared stop source. `stop_on_silence` decides whether the source
/// going silent stops the vessel or only raises a health warning; it is
/// declared, never defaulted (D-037).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StopSourceConfig {
    pub source: StopSource,
    pub stop_on_silence: bool,
}

/// One slot per `StopSource` variant.
pub const MAX_STOP_SOURCES: usize = 2;

/// Vessel-specific constants of the failsafe matrix; the matrix itself is
/// firmware logic.
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SupervisorConfig {
    pub claimant_heartbeat: Duration,
    /// When a connected stream's silence turns its axis neutral (D-041). At
    /// most `claimant_heartbeat`, at which its owner is lost; the manifest
    /// compiler checks.
    pub stream_stale_after: Duration,
    pub conn_grant_default: ConnGrantDefault,
    pub position_degraded_after: Duration,
    pub low_voltage_v: f64,
    pub critical_voltage_v: f64,
    /// How long a power report may go silent before the supervisor treats
    /// telemetry as stale (report-only, see `Directive::power_stale`);
    /// judged from the first report ever seen, not from boot.
    pub power_stale_after: Duration,
    pub geofence: GeofenceConfig,
    /// Capacity mirrors `coxswain_supervisor::MAX_CLAIMANTS`; the contract
    /// crate does not depend on the supervisor crate, so the two are kept in
    /// sync by convention, not by a shared constant.
    pub claimant_priorities: BoundedList<ClaimantPriority, 8>,
    /// Declared stop sources (D-037). Silence is judged against
    /// `claimant_heartbeat`, the window that already says a link is gone.
    pub stop_sources: BoundedList<StopSourceConfig, MAX_STOP_SOURCES>,
}

#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct VesselConfig {
    pub sensors: BoundedList<SensorConfig, 16>,
    pub estimator: EstimatorConfig,
    pub supervisor: SupervisorConfig,
    /// Empty means no allocation stage: guidance tau goes to the backend
    /// directly (the pre-D-026 sim behavior).
    pub effectors: BoundedList<EffectorConfig, MAX_EFFECTORS>,
}
