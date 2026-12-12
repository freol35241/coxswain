//! Exhaustive state machine and failsafe matrix tests. This crate earns
//! trust through these, not review (TASKS Phase 4).

use core::time::Duration;

use coxswain_contract::{
    AUTONOMY, ArmingState, BodyVelocity, BoundedList, ClaimantId, ClaimantPriority,
    ConnGrantDefault, ConnState, EstimatorConfig, EstimatorHealth, ForceDemand, Fossen3DofParams,
    GeoPoint, GeofenceAction, GeofenceConfig, HealthLevel, ModelParams, Pose, PowerStatus,
    Setpoint, StopSource, StopSourceConfig, SupervisorConfig, Timestamp, VesselConfig, VesselState,
};
use coxswain_supervisor::{
    ArmError, Axes, Axis, ClaimError, Directive, FailsafeCause, HelmError, MAX_CLAIMANTS,
    Supervisor,
};

const OTHER: ClaimantId = ClaimantId(1);

const V_OK: f64 = 12.8;
const V_LOW: f64 = 12.0; // below low_voltage_v 12.4, above critical 11.8
const V_CRIT: f64 = 11.0; // below critical_voltage_v 11.8

const HB_MS: u64 = 1_000; // claimant_heartbeat
const DEGRADE_MS: u64 = 3_000; // position_degraded_after
const POWER_STALE_MS: u64 = 3_000; // power_stale_after

fn ts(ms: u64) -> Timestamp {
    Timestamp::from_nanos(ms * 1_000_000)
}

fn geo(lat_deg: f64, lon_deg: f64) -> GeoPoint {
    GeoPoint {
        lat_rad: lat_deg.to_radians(),
        lon_rad: lon_deg.to_radians(),
    }
}

// Probes relative to the example ring below.
fn inside() -> GeoPoint {
    geo(57.6747, 11.9058)
}
fn inside_b() -> GeoPoint {
    geo(57.6720, 11.9000)
}
fn outside() -> GeoPoint {
    geo(57.6900, 11.9058)
}
fn outside_b() -> GeoPoint {
    geo(57.6950, 11.9100)
}

/// The example geofence ring from docs/manifest-schema.md, converted to
/// radians. Closed ring: the first vertex is repeated.
fn example_ring() -> BoundedList<GeoPoint, 32> {
    let deg = [
        (57.6801, 11.8912),
        (57.6801, 11.9204),
        (57.6693, 11.9204),
        (57.6693, 11.8912),
        (57.6801, 11.8912),
    ];
    let mut ring = BoundedList::new();
    for (lat, lon) in deg {
        ring.push(geo(lat, lon)).unwrap();
    }
    ring
}

fn config_with_fence(grant: ConnGrantDefault, fence: GeofenceConfig) -> VesselConfig {
    VesselConfig {
        sensors: BoundedList::new(),
        estimator: EstimatorConfig {
            model: ModelParams::Fossen3Dof(Fossen3DofParams {
                mass_kg: 300.0,
                izz_kg_m2: 250.0,
                x_udot: -20.0,
                y_vdot: -80.0,
                n_rdot: -30.0,
                x_u: -60.0,
                y_v: -150.0,
                n_r: -80.0,
                ..Default::default()
            }),
            gnss: BoundedList::new(),
            imu: BoundedList::new(),
            heading: BoundedList::new(),
        },
        supervisor: SupervisorConfig {
            claimant_heartbeat: Duration::from_millis(HB_MS),
            stream_stale_after: Duration::from_millis(500),
            conn_grant_default: grant,
            position_degraded_after: Duration::from_millis(DEGRADE_MS),
            low_voltage_v: 12.4,
            critical_voltage_v: 11.8,
            power_stale_after: Duration::from_millis(POWER_STALE_MS),
            geofence: fence,
            claimant_priorities: BoundedList::new(),
            stop_sources: BoundedList::new(),
        },
        effectors: BoundedList::new(),
    }
}

fn config(grant: ConnGrantDefault, action: GeofenceAction) -> VesselConfig {
    config_with_fence(
        grant,
        GeofenceConfig {
            enabled: true,
            action,
            ring: example_ring(),
        },
    )
}

/// `config()` plus a declared priority list (D-025); claimants absent from
/// `entries` default to priority 0.
fn config_with_priorities(grant: ConnGrantDefault, entries: &[(ClaimantId, u8)]) -> VesselConfig {
    let mut cfg = config(grant, GeofenceAction::Hold);
    let mut priorities = BoundedList::new();
    for (id, priority) in entries {
        priorities
            .push(ClaimantPriority {
                id: *id,
                priority: *priority,
            })
            .unwrap();
    }
    cfg.supervisor.claimant_priorities = priorities;
    cfg
}

fn health(level: HealthLevel, gnss_stale: bool) -> EstimatorHealth {
    EstimatorHealth {
        level,
        position_std_m: 1.0,
        heading_std_rad: 0.05,
        gnss_stale,
        heading_stale: false,
        yaw_rate_stale: false,
        fix: None,
    }
}

fn nominal() -> EstimatorHealth {
    health(HealthLevel::Nominal, false)
}

fn state_at(position: GeoPoint) -> VesselState {
    VesselState {
        t: ts(0),
        pose: Pose {
            position,
            heading_rad: 0.0,
        },
        velocity: BodyVelocity {
            surge_mps: 0.0,
            sway_mps: 0.0,
            yaw_rate_radps: 0.0,
        },
        covariance: [[0.0; 6]; 6],
    }
}

/// A power report as if it just arrived at `now`. Every pre-existing test
/// wants a fresh report on every tick (mirroring the hosted sim backend,
/// which republishes voltage every control tick), so `power_stale_after`
/// never trips for them; tests that exercise staleness itself hold `t`
/// behind `now` explicitly instead of going through this helper.
fn pw(now: Timestamp, voltage_v: f64) -> PowerStatus {
    PowerStatus { t: now, voltage_v }
}

fn cruise() -> Setpoint {
    Setpoint::HeadingSpeed {
        heading_rad: 1.0,
        speed_mps: 2.0,
    }
}

/// One tick, with `sp` as an order of whoever holds the conn. `None` gives no
/// order; one given earlier stands.
fn tick(
    sup: &mut Supervisor,
    now: Timestamp,
    health: &EstimatorHealth,
    state: Option<&VesselState>,
    power: &PowerStatus,
    sp: Option<Setpoint>,
) -> Directive {
    if let (Some(sp), ConnState::Held(id)) = (sp, sup.conn()) {
        let _ = sup.order(id, sp);
    }
    sup.tick(now, health, state, power)
}

fn nominal_tick(sup: &mut Supervisor, now: Timestamp) -> Directive {
    tick(
        sup,
        now,
        &nominal(),
        Some(&state_at(inside())),
        &pw(now, V_OK),
        Some(cruise()),
    )
}

/// AUTONOMY holds the conn, one nominal tick at t=0 (heartbeat included),
/// armed. The nominal tick latches `inside()` as the last inside position.
fn armed(action: GeofenceAction) -> Supervisor {
    let cfg = config(ConnGrantDefault::Autonomy, action);
    let mut sup = Supervisor::new(&cfg);
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    nominal_tick(&mut sup, ts(0));
    sup.arm(AUTONOMY).unwrap();
    sup
}

// ---------------------------------------------------------------- registry

#[test]
fn autonomy_default_grant_per_config() {
    let sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    assert_eq!(sup.conn(), ConnState::Held(AUTONOMY));

    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    assert_eq!(sup.conn(), ConnState::Unheld);
    // AUTONOMY is still pre-registered and may claim like anyone else.
    sup.request_conn(AUTONOMY, Axes::NONE, ts(0)).unwrap();
    assert_eq!(sup.conn(), ConnState::Held(AUTONOMY));
}

#[test]
fn register_to_capacity_then_registry_full() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    // AUTONOMY occupies one slot from construction.
    for i in 1..MAX_CLAIMANTS {
        sup.register(ClaimantId(i as u16), ts(0)).unwrap();
    }
    assert_eq!(
        sup.register(ClaimantId(MAX_CLAIMANTS as u16), ts(0)),
        Err(ClaimError::RegistryFull)
    );
}

#[test]
fn double_register_rejected() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    sup.register(OTHER, ts(0)).unwrap();
    assert_eq!(
        sup.register(OTHER, ts(1)),
        Err(ClaimError::AlreadyRegistered)
    );
    // The pre-registered AUTONOMY cannot be registered again either.
    assert_eq!(
        sup.register(AUTONOMY, ts(1)),
        Err(ClaimError::AlreadyRegistered)
    );
}

#[test]
fn request_conn_by_unregistered_fails() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    assert_eq!(
        sup.request_conn(OTHER, Axes::NONE, ts(0)),
        Err(ClaimError::Unregistered)
    );
}

#[test]
fn request_on_held_conn_returns_conn_held() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.register(OTHER, ts(0)).unwrap();
    assert_eq!(
        sup.request_conn(OTHER, Axes::NONE, ts(1)),
        Err(ClaimError::ConnHeld)
    );
    // No self-renewal semantics: the holder re-requesting also gets ConnHeld.
    assert_eq!(
        sup.request_conn(AUTONOMY, Axes::NONE, ts(1)),
        Err(ClaimError::ConnHeld)
    );
    assert_eq!(sup.conn(), ConnState::Held(AUTONOMY));
}

#[test]
fn release_by_non_holder_fails() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.register(OTHER, ts(0)).unwrap();
    assert_eq!(sup.release_conn(OTHER), Err(ClaimError::NotHolder));
    // Releasing an unheld conn is NotHolder too.
    sup.release_conn(AUTONOMY).unwrap();
    assert_eq!(sup.release_conn(AUTONOMY), Err(ClaimError::NotHolder));
}

#[test]
fn heartbeat_by_unregistered_fails() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    assert_eq!(sup.heartbeat(OTHER, ts(0)), Err(ClaimError::Unregistered));
}

#[test]
fn heartbeat_staleness_boundary() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    // Exactly claimant_heartbeat old is not stale.
    let d = nominal_tick(&mut sup, ts(HB_MS));
    assert_eq!(d.conn, ConnState::Held(AUTONOMY));
    assert_eq!(d.failsafe, None);
    // One nanosecond beyond is.
    let d = nominal_tick(&mut sup, Timestamp::from_nanos(HB_MS * 1_000_000 + 1));
    assert_eq!(d.conn, ConnState::Unheld);
    assert_eq!(d.failsafe, Some(FailsafeCause::ClaimantLost));
}

#[test]
fn registration_and_request_count_as_heartbeats() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    sup.register(OTHER, ts(0)).unwrap();
    // The request at t=500 refreshes the heartbeat, so at t=1400 the holder
    // is 900 ms old and alive.
    sup.request_conn(OTHER, Axes::NONE, ts(500)).unwrap();
    let d = nominal_tick(&mut sup, ts(1_400));
    assert_eq!(d.conn, ConnState::Held(OTHER));
    // At t=1501 it is 1001 ms old and lost.
    let d = nominal_tick(&mut sup, ts(1_501));
    assert_eq!(d.conn, ConnState::Unheld);
}

#[test]
fn regrant_after_revocation() {
    let mut sup = armed(GeofenceAction::Hold);
    let d = nominal_tick(&mut sup, ts(2 * HB_MS));
    assert_eq!(d.conn, ConnState::Unheld);
    // The lost claimant is still registered and may claim again.
    sup.request_conn(AUTONOMY, Axes::NONE, ts(2 * HB_MS))
        .unwrap();
    let d = nominal_tick(&mut sup, ts(2 * HB_MS + 10));
    assert_eq!(d.conn, ConnState::Held(AUTONOMY));
    assert_eq!(d.failsafe, None);
    assert_eq!(d.setpoint, cruise());
}

// -------------------------------------------------------- preemption (D-025)

#[test]
fn higher_priority_preempts_the_conn() {
    let cfg = config_with_priorities(ConnGrantDefault::Autonomy, &[(OTHER, 10)]);
    let mut sup = Supervisor::new(&cfg);
    sup.register(OTHER, ts(0)).unwrap();
    assert_eq!(sup.conn(), ConnState::Held(AUTONOMY));
    // AUTONOMY is unlisted and defaults to priority 0; OTHER's declared 10
    // outranks it.
    sup.request_conn(OTHER, Axes::NONE, ts(1)).unwrap();
    assert_eq!(sup.conn(), ConnState::Held(OTHER));
}

#[test]
fn equal_priority_does_not_preempt() {
    // Both unlisted: both default to priority 0.
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.register(OTHER, ts(0)).unwrap();
    assert_eq!(
        sup.request_conn(OTHER, Axes::NONE, ts(1)),
        Err(ClaimError::ConnHeld)
    );
    assert_eq!(sup.conn(), ConnState::Held(AUTONOMY));
}

#[test]
fn lower_priority_does_not_preempt() {
    let cfg = config_with_priorities(ConnGrantDefault::Autonomy, &[(AUTONOMY, 10)]);
    let mut sup = Supervisor::new(&cfg);
    sup.register(OTHER, ts(0)).unwrap();
    // OTHER is unlisted and defaults to 0, below AUTONOMY's declared 10.
    assert_eq!(
        sup.request_conn(OTHER, Axes::NONE, ts(1)),
        Err(ClaimError::ConnHeld)
    );
    assert_eq!(sup.conn(), ConnState::Held(AUTONOMY));
}

#[test]
fn preemption_is_a_clean_transfer_not_a_failsafe() {
    let cfg = config_with_priorities(ConnGrantDefault::Autonomy, &[(OTHER, 10)]);
    let mut sup = Supervisor::new(&cfg);
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    nominal_tick(&mut sup, ts(0));
    sup.arm(AUTONOMY).unwrap();
    sup.register(OTHER, ts(0)).unwrap();

    sup.request_conn(OTHER, Axes::NONE, ts(1)).unwrap();
    let d = nominal_tick(&mut sup, ts(1));
    assert_eq!(d.conn, ConnState::Held(OTHER));
    // Arming survives the transfer untouched, and no failsafe latches: a
    // preemption hands the conn to someone who answers for the vessel, it
    // does not abandon it.
    assert_eq!(d.arming, ArmingState::Armed);
    assert_eq!(d.failsafe, None);
}

#[test]
fn ex_holder_release_after_preemption_is_a_noop() {
    let cfg = config_with_priorities(ConnGrantDefault::Autonomy, &[(OTHER, 10)]);
    let mut sup = Supervisor::new(&cfg);
    sup.register(OTHER, ts(0)).unwrap();
    sup.request_conn(OTHER, Axes::NONE, ts(1)).unwrap();
    assert_eq!(sup.conn(), ConnState::Held(OTHER));
    // AUTONOMY no longer holds the conn; release_conn checks holder
    // identity, so its release fails and OTHER keeps the conn.
    assert_eq!(sup.release_conn(AUTONOMY), Err(ClaimError::NotHolder));
    assert_eq!(sup.conn(), ConnState::Held(OTHER));
}

#[test]
fn grant_after_claimant_lost_clears_the_latch_for_any_new_holder() {
    // request_conn's Held(_) and Unheld branches both clear claimant_lost on
    // a grant; claimant_lost is only ever set alongside conn going Unheld
    // (release-while-armed, or heartbeat staleness in tick), so a fresh
    // grant always arrives through the Unheld branch. Priorities do not
    // change that: what matters here is that the grant goes to a claimant
    // other than the one that was lost, exercising the general "someone
    // answers for the vessel again" rule rather than mere self-renewal.
    let cfg = config_with_priorities(ConnGrantDefault::Autonomy, &[(OTHER, 10)]);
    let mut sup = Supervisor::new(&cfg);
    sup.register(OTHER, ts(0)).unwrap();
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();

    // AUTONOMY goes stale; the conn is revoked and ClaimantLost latches.
    let d = nominal_tick(&mut sup, ts(2 * HB_MS));
    assert_eq!(d.conn, ConnState::Unheld);
    assert_eq!(d.failsafe, Some(FailsafeCause::ClaimantLost));

    // OTHER, not AUTONOMY, claims the now-unheld conn.
    sup.request_conn(OTHER, Axes::NONE, ts(2 * HB_MS)).unwrap();
    let d = nominal_tick(&mut sup, ts(2 * HB_MS + 10));
    assert_eq!(d.conn, ConnState::Held(OTHER));
    assert_eq!(d.failsafe, None);
}

// ------------------------------------------------------------------ arming

#[test]
fn arm_requires_holding_the_conn() {
    // Conn unheld.
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    nominal_tick(&mut sup, ts(0));
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::NotHolder));
    // Conn held by someone else.
    sup.request_conn(AUTONOMY, Axes::NONE, ts(0)).unwrap();
    sup.register(OTHER, ts(0)).unwrap();
    assert_eq!(sup.arm(OTHER), Err(ArmError::NotHolder));
}

#[test]
fn arm_before_first_tick_is_estimator_not_ready() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::EstimatorNotReady));
}

#[test]
fn arm_on_estimator_fault_is_estimator_not_ready() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    tick(
        &mut sup,
        ts(0),
        &health(HealthLevel::Fault, false),
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        None,
    );
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::EstimatorNotReady));
}

#[test]
fn arm_while_position_degraded_denied() {
    // Fault maps to EstimatorNotReady first, so reach PositionDegraded via
    // prolonged GNSS staleness at a non-fault health level.
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    tick(
        &mut sup,
        ts(0),
        &health(HealthLevel::Degraded, true),
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        None,
    );
    sup.heartbeat(AUTONOMY, ts(DEGRADE_MS + 1)).unwrap();
    tick(
        &mut sup,
        ts(DEGRADE_MS + 1),
        &health(HealthLevel::Degraded, true),
        Some(&state_at(inside())),
        &pw(ts(DEGRADE_MS + 1), V_OK),
        None,
    );
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::PositionDegraded));
}

#[test]
fn arm_on_low_voltage_denied_until_recovery() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    tick(
        &mut sup,
        ts(0),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(0), V_LOW),
        None,
    );
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::VoltageLow));
    // All-clear path: voltage back above the low threshold.
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_OK),
        None,
    );
    assert_eq!(sup.arm(AUTONOMY), Ok(()));
    assert_eq!(sup.arming(), ArmingState::Armed);
}

#[test]
fn arm_allowed_before_first_power_report() {
    // No power link wired up at all: every tick sees a non-finite reading,
    // so no report is ever seen and the staleness clock never starts, no
    // matter how much time passes (coxswain-hosted::Core::new's own NaN
    // sentinel for exactly this scenario).
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    let now = ts(POWER_STALE_MS + 1);
    sup.heartbeat(AUTONOMY, now).unwrap();
    tick(
        &mut sup,
        now,
        &nominal(),
        Some(&state_at(inside())),
        &pw(now, f64::NAN),
        None,
    );
    assert_eq!(sup.arm(AUTONOMY), Ok(()));
}

#[test]
fn arm_refused_when_power_report_stale() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    tick(
        &mut sup,
        ts(0),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        None,
    );
    // Past power_stale_after with no fresh report since: the cached voltage
    // may be old news, so arming is refused even though the last known
    // value was healthy.
    let stale_at = ts(POWER_STALE_MS + 1);
    sup.heartbeat(AUTONOMY, stale_at).unwrap();
    tick(
        &mut sup,
        stale_at,
        &nominal(),
        // Same report as before: nothing fresh arrived.
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        None,
    );
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::PowerStale));
}

#[test]
fn arm_allowed_again_once_a_fresh_report_clears_staleness() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    tick(
        &mut sup,
        ts(0),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        None,
    );
    let stale_at = ts(POWER_STALE_MS + 1);
    sup.heartbeat(AUTONOMY, stale_at).unwrap();
    tick(
        &mut sup,
        stale_at,
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        None,
    );
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::PowerStale));
    // A fresh report clears it.
    let recovered_at = ts(POWER_STALE_MS + 100);
    sup.heartbeat(AUTONOMY, recovered_at).unwrap();
    tick(
        &mut sup,
        recovered_at,
        &nominal(),
        Some(&state_at(inside())),
        &pw(recovered_at, V_OK),
        None,
    );
    assert_eq!(sup.arm(AUTONOMY), Ok(()));
}

#[test]
fn disarm_by_holder_works_by_non_holder_fails() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.register(OTHER, ts(0)).unwrap();
    assert_eq!(sup.disarm(OTHER), Err(ArmError::NotHolder));
    assert_eq!(sup.arming(), ArmingState::Armed);
    assert_eq!(sup.disarm(AUTONOMY), Ok(()));
    assert_eq!(sup.arming(), ArmingState::Disarmed);
}

#[test]
fn critical_voltage_forces_disarm_and_it_sticks() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_CRIT),
        Some(cruise()),
    );
    assert_eq!(
        d,
        Directive {
            setpoint: Setpoint::Idle,
            arming: ArmingState::Disarmed,
            conn: ConnState::Held(AUTONOMY),
            failsafe: Some(FailsafeCause::CriticalVoltage),
            low_voltage: true,
            power_stale: false,
            stop_silent: false,
        }
    );
    // Voltage recovery does not re-arm; that is the holder's call.
    sup.heartbeat(AUTONOMY, ts(200)).unwrap();
    let d = nominal_tick(&mut sup, ts(200));
    assert_eq!(d.arming, ArmingState::Disarmed);
    assert_eq!(d.setpoint, Setpoint::Idle);
    assert_eq!(d.failsafe, None);
}

#[test]
fn nan_voltage_does_not_trip_critical_or_low() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    // NaN carries no information (IEEE comparisons against it are always
    // false); the guard must not let it manufacture a trip either. With no
    // prior good reading yet, voltage is treated as within bounds.
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), f64::NAN),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, None);
    assert!(!d.low_voltage);
    assert_eq!(d.arming, ArmingState::Armed);
}

#[test]
fn nan_voltage_does_not_clear_latched_critical_voltage() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_CRIT),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::CriticalVoltage));

    // A NaN reading the next tick must not clear the latch: it is ignored,
    // so the last good (critical) reading still applies.
    sup.heartbeat(AUTONOMY, ts(200)).unwrap();
    let d = tick(
        &mut sup,
        ts(200),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(200), f64::NAN),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::CriticalVoltage));
    assert!(d.low_voltage);
    assert_eq!(d.arming, ArmingState::Disarmed);

    // A subsequent good reading behaves exactly as an unguarded recovery
    // would: the failsafe clears, though disarm still sticks (re-arming is
    // the holder's call).
    sup.heartbeat(AUTONOMY, ts(300)).unwrap();
    let d = tick(
        &mut sup,
        ts(300),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(300), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, None);
    assert!(!d.low_voltage);
    assert_eq!(d.arming, ArmingState::Disarmed);
}

// ------------------------------------------------- failsafe matrix, singles

#[test]
fn position_degraded_idles_but_stays_armed() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &health(HealthLevel::Fault, false),
        Some(&state_at(inside())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    assert_eq!(
        d,
        Directive {
            setpoint: Setpoint::Idle,
            arming: ArmingState::Armed,
            conn: ConnState::Held(AUTONOMY),
            failsafe: Some(FailsafeCause::PositionDegraded),
            low_voltage: false,
            power_stale: false,
            stop_silent: false,
        }
    );
    // Recovery: the holder's setpoint passes through again.
    sup.heartbeat(AUTONOMY, ts(200)).unwrap();
    let d = nominal_tick(&mut sup, ts(200));
    assert_eq!(d.failsafe, None);
    assert_eq!(d.setpoint, cruise());
}

#[test]
fn geofence_hold_station_keeps_at_breach_point() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    assert_eq!(
        d,
        Directive {
            setpoint: Setpoint::StationKeep {
                position: outside()
            },
            arming: ArmingState::Armed,
            conn: ConnState::Held(AUTONOMY),
            failsafe: Some(FailsafeCause::GeofenceBreach),
            low_voltage: false,
            power_stale: false,
            stop_silent: false,
        }
    );
}

#[test]
fn geofence_return_uses_last_inside_position() {
    let mut sup = armed(GeofenceAction::Return);
    // Move to a second inside position; it becomes the Return target.
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside_b())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    sup.heartbeat(AUTONOMY, ts(200)).unwrap();
    let d = tick(
        &mut sup,
        ts(200),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(200), V_OK),
        Some(cruise()),
    );
    assert_eq!(
        d.setpoint,
        Setpoint::StationKeep {
            position: inside_b()
        }
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::GeofenceBreach));
}

#[test]
fn geofence_zero_thrust_idles_but_stays_armed() {
    let mut sup = armed(GeofenceAction::ZeroThrust);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.setpoint, Setpoint::Idle);
    assert_eq!(d.arming, ArmingState::Armed);
    assert_eq!(d.failsafe, Some(FailsafeCause::GeofenceBreach));
}

#[test]
fn claimant_lost_station_keeps_on_own_authority() {
    let mut sup = armed(GeofenceAction::Hold);
    // No heartbeat since t=0; at t=2s the holder is lost. The hold target is
    // the position at detection.
    let d = tick(
        &mut sup,
        ts(2 * HB_MS),
        &nominal(),
        Some(&state_at(inside_b())),
        &pw(ts(2 * HB_MS), V_OK),
        Some(cruise()),
    );
    assert_eq!(
        d,
        Directive {
            setpoint: Setpoint::StationKeep {
                position: inside_b()
            },
            arming: ArmingState::Armed,
            conn: ConnState::Unheld,
            failsafe: Some(FailsafeCause::ClaimantLost),
            low_voltage: false,
            power_stale: false,
            stop_silent: false,
        }
    );
}

#[test]
fn low_voltage_reports_only_and_blocks_arming() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_LOW),
        Some(cruise()),
    );
    // The holder's setpoint passes through; the flag is the only effect.
    assert_eq!(
        d,
        Directive {
            setpoint: cruise(),
            arming: ArmingState::Armed,
            conn: ConnState::Held(AUTONOMY),
            failsafe: None,
            low_voltage: true,
            power_stale: false,
            stop_silent: false,
        }
    );
    // While low voltage holds, a disarmed vessel cannot re-arm.
    sup.disarm(AUTONOMY).unwrap();
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::VoltageLow));
}

#[test]
fn no_condition_passes_the_order_or_idles_without_one() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    quiet_tick(&mut sup, 0);
    sup.arm(AUTONOMY).unwrap();
    let d = quiet_tick(&mut sup, 100);
    assert_eq!((d.setpoint, d.failsafe), (Setpoint::Idle, None));
    // An order stands without being repeated.
    nominal_tick(&mut sup, ts(200));
    let d = quiet_tick(&mut sup, 300);
    assert_eq!((d.setpoint, d.failsafe), (cruise(), None));
}

#[test]
fn disarmed_vessel_always_idles() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    let d = nominal_tick(&mut sup, ts(0));
    assert_eq!(
        d,
        Directive {
            setpoint: Setpoint::Idle,
            arming: ArmingState::Disarmed,
            conn: ConnState::Held(AUTONOMY),
            failsafe: None,
            low_voltage: false,
            power_stale: false,
            stop_silent: false,
        }
    );
    // Conditions still evaluate and report while disarmed, but the setpoint
    // stays Idle: a disarmed vessel never actuates.
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.setpoint, Setpoint::Idle);
    assert_eq!(d.failsafe, Some(FailsafeCause::GeofenceBreach));
}

// ------------------------------------------------------ power report staleness

#[test]
fn power_stale_boundary_exact_vs_one_past() {
    // `armed()` itself lands one report at t=0 (its own doc comment).
    let mut sup = armed(GeofenceAction::Hold);
    // Exactly power_stale_after since that report, no fresher one having
    // arrived: not yet stale.
    sup.heartbeat(AUTONOMY, ts(POWER_STALE_MS)).unwrap();
    let d = tick(
        &mut sup,
        ts(POWER_STALE_MS),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        Some(cruise()),
    );
    assert!(!d.power_stale);
    // One nanosecond beyond: stale.
    let just_past = Timestamp::from_nanos(POWER_STALE_MS * 1_000_000 + 1);
    sup.heartbeat(AUTONOMY, just_past).unwrap();
    let d = tick(
        &mut sup,
        just_past,
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        Some(cruise()),
    );
    assert!(d.power_stale);
}

#[test]
fn armed_vessel_unaffected_by_power_staleness_apart_from_the_flag() {
    let mut sup = armed(GeofenceAction::Hold);
    let stale_at = ts(POWER_STALE_MS + 1);
    sup.heartbeat(AUTONOMY, stale_at).unwrap();
    let d = tick(
        &mut sup,
        stale_at,
        &nominal(),
        Some(&state_at(inside())),
        // The same t=0 report `armed()` landed, never refreshed: report-only,
        // exactly like low voltage, so an armed vessel keeps its setpoint.
        &pw(ts(0), V_OK),
        Some(cruise()),
    );
    assert_eq!(
        d,
        Directive {
            setpoint: cruise(),
            arming: ArmingState::Armed,
            conn: ConnState::Held(AUTONOMY),
            failsafe: None,
            low_voltage: false,
            power_stale: true,
            stop_silent: false,
        }
    );
}

#[test]
fn low_voltage_still_evaluated_on_last_good_value_while_power_stale() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_LOW),
        Some(cruise()),
    );
    // No fresher report arrives; the low reading is what stays "current"
    // once the report itself goes stale.
    let stale_at = ts(100 + POWER_STALE_MS + 1);
    sup.heartbeat(AUTONOMY, stale_at).unwrap();
    let d = tick(
        &mut sup,
        stale_at,
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_LOW),
        Some(cruise()),
    );
    assert!(d.low_voltage);
    assert!(d.power_stale);
    assert_eq!(d.arming, ArmingState::Armed);
    assert_eq!(d.setpoint, cruise());
}

#[test]
fn critical_voltage_still_evaluated_on_last_good_value_while_power_stale() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_CRIT),
        Some(cruise()),
    );
    let stale_at = ts(100 + POWER_STALE_MS + 1);
    sup.heartbeat(AUTONOMY, stale_at).unwrap();
    let d = tick(
        &mut sup,
        stale_at,
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_CRIT),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::CriticalVoltage));
    assert!(d.power_stale);
    assert_eq!(d.arming, ArmingState::Disarmed);
    assert_eq!(d.setpoint, Setpoint::Idle);
}

#[test]
fn nan_report_does_not_refresh_the_staleness_clock() {
    // A NaN reading never overwrites the voltage (the supervisor's existing
    // guard); for the same reason it must not restart the staleness clock
    // either, or a stream of malformed reports would masquerade as a live
    // link and mask a link that has actually gone silent.
    let mut sup = armed(GeofenceAction::Hold); // good report at t=0
    sup.heartbeat(AUTONOMY, ts(2_000)).unwrap();
    let d = tick(
        &mut sup,
        ts(2_000),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(2_000), f64::NAN),
        Some(cruise()),
    );
    assert!(!d.power_stale);
    // Past power_stale_after since the original t=0 report. If the t=2s NaN
    // reading had wrongly refreshed the clock, only 1001 ms would have
    // elapsed since and this would not be stale yet.
    let stale_at = ts(POWER_STALE_MS + 1);
    sup.heartbeat(AUTONOMY, stale_at).unwrap();
    let d = tick(
        &mut sup,
        stale_at,
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(2_000), f64::NAN),
        Some(cruise()),
    );
    assert!(d.power_stale);
}

// ------------------------------------------------ failsafe matrix, pairwise

/// Conditions in priority order. LowVoltage is last and report-only.
#[derive(Copy, Clone, Debug, PartialEq)]
enum Cond {
    Critical,
    Degraded,
    Fence,
    Lost,
    LowVolt,
}

const PRIORITY: [Cond; 5] = [
    Cond::Critical,
    Cond::Degraded,
    Cond::Fence,
    Cond::Lost,
    Cond::LowVolt,
];

/// Every pairwise combination of the five conditions, asserted against the
/// full expected directive. The higher-priority condition supplies setpoint
/// and arming; the lower one only latches or flags.
#[test]
fn pairwise_priority_matrix() {
    for (i, &hi) in PRIORITY.iter().enumerate() {
        for &lo in &PRIORITY[i + 1..] {
            run_pair(hi, lo);
        }
    }
}

fn run_pair(hi: Cond, lo: Cond) {
    let has = |c: Cond| hi == c || lo == c;
    let mut sup = armed(GeofenceAction::Hold);
    // Past the heartbeat staleness bound; only a fresh heartbeat keeps the
    // holder alive.
    let now = ts(2 * HB_MS);
    if !has(Cond::Lost) {
        sup.heartbeat(AUTONOMY, now).unwrap();
    }
    let level = if has(Cond::Degraded) {
        HealthLevel::Fault
    } else {
        HealthLevel::Nominal
    };
    let pos = if has(Cond::Fence) {
        outside()
    } else {
        inside()
    };
    let voltage = if has(Cond::Critical) {
        V_CRIT
    } else if has(Cond::LowVolt) {
        V_LOW
    } else {
        V_OK
    };
    let d = tick(
        &mut sup,
        now,
        &health(level, false),
        Some(&state_at(pos)),
        &pw(now, voltage),
        Some(cruise()),
    );

    let expected_cause = match hi {
        Cond::Critical => FailsafeCause::CriticalVoltage,
        Cond::Degraded => FailsafeCause::PositionDegraded,
        Cond::Fence => FailsafeCause::GeofenceBreach,
        Cond::Lost => FailsafeCause::ClaimantLost,
        // LowVolt sorts last; it is never the higher one of a pair.
        Cond::LowVolt => unreachable!(),
    };
    let expected_setpoint = match hi {
        // Critical forces disarm (hence Idle); degraded idles while armed.
        Cond::Critical | Cond::Degraded => Setpoint::Idle,
        Cond::Fence => Setpoint::StationKeep {
            position: outside(),
        },
        Cond::Lost => Setpoint::StationKeep { position: pos },
        Cond::LowVolt => unreachable!(),
    };
    let expected = Directive {
        setpoint: expected_setpoint,
        arming: if has(Cond::Critical) {
            ArmingState::Disarmed
        } else {
            ArmingState::Armed
        },
        conn: if has(Cond::Lost) {
            ConnState::Unheld
        } else {
            ConnState::Held(AUTONOMY)
        },
        failsafe: Some(expected_cause),
        low_voltage: has(Cond::Critical) || has(Cond::LowVolt),
        // None of the five conditions this matrix exercises is power
        // staleness; every report here arrives fresh at `now` (`pw`'s own
        // doc comment).
        power_stale: false,
        stop_silent: false,
    };
    assert_eq!(d, expected, "pair {hi:?} + {lo:?}");
}

// ---------------------------------------------------- latching and timing

#[test]
fn claimant_lost_latches_until_regrant() {
    let mut sup = armed(GeofenceAction::Hold);
    // Lost at t=2s while at inside(); hold target latches there.
    let d = nominal_tick(&mut sup, ts(2 * HB_MS));
    assert_eq!(d.failsafe, Some(FailsafeCause::ClaimantLost));
    // A resumed heartbeat does not restore authority: the latch holds and
    // the target stays put even as the vessel drifts.
    sup.heartbeat(AUTONOMY, ts(2 * HB_MS + 100)).unwrap();
    let d = tick(
        &mut sup,
        ts(2 * HB_MS + 200),
        &nominal(),
        Some(&state_at(inside_b())),
        &pw(ts(2 * HB_MS + 200), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.conn, ConnState::Unheld);
    assert_eq!(d.failsafe, Some(FailsafeCause::ClaimantLost));
    assert_eq!(d.setpoint, Setpoint::StationKeep { position: inside() });
    // Only a fresh grant clears it.
    sup.request_conn(AUTONOMY, Axes::NONE, ts(2 * HB_MS + 300))
        .unwrap();
    let d = nominal_tick(&mut sup, ts(2 * HB_MS + 400));
    assert_eq!(d.failsafe, None);
    assert_eq!(d.setpoint, cruise());
    assert_eq!(d.arming, ArmingState::Armed);
}

#[test]
fn geofence_breach_clears_on_reentry_and_relatches() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::GeofenceBreach));
    // Back inside: the breach clears and the holder resumes.
    sup.heartbeat(AUTONOMY, ts(200)).unwrap();
    let d = tick(
        &mut sup,
        ts(200),
        &nominal(),
        Some(&state_at(inside_b())),
        &pw(ts(200), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, None);
    assert_eq!(d.setpoint, cruise());
    // A new breach latches at the new detection point.
    sup.heartbeat(AUTONOMY, ts(300)).unwrap();
    let d = tick(
        &mut sup,
        ts(300),
        &nominal(),
        Some(&state_at(outside_b())),
        &pw(ts(300), V_OK),
        Some(cruise()),
    );
    assert_eq!(
        d.setpoint,
        Setpoint::StationKeep {
            position: outside_b()
        }
    );
}

#[test]
fn geofence_target_latched_at_detection_not_re_derived() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    // The vessel keeps drifting; the target must not follow it.
    sup.heartbeat(AUTONOMY, ts(200)).unwrap();
    let d = tick(
        &mut sup,
        ts(200),
        &nominal(),
        Some(&state_at(outside_b())),
        &pw(ts(200), V_OK),
        Some(cruise()),
    );
    assert_eq!(
        d.setpoint,
        Setpoint::StationKeep {
            position: outside()
        }
    );
}

#[test]
fn position_degraded_onset_boundary() {
    let mut sup = armed(GeofenceAction::Hold);
    // Stale from t=0; the onset is this first stale tick.
    tick(
        &mut sup,
        ts(0),
        &health(HealthLevel::Nominal, true),
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        Some(cruise()),
    );
    // Exactly position_degraded_after: not yet degraded.
    sup.heartbeat(AUTONOMY, ts(DEGRADE_MS)).unwrap();
    let d = tick(
        &mut sup,
        ts(DEGRADE_MS),
        &health(HealthLevel::Nominal, true),
        Some(&state_at(inside())),
        &pw(ts(DEGRADE_MS), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, None);
    assert_eq!(d.setpoint, cruise());
    // One nanosecond beyond: degraded.
    let just_past = Timestamp::from_nanos(DEGRADE_MS * 1_000_000 + 1);
    sup.heartbeat(AUTONOMY, just_past).unwrap();
    let d = tick(
        &mut sup,
        just_past,
        &health(HealthLevel::Nominal, true),
        Some(&state_at(inside())),
        &pw(just_past, V_OK),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::PositionDegraded));
    assert_eq!(d.setpoint, Setpoint::Idle);
    assert_eq!(d.arming, ArmingState::Armed);
}

#[test]
fn gnss_recovery_resets_the_staleness_onset() {
    let mut sup = armed(GeofenceAction::Hold);
    let stale = health(HealthLevel::Nominal, true);
    tick(
        &mut sup,
        ts(0),
        &stale,
        Some(&state_at(inside())),
        &pw(ts(0), V_OK),
        None,
    );
    // Fresh tick at t=2s resets the onset.
    sup.heartbeat(AUTONOMY, ts(2_000)).unwrap();
    tick(
        &mut sup,
        ts(2_000),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(2_000), V_OK),
        None,
    );
    // Stale again from t=2.5s: at t=5s only 2.5s have elapsed, not degraded.
    sup.heartbeat(AUTONOMY, ts(2_500)).unwrap();
    tick(
        &mut sup,
        ts(2_500),
        &stale,
        Some(&state_at(inside())),
        &pw(ts(2_500), V_OK),
        None,
    );
    sup.heartbeat(AUTONOMY, ts(5_000)).unwrap();
    let d = tick(
        &mut sup,
        ts(5_000),
        &stale,
        Some(&state_at(inside())),
        &pw(ts(5_000), V_OK),
        None,
    );
    assert_eq!(d.failsafe, None);
    // At t=5.501s the new stretch exceeds the window.
    sup.heartbeat(AUTONOMY, ts(5_501)).unwrap();
    let d = tick(
        &mut sup,
        ts(5_501),
        &stale,
        Some(&state_at(inside())),
        &pw(ts(5_501), V_OK),
        None,
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::PositionDegraded));
}

#[test]
fn release_while_armed_latches_claimant_lost() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.release_conn(AUTONOMY).unwrap();
    // The hold target is the last known position at release (inside(), from
    // the arming tick), not the position of any later tick.
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside_b())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    assert_eq!(
        d,
        Directive {
            setpoint: Setpoint::StationKeep { position: inside() },
            arming: ArmingState::Armed,
            conn: ConnState::Unheld,
            failsafe: Some(FailsafeCause::ClaimantLost),
            low_voltage: false,
            power_stale: false,
            stop_silent: false,
        }
    );
}

#[test]
fn release_while_disarmed_is_clean() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    nominal_tick(&mut sup, ts(0));
    sup.release_conn(AUTONOMY).unwrap();
    let d = nominal_tick(&mut sup, ts(100));
    assert_eq!(
        d,
        Directive {
            setpoint: Setpoint::Idle,
            arming: ArmingState::Disarmed,
            conn: ConnState::Unheld,
            failsafe: None,
            low_voltage: false,
            power_stale: false,
            stop_silent: false,
        }
    );
}

#[test]
fn disabled_or_degenerate_geofence_never_breaches() {
    // Disabled fence.
    let cfg = config_with_fence(
        ConnGrantDefault::Autonomy,
        GeofenceConfig {
            enabled: false,
            action: GeofenceAction::Hold,
            ring: example_ring(),
        },
    );
    let mut sup = Supervisor::new(&cfg);
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    nominal_tick(&mut sup, ts(0));
    sup.arm(AUTONOMY).unwrap();
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, None);
    assert_eq!(d.setpoint, cruise());

    // Enabled but fewer than 3 vertices: not a ring, never evaluated.
    let two = BoundedList::from_slice(&[geo(57.68, 11.89), geo(57.68, 11.92)]).unwrap();
    let cfg = config_with_fence(
        ConnGrantDefault::Autonomy,
        GeofenceConfig {
            enabled: true,
            action: GeofenceAction::Hold,
            ring: two,
        },
    );
    let mut sup = Supervisor::new(&cfg);
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    nominal_tick(&mut sup, ts(0));
    sup.arm(AUTONOMY).unwrap();
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(100), V_OK),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, None);
}

// ------------------------------------------------------------------- stops

/// AUTONOMY holds the conn and is armed, with the RC kill declared as a stop
/// source (D-037). The declaring tick reports the source released, so it
/// starts heard.
fn armed_with_rc_stop(stop_on_silence: bool) -> Supervisor {
    let mut cfg = config(ConnGrantDefault::Autonomy, GeofenceAction::Hold);
    cfg.supervisor
        .stop_sources
        .push(StopSourceConfig {
            source: StopSource::Rc,
            stop_on_silence,
        })
        .unwrap();
    let mut sup = Supervisor::new(&cfg);
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    sup.stop_report(StopSource::Rc, false, ts(0));
    nominal_tick(&mut sup, ts(0));
    sup.arm(AUTONOMY).unwrap();
    sup
}

#[test]
fn stop_disarms_whoever_holds_the_conn() {
    // No stop source declared: a stop is honored from any source anyway.
    let mut sup = armed(GeofenceAction::Hold);
    sup.stop_report(StopSource::Rc, true, ts(10));
    // At once, not at the next tick.
    assert_eq!(sup.arming(), ArmingState::Disarmed);
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = nominal_tick(&mut sup, ts(100));
    assert_eq!(d.failsafe, Some(FailsafeCause::Stop));
    assert_eq!(d.setpoint, Setpoint::Idle);
    // The conn is untouched: a stop is not a claim.
    assert_eq!(d.conn, ConnState::Held(AUTONOMY));
    assert!(!d.stop_silent);
}

/// Releasing one source does not release another: the bus cannot undo the RC
/// kill, nor the reverse.
#[test]
fn each_stop_source_releases_only_itself() {
    for (first, second) in [
        (StopSource::Rc, StopSource::External),
        (StopSource::External, StopSource::Rc),
    ] {
        let mut sup = armed(GeofenceAction::Hold);
        sup.stop_report(first, true, ts(10));
        sup.stop_report(second, true, ts(10));
        sup.stop_report(first, false, ts(20));
        assert_eq!(sup.arm(AUTONOMY), Err(ArmError::Stopped));
        sup.stop_report(second, false, ts(30));
        sup.arm(AUTONOMY).unwrap();
    }
}

#[test]
fn arm_refused_under_stop_and_release_rearms_nothing() {
    let mut sup = armed_with_rc_stop(false);
    sup.stop_report(StopSource::Rc, true, ts(10));
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::Stopped));
    // Holder-only still comes first.
    sup.register(OTHER, ts(10)).unwrap();
    assert_eq!(sup.arm(OTHER), Err(ArmError::NotHolder));

    sup.stop_report(StopSource::Rc, false, ts(20));
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = nominal_tick(&mut sup, ts(100));
    assert_eq!(d.failsafe, None);
    assert_eq!(d.arming, ArmingState::Disarmed);
    sup.arm(AUTONOMY).unwrap();
}

#[test]
fn stop_outranks_critical_voltage() {
    let mut sup = armed(GeofenceAction::Hold);
    sup.stop_report(StopSource::Rc, true, ts(10));
    sup.heartbeat(AUTONOMY, ts(100)).unwrap();
    let d = tick(
        &mut sup,
        ts(100),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(100), V_CRIT),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::Stop));
    sup.stop_report(StopSource::Rc, false, ts(110));
    let d = tick(
        &mut sup,
        ts(200),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(200), V_CRIT),
        Some(cruise()),
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::CriticalVoltage));
}

#[test]
fn silence_warns_and_stops_nothing_unless_declared() {
    let mut sup = armed_with_rc_stop(false);
    sup.stop_report(StopSource::Rc, false, ts(500));
    sup.heartbeat(AUTONOMY, ts(HB_MS)).unwrap();
    let d = nominal_tick(&mut sup, ts(HB_MS));
    assert!(!d.stop_silent);

    // Silent past the window: a warning, still armed, no cause.
    sup.heartbeat(AUTONOMY, ts(500 + HB_MS + 1)).unwrap();
    let d = nominal_tick(&mut sup, ts(500 + HB_MS + 1));
    assert!(d.stop_silent);
    assert_eq!(d.failsafe, None);
    assert_eq!(d.arming, ArmingState::Armed);
}

#[test]
fn never_heard_is_silent() {
    let mut cfg = config(ConnGrantDefault::Autonomy, GeofenceAction::Hold);
    cfg.supervisor
        .stop_sources
        .push(StopSourceConfig {
            source: StopSource::Rc,
            stop_on_silence: true,
        })
        .unwrap();
    let mut sup = Supervisor::new(&cfg);
    sup.heartbeat(AUTONOMY, ts(0)).unwrap();
    let d = nominal_tick(&mut sup, ts(0));
    assert!(d.stop_silent);
    assert_eq!(d.failsafe, Some(FailsafeCause::Stop));
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::Stopped));

    sup.stop_report(StopSource::Rc, false, ts(10));
    nominal_tick(&mut sup, ts(10));
    sup.arm(AUTONOMY).unwrap();
}

#[test]
fn stop_on_silence_disarms_and_resuming_rearms_nothing() {
    let mut sup = armed_with_rc_stop(true);
    sup.heartbeat(AUTONOMY, ts(HB_MS + 1)).unwrap();
    let d = nominal_tick(&mut sup, ts(HB_MS + 1));
    assert!(d.stop_silent);
    assert_eq!(d.failsafe, Some(FailsafeCause::Stop));
    assert_eq!(d.arming, ArmingState::Disarmed);
    assert_eq!(d.conn, ConnState::Held(AUTONOMY));

    sup.stop_report(StopSource::Rc, false, ts(HB_MS + 50));
    sup.heartbeat(AUTONOMY, ts(HB_MS + 100)).unwrap();
    let d = nominal_tick(&mut sup, ts(HB_MS + 100));
    assert!(!d.stop_silent);
    assert_eq!(d.failsafe, None);
    assert_eq!(d.arming, ArmingState::Disarmed);
}

#[test]
fn engaged_stop_holds_through_silence() {
    // Going silent while engaged releases nothing, even when silence alone
    // would only warn.
    let mut sup = armed_with_rc_stop(false);
    sup.stop_report(StopSource::Rc, true, ts(10));
    sup.heartbeat(AUTONOMY, ts(10 * HB_MS)).unwrap();
    let d = nominal_tick(&mut sup, ts(10 * HB_MS));
    assert!(d.stop_silent);
    assert_eq!(d.failsafe, Some(FailsafeCause::Stop));
    assert_eq!(sup.arm(AUTONOMY), Err(ArmError::Stopped));
}

// -------------------------------------------------------------- unregister

#[test]
fn unregister_frees_the_slot() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    for i in 1..MAX_CLAIMANTS {
        sup.register(ClaimantId(i as u16), ts(0)).unwrap();
    }
    let late = ClaimantId(MAX_CLAIMANTS as u16);
    assert_eq!(sup.register(late, ts(0)), Err(ClaimError::RegistryFull));
    sup.unregister(OTHER).unwrap();
    sup.register(late, ts(1)).unwrap();
    // Gone means gone: the next call from it is an unregistered one.
    assert_eq!(
        sup.request_conn(OTHER, Axes::NONE, ts(2)),
        Err(ClaimError::Unregistered)
    );
    assert_eq!(sup.unregister(OTHER), Err(ClaimError::Unregistered));
}

#[test]
fn autonomy_cannot_unregister() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::Autonomy, GeofenceAction::Hold));
    assert_eq!(sup.unregister(AUTONOMY), Err(ClaimError::Permanent));
    assert_eq!(sup.conn(), ConnState::Held(AUTONOMY));
}

#[test]
fn holder_unregistering_while_armed_releases_and_holds_station() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    sup.register(OTHER, ts(0)).unwrap();
    sup.request_conn(OTHER, Axes::NONE, ts(0)).unwrap();
    nominal_tick(&mut sup, ts(0));
    sup.arm(OTHER).unwrap();

    sup.unregister(OTHER).unwrap();
    assert_eq!(sup.conn(), ConnState::Unheld);
    let d = nominal_tick(&mut sup, ts(10));
    assert_eq!(d.failsafe, Some(FailsafeCause::ClaimantLost));
    assert_eq!(d.setpoint, Setpoint::StationKeep { position: inside() });
}

#[test]
fn holder_unregistering_while_disarmed_just_releases() {
    let mut sup = Supervisor::new(&config(ConnGrantDefault::None, GeofenceAction::Hold));
    sup.register(OTHER, ts(0)).unwrap();
    sup.request_conn(OTHER, Axes::NONE, ts(0)).unwrap();
    sup.unregister(OTHER).unwrap();
    assert_eq!(sup.conn(), ConnState::Unheld);
    let d = nominal_tick(&mut sup, ts(10));
    assert_eq!(d.failsafe, None);
}

// ------------------------------------------------- orders and streams (D-041)

const STALE_MS: u64 = 500; // stream_stale_after

fn effort(surge_n: f64, yaw_nm: f64) -> Setpoint {
    Setpoint::DirectEffort(ForceDemand {
        surge_n,
        sway_n: 0.0,
        yaw_nm,
    })
}

/// One nominal tick that gives no order.
fn quiet_tick(sup: &mut Supervisor, ms: u64) -> Directive {
    tick(
        sup,
        ts(ms),
        &nominal(),
        Some(&state_at(inside())),
        &pw(ts(ms), V_OK),
        None,
    )
}

/// `AUTONOMY` holds an armed vessel under `cruise()`, `OTHER` is registered.
fn cruising() -> Supervisor {
    let mut sup = armed(GeofenceAction::Hold);
    sup.register(OTHER, ts(0)).unwrap();
    assert_eq!(quiet_tick(&mut sup, 0).setpoint, cruise());
    sup
}

/// `cruising`, with both streams of the holder connected and heard at t=0.
fn steering() -> Supervisor {
    let mut sup = cruising();
    sup.connect(AUTONOMY, Axes::ALL, ts(0)).unwrap();
    sup.sample(AUTONOMY, Axis::Surge, 10.0, ts(0));
    sup.sample(AUTONOMY, Axis::Yaw, -5.0, ts(0));
    sup
}

#[test]
fn order_survives_a_handover_and_a_take() {
    let mut sup = cruising();
    sup.hand_over(AUTONOMY, OTHER, Axes::NONE, ts(1)).unwrap();
    let d = quiet_tick(&mut sup, 1);
    assert_eq!(d.conn, ConnState::Held(OTHER));
    assert_eq!((d.setpoint, d.failsafe), (cruise(), None));

    let cfg = config_with_priorities(ConnGrantDefault::Autonomy, &[(OTHER, 1)]);
    let mut sup = Supervisor::new(&cfg);
    sup.register(OTHER, ts(0)).unwrap();
    nominal_tick(&mut sup, ts(0));
    sup.arm(AUTONOMY).unwrap();
    sup.request_conn(OTHER, Axes::NONE, ts(1)).unwrap();
    for ms in [1, 5_000, 10_000] {
        sup.heartbeat(OTHER, ts(ms)).unwrap();
        assert_eq!(quiet_tick(&mut sup, ms).setpoint, cruise());
    }
}

#[test]
fn hand_over_needs_the_holder_and_a_registered_receiver() {
    let mut sup = cruising();
    assert_eq!(
        sup.hand_over(OTHER, OTHER, Axes::NONE, ts(1)),
        Err(ClaimError::NotHolder)
    );
    // A refusal costs the holder nothing.
    assert_eq!(
        sup.hand_over(AUTONOMY, ClaimantId(9), Axes::NONE, ts(1)),
        Err(ClaimError::Unregistered)
    );
    let d = quiet_tick(&mut sup, 1);
    assert_eq!((d.conn, d.setpoint), (ConnState::Held(AUTONOMY), cruise()));
}

#[test]
fn hand_over_counts_as_the_new_holders_heartbeat() {
    let mut sup = cruising();
    sup.heartbeat(AUTONOMY, ts(5_000)).unwrap();
    sup.hand_over(AUTONOMY, OTHER, Axes::NONE, ts(5_000))
        .unwrap();
    assert_eq!(quiet_tick(&mut sup, 5_000).conn, ConnState::Held(OTHER));
}

/// None of the ways an order ends leaves it to come back, nor lets streams
/// connected afterwards keep it.
#[test]
fn an_ended_order_never_resumes() {
    type End = fn(&mut Supervisor) -> u64;
    let ends: [(&str, End); 6] = [
        ("release", |sup| {
            sup.release_conn(AUTONOMY).unwrap();
            1
        }),
        ("unregister", |sup| {
            sup.hand_over(AUTONOMY, OTHER, Axes::NONE, ts(1)).unwrap();
            sup.unregister(OTHER).unwrap();
            1
        }),
        ("loss", |sup| {
            quiet_tick(sup, HB_MS + 1);
            HB_MS + 1
        }),
        ("stop", |sup| {
            sup.stop_report(StopSource::External, true, ts(1));
            sup.stop_report(StopSource::External, false, ts(1));
            1
        }),
        ("disarm", |sup| {
            sup.disarm(AUTONOMY).unwrap();
            1
        }),
        ("critical voltage", |sup| {
            for (ms, v) in [(1, V_CRIT), (2, V_OK)] {
                tick(
                    sup,
                    ts(ms),
                    &nominal(),
                    Some(&state_at(inside())),
                    &pw(ts(ms), v),
                    None,
                );
            }
            2
        }),
    ];
    for (what, end) in ends {
        for axes in [Axes::NONE, Axes::ALL] {
            let mut sup = cruising();
            let ms = end(&mut sup);
            let _ = sup.request_conn(AUTONOMY, Axes::NONE, ts(ms));
            assert_eq!(sup.conn(), ConnState::Held(AUTONOMY), "{what}");
            sup.arm(AUTONOMY).unwrap();
            sup.connect(AUTONOMY, axes, ts(ms)).unwrap();
            let d = quiet_tick(&mut sup, ms + 1);
            assert_eq!(d.arming, ArmingState::Armed, "{what}");
            let neutral = if axes == Axes::NONE {
                Setpoint::Idle
            } else {
                effort(0.0, 0.0)
            };
            assert_eq!(d.setpoint, neutral, "{what}");
        }
    }
}

/// The streams that ended an order do not keep it past a disarm.
#[test]
fn disarming_ends_a_kept_order() {
    let mut sup = cruising();
    sup.connect(AUTONOMY, Axes::ALL, ts(0)).unwrap();
    sup.disarm(AUTONOMY).unwrap();
    sup.arm(AUTONOMY).unwrap();
    assert_eq!(quiet_tick(&mut sup, 1).setpoint, effort(0.0, 0.0));
}

/// An order given while disarmed starts on arming, for whoever gave it only.
#[test]
fn arming_never_starts_another_holders_order() {
    for hand_over in [false, true] {
        let mut sup = cruising();
        sup.disarm(AUTONOMY).unwrap();
        sup.order(AUTONOMY, cruise()).unwrap();
        let holder = if hand_over {
            sup.hand_over(AUTONOMY, OTHER, Axes::NONE, ts(1)).unwrap();
            OTHER
        } else {
            AUTONOMY
        };
        sup.arm(holder).unwrap();
        let expected = if hand_over { Setpoint::Idle } else { cruise() };
        assert_eq!(quiet_tick(&mut sup, 1).setpoint, expected);
    }
}

/// A failsafe that leaves the vessel armed interrupts the order; it does not
/// end it.
#[test]
fn an_order_outlasts_an_interrupting_failsafe() {
    let mut sup = cruising();
    let d = tick(
        &mut sup,
        ts(1),
        &nominal(),
        Some(&state_at(outside())),
        &pw(ts(1), V_OK),
        None,
    );
    assert_eq!(d.failsafe, Some(FailsafeCause::GeofenceBreach));
    assert_eq!(quiet_tick(&mut sup, 2).setpoint, cruise());
}

/// A stop judged from silence ends the order like any other.
#[test]
fn a_silence_stop_ends_the_order() {
    let mut sup = armed_with_rc_stop(true);
    nominal_tick(&mut sup, ts(0));
    sup.heartbeat(AUTONOMY, ts(HB_MS + 1)).unwrap();
    let d = quiet_tick(&mut sup, HB_MS + 1);
    assert_eq!(d.failsafe, Some(FailsafeCause::Stop));
    sup.stop_report(StopSource::Rc, false, ts(HB_MS + 2));
    quiet_tick(&mut sup, HB_MS + 2);
    sup.arm(AUTONOMY).unwrap();
    let d = quiet_tick(&mut sup, HB_MS + 2);
    assert_eq!((d.arming, d.setpoint), (ArmingState::Armed, Setpoint::Idle));
}

#[test]
fn only_the_holder_steers_and_not_under_a_stop() {
    let mut sup = cruising();
    assert_eq!(sup.order(OTHER, Setpoint::Idle), Err(HelmError::NotHolder));
    assert_eq!(
        sup.connect(OTHER, Axes::ALL, ts(1)),
        Err(HelmError::NotHolder)
    );
    sup.stop_report(StopSource::Rc, true, ts(1));
    assert_eq!(sup.order(AUTONOMY, cruise()), Err(HelmError::Stopped));
    assert_eq!(
        sup.connect(AUTONOMY, Axes::ALL, ts(1)),
        Err(HelmError::Stopped)
    );
}

#[test]
fn streams_keep_the_order_they_end_until_they_speak() {
    let mut sup = cruising();
    sup.connect(AUTONOMY, Axes::ALL, ts(0)).unwrap();
    assert_eq!(quiet_tick(&mut sup, STALE_MS).setpoint, cruise());
    sup.sample(AUTONOMY, Axis::Surge, 10.0, ts(STALE_MS));
    assert_eq!(quiet_tick(&mut sup, STALE_MS).setpoint, effort(10.0, 0.0));

    // Never spoken: neutral once past the window.
    let mut sup = cruising();
    sup.connect(AUTONOMY, Axes::ALL, ts(0)).unwrap();
    assert_eq!(
        quiet_tick(&mut sup, STALE_MS + 1).setpoint,
        effort(0.0, 0.0)
    );
}

/// The old holder's efforts drive until the new streams speak, each no longer
/// than it would have under the old holder.
#[test]
fn a_transfer_with_streams_leaves_no_gap() {
    let mut sup = steering();
    sup.sample(AUTONOMY, Axis::Yaw, -6.0, ts(400));
    sup.hand_over(AUTONOMY, OTHER, Axes::ALL, ts(450)).unwrap();
    assert_eq!(quiet_tick(&mut sup, STALE_MS).setpoint, effort(10.0, -6.0));
    sup.sample(OTHER, Axis::Yaw, 2.0, ts(STALE_MS));
    assert_eq!(quiet_tick(&mut sup, STALE_MS).setpoint, effort(10.0, 2.0));
    assert_eq!(
        quiet_tick(&mut sup, STALE_MS + 1).setpoint,
        effort(0.0, 2.0)
    );
    // Its own window: a heartbeat from the transfer, not from the old sample.
    sup.sample(OTHER, Axis::Yaw, 2.0, ts(HB_MS + 450));
    assert_eq!(
        quiet_tick(&mut sup, HB_MS + 450).conn,
        ConnState::Held(OTHER)
    );
    assert_eq!(quiet_tick(&mut sup, HB_MS + 451).conn, ConnState::Unheld);

    // An axis the new holder does not connect is neutral at once.
    let mut sup = steering();
    let yaw = Axes {
        yaw: true,
        ..Axes::NONE
    };
    sup.hand_over(AUTONOMY, OTHER, yaw, ts(1)).unwrap();
    assert_eq!(quiet_tick(&mut sup, 1).setpoint, effort(0.0, -5.0));
}

/// A station that repeats its mapping while its streams are dead.
#[test]
fn connecting_again_keeps_nothing_alive() {
    for speak in [true, false] {
        let mut sup = if speak { steering() } else { cruising() };
        for ms in (0..=HB_MS).step_by(100) {
            sup.connect(AUTONOMY, Axes::ALL, ts(ms)).unwrap();
            let d = quiet_tick(&mut sup, ms);
            let kept = if speak { effort(10.0, -5.0) } else { cruise() };
            let expected = if ms <= STALE_MS {
                kept
            } else {
                effort(0.0, 0.0)
            };
            assert_eq!(d.setpoint, expected, "speak {speak}, {ms} ms");
        }
        assert_eq!(quiet_tick(&mut sup, HB_MS + 1).conn, ConnState::Unheld);
    }

    // Nor do orders kept by streams come back through a chain of holders.
    let mut sup = cruising();
    sup.connect(AUTONOMY, Axes::ALL, ts(0)).unwrap();
    sup.hand_over(AUTONOMY, OTHER, Axes::ALL, ts(STALE_MS))
        .unwrap();
    assert_eq!(quiet_tick(&mut sup, STALE_MS).setpoint, cruise());
    assert_eq!(
        quiet_tick(&mut sup, STALE_MS + 1).setpoint,
        effort(0.0, 0.0)
    );
}

#[test]
fn connecting_again_costs_a_live_stream_nothing() {
    let mut sup = steering();
    sup.connect(AUTONOMY, Axes::ALL, ts(1)).unwrap();
    sup.sample(AUTONOMY, Axis::Surge, 11.0, ts(1));
    assert_eq!(quiet_tick(&mut sup, 1).setpoint, effort(11.0, -5.0));
}

/// RC takes with its sticks in the same step, so a take that then stays
/// silent steers nothing on the old holder's order.
#[test]
fn a_take_with_streams_ends_the_order() {
    let cfg = config_with_priorities(ConnGrantDefault::Autonomy, &[(OTHER, 1)]);
    let mut sup = Supervisor::new(&cfg);
    sup.register(OTHER, ts(0)).unwrap();
    quiet_tick(&mut sup, 0);
    sup.arm(AUTONOMY).unwrap();
    nominal_tick(&mut sup, ts(0));
    sup.request_conn(OTHER, Axes::ALL, ts(1)).unwrap();
    sup.sample(OTHER, Axis::Surge, 0.0, ts(1));
    assert_eq!(quiet_tick(&mut sup, 1).setpoint, effort(0.0, 0.0));

    // Under a stop it takes the conn and steers nothing.
    let mut sup = Supervisor::new(&cfg);
    sup.register(OTHER, ts(0)).unwrap();
    sup.stop_report(StopSource::External, true, ts(0));
    sup.request_conn(OTHER, Axes::ALL, ts(1)).unwrap();
    assert_eq!(sup.conn(), ConnState::Held(OTHER));
    assert!(!sup.connected(OTHER));
    assert_eq!(
        sup.hand_over(OTHER, AUTONOMY, Axes::NONE, ts(1)),
        Err(ClaimError::Stopped)
    );
}

#[test]
fn a_transfer_disconnects_the_old_holders_streams() {
    let mut sup = steering();
    sup.hand_over(AUTONOMY, OTHER, Axes::NONE, ts(1)).unwrap();
    sup.sample(AUTONOMY, Axis::Surge, 10.0, ts(1));
    sup.sample(OTHER, Axis::Surge, 10.0, ts(1));
    assert_eq!(quiet_tick(&mut sup, 1).setpoint, Setpoint::Idle);
}

#[test]
fn a_stale_stream_is_neutral_and_comes_back() {
    let mut sup = steering();
    sup.sample(AUTONOMY, Axis::Yaw, -5.0, ts(STALE_MS));
    assert_eq!(quiet_tick(&mut sup, STALE_MS).setpoint, effort(10.0, -5.0));
    let d = quiet_tick(&mut sup, STALE_MS + 1);
    assert_eq!(d.setpoint, effort(0.0, -5.0));
    assert_eq!(d.conn, ConnState::Held(AUTONOMY));
    sup.sample(AUTONOMY, Axis::Surge, 7.0, ts(STALE_MS + 2));
    assert_eq!(
        quiet_tick(&mut sup, STALE_MS + 2).setpoint,
        effort(7.0, -5.0)
    );
}

/// One silent stream loses the holder, whatever else it sends.
#[test]
fn a_silent_stream_loses_the_holder() {
    for connected_only in [false, true] {
        let mut sup = if connected_only {
            let mut sup = cruising();
            sup.connect(AUTONOMY, Axes::ALL, ts(0)).unwrap();
            sup
        } else {
            steering()
        };
        sup.heartbeat(AUTONOMY, ts(HB_MS)).unwrap();
        sup.sample(AUTONOMY, Axis::Yaw, -5.0, ts(HB_MS));
        // The axis is gone but the window is not quite up.
        assert_eq!(quiet_tick(&mut sup, HB_MS).conn, ConnState::Held(AUTONOMY));
        let d = quiet_tick(&mut sup, HB_MS + 1);
        assert_eq!(d.conn, ConnState::Unheld);
        assert_eq!(d.failsafe, Some(FailsafeCause::ClaimantLost));
        // A grant brings nothing back.
        sup.request_conn(AUTONOMY, Axes::NONE, ts(HB_MS + 2))
            .unwrap();
        assert_eq!(
            quiet_tick(&mut sup, HB_MS + 2).setpoint,
            Setpoint::Idle,
            "connected_only {connected_only}"
        );
    }
}

/// Keelson: a stop removes the connections, and the owner stays the owner.
#[test]
fn under_a_stop_streams_only_prove_the_holder_alive() {
    let mut sup = steering();
    sup.stop_report(StopSource::External, true, ts(1));
    for ms in [HB_MS, 2 * HB_MS, 3 * HB_MS] {
        sup.sample(AUTONOMY, Axis::Surge, 10.0, ts(ms));
        assert_eq!(quiet_tick(&mut sup, ms).conn, ConnState::Held(AUTONOMY));
    }
    sup.stop_report(StopSource::External, false, ts(3 * HB_MS));
    sup.arm(AUTONOMY).unwrap();
    sup.sample(AUTONOMY, Axis::Surge, 10.0, ts(3 * HB_MS));
    assert_eq!(quiet_tick(&mut sup, 3 * HB_MS).setpoint, Setpoint::Idle);
    assert!(!sup.connected(AUTONOMY));
}

#[test]
fn orders_wait_for_the_streams_to_be_disconnected() {
    let mut sup = steering();
    assert_eq!(sup.order(AUTONOMY, cruise()), Err(HelmError::Streaming));
    sup.connect(AUTONOMY, Axes::NONE, ts(1)).unwrap();
    // The order the streams ended does not resume.
    assert_eq!(quiet_tick(&mut sup, 1).setpoint, Setpoint::Idle);
    sup.order(AUTONOMY, cruise()).unwrap();
    // Nothing to disconnect leaves an order alone.
    sup.connect(AUTONOMY, Axes::NONE, ts(2)).unwrap();
    assert_eq!(quiet_tick(&mut sup, 2).setpoint, cruise());
}

#[test]
fn a_non_finite_sample_is_no_sample() {
    let mut sup = steering();
    sup.sample(AUTONOMY, Axis::Surge, f64::NAN, ts(1));
    assert_eq!(quiet_tick(&mut sup, 1).setpoint, effort(10.0, -5.0));
    for ms in [400, 800, 1200] {
        sup.sample(AUTONOMY, Axis::Yaw, -5.0, ts(ms));
        sup.sample(AUTONOMY, Axis::Surge, f64::INFINITY, ts(ms));
    }
    assert_eq!(quiet_tick(&mut sup, 1200).conn, ConnState::Unheld);
}

/// What goes with an order without being one, such as a cruise speed, is told
/// when to go.
#[test]
fn orders_ended_counts_every_ending() {
    let mut sup = cruising();
    let mut seen = sup.orders_ended();
    let mut ended = |sup: &Supervisor| {
        let before = std::mem::replace(&mut seen, sup.orders_ended());
        before != sup.orders_ended()
    };
    // A new order, a tick and a transfer under way leave it alone.
    sup.order(AUTONOMY, cruise()).unwrap();
    quiet_tick(&mut sup, 1);
    sup.hand_over(AUTONOMY, OTHER, Axes::NONE, ts(1)).unwrap();
    assert!(!ended(&sup));
    assert_eq!(sup.standing_order(), Some(cruise()));

    sup.connect(OTHER, Axes::ALL, ts(1)).unwrap();
    assert!(ended(&sup), "streams");
    assert_eq!(sup.standing_order(), None);
    sup.connect(OTHER, Axes::NONE, ts(1)).unwrap();
    ended(&sup);
    // The new holder must not steer by what the old one had set up.
    sup.hand_over(OTHER, AUTONOMY, Axes::NONE, ts(1)).unwrap();
    assert!(ended(&sup), "a transfer with no order in force");
    sup.disarm(AUTONOMY).unwrap();
    assert!(ended(&sup), "disarm");
    sup.stop_report(StopSource::Rc, true, ts(1));
    assert!(ended(&sup), "stop");
    sup.stop_report(StopSource::Rc, false, ts(1));
    sup.release_conn(AUTONOMY).unwrap();
    assert!(ended(&sup), "release");
}

/// A stream from before a stop is no sign of life after it.
#[test]
fn a_disconnected_stream_proves_nothing() {
    let mut sup = steering();
    sup.stop_report(StopSource::External, true, ts(1));
    sup.sample(AUTONOMY, Axis::Surge, 10.0, ts(900));
    sup.stop_report(StopSource::External, false, ts(900));
    sup.order(AUTONOMY, cruise()).unwrap();
    sup.sample(AUTONOMY, Axis::Surge, 10.0, ts(1_500));
    assert_eq!(
        quiet_tick(&mut sup, 900 + HB_MS).conn,
        ConnState::Held(AUTONOMY)
    );
    assert_eq!(quiet_tick(&mut sup, 901 + HB_MS).conn, ConnState::Unheld);
}

#[test]
fn disconnecting_is_not_a_heartbeat() {
    let mut sup = cruising();
    sup.connect(AUTONOMY, Axes::NONE, ts(900)).unwrap();
    assert_eq!(quiet_tick(&mut sup, HB_MS + 1).conn, ConnState::Unheld);
}
