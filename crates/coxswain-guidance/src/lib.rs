//! Guidance: one control tick from the effective setpoint (the supervisor's
//! directive) plus the current state estimate to a generalized force demand.
//! Allocation to physical actuators is downstream (D-021).
//!
//! LOS path following with waypoint sequencing, heading and speed control,
//! station-keeping licensed by the vessel's actuation capability (D-026): a
//! hull with sway authority gets the two-zone DP-style point hold, one
//! without gets drift-and-reapproach instead, since chasing a point hold it
//! cannot deliver just wastes the analysis. Pure except for path progress:
//! the current segment index, the station-keeping hold heading, and the
//! drift/approach regime persist across ticks. A changed setpoint resets the
//! last two; only a different path resets the segment.

#![no_std]

use core::f64::consts::PI;

use coxswain_contract::{
    ActuationCapability, BoundedList, ForceDemand, Fossen3DofParams, GeoPoint, GuidanceReference,
    ModelParams, Setpoint, Timestamp, VesselConfig, VesselState,
};
use coxswain_model::LocalFrame;

// Provisional v1 constants at example-vessel scale, one block so retuning after
// the system identification campaign touches one place.

/// Output saturation, roughly what the example vessel's thrusters
/// can deliver.
const MAX_SURGE_N: f64 = 200.0;
const MAX_SWAY_N: f64 = 200.0;
const MAX_YAW_NM: f64 = 150.0;

/// Heading loop design point: ~0.5 rad/s natural frequency, critical
/// damping.
const WN_PSI_RADPS: f64 = 0.5;
const ZETA_PSI: f64 = 1.0;

/// A turn order's heading reference leads the heading by at most the error
/// at which the yaw demand saturates, and never by a quarter turn or more:
/// past half a turn the wrapped error flips sign (D-039).
const MAX_TURN_LEAD_RAD: f64 = PI / 2.0;
/// A previous tick's heading reference older than this is stale (guidance
/// did not run, as while disarmed); a turn order then starts from the
/// heading.
const REFERENCE_GAP_S: f64 = 1.0;

/// Surge speed-error time constant when Fossen coefficients are available.
const TAU_U_S: f64 = 2.0;

/// Fallback heading gains under ConstantVelocity: what the Fossen branch
/// derived for the example vessel before D-042, yaw inertia
/// Izz - N_rdot = 175 kg m^2 (kp = 175 * 0.5^2, kd = 2 * 1 * 0.5 * 175).
const FALLBACK_KP_PSI: f64 = 43.75;
const FALLBACK_KD_PSI: f64 = 175.0;

/// Fallback surge gain under ConstantVelocity: without a damping
/// coefficient there is no feedforward, and pure P leaves a steady-state
/// error of -x_u * u_ref / (kp_u - x_u); the stiffer gain keeps it small.
const FALLBACK_KP_U: f64 = 300.0;

/// LOS lookahead distance.
const LOS_LOOKAHEAD_M: f64 = 10.0;
/// A waypoint counts as reached inside this radius.
const ACCEPT_RADIUS_M: f64 = 5.0;

/// Station-keeping zone boundary and far-zone approach speed law.
const NEAR_ZONE_M: f64 = 5.0;
const APPROACH_GAIN_PER_S: f64 = 0.3;
const APPROACH_MAX_MPS: f64 = 1.5;

/// Drift-and-reapproach hold for a hull without sway authority (D-026).
/// Inside this radius, guidance goes quiet and lets the vessel drift rather
/// than fight for a point hold it cannot deliver; set inside ACCEPT_RADIUS_M
/// so a vessel arriving under the ordinary waypoint-acceptance story is
/// already close enough to drift sensibly.
const DRIFT_RADIUS_M: f64 = 4.0;
/// Outside this radius, drifting hands back to an active transit leg. Kept
/// well clear of DRIFT_RADIUS_M so hysteresis between the two prevents
/// limit-cycling between quiet and transit at a single boundary.
const REAPPROACH_RADIUS_M: f64 = 10.0;
/// Minimum commanded surge speed while approaching an underactuated
/// station-keep target. Rudder authority scales with u^2 (D-026): arriving
/// at creep speed means arriving with no flow over the rudder to steer.
const STEERAGE_MPS: f64 = 0.4;

/// Near-zone position P gain and velocity damping. Sized against the
/// Example-vessel surge inertia (m - X_udot = 228 kg) for ~0.3 rad/s and roughly
/// critical damping; sway leans on the plant's own strong damping.
const KP_POS_N_PER_M: f64 = 20.0;
const KD_SURGE_N_PER_MPS: f64 = 100.0;
const KD_SWAY_N_PER_MPS: f64 = 50.0;

const ZERO_DEMAND: ForceDemand = ForceDemand {
    surge_n: 0.0,
    sway_n: 0.0,
    yaw_nm: 0.0,
};

#[derive(Copy, Clone, Debug)]
struct Gains {
    kp_psi: f64,
    /// The yaw damping the heading loop is designed to have: under Fossen,
    /// the controller supplies what the hull does not (`SwayYaw`).
    kd_psi: f64,
    /// The hull's sway-yaw dynamics on a straight run; None under the
    /// fallback, which knows no hull, so kd_psi is the gain itself.
    sway_yaw: Option<SwayYaw>,
    kp_u: f64,
    /// Surge feedforward per m/s of speed reference; -x_u under Fossen,
    /// zero under the fallback.
    ff_u: f64,
}

/// The model's sway-yaw block linearized about a straight run at surge u,
/// the same terms coxswain-model integrates (D-042): N(u) [v r]' with
///   N_vv = d_v - u+ Y_uv          N_vr = m_u u - u+ Y_ur
///   N_rv = (m_v - m_u) u - u+ N_uv  N_rr = d_r + m_s u - u+ N_ur
/// where u+ = max(u, 0), m_s the symmetrized sway-yaw inertia, and the
/// m_u, m_v, m_s terms the Coriolis part (the Munk moment is N_rv's).
#[derive(Copy, Clone, Debug)]
struct SwayYaw {
    d_v: f64,
    d_r: f64,
    m_u: f64,
    m_v: f64,
    m_s: f64,
    y_uv: f64,
    y_ur: f64,
    n_uv: f64,
    n_ur: f64,
}

impl SwayYaw {
    fn new(p: &Fossen3DofParams) -> Self {
        Self {
            d_v: -p.y_v,
            d_r: -p.n_r,
            m_u: p.mass_kg - p.x_udot,
            m_v: p.mass_kg - p.y_vdot,
            m_s: p.mass_kg * p.x_g_m - 0.5 * (p.y_rdot + p.n_vdot),
            y_uv: p.y_uv,
            y_ur: p.y_ur,
            n_uv: p.n_uv,
            n_ur: p.n_ur,
        }
    }

    /// The hull's own yaw damping at surge u once sway has settled: N_rr,
    /// less what sway takes away (the Schur complement of the block).
    /// Negative where the hull is unstable on a straight course.
    fn yaw_damping(&self, u: f64) -> f64 {
        let a = u.max(0.0);
        let n_vv = self.d_v - a * self.y_uv;
        let n_vr = self.m_u * u - a * self.y_ur;
        let n_rv = (self.m_v - self.m_u) * u - a * self.n_uv;
        let n_rr = self.d_r + self.m_s * u - a * self.n_ur;
        if n_vv > 0.0 {
            n_rr - n_rv * n_vr / n_vv
        } else {
            n_rr
        }
    }
}

pub struct Guidance {
    gains: Gains,
    /// What the effector table can deliver (D-026); carried data, not
    /// derived here, so guidance stays testable with hand-built values.
    capability: ActuationCapability,
    /// Last setpoint seen; a change resets path progress, hold heading, and
    /// the drift/approach regime.
    last: Option<Setpoint>,
    /// FollowPath progress: the active segment runs path[seg] -> path[seg+1].
    seg: usize,
    /// The path `seg` is progress on. Kept through other setpoints, so that a
    /// failsafe or a change of speed does not restart it.
    path: Option<BoundedList<GeoPoint, 16>>,
    /// Station-keeping near zone: heading captured on zone entry and held.
    hold_heading: Option<f64>,
    /// When guidance last ran, so a turn order can continue from the
    /// heading reference of that tick.
    last_tick: Option<Timestamp>,
    /// How far a turn order's reference may lead the heading.
    max_turn_lead_rad: f64,
    /// Drift-and-reapproach regime for a hull without sway authority: true
    /// once inside DRIFT_RADIUS_M, false once outside REAPPROACH_RADIUS_M,
    /// unchanged between the two (hysteresis).
    drifting: bool,
    /// What the loops closed on in the last tick (D-036). Rewritten every
    /// tick, recorded where the heading and speed laws run.
    reference: GuidanceReference,
}

impl Guidance {
    pub fn new(config: &VesselConfig, capability: ActuationCapability) -> Self {
        let gains = match config.estimator.model {
            ModelParams::Fossen3Dof(p) => {
                // Yaw loop N = kp e - kd r on I r_dot = N - d(u) r, with I
                // the yaw inertia once sway follows (the Schur complement
                // of M's sway-yaw block) and d(u) the hull's own yaw
                // damping at that speed once sway has settled (`SwayYaw`):
                // wn = sqrt(kp / I) gives kp = I wn^2, and
                // 2 zeta wn I = kd + d(u) gives the damping to supply.
                // Where the Munk moment wins, d(u) is negative and the
                // controller makes up for it, from the gyro: feeding the
                // sway estimate forward held no better than 2.5 degrees, as
                // it carries heading-estimate error (diary 2026-12-12).
                //
                // The two limits do not hold together: sway is not much
                // faster than wn. The loop is stable at every speed but
                // slower than designed, most astern; the closed-loop test
                // pins what it achieves. Tuning on the whole sway-yaw
                // block waits for identification.
                let m_v = p.mass_kg - p.y_vdot;
                let m_c = p.mass_kg * p.x_g_m - 0.5 * (p.y_rdot + p.n_vdot);
                let i_r = p.izz_kg_m2 - p.n_rdot - m_c * m_c / m_v;
                let kp_psi = i_r * WN_PSI_RADPS * WN_PSI_RADPS;
                let kd_psi = 2.0 * ZETA_PSI * WN_PSI_RADPS * i_r;
                // Surge loop with ff = -X_u u_ref cancelling steady damping:
                // (m - X_udot) e_dot = -(kp_u - X_u) e, so kp_u sets the
                // error time constant tau = (m - X_udot) / (kp_u - X_u).
                let kp_u = ((p.mass_kg - p.x_udot) / TAU_U_S + p.x_u).max(0.0);
                Gains {
                    kp_psi,
                    kd_psi,
                    sway_yaw: Some(SwayYaw::new(&p)),
                    kp_u,
                    ff_u: -p.x_u,
                }
            }
            ModelParams::ConstantVelocity => Gains {
                kp_psi: FALLBACK_KP_PSI,
                kd_psi: FALLBACK_KD_PSI,
                sway_yaw: None,
                kp_u: FALLBACK_KP_U,
                ff_u: 0.0,
            },
        };
        let saturating_error = if gains.kp_psi > 0.0 {
            MAX_YAW_NM / gains.kp_psi
        } else {
            MAX_TURN_LEAD_RAD
        };
        Self {
            gains,
            capability,
            last: None,
            seg: 0,
            path: None,
            hold_heading: None,
            last_tick: None,
            max_turn_lead_rad: saturating_error.min(MAX_TURN_LEAD_RAD),
            drifting: false,
            reference: GuidanceReference::default(),
        }
    }

    /// The heading and surge references closed on in the last tick (D-036).
    /// Says nothing about ticks guidance did not run, such as while
    /// disarmed; the caller owns that.
    pub fn reference(&self) -> GuidanceReference {
        self.reference
    }

    /// The leg of the path followed in the last tick, from `path[leg]` to the
    /// next point; at the final point, the last index. `None` if the last tick
    /// followed no path.
    pub fn leg(&self) -> Option<usize> {
        match self.last {
            Some(Setpoint::FollowPath { .. }) => Some(self.seg),
            _ => None,
        }
    }

    /// One control tick: the effective setpoint plus the current state
    /// estimate, out comes the force demand. Pure except for path progress.
    pub fn tick(&mut self, setpoint: &Setpoint, state: &VesselState) -> ForceDemand {
        if self.last != Some(*setpoint) {
            self.last = Some(*setpoint);
            self.hold_heading = None;
            self.drifting = false;
        }
        // The previous tick's heading reference, if it is recent enough to
        // continue from, with the time since.
        let previous = match self.last_tick {
            Some(t) => {
                let dt = state.t.saturating_duration_since(t).as_secs_f64();
                self.reference
                    .heading_rad
                    .filter(|_| dt <= REFERENCE_GAP_S)
                    .map(|psi| (psi, dt))
            }
            None => None,
        };
        self.last_tick = Some(state.t);
        self.reference = GuidanceReference::default();
        let demand = match setpoint {
            Setpoint::Idle => ZERO_DEMAND,
            Setpoint::HeadingSpeed {
                heading_rad,
                speed_mps,
            } => ForceDemand {
                surge_n: self.surge_demand(*speed_mps, state.velocity.surge_mps),
                sway_n: 0.0,
                yaw_nm: self.yaw_demand(*heading_rad, state),
            },
            Setpoint::TurnRateSpeed {
                rate_radps,
                speed_mps,
            } => {
                let psi = state.pose.heading_rad;
                let advanced = match previous {
                    Some((psi_ref, dt)) => psi_ref + rate_radps * dt,
                    None => psi,
                };
                let lead =
                    wrap_pi(advanced - psi).clamp(-self.max_turn_lead_rad, self.max_turn_lead_rad);
                self.reference.yaw_rate_radps = Some(*rate_radps);
                ForceDemand {
                    surge_n: self.surge_demand(*speed_mps, state.velocity.surge_mps),
                    sway_n: 0.0,
                    yaw_nm: self.yaw_demand_at_rate(psi + lead, *rate_radps, state),
                }
            }
            Setpoint::StationKeep { position } => self.station_keep(*position, state),
            Setpoint::FollowPath { path, speed_mps } => {
                if self.path != Some(*path) {
                    self.path = Some(*path);
                    self.seg = 0;
                }
                self.follow_path(path.as_slice(), *speed_mps, state)
            }
            // Manual helm: no control law, the demanded tau goes straight to
            // the actuator command, subject to the same output clamp as any
            // other setpoint (D-025).
            Setpoint::DirectEffort(tau) => *tau,
        };
        saturate(demand)
    }

    /// PD on heading error against yaw rate; gains derived in `new`.
    fn yaw_demand(&mut self, psi_ref: f64, state: &VesselState) -> f64 {
        self.yaw_demand_at_rate(psi_ref, 0.0, state)
    }

    /// The heading loop against a moving reference: the damping term acts
    /// on the yaw rate's error from the reference's own rate (D-039).
    fn yaw_demand_at_rate(&mut self, psi_ref: f64, rate_ref: f64, state: &VesselState) -> f64 {
        self.reference.heading_rad = Some(wrap_pi(psi_ref));
        let kd = self.kd_psi_at(state.velocity.surge_mps);
        self.gains.kp_psi * wrap_pi(psi_ref - state.pose.heading_rad)
            - kd * (state.velocity.yaw_rate_radps - rate_ref)
    }

    /// The yaw damping to supply at surge u: the design damping less what
    /// the hull has of its own, never negative (see `new`). Without a surge
    /// estimate, the design damping.
    fn kd_psi_at(&self, u: f64) -> f64 {
        match &self.gains.sway_yaw {
            Some(hull) if u.is_finite() => (self.gains.kd_psi - hull.yaw_damping(u)).max(0.0),
            _ => self.gains.kd_psi,
        }
    }

    /// P on speed error plus damping-balance feedforward (see `new`).
    fn surge_demand(&mut self, u_ref: f64, u: f64) -> f64 {
        self.reference.surge_mps = Some(u_ref);
        self.gains.kp_u * (u_ref - u) + self.gains.ff_u * u_ref
    }

    fn station_keep(&mut self, target: GeoPoint, state: &VesselState) -> ForceDemand {
        // Geometry in a LocalFrame anchored at the current position: the
        // target is near, so the flat frame is exact enough at that range.
        let frame = LocalFrame::new(state.pose.position);
        let (tn, te) = frame.to_local(target);
        let dist = libm::hypot(tn, te);
        if !self.capability.sway_authority {
            return self.station_keep_drift_reapproach(dist, tn, te, state);
        }
        if dist > NEAR_ZONE_M {
            // Far zone: an ordinary transit leg toward the target.
            self.hold_heading = None;
            let bearing = libm::atan2(te, tn);
            let u_ref = (APPROACH_GAIN_PER_S * dist).clamp(0.0, APPROACH_MAX_MPS);
            ForceDemand {
                surge_n: self.surge_demand(u_ref, state.velocity.surge_mps),
                sway_n: 0.0,
                yaw_nm: self.yaw_demand(bearing, state),
            }
        } else {
            // Near zone: pursuing the point orbits it, because by the time
            // the position error is zero the velocity is not. Body-frame
            // position P-control with velocity damping kills the velocity
            // at the point instead, holding the heading of approach.
            let psi_hold = *self.hold_heading.get_or_insert(state.pose.heading_rad);
            let (s, c) = (
                libm::sin(state.pose.heading_rad),
                libm::cos(state.pose.heading_rad),
            );
            let along = c * tn + s * te;
            let cross = -s * tn + c * te;
            ForceDemand {
                surge_n: KP_POS_N_PER_M * along - KD_SURGE_N_PER_MPS * state.velocity.surge_mps,
                sway_n: KP_POS_N_PER_M * cross - KD_SWAY_N_PER_MPS * state.velocity.sway_mps,
                yaw_nm: self.yaw_demand(psi_hold, state),
            }
        }
    }

    /// Station-keep for a hull without sway authority (D-026): no point
    /// hold is possible, so drift quietly near the target and reapproach
    /// when blown clear of it, with hysteresis between DRIFT_RADIUS_M and
    /// REAPPROACH_RADIUS_M so the regime does not flap at one boundary.
    fn station_keep_drift_reapproach(
        &mut self,
        dist: f64,
        tn: f64,
        te: f64,
        state: &VesselState,
    ) -> ForceDemand {
        if dist < DRIFT_RADIUS_M {
            self.drifting = true;
        } else if dist > REAPPROACH_RADIUS_M {
            self.drifting = false;
        }
        if self.drifting {
            // A rudder hull has no useful heading authority at rest
            // (capability.yaw_authority_at_rest false), so chasing a hold
            // heading here would just waste the analysis: go fully quiet.
            return ZERO_DEMAND;
        }
        let bearing = libm::atan2(te, tn);
        let u_ref = approach_speed_ref(dist);
        ForceDemand {
            surge_n: self.surge_demand(u_ref, state.velocity.surge_mps),
            sway_n: 0.0,
            yaw_nm: self.yaw_demand(bearing, state),
        }
    }

    fn follow_path(
        &mut self,
        path: &[GeoPoint],
        speed_mps: f64,
        state: &VesselState,
    ) -> ForceDemand {
        match path {
            // Degenerate paths degrade sanely: nothing to follow is Idle,
            // one point is a station-keep at it.
            [] => ZERO_DEMAND,
            [only] => self.station_keep(*only, state),
            _ => {
                // Geometry in a LocalFrame anchored at the current position;
                // the waypoints in play are near, so the flat frame is exact
                // enough. The vessel sits at the frame origin.
                let frame = LocalFrame::new(state.pose.position);
                // Advance while the active endpoint is reached: inside the
                // acceptance radius or past the perpendicular through it.
                // The dot-product form also consumes zero-length segments.
                while self.seg + 1 < path.len() {
                    let (an, ae) = frame.to_local(path[self.seg]);
                    let (bn, be) = frame.to_local(path[self.seg + 1]);
                    let (dn, de) = (bn - an, be - ae);
                    let past_endpoint = -an * dn - ae * de >= dn * dn + de * de;
                    if libm::hypot(bn, be) <= ACCEPT_RADIUS_M || past_endpoint {
                        self.seg += 1;
                    } else {
                        break;
                    }
                }
                if self.seg + 1 >= path.len() {
                    // Past the final waypoint: hold station at it.
                    return self.station_keep(path[path.len() - 1], state);
                }
                let (an, ae) = frame.to_local(path[self.seg]);
                let (bn, be) = frame.to_local(path[self.seg + 1]);
                let (dn, de) = (bn - an, be - ae);
                // The advance loop consumed zero-length segments, so len > 0.
                let len = libm::hypot(dn, de);
                let chi_path = libm::atan2(de, dn);
                // Signed cross-track error, positive to starboard of the
                // path: the cross product of the segment direction with the
                // vessel offset (-an, -ae) from the segment start.
                let e = (de * an - dn * ae) / len;
                // LOS: steer for the point a fixed lookahead ahead of the
                // projection onto the segment. Course commanded as heading;
                // sway is neglected in v1, so the crab angle is unmodelled.
                let chi_d = wrap_pi(chi_path + libm::atan2(-e, LOS_LOOKAHEAD_M));
                ForceDemand {
                    surge_n: self.surge_demand(speed_mps, state.velocity.surge_mps),
                    sway_n: 0.0,
                    yaw_nm: self.yaw_demand(chi_d, state),
                }
            }
        }
    }
}

/// Far-zone approach speed law with the drift-and-reapproach steerage floor
/// (D-026): rudder authority scales with u^2, so without the floor the
/// ordinary clamp(0.3*dist, 0, 1.5) law would let commanded speed decay
/// toward zero on a close approach, arriving with no flow over the rudder
/// to steer.
fn approach_speed_ref(dist: f64) -> f64 {
    (APPROACH_GAIN_PER_S * dist)
        .clamp(0.0, APPROACH_MAX_MPS)
        .max(STEERAGE_MPS)
}

fn saturate(d: ForceDemand) -> ForceDemand {
    ForceDemand {
        surge_n: d.surge_n.clamp(-MAX_SURGE_N, MAX_SURGE_N),
        sway_n: d.sway_n.clamp(-MAX_SWAY_N, MAX_SWAY_N),
        yaw_nm: d.yaw_nm.clamp(-MAX_YAW_NM, MAX_YAW_NM),
    }
}

/// Wrap an angle to (-pi, pi].
fn wrap_pi(a: f64) -> f64 {
    let two_pi = 2.0 * PI;
    let mut w = a % two_pi;
    if w > PI {
        w -= two_pi;
    } else if w <= -PI {
        w += two_pi;
    }
    w
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;
    use coxswain_contract::{
        BodyVelocity, BoundedList, ConnGrantDefault, EstimatorConfig, Fossen3DofParams,
        GeofenceAction, GeofenceConfig, Pose, SupervisorConfig, Timestamp,
    };

    /// Example vessel params from docs/manifest-schema.md.
    fn example() -> Fossen3DofParams {
        Fossen3DofParams {
            mass_kg: 210.0,
            izz_kg_m2: 118.1,
            x_udot: -18.0,
            y_vdot: -72.8,
            n_rdot: -2.9,
            x_u: -35.0,
            y_v: -46.1,
            n_r: -19.5,
            x_g_m: 0.0,
            y_rdot: -18.5,
            n_vdot: -36.5,
            y_uv: -80.2,
            y_ur: 46.3,
            n_uv: -12.6,
            n_ur: -82.7,
        }
    }

    fn config() -> VesselConfig {
        VesselConfig {
            sensors: BoundedList::new(),
            estimator: EstimatorConfig {
                model: ModelParams::Fossen3Dof(example()),
                gnss: BoundedList::new(),
                imu: BoundedList::new(),
                heading: BoundedList::new(),
            },
            supervisor: SupervisorConfig {
                claimant_heartbeat: Duration::from_millis(500),
                stream_stale_after: Duration::from_millis(500),
                conn_grant_default: ConnGrantDefault::None,
                position_degraded_after: Duration::from_secs(2),
                low_voltage_v: 11.5,
                critical_voltage_v: 10.5,
                power_stale_after: Duration::from_secs(3),
                geofence: GeofenceConfig {
                    enabled: false,
                    action: GeofenceAction::Hold,
                    ring: BoundedList::new(),
                },
                claimant_priorities: BoundedList::new(),
                stop_sources: BoundedList::new(),
            },
            effectors: BoundedList::new(),
        }
    }

    fn origin() -> GeoPoint {
        GeoPoint {
            lat_rad: 57.67_f64.to_radians(),
            lon_rad: 11.85_f64.to_radians(),
        }
    }

    fn state(heading_rad: f64, u: f64, r: f64) -> VesselState {
        VesselState {
            t: Timestamp::from_nanos(0),
            pose: Pose {
                position: origin(),
                heading_rad,
            },
            velocity: BodyVelocity {
                surge_mps: u,
                sway_mps: 0.0,
                yaw_rate_radps: r,
            },
            covariance: [[0.0; 6]; 6],
        }
    }

    /// A capability with no sway authority, no yaw authority at rest: the
    /// rudder-hull shape the drift-and-reapproach hold is for (D-026).
    const NO_SWAY: ActuationCapability = ActuationCapability {
        sway_authority: false,
        yaw_authority_at_rest: false,
    };

    /// Vessel state `dist_m` north of `origin()`, for drift/reapproach tests
    /// that need the vessel (not the station-keep target) to move.
    fn state_at_distance(dist_m: f64, heading_rad: f64, u: f64) -> VesselState {
        VesselState {
            t: Timestamp::from_nanos(0),
            pose: Pose {
                position: LocalFrame::new(origin()).to_geo(dist_m, 0.0),
                heading_rad,
            },
            velocity: BodyVelocity {
                surge_mps: u,
                sway_mps: 0.0,
                yaw_rate_radps: 0.0,
            },
            covariance: [[0.0; 6]; 6],
        }
    }

    #[test]
    fn heading_error_wraps_the_short_way() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let sp = Setpoint::HeadingSpeed {
            heading_rad: 170_f64.to_radians(),
            speed_mps: 0.0,
        };
        let d = g.tick(&sp, &state(-170_f64.to_radians(), 0.0, 0.0));
        // Short way from -170 to +170 deg is -20 deg, a turn to port.
        let expected = g.gains.kp_psi * (-20_f64).to_radians();
        assert!((d.yaw_nm - expected).abs() < 1e-9, "yaw {}", d.yaw_nm);
    }

    // D-036: the reference is what the loops closed on this tick, and
    // nothing where no loop holds one.
    #[test]
    fn reference_follows_the_mode() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let hs = Setpoint::HeadingSpeed {
            heading_rad: 1.0,
            speed_mps: 2.0,
        };
        g.tick(&hs, &state(0.0, 0.0, 0.0));
        assert_eq!(
            g.reference(),
            GuidanceReference {
                heading_rad: Some(1.0),
                surge_mps: Some(2.0),
                yaw_rate_radps: None,
            }
        );

        // A setpoint with no loop clears the previous tick's reference.
        g.tick(&Setpoint::Idle, &state(0.0, 0.0, 0.0));
        assert_eq!(g.reference(), GuidanceReference::default());
        g.tick(
            &Setpoint::DirectEffort(ForceDemand {
                surge_n: 10.0,
                sway_n: 0.0,
                yaw_nm: 0.0,
            }),
            &state(0.0, 0.0, 0.0),
        );
        assert_eq!(g.reference(), GuidanceReference::default());

        // Far zone: bearing to the target (due south) and the approach speed.
        let keep = Setpoint::StationKeep { position: origin() };
        g.tick(&keep, &state_at_distance(50.0, 0.0, 0.0));
        let r = g.reference();
        assert!((r.heading_rad.unwrap().abs() - PI).abs() < 1e-6, "{r:?}");
        assert_eq!(r.surge_mps, Some(APPROACH_MAX_MPS));

        // Near zone: the hold heading, and no speed reference.
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        g.tick(&keep, &state(0.4, 0.0, 0.0));
        assert_eq!(
            g.reference(),
            GuidanceReference {
                heading_rad: Some(0.4),
                surge_mps: None,
                yaw_rate_radps: None,
            }
        );
    }

    fn state_at_t(t_s: f64, heading_rad: f64, r: f64) -> VesselState {
        VesselState {
            t: Timestamp::from_nanos((t_s * 1e9) as u64),
            ..state(heading_rad, 0.0, r)
        }
    }

    fn turn(rate_radps: f64) -> Setpoint {
        Setpoint::TurnRateSpeed {
            rate_radps,
            speed_mps: 1.0,
        }
    }

    /// Guidance writes the sway-yaw block out by hand (D-020 keeps the model
    /// to its two consumers); it must be the block the model integrates.
    #[test]
    fn hull_yaw_damping_is_the_models() {
        // The example, and one with its centre of gravity off midship.
        let aft = Fossen3DofParams {
            x_g_m: -0.3,
            izz_kg_m2: 118.1 + 210.0 * 0.09,
            ..example()
        };
        for p in [example(), aft] {
            let model = coxswain_model::Fossen3Dof::new(&p).unwrap();
            let hull = SwayYaw::new(&p);
            let m_c = p.mass_kg * p.x_g_m - 0.5 * (p.y_rdot + p.n_vdot);
            let (m_v, m_r) = (p.mass_kg - p.y_vdot, p.izz_kg_m2 - p.n_rdot);
            for u in [-1.5, 0.5, 1.0, 2.0, 3.0] {
                // N = -M J on the sway-yaw block.
                let j = model.jacobian_nu(nalgebra::Vector3::new(u, 0.0, 0.0));
                let n = |i: usize, k: usize| {
                    let row = if i == 1 { [m_v, m_c] } else { [m_c, m_r] };
                    -(row[0] * j[(1, k)] + row[1] * j[(2, k)])
                };
                let expected = n(2, 2) - n(2, 1) * n(1, 2) / n(1, 1);
                let got = hull.yaw_damping(u);
                assert!((got - expected).abs() < 1e-9, "u {u}: {got} vs {expected}");
            }
        }
    }

    /// The slowest decay of the linear heading loop on a straight run at u,
    /// over sway, yaw rate and heading, with the gains guidance applies
    /// there.
    fn heading_loop_decay(p: &Fossen3DofParams, u: f64) -> f64 {
        let model = coxswain_model::Fossen3Dof::new(p).unwrap();
        let g = Guidance::new(
            &VesselConfig {
                estimator: EstimatorConfig {
                    model: ModelParams::Fossen3Dof(*p),
                    ..config().estimator
                },
                ..config()
            },
            ActuationCapability::FULL,
        );
        let nu = nalgebra::Vector3::new(u, 0.0, 0.0);
        let j = model.jacobian_nu(nu);
        let yaw = |n: f64| ForceDemand {
            surge_n: 0.0,
            sway_n: 0.0,
            yaw_nm: n,
        };
        let b = model.nu_dot(nu, &yaw(1.0)) - model.nu_dot(nu, &yaw(0.0));
        let (kp, kd) = (g.gains.kp_psi, g.kd_psi_at(u));
        #[rustfmt::skip]
        let a = nalgebra::Matrix3::new(
            j[(1, 1)], j[(1, 2)] - b[1] * kd, -b[1] * kp,
            j[(2, 1)], j[(2, 2)] - b[2] * kd, -b[2] * kp,
            0.0,       1.0,                   0.0,
        );
        -a.complex_eigenvalues()
            .iter()
            .map(|e| e.re)
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// What the heading loop achieves, linearized on a straight run: stable
    /// at every speed, ahead and astern, on the example and on a hull
    /// without D-042's terms (the old example's numbers), but slower than
    /// the 0.5 rad/s designed for. The floors pin it where it is; raising
    /// them is tuning, which waits for identification (TASKS).
    #[test]
    fn heading_loop_settles_at_every_speed() {
        #[rustfmt::skip]
        let diagonal = Fossen3DofParams {
            mass_kg: 210.0, izz_kg_m2: 155.0,
            x_udot: -18.0, y_vdot: -140.0, n_rdot: -20.0,
            x_u: -35.0, y_v: -220.0, n_r: -110.0,
            ..Default::default()
        };
        for u in [0.5, 1.0, 2.0, 3.0, 5.0] {
            let d = heading_loop_decay(&example(), u);
            assert!(d > 0.1, "example at {u} m/s: {d}");
        }
        for u in [-0.5, -1.0] {
            let d = heading_loop_decay(&example(), u);
            assert!(d > 0.05, "example at {u} m/s: {d}");
        }
        for u in [-2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 5.0] {
            for p in [example(), diagonal] {
                let d = heading_loop_decay(&p, u);
                assert!(d > 0.01, "{p:?} at {u} m/s: {d}");
            }
        }
    }

    // D-039: the reference starts at the heading and advances at the rate,
    // and the damping term is relative to the rate.
    #[test]
    fn turn_order_advances_the_reference_at_the_rate() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let d = g.tick(&turn(0.1), &state_at_t(0.0, 0.3, 0.0));
        let r = g.reference();
        assert_eq!(r.heading_rad, Some(0.3));
        assert_eq!(r.yaw_rate_radps, Some(0.1));
        assert_eq!(r.surge_mps, Some(1.0));
        // Zero heading error, so the whole demand is the rate term.
        assert!(
            (d.yaw_nm - g.kd_psi_at(0.0) * 0.1).abs() < 1e-9,
            "{}",
            d.yaw_nm
        );

        g.tick(&turn(0.1), &state_at_t(0.5, 0.3, 0.1));
        let psi_ref = g.reference().heading_rad.unwrap();
        assert!((psi_ref - 0.35).abs() < 1e-12, "{psi_ref}");
    }

    #[test]
    fn turn_order_continues_from_the_heading_reference_in_force() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let hs = Setpoint::HeadingSpeed {
            heading_rad: 1.0,
            speed_mps: 1.0,
        };
        g.tick(&hs, &state_at_t(0.0, 0.9, 0.0));
        g.tick(&turn(0.2), &state_at_t(0.1, 0.9, 0.0));
        let psi_ref = g.reference().heading_rad.unwrap();
        assert!((psi_ref - 1.02).abs() < 1e-12, "{psi_ref}");

        // Changing the rate continues too.
        g.tick(&turn(-0.2), &state_at_t(0.2, 0.9, 0.0));
        let psi_ref = g.reference().heading_rad.unwrap();
        assert!((psi_ref - 1.0).abs() < 1e-12, "{psi_ref}");
    }

    #[test]
    fn stale_reference_restarts_from_the_heading() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        g.tick(&turn(0.2), &state_at_t(0.0, 0.0, 0.0));
        // A gap longer than REFERENCE_GAP_S: guidance did not run.
        g.tick(&turn(0.2), &state_at_t(5.0, 0.4, 0.0));
        assert_eq!(g.reference().heading_rad, Some(0.4));
    }

    #[test]
    fn turn_lead_is_bounded_and_never_flips() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        assert!(g.max_turn_lead_rad <= PI / 2.0);
        // A hull that does not turn at all, ordered to turn fast: the
        // reference runs ahead only to the bound and stays on the ordered
        // side, and the demand keeps turning to starboard. The side is the
        // check that matters: the rate term alone keeps the demand's sign
        // for a while after the reference has flipped behind.
        for i in 0..200 {
            let t = i as f64 * 0.1;
            let d = g.tick(&turn(1.0), &state_at_t(t, 0.0, 0.0));
            let lead = wrap_pi(g.reference().heading_rad.unwrap());
            assert!(
                (0.0..=g.max_turn_lead_rad + 1e-12).contains(&lead),
                "lead {lead} at {t}"
            );
            assert!(d.yaw_nm > 0.0, "yaw {} at {t}", d.yaw_nm);
        }
    }

    #[test]
    fn reference_is_empty_while_drifting_and_set_on_reapproach() {
        let mut g = Guidance::new(&config(), NO_SWAY);
        let keep = Setpoint::StationKeep { position: origin() };
        g.tick(&keep, &state_at_distance(1.0, 0.0, 0.0));
        assert_eq!(g.reference(), GuidanceReference::default());
        g.tick(&keep, &state_at_distance(50.0, 0.0, 0.0));
        let r = g.reference();
        assert!(r.heading_rad.is_some() && r.surge_mps.is_some(), "{r:?}");
    }

    #[test]
    fn reference_on_a_path_is_the_los_course_and_the_path_speed() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let frame = LocalFrame::new(origin());
        let mut path = BoundedList::new();
        path.push(origin()).unwrap();
        path.push(frame.to_geo(0.0, 200.0)).unwrap();
        let sp = Setpoint::FollowPath {
            path,
            speed_mps: 1.2,
        };
        // On the segment start, heading east: LOS course is due east.
        g.tick(&sp, &state(0.0, 0.0, 0.0));
        let r = g.reference();
        assert!((r.heading_rad.unwrap() - PI / 2.0).abs() < 1e-6, "{r:?}");
        assert_eq!(r.surge_mps, Some(1.2));
    }

    #[test]
    fn outputs_saturate() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let sp = Setpoint::HeadingSpeed {
            heading_rad: 3.0,
            speed_mps: 10.0,
        };
        let d = g.tick(&sp, &state(0.0, 0.0, -1.0));
        assert_eq!(d.surge_n, MAX_SURGE_N);
        assert_eq!(d.yaw_nm, MAX_YAW_NM);
        let sp = Setpoint::HeadingSpeed {
            heading_rad: -3.0,
            speed_mps: -10.0,
        };
        let d = g.tick(&sp, &state(0.0, 0.0, 1.0));
        assert_eq!(d.surge_n, -MAX_SURGE_N);
        assert_eq!(d.yaw_nm, -MAX_YAW_NM);
    }

    #[test]
    fn idle_is_zero() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let d = g.tick(&Setpoint::Idle, &state(1.0, 2.0, 0.5));
        assert_eq!(d, ZERO_DEMAND);
    }

    #[test]
    fn direct_effort_passes_tau_straight_through() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let tau = ForceDemand {
            surge_n: 50.0,
            sway_n: -20.0,
            yaw_nm: 10.0,
        };
        let d = g.tick(&Setpoint::DirectEffort(tau), &state(0.0, 1.0, 0.1));
        assert_eq!(d, tau);
    }

    #[test]
    fn direct_effort_clamps_like_any_other_setpoint() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let tau = ForceDemand {
            surge_n: 10_000.0,
            sway_n: -10_000.0,
            yaw_nm: 10_000.0,
        };
        let d = g.tick(&Setpoint::DirectEffort(tau), &state(0.0, 0.0, 0.0));
        assert_eq!(d.surge_n, MAX_SURGE_N);
        assert_eq!(d.sway_n, -MAX_SWAY_N);
        assert_eq!(d.yaw_nm, MAX_YAW_NM);
    }

    #[test]
    fn empty_path_is_idle() {
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let sp = Setpoint::FollowPath {
            path: BoundedList::new(),
            speed_mps: 1.0,
        };
        let d = g.tick(&sp, &state(0.0, 1.0, 0.0));
        assert_eq!(d, ZERO_DEMAND);
    }

    #[test]
    fn single_point_path_station_keeps() {
        let target = LocalFrame::new(origin()).to_geo(100.0, 0.0);
        let s = state(0.0, 0.0, 0.0);
        let mut a = Guidance::new(&config(), ActuationCapability::FULL);
        let d_path = a.tick(
            &Setpoint::FollowPath {
                path: BoundedList::from_slice(&[target]).unwrap(),
                speed_mps: 1.0,
            },
            &s,
        );
        let mut b = Guidance::new(&config(), ActuationCapability::FULL);
        let d_keep = b.tick(&Setpoint::StationKeep { position: target }, &s);
        assert_eq!(d_path, d_keep);
        // Far zone: transiting toward the point, not idling.
        assert!(d_path.surge_n > 0.0);
    }

    #[test]
    fn setpoint_change_resets_waypoint_progress() {
        let frame = LocalFrame::new(origin());
        let near = frame.to_geo(2.0, 0.0);
        let far = frame.to_geo(100.0, 0.0);
        let far2 = frame.to_geo(100.0, 100.0);
        let s = state(0.0, 0.0, 0.0);
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        g.tick(
            &Setpoint::FollowPath {
                path: BoundedList::from_slice(&[origin(), near, far]).unwrap(),
                speed_mps: 1.0,
            },
            &s,
        );
        // The first endpoint sits inside the acceptance radius, so the
        // first tick advances to segment 1.
        assert_eq!(g.seg, 1);
        g.tick(
            &Setpoint::FollowPath {
                path: BoundedList::from_slice(&[origin(), far, far2]).unwrap(),
                speed_mps: 1.0,
            },
            &s,
        );
        assert_eq!(g.seg, 0);
    }

    // ------------------------------------------- drift-and-reapproach hold

    #[test]
    fn drift_reapproach_enters_drift_under_radius() {
        let mut g = Guidance::new(&config(), NO_SWAY);
        let sp = Setpoint::StationKeep { position: origin() };
        let d = g.tick(&sp, &state_at_distance(3.0, 0.0, 1.0));
        assert_eq!(d, ZERO_DEMAND);
    }

    #[test]
    fn drift_reapproach_hysteresis_holds_between_radii() {
        let mut g = Guidance::new(&config(), NO_SWAY);
        let sp = Setpoint::StationKeep { position: origin() };
        // Close in: enters drift.
        assert_eq!(g.tick(&sp, &state_at_distance(3.0, 0.0, 0.5)), ZERO_DEMAND);
        // Drifted out to 7 m, inside REAPPROACH_RADIUS_M: hysteresis keeps
        // the regime drifting rather than resuming approach.
        assert_eq!(g.tick(&sp, &state_at_distance(7.0, 0.0, 0.5)), ZERO_DEMAND);
        // Past REAPPROACH_RADIUS_M: regime flips back to approaching.
        let d = g.tick(&sp, &state_at_distance(11.0, 0.0, 0.0));
        assert_ne!(d, ZERO_DEMAND);
        assert!(d.surge_n > 0.0, "{d:?}");
    }

    #[test]
    fn drift_reapproach_stays_approaching_above_drift_radius() {
        // Never having entered drift, distance sitting between the two
        // radii should still command an ordinary approach, not go quiet.
        let mut g = Guidance::new(&config(), NO_SWAY);
        let sp = Setpoint::StationKeep { position: origin() };
        let d = g.tick(&sp, &state_at_distance(7.0, 0.0, 0.0));
        assert_ne!(d, ZERO_DEMAND);
        assert!(d.surge_n > 0.0, "{d:?}");
    }

    #[test]
    fn full_capability_station_keep_unaffected_by_drift_radius() {
        // A sway-capable hull takes the pre-existing near/far zone law at
        // the same range that would put a NO_SWAY hull into drift; it must
        // not go quiet.
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        let sp = Setpoint::StationKeep { position: origin() };
        let d = g.tick(&sp, &state_at_distance(3.0, 0.0, 0.0));
        assert_ne!(d, ZERO_DEMAND);
    }

    #[test]
    fn approach_speed_ref_has_steerage_floor() {
        // 0.3 * 0.5 = 0.15 m/s, below STEERAGE_MPS: the floor binds.
        assert_eq!(approach_speed_ref(0.5), STEERAGE_MPS);
        // Above the floor's crossover, the ordinary clamp law dominates.
        assert!(approach_speed_ref(5.0) > STEERAGE_MPS);
        assert!(approach_speed_ref(5.0) <= APPROACH_MAX_MPS);
    }

    /// A failsafe's hold, a pause or another speed is no new path.
    #[test]
    fn path_progress_survives_interruption() {
        let frame = LocalFrame::new(origin());
        let point = |n, e| frame.to_geo(n, e);
        let path = [point(0.0, 0.0), point(100.0, 0.0), point(100.0, 100.0)];
        let follow = |speed_mps| Setpoint::FollowPath {
            path: BoundedList::from_slice(&path).unwrap(),
            speed_mps,
        };
        let mut g = Guidance::new(&config(), ActuationCapability::FULL);
        assert_eq!(g.leg(), None);
        g.tick(&follow(1.0), &state_at_distance(0.0, 0.0, 0.0));
        assert_eq!(g.leg(), Some(0));
        g.tick(&follow(1.0), &state_at_distance(99.0, 0.0, 0.0));
        assert_eq!(g.leg(), Some(1));
        g.tick(&Setpoint::Idle, &state_at_distance(50.0, 0.0, 0.0));
        assert_eq!(g.leg(), None);
        g.tick(&follow(2.0), &state_at_distance(50.0, 0.0, 0.0));
        assert_eq!(g.leg(), Some(1));
        let other = Setpoint::FollowPath {
            path: BoundedList::from_slice(&path[..2]).unwrap(),
            speed_mps: 1.0,
        };
        g.tick(&other, &state_at_distance(50.0, 0.0, 0.0));
        assert_eq!(g.leg(), Some(0));
    }
}
