//! In-process composition of estimator, guidance, and supervisor behind one
//! deterministic tick driver (Phase 4).
//!
//! The logic here is profile-independent and graduates to a core crate when
//! the H7 profile needs it (Phase 8); it lives in the hosted crate until
//! then. D-007's channels begin at the process boundary: the async channel
//! plumbing arrives with the zenoh session in Phase 5, while in-process the
//! three services stay fate-sharing and directly testable. The tick driver
//! is the Phase 4 verification instrument.

use coxswain_allocation::Allocator;
use coxswain_contract::{
    ActuatorCommand, ActuatorOutputs, ArmingState, ClaimantId, ConnState, EstimatorHealth,
    ForceDemand, GuidanceReference, Measurement, PowerStatus, Setpoint, StopSource, Timestamp,
    VesselConfig, VesselState,
};
use coxswain_estimator::Estimator;
use coxswain_guidance::Guidance;
use coxswain_supervisor::Supervisor;

pub mod control;
pub mod log;
pub mod mission;

pub use coxswain_estimator::Rejection;
pub use coxswain_keelson_wire::{ConnCause, ConnChange, ConnWatch, Trigger};
pub use coxswain_supervisor::{
    ArmError, Axes, Axis, ClaimError, Directive, FailsafeCause, HelmError, Input,
};

/// One tick's outputs: the command sent to the actuator path plus the state,
/// health, and directive it was derived from, for telemetry and tests.
/// `outputs` is the allocator's per-effector rendering of `command.demand`;
/// `None` with no effector table (tau-direct, no allocation stage).
#[derive(Copy, Clone, Debug)]
pub struct TickOutput {
    pub command: ActuatorCommand,
    pub state: Option<VesselState>,
    pub health: EstimatorHealth,
    pub directive: Directive,
    pub outputs: Option<ActuatorOutputs>,
    /// The references guidance closed on (D-036); empty when guidance did
    /// not run (disarmed, or no state estimate).
    pub reference: GuidanceReference,
    /// The leg of the path guidance followed; `None` if it followed none.
    pub leg: Option<usize>,
}

/// The composed core: one estimator, one guidance, one supervisor, driven by
/// `tick`. Claimant calls forward to the supervisor; measurements forward to
/// the estimator; power is cached latest-wins.
pub struct Core {
    estimator: Estimator,
    guidance: Guidance,
    supervisor: Supervisor,
    /// Allocation stage (D-026): `None` with an empty manifest effector
    /// table, which keeps `tick` byte-identical to the pre-allocation
    /// tau-direct behavior.
    allocator: Option<Allocator>,
    power: PowerStatus,
}

impl Core {
    pub fn new(config: &VesselConfig) -> Self {
        let effectors = config.effectors.as_slice();
        Self {
            estimator: Estimator::new(config),
            // Capability derived from the same effector table the allocator
            // below is built from, so guidance and the allocator can never
            // disagree about what the hull can do (D-026).
            guidance: Guidance::new(config, coxswain_allocation::capability(effectors)),
            supervisor: Supervisor::new(config),
            // `Allocator::new` only fails on a malformed effector table
            // (non-finite or non-positive fields); coxswain-manifest's
            // compiler already validates every one of those at commissioning
            // time (mirrors coxswain-allocation::ConfigError, per its own
            // doc comment), so a compiled manifest reaching here is
            // guaranteed valid.
            allocator: (!effectors.is_empty()).then(|| {
                Allocator::new(effectors).expect("manifest compile validates the effector table")
            }),
            // NaN, not a nominal voltage: the supervisor's non-finite guard
            // already treats "no good reading yet" as within bounds, and a
            // non-finite reading never starts its power-report-staleness
            // clock either (coxswain-supervisor::Supervisor::tick's own
            // comment), so a vessel with no power link wired up at all stays
            // arm-able indefinitely instead of going falsely stale a few
            // seconds after boot. A real link's first report overwrites this.
            power: PowerStatus {
                t: Timestamp::from_nanos(0),
                voltage_v: f64::NAN,
            },
        }
    }

    // Claimant surface, forwarded to the supervisor.

    pub fn register(&mut self, id: ClaimantId, now: Timestamp) -> Result<(), ClaimError> {
        self.supervisor.register(id, now)
    }

    /// Connects `axes` in the same step as the grant (D-041).
    pub fn request_conn(
        &mut self,
        id: ClaimantId,
        axes: Axes,
        now: Timestamp,
    ) -> Result<(), ClaimError> {
        self.supervisor.request_conn(id, axes, now)
    }

    pub fn release_conn(&mut self, id: ClaimantId) -> Result<(), ClaimError> {
        self.supervisor.release_conn(id)
    }

    pub fn heartbeat(&mut self, id: ClaimantId, now: Timestamp) -> Result<(), ClaimError> {
        self.supervisor.heartbeat(id, now)
    }

    /// The holder gives the conn to `to` by consent (D-041).
    pub fn hand_over(
        &mut self,
        id: ClaimantId,
        to: ClaimantId,
        axes: Axes,
        now: Timestamp,
    ) -> Result<(), ClaimError> {
        self.supervisor.hand_over(id, to, axes, now)
    }

    /// Frees the claimant's registry slot (D-038).
    pub fn unregister(&mut self, id: ClaimantId) -> Result<(), ClaimError> {
        self.supervisor.unregister(id)
    }

    pub fn conn(&self) -> ConnState {
        self.supervisor.conn()
    }

    pub fn arming(&self) -> ArmingState {
        self.supervisor.arming()
    }

    pub fn arm(&mut self, id: ClaimantId) -> Result<(), ArmError> {
        self.supervisor.arm(id)
    }

    pub fn disarm(&mut self, id: ClaimantId) -> Result<(), ArmError> {
        self.supervisor.disarm(id)
    }

    /// A stop source's current state (D-037), on every frame it delivers.
    pub fn stop_report(&mut self, source: StopSource, engaged: bool, now: Timestamp) {
        self.supervisor.stop_report(source, engaged, now);
    }

    /// An order from the holder, standing until replaced (D-041).
    pub fn order(&mut self, id: ClaimantId, sp: Setpoint) -> Result<(), HelmError> {
        self.supervisor.order(id, sp)
    }

    /// Connects the holder's streams, or with `Axes::NONE` disconnects them.
    pub fn connect(&mut self, id: ClaimantId, axes: Axes, now: Timestamp) -> Result<(), HelmError> {
        self.supervisor.connect(id, axes, now)
    }

    pub fn standing_order(&self) -> Option<Setpoint> {
        self.supervisor.standing_order()
    }

    pub fn orders_ended(&self) -> u32 {
        self.supervisor.orders_ended()
    }

    pub fn input(&self, axis: Axis, now: Timestamp) -> Input {
        self.supervisor.input(axis, now)
    }

    pub fn stopped(&self) -> bool {
        self.supervisor.stopped()
    }

    pub fn connected(&self, id: ClaimantId) -> bool {
        self.supervisor.connected(id)
    }

    /// One sample of a claimant's stream, which is also its heartbeat.
    pub fn sample(&mut self, id: ClaimantId, axis: Axis, value: f64, now: Timestamp) {
        self.supervisor.sample(id, axis, value, now);
    }

    // Data plane.

    pub fn ingest(&mut self, m: &Measurement) -> Result<(), Rejection> {
        self.estimator.handle(m)
    }

    pub fn power(&mut self, p: PowerStatus) {
        self.power = p;
    }

    /// One control tick: estimate to `now`, run the failsafe matrix, run
    /// guidance on the directive, and feed the command back into the
    /// estimator's hydrodynamic prior. Guidance only runs armed and with a
    /// state; otherwise the demand is zero.
    pub fn tick(&mut self, now: Timestamp) -> TickOutput {
        let state = self.estimator.state(now);
        let health = self.estimator.health(now);
        let directive = self
            .supervisor
            .tick(now, &health, state.as_ref(), &self.power);
        let (demand, reference, leg) = match (directive.arming, &state) {
            (ArmingState::Armed, Some(s)) => (
                self.guidance.tick(&directive.setpoint, s),
                self.guidance.reference(),
                self.guidance.leg(),
            ),
            _ => (
                ForceDemand {
                    surge_n: 0.0,
                    sway_n: 0.0,
                    yaw_nm: 0.0,
                },
                GuidanceReference::default(),
                None,
            ),
        };
        // Allocation (D-026): the effector table cannot always deliver the
        // demanded tau exactly (saturation, an underactuated hull), so
        // `allocate` returns both the per-effector outputs and the honestly
        // achieved tau. The achieved value, not the demand, is what goes
        // into the estimator's hydrodynamic prior (`command` below) and the
        // published command telemetry: the prior models the vessel's actual
        // response, and feeding it an effort the actuators never delivered
        // would have it converge on a wrong hydrodynamic state. With no
        // effector table this stage is skipped and `demand` passes through
        // unchanged, byte-identical to the pre-allocation behavior.
        let surge_mps = state.as_ref().map(|s| s.velocity.surge_mps).unwrap_or(0.0);
        let (command_demand, outputs) = match &self.allocator {
            Some(allocator) => {
                let allocation = allocator.allocate(demand, surge_mps);
                (
                    allocation.achieved,
                    Some(ActuatorOutputs {
                        t: now,
                        values: allocation.values,
                    }),
                )
            }
            None => (demand, None),
        };
        let command = ActuatorCommand {
            t: now,
            demand: command_demand,
        };
        self.estimator.command(&command);
        TickOutput {
            command,
            state,
            health,
            directive,
            outputs,
            reference,
            leg,
        }
    }
}
