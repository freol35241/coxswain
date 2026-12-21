# DECISIONS.md

Architecture decision record. Append-only; supersede with a new entry rather
than editing history. Status: accepted unless noted.

## D-001: Build a maritime-native stack, not an ArduPilot fork or mode

ArduPilot/PX4 are aviation stacks with a boat mode: no NMEA 2000 story, no
hydrodynamic models, weak multi-vessel/shore topology, GCS-centric ownership.
Their real value (a decade of field-debugged edge cases) cannot be forked out.
We build clean, and we accept that our incident ledger starts at zero.

## D-002: Framing is instrument first, product second

Coxswain is scoped as the control stack our own USV and the MASS/warrant
research agenda need. The research-yield components (conn/claimant supervisor,
manifest-as-warrant, dual-profile no_std core) lead; product-only components
(GCS compatibility, community docs) follow only if traction earns them.
Guards against the drawer.

## D-003: Own internal contract; Keelson and MAVLink are edge adapters

The core's internal truth is a small contract crate (state estimates, guidance
setpoints, health, arming, conn state). Keelson is the native full-fidelity
interface. MAVLink is a scoped compatibility facade. Neither is consumed raw
in the control loop.

## D-004: MAVLink is out of the MVP

Deferred entirely. When it returns: telemetry-out first (HEARTBEAT, ATTITUDE,
GLOBAL_POSITION_INT, SYS_STATUS, GPS_RAW), command-in only as a claimant via
the supervisor, mission/parameter/ftp protocols skipped until forced. The only
early cost accepted: internal modes stay few and discrete so they remain
projectable onto MAVLink shapes later.

## D-005: Supervisor owns the conn; command sources are claimants

Naval conn semantics: one holder at a time, explicit transfer. Autonomy,
teleoperation, shore, and any future GCS register as claimants; the supervisor
grants and revokes. This is the core differentiator and the bridge to the
warrant/licensing research framing.

## D-006: Rust, single Cargo workspace

Zenoh is Rust-native, rust-mavlink exists for later, Embassy covers the MCU
side, and the supervisor/estimator are exactly where Rust's guarantees pay.
Crates per D-003 plus drivers and profile binaries. Python stays outside the
repo for analysis and model identification.

## D-007: In-process core, Zenoh at the process boundary

Estimator, guidance, and supervisor share a process and communicate over
channels: deterministic, testable, fate-sharing. Zenoh begins at the process
boundary. Distribution is a deployment choice, not an architecture default.

## D-008: Coxswain sits under Keelson as a well-behaved tenant

Asymmetric dependency rule. Coxswain ingests control-path sensors directly and
publishes raw and fused streams up under Keelson keyspace conventions (its
adapter doubles as the Keelson connector for those devices). Keelson never
sits inside the control loop. Router and keyspace governance belong to the
Keelson layer. Failure story: kill Keelson, vessel holds station; kill
Coxswain, Keelson still streams.

## D-009: Self-sufficiency invariant; required sensors terminate at the conn node

GNSS, IMU, compass, power monitoring, and actuator feedback terminate
physically at Coxswain hardware. Wind/depth/AIS and the rest are enrichment
unless a vessel manifest promotes them. Comms loss and control loss are
independent failures.

## D-010: Two hardware roles: conn node and thin actuator nodes

Conn node: STM32H7-class (H743/H753 reference), GNSS + IMU + dual CAN +
Ethernet + hardware watchdog + dual-bank flash. Actuator nodes: thin
Embassy/Rust MCUs on Cyphal that drive actuators, report actual state
(command-then-report), and fail safe locally on heartbeat loss. Small vessels
may merge the boards; the software roles stay separate.

## D-011: Bus split: Cyphal/CAN for control, NMEA 2000 listen-only for instruments

Actuator commands never ride N2K (broadcast bus, no authority model). N2K is
the second CAN, listen-only in MVP; transmitting fused nav data as PGNs is a
scoped later feature.

## D-012: Linux-hosted first, H7 binding as reference deployment

Core crates are no_std with injected I/O. Development and estimator/failsafe
tuning happen on the hosted profile (iteration speed, replay testing); the
Embassy/H7 binding is the committed reference deployment for real vessels, not
a maybe. CI enforces the thumbv7em build from commit one.

## D-013: Per-vessel manifest declares existence, termination, and trust

TOML authored, host-validated, compiled to a CRC-protected postcard blob,
written to A/B flash banks at commissioning. Not hot-reloadable while the conn
is granted; change means re-commission. license = inner_loop | enrichment is
the load-bearing field: fuseable + failsafe-relevant versus pass-through. Boot
without a valid manifest = supervisor up, conn never granted to autonomy.
Manifest hash published in health telemetry (audit trail; signing is an open
question, see schema doc). Schema draft: docs/manifest-schema.md.

## D-014: NMEA 0183 supported as input, serial and UDP, listen-only

Serial 0183 on RS-422 UARTs for retrofit instruments. 0183-over-UDP allowed
after refining the rule: the governing property is that the path must not
traverse anything above the conn node (segment = "conn"), not serial versus
network. UDP inner_loop promotion requires source_ip pinning; unpinned caps at
enrichment. No TCP client. Strict parsing by default, quirks via manifest.
AIS stays enrichment regardless of pinning: other-vessel data, never own-ship
state.

## D-015: Perception never terminates at Coxswain

Cameras, radar, lidar live above (Keelson connectors). A future COLREGs layer
enters the supervisor as claimant or advisor, not as trusted inner-loop
sensing. Self-sufficient means holding the conn, not omniscience.

## D-016: Conn-node board spec is an output, not an input

The peripheral contract (UART count, RS-422, dual CAN, SPI, PPS, Ethernet,
dual-bank flash) gets validated on a dev board plus transceivers before any
board is designed. The spec is what falls out of that validation. Consequence:
`conn_node.board` names a profile, not necessarily fabricated hardware. The
hosted profile and NUCLEO-H753ZI are legitimate profiles.

## D-017: The manifest blob is signed, not merely CRC-protected

Ed25519 over the compiled bytes, signed at commissioning, public key in
firmware. CRC catches corruption, not substitution. Manifest hash in health
telemetry is an attestation only if the blob cannot be silently replaced;
without a signature it is a checksum wearing a warrant's clothes. Verification
failure is handled exactly as CRC failure: fall back to the other bank, then
safe mode. Decided now rather than at Phase 1 exit because both the blob format
and the boot path change if it lands later.

## D-018: The manifest hash covers everything the manifest governs

Any artifact that shapes control or failsafe behavior lives inside the compiled
blob, or a digest of it does. Two consequences. The geofence polygon is inlined,
not referenced by filename. Vessel model parameters are inline, not named:
carried as an opaque versioned struct keyed on `estimator.model`, so the hash
covers the physics while the parameter shape evolves under the discriminant.
Supersedes the named-reference option left open in D-013.

## D-019: MVP is a simulated vessel holding the conn

D-002 restated as a delivery boundary. The MVP is done when contract,
estimator, guidance, and supervisor run in-process against a closed-loop plant
simulator; a remote claimant over Keelson completes grant, revoke, and failsafe
end to end; and the thumbv7em gate is green. Drivers, conn-node firmware, and
actuator nodes are post-MVP. The research-yield components named in D-002 need
no hardware, and the hardware phases were most of the effort while validating
none of them. The no_std discipline and the CI gate keep the H7 binding cheap
to add on the far side.

## D-020: The plant simulator is a core artifact, not a test fixture

Replay is open loop: recorded sensors do not respond to actuation. Guidance,
station-keeping, and every plant-coupled failsafe behavior (hold, return,
zero_thrust) cannot be closed on replay. The Fossen model required as the
estimator's prior is the same model run forward as the plant. One crate
(coxswain-model, no_std, no alloc), two consumers. Replay remains the
estimator's harness. The simulator is guidance's and the supervisor's.

## D-021: Bring-up transports are chosen for time-to-water, not for the target

D-010 makes the conn/actuator role split the invariant and says nothing about
transport. First actuator backend is PWM or serial behind the driver trait, not
Cyphal, so a hull moves without a second firmware project. This does not overturn
D-011, whose real constraint is that actuator commands never ride a broadcast bus
with no authority model; a point-to-point PWM link is not N2K. Cyphal remains the
transport for the reference deployment. First GNSS is NMEA 0183 (GGA, RMC, VTG,
HDT), not SBF; every GNSS speaks it, the Mosaic included. SBF returns when
covariance, RTK status, PPS discipline, or moving-baseline heading are actually
consumed, which is after the estimator can use them. Neither choice touches the
contract crate.

## D-022: The manifest schema freezes after the estimator, not before

The schema's unresolved questions (per-sensor noise parameters, staleness
semantics) are answers the estimator produces. Sequencing the manifest ahead of
it fixes a schema against guesses. Mechanism: the vessel config struct lives in
coxswain-contract; coxswain-manifest is a compiler onto that struct. Estimator
and supervisor consume the struct and never the TOML, so they are testable with
hand-built values before the compiler exists. The manifest stays in the MVP; it
stops being a blocker.

## D-023: Contract representation: f64, geodetic + body frames, no math dependency, integer identities

Four choices bundled because they move together. All physical quantities are
f64: geodetic position does not survive f32 and the H753 has a hardware
double-precision FPU. Vessel state is geodetic position (WGS84, radians) plus
body-frame velocities; covariance is 6x6 over [n, e, psi, u, v, r] in the
local NED tangent frame, since estimation runs in the tangent frame and
reports in geodetic. The contract crate depends on nothing but optional serde;
nalgebra stays in the crates that do math, converting at the boundary, so the
contract never moves because a dependency did. Identities (claimant, sensor)
are u16 newtypes; names map to ids at the adapter edge and in the manifest
compiler, and authority or fusion logic never parses strings.

## D-024: The manifest hash is SHA-256 over the whole signed blob

The hash published in health telemetry (D-013) is SHA-256 of the complete
compiled blob, signature included, so two blobs differing only in signature
hash differently and the published value pins exactly the bytes in flash.
SHA-256 because ubiquity beats novelty for an audit artifact: every tool a
port-state inspector or an incident reviewer might hold can compute it. The
signature already provides integrity; the hash is an identifier.

## D-025: RC hand controller is a claimant; conn preemption is manifest-declared priority

An RC receiver at the conn node gives a human a physical takeover path that
works with nothing above the conn node alive, which is the human input D-009's
self-sufficiency story was missing. It is not a new mechanism: the receiver is
a UART device behind the driver trait (CRSF/ELRS preferred, SBUS as fallback),
an adapter maps a transmitter switch to the claimant verbs and the sticks to
setpoints, and link loss rides the existing ClaimantLost failsafe since both
protocols carry explicit failsafe flags. Authority stays data (D-005).

Takeover is only worth having if the switch takes the conn without the
holder's cooperation, so grants become priority-ordered: each claimant
carries a priority declared per vessel in the manifest, and a higher priority
preempts a lower one on request_conn. The supervisor compares integers and
never knows RC from GCS; which source outranks which on a given hull is
vessel configuration, not architecture (D-013's trust-is-declared, extended
from sensors to claimants). This retires the MVP's no-preemption restriction
and is manifest v0.3 business under D-022's sequencing logic.

Two RC functions, sequenced separately: a kill/disarm channel first (simpler,
and what first water trials actually need), RC as a conn-holding claimant
second. Manual helm issues direct effort setpoints, a contract Setpoint
addition; RC bypasses guidance, never the supervisor or arming.

Amended by D-037: the kill channel is a stop source in the supervisor, not
the RC claimant's `disarm`, and the claimant function is optional per vessel.

## D-026: Allocation at the conn node from a manifest-declared effector table

Guidance keeps producing generalized tau; a new no_std allocation stage maps
it onto per-effector outputs. Rationale: allocation geometry and coefficients
shape control behavior, so D-018 puts them inside the signed blob, and the
code that consumes them is the audited core. This retires the far end's
allocation role from the D-021 bring-up link: the actuator MCU becomes a
dumb, watchdogged PWM bridge (D-010's thin node, thinner), and the wire
carries per-channel outputs ($CXOUT, same dead-man doctrine) instead of tau.

The effector table generalizes layouts instead of enumerating them: tau = B f,
one column per effector. v1 kinds are fixed_thruster (position, mounting
azimuth, asymmetric thrust limits) and rudder (speed-scheduled effectiveness,
yaw moment ~ k u^2 delta, authority floor at low speed); azimuth and sail are
schema-visible kinds rejected at compile until implemented. Solver is a
weighted pseudo-inverse with saturation redistribution under axis priority
yaw, then surge, then sway: steerage loss is the dangerous failure. A QP
earns its place only when a test shows the pseudo-inverse failing.

Two consequences ride along. The effector table implies an actuation
capability, and guidance behavior is licensed by it, the sensor-trust pattern
extended to actuation: a hull without sway authority gets a
drift-and-reapproach hold instead of the DP-style point hold, landing
together with allocation so failsafe station-keep is safe on a rudder boat.
And the simulator consumes achieved tau mapped back through the effector
model, so saturation and underactuation are testable before hardware (D-020).

Sailing is recorded as a future vessel class, not an effector kind:
achievable sail force depends on wind, speed stops being a free variable,
and tacking is a maneuver above the control law, so the changes land in
guidance (polar, no-go zone) plus a slow trim loop. The only obligation on
this design is that the effector table tolerates effectors that do not
consume tau. Effector schema fields are manifest v0.4 business and freeze
after the allocator exists, per D-022's sequencing logic.

## D-027: Output termination is declared per effector; a failsafe path must survive conn-process death

Symmetry with the sensor side: effector outputs reference a manifest bus the
way sensors do, and each bus kind has an output backend. Three are named: the
$CXOUT serial bridge (bring-up, Phase 6b), Cyphal actuator nodes (reference
deployment, Phase 7), and direct PWM from conn-node timer pins (new bus kind
"pwm"). The admission rule is that every effector needs a failsafe path that
survives death of the control process: the bridge MCU watches line silence, a
Cyphal node watches heartbeats, and direct PWM has only what the platform
provides. On the H7 that is the hardware watchdog plus safe timer defaults,
so the H7 profile implements pwm in Phase 8; the hosted profile has no
independent path to zero and refuses a pwm bus at boot. On Linux, directly
connected means the serial bridge, whose MCU is the watchdog.

Calibration placement follows D-018: what shapes control sits under the blob
hash. Direct PWM has no far end, so its calibration is manifest data by
necessity. The serial bridge commands final per-channel microseconds rendered
at the conn node from manifest calibration (thrust curve, endpoints,
direction), keeping the bridge firmware truly dumb: copy fields to channels,
fail safe on silence, never reflash when propellers change. Cyphal nodes are
commanded in physical units and own their local servo calibration, audited
through command-then-report rather than the hash.

The output backend trait is deliberately not built with the first backend:
one implementation is a single-use abstraction. It crystallizes when the
Cyphal backend lands in Phase 7, one phase away.

## D-028: Cyphal backend, and the output backend trait it crystallizes

Status: accepted. The transport layer (coxswain-cyphal), the output backend
trait, and the `CyphalActuatorBackend` (command out, feedback/power in) have
landed; the hosted integration and the schema it needs are D-029. The trait
and backend design below was proposed for discussion before the backend code,
per the working style (D-027 deferred the trait as an explicit architectural
act).

Settled and built: a hand-rolled coxswain-cyphal crate, zero dependencies,
no_std, no alloc, same discipline as coxswain-n2k and coxswain-crsf. Not
canadensis: pulling a large Cyphal stack into the control path contradicts the
established zero-dependency parser pattern and the no_std-with-injected-IO
invariant, and our actuator nodes are our own firmware, so we need the
transport, not a general-purpose Cyphal node. Scope is the classic Cyphal/CAN
v1.0 message layout (13-bit subject-ids, the format the stable spec, the
OpenCyphal Wireshark plugin, and v1.0 libcanard use, so a standard analyzer
can still inspect the bus) and single-frame transfers only: the actuator
command, feedback, and power messages each fit one CAN frame, so multi-frame
reassembly (transfer CRC, toggle) is deliberately unbuilt and a received
multi-frame transfer is reported, not mis-decoded.

Proposed: the output backend trait sits at the physical-units boundary, the
allocator's per-effector `ActuatorOutputs` (newtons, radians), not at the
rendered-microseconds boundary the $CXOUT serial backend currently consumes.
This is the load-bearing consequence of D-027: the serial bridge renders
manifest PWM calibration into microseconds at the conn node (dumb far end),
while a Cyphal node is commanded in physical units and owns its local
calibration. So crystallizing the trait moves the microsecond rendering from
the hosted wiring down into the serial backend, and the Cyphal backend sends
the physical values straight through. Both backends take `ActuatorOutputs`;
each decides how the far end is addressed and calibrated.

Proposed message set (our nodes, our firmware, minimal): a per-effector
setpoint command (one f32 physical value, conn to node), a per-node feedback
(achieved f32, node to conn) for the command-then-report comparison surfaced
to supervisor health (D-010), and a power status (bus voltage f32) from the
power-monitoring node into the failsafe matrix, reusing the existing
`PowerStatus` intake the $CXPWR path already feeds. Command-then-report
compares commanded against reported per effector and flags a divergence to
health; the exact tolerance and the health surface are open until the backend
lands. SocketCAN wiring on the hosted profile mirrors the N2K path and is
vcan-tested in CI; the physical actuator node firmware is Phase 9.

## D-029: Effector output is per-bus-kind; the Cyphal integration (schema_version 4 -> 5)

Status: accepted. Wiring the hosted profile to actuate over Cyphal (D-028's
backend, TASKS Phase 7) needs the manifest to carry per-effector Cyphal
addressing, which a `pwm`/`actuator_uart` effector does not have. An effector's
output wiring is therefore not a flat pair of fields but a sum type over its
bus kind: `EffectorOutput::Serial { channel, pwm }` for `actuator_uart`/`pwm`
(D-027's dumb far end, rendered to microseconds at the conn node), and
`EffectorOutput::Cyphal { node_id, command_subject, feedback_subject,
report_tolerance }` for `cyphal_can` (physical units straight through, the node
owns its calibration). The compiler picks the arm from the effector's bus kind
and rejects the other arm's fields, the same pattern as the kind-specific
geometry fields (D-026). This changes the signed blob layout, so the schema
version bumps 4 -> 5 (D-018): old readers reject new blobs and new readers
reject old ones, no migration, the same doctrine as every prior bump.

Three placement decisions settle the rest of the Cyphal wiring:

- The conn node's own id on a control bus is a `node_id` on the `cyphal_can`
  `[[bus]]` entry: the conn node is a participant on its own bus. Required
  when that bus carries effectors; it joins the per-bus node-id uniqueness
  check alongside sensor and effector node ids.
- The power node's voltage subject is a `subject` on the role=power `[[sensor]]`
  that already sits on the bus, next to the `node_id` it publishes from, not a
  bus-level field divorced from the sensor it describes. Optional: a Cyphal
  actuator bus need not have a power node, and the failsafe matrix already
  tolerates an absent power link (Core's NaN boot voltage). So the backend's
  `power_subject` is an `Option`.
- The command-then-report divergence tolerance is per effector, in that
  effector's physical units (newtons for a thruster, radians for a rudder): a
  single bus-wide scalar cannot be dimensionally right for both. This moves the
  tolerance out of `CyphalActuatorBackend::new` and onto each `CyphalEffector`.

Effectors and `[[actuator_node]]` stay mutually exclusive, as on the serial
path (the rudderboat vessel has effectors and no actuator_nodes). A
Cyphal-actuated allocator vessel declares `[[effector]]` on the `cyphal_can`
bus with node_id plus subjects, and no `[[actuator_node]]`. `[[actuator_node]]`
has no runtime consumer today (it is descriptive far-end failsafe metadata for
Phase 9 firmware that does not exist yet); folding node-local failsafe and
heartbeat back into the effector, or re-linking the two tables, waits until
that firmware needs it.

Hosted integration: the `cyphal_can` control bus is D-011's transmit-allowed
exception, so `hosted/src/can.rs` gains a `write_frame` and the module's
listen-only invariant is carved to that one exception (N2K stays listen-only).
For a `cyphal_can` bus carrying effectors, the profile builds a
`CyphalActuatorBackend` from the manifest, drives it through the output backend
trait with a CAN sink, and feeds received frames through `handle_frame`:
power to the existing `PowerStatus` intake, per-effector divergence to an
`actuation` source in the published health telemetry, mirroring the estimator
source (D-010's command-then-report reaching the observable surface).

## D-030: Manifest authoring reshape, uniform nesting and one position notation (schema_version 5 -> 6)

Status: accepted. Two consistency questions raised against the v0.6 schema
(schema doc open questions 5 and 6, sketched in the 2026-07-14 diary) are
settled together, since both change the authored shape and ride one bump.

Uniform nesting. The schema resolves four discriminated unions (`bus.kind`,
`sensor.role`, `effector.kind`, and the effector's referenced bus kind), each
gating a different set of sibling fields. v0.6 carried them inconsistently:
`[sensor.nmea0183]` and `[effector.pwm]` nested, while bus-kind fields, effector
geometry, and Cyphal wiring sat flat in a bag of optionals that the compiler
sorted by hand. Every "field X is valid only for kind Y" rule was a hand-written
check. From v0.7 the rule is uniform: identity and cross-reference fields (`id`,
`kind`, `role`, `bus`, `port`, `license`) stay flat; every discriminant-gated
field lives in a named sub-table (`[bus.<kind>]`, `[effector.<kind>]` for
geometry, `[effector.output]` and its `[effector.output.pwm]` for wiring). With
`deny_unknown_fields` a misplaced field is then a parse error, not a silent
default or a compiler special-case. This is chosen deliberately after the
2026-07-14 session found two settled invariants the compiler was not enforcing:
converting hand-written placement checks into parse-time structural guarantees
removes that class of gap. The cost is a taller file and churning every fixture,
paid once, pre-release.

One position notation. Body-frame mounting position was spelled two ways,
`lever_arm_m = [x, y, z]` on sensors and `pos_x_m`/`pos_y_m` on effectors. From
v0.7 both use a single `pos` array. The sensor's stays flat and three-element
(`pos = [x, y, z]`), kind-independent since every sensor has a 3-D mounting
offset. The effector's moves into its `[effector.<kind>]` geometry table at the
arity the Fossen 3-DOF model uses: `pos = [x, y]` for a thruster, `pos = [x]`
for a rudder (the model takes only its longitudinal lever). A fixed-size array
per kind keeps the arity parse-time-checked rather than validated by hand, which
is why the effector position nests with the rest of its kind-gated geometry
instead of sitting flat. This is an authoring change only: per invariant 3 the
compiled contract types are the internal truth and do not move, so `pos` maps to
the same compiled `lever_arm_m`, `pos_x_m`, and `pos_y_m` the estimator and
allocator already consume. The blob layout is therefore unchanged; only the
`schema_version` integer bumps.

Enforcement, not just relocation. Nesting plus `deny_unknown_fields` rejects a
misplaced field within a correctly-selected sub-table at parse time, but not a
whole sub-table authored for the wrong discriminant (`[sensor.compass]` on a
wind sensor, `[effector.rudder]` on a thruster), since those remain structurally
optional. v0.7 adds one narrow "unexpected sub-table for this role/kind" check
per union to close that, replacing the former field-by-field presence checks.
This turns previously-legal-but-meaningless field combinations into compile
errors, which is the intent: the same class of silent slip the 2026-07-14
session found unenforced.

Deferred. `[estimator].origin` names the frame the positions are measured
against but is still parsed and discarded (the contract does not carry it, and
per D-022 the schema does not guess what the estimator needs from the frame
ahead of the estimator). Relocating it into a dedicated `[geometry]` (or
`[conn_node]`) section is left until the estimator answers that, rather than
reshuffling a discarded field now and risking a second move.

The bump. schema_version 5 -> 6 (D-018): a v5 reader rejects a v6 blob outright,
no migration, the same doctrine as every prior bump. The bump is forced by the
authored shape changing, even though the compiled layout does not, so the host
tool rejects a v5 manifest against the v6 model and vice versa cleanly rather
than mis-parsing. Blast radius: `toml_model.rs` and `compile.rs`, every golden
and rejection fixture, the two example manifests, and the schema doc; the
contract crate and the blob reader are untouched.

## D-031: Sensor lever-arm compensation, GNSS-only and planar

Status: accepted. The estimator has fused every sensor as if it sat at the
model's reference point. A GNSS antenna mounted off that point does not measure
the reference point's motion: its position leads or lags by a heading-dependent
offset `R(psi)*r`, and its ground velocity carries a `omega x r` term that a
yawing vessel shows even when the reference point is still. This settles that
the estimator compensates for it, and how far.

Scope, and why it is bounded. The correction is GNSS-only. Heading is
orientation and invariant to translation; a yaw-rate gyro reads the same
anywhere on a rigid body; no linear acceleration is fused, so there is no
accelerometer lever-arm term. Only the GNSS position and GNSS SOG/COG paths
change. It stays 3-DOF planar: with no roll or pitch in the model, antenna
height does not project into horizontal position, so the offset carried and used
is planar `[x, y]`, with `z` reserved for a future 6-DOF model.

The frame the offset references. The math needs each sensor's offset relative to
the model's reference point (where the Fossen coefficients are defined), not the
`origin` label. The simulator plant and the estimator agree on that point by
construction, so the closed loop is self-consistent without resolving what
`origin` names. `origin` stays a commissioning concern (it tells the human where
to measure offsets from) and stays deferred per D-022. This entry answers the
part of D-022's frame question the estimator actually needed (a per-sensor
planar offset), and does not force the `[geometry]` schema relocation.

What moves. The contract `SensorConfig` grows one field, the planar body-frame
offset (a D-023 change, small and exactly what the estimator needs). The
manifest already authors `pos` (v0.7) and compiles a lever arm it then dropped;
it now carries it through to `SensorConfig`, with no schema change and no
`schema_version` bump. The simulator's GNSS sensor models emit at the antenna
(`R(psi)*r` on position, `omega x r` on the body velocity feeding SOG/COG). The
estimator's position and SOG/COG updates extend `h(x)` and the Jacobian with the
offset terms; the position update gains a `psi` column, which retires the
top-left-2x2 fast path in `update_position`/`update_position_cov`.

Three calls settled with it: the offset is carried as planar `[f64; 2]` (honest
to the 3-DOF math, `z` reserved); compensation is done properly in `h(x)/H`, not
by pre-rotating the raw measurement, so cross-covariance is correct and an
off-centre antenna's position contributes weak heading observability; and
because that new `psi` column feeds a low-noise high-rate measurement into
heading, the no-gyro / heading-only 1 Hz divergence case (diary 2026-07-10) is a
required regression gate for the work, not an afterthought. Backward compatible
by construction: offset `[0, 0]` makes every new term vanish, so existing replay
and sim cases are unchanged.

## D-032: Estimator fusion is unordered inverse-variance weighting, not a priority list

Status: accepted. The manifest's `[estimator]` `gnss`/`heading`/`imu` lists read
as priority orders (the example even labelled them "fusion priority order,
provisional"), but the estimator never used order. This settles what it does and
makes the schema say so. No blob-format change and no `schema_version` bump: the
lists stay arrays of sensor ids, only their documented meaning and one validation
rule change.

The lists are unordered `inner_loop` licensing sets. Every licensed sensor in a
set is fused as its measurements arrive, inverse-variance weighted by that
measurement's declared std. There is no priority order and no failover: order is
ignored, and a sensor's influence comes from its declared std and its
staleness/health, not its position in the list. Inverse-variance weighting is the
statistically correct combination for independent measurements and uses all the
information, where a priority/failover scheme would discard some and need a
hand-tuned switchover. Failover tiers remain a future extension if a vessel ever
carries redundant sensors of very different quality; nothing needs them now. A
duplicate id within a set is now rejected (`EstimatorSensorDuplicated`): a set
has no repeats, and a repeat would double-count that sensor in the fusion.

SOG and COG ride the `gnss` set, on the premise they come from the same physical
receiver as position; no separate velocity fusion list is added until a vessel
has an independent velocity source (a Doppler log is the case that would change
this).

Per-vessel noise parameters stay out of the manifest. Process noise Q is fixed
per-model in the estimator; measurement noise R is the per-measurement declared
std. Authoring per-vessel Q or R overrides needs the system-identification
campaign (parked), and inventing schema fields that cannot be populated is the
D-022 anti-pattern, so the schema deliberately does not grow noise fields now.
This is the one part of the former open question that stays open, and it stays
open for a stated reason rather than for lack of an estimator answer.

## D-033: The body frame gets its own section; origin moves off the estimator (schema_version 6 -> 7)

Status: accepted. `origin` (the named body-frame reference point, e.g.
"midship_waterline") sat on `[estimator]` and was parsed and discarded. The
estimator does not own the vessel's body frame: sensors, effectors, and the
estimator all reference it. This moves the declaration to a dedicated
`[geometry]` section that owns it, closing the Q6-origin relocation D-030
deferred.

Origin stays descriptive, not compiled. D-031 established that the control path
needs each sensor's offset relative to the model reference point, not the origin
label; the label only tells the commissioning engineer which physical point the
Fossen model's reference point corresponds to, so offsets are measured from the
right place. Nothing in firmware or the control loop reads it. So origin is
metadata like `[manifest].author`/`date`: it stays out of the blob and out of the
hash. Compiling an operationally inert value would be speculative and would put a
label that changes no behavior into the audit hash. The axis convention (x fwd,
y stbd, z down, WGS84) is fixed by D-023 and stays a documented invariant, not a
per-manifest field, so `[geometry]` carries only `origin` today.

The bump. schema_version 6 -> 7: the authored shape changes (origin leaves
`[estimator]`, `[geometry]` appears), so the host tool rejects a v6 manifest
against the v7 model cleanly rather than emitting an unknown-field parse error,
the same doctrine as D-030. The blob layout does not move, since origin was never
compiled; only the `schema_version` integer changes. Blast radius: `toml_model.rs`
(the field moves to a new `GeometryToml`), the version const, every fixture's
`schema_version` and the version-rejection tests, the hosted rigs' embedded
manifests, and the schema doc. With D-031 this completes the frame story: the
control path consumes per-sensor offsets, and the manifest declares the frame
they are measured in.

## D-034: Keelson bus kind and a declared self-sufficiency promise

Status: accepted. `--sim` (D-020) runs the plant inside the process. It cannot
host a third-party plant, a perception simulator in Keelson land, several
vessels in one scenario, or a bench where real actuators follow a simulated
plant. This adds a `keelson` bus kind: sensors on it are fed over zenoh by
whatever publishes there, effectors on it are rendered to zenoh. It is a bus
kind like `nmea0183_udp`, not a mode, so it composes with real buses in one
manifest.

Shape. The bus sits at the same two seams as every other bus: inbound messages
become contract `Measurement`s through `core.ingest`, outbound values are the
allocator's per-effector physical outputs, the same slice every output backend
receives. They are published directly rather than through the no_std
`OutputBackend`/`OutputFrame` trait, which keeps zenoh out of coxswain-drivers.
Drivers and parsers are bypassed for sensors on this bus; their own tests and
the replay harness cover them. Licensing applies unchanged, so an `enrichment`
sensor on a `keelson` bus is rejected from fusion exactly as on any other bus. A
`keelson` bus needs no `--port`; the manifest specifies it fully, as for
`nmea0183_udp`.

Self-sufficiency follows the path, evaluated per bus from its kind, segment, and
source pinning, not from the protocol. Serial, CAN, SPI, I2C, and PWM buses
terminate at the conn node. An `nmea0183_udp` bus does when it is on `segment =
"conn"` with `source_ip` pinned, the condition D-014 already sets for
`inner_loop`. A `keelson` bus is always external in this entry: its path runs
through a zenoh router and its publishers cannot be pinned. A router-less,
pinned zenoh peer on the conn segment would be conn-terminated on the same
reasoning; classing it so is left to its own decision, and effectors on it would
still meet D-011. The manifest declares `[conn_node] self_sufficient = true |
false`, and the compiler requires the declaration to match the manifest exactly:
`true` if and only if no `inner_loop` sensor and no effector sits on an external
bus. Enrichment sensors on an external bus do not affect it. A mismatch either
way is a compile error, so the declared value is never stale.

Why declared and checked rather than inferred: inferring it would let one
changed bus reference silently downgrade the vessel's guarantee. Declaring it
makes a downgrade an explicit line in the manifest diff, and the check makes
intent and content agree, the same pattern as license subset rules (invariant
4) one level up. The promise is compiled into the signed blob, so the
commissioning signature approves it and the manifest hash (D-018, D-024)
records which promise was in force. It is published in health, so operators,
claimants, and shore can tell a bench rig from a vessel at runtime.

Enforcement at boot. Release builds refuse a manifest with `self_sufficient =
false`. The `keelson` bus backend and acceptance of such manifests sit behind a
`keelson-bus` cargo feature on coxswain-hosted, off by default; the release
image (contrib/docker) builds default features, and a separate image tag
carries the feature. The manifest cannot protect against being deployed to the
wrong place; the binary can. Running a non-self-sufficient setup on water stays
possible, but only by deliberately deploying the test image. H7 release
firmware refuses the same way; the `keelson` bus kind is hosted-only.

Invariant 1 is amended, not relaxed, for vessels: a manifest that declares
itself self-sufficient must be, and only such manifests run on a release build.
CLAUDE.md invariant 1 carries that sentence.

Mixed setups are allowed on test builds: real actuators driven from a
simulated plant on a bench, or one simulated sensor beside real ones. This
entry adds no access control for `keelson` buses. Security is assumed at the
network boundary, as it already is for `nmea0183_udp` (D-014); a zenoh-level
policy would apply to both and is not designed here.

Effectors on a `keelson` bus are a test-build exception to D-011 and D-027, not
a revision of them. zenoh pub/sub is the broadcast transport with no authority
model that D-011 keeps actuator commands off, and nothing on a `keelson` bus
provides D-027's failsafe path that survives conn-process death. Both hold
unchanged for every self-sufficient manifest, which by the rule above has no
effector on an external bus. In a mixed setup, whatever renders a `keelson`
effector onto real hardware owns that failsafe; Coxswain does not claim it.

Wire. Same zenoh session as the Keelson adapter; one router, no second network
setup. Payloads are Keelson's well-known subjects and messages, so any
Keelson-speaking simulator works without a Coxswain-specific schema. Separation
from telemetry comes from the entity, not the subject: the simulator publishes
under the entity id the bus declares (`[bus.keelson] entity`), which the
compiler rejects if it equals the vessel's own, because Coxswain's raw and fused
telemetry already occupies `location_fix` and the rest under the vessel entity
and would otherwise be ingested as input. Inbound, the source id is the manifest
sensor id, the name Keelson 0.6 allows a simulator authoring its own vessel
(§2.1.2). Outbound, Coxswain is the producer on the bus entity: setpoints go out
under `coxswain/<effector id>`, and Coxswain declares its liveliness there.
`coxswain_keelson::KeelsonBusPeer` implements the far side. Coxswain subscribes
to exact keys derived from the manifest, not wildcards. Message definitions and
key helpers live in coxswain-keelson; the backend lives in coxswain-hosted.

Mapping, in. `location_fix` (covariance in-message) for GNSS position,
`location_fix_quality` for fix mode, `heading_true_north_deg` with
`heading_accuracy_deg`, `yaw_rate_degps`, `speed_over_ground_knots`,
`course_over_ground_deg`, `battery_voltage_v` for `PowerStatus`. Injection is at
the measurement level, so a compass sensor arrives as true heading; declination
is the simulator's concern. Mapping, out: one message per effector per tick,
rudder angle and thrust setpoint by effector id.

Missing from Keelson, coxswain-specific subjects until upstream has them, in the
existing `depth_below_transducer_m` manner, then retired:
`yaw_rate_accuracy_degps`, `speed_over_ground_accuracy_knots`,
`course_over_ground_accuracy_deg` (following `heading_accuracy_deg`), and
commanded actuator values, `rudder_angle_deg_setpoint` and
`thrust_newton_setpoint` (first named `rudder_angle_setpoint_deg` and
`thrust_setpoint_newton`, renamed to Keelson's `<measurement>_setpoint` rule
once keelson #316 merged; Keelson dev registers the thrust one, and outputs
already republish every tick as that rule asks of an executor). Keelson's
`rudder_angle_deg` means the actual angle
and `force_newton` is a general force vector; publishing commands on them would
collide with a simulator's or a later actuator's reported state. The mapping is
confirmed against Keelson 0.6.0-pre.19, which also vendors `LocationFixQuality`;
`Decomposed3DVector` is not needed, since thrust goes out as a
`TimestampedFloat`.

Uncertainty. Keelson carries value and accuracy on separate subjects, and most
streams have no accuracy subject at all. Each value takes its std from the
latest accuracy message from the same source id, if that is within `GST_MAX_AGE`
(1.5 s), the window the 0183 driver already uses to pair GST with GGA; otherwise
from the default the real driver uses for that measurement kind
(`NMEA0183_HEADING_STD_RAD`, `SOG_STD_MPS` and the COG derivation from it,
`fallback_std_m` for position), under the same bound as the driver self-test: a
default never claims finer precision than a good measured value. A
`location_fix` with covariance type `UNKNOWN` or an all-zero covariance counts
as no accuracy; fusing a zero std would treat the fix as perfect. Yaw rate has
no real driver yet, so it gets one new constant, documented as crude like
`SOG_STD_MPS`. Fallback is logged once per sensor and published per sensor in
health (std measured or defaulted), so a test can assert on it. Rejected:
dropping values without accuracy (no stock Keelson simulator could feed yaw
rate, SOG, or COG, and the bus would diverge from the real driver path);
per-sensor std in bus config (configuration D-032 keeps out until system
identification can fill it).

Timing. Free-running clocks, as with hardware. Coxswain stamps each `keelson`
bus message on arrival with its own monotonic clock and ignores the simulator's
time, as it does for serial bytes. The simulator publishes at realistic rates
and consumes outputs as they arrive. Latency, jitter, and loss reach the
estimator as they would on a vessel, and a silent simulator trips staleness and
failsafe like a dead sensor. Runs are not bit-reproducible; reproducibility
stays with `--sim` and the replay harness. `--sim` refuses a manifest whose
`keelson` buses carry sensors or effectors: two plants would feed one estimator.

Markers. Health publishes the measurement source in use, `io_source =
"buses"` or `"sim"` (the in-process plant), next to the self-sufficiency
promise, so `--sim` gets the same treatment. Arming and conn claims work as
normal with either source, since testing them is the point.

Rejected: a `--sil` mode mutually exclusive with `--port` (this entry's first
draft). It made "simulated data never reaches a real actuator" structural, but
forbade mixed setups and duplicated the bus concept as a mode.

Schema: `schema_version` 7 -> 8 (the bus kind, its `[bus.keelson]` sub-table,
and `conn_node.self_sufficient`). A SIL variant of a vessel manifest differs in
bus references and therefore in hash.

Open within this entry: a `coxswain-manifest` subcommand that derives the SIL
variant from the vessel manifest so the two cannot drift, deferred until the
first SIL rig shows whether hand-kept variants drift in practice; actuator
feedback from the simulator (Cyphal-style reports, where its `rudder_angle_deg`
would come in), deferred until a test needs it; proposing the missing subjects
upstream to Keelson; and whether a raw-sentence injection mode is worth adding
to exercise the drivers, deferred with no current case.

## D-035: Coxswain owns its conn; the Keelson adapter implements Keelson's interfaces

Status: accepted. Rewritten after keelson #399, which proposes adopting
Coxswain's conn design as Keelson's `conn/v1`; the first draft composed the
supervisor with Keelson's `command_authority` lease, which #399 supersedes.

The conn's semantics are Coxswain's: the supervisor's rules and the contract
crate's types (`ClaimantId`, `Setpoint`, `ConnState`, `ArmingState`, and the
claim and arm results). They change only by Coxswain's own decisions. Coxswain
defines no external wire protocol of its own for them. The Keelson adapter
implements Keelson's standard interfaces as they stand at the pinned Keelson
version and translates to and from the contract crate, which invariant 3 and
D-003 already require of every external interface. Keelson is free to
standardize whatever it decides; when it changes, only the adapter changes, and
only when Coxswain moves its pin. The split follows one rule: share vocabulary,
own contracts. Keelson owns the bus conventions (key shapes, liveliness,
envelope, naming; D-008 gives it keyspace governance) and the well-known
subjects, and Coxswain follows them. Coxswain owns its authority semantics.
Owning one wire format jointly would tie Coxswain's development pace to
Keelson's.

Translation rules for the adapter:

- Representation, never authority. It converts formats. It never grants,
  holds, renews, or keeps the conn alive on anyone's behalf (invariant 2). An
  interface whose semantics the supervisor does not have, such as a lease
  handed to a named station or a command that should outlive its sender, is
  refused, not emulated.
- Served whole. An interface the adapter serves answers every procedure
  (Keelson's full-interface rule); one with no internal counterpart replies
  with a typed unsupported result, never silence.
- Internal-only state, such as `self_sufficient`, `io_source`, and failsafe
  causes, goes on coxswain-specific subjects or is proposed upstream. Losing
  detail outbound is acceptable for telemetry, never for authority.
- Interfaces that act on the vessel are served as the calling station's own
  claimant operations. A `vehicle_navigation/v1` target becomes that station's
  setpoint (`StationKeep` or `FollowPath`); `vehicle_lifecycle/v1` arm and
  disarm become the supervisor's `arm` and `disarm` for its claimant. The
  supervisor's rules apply unchanged: only the holder may set a setpoint, arm
  or disarm, and anything else gets a typed refusal. The station keeps its
  own heartbeat. When it goes silent the conn lapses as for any claimant;
  the adapter never holds a target on its behalf. A call that cannot be
  attributed to a registered claimant is refused.

Command and telemetry are separate interfaces in the adapter. A claimant can
move the vessel and a telemetry receiver cannot; losing a claimant is a
supervisor event (heartbeat loss, failsafe) and losing a receiver changes
nothing. A deployment can offer telemetry without command and the reverse, and
a consumer can observe without anything that can register or claim. The command
interface is the only path by which anything above the conn node affects
actuation. Vocabulary per docs/glossary.md.

Whatever Keelson settles for authority among stations (the `command_authority`
lease, a roles stack, or `conn/v1`), the supervisor stays the only arbiter
onboard. An external lease or role decides which station above may try, never
whether its claimant gets the conn, and manifest-declared preemption (D-025)
applies regardless. Until Keelson settles, the adapter keeps serving the
current protocol (`coxswain_conn.proto`, the pre-0.6 RPC key shape).

Code consequence, once accepted: `VesselEndpoint` splits into a telemetry
publisher and a command server, opened separately; an observer client stands
beside `ClaimantClient` and cannot register or claim; the adapter gets
conformance tests against the vendored Keelson protos. Serving a Keelson conn
interface waits for Keelson to merge one. Hosted opens both; neither has a
switch until a deployment needs one.

## D-036: The vessel publishes its guidance references as Keelson setpoints

Status: accepted. Keelson's `<measurement>_setpoint` rule (keelson #316, dev
after 0.6.0-pre.19) has the executor, the controller holding a reference,
publish it, republished while in force and silent when none is. On a Coxswain
vessel that executor is guidance.

Guidance records the reference it closes on each tick and exposes it through a
getter: an optional heading and an optional speed, in a small type in
`coxswain-contract`, so guidance stays no_std and `tick` keeps its signature.
`Core` carries it in `TickOutput`, empty when disarmed or without a state
estimate. The adapter publishes it at the tick rate under `coxswain/guidance`:

- `heading_true_north_deg_setpoint`: the heading the yaw loop closes on, in
  every mode that has one. HeadingSpeed's commanded heading, the near zone's
  hold heading, the far zone's and reapproach's bearing to the target, and the
  LOS course in FollowPath. LOS commands a course but the loop closes on
  heading with crab unmodelled, so the heading subject is the true statement;
  `course_over_ground_deg_setpoint` would claim a loop that is not closed.
- `speed_over_ground_knots_setpoint`: the surge reference, where there is one
  (HeadingSpeed, FollowPath, the approach legs). The loop closes on body surge
  over ground (the EKF's `u`, GNSS-referenced, no current estimated). SOG
  equals surge only with no sway, so in a crab the published value understates
  the SOG the vessel is making. Keelson has no surge subject and STW would be
  wrong outright (no water-relative speed exists), so SOG is the nearest
  honest subject and its limit is stated here.

What is in force is the supervisor's directive, not the claimant's setpoint: a
failsafe or geofence station-keep publishes its own references. Idle,
DirectEffort, the drift regime, and the near zone's speed have no reference and
publish nothing on that subject. The subject liveliness tokens stay up
throughout (Keelson 0.6 §5.2). No yaw-rate setpoint: the heading PD has no
explicit rate reference. Both subjects were registered on Keelson dev but not
at the then pinned 0.6.0-pre.19; 0.6.0-pre.20 registers them, as it does
`thrust_newton_setpoint` (D-034).

## D-037: A stop is a supervisor input, not a claimant verb; recovery is a declared claimant

Status: accepted. Prompted by keelson #399's decision record (R3, R5, C1, and
coxswain item 3), and by a defect it names: the RC kill maps to `disarm`,
which is holder-only, so while any other claimant holds the conn the kill
switch does nothing.

A stop is a new supervisor input from a declared stop source. While any stop
source is engaged, the vessel is disarmed whoever holds the conn, `arm` is
refused, and the failsafe matrix reports `Stop` above every other cause.
Releasing a stop re-arms nothing: arming is the holder's call afterwards, as
after critical voltage. The conn is untouched. A stop is not a claim, never
takes the conn, and the holder keeps it through the stop. This is the
semantics of Keelson's `safety_state` (keelson #332): not CLEAR means stopped
and arming refused, and CLEAR permits arming without performing it.

A stop is accepted from any declared source, external ones included, because
it only removes actuation. Invariant 1 forbids depending on something above
the conn node, not being stopped by it. Conn-process death is already covered:
D-027 gives every effector a failsafe path that stops actuation when the
process dies. So the supervisor's stop covers the live process and D-027 the
dead one, which is what Keelson's R3 asks of a kill.

Sources, declared in the manifest:

- The RC kill channel, conn-terminated. This replaces today's kill-as-disarm.
- Keelson `safety_state`, external, through the adapter, once Keelson merges
  it. Until then the input exists and only RC drives it.

Silence. A stop source that goes silent raises a health warning and stops
nothing, unless the manifest declares that source stop-on-silence. On an
external source that declaration makes the control path depend on the bus,
so the compiler counts it against `self_sufficient` (D-034). Only a manifest
declaring `self_sufficient = false` may set it there, and release builds
refuse those. On RC, which is conn-terminated, it is allowed on any manifest:
stopping on RC link loss is the usual setup for first water trials. The
declaration is required, never defaulted, as trust is declared.

A source reports its state on every frame it delivers, and the supervisor
judges silence from that stream. The window is `claimant_heartbeat`, the one
that already says a link is gone, so there is no new knob. A source never
heard from counts as silent, so a stop-on-silence source must be heard
before the vessel can arm. An engaged stop holds until the source reports a
release: going silent while engaged releases nothing. A `--sim` run opens no
RC link, so it drops the RC stop source rather than read the missing
transmitter as a dead one.

RC is a bus with two functions, and this amends D-025. The kill channel is a
stop source. The claimant function (takeover, manual helm through
`DirectEffort`) becomes optional per vessel and moves to an `[rc.claimant]`
sub-table: an `[rc]` table without one is kill only. While kill is engaged
the RC claimant's effort stream runs zeroed rather than stopping, so a stop
does not cost RC the conn it holds. Keelson's R3 and R4 (RC never a claimant,
no remote direct effort) are Keelson's fleet policy. Coxswain keeps the RC
claimant available because it is the human takeover path that works with
nothing above the conn node alive, which is D-025's reason and still holds.
Loss of an RC claimant that holds the conn stays `ClaimantLost`.

Recovery (Keelson's R5) needs no new mechanism. Keelson's safety supervisor
reaches Coxswain as an ordinary claimant. Its manifest-declared priority ranks
it above every station (D-025), so it preempts with `request_conn` and streams
`StationKeep` or `Idle`. Losing it is `ClaimantLost`, like any holder. It
cannot stop the vessel; a stop goes through `safety_state`. Coxswain's
in-loop reflexes (critical voltage, position degraded, geofence, claimant
lost) stay in the supervisor and outrank every claimant, because they must
work with the bus gone.

Code consequence:

- **Contract and supervisor (no_std).** `StopSource` and its declarations in
  `SupervisorConfig`, `stop_report`, `FailsafeCause::Stop`, `ArmError::Stopped`
  (`REFUSED_STOP` on the wire), and `Directive::stop_silent`, which health
  telemetry carries.
- **Manifest.** `[rc] stop_on_silence`, required, and the optional
  `[rc.claimant]`. Schema 9.
- **Hosted.** The RC kill drives the stop input, and the kill-as-disarm
  dead-man re-issue is gone.
- **Later, with keelson #332.** The `safety_state` source: its consumer in
  the adapter, its manifest declaration, and the compiler rule that counts
  stop-on-silence on it against `self_sufficient`. The rule has nothing to
  check until an external stop source exists.

## D-038: Claimants unregister; conn changes are events; the base path is manifest data

Status: accepted. Prompted by keelson #399's decision record, coxswain items
2, 4 and 5.

**Unregister.** Registry slots are freed only by an explicit `unregister` from
the claimant itself; there is no eviction. A claimant that holds the conn and
unregisters releases it first, with release's semantics: an armed vessel holds
station on its own authority (D-008). `AUTONOMY` is pre-registered and cannot
unregister (`PERMANENT` on the wire). A full registry still refuses with
`RegistryFull`. Eviction of silent claimants was considered and rejected: it
frees nothing when every registered claimant is alive, and it takes a slot from
a claimant that is quiet by design. Coxswain's conn protocol gains
`conn_unregister`, same request and reply as the other conn calls.

Keelson's conn interface has no unregister, so the adapter infers one. It
unregisters a station when the station's Keelson liveliness token goes, if
the interface gives stations one, and otherwise after the station has sent
nothing (no setpoint, no call) for ten times `claimant_heartbeat`. Either
way it only removes authority, which D-035 permits; it never grants or
renews any. This lands with serving Keelson's conn interface; until then the
only path is Coxswain's own `conn_unregister`.

**Conn events.** `conn_state` is a 1 Hz snapshot, so a preemption or a loss
between two samples is invisible, and the failsafe cause is not published at
all. A coxswain-specific `conn_event` subject carries one message per change
of holder, arming, or failsafe cause: the new state, the previous holder, and
the cause. Causes: granted, preempted, released, unregistered, holder lost,
armed, disarmed, stopped (D-037), and failsafe, with the failsafe cause
attached. The supervisor is unchanged. The hosted loop compares the
supervisor's conn, arming and failsafe before and after each claimant call
and each tick; a change after a call takes the call's cause, a change in a
tick takes the tick's (holder lost, a failsafe, a stop). `conn_state` stays
the snapshot late joiners read, and health gains the failsafe cause.

**Base path.** The Keelson base path is hard-coded `keelson`. It joins
`vessel_id` in the manifest as `[manifest] keelson_base_path`, optional,
defaulting to `keelson`. It is the other half of the vessel's key prefix,
`vessel_id` being the entity, so it is per-vessel naming, not deployment
plumbing. A hosted flag would not reach the H7, which has no command line,
and a compile-time constant would mean one firmware image per fleet. It has
no control-path effect, so signing it costs nothing. The router endpoint is
different: it says where the vessel's network is, not what the vessel is
called, and stays out of the manifest (`--connect` on hosted). Keelson buses
(D-034) use the same base path: one vessel, one Keelson network. Schema 10.

## D-039: A turn order beside `HeadingSpeed`

Status: accepted. Prompted by keelson #399's decision record, R2 and coxswain
item 8: Keelson's navigator streams `HeadingSpeed` and asks for a rate of
turn beside it.

`Setpoint::TurnRateSpeed { rate_radps, speed_mps }`. Guidance advances a heading
reference at `rate_radps` and closes the heading loop it already has on it, with
the rate as the damping term's reference: `kp_psi * (psi_ref - psi) - kd_psi *
(r - rate)`. The reference starts from the heading reference in force on the
previous tick if there was one, else from the current heading, so moving between
`HeadingSpeed` and `TurnRateSpeed`, or changing the rate, does not step the
heading. It advances by the state timestamps' difference, so guidance still
reads no clock. A previous reference more than a second old is stale (guidance
did not run, as while disarmed) and the turn starts from the heading instead. A
separate rate loop was rejected: it needs gains nothing has tuned, and the
heading loop already tracks a moving reference. The rate is not capped, but the
reference may lead the heading by no more than the error at which the yaw demand
saturates, `MAX_YAW_NM / kp_psi`, and never by more than a quarter turn. Without
a bound a rate the hull cannot follow lets the reference run away, and once it
leads by more than half a turn the wrapped error flips sign. The saturation
error alone is not enough: on the example vessel it is 3.4 rad, past half a
turn. With both, an unreachable rate degrades to turning as fast as the yaw
authority allows, and neither bound is a new knob. The damping term's rate
reference hides a flipped reference for a while, so the tests check the
reference's side of the heading, not only the demand's sign.

On the wire, Coxswain's setpoint message gains `turn_rate_speed`, in radians
per second like the rest of that message. Keelson's unit for rate of turn
is degrees per second; the adapter converts when Keelson's setpoint carries
one. Telemetry follows D-036: the advancing heading reference is published
as the heading setpoint, and the rate as `yaw_rate_degps_setpoint` under
`coxswain/guidance`. That subject was not registered at the then pinned
0.6.0-pre.19; 0.6.0-pre.20 registers it.

## D-040: The RC claimant is not claimable from the bus; a grant starts without a setpoint

Status: accepted. Two defects found reading keelson #489 (control ownership)
against this repo.

**RC's identity.** The adapter took any claimant id the bus sent. A bus client
using `[rc.claimant]`'s id preempted at RC's priority, and its setpoints
counted as RC's heartbeat, hiding a lost RC link. The adapter now refuses that
id: `RESERVED` on the conn RPCs, setpoints dropped. It is reserved whenever the
manifest declares it, whether or not the link is open. `AUTONOMY` is not
reserved: nothing on the conn node claims it, so the bus is its only way in.
This guards the conn-terminated takeover path (D-025), nothing more. Ids among
bus claimants are still claims, as the network is trusted (D-034).

Cost: only the holder arms and the RC adapter has no arm event, so a disarmed
vessel held by RC cannot be armed. The operator drops takeover, a bus claimant
takes the conn and arms, RC retakes. That needs something above the conn node
alive. Before, a bus client could arm under RC's id. The way out is an arm
event for RC (TASKS), not letting the bus speak as RC.

**Old setpoints.** Setpoints were cached per claimant until it unregistered,
so a claimant that lost the conn and regained it drove at once on whatever it
last sent, however old. Now only a setpoint received while its sender holds
the conn and nothing is stopped counts, and a grant or a stop clears it. Until the new holder's first
setpoint an armed vessel gets `Idle`, one stream period for a claimant already
streaming. Keelson's rule 8 (a displaced order never resumes by itself) asks
the same.

## D-041: Keelson's emergency stop and control ownership are the bus's only way to command

Status: accepted. Implements keelson #487 (`emergency_stop/v1`), #488 (the
`caller` attachment) and #489 (`control_ownership/v1`). Amends D-035,
D-037, D-038 and D-040 where said below.

**Pin.** D-035 waits for Keelson to merge a conn interface. This one is built
before that, against #489 at `e285d1e`, on the branch `keelson-control`. The
branch merges to `main` once a Keelson pre-release has the interfaces.
0.6.0-pre.20 has them, with the protos and interface registry unchanged from
`e285d1e`, and is the pin.

**One way in.** Coxswain is the executor `coxswain`, with one control group,
`motion`. Owning `motion` is holding the conn, and the supervisor decides who
does. Coxswain's own `conn_*`, `vehicle_arm` and `vehicle_disarm` RPCs and
`pubsub/setpoint/*` are removed in the same change that serves ownership:
two protocols at once are two doors to one conn.

**Who may call.** A station is the `caller` it claims (#383 will authenticate
it; until then the network is trusted, D-034). The manifest declares each one:

- `[[claimant]] caller`, the exact `{entity_id}/{source_id}`. Keelson also
  ranks whole entities; Coxswain does not, because a `ClaimantId` is one
  station. An undeclared caller is refused, where today an unlisted claimant
  gets priority 0. Nor
  may a caller be the vessel's own `{vessel_id}/coxswain`: its token is always
  there, so such a claimant would never be lost.
- `[[claimant]] may_reset`, who may clear a stop. A manifest that declares a
  caller must give it to at least one. With no caller declared anyone may
  reset, which is Keelson's rule.
- `[helm] max_surge_n` and `max_yaw_nm`, what a full deflection of a stream
  demands. Without it the vessel takes no streams from the bus.
- `[supervisor] stream_stale_ms`, when a connected stream counts as stale. At
  most `claimant_heartbeat_ms`, or the owner would be lost first, and at least
  200, two control ticks.

Declared callers are registered at boot and stay registered, so D-038's
inferred unregister is not needed. The RC claimant cannot have a `caller`,
which replaces D-040's reserved list. `AUTONOMY` can, which closes driving as
the boot holder without being declared. Schema 11.

A boot grant (`conn_grant_default = "autonomy"`) must prove itself like any
other: an `AUTONOMY` with a `caller` keeps the conn only while alive as below,
from `claimant_heartbeat` after boot. Otherwise a station would wait on the
consent of an owner that is not there. For the same reason a manifest with
callers and a boot grant must give `AUTONOMY` one. Keelson starts with nobody
in control; starting with autonomy is the manifest's declared exception.

**Ownership.**

| Keelson | Coxswain |
|---|---|
| rank | claimant priority (D-025) |
| `request`, no owner | `request_conn` |
| `request`, owned | pending. Never preempts, whatever the rank |
| `release` with `to` | a new supervisor operation, `hand_over` |
| `release` | `release_conn` |
| `take` | `request_conn`, which preempts on higher priority |
| `allow_takeover`, `take` for another caller | refused, `UNSUPPORTED` |
| reflex | `ClaimantLost`, to nobody. Fallback owner `none` |

`hand_over` is one operation so that a failed grant cannot cost the owner the
conn, and it counts as a heartbeat of the new owner, whose last one may be as
old as its request. The adapter keeps the pending request and its timeout; that is
bookkeeping, the owner's consent and the supervisor move the conn. RC is
published as the owner `{vessel_id}/coxswain/rc`.

**Staying alive.** An owner that has connected streams is lost when one is
silent for `claimant_heartbeat`. An owner that only gives orders is lost when
its source-level liveliness token goes, and is refused the conn if the token
is not there when it asks. This amends D-035's rule that the adapter keeps
nothing alive for a station: the token is the station's own presence, and it
vanishes if the vessel's own link drops too. Two costs, accepted: a hung
process whose session lives keeps the conn, and after a dropped link the
token can take zenoh's lease to go (10 s by default), during which the last
order stands.

A stream proves the station alive whoever publishes it, so an owner whose own
program has died keeps the conn while its joystick lives: someone may still be
steering. Not the vessel's own telemetry, which never goes silent; a mapping
to it is refused.

A token names its producer, which may be shorter than the caller's
`source_id`: `roc-gbg/console` covers `roc-gbg/console/2`. Any prefix of the
`source_id` counts.

Coxswain must not itself go deaf. Zenoh runs callbacks on the thread that
receives everything on a link, so a panic in one ends reception while the
vessel drives on. An RPC handler that panics is caught and answered
`INTERNAL`; any other bus callback that panics aborts the process, and the
effectors' failsafes and systemd take over (D-027).

Known risk: zenoh-ext 1.10 allocates whatever length a `caller` attachment
claims, so a malformed one from any bus client can exhaust memory and kill
the process. It comes back disarmed, and no longer stopped. Accepted on a
trusted network (D-034) until zenoh fixes it.

Keelson's section 5 forbids a token to a client that only calls RPCs, so a
station that publishes nothing cannot own `motion` here with orders alone.
Keelson as merged leaves such an owner undetected instead ("a token never
seen proves nothing"); that gap is not one for Coxswain to accept.

**Orders and streams.** A setpoint is now one of two things:

- An order (`vehicle_navigation/v1`) stands until replaced. It survives a
  handover and a take between stations while the vessel is armed. Disarming,
  a stop, a connected stream, RC taking the conn, a release to nobody, or
  losing the holder ends it, and it never resumes by itself. An order given
  while disarmed starts on arming, but only for the holder that gave it. A
  failsafe that leaves the vessel armed (position degraded, geofence)
  interrupts the order and does not end it: the holder is there to change it.
- A stream (`vehicle_control/v1` axes, RC sticks) belongs to the holder that
  connected it. A grant with a mapping keeps the previous output until the
  new stream's first sample, for at most `stream_stale_ms`: from the sample
  it came from, or from when the order ended. So connecting again keeps
  nothing alive. A stale stream is neutral. Orders are refused while streams are connected: the holder
  disconnects them first, so an order never takes the helm out of someone's
  hands unasked. Keelson leaves this open.

This replaces D-040's rule that every grant starts without a setpoint. Its
purpose stands: nothing a station sent before losing the conn comes back.

**Emergency stop.** A second `StopSource` (D-037), replacing the planned
`safety_state` source. Anyone may stop; only a caller with `may_reset` may
reset, naming the latched `request_id`. The adapter holds the `request_id`;
the supervisor sees engaged or not. The reply goes out after the tick that
wrote the cut outputs. The source speaks when there is something to say, so
it has no silence to judge and `stop_on_silence` does not apply.

While latched, every act from the bus is refused. The owner stays the owner:
its disconnected streams still count as its heartbeat, until the reset. RC can still take the
conn, as it does not arrive over the bus, but cannot arm.

An RC kill is not reported as a Keelson stop, since the bus could not reset
it. It stays in health as `Stop`.

Cost: if the bus dies while latched, nothing clears the stop but a restart,
RC included. Accepted: a stop nobody can lift fails safe. A reset gesture for
RC belongs with RC arming (TASKS).

**Interfaces served**, each whole:

- `emergency_stop/v1`, `control_ownership/v1`.
- `vehicle_lifecycle/v1`: `arm`; `emergency_stop` into the same latch, under a
  `request_id` Coxswain makes up, since the call has none; `set_mode` is `UNSUPPORTED`.
- `vehicle_control/v1`: axes `steering` and `throttle`, as `DirectEffort`.
- `vehicle_navigation/v1`: position target, cruise speed over ground, heading
  order. The speed is part of an order and ends when one would; a heading
  without one is held at rest. A target at zero speed, or without one, is
  approached at guidance's own speed and held. A path, to a target or along
  a route, is followed at 0.1 m/s or more, and one in force is not slowed
  below that: it would stand near still while under way, and turned into a
  hold it would run to the target faster. A course over ground, a speed through water, a turn rate or radius
  and a forced turn direction are `UNSUPPORTED`.
- `vehicle_mission/v1`, as `FollowPath`. Uploading stores a route, and
  `set_current_waypoint` starts it, or resumes it, at that item, on an armed
  vessel with no failsafe in force only. It never starts by itself, arming
  included: started when it cannot take effect, it would set off later, on
  arming or when the failsafe clears, from wherever she was when it was
  started. Up to 15 waypoints, after at most one speed: the first leg
  starts where the vessel is. Any other step, hold time, radius or altitude is
  refused by name. A stored route survives a change of owner, not a restart,
  and uploading leaves a running one alone. `current_mission_item` is
  published while one runs.

  Rejected: starting on `set_mode("AUTO")`, as ArduPilot does, since Coxswain
  has no modes; and on upload, since an armed vessel would drive off.

`TurnRateSpeed` (D-039) loses its way in from the bus: Keelson's turn rate is
a way onto a heading, not an open-ended turn. Serving it needs guidance to
stop the turn at the heading, which is separate work.

**Order of work**, each a PR into `keelson-control`: protos, RPC keys, errors
and attachment (`zenoh-ext`, for the attachment's wire format); emergency
stop; orders and streams in the core; ownership, with the old protocol
removed; missions.

## D-042: The model carries the maneuvering terms that balance the Munk moment

Status: accepted. Prompted by the heading weave (diary 2026-12-12). Amends
D-020's model, not its rule: one model, two consumers.

`Fossen3DofParams` has a diagonal M and a diagonal linear D, so the only
sway-yaw coupling the model knows is the added-mass Coriolis term, the Munk
moment -(m_v - m_u) u v. It is real, but on a real hull it is partly balanced
by lift on the hull and its appendages, and the model has nothing to balance
it with. The example hull is therefore unstable on a straight course above
0.93 m/s, an artefact of what is missing, not a property of any hull.

How MSS (Fossen's toolbox, `cybergalactic/MSS`) treats it:

- Linear maneuvering models (`clarke83.m`, `Lcontainer.m`): sway and yaw are
  one coupled block, M nu_dot + N(U) nu = tau, with total derivatives Y_v,
  Y_r, N_v, N_r that include the linearized Coriolis terms and scale with U,
  and a non-diagonal M (Y_rdot, N_vdot, m x_g).
- Nonlinear model-test ships (`mariner.m`): Abkowitz polynomials, with
  rest and speed-proportional terms side by side (Y_v v and Y_vu v u).
- Vectorial models (`otter.m`, `osv.m`): C(nu) from the full M, damping from
  panel-code data plus cross-flow drag. The Otter drops the sway-yaw
  added-mass Coriolis terms "to avoid retaining unbalanced Munk-moment
  contributions without the complementary terms", which is this problem.

**Proposal.** Keep the vectorial form, and add what balances the Munk
moment:

- **M** gains the sway-yaw off-diagonals, m x_g - Y_rdot and m x_g - N_vdot,
  and the body origin stays midship with x_g allowed off it. M is inverted
  once in `new`.
- **C(nu)** comes from the full momenta p = M nu, as MSS's `m2c` does for
  3-DOF, on the symmetrized M. It stays skew-symmetric, so workless.
- **D(u) = D_0 + max(u, 0) D_1** (astern settled below). D_0 is today's diagonal, the damping at rest that
  station keeping and drift run on. D_1 is a speed-proportional sway-yaw
  block (Y_uv, Y_ur, N_uv, N_ur), the hull's lift. Since C already carries the
  Munk moment, D_1 is the total derivatives less their Coriolis part, so
  nothing is counted twice.
- **Parameters**: `Fossen3DofParams` gains `x_g_m`, `y_rdot`, `n_vdot`,
  `y_uv`, `y_ur`, `n_uv`, `n_ur`. All default to zero, which is today's model
  exactly. Same model name, schema version bump.
- **Consumers** (D-020): the model's `nu_dot` and its Jacobian, which the
  estimator and simulator call unchanged. Guidance derives its heading
  damping from the linearized sway-yaw block at the current surge speed:
  the yaw damping that settled sway adds or removes, the Schur complement of
  the 2x2 block. That replaces the Munk-only u^2 schedule found for the weave,
  and is zero or negative for a hull that is stable on its own. Closed form,
  no allocation.

Rejected: the lumped linear form, N(U) = U N'. It has no damping at rest and
is linearized about straight-ahead motion, which station keeping and drift
are not. Also rejected: constant Y_r and N_v added to D (this entry's first
draft), right at one speed only.

**Where the numbers come from.** Parameters stay identification output
(manifest schema). Clarke et al. (1983) gives every new coefficient from main
dimensions, but small craft are outside its data: for two plausible 210 kg
hulls (L 3.0 to 3.5 m, B/T 8 to 11 against about 2 to 4 for the ships it was
fitted to), Y_rdot changes sign between them and the straight-line stability
index is near zero for both, one stable and one not. It can seed numbers; it
cannot settle whether a small hull is stable. The conversion from Clarke's
total derivatives to D_1 is a tool, and lives with the analysis notebooks,
outside this repo.

Settled on acceptance:

- **Astern**: the lift block is on ahead only, D(u) = D_0 + max(u, 0) D_1.
  Astern speeds are low and the coefficients for them rarely known.
- **The example vessel**: an invented hull, L 3.0 m, B 1.2 m, T 0.15 m, yaw
  radius of gyration L/4. Sway-yaw added mass and D_1 from Clarke less the
  added-mass Coriolis part. D_0 from cross-flow drag on the hull's side, Cd 1,
  linearized at 0.2 m/s sway and 0.1 rad/s yaw: the damping at rest is small,
  and nothing measures it. Surge and mass are unchanged. The hull is stable on
  a straight course to about 2 m/s and not from 2.5 m/s; that is what the
  numbers say, and guidance copes with it, as it would on a real hull.
- **Passivity** holds for D_0 alone; the model's test says so. A
  non-symmetric D_1 feeding energy in is how a hull loses its straight-line
  stability.

Amended after review:

- **The sway-yaw added mass is symmetric**: the model couples by
  m x_g - (Y_rdot + N_vdot) / 2. An ideal fluid makes Y_rdot and N_vdot
  equal; Clarke's regression does not, and its difference is scatter. With
  M non-symmetric, C and D_0 did not keep the energy from rising (by 9 %
  on the example with little damping), so passivity was a margin, not a
  property. The example's stability crossing is unchanged.
- **Valid parameters are the model's to say.** `Fossen3Dof::new` also
  rejects damping that does not damp (D_0's diagonal not negative, Y_uv
  positive, anything not finite), and the manifest compiler asks it, so
  guidance never derives gains from parameters the estimator would refuse.
- **The heading loop is stable but slower than designed.** Guidance's
  design takes sway as following instantly for the inertia and as settled
  for the damping; on the example sway is about as fast as the loop. The
  linear loop decays at 0.12 to 0.23 /s ahead against the 0.5 designed,
  0.06 at 1 m/s astern, and on a hull without these terms 0.02 at 5 m/s.
  A guidance test pins those floors. Tuning on the whole sway-yaw block
  waits for identification.

## Open questions (not yet decided)

- Whether any order given while disarmed should take effect on arming. A
  heading, speed or target set disarmed sets her off when she is armed; a
  route may not be started disarmed (D-041). One rule for all orders, either
  way, would replace the exception.
- Fusion priority list vs explicit per-sensor noise parameters in the manifest
  (deferred to the estimator per D-022)
- Dual-antenna GNSS heading (sensor pairing concept in the schema)
- Closing the speed loop on SOG rather than surge over ground, for reasons
  beyond telemetry (D-036): whether it serves path and transit speed tracking
  better, how it behaves near zero speed and in station keeping, where SOG's
  direction is ill-defined, and what it does to the Fossen feedforward, which
  is a surge term.

## D-043: The conn node's zenoh is zenoh-nostd, not zenoh-pico

Status: accepted. Trialled on the bench (diary 2026-12-19). Amends the Phase 8
task, which named zenoh-pico.

The H7 conn node reaches the vessel's zenoh network (the Keelson adapter
subset, later logging) through **zenoh-nostd**, the zenoh project's own
pure-Rust client: no_std, no heap, async on Embassy. Not zenoh-pico (C).

Why: one language and one toolchain for the firmware (D-006), no C build step
or FFI layer on the conn node, and memory safety on the code that parses
network input. On the bench it worked first time over embassy-net and TCP,
publishing and subscribing in both directions, straight to a host peer and
through zenohd 1.10.1 (`tests/h753_zenoh.rs`), for 168 KB of flash and 14 KB of
static RAM.

The cost is maturity. zenoh-nostd dates from 2025-09, has one release (0.2.0),
calls itself early development, and is not on crates.io. So:

- **Pinned to a reviewed git rev** (crates/coxswain-conn-h753/Cargo.toml).
  Moving the pin is a deliberate change with the bench test rerun.
- **Our own platform layer** (src/lib.rs `uplink`, TCP only), not its
  embassy crate, which pins an older embassy-net.
- **Known upstream defects, worked around**: its "defmt" feature does not
  build at the pinned rev (off), and embassy-time 0.5.2 breaks inference
  inside it (held below 0.5.2). Both are to be reported upstream.
- **Gaps that do not block today**: no Interest protocol (plain pub/sub
  through a router works without it), no serial link, one link per session
  with no scouting. The last means a router sits between the conn node and
  the vessel's other zenoh users: peers do not forward for one another.

Fallback: zenoh-pico stays the alternative if zenoh-nostd stalls or a gap
blocks the Keelson subset. The application sees only the session API in
`uplink`, so a switch is confined there.

## D-044: The conn node's wall clock: GNSS over NTP over uptime, at the edge

Status: accepted (2026-12-19). Applies to the H7 binding; the core and the
hosted profile are unchanged.

Keelson envelopes carry a wall-clock `enclosed_at`. The core never reads a
wall clock (it runs on injected monotonic time), and on the hosted profile
the OS clock stamps telemetry at the adapter, with chrony or gpsd keeping it
right. The H7 has no OS to do that, so the conn node keeps its own wall
clock, in the binding, read only where telemetry is stamped.

- **One offset, best source wins.** Wall time is monotonic time plus one
  offset, set by the best source heard: GNSS over NTP over none. A fresh
  offset is replaced only by a source at least as good; once stale (15
  minutes without a sync), any synced source may replace it.
- **Holdover, never fallback.** A stale offset is kept. The crystal drifts
  seconds a day; dropping back to unsynced time would jump decades.
- **Before the first sync: uptime from the epoch.** `enclosed_at` is the
  time since boot counted from 1970-01-01, which no reader takes for a real
  date.
- **Said in telemetry.** The node's `entity_health` carries a `conn_node`
  source whose `clock` subject names the source (`gnss`, `ntp`,
  `unsynced`, with ` holdover` when stale); unsynced is degraded.
- **Not configurable in order.** The priority is better over worse. What is
  configurable is whether there is an NTP server and where: manifest data,
  next to the router endpoint (not yet).

Sources so far: SNTP, from the manifest's `[conn_node.network] ntp`
(D-045), and GNSS: the UTC of each RMC the GNSS-over-0183 driver accepts
(its talker and sentence filter, status valid, a trusted mode, as for
SOG/COG), stamped on receipt like any measurement. Without PPS that is
late by the receiver's output latency and the transport's, tens to a few
hundred milliseconds; that is the GNSS source's accuracy until PPS comes.
A receiver's date before 2026 is refused, as what a GPS week-rollover bug
gives. The two-digit year pivots at 80 (1980-2079). The first GNSS sync,
and the one after NTP or holdover, is logged with its step; later ones
are not (amended 2026-12-21, tests/h753_gnss_time.rs).

The same change puts Keelson on the conn node (coxswain-keelson-wire): the
hosted vessel's `entity_health`, `conn_state` and `manifest`, byte for byte
as coxswain-keelson encodes them (tests/parity.rs), without a heap or a
protobuf runtime. **Known gap:** no liveliness tokens (Keelson 0.6 §5.1,
§5.2), since zenoh-nostd cannot declare them yet. Subscribers by key get
everything; discovery by liveliness does not see the node.

## D-045: Network settings: the node's in `[conn_node.network]`, the adapter's in `[keelson]`

Status: accepted (2026-12-19). Manifest schema 12 -> 13.

The H7 conn node has no OS to configure its network, so the manifest does.
Two kinds of setting were in play, and they go to two places:

- **`[conn_node.network]`: the board's own IP stack.** `address` (IPv4 and
  prefix), `gateway`, and `ntp` (the SNTP server for the wall clock,
  D-044). They exist without Keelson. Literal addresses only: the node has
  no resolver. Refused on `board = "hosted"`, where the OS owns all of it.
- **`[keelson]`: the Keelson adapter, for every profile.** `base_path`,
  moved here from `[manifest] keelson_base_path` (D-038), and `connect`,
  the zenoh router. Hosted uses `connect` unless `--connect` overrides it,
  so existing deployments keep their flag. A conn node with
  `[conn_node.network]` dials it, so there the compiler requires it, as
  `tcp/<a.b.c.d>:<port>`.
- **Checked as a whole.** The gateway must be on the subnet; the router and
  the NTP server on it, or reachable through a gateway. A typo is a compile
  error, not a board that boots and is never heard from.
- **Factory network.** A board whose manifest has no `[conn_node.network]`,
  or that has no manifest at all, is at 10.10.20.2/24 and dials
  tcp/10.10.20.1:7447, the bench's addresses. An uncommissioned or safe-mode
  board stays findable, as equipment with a factory default IP is.

Rejected: one `[conn_node.network]` holding the router too. The router is
the Keelson adapter's, which hosted has as well; putting it under the conn
node would have made a second, H7-only place for adapter settings.

## D-046: The vessel's log goes on Keelson `log_message`, curated, at a manifest level

Status: accepted (2026-12-20). Manifest schema 13 -> 14.

A deployed conn node has no probe attached, so RTT says nothing to anyone,
and hosted's stderr is only as far away as the machine it runs on. The
operator needs the vessel's own account of itself where the rest of its
telemetry is:

- **Keelson's `log_message`, as `foxglove.Log`.** Keelson registers the
  subject; Foxglove and any Keelson consumer read it with no extra
  tooling. Under the `coxswain` source, from the board and hosted alike,
  `name` telling which (`coxswain-conn-h753`, `coxswain-hosted`), `file`
  and `line` where it was logged.
- **Curated text, not the debug stream.** Lines written for the operator:
  boot (reset cause, manifest, mode), network, uplink up and down, clock
  sync and NTP trouble, conn changes, and the errors that were stderr
  lines on hosted. defmt's stream stays on the probe: it decodes only
  with the exact firmware image, which no consumer has.
- **Queued, never waiting.** A line is formatted and queued where it
  happens, the control loop included, and sent when the uplink can, stamped
  with when it was logged; the envelope says when it was sent. The queue
  (32 lines on the board, 256 on hosted) keeps the newest, counts what it
  dropped, and says so first. A line leaves only once its put succeeded,
  so one logged during an outage the queue can hold arrives after it. The
  board without a manifest has no identity to publish under and queues
  nothing.
- **A level in the manifest.** `[keelson] log_level` (debug, info, warning,
  error; info by default) is the least severe line put on the bus. The
  local log, RTT or stderr, keeps every line regardless. It is a Keelson
  setting because it only governs what Keelson carries.

- **Last words.** A panic or a hard fault on the conn node writes what it
  was (the panic's location and message, or the fault's pc and lr), with
  its uptime and the wall time if synced, to a checksummed record in RAM
  that cortex-m-rt leaves uninitialized. The crash then spins until the
  watchdog resets the board, which boots safe, as before. That boot takes
  the record and logs it as a fatal line, so it is said once and goes out
  when the uplink comes up. The record does not survive a power cycle.

## D-047: Hardware in the loop: the bench host plays the boat through the node's own interfaces

Status: accepted (2026-12-20).

The conn node needs sensors before it does anything but fail safe, and the
bench has none. Rather than a test-only input path, the host simulates the
boat (coxswain-sim, in real time) and talks to the board over interfaces a
vessel could use, so the firmware runs the code it would run at sea:

- **Sensors in: NMEA 0183 over UDP**, the `nmea0183_udp` bus kind, on the
  board's Ethernet. The host sends what the simulated GNSS and heading
  sensors measure, as GGA and HDT, from its bench address, which the
  manifest pins (D-014). The board runs the GNSS-over-0183 driver hosted
  runs, configured from the manifest by the same code (coxswain-drivers'
  `manifest` feature).
- **Outputs back: the actuator serial protocol over the ST-LINK's virtual
  COM port** (USART3, port `usart3` in the NUCLEO profile; the bench has
  no USB-UART adapter). The board's `actuator_uart` bus writes a `$CXOUT`
  line a tick; the host turns each channel back into thrust or rudder
  angle, drives the simulated hull with them, and answers with `$CXPWR`
  power reports, as the actuator MCU would. The board runs the core hosted
  runs (coxswain-core: estimator, guidance, supervisor, allocation), and
  the channel table comes from the manifest by the same code
  (`serial_channels`). The loop is closed in wiring only until the board
  takes arm and setpoint requests: disarmed, it only ever commands zero.
- **Judged against thresholds, not bit for bit.** The board and the
  simulated boat run on separate clocks; tests check outcomes (the fused
  state within a bound of the truth, a failsafe that clears). Lockstep,
  byte-identical comparison stays the xprofile check's job.

Rejected: feeding measurements over Keelson or the debug probe. Either
would test a path no vessel uses, and leave the real driver untested on
the target.


## D-048: Commands on the conn node: streams only, until zenoh-nostd has liveliness

Status: accepted (2026-12-20).

The conn node serves Keelson's command interfaces (D-041) so a station
can take the conn, arm and steer it, as on hosted. Two things zenoh-nostd
lacks shaped how:

- **Who is calling.** Its queries do not expose the attachment that names
  the caller, though its wire layer decodes it. A local patch of the
  pinned rev exposes it, and makes subscriber undeclare work (it ended in
  a `todo!`). Only the `zenoh-nostd` crate is vendored, in
  `crates/coxswain-conn-h753/vendor/zenoh-nostd`, with `PATCHES.md`
  saying what changed; nothing is filed upstream for now.
- **Whether the station is still there.** It cannot watch liveliness
  tokens. D-041 keeps an orders-only owner by its token, and a streaming
  owner by its streams. The conn node applies only the stream rule: an
  owner must connect streams, whose silence for `claimant_heartbeat`
  loses it, and an owner with none is refused ("nothing would show it
  lost"), which is hosted's own answer to a station without a token.

The rules are shared, not copied: `coxswain-core`'s `command` module holds
what a call is refused with and why, which streams a mapping may name,
what a sample demands, and what arming answers. Hosted's adapter decides
with it too, and its tests are unchanged. The protocol around the rules is
each profile's own: the conn node decodes and encodes in
coxswain-keelson-wire (parity with prost both ways, tests/command_parity.rs),
and keeps its bookkeeping in `helm.rs`.

What the conn node does not serve yet, and refuses as unsupported rather
than ignoring: consent (a `request` while another station holds the conn;
the conn moves by `take` on rank, or by `release`), orders and missions
(`vehicle_navigation`, `vehicle_mission`), `set_mode`, and the emergency
stop interface. It does not keep the attachment's `operator`.

Serving queries needs a `'static` session, which zenoh-nostd's static
builder gives only once; the uplink reconnects. The conn node keeps the
session in static storage of its own, dropped and reused on each
reconnect, with every borrower confined to the uplink task (`SessionSlot`).

Rejected for now: implementing liveliness in zenoh-nostd first, the most
faithful option, but a large change in someone else's code before the
board could be commanded at all.
