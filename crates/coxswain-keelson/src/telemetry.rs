//! Telemetry: everything Coxswain publishes for receivers (D-035). State,
//! raw streams, health, conn state, manifest info, and guidance references.
//! No identity, no registration, no authority; losing a receiver changes
//! nothing.

use std::time::SystemTime;

use coxswain_contract::{
    ArmingState, ClaimantId, ConnState, EstimatorHealth, GuidanceReference, HealthLevel,
    Measurement, MeasurementKind, VesselState,
};
use zenoh::Wait;
use zenoh::liveliness::LivelinessToken;

use crate::bus::StdSource;
use crate::convert::{heading_deg, ned_cov_to_enu, seal, wall_to_proto};
use crate::error::Error;
use crate::keys::{self, COXSWAIN, subject};
use crate::proto::{coxswain as pb, foxglove, keelson};

/// The I/O side of the health telemetry, bundled for the same reason as
/// [`SupervisorHealth`]. `actuation` is one `(effector name, diverged)` pair per
/// Cyphal effector (D-029); `std_sources` is one `(<sensor>/<quantity>,
/// source)` pair per keelson bus quantity (D-034). Either may be empty.
#[derive(Copy, Clone, Debug, Default)]
pub struct IoHealth<'a> {
    pub actuation: &'a [(&'a str, bool)],
    pub std_sources: &'a [(String, StdSource)],
}

/// Where measurements come from, published with the manifest identity so a
/// consumer can tell a simulated vessel from a real one (D-034).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum IoSource {
    /// The manifest's buses, real or keelson.
    Buses,
    /// The in-process plant (`--sim`).
    Sim,
}

impl IoSource {
    fn as_str(self) -> &'static str {
        match self {
            Self::Buses => "buses",
            Self::Sim => "sim",
        }
    }
}

/// The supervisor's flags for the health telemetry: bus voltage below the
/// low-voltage bound and the power report gone stale (D-024), the failsafe
/// cause in force (D-038), and a stop source gone silent (D-037). Bundled so
/// `publish_health` stays within a sane argument count.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SupervisorHealth {
    pub low_voltage: bool,
    pub power_stale: bool,
    pub failsafe: pb::Failsafe,
    pub stop_silent: bool,
}

fn failsafe_detail(f: pb::Failsafe) -> &'static str {
    match f {
        pb::Failsafe::None => "none",
        pb::Failsafe::Stop => "stop",
        pb::Failsafe::CriticalVoltage => "critical_voltage",
        pb::Failsafe::PositionDegraded => "position_degraded",
        pb::Failsafe::GeofenceBreach => "geofence_breach",
        pb::Failsafe::ClaimantLost => "claimant_lost",
    }
}

/// Every subject this publisher can publish under the `coxswain` producer.
/// Keelson 0.6 §5.2: a static-capability source declares a subject token for
/// each at session open, whether or not this vessel will ever produce it.
/// tests/conformance.rs checks it against what the `put` calls below reach.
const PUBLISHED_SUBJECTS: [&str; 23] = [
    subject::LOCATION_FIX,
    subject::HEADING_TRUE_NORTH_DEG,
    subject::YAW_RATE_DEGPS,
    subject::SPEED_OVER_GROUND_KNOTS,
    subject::COURSE_OVER_GROUND_DEG,
    subject::HEADING_MAGNETIC_DEG,
    subject::TRUE_WIND_SPEED_MPS,
    subject::TRUE_WIND_ANGLE_DEG,
    subject::APPARENT_WIND_SPEED_MPS,
    subject::APPARENT_WIND_ANGLE_DEG,
    subject::DEPTH_BELOW_TRANSDUCER_M,
    subject::EMERGENCY_STOP_STATE,
    subject::CONTROL_OWNERSHIP,
    subject::CURRENT_MISSION_ITEM,
    subject::CONTROL_OWNERSHIP_EVENT,
    subject::ENTITY_HEALTH,
    subject::CONN_STATE,
    subject::CONN_EVENT,
    subject::LOG_MESSAGE,
    subject::MANIFEST,
    subject::HEADING_TRUE_NORTH_DEG_SETPOINT,
    subject::SPEED_OVER_GROUND_KNOTS_SETPOINT,
    subject::YAW_RATE_DEGPS_SETPOINT,
];

pub struct TelemetryPublisher {
    session: zenoh::Session,
    base_path: String,
    entity_id: String,
    // Held so the tokens stay alive for the lifetime of the publisher.
    _liveliness: Vec<LivelinessToken>,
}

impl TelemetryPublisher {
    /// Declares the source-level token for the `coxswain` producer and one
    /// subject token per [`PUBLISHED_SUBJECTS`] (Keelson 0.6 §5.1, §5.2).
    pub fn new(session: &zenoh::Session, base_path: &str, entity_id: &str) -> Result<Self, Error> {
        let mut liveliness = Vec::with_capacity(1 + PUBLISHED_SUBJECTS.len());
        liveliness.push(
            session
                .liveliness()
                .declare_token(keys::source_token_key(base_path, entity_id, COXSWAIN))
                .wait()?,
        );
        for subj in PUBLISHED_SUBJECTS {
            liveliness.push(
                session
                    .liveliness()
                    .declare_token(keys::pubsub_key(base_path, entity_id, subj, COXSWAIN))
                    .wait()?,
            );
        }
        Ok(Self {
            session: session.clone(),
            base_path: base_path.to_string(),
            entity_id: entity_id.to_string(),
            _liveliness: liveliness,
        })
    }

    fn put(&self, subject: &str, source_id: &str, bytes: Vec<u8>) -> Result<(), Error> {
        let key = keys::pubsub_key(&self.base_path, &self.entity_id, subject, source_id);
        self.session.put(key, bytes).wait().map_err(Error::from)
    }

    /// Fused state: `location_fix` plus `heading_true_north_deg`. Fused and
    /// raw share subjects; source_id tells them apart.
    pub fn publish_state(
        &self,
        t_wall: SystemTime,
        s: &VesselState,
        source_id: &str,
    ) -> Result<(), Error> {
        let (fix, heading) = state_messages(t_wall, s);
        self.put(subject::LOCATION_FIX, source_id, seal(t_wall, &fix))?;
        self.put(
            subject::HEADING_TRUE_NORTH_DEG,
            source_id,
            seal(t_wall, &heading),
        )
    }

    /// Guidance references in force (D-036), under `coxswain/guidance`. Call
    /// every tick: a subject with no reference is skipped, so silence on it
    /// means none is in force (Keelson's `_setpoint` rule); the subject
    /// tokens stay up regardless.
    pub fn publish_reference(
        &self,
        t_wall: SystemTime,
        r: &GuidanceReference,
    ) -> Result<(), Error> {
        let source_id = keys::device_source_id("guidance");
        if let Some(psi) = r.heading_rad {
            let msg = timestamped_float(t_wall, heading_deg(psi));
            self.put(
                subject::HEADING_TRUE_NORTH_DEG_SETPOINT,
                &source_id,
                seal(t_wall, &msg),
            )?;
        }
        if let Some(u) = r.surge_mps {
            let msg = timestamped_float(t_wall, u * MPS_TO_KNOTS);
            self.put(
                subject::SPEED_OVER_GROUND_KNOTS_SETPOINT,
                &source_id,
                seal(t_wall, &msg),
            )?;
        }
        if let Some(rate) = r.yaw_rate_radps {
            let msg = timestamped_float(t_wall, rate.to_degrees());
            self.put(
                subject::YAW_RATE_DEGPS_SETPOINT,
                &source_id,
                seal(t_wall, &msg),
            )?;
        }
        Ok(())
    }

    /// Raw measurement pass-through. `t_wall` is the caller's wall-clock
    /// correlate of the measurement's monotonic timestamp; the core never
    /// reads the OS clock, so the mapping happens at this edge.
    pub fn publish_raw(
        &self,
        t_wall: SystemTime,
        m: &Measurement,
        source_id: &str,
    ) -> Result<(), Error> {
        match m.kind {
            MeasurementKind::GnssPosition { position, std_m } => {
                let var = std_m * std_m;
                // Same per-axis variance east and north, up unmodelled.
                let cov = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, 0.0];
                let fix = location_fix(
                    t_wall,
                    position.lat_rad,
                    position.lon_rad,
                    0.0,
                    cov,
                    foxglove::location_fix::PositionCovarianceType::Approximated,
                );
                self.put(subject::LOCATION_FIX, source_id, seal(t_wall, &fix))
            }
            MeasurementKind::Heading { heading_rad, .. } => {
                let msg = timestamped_float(t_wall, heading_deg(heading_rad));
                self.put(
                    subject::HEADING_TRUE_NORTH_DEG,
                    source_id,
                    seal(t_wall, &msg),
                )
            }
            MeasurementKind::YawRate { yaw_rate_radps, .. } => {
                let msg = timestamped_float(t_wall, yaw_rate_radps.to_degrees());
                self.put(subject::YAW_RATE_DEGPS, source_id, seal(t_wall, &msg))
            }
            MeasurementKind::SpeedOverGround { sog_mps, .. } => {
                let msg = timestamped_float(t_wall, sog_mps * MPS_TO_KNOTS);
                self.put(
                    subject::SPEED_OVER_GROUND_KNOTS,
                    source_id,
                    seal(t_wall, &msg),
                )
            }
            MeasurementKind::CourseOverGround { cog_rad, .. } => {
                let msg = timestamped_float(t_wall, heading_deg(cog_rad));
                self.put(
                    subject::COURSE_OVER_GROUND_DEG,
                    source_id,
                    seal(t_wall, &msg),
                )
            }
            MeasurementKind::GnssPositionCov {
                position,
                cov_ne_m2,
                ..
            } => {
                // Fix mode has no home in foxglove.LocationFix; it rides in
                // EstimatorHealth instead (coxswain-estimator's own doc
                // comment on that field). The covariance here is the
                // receiver's real reported figure, not one derived from a
                // scalar std, hence Known rather than Approximated.
                let fix = location_fix(
                    t_wall,
                    position.lat_rad,
                    position.lon_rad,
                    0.0,
                    cov_ne_to_enu(cov_ne_m2),
                    foxglove::location_fix::PositionCovarianceType::Known,
                );
                self.put(subject::LOCATION_FIX, source_id, seal(t_wall, &fix))
            }
        }
    }

    /// NMEA 2000 enrichment pass-through (D-011): a decoded message rides up
    /// under the declaring sensor's source_id, never through
    /// `Measurement`/`publish_raw`, since N2K enrichment never fuses
    /// (coxswain-n2k's own module doc: deliberately no `MeasurementKind`
    /// mapping). Reuses `location_fix`/`heading_true_north_deg`/
    /// `yaw_rate_degps` where a decoded PGN matches their meaning exactly;
    /// everything else rides a minimal `keelson.TimestampedFloat` subject
    /// (`keys::subject`). A reference this driver has no matching subject
    /// for (e.g. wind referenced to magnetic north, no exact match in
    /// keelson 0.5.4's registry) is dropped rather than guessed at: nothing
    /// to publish is not an error.
    pub fn publish_n2k(
        &self,
        t_wall: SystemTime,
        message: &coxswain_n2k::Message,
        source_id: &str,
    ) -> Result<(), Error> {
        use coxswain_n2k::{DirectionReference, Message, WindReference};
        match *message {
            Message::VesselHeading(h) => {
                let Some(heading_rad) = h.heading_rad else {
                    return Ok(());
                };
                let subj = match h.reference {
                    DirectionReference::True => subject::HEADING_TRUE_NORTH_DEG,
                    DirectionReference::Magnetic => subject::HEADING_MAGNETIC_DEG,
                    // The sensor reported an error condition or an
                    // undefined reference codepoint: no reference frame to
                    // honestly label this value with.
                    DirectionReference::Error | DirectionReference::Reserved => return Ok(()),
                };
                let msg = timestamped_float(t_wall, heading_deg(heading_rad));
                self.put(subj, source_id, seal(t_wall, &msg))
            }
            Message::RateOfTurn(r) => {
                let Some(rate) = r.rate_rad_per_s else {
                    return Ok(());
                };
                let msg = timestamped_float(t_wall, rate.to_degrees());
                self.put(subject::YAW_RATE_DEGPS, source_id, seal(t_wall, &msg))
            }
            Message::WaterDepth(d) => {
                let Some(depth_m) = d.depth_m else {
                    return Ok(());
                };
                let msg = timestamped_float(t_wall, depth_m);
                self.put(
                    subject::DEPTH_BELOW_TRANSDUCER_M,
                    source_id,
                    seal(t_wall, &msg),
                )
            }
            Message::PositionRapidUpdate(p) => {
                let (Some(lat_rad), Some(lon_rad)) = (p.lat_rad, p.lon_rad) else {
                    return Ok(());
                };
                let fix = location_fix(
                    t_wall,
                    lat_rad,
                    lon_rad,
                    0.0,
                    N2K_UNKNOWN_COV,
                    foxglove::location_fix::PositionCovarianceType::Unknown,
                );
                self.put(subject::LOCATION_FIX, source_id, seal(t_wall, &fix))
            }
            Message::CogSogRapidUpdate(c) => {
                // COG has no registered magnetic-reference subject in
                // keelson 0.5.4 (only course_over_ground_deg, no implied
                // reference); publishing a magnetic reading under it would
                // misdescribe the value, so only True is honored. SOG has
                // no reference concept at all and always publishes when
                // present.
                if c.cog_reference == DirectionReference::True
                    && let Some(cog_rad) = c.cog_rad
                {
                    let msg = timestamped_float(t_wall, heading_deg(cog_rad));
                    self.put(
                        subject::COURSE_OVER_GROUND_DEG,
                        source_id,
                        seal(t_wall, &msg),
                    )?;
                }
                if let Some(sog) = c.sog_m_per_s {
                    let msg = timestamped_float(t_wall, sog * MPS_TO_KNOTS);
                    self.put(
                        subject::SPEED_OVER_GROUND_KNOTS,
                        source_id,
                        seal(t_wall, &msg),
                    )?;
                }
                Ok(())
            }
            Message::WindData(w) => {
                let (speed_subj, angle_subj) = match w.reference {
                    WindReference::True => {
                        (subject::TRUE_WIND_SPEED_MPS, subject::TRUE_WIND_ANGLE_DEG)
                    }
                    WindReference::Apparent => (
                        subject::APPARENT_WIND_SPEED_MPS,
                        subject::APPARENT_WIND_ANGLE_DEG,
                    ),
                    // Magnetic ground reference and boat/water-referenced
                    // true wind have no exact match in keelson 0.5.4's
                    // registry (only "true" and "apparent" are defined);
                    // dropped rather than guessed, same reasoning as
                    // VesselHeading's Error/Reserved arm above.
                    WindReference::Magnetic
                    | WindReference::TrueBoatReferenced
                    | WindReference::TrueWaterReferenced
                    | WindReference::Reserved(_) => return Ok(()),
                };
                if let Some(speed) = w.speed_m_per_s {
                    self.put(
                        speed_subj,
                        source_id,
                        seal(t_wall, &timestamped_float(t_wall, speed)),
                    )?;
                }
                if let Some(angle) = w.angle_rad {
                    self.put(
                        angle_subj,
                        source_id,
                        seal(t_wall, &timestamped_float(t_wall, heading_deg(angle))),
                    )?;
                }
                Ok(())
            }
            Message::GnssPositionData(g) => {
                let (Some(lat_rad), Some(lon_rad)) = (g.lat_rad, g.lon_rad) else {
                    return Ok(());
                };
                let fix = location_fix(
                    t_wall,
                    lat_rad,
                    lon_rad,
                    g.altitude_m.unwrap_or(0.0),
                    N2K_UNKNOWN_COV,
                    foxglove::location_fix::PositionCovarianceType::Unknown,
                );
                self.put(subject::LOCATION_FIX, source_id, seal(t_wall, &fix))
            }
        }
    }

    /// `entity_health`: estimator level and staleness, plus conn and arming
    /// as supervisor checks.
    /// `io.actuation` is one `(effector name, diverged)` pair per Cyphal
    /// effector (D-029/D-010): a non-empty slice adds an `actuation` source to the
    /// published health, degraded when any effector's last command-then-report
    /// comparison diverged. Empty for a vessel with no Cyphal actuation.
    /// `power` carries the supervisor's report-only power flags (D-024): they
    /// surface as a `power` subject under the supervisor source so a claimant
    /// can observe bus voltage health without arming.
    /// `io.std_sources` is one `(<sensor>/<quantity>, source)` pair per keelson
    /// bus quantity (D-034): a non-empty slice adds a `keelson_bus` source
    /// with a `std` check saying whether the last std was measured or a driver
    /// default. Both are nominal; the check is information, not a fault.
    pub fn publish_health(
        &self,
        t_wall: SystemTime,
        h: &EstimatorHealth,
        conn: &ConnState,
        arming: ArmingState,
        flags: SupervisorHealth,
        io: IoHealth<'_>,
    ) -> Result<(), Error> {
        let msg = health_message(t_wall, h, conn, arming, flags, io);
        self.put(subject::ENTITY_HEALTH, COXSWAIN, seal(t_wall, &msg))
    }

    /// Coxswain-specific `conn_event` subject (D-038): one per change of
    /// holder, arming or failsafe cause.
    pub fn publish_conn_event(
        &self,
        t_wall: SystemTime,
        conn: &ConnState,
        arming: ArmingState,
        previous_holder: Option<ClaimantId>,
        cause: pb::conn_event_msg::Cause,
        failsafe: pb::Failsafe,
    ) -> Result<(), Error> {
        let (held, holder) = match *conn {
            ConnState::Unheld => (false, 0),
            ConnState::Held(id) => (true, u32::from(id.0)),
        };
        let msg = pb::ConnEventMsg {
            held,
            holder,
            armed: arming == ArmingState::Armed,
            had_holder: previous_holder.is_some(),
            previous_holder: previous_holder.map_or(0, |id| u32::from(id.0)),
            cause: cause as i32,
            failsafe: failsafe as i32,
        };
        self.put(subject::CONN_EVENT, COXSWAIN, seal(t_wall, &msg))
    }

    /// One line of the vessel's log (D-046), as `foxglove.Log`: `logged_at`
    /// is when it was logged, the envelope when it is sent.
    #[allow(clippy::too_many_arguments)]
    pub fn publish_log(
        &self,
        t_wall: SystemTime,
        logged_at: SystemTime,
        level: foxglove::log::Level,
        message: &str,
        name: &str,
        file: &str,
        line: u32,
    ) -> Result<(), Error> {
        let msg = log_message(logged_at, level, message, name, file, line);
        self.put(subject::LOG_MESSAGE, COXSWAIN, seal(t_wall, &msg))
    }

    /// The emergency stop latch, on every change and with the 1 Hz status.
    pub fn publish_emergency_stop(
        &self,
        t_wall: SystemTime,
        state: &keelson::EmergencyStopState,
    ) -> Result<(), Error> {
        self.put(subject::EMERGENCY_STOP_STATE, COXSWAIN, seal(t_wall, state))
    }

    /// Coxswain-specific `conn_state` subject.
    /// The step of the route being followed (D-041). On change and at 1 Hz;
    /// silent when none is.
    pub fn publish_current_mission_item(
        &self,
        t_wall: SystemTime,
        item: &keelson::CurrentMissionItem,
    ) -> Result<(), Error> {
        let msg = keelson::CurrentMissionItem {
            timestamp: Some(wall_to_proto(t_wall)),
            ..*item
        };
        self.put(subject::CURRENT_MISSION_ITEM, COXSWAIN, seal(t_wall, &msg))
    }

    /// Who controls `state.group` (D-041). On change and at 1 Hz.
    pub fn publish_control_ownership(
        &self,
        t_wall: SystemTime,
        state: &keelson::ControlOwnershipState,
    ) -> Result<(), Error> {
        self.put(
            subject::CONTROL_OWNERSHIP,
            &keys::device_source_id(&state.group),
            seal(t_wall, state),
        )
    }

    pub fn publish_control_ownership_event(
        &self,
        t_wall: SystemTime,
        event: &keelson::ControlOwnershipEvent,
    ) -> Result<(), Error> {
        self.put(
            subject::CONTROL_OWNERSHIP_EVENT,
            COXSWAIN,
            seal(t_wall, event),
        )
    }

    pub fn publish_conn_state(
        &self,
        t_wall: SystemTime,
        conn: &ConnState,
        arming: ArmingState,
    ) -> Result<(), Error> {
        let (held, holder) = match *conn {
            ConnState::Unheld => (false, 0),
            ConnState::Held(id) => (true, u32::from(id.0)),
        };
        let msg = pb::ConnStateMsg {
            held,
            holder,
            armed: arming == ArmingState::Armed,
        };
        self.put(subject::CONN_STATE, COXSWAIN, seal(t_wall, &msg))
    }

    /// Coxswain-specific `manifest` subject, published so the manifest
    /// identity is in telemetry from the first heartbeat. It carries the
    /// declared self-sufficiency promise and the measurement source next to
    /// the hash (D-034).
    pub fn publish_manifest_info(
        &self,
        t_wall: SystemTime,
        sha256: [u8; 32],
        revision: u32,
        self_sufficient: bool,
        io_source: IoSource,
    ) -> Result<(), Error> {
        let msg = pb::ManifestInfo {
            sha256: sha256.to_vec(),
            revision,
            self_sufficient,
            io_source: io_source.as_str().to_string(),
        };
        self.put(subject::MANIFEST, COXSWAIN, seal(t_wall, &msg))
    }
}

/// The `entity_health` message [`TelemetryPublisher::publish_health`]
/// publishes. Public so the conn node's no_std encoder
/// (coxswain-keelson-wire) can be checked byte for byte against it.
/// The fused state's `location_fix` and `heading_true_north_deg`, as
/// [`TelemetryPublisher::publish_state`] puts them.
pub fn state_messages(
    t_wall: SystemTime,
    s: &VesselState,
) -> (foxglove::LocationFix, keelson::TimestampedFloat) {
    let fix = location_fix(
        t_wall,
        s.pose.position.lat_rad,
        s.pose.position.lon_rad,
        0.0,
        ned_cov_to_enu(&s.covariance),
        foxglove::location_fix::PositionCovarianceType::Approximated,
    );
    let heading = timestamped_float(t_wall, heading_deg(s.pose.heading_rad));
    (fix, heading)
}

/// `foxglove.Log`, as [`TelemetryPublisher::publish_log`] puts it.
pub fn log_message(
    logged_at: SystemTime,
    level: foxglove::log::Level,
    message: &str,
    name: &str,
    file: &str,
    line: u32,
) -> foxglove::Log {
    foxglove::Log {
        timestamp: Some(wall_to_proto(logged_at)),
        level: level as i32,
        message: message.to_string(),
        name: name.to_string(),
        file: file.to_string(),
        line,
    }
}

pub fn health_message(
    t_wall: SystemTime,
    h: &EstimatorHealth,
    conn: &ConnState,
    arming: ArmingState,
    flags: SupervisorHealth,
    io: IoHealth<'_>,
) -> keelson::EntityHealth {
    let IoHealth {
        actuation,
        std_sources,
    } = io;
    let SupervisorHealth {
        low_voltage,
        power_stale,
        failsafe,
        stop_silent,
    } = flags;
    let stopped = failsafe == pb::Failsafe::Stop;
    let estimator = keelson::SourceHealth {
        name: "estimator".to_string(),
        level: health_level(h.level) as i32,
        subjects: vec![
            subject_health(
                "gnss",
                h.gnss_stale,
                Some(("position_std_m", h.position_std_m)),
            ),
            subject_health(
                "heading",
                h.heading_stale,
                Some(("heading_std_rad", h.heading_std_rad)),
            ),
            subject_health("yaw_rate", h.yaw_rate_stale, None),
        ],
    };
    let conn_detail = match *conn {
        ConnState::Unheld => "unheld".to_string(),
        ConnState::Held(id) => format!("held by claimant {}", id.0),
    };
    let arming_detail = match arming {
        ArmingState::Armed => "armed",
        ArmingState::Disarmed => "disarmed",
    };
    let nominal = keelson::HealthLevel::HealthNominal as i32;
    let degraded = keelson::HealthLevel::HealthDegraded as i32;
    let power_subject = keelson::SubjectHealth {
        name: "power".to_string(),
        level: if low_voltage { degraded } else { nominal },
        measured_publication_rate_hz: 0.0,
        checks: vec![
            keelson::CheckResult {
                name: "low_voltage".to_string(),
                level: if low_voltage { degraded } else { nominal },
                detail: if low_voltage { "low" } else { "nominal" }.to_string(),
            },
            keelson::CheckResult {
                name: "power_stale".to_string(),
                level: if power_stale { degraded } else { nominal },
                detail: if power_stale { "stale" } else { "fresh" }.to_string(),
            },
        ],
    };
    let stop_level = if stopped || stop_silent {
        degraded
    } else {
        nominal
    };
    let stop_subject = keelson::SubjectHealth {
        name: "stop".to_string(),
        level: stop_level,
        measured_publication_rate_hz: 0.0,
        checks: vec![
            keelson::CheckResult {
                name: "stop".to_string(),
                level: if stopped { degraded } else { nominal },
                detail: if stopped { "engaged" } else { "released" }.to_string(),
            },
            keelson::CheckResult {
                name: "stop_source".to_string(),
                level: if stop_silent { degraded } else { nominal },
                detail: if stop_silent { "silent" } else { "heard" }.to_string(),
            },
        ],
    };
    let supervisor = keelson::SourceHealth {
        name: "supervisor".to_string(),
        level: nominal,
        subjects: vec![
            keelson::SubjectHealth {
                name: "conn".to_string(),
                level: nominal,
                measured_publication_rate_hz: 0.0,
                checks: vec![
                    keelson::CheckResult {
                        name: "conn".to_string(),
                        level: nominal,
                        detail: conn_detail,
                    },
                    keelson::CheckResult {
                        name: "arming".to_string(),
                        level: nominal,
                        detail: arming_detail.to_string(),
                    },
                    keelson::CheckResult {
                        name: "failsafe".to_string(),
                        level: if failsafe == pb::Failsafe::None {
                            nominal
                        } else {
                            degraded
                        },
                        detail: failsafe_detail(failsafe).to_string(),
                    },
                ],
            },
            power_subject,
            stop_subject,
        ],
    };
    let mut sources = vec![estimator, supervisor];
    if !actuation.is_empty() {
        let level_of = |diverged: bool| {
            let level = if diverged {
                keelson::HealthLevel::HealthDegraded
            } else {
                keelson::HealthLevel::HealthNominal
            };
            level as i32
        };
        let subjects = actuation
            .iter()
            .map(|(name, diverged)| keelson::SubjectHealth {
                name: name.to_string(),
                level: level_of(*diverged),
                measured_publication_rate_hz: 0.0,
                checks: vec![keelson::CheckResult {
                    name: "command_then_report".to_string(),
                    level: level_of(*diverged),
                    detail: if *diverged { "diverged" } else { "nominal" }.to_string(),
                }],
            })
            .collect();
        sources.push(keelson::SourceHealth {
            name: "actuation".to_string(),
            level: level_of(actuation.iter().any(|(_, d)| *d)),
            subjects,
        });
    }
    if !std_sources.is_empty() {
        let nominal = keelson::HealthLevel::HealthNominal as i32;
        let subjects = std_sources
            .iter()
            .map(|(label, source)| keelson::SubjectHealth {
                name: label.clone(),
                level: nominal,
                measured_publication_rate_hz: 0.0,
                checks: vec![keelson::CheckResult {
                    name: "std".to_string(),
                    level: nominal,
                    detail: match source {
                        StdSource::Measured => "measured",
                        StdSource::Defaulted => "defaulted",
                    }
                    .to_string(),
                }],
            })
            .collect();
        sources.push(keelson::SourceHealth {
            name: "keelson_bus".to_string(),
            level: nominal,
            subjects,
        });
    }
    keelson::EntityHealth {
        timestamp: Some(wall_to_proto(t_wall)),
        level: health_level(h.level) as i32,
        rate_hz: 0.0,
        sources,
    }
}

fn location_fix(
    t_wall: SystemTime,
    lat_rad: f64,
    lon_rad: f64,
    altitude_m: f64,
    enu_cov: [f64; 9],
    cov_type: foxglove::location_fix::PositionCovarianceType,
) -> foxglove::LocationFix {
    foxglove::LocationFix {
        timestamp: Some(wall_to_proto(t_wall)),
        frame_id: String::new(),
        latitude: lat_rad.to_degrees(),
        longitude: lon_rad.to_degrees(),
        altitude: altitude_m,
        position_covariance: enu_cov.to_vec(),
        position_covariance_type: cov_type as i32,
    }
}

/// 2x2 NE covariance (m^2, row-major [n, e]) to the ENU 9-element row-major
/// position covariance of foxglove.LocationFix. Same axis swap as
/// `ned_cov_to_enu`, applied to the 2x2 `GnssPositionCov` carries instead of
/// picking the position block out of the full 6x6 state covariance.
fn cov_ne_to_enu(cov: [[f64; 2]; 2]) -> [f64; 9] {
    [
        cov[1][1], cov[1][0], 0.0, // E row: ee, en, eu
        cov[0][1], cov[0][0], 0.0, // N row: ne, nn, nu
        0.0, 0.0, 0.0, // U row
    ]
}

/// N2K enrichment carries no covariance figure this crate trusts (canboat's
/// HDOP-based estimate needs a receiver-specific UERE this crate does not
/// have, same reasoning coxswain-drivers::gnss0183 documents for its own
/// UERE constant); zero plus `Unknown` is honest about that absence, unlike
/// `Approximated`, which the fused/GNSS-driver paths use for a real, if
/// partial, covariance.
const N2K_UNKNOWN_COV: [f64; 9] = [0.0; 9];

/// 1 international knot = 1852 m / 3600 s (exact, by definition):
/// `speed_over_ground_knots` is keelson's registered unit; N2K's SOG field
/// is m/s on the wire.
const MPS_TO_KNOTS: f64 = 3600.0 / 1852.0;

fn timestamped_float(t_wall: SystemTime, value: f64) -> keelson::TimestampedFloat {
    keelson::TimestampedFloat {
        timestamp: Some(wall_to_proto(t_wall)),
        value: value as f32,
    }
}

fn health_level(level: HealthLevel) -> keelson::HealthLevel {
    match level {
        HealthLevel::Nominal => keelson::HealthLevel::HealthNominal,
        HealthLevel::Degraded => keelson::HealthLevel::HealthDegraded,
        HealthLevel::Fault => keelson::HealthLevel::HealthCritical,
    }
}

fn subject_health(name: &str, stale: bool, check: Option<(&str, f64)>) -> keelson::SubjectHealth {
    let level = if stale {
        keelson::HealthLevel::HealthDegraded
    } else {
        keelson::HealthLevel::HealthNominal
    } as i32;
    keelson::SubjectHealth {
        name: name.to_string(),
        level,
        measured_publication_rate_hz: 0.0,
        checks: check
            .map(|(check_name, value)| {
                vec![keelson::CheckResult {
                    name: check_name.to_string(),
                    level,
                    detail: format!("{value:.3}"),
                }]
            })
            .unwrap_or_default(),
    }
}
