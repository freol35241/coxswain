//! Keelson on the conn node: the few messages the H7 publishes, encoded
//! without a heap or a protobuf runtime, and the wall clock that stamps them
//! (D-044).
//!
//! The hosted adapter (coxswain-keelson, prost) is the reference: for the
//! same inputs this crate produces the same bytes (tests/parity.rs), so a
//! reader cannot tell which profile published. What it publishes, all under
//! the `coxswain` source like the hosted vessel:
//!
//! - `entity_health`: the hosted sources (estimator, supervisor) plus a
//!   `conn_node` source with the clock and the boot mode.
//! - `conn_state`: `coxswain.ConnStateMsg`.
//! - `manifest`: `coxswain.ManifestInfo`.
//! - `conn_event`: `coxswain.ConnEventMsg`, on each conn change.
//! - `location_fix` and `heading_true_north_deg`: the fused state, under
//!   `coxswain/estimator`.
//! - `log_message`: `foxglove.Log`, the node's log for the operator (D-046),
//!   queued in a [`LogQueue`] until the uplink can send it.
//!
//! Every message goes out sealed in a `core.Envelope` stamped by
//! [`WallClock`]. What a station sends the other way, its calls and stream
//! samples, [`command`] decodes, and encodes the replies.
#![no_std]

mod clock;
pub mod command;
mod conn_watch;
mod log;
mod pb;
pub mod sntp;

use core::fmt::Write as _;

use coxswain_contract::{ArmingState, ConnState, EstimatorHealth, HealthLevel, VesselState};
use coxswain_supervisor::{Directive, FailsafeCause};

pub use clock::{ClockSource, ClockStatus, WallClock, WallTime};
pub use conn_watch::{ConnCause, ConnChange, ConnWatch, Trigger};
pub use log::{LOG_TEXT_MAX, Level, LogEntry, LogQueue, log};
pub use pb::{Overflow, Writer};

/// Subjects, as coxswain-keelson's `keys::subject` names them.
pub mod subject {
    pub const ENTITY_HEALTH: &str = "entity_health";
    pub const CONN_STATE: &str = "conn_state";
    pub const CONN_EVENT: &str = "conn_event";
    pub const MANIFEST: &str = "manifest";
    pub const LOG_MESSAGE: &str = "log_message";
    pub const LOCATION_FIX: &str = "location_fix";
    pub const HEADING_TRUE_NORTH_DEG: &str = "heading_true_north_deg";
}

/// The fused state's source id, as hosted's `device_source_id("estimator")`.
pub const ESTIMATOR: &str = "coxswain/estimator";

/// The source id the vessel publishes its own telemetry under.
pub const COXSWAIN: &str = "coxswain";

/// A fixed-capacity string, for keys and check details.
pub struct Text<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> Text<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }

    pub fn as_str(&self) -> &str {
        // Only whole &strs, or their prefixes cut at a char boundary, are
        // ever copied in, so this is valid UTF-8.
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    /// `args`, or as much of it as fits ending in `...`: never fails, for
    /// text a reader only needs the start of.
    pub fn truncated(args: core::fmt::Arguments<'_>) -> Self {
        struct Cut<'a, const N: usize> {
            text: &'a mut Text<N>,
            cut: bool,
        }
        impl<const N: usize> core::fmt::Write for Cut<'_, N> {
            fn write_str(&mut self, s: &str) -> core::fmt::Result {
                if self.cut {
                    return Ok(());
                }
                let room = N - self.text.len;
                let take = if s.len() <= room {
                    s.len()
                } else {
                    self.cut = true;
                    floor_char_boundary(s, room)
                };
                self.text.buf[self.text.len..self.text.len + take]
                    .copy_from_slice(&s.as_bytes()[..take]);
                self.text.len += take;
                Ok(())
            }
        }
        let mut text = Self::new();
        let mut cut = Cut {
            text: &mut text,
            cut: false,
        };
        let _ = core::fmt::Write::write_fmt(&mut cut, args);
        if cut.cut && N >= 3 {
            let keep = floor_char_boundary(text.as_str(), N - 3);
            text.len = keep;
            text.buf[keep..keep + 3].copy_from_slice(b"...");
            text.len += 3;
        }
        text
    }
}

/// The largest index at most `at` that starts a char of `s`.
fn floor_char_boundary(s: &str, at: usize) -> usize {
    let mut i = at.min(s.len());
    while !s.is_char_boundary(i) {
        i -= 1;
    }
    i
}

impl<const N: usize> Default for Text<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> core::fmt::Write for Text<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        if self.len + s.len() > N {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..self.len + s.len()].copy_from_slice(s.as_bytes());
        self.len += s.len();
        Ok(())
    }
}

/// Keelson 0.6's pub/sub key, as coxswain-keelson's `keys::pubsub_key`:
/// `{base_path}/@v0/{entity_id}/pubsub/{subject}/{source_id}`. Err if it
/// does not fit in `N`.
pub fn pubsub_key<const N: usize>(
    base_path: &str,
    entity_id: &str,
    subject: &str,
    source_id: &str,
) -> Result<Text<N>, Overflow> {
    let mut key = Text::new();
    write!(
        key,
        "{base_path}/@v0/{entity_id}/pubsub/{subject}/{source_id}"
    )
    .map_err(|_| Overflow)?;
    Ok(key)
}

/// `core.Envelope { enclosed_at, payload }` around whatever `payload`
/// writes. Returns the encoded length.
pub fn seal(
    out: &mut [u8],
    enclosed_at: WallTime,
    payload: impl FnOnce(&mut Writer<'_>) -> Result<(), Overflow>,
) -> Result<usize, Overflow> {
    let mut w = Writer::new(out);
    w.message(1, |w| timestamp(w, enclosed_at))?;
    w.bytes_with(2, payload)?;
    Ok(w.len())
}

fn timestamp(w: &mut Writer<'_>, t: WallTime) -> Result<(), Overflow> {
    w.int64(1, t.seconds)?;
    w.int32(2, t.nanos)
}

// keelson.HealthLevel
const HEALTH_CRITICAL: i32 = 2;
const HEALTH_DEGRADED: i32 = 3;
const HEALTH_NOMINAL: i32 = 4;

fn health_level(level: HealthLevel) -> i32 {
    match level {
        HealthLevel::Nominal => HEALTH_NOMINAL,
        HealthLevel::Degraded => HEALTH_DEGRADED,
        HealthLevel::Fault => HEALTH_CRITICAL,
    }
}

fn nominal_unless(degraded: bool) -> i32 {
    if degraded {
        HEALTH_DEGRADED
    } else {
        HEALTH_NOMINAL
    }
}

fn failsafe_detail(f: Option<FailsafeCause>) -> &'static str {
    match f {
        None => "none",
        Some(FailsafeCause::Stop) => "stop",
        Some(FailsafeCause::CriticalVoltage) => "critical_voltage",
        Some(FailsafeCause::PositionDegraded) => "position_degraded",
        Some(FailsafeCause::GeofenceBreach) => "geofence_breach",
        Some(FailsafeCause::ClaimantLost) => "claimant_lost",
    }
}

/// `keelson.CheckResult`.
fn check(
    w: &mut Writer<'_>,
    field: u32,
    name: &str,
    level: i32,
    detail: core::fmt::Arguments<'_>,
) -> Result<(), Overflow> {
    w.message(field, |w| {
        w.string(1, name)?;
        w.enumeration(2, level)?;
        w.string_fmt(3, detail)
    })
}

/// `keelson.SubjectHealth` with no measured rate, its checks written by
/// `checks` (field 4).
fn subject_health(
    w: &mut Writer<'_>,
    name: &str,
    level: i32,
    checks: impl FnOnce(&mut Writer<'_>) -> Result<(), Overflow>,
) -> Result<(), Overflow> {
    w.message(3, |w| {
        w.string(1, name)?;
        w.enumeration(2, level)?;
        checks(w)
    })
}

/// The estimator's subjects, as coxswain-keelson's `subject_health`.
fn estimator_subject(
    w: &mut Writer<'_>,
    name: &str,
    stale: bool,
    value: Option<(&str, f64)>,
) -> Result<(), Overflow> {
    let level = nominal_unless(stale);
    subject_health(w, name, level, |w| match value {
        Some((check_name, v)) => check(w, 4, check_name, level, format_args!("{v:.3}")),
        None => Ok(()),
    })
}

/// What the conn node adds to `entity_health`, under its own source.
#[derive(Copy, Clone, Debug)]
pub struct ConnNodeHealth<'a> {
    pub clock: ClockStatus,
    /// The boot mode, as the firmware names it ("normal", "safe
    /// reason=...").
    pub mode: &'a str,
    pub safe_mode: bool,
}

/// `keelson.EntityHealth`: the hosted vessel's estimator and supervisor
/// sources, exactly as coxswain-keelson's `health_message` builds them for
/// a vessel with no Cyphal actuation and no keelson bus, then the
/// `conn_node` source.
pub fn entity_health(
    w: &mut Writer<'_>,
    t: WallTime,
    h: &EstimatorHealth,
    d: &Directive,
    node: &ConnNodeHealth<'_>,
) -> Result<(), Overflow> {
    w.message(1, |w| timestamp(w, t))?;
    w.enumeration(2, health_level(h.level))?;

    // estimator
    w.message(4, |w| {
        w.string(1, "estimator")?;
        w.enumeration(2, health_level(h.level))?;
        estimator_subject(
            w,
            "gnss",
            h.gnss_stale,
            Some(("position_std_m", h.position_std_m)),
        )?;
        estimator_subject(
            w,
            "heading",
            h.heading_stale,
            Some(("heading_std_rad", h.heading_std_rad)),
        )?;
        estimator_subject(w, "yaw_rate", h.yaw_rate_stale, None)
    })?;

    // supervisor
    let stopped = d.failsafe == Some(FailsafeCause::Stop);
    w.message(4, |w| {
        w.string(1, "supervisor")?;
        w.enumeration(2, HEALTH_NOMINAL)?;
        subject_health(w, "conn", HEALTH_NOMINAL, |w| {
            match d.conn {
                ConnState::Unheld => check(w, 4, "conn", HEALTH_NOMINAL, format_args!("unheld"))?,
                ConnState::Held(id) => check(
                    w,
                    4,
                    "conn",
                    HEALTH_NOMINAL,
                    format_args!("held by claimant {}", id.0),
                )?,
            }
            let arming = match d.arming {
                ArmingState::Armed => "armed",
                ArmingState::Disarmed => "disarmed",
            };
            check(w, 4, "arming", HEALTH_NOMINAL, format_args!("{arming}"))?;
            check(
                w,
                4,
                "failsafe",
                nominal_unless(d.failsafe.is_some()),
                format_args!("{}", failsafe_detail(d.failsafe)),
            )
        })?;
        subject_health(w, "power", nominal_unless(d.low_voltage), |w| {
            check(
                w,
                4,
                "low_voltage",
                nominal_unless(d.low_voltage),
                format_args!("{}", if d.low_voltage { "low" } else { "nominal" }),
            )?;
            check(
                w,
                4,
                "power_stale",
                nominal_unless(d.power_stale),
                format_args!("{}", if d.power_stale { "stale" } else { "fresh" }),
            )
        })?;
        subject_health(w, "stop", nominal_unless(stopped || d.stop_silent), |w| {
            check(
                w,
                4,
                "stop",
                nominal_unless(stopped),
                format_args!("{}", if stopped { "engaged" } else { "released" }),
            )?;
            check(
                w,
                4,
                "stop_source",
                nominal_unless(d.stop_silent),
                format_args!("{}", if d.stop_silent { "silent" } else { "heard" }),
            )
        })
    })?;

    conn_node_source(w, node)
}

/// The `conn_node` source: where the timestamps come from (D-044), and the
/// boot mode. An unsynced clock and safe mode are both degraded: neither
/// stops the vessel, and both are worth a reader's attention.
fn conn_node_source(w: &mut Writer<'_>, node: &ConnNodeHealth<'_>) -> Result<(), Overflow> {
    let clock_level = nominal_unless(node.clock.source == ClockSource::Unsynced);
    let mode_level = nominal_unless(node.safe_mode);
    w.message(4, |w| {
        w.string(1, "conn_node")?;
        w.enumeration(2, clock_level.min(mode_level))?;
        subject_health(w, "clock", clock_level, |w| {
            let holdover = if node.clock.holdover { " holdover" } else { "" };
            check(
                w,
                4,
                "source",
                clock_level,
                format_args!("{}{holdover}", node.clock.source.name()),
            )
        })?;
        subject_health(w, "mode", mode_level, |w| {
            check(w, 4, "mode", mode_level, format_args!("{}", node.mode))
        })
    })
}

/// `coxswain.ConnStateMsg`.
pub fn conn_state(
    w: &mut Writer<'_>,
    conn: ConnState,
    arming: ArmingState,
) -> Result<(), Overflow> {
    let (held, holder) = match conn {
        ConnState::Unheld => (false, 0),
        ConnState::Held(id) => (true, u32::from(id.0)),
    };
    w.bool(1, held)?;
    w.uint(2, u64::from(holder))?;
    w.bool(3, arming == ArmingState::Armed)
}

/// `coxswain.ConnEventMsg`: one conn change (D-038).
/// `foxglove.LocationFix` of the fused state, as hosted's `publish_state`:
/// stamped `t`, no altitude, the position block of the state covariance
/// in ENU, marked approximated.
pub fn location_fix(w: &mut Writer<'_>, t: WallTime, s: &VesselState) -> Result<(), Overflow> {
    let c = &s.covariance;
    // NED [n, e] to ENU, as coxswain-keelson's `ned_cov_to_enu`.
    let enu = [
        c[1][1], c[1][0], 0.0, //
        c[0][1], c[0][0], 0.0, //
        0.0, 0.0, 0.0,
    ];
    // prost writes fields by number, so the timestamp, declared first in
    // LocationFix.proto, goes last (6; frame_id, 7, is empty).
    w.double(1, s.pose.position.lat_rad.to_degrees())?;
    w.double(2, s.pose.position.lon_rad.to_degrees())?;
    w.packed_doubles(4, &enu)?;
    // PositionCovarianceType::APPROXIMATED.
    w.enumeration(5, 1)?;
    w.message(6, |w| timestamp(w, t))
}

/// `keelson.TimestampedFloat` of the fused heading, degrees in [0, 360).
pub fn heading_true_north_deg(
    w: &mut Writer<'_>,
    t: WallTime,
    s: &VesselState,
) -> Result<(), Overflow> {
    let deg = s.pose.heading_rad.to_degrees();
    // f64::rem_euclid, which core does not have.
    let r = deg % 360.0;
    let deg = if r < 0.0 { r + 360.0 } else { r };
    w.message(1, |w| timestamp(w, t))?;
    w.float(2, deg as f32)
}

pub fn conn_event(w: &mut Writer<'_>, c: &ConnChange) -> Result<(), Overflow> {
    let (held, holder) = match c.conn {
        ConnState::Unheld => (false, 0),
        ConnState::Held(id) => (true, u32::from(id.0)),
    };
    let cause = match c.cause {
        ConnCause::Granted => 0,
        ConnCause::Preempted => 1,
        ConnCause::Released => 2,
        ConnCause::HolderLost => 4,
        ConnCause::Armed => 5,
        ConnCause::Disarmed => 6,
        ConnCause::Stopped => 7,
        ConnCause::Failsafe => 8,
        ConnCause::HandedOver => 9,
    };
    let failsafe = match c.failsafe {
        None => 0,
        Some(FailsafeCause::Stop) => 1,
        Some(FailsafeCause::CriticalVoltage) => 2,
        Some(FailsafeCause::PositionDegraded) => 3,
        Some(FailsafeCause::GeofenceBreach) => 4,
        Some(FailsafeCause::ClaimantLost) => 5,
    };
    w.bool(1, held)?;
    w.uint(2, u64::from(holder))?;
    w.bool(3, c.arming == ArmingState::Armed)?;
    w.bool(4, c.previous_holder.is_some())?;
    w.uint(5, c.previous_holder.map_or(0, |id| u64::from(id.0)))?;
    w.enumeration(6, cause)?;
    w.enumeration(7, failsafe)
}

/// `coxswain.ManifestInfo`. The conn node's measurements always come from
/// its buses: there is no simulator on the H7.
pub fn manifest_info(
    w: &mut Writer<'_>,
    sha256: &[u8; 32],
    revision: u32,
    self_sufficient: bool,
) -> Result<(), Overflow> {
    w.bytes(1, sha256)?;
    w.uint(2, u64::from(revision))?;
    w.bool(3, self_sufficient)?;
    w.string(4, "buses")
}
