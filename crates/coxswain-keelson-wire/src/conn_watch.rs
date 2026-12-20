//! Conn changes as events (D-038). `conn_state` is a periodic snapshot; this
//! compares the supervisor's conn, arming and failsafe cause around every
//! claimant call, stop report and tick, and names the cause of each change.
//! The supervisor itself knows nothing of it. Here, not in the hosted
//! profile, so the conn node names causes by the same rules.

use coxswain_contract::{ArmingState, ClaimantId, ConnState};
use coxswain_supervisor::{Directive, FailsafeCause};

/// What was just applied to the core.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Trigger {
    Request,
    Release,
    HandOver,
    Arm,
    Disarm,
    /// A stop source's report (D-037).
    Stop,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ConnCause {
    Granted,
    Preempted,
    Released,
    HandedOver,
    HolderLost,
    Armed,
    Disarmed,
    Stopped,
    /// A failsafe cause appeared, changed or cleared; `ConnChange::failsafe`
    /// says which is now in force.
    Failsafe,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ConnChange {
    pub conn: ConnState,
    pub arming: ArmingState,
    pub previous_holder: Option<ClaimantId>,
    pub cause: ConnCause,
    pub failsafe: Option<FailsafeCause>,
}

impl ConnCause {
    pub fn name(self) -> &'static str {
        match self {
            ConnCause::Granted => "granted",
            ConnCause::Preempted => "preempted",
            ConnCause::Released => "released",
            ConnCause::HandedOver => "handed_over",
            ConnCause::HolderLost => "holder_lost",
            ConnCause::Armed => "armed",
            ConnCause::Disarmed => "disarmed",
            ConnCause::Stopped => "stopped",
            ConnCause::Failsafe => "failsafe",
        }
    }
}

impl ConnChange {
    /// How the log rates it (D-046): a stop, a failsafe or a lost holder
    /// is a warning, any other change information.
    pub fn log_level(&self) -> crate::Level {
        match self.cause {
            ConnCause::Stopped | ConnCause::Failsafe | ConnCause::HolderLost => {
                crate::Level::Warning
            }
            _ => crate::Level::Info,
        }
    }
}

/// The log's line for it: `conn granted: held by 2, disarmed`, then the
/// failsafe in force, if any, and the previous holder, if it changed.
impl core::fmt::Display for ConnChange {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "conn {}: ", self.cause.name())?;
        match self.conn {
            ConnState::Held(id) => write!(f, "held by {}", id.0)?,
            ConnState::Unheld => f.write_str("unheld")?,
        }
        f.write_str(match self.arming {
            ArmingState::Armed => ", armed",
            ArmingState::Disarmed => ", disarmed",
        })?;
        if let Some(cause) = self.failsafe {
            write!(f, ", failsafe {}", crate::failsafe_detail(Some(cause)))?;
        }
        // The holder before, where it changed.
        if let Some(id) = self.previous_holder
            && self.conn != ConnState::Held(id)
        {
            write!(f, ", was held by {}", id.0)?;
        }
        Ok(())
    }
}

pub struct ConnWatch {
    conn: ConnState,
    arming: ArmingState,
    failsafe: Option<FailsafeCause>,
}

fn holder(conn: ConnState) -> Option<ClaimantId> {
    match conn {
        ConnState::Held(id) => Some(id),
        ConnState::Unheld => None,
    }
}

impl ConnWatch {
    pub fn new(conn: ConnState, arming: ArmingState) -> Self {
        Self {
            conn,
            arming,
            failsafe: None,
        }
    }

    /// After a claimant call or stop report. The failsafe cause is only
    /// known at the next tick, so it is carried over.
    pub fn after(
        &mut self,
        trigger: Trigger,
        conn: ConnState,
        arming: ArmingState,
    ) -> Option<ConnChange> {
        if conn == self.conn && arming == self.arming {
            return None;
        }
        let cause = match trigger {
            Trigger::Request if self.conn == ConnState::Unheld => ConnCause::Granted,
            Trigger::Request => ConnCause::Preempted,
            Trigger::Release => ConnCause::Released,
            Trigger::HandOver => ConnCause::HandedOver,
            Trigger::Arm => ConnCause::Armed,
            Trigger::Disarm => ConnCause::Disarmed,
            Trigger::Stop => ConnCause::Stopped,
        };
        Some(self.record(conn, arming, self.failsafe, cause))
    }

    /// After a tick: what changed without a call is a holder lost, a stop
    /// judged from silence, or a failsafe.
    pub fn after_tick(&mut self, d: &Directive) -> Option<ConnChange> {
        if d.conn == self.conn && d.arming == self.arming && d.failsafe == self.failsafe {
            return None;
        }
        let cause = if d.failsafe == Some(FailsafeCause::Stop) && self.failsafe != d.failsafe {
            ConnCause::Stopped
        } else if d.conn != self.conn {
            ConnCause::HolderLost
        } else {
            ConnCause::Failsafe
        };
        Some(self.record(d.conn, d.arming, d.failsafe, cause))
    }

    fn record(
        &mut self,
        conn: ConnState,
        arming: ArmingState,
        failsafe: Option<FailsafeCause>,
        cause: ConnCause,
    ) -> ConnChange {
        let change = ConnChange {
            conn,
            arming,
            previous_holder: holder(self.conn),
            cause,
            failsafe,
        };
        self.conn = conn;
        self.arming = arming;
        self.failsafe = failsafe;
        change
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const A: ClaimantId = ClaimantId(1);
    const B: ClaimantId = ClaimantId(2);

    fn directive(
        conn: ConnState,
        arming: ArmingState,
        failsafe: Option<FailsafeCause>,
    ) -> Directive {
        Directive {
            setpoint: coxswain_contract::Setpoint::Idle,
            arming,
            conn,
            failsafe,
            low_voltage: false,
            power_stale: false,
            stop_silent: false,
        }
    }

    #[test]
    fn no_change_no_event() {
        let mut w = ConnWatch::new(ConnState::Held(A), ArmingState::Armed);
        assert_eq!(
            w.after(Trigger::Request, ConnState::Held(A), ArmingState::Armed),
            None
        );
        let d = directive(ConnState::Held(A), ArmingState::Armed, None);
        assert_eq!(w.after_tick(&d), None);
    }

    #[test]
    fn grant_then_preemption_name_the_previous_holder() {
        let mut w = ConnWatch::new(ConnState::Unheld, ArmingState::Disarmed);
        let c = w
            .after(Trigger::Request, ConnState::Held(A), ArmingState::Disarmed)
            .unwrap();
        assert_eq!((c.cause, c.previous_holder), (ConnCause::Granted, None));
        let c = w
            .after(Trigger::Request, ConnState::Held(B), ArmingState::Disarmed)
            .unwrap();
        assert_eq!(
            (c.cause, c.previous_holder),
            (ConnCause::Preempted, Some(A))
        );
    }

    #[test]
    fn call_causes() {
        let mut w = ConnWatch::new(ConnState::Held(A), ArmingState::Disarmed);
        let c = w
            .after(Trigger::Arm, ConnState::Held(A), ArmingState::Armed)
            .unwrap();
        assert_eq!(c.cause, ConnCause::Armed);
        let c = w
            .after(Trigger::Stop, ConnState::Held(A), ArmingState::Disarmed)
            .unwrap();
        assert_eq!(c.cause, ConnCause::Stopped);
        let c = w
            .after(Trigger::HandOver, ConnState::Held(B), ArmingState::Disarmed)
            .unwrap();
        assert_eq!(
            (c.cause, c.previous_holder),
            (ConnCause::HandedOver, Some(A))
        );
    }

    #[test]
    fn tick_causes() {
        let mut w = ConnWatch::new(ConnState::Held(A), ArmingState::Armed);
        // Holder lost: the conn goes and ClaimantLost latches in the same tick.
        let d = directive(
            ConnState::Unheld,
            ArmingState::Armed,
            Some(FailsafeCause::ClaimantLost),
        );
        let c = w.after_tick(&d).unwrap();
        assert_eq!(
            (c.cause, c.previous_holder),
            (ConnCause::HolderLost, Some(A))
        );
        assert_eq!(c.failsafe, Some(FailsafeCause::ClaimantLost));

        // A stop judged from silence outranks the failsafe it replaces.
        let d = directive(
            ConnState::Unheld,
            ArmingState::Disarmed,
            Some(FailsafeCause::Stop),
        );
        assert_eq!(w.after_tick(&d).unwrap().cause, ConnCause::Stopped);

        // Clearing is a failsafe change with nothing in force.
        let d = directive(ConnState::Unheld, ArmingState::Disarmed, None);
        let c = w.after_tick(&d).unwrap();
        assert_eq!((c.cause, c.failsafe), (ConnCause::Failsafe, None));
    }
}

#[cfg(test)]
mod display {
    use super::*;
    extern crate std;
    use std::string::ToString;

    #[test]
    fn reads_as_a_log_line() {
        let change = ConnChange {
            conn: ConnState::Unheld,
            arming: ArmingState::Disarmed,
            previous_holder: Some(ClaimantId(2)),
            cause: ConnCause::Failsafe,
            failsafe: Some(FailsafeCause::PositionDegraded),
        };
        assert_eq!(
            change.to_string(),
            "conn failsafe: unheld, disarmed, failsafe position_degraded, was held by 2"
        );
        assert_eq!(change.log_level(), crate::Level::Warning);
        let armed = ConnChange {
            conn: ConnState::Held(ClaimantId(2)),
            arming: ArmingState::Armed,
            cause: ConnCause::Armed,
            failsafe: None,
            ..change
        };
        assert_eq!(armed.to_string(), "conn armed: held by 2, armed");
        assert_eq!(armed.log_level(), crate::Level::Info);
    }
}
