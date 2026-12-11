//! `emergency_stop/v1` (Keelson protocols/emergency_stop.yaml, D-041).
//! Anyone on the bus may stop the vessel. Only a reset that names the latched
//! stop clears it, from a caller the manifest lets.
//!
//! Calls arrive through [`crate::CommandServer::poll`], in order with every
//! other command, and the hosted loop gives them to [`EmergencyLatch`]. The
//! latch remembers which stop is latched; what it reports goes to the
//! supervisor, which does the stopping (D-037).

use std::sync::mpsc::Sender;
use std::time::SystemTime;

use crate::command::Event;
use crate::error::Error;
use crate::proto::keelson::EmergencyStopState;
use crate::proto::keelson::emergency_stop_state::State;
use crate::proto::keelson::interfaces::common::CommandResult;
use crate::proto::keelson::interfaces::emergency_stop::{ResetRequest, StopRequest};
use crate::proto::keelson::interfaces::vehicle_lifecycle::EmergencyStopResponse;
use crate::rpc::{self, Call, Caller, Code};

pub(crate) const INTERFACE: &str = "emergency_stop/v1";

const PROCEDURES: [(&str, Kind); 2] = [("stop", Kind::Stop), ("reset", Kind::Reset)];

#[derive(Copy, Clone)]
enum Kind {
    Stop,
    Reset,
    /// `vehicle_lifecycle/v1/emergency_stop`, deprecated: a stop that names
    /// no request.
    LegacyStop,
}

/// A well-formed `stop` or `reset`, not yet acted on.
pub struct EmergencyCall {
    kind: Kind,
    request_id: String,
    call: Call,
}

impl EmergencyCall {
    /// The caller gives no `request_id`, and the reset must name one, so it
    /// gets one here. It is published with the stop.
    pub(crate) fn legacy(call: Call) -> Self {
        let t = SystemTime::now()
            .duration_since(SystemTime::UNIX_EPOCH)
            .unwrap_or_default();
        Self {
            kind: Kind::LegacyStop,
            request_id: format!("vehicle_lifecycle-{}", t.as_nanos()),
            call,
        }
    }
}

/// Serves the interface, sending each well-formed call to `events`.
pub(crate) fn serve(
    session: &zenoh::Session,
    base_path: &str,
    entity_id: &str,
    events: Sender<Event>,
) -> Result<rpc::Interface, Error> {
    let procedures = PROCEDURES.map(|(procedure, kind)| {
        let events = events.clone();
        let handler = move |call: Call| {
            let request_id = match kind {
                Kind::Stop | Kind::LegacyStop => call.request().map(|r: StopRequest| r.request_id),
                Kind::Reset => call.request().map(|r: ResetRequest| r.request_id),
            };
            match (kind, request_id) {
                (_, Err(_)) => call.refuse(Code::InvalidArgument, "malformed request"),
                (Kind::Stop, Ok(id)) if id.is_empty() => {
                    call.refuse(Code::InvalidArgument, "request_id is required");
                }
                (_, Ok(request_id)) => {
                    // Send failure means the server is gone; the caller then
                    // times out, which is what a missing executor looks like.
                    let _ = events.send(Event::Emergency(EmergencyCall {
                        kind,
                        request_id,
                        call,
                    }));
                }
            }
        };
        (procedure, handler)
    });
    rpc::serve(session, base_path, entity_id, INTERFACE, procedures)
}

/// The executor's latch. Not kept across a restart.
#[derive(Default)]
pub struct EmergencyLatch {
    /// The newest stop received while latched.
    latched: Option<String>,
    unanswered: Vec<(Kind, Call)>,
}

impl EmergencyLatch {
    pub fn new() -> Self {
        Self::default()
    }

    /// Acts on one call. `may_reset` says who may clear a stop. `Some` is what to report to the supervisor: engaged
    /// or released. A stop is always reported, also while latched, because
    /// stopping again is how a stopper retries. Its reply waits for
    /// [`Self::answer_stops`].
    pub fn handle(
        &mut self,
        call: EmergencyCall,
        may_reset: impl Fn(Option<&Caller>) -> bool,
    ) -> Option<bool> {
        let EmergencyCall {
            kind,
            request_id,
            call,
        } = call;
        match (kind, &self.latched) {
            (Kind::Stop | Kind::LegacyStop, _) => {
                self.latched = Some(request_id);
                self.unanswered.push((kind, call));
                Some(true)
            }
            (Kind::Reset, _) if !may_reset(call.caller()) => {
                call.refuse(Code::PermissionDenied, "caller may not reset");
                None
            }
            // A reset while clear changes nothing.
            (Kind::Reset, None) => {
                call.reply(&self.state());
                None
            }
            (Kind::Reset, Some(latched)) if *latched != request_id => {
                call.refuse(
                    Code::InvalidState,
                    &format!("latched by a different stop (request_id={latched})"),
                );
                None
            }
            (Kind::Reset, Some(_)) => {
                self.latched = None;
                call.reply(&self.state());
                Some(false)
            }
        }
    }

    /// Replies to the stops handled since the last call. Call it once the
    /// tick's outputs are written: the reply is the stopper's confirmation
    /// that this executor has cut them.
    pub fn answer_stops(&mut self) {
        let state = self.state();
        for (kind, call) in self.unanswered.drain(..) {
            if matches!(kind, Kind::LegacyStop) {
                call.reply(&EmergencyStopResponse {
                    result: CommandResult::Accepted as i32,
                    ..Default::default()
                });
            } else {
                call.reply(&state);
            }
        }
    }

    pub fn is_latched(&self) -> bool {
        self.latched.is_some()
    }

    pub fn state(&self) -> EmergencyStopState {
        EmergencyStopState {
            state: match self.latched {
                Some(_) => State::Latched,
                None => State::Clear,
            } as i32,
            request_id: self.latched.clone().unwrap_or_default(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_whole_interface_is_served() {
        rpc::assert_whole_interface(
            INTERFACE,
            include_str!("../protos/interfaces/EmergencyStop.proto"),
            &PROCEDURES.map(|(name, _)| name),
        );
    }
}
