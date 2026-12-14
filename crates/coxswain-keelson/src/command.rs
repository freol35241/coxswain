//! The command interface (D-035): the only path by which anything above the
//! conn node affects actuation.
//!
//! Zenoh callbacks push into an mpsc channel, and the hosted loop drains it
//! with [`CommandServer::poll`] once per tick. Authority decisions stay in the
//! supervisor; this adapter only moves bytes.

use std::sync::mpsc::{self, Receiver, Sender};

use zenoh::Wait;
use zenoh::liveliness::LivelinessToken;

use crate::control::{self, AxisSample, Command, Streams};
use crate::emergency_stop::{self, EmergencyCall};
use crate::error::Error;
use crate::keys::{self, COXSWAIN};
use crate::rpc;

/// What came in from the bus, in arrival order.
pub enum Event {
    Command(Command),
    /// An emergency stop or its reset.
    Emergency(EmergencyCall),
    /// A sample of a connected stream.
    Sample(AxisSample),
}

pub struct CommandServer {
    session: zenoh::Session,
    sender: Sender<Event>,
    events: Receiver<Event>,
    // Held so the declarations stay alive for the lifetime of the server.
    _interfaces: Vec<rpc::Interface>,
    _source_token: LivelinessToken,
}

impl CommandServer {
    /// Serves `emergency_stop/v1`, `control_ownership/v1`,
    /// `vehicle_control/v1`, `vehicle_lifecycle/v1`, `vehicle_mission/v1` and
    /// `vehicle_navigation/v1`, each with its token, then declares the
    /// source-level token for the `coxswain` producer, last, so presence
    /// implies the server can already receive (Keelson 0.6 §5). The telemetry
    /// publisher declares the same token, so the vessel is discoverable with
    /// either open.
    pub fn new(session: &zenoh::Session, base_path: &str, entity_id: &str) -> Result<Self, Error> {
        let (sender, events) = mpsc::channel();
        let mut interfaces = vec![emergency_stop::serve(
            session,
            base_path,
            entity_id,
            sender.clone(),
        )?];
        interfaces.extend(control::serve(session, base_path, entity_id, &sender)?);
        let source_token = session
            .liveliness()
            .declare_token(keys::source_token_key(base_path, entity_id, COXSWAIN))
            .wait()?;
        Ok(Self {
            session: session.clone(),
            sender,
            events,
            _interfaces: interfaces,
            _source_token: source_token,
        })
    }

    /// Streams whose samples [`Self::poll`] returns.
    pub fn streams(&self) -> Streams {
        Streams::new(&self.session, self.sender.clone())
    }

    /// Drain pending events without blocking.
    pub fn poll(&mut self) -> Vec<Event> {
        self.events.try_iter().collect()
    }
}
