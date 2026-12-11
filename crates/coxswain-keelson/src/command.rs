//! The command interface: serves the conn RPCs and receives claimant
//! setpoints (D-035). The only path by which anything above the conn node
//! affects actuation.
//!
//! Zenoh callbacks push into an mpsc channel; the hosted loop drains it with
//! [`CommandServer::poll`] once per tick and answers RPCs through the
//! [`ReplyHandle`] each event carries. Authority decisions stay in the
//! supervisor; this adapter only moves bytes.

use std::sync::mpsc::{self, Receiver};
use std::time::SystemTime;

use coxswain_contract::{ClaimantId, Setpoint};
use prost::Message;
use zenoh::Wait;
use zenoh::liveliness::LivelinessToken;
use zenoh::pubsub::Subscriber;
use zenoh::query::{Query, Queryable};

use crate::ConnReplyResult;
use crate::convert::{open, seal, setpoint_from_proto};
use crate::emergency_stop::{self, EmergencyCall};
use crate::error::{Error, or_abort};
use crate::keys::{self, COXSWAIN, subject};
use crate::proto::coxswain as pb;
use crate::rpc;

/// What a claimant asked for. Setpoints double as heartbeats.
// The size skew is the contract Setpoint's inline waypoint list; the same
// allowance, for the same reason, as on the contract enum itself.
#[allow(clippy::large_enum_variant)]
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum ConnEvent {
    Register(ClaimantId),
    RequestConn(ClaimantId),
    ReleaseConn(ClaimantId),
    Unregister(ClaimantId),
    Arm(ClaimantId),
    Disarm(ClaimantId),
    Setpoint(ClaimantId, Setpoint),
}

/// Owns the pending zenoh query of one RPC. Dropping it unanswered lets the
/// query time out on the claimant side; the channel it rode in on is the
/// bound on how many can be pending.
pub struct ReplyHandle {
    query: Query,
}

/// One command from the bus, in arrival order.
#[allow(clippy::large_enum_variant)]
pub enum Event {
    /// A claimant event and, for RPCs, the handle to answer it with.
    Conn(ConnEvent, Option<ReplyHandle>),
    /// An emergency stop or its reset, from anyone (D-041).
    Emergency(EmergencyCall),
}

pub struct CommandServer {
    events: Receiver<Event>,
    // Held so the declarations stay alive for the lifetime of the server.
    _queryables: Vec<Queryable<()>>,
    _setpoint_sub: Subscriber<()>,
    _emergency_stop: rpc::Interface,
    _source_token: LivelinessToken,
}

impl CommandServer {
    /// Declares queryables for
    /// `@rpc/{conn_register,conn_request,conn_release,conn_unregister,vehicle_arm,vehicle_disarm}/coxswain`
    /// and a subscriber on `pubsub/setpoint/*`, then the source-level token
    /// for the `coxswain` producer, last, so presence implies the server can
    /// already receive (Keelson 0.6 §5). `emergency_stop/v1` is served beside
    /// them, with its own token. The telemetry publisher declares the
    /// same token, so the vessel is discoverable with either open. The
    /// conn RPCs have no interface token: they go when control ownership
    /// replaces them (D-041).
    ///
    /// `reserved` are the claimants that live on the conn node. Nothing on
    /// the bus may speak as one (D-040): their RPCs are refused and their
    /// setpoints dropped here, before either can count as a heartbeat.
    pub fn new(
        session: &zenoh::Session,
        base_path: &str,
        entity_id: &str,
        reserved: &[ClaimantId],
    ) -> Result<Self, Error> {
        let (tx, events) = mpsc::channel();

        type EventFn = fn(ClaimantId) -> ConnEvent;
        let procedures: [(&str, EventFn); 6] = [
            ("conn_register", ConnEvent::Register),
            ("conn_request", ConnEvent::RequestConn),
            ("conn_release", ConnEvent::ReleaseConn),
            ("conn_unregister", ConnEvent::Unregister),
            ("vehicle_arm", ConnEvent::Arm),
            ("vehicle_disarm", ConnEvent::Disarm),
        ];
        let mut queryables = Vec::with_capacity(procedures.len());
        for (procedure, event) in procedures {
            let key = keys::rpc_key(base_path, entity_id, procedure, COXSWAIN);
            let tx = tx.clone();
            let reserved = reserved.to_vec();
            let queryable = session
                .declare_queryable(key)
                .callback(or_abort(move |query| match decode_conn_request(&query) {
                    Ok(id) if reserved.contains(&id) => {
                        send_reply(&query, ConnReplyResult::Reserved);
                    }
                    Ok(id) => {
                        // Send failure means the endpoint is gone; the query
                        // then times out on the claimant side.
                        let _ = tx.send(Event::Conn(event(id), Some(ReplyHandle { query })));
                    }
                    // A malformed request never reaches the supervisor.
                    Err(_) => send_reply(&query, ConnReplyResult::Error),
                }))
                .wait()?;
            queryables.push(queryable);
        }

        let setpoint_key = keys::pubsub_key(base_path, entity_id, subject::SETPOINT, "*");
        let reserved = reserved.to_vec();
        let setpoint_tx = tx.clone();
        let setpoint_sub = session
            .declare_subscriber(setpoint_key)
            .callback(or_abort(move |sample: zenoh::sample::Sample| {
                // Malformed setpoints are dropped: they carry no authority
                // and a heartbeat only counts when it parses.
                if let Ok((id, sp)) =
                    decode_setpoint_sample(sample.key_expr().as_str(), &sample.payload().to_bytes())
                    && !reserved.contains(&id)
                {
                    let _ = setpoint_tx.send(Event::Conn(ConnEvent::Setpoint(id, sp), None));
                }
            }))
            .wait()?;

        let emergency_stop = emergency_stop::serve(session, base_path, entity_id, tx)?;

        let source_token = session
            .liveliness()
            .declare_token(keys::source_token_key(base_path, entity_id, COXSWAIN))
            .wait()?;

        Ok(Self {
            events,
            _queryables: queryables,
            _setpoint_sub: setpoint_sub,
            _emergency_stop: emergency_stop,
            _source_token: source_token,
        })
    }

    /// Drain pending events without blocking. RPC events carry a
    /// [`ReplyHandle`]; setpoints carry none.
    pub fn poll(&mut self) -> Vec<Event> {
        let mut out = Vec::new();
        while let Ok(pair) = self.events.try_recv() {
            out.push(pair);
        }
        out
    }

    /// Answer one RPC with the supervisor's verdict.
    pub fn reply(&self, handle: ReplyHandle, result: ConnReplyResult) {
        send_reply(&handle.query, result);
    }
}

fn decode_conn_request(query: &Query) -> Result<ClaimantId, Error> {
    let payload = query
        .payload()
        .ok_or(Error::Protocol("rpc without payload"))?;
    let (_enclosed_at, inner) = open(&payload.to_bytes())?;
    let request = pb::ConnRequest::decode(inner.as_slice())?;
    let id = u16::try_from(request.claimant_id)
        .map_err(|_| Error::Protocol("claimant id out of u16 range"))?;
    Ok(ClaimantId(id))
}

fn decode_setpoint_sample(key: &str, payload: &[u8]) -> Result<(ClaimantId, Setpoint), Error> {
    let source_id = key.rsplit('/').next().unwrap_or("");
    let claimant = keys::parse_claimant_source_id(source_id)
        .ok_or(Error::Protocol("setpoint source_id is not a claimant"))?;
    let (_enclosed_at, inner) = open(payload)?;
    let msg = pb::SetpointMsg::decode(inner.as_slice())?;
    Ok((claimant, setpoint_from_proto(&msg)?))
}

fn send_reply(query: &Query, result: ConnReplyResult) {
    let msg = pb::ConnReply {
        result: result as i32,
    };
    // Replies originate at this edge, so they are stamped here.
    let bytes = seal(SystemTime::now(), &msg);
    let key = query.key_expr().clone();
    // A failed reply means the querier is already gone; nothing to do.
    let _ = query.reply(key, bytes).wait();
}
