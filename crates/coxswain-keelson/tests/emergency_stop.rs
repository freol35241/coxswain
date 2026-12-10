//! `emergency_stop/v1` over a loopback session: what a stopper sees, and what
//! the latch reports to the supervisor.

use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

use coxswain_keelson::proto::keelson::EmergencyStopState;
use coxswain_keelson::proto::keelson::emergency_stop_state::State;
use coxswain_keelson::proto::keelson::interfaces::ErrorResponse;
use coxswain_keelson::proto::keelson::interfaces::emergency_stop::StopRequest;
use coxswain_keelson::rpc::Code;
use coxswain_keelson::{CommandServer, EmergencyLatch, Event};
use prost::Message;
use zenoh::Wait;
use zenoh::query::{ConsolidationMode, QueryTarget};

const RPC: &str = "cox_test/@v0/estop/@rpc/emergency_stop/v1";

type Answer = Result<EmergencyStopState, ErrorResponse>;

fn isolated_session() -> zenoh::Session {
    let mut config = zenoh::Config::default();
    config
        .insert_json5("scouting/multicast/enabled", "false")
        .unwrap();
    config
        .insert_json5("scouting/gossip/enabled", "false")
        .unwrap();
    zenoh::open(config).wait().unwrap()
}

/// Sends one call and returns where its answer will arrive. `reset` takes the
/// same request shape as `stop`.
fn send(session: &zenoh::Session, procedure: &str, payload: Vec<u8>) -> Receiver<Answer> {
    let (tx, rx) = channel();
    session
        .get(format!("{RPC}/{procedure}/**"))
        .target(QueryTarget::All)
        .consolidation(ConsolidationMode::None)
        .payload(payload)
        .timeout(Duration::from_secs(5))
        .callback(move |reply| {
            let _ = tx.send(match reply.result() {
                Ok(s) => Ok(EmergencyStopState::decode(s.payload().to_bytes().as_ref()).unwrap()),
                Err(e) => Err(ErrorResponse::decode(e.payload().to_bytes().as_ref()).unwrap()),
            });
        })
        .wait()
        .unwrap();
    rx
}

fn named(request_id: &str) -> Vec<u8> {
    StopRequest {
        request_id: request_id.into(),
    }
    .encode_to_vec()
}

/// The next `n` calls through the latch, and what each reports.
fn handle(server: &mut CommandServer, latch: &mut EmergencyLatch, n: usize) -> Vec<Option<bool>> {
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut reports = Vec::new();
    while reports.len() < n {
        assert!(Instant::now() < deadline, "{} of {n} calls", reports.len());
        for event in server.poll() {
            match event {
                Event::Emergency(call) => reports.push(latch.handle(call)),
                Event::Conn(event, _) => panic!("unexpected {event:?}"),
            }
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    reports
}

fn answer(rx: &Receiver<Answer>) -> Answer {
    rx.recv_timeout(Duration::from_secs(5)).expect("no answer")
}

fn latched(id: &str) -> Answer {
    Ok(EmergencyStopState {
        state: State::Latched as i32,
        request_id: id.into(),
    })
}

fn clear() -> Answer {
    Ok(EmergencyStopState {
        state: State::Clear as i32,
        request_id: String::new(),
    })
}

#[test]
fn stop_then_reset() {
    let session = isolated_session();
    let mut server = CommandServer::new(&session, "cox_test", "estop", &[]).unwrap();
    let mut latch = EmergencyLatch::new();
    assert_eq!(Ok(latch.state()), clear());

    // A reset while clear succeeds and changes nothing.
    let rx = send(&session, "reset", named("s-0"));
    assert_eq!(handle(&mut server, &mut latch, 1), [None]);
    assert_eq!(answer(&rx), clear());

    // The stop is reported at once; its answer waits for the outputs.
    let first = send(&session, "stop", named("s-1"));
    assert_eq!(handle(&mut server, &mut latch, 1), [Some(true)]);
    assert!(first.recv_timeout(Duration::from_millis(200)).is_err());
    latch.answer_stops();
    assert_eq!(answer(&first), latched("s-1"));

    // A newer stop is reported again and becomes the latched one, so a reset
    // of the older one no longer clears it.
    let second = send(&session, "stop", named("s-2"));
    assert_eq!(handle(&mut server, &mut latch, 1), [Some(true)]);
    latch.answer_stops();
    assert_eq!(answer(&second), latched("s-2"));
    let stale = send(&session, "reset", named("s-1"));
    assert_eq!(handle(&mut server, &mut latch, 1), [None]);
    assert_eq!(answer(&stale).unwrap_err().code, Code::InvalidState as i32);
    assert_eq!(Ok(latch.state()), latched("s-2"));

    let reset = send(&session, "reset", named("s-2"));
    assert_eq!(handle(&mut server, &mut latch, 1), [Some(false)]);
    assert_eq!(answer(&reset), clear());
}

/// Two stoppers in one tick are both reported and both answered.
#[test]
fn every_stopper_is_answered() {
    let session = isolated_session();
    let mut server = CommandServer::new(&session, "cox_test", "estop", &[]).unwrap();
    let mut latch = EmergencyLatch::new();
    let a = send(&session, "stop", named("a"));
    let b = send(&session, "stop", named("b"));
    assert_eq!(handle(&mut server, &mut latch, 2), [Some(true), Some(true)]);
    latch.answer_stops();
    assert_eq!(answer(&a), Ok(latch.state()));
    assert_eq!(answer(&b), Ok(latch.state()));
}

#[test]
fn a_stop_without_a_request_id_latches_nothing() {
    let session = isolated_session();
    let mut server = CommandServer::new(&session, "cox_test", "estop", &[]).unwrap();
    for payload in [named(""), vec![], vec![0xff; 3]] {
        let rx = send(&session, "stop", payload);
        assert_eq!(answer(&rx).unwrap_err().code, Code::InvalidArgument as i32);
    }
    assert!(server.poll().is_empty());
}
