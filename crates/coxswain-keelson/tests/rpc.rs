//! Keelson's RPC conventions over a loopback session, seen from a caller that
//! uses plain zenoh: keys, tokens, bare protobuf, typed errors, and the
//! `caller` attachment.

use std::time::Duration;

use coxswain_keelson::proto::keelson::emergency_stop_state::State;
use coxswain_keelson::proto::keelson::interfaces::ErrorResponse;
use coxswain_keelson::proto::keelson::interfaces::emergency_stop::StopRequest;
use coxswain_keelson::proto::keelson::{EmergencyStopState, Holder};
use coxswain_keelson::rpc::{Call, Caller, Code, Interface, caller_attachment, serve};
use prost::Message;
use zenoh::Wait;
use zenoh::bytes::ZBytes;
use zenoh::query::{ConsolidationMode, QueryTarget};

const BASE: &str = "cox_test";
const RPC: &str = "cox_test/@v0/rpc/@rpc/emergency_stop/v1";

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

/// `stop` echoes the request id; `reset` names the caller, or refuses a call
/// without one.
fn serve_echo(session: &zenoh::Session) -> Interface {
    let stop: fn(Call) = |call| match call.request::<StopRequest>() {
        Ok(request) => call.reply(&EmergencyStopState {
            state: State::Latched as i32,
            request_id: request.request_id,
        }),
        Err(_) => call.refuse(Code::InvalidArgument, "not a StopRequest"),
    };
    let reset: fn(Call) = |call| match call.caller().cloned() {
        Some(caller) => {
            let operator = call.operator().unwrap_or_default().to_string();
            call.reply(&Holder {
                kind: 0,
                caller: caller.as_str().to_string(),
                operator,
            });
        }
        None => call.refuse(Code::PermissionDenied, "no caller"),
    };
    serve(
        session,
        BASE,
        "rpc",
        "emergency_stop/v1",
        [("stop", stop), ("reset", reset)],
    )
    .unwrap()
}

/// Every reply to one call: the key it came on and its payload, or the error.
fn call(
    session: &zenoh::Session,
    key: &str,
    payload: Vec<u8>,
    attachment: Option<ZBytes>,
) -> Vec<Result<(String, Vec<u8>), ErrorResponse>> {
    let mut get = session
        .get(key)
        .target(QueryTarget::All)
        .consolidation(ConsolidationMode::None)
        .payload(payload)
        .timeout(Duration::from_secs(5));
    if let Some(attachment) = attachment {
        get = get.attachment(attachment);
    }
    let replies = get.wait().unwrap();
    let mut out = Vec::new();
    while let Ok(reply) = replies.recv() {
        out.push(match reply.result() {
            Ok(sample) => Ok((
                sample.key_expr().as_str().to_string(),
                sample.payload().to_bytes().to_vec(),
            )),
            Err(e) => {
                Err(ErrorResponse::decode(e.payload().to_bytes().as_ref()).expect("ErrorResponse"))
            }
        });
    }
    out
}

/// A stopper addresses every executor with a wildcard (§3.7). The reply's key
/// must name the one that answered.
#[test]
fn a_wildcard_call_is_answered_under_the_responders_own_key() {
    let session = isolated_session();
    let _interface = serve_echo(&session);
    let request = StopRequest {
        request_id: "s-1".into(),
    };
    for key in [format!("{RPC}/stop/**"), format!("{RPC}/stop/coxswain")] {
        let replies = call(&session, &key, request.encode_to_vec(), None);
        assert_eq!(replies.len(), 1, "{key}");
        let (reply_key, payload) = replies[0].as_ref().unwrap();
        assert_eq!(reply_key, &format!("{RPC}/stop/coxswain"));
        // Bare protobuf, no Envelope.
        let state = EmergencyStopState::decode(payload.as_slice()).unwrap();
        assert_eq!(state.request_id, "s-1");
    }
}

#[test]
fn a_malformed_request_gets_a_typed_error() {
    let session = isolated_session();
    let _interface = serve_echo(&session);
    let replies = call(&session, &format!("{RPC}/stop/**"), vec![0xff; 3], None);
    let error = replies[0].as_ref().unwrap_err();
    assert_eq!(error.code, Code::InvalidArgument as i32);
    assert_eq!(error.error_description, "not a StopRequest");
}

#[test]
fn the_caller_is_read_from_the_attachment() {
    let session = isolated_session();
    let _interface = serve_echo(&session);
    let key = format!("{RPC}/reset/coxswain");
    let caller = Caller::parse("roc-gbg/console/2").unwrap();

    let replies = call(
        &session,
        &key,
        vec![],
        Some(caller_attachment(&caller, Some("carl"))),
    );
    let (_, payload) = replies[0].as_ref().unwrap();
    let holder = Holder::decode(payload.as_slice()).unwrap();
    assert_eq!(holder.caller, "roc-gbg/console/2");
    assert_eq!(holder.operator, "carl");

    // None, undecodable, and an invalid identity are all no caller.
    let invalid = std::collections::HashMap::from([("caller", "roc-gbg")]);
    for attachment in [
        None,
        Some(ZBytes::from(vec![0xff; 4])),
        Some(zenoh_ext::z_serialize(&invalid)),
    ] {
        let replies = call(&session, &key, vec![], attachment);
        let error = replies[0].as_ref().unwrap_err();
        assert_eq!(error.code, Code::PermissionDenied as i32);
    }
}

/// zenoh-ext panics on a length past what it can allocate. That must cost
/// the sender its identity, not the vessel its hearing.
#[test]
fn an_attachment_that_panics_the_decoder_is_no_caller() {
    let session = isolated_session();
    let _interface = serve_echo(&session);
    // One entry, whose key claims 2^63 bytes.
    let mut hostile = vec![0x01];
    hostile.extend([0x80; 9]);
    hostile.extend([0x01, b'x']);

    let hostile = Some(ZBytes::from(hostile));
    let replies = call(
        &session,
        &format!("{RPC}/reset/coxswain"),
        vec![],
        hostile.clone(),
    );
    let error = replies[0].as_ref().unwrap_err();
    assert_eq!(error.code, Code::PermissionDenied as i32);
    // A stop needs no caller, so it works regardless.
    let replies = call(&session, &format!("{RPC}/stop/**"), vec![], hostile);
    assert!(replies[0].is_ok());
}

#[test]
fn a_call_is_never_met_with_silence() {
    let session = isolated_session();
    let dropped: fn(Call) = drop;
    let panics: fn(Call) = |_call| panic!("on purpose");
    let _interface = serve(
        &session,
        BASE,
        "rpc",
        "emergency_stop/v1",
        [("stop", dropped), ("reset", panics)],
    )
    .unwrap();
    for (procedure, code) in [
        ("stop", Code::Unavailable),
        ("reset", Code::Internal),
        // And it still hears the next one.
        ("stop", Code::Unavailable),
    ] {
        let replies = call(
            &session,
            &format!("{RPC}/{procedure}/coxswain"),
            vec![],
            None,
        );
        assert_eq!(replies.len(), 1, "{procedure}");
        assert_eq!(replies[0].as_ref().unwrap_err().code, code as i32);
    }
}

/// An interface answers from the control loop, so a call outlives its
/// handler.
#[test]
fn a_call_can_be_answered_later_from_another_thread() {
    let session = isolated_session();
    let (tx, rx) = std::sync::mpsc::channel::<Call>();
    let _interface = serve(
        &session,
        BASE,
        "rpc",
        "emergency_stop/v1",
        [("stop", move |call| tx.send(call).unwrap())],
    )
    .unwrap();
    let control_loop = std::thread::spawn(move || {
        let call = rx.recv().unwrap();
        std::thread::sleep(Duration::from_millis(100));
        call.reply(&EmergencyStopState::default());
    });
    let replies = call(&session, &format!("{RPC}/stop/**"), vec![], None);
    assert_eq!(replies.len(), 1);
    assert!(replies[0].is_ok());
    control_loop.join().unwrap();
}

#[test]
fn the_interface_token_lives_as_long_as_the_interface() {
    let session = isolated_session();
    let tokens = || {
        let replies = session
            .liveliness()
            .get("cox_test/@v0/*/@rpc/**")
            .timeout(Duration::from_secs(2))
            .wait()
            .unwrap();
        let mut keys = Vec::new();
        while let Ok(reply) = replies.recv() {
            keys.push(reply.result().unwrap().key_expr().as_str().to_string());
        }
        keys
    };
    let interface = serve_echo(&session);
    assert_eq!(tokens(), [format!("{RPC}/*/coxswain")]);
    drop(interface);
    assert!(tokens().is_empty());
}
