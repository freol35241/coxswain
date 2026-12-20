//! The conn node's side of the command interface against the hosted
//! adapter's (prost): what a station encodes, this crate decodes to the
//! same values; what this crate answers, prost would have encoded byte for
//! byte.

use std::collections::HashMap;
use std::time::{Duration, UNIX_EPOCH};

use coxswain_keelson::proto::core as kcore;
use coxswain_keelson::proto::keelson::control_ownership_state::{
    Axis as AxisState, axis::Input, axis::OnStale,
};
use coxswain_keelson::proto::keelson::interfaces::ErrorResponse;
use coxswain_keelson::proto::keelson::interfaces::control_ownership::{
    AllowTakeover, CancelRequest, DeclineRequest, ReleaseControl, RequestControl, TakeControl,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_control::{
    ControlAxis, ControlAxisMapping,
};
use coxswain_keelson::proto::keelson::interfaces::vehicle_lifecycle::{ArmRequest, ArmResponse};
use coxswain_keelson::proto::keelson::{ControlOwnershipState, Holder, TimestampedFloat};
use coxswain_keelson::rpc::{Caller, caller_attachment};
use coxswain_keelson::wall_to_proto;
use coxswain_keelson_wire::command::{
    AxisInput, AxisStateWire, HolderWire, Malformed, OwnershipProcedure as P, OwnershipStateWire,
    arm_response, attachment_caller, control_axis_mapping, decode_arm, decode_mapping,
    decode_ownership, error_response, open_float, ownership_state,
};
use coxswain_keelson_wire::{WallTime, Writer};
use prost::Message;

const T: WallTime = WallTime {
    seconds: 1_766_145_600,
    nanos: 123_456_789,
};
const T2: WallTime = WallTime {
    seconds: 1_766_145_601,
    nanos: 5,
};

fn proto_ts(t: WallTime) -> prost_types::Timestamp {
    wall_to_proto(UNIX_EPOCH + Duration::new(t.seconds as u64, t.nanos as u32))
}

fn encoded(
    f: impl FnOnce(&mut Writer<'_>) -> Result<(), coxswain_keelson_wire::Overflow>,
) -> Vec<u8> {
    let mut buf = [0u8; 1024];
    let mut w = Writer::new(&mut buf);
    f(&mut w).unwrap();
    w.as_bytes().to_vec()
}

fn axis(subject: &str, source: &str, unipolar: bool, invert: bool) -> ControlAxis {
    ControlAxis {
        entity_id: String::new(),
        subject: subject.into(),
        source_id: source.into(),
        unipolar,
        invert,
    }
}

fn mapping() -> ControlAxisMapping {
    ControlAxisMapping {
        axes: HashMap::from([
            (
                "throttle".to_string(),
                axis("thrust_percent", "station/helm", true, false),
            ),
            (
                "steering".to_string(),
                ControlAxis {
                    entity_id: "other-vessel".into(),
                    ..axis("rudder_percent", "station/helm", false, true)
                },
            ),
        ]),
        min_interval_s: 0.05,
        max_axis_age_s: 0.0,
    }
}

/// The decoded mapping, as the prost one it came from.
fn back(m: &coxswain_keelson_wire::command::MappingWire<'_>) -> ControlAxisMapping {
    ControlAxisMapping {
        axes: m
            .axes()
            .iter()
            .map(|a| {
                (
                    a.name.to_string(),
                    ControlAxis {
                        entity_id: a.entity_id.into(),
                        subject: a.subject.into(),
                        source_id: a.source_id.into(),
                        unipolar: a.unipolar,
                        invert: a.invert,
                    },
                )
            })
            .collect(),
        min_interval_s: m.min_interval_s,
        max_axis_age_s: m.max_axis_age_s,
    }
}

#[test]
fn ownership_calls_decode_as_sent() {
    let request = RequestControl {
        request_id: "17-1".into(),
        group: "motion".into(),
        mapping: Some(mapping()),
        timeout_s: 12.5,
    }
    .encode_to_vec();
    let c = decode_ownership(P::Request, &request).unwrap();
    assert_eq!((c.request_id, c.group), ("17-1", "motion"));
    assert_eq!(back(&c.mapping), mapping());

    let take = TakeControl {
        request_id: "17-2".into(),
        group: "motion".into(),
        to: "hil-bench-01/station".into(),
        mapping: Some(mapping()),
        reason: "drill".into(),
    }
    .encode_to_vec();
    let c = decode_ownership(P::Take, &take).unwrap();
    assert_eq!((c.request_id, c.to), ("17-2", "hil-bench-01/station"));
    assert_eq!(back(&c.mapping), mapping());

    let release = ReleaseControl {
        request_id: "17-3".into(),
        group: "motion".into(),
        to: "x/y".into(),
    }
    .encode_to_vec();
    let c = decode_ownership(P::Release, &release).unwrap();
    assert_eq!((c.request_id, c.to), ("17-3", "x/y"));
    assert!(c.mapping.is_empty());

    let decline = DeclineRequest {
        request_id: "17-4".into(),
        group: "motion".into(),
        pending_request_id: "9".into(),
        reason: "no".into(),
    }
    .encode_to_vec();
    assert_eq!(
        decode_ownership(P::Decline, &decline)
            .unwrap()
            .pending_request_id,
        "9"
    );
    let cancel = CancelRequest {
        request_id: "17-5".into(),
        group: "motion".into(),
        pending_request_id: "8".into(),
    }
    .encode_to_vec();
    assert_eq!(
        decode_ownership(P::Cancel, &cancel)
            .unwrap()
            .pending_request_id,
        "8"
    );
    let allow = AllowTakeover {
        request_id: "17-6".into(),
        group: "motion".into(),
        allowed: true,
    }
    .encode_to_vec();
    assert_eq!(
        decode_ownership(P::AllowTakeover, &allow)
            .unwrap()
            .request_id,
        "17-6"
    );

    // An empty message is every field at its default, as for prost.
    assert_eq!(decode_ownership(P::Request, &[]).unwrap().request_id, "");
    // Cut short, or a string that is not UTF-8: malformed, as for prost.
    assert_eq!(
        decode_ownership(P::Request, &request[..request.len() - 3]),
        Err(Malformed)
    );
    assert!(RequestControl::decode(&[0x0a, 0x01, 0xff][..]).is_err());
    assert_eq!(
        decode_ownership(P::Request, &[0x0a, 0x01, 0xff]),
        Err(Malformed)
    );
}

#[test]
fn mappings_and_arming_decode_as_sent() {
    let m = mapping().encode_to_vec();
    assert_eq!(back(&decode_mapping(&m).unwrap()), mapping());
    assert!(decode_mapping(&[]).unwrap().is_empty());
    for arm in [true, false] {
        let b = ArmRequest {
            timestamp: Some(proto_ts(T)),
            arm,
        }
        .encode_to_vec();
        assert_eq!(decode_arm(&b), Ok(arm));
    }
}

#[test]
fn a_stream_sample_opens_to_its_value() {
    for value in [0.0f32, 42.5, -100.0] {
        let sealed = kcore::Envelope {
            enclosed_at: Some(proto_ts(T)),
            payload: TimestampedFloat {
                timestamp: Some(proto_ts(T)),
                value,
            }
            .encode_to_vec(),
        }
        .encode_to_vec();
        assert_eq!(open_float(&sealed), Ok(value));
    }
}

#[test]
fn the_caller_comes_out_of_the_attachment() {
    let caller = Caller::parse("hil-bench-01/station/helm").unwrap();
    for operator in [None, Some("alice")] {
        let a = caller_attachment(&caller, operator).to_bytes().to_vec();
        assert_eq!(attachment_caller(&a), Some(caller.as_str()));
    }
    assert_eq!(attachment_caller(&[]), None);
    assert_eq!(attachment_caller(&[0x01, 0x10]), None);
}

#[test]
fn replies_match_the_hosted_encoding() {
    let error = ErrorResponse {
        error_description: "request: caller is not declared".into(),
        code: 5,
    }
    .encode_to_vec();
    assert_eq!(
        encoded(|w| error_response(w, 5, "request: caller is not declared")),
        error
    );

    for (result, detail) in [(1, ""), (2, "estimator not ready")] {
        let reference = ArmResponse {
            result,
            detail: detail.into(),
            ..Default::default()
        }
        .encode_to_vec();
        assert_eq!(encoded(|w| arm_response(w, result, detail)), reference);
    }

    // One axis only: prost writes a map in HashMap order.
    let one = ControlAxisMapping {
        axes: HashMap::from([(
            "throttle".to_string(),
            axis("thrust_percent", "station/helm", true, false),
        )]),
        min_interval_s: 0.1,
        max_axis_age_s: 0.0,
    };
    let bytes = one.encode_to_vec();
    let decoded = decode_mapping(&bytes).unwrap();
    assert_eq!(encoded(|w| control_axis_mapping(w, &decoded)), bytes);
}

#[test]
fn ownership_state_matches_the_hosted_encoding() {
    let key = "hil/@v0/hil-bench-01/pubsub/thrust_percent/station/helm";
    for owner in [None, Some(("hil-bench-01/station/helm", "alice"))] {
        let reference = ControlOwnershipState {
            group: "motion".into(),
            owner: owner.map(|(caller, operator)| Holder {
                caller: caller.into(),
                operator: operator.into(),
                ..Default::default()
            }),
            since: Some(proto_ts(T)),
            takeover_allowed: false,
            pending: None,
            axes: vec![
                AxisState {
                    name: "steering".into(),
                    source_key: String::new(),
                    input: Input::None as i32,
                    input_since: Some(proto_ts(T)),
                    on_stale: OnStale::Neutral as i32,
                },
                AxisState {
                    name: "throttle".into(),
                    source_key: key.into(),
                    input: Input::Live as i32,
                    input_since: Some(proto_ts(T2)),
                    on_stale: OnStale::Neutral as i32,
                },
            ],
            fallback_owner: None,
            fallback_after_s: 1.0,
        }
        .encode_to_vec();
        let state = OwnershipStateWire {
            owner: owner.map(|(caller, operator)| HolderWire { caller, operator }),
            since: T,
            axes: [
                AxisStateWire {
                    name: "steering",
                    source_key: "",
                    input: AxisInput::None,
                    input_since: T,
                },
                AxisStateWire {
                    name: "throttle",
                    source_key: key,
                    input: AxisInput::Live,
                    input_since: T2,
                },
            ],
            fallback_after_s: 1.0,
        };
        assert_eq!(encoded(|w| ownership_state(w, &state)), reference);
    }
}
