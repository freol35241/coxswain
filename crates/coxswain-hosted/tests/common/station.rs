//! Commanding the vessel as a station, for the rig tests.
// Each rig uses a part of it.
#![allow(dead_code)]

use std::time::{Duration, Instant};

use coxswain_keelson::proto::keelson::interfaces::common::CommandResult;
use coxswain_keelson::rpc::{Caller, Code};
use coxswain_keelson::{Error, StationClient};

/// Generous for shared CI runners; each loop exits as soon as it can.
const PATIENCE: Duration = Duration::from_secs(30);

/// The station the rigs command from, claimant 7.
pub const CALLER: &str = "roc/console";

/// That station in a manifest, and streams as deep as guidance's own limits.
pub const STATION_TOML: &str = r#"
[[claimant]]
name      = "console"
id        = 7
priority  = 0
caller    = "roc/console"
may_reset = true

[helm]
max_surge_n = 200.0
max_yaw_nm  = 150.0
"#;

pub fn station(session: zenoh::Session, base_path: &str, vessel_id: &str) -> StationClient {
    StationClient::new(
        session,
        base_path,
        vessel_id,
        Caller::parse(CALLER).unwrap(),
    )
    .unwrap()
}

/// Retry a call while nobody answers (query routing still settling, vessel
/// still booting).
pub fn rpc<T>(what: &str, call: impl Fn() -> Result<T, Error>) -> Result<T, Error> {
    let deadline = Instant::now() + PATIENCE;
    loop {
        match call() {
            Err(Error::Timeout) => {
                assert!(Instant::now() < deadline, "{what}: nobody answers");
                std::thread::sleep(Duration::from_millis(200));
            }
            verdict => return verdict,
        }
    }
}

/// Own the conn, once the vessel has seen the station's token.
pub fn own(station: &StationClient) {
    let deadline = Instant::now() + PATIENCE;
    loop {
        match rpc("request", || station.request_control(None)) {
            Ok(state) => {
                assert_eq!(state.owner.expect("granted").caller, CALLER);
                return;
            }
            Err(Error::Refused {
                code: Code::InvalidState,
                why,
            }) if why.contains("token") => {}
            // An earlier try whose answer was lost.
            Err(Error::Refused { why, .. }) if why.contains("already the owner") => return,
            Err(e) => panic!("request: {e}"),
        }
        assert!(Instant::now() < deadline, "the token never arrived");
        std::thread::sleep(Duration::from_millis(100));
    }
}

pub fn try_arm(station: &StationClient) -> (CommandResult, String) {
    let response = rpc("arm", || station.arm(true)).expect("arm");
    (response.result(), response.detail)
}

/// Arm, once the estimator is ready.
pub fn arm(station: &StationClient) {
    let deadline = Instant::now() + PATIENCE;
    loop {
        match try_arm(station) {
            (CommandResult::Accepted, _) => return,
            (CommandResult::TemporarilyRejected, _) => {}
            other => panic!("arm refused: {other:?}"),
        }
        assert!(Instant::now() < deadline, "arm never succeeded");
        std::thread::sleep(Duration::from_millis(200));
    }
}
