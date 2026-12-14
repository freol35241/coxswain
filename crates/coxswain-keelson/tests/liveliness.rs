//! Keelson 0.6 §5 liveliness on one isolated session, no router: the vessel
//! advertises its producer, every subject it can publish and every interface
//! it serves; a station's token is how the vessel knows it is there.

use std::time::Duration;

use coxswain_keelson::rpc::Caller;
use coxswain_keelson::{CommandServer, Presence, StationClient, TelemetryPublisher};
use zenoh::Wait;

const BASE_PATH: &str = "cox_test";
const ENTITY: &str = "liveliness";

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

/// Every live token key on the entity, from a liveliness query.
fn live_tokens(session: &zenoh::Session) -> Vec<String> {
    let replies = session
        .liveliness()
        .get(format!("{BASE_PATH}/@v0/{ENTITY}/**"))
        .timeout(Duration::from_secs(2))
        .wait()
        .unwrap();
    let mut keys = Vec::new();
    while let Ok(reply) = replies.recv() {
        if let Ok(sample) = reply.result() {
            keys.push(sample.key_expr().as_str().to_string());
        }
    }
    keys.sort();
    keys
}

#[test]
fn vessel_advertises_per_keelson_0_6() {
    let session = isolated_session();
    let _telemetry = TelemetryPublisher::new(&session, BASE_PATH, ENTITY).unwrap();
    let _command = CommandServer::new(&session, BASE_PATH, ENTITY).unwrap();
    let prefix = format!("{BASE_PATH}/@v0/{ENTITY}");

    let tokens = live_tokens(&session);
    assert!(
        tokens.contains(&format!("{prefix}/*/coxswain")),
        "{tokens:?}"
    );
    for subject in ["location_fix", "entity_health", "conn_state", "manifest"] {
        let key = format!("{prefix}/pubsub/{subject}/coxswain");
        assert!(tokens.contains(&key), "missing {key} in {tokens:?}");
    }
    for interface in [
        "emergency_stop",
        "control_ownership",
        "vehicle_control",
        "vehicle_lifecycle",
        "vehicle_mission",
        "vehicle_navigation",
    ] {
        let key = format!("{prefix}/@rpc/{interface}/v1/*/coxswain");
        let replies = session
            .liveliness()
            .get(&key)
            .timeout(Duration::from_secs(2))
            .wait()
            .unwrap();
        assert!(replies.recv().is_ok(), "missing {key}");
    }
}

/// A station is present under its own token, or one for a shorter producer,
/// until its session goes.
#[test]
fn presence_follows_the_stations_token() {
    let vessel = isolated_session();
    let caller = |c: &str| Caller::parse(c).unwrap();
    let (two, other) = (caller("roc/console/2"), caller("roc/other"));
    let presence = Presence::watch(&vessel, BASE_PATH, &[two.clone(), other.clone()]).unwrap();
    let wait = |live: bool, who: &Caller| {
        for _ in 0..100 {
            if presence.is_live(who) == live {
                return;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        panic!("{} never {live}", who.as_str());
    };
    assert!(!presence.is_live(&two));
    for producer in ["roc/console/2", "roc/console"] {
        let client =
            StationClient::new(vessel.clone(), BASE_PATH, ENTITY, caller(producer)).unwrap();
        wait(true, &two);
        assert!(!presence.is_live(&other));
        drop(client);
        wait(false, &two);
    }
    // One already there when the vessel starts watching.
    let _client = StationClient::new(vessel.clone(), BASE_PATH, ENTITY, two.clone()).unwrap();
    let late = Presence::watch(&vessel, BASE_PATH, std::slice::from_ref(&two)).unwrap();
    for _ in 0..100 {
        if late.is_live(&two) {
            return;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    panic!("history not seen");
}

/// Stations are other processes: two with one token are present until both
/// have gone, and one that comes back is present again.
#[test]
fn presence_across_sessions() {
    let port = std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let endpoint = format!("[\"tcp/127.0.0.1:{port}\"]");
    let open = |key: &str| {
        let mut config = zenoh::Config::default();
        for off in ["scouting/multicast/enabled", "scouting/gossip/enabled"] {
            config.insert_json5(off, "false").unwrap();
        }
        // Nothing but the link named here: a peer otherwise listens on a port
        // of its own.
        config.insert_json5("listen/endpoints", "[]").unwrap();
        config.insert_json5(key, &endpoint).unwrap();
        zenoh::open(config).wait().unwrap()
    };
    let vessel = open("listen/endpoints");
    let caller = Caller::parse("roc/console").unwrap();
    let presence = Presence::watch(&vessel, BASE_PATH, std::slice::from_ref(&caller)).unwrap();
    let wait = |live: bool| {
        for _ in 0..200 {
            if presence.is_live(&caller) == live {
                return;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        panic!("never {live}");
    };
    let station = || {
        let session = open("connect/endpoints");
        let client =
            StationClient::new(session.clone(), BASE_PATH, ENTITY, caller.clone()).unwrap();
        (session, client)
    };
    assert!(!presence.is_live(&caller));
    let first = station();
    wait(true);
    let second = station();
    // Long enough for the second token to have arrived.
    std::thread::sleep(Duration::from_millis(500));
    first.0.close().wait().unwrap();
    std::thread::sleep(Duration::from_millis(500));
    assert!(presence.is_live(&caller), "one of two left");
    second.0.close().wait().unwrap();
    wait(false);
    let _third = station();
    wait(true);
}
