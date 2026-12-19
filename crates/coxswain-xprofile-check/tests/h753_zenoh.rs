//! zenoh on the real NUCLEO-H753ZI, pure Rust on both ends: zenoh-nostd on
//! the board, the zenoh crate here.
//!
//! Runs crates/coxswain-conn-h753's zenoh_check, which connects over TCP to
//! a peer this test opens on the host's bench address, publishes `HELLO n`
//! on `coxswain/bench/hello` once a second, and exits when it receives
//! `ACK` on `coxswain/bench/ack`. No router: the board's one link goes
//! straight to this peer.
//!
//! Opt-in like h753_net: `COXSWAIN_H753_PROBE=1` and `COXSWAIN_H753_ETH=1`.

mod common;
use common::{build_h753_bin, require_h753, run_on_h753};

use std::time::Duration;
use zenoh::Wait;

/// zenoh_check's `ENDPOINT`.
const LISTEN: &str = "tcp/10.10.20.1:7447";
const FIRST_HELLO_TIMEOUT: Duration = Duration::from_secs(90);

#[test]
fn zenoh_pub_sub_with_nucleo_h753() {
    let Some(()) = require_h753("h753_zenoh") else {
        return;
    };
    if std::env::var_os("COXSWAIN_H753_ETH").is_none() {
        eprintln!(
            "h753_zenoh: skipping; set COXSWAIN_H753_ETH=1 with the board's Ethernet cabled to a \
             host port that has 10.10.20.1/24."
        );
        return;
    }

    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\"".to_string()),
        ("scouting/multicast/enabled", "false".to_string()),
        ("scouting/gossip/enabled", "false".to_string()),
        ("listen/endpoints", format!("[\"{LISTEN}\"]")),
    ] {
        config.insert_json5(key, &value).unwrap();
    }
    let session = zenoh::open(config)
        .wait()
        .expect("open the host zenoh peer");
    let hellos = session
        .declare_subscriber("coxswain/bench/hello")
        .wait()
        .unwrap();

    let elf = build_h753_bin("zenoh_check");
    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    let sample = hellos
        .recv_timeout(FIRST_HELLO_TIMEOUT)
        .expect("subscriber closed")
        .expect("no HELLO from the board");
    let payload = sample.payload().to_bytes();
    assert!(
        payload.starts_with(b"HELLO "),
        "unexpected payload {:?}",
        String::from_utf8_lossy(&payload)
    );
    session.put("coxswain/bench/ack", "ACK").wait().unwrap();

    let (status, raw) = board_run.join().unwrap();
    assert!(
        status.success(),
        "zenoh_check exited with {status:?}; raw output:\n{raw}"
    );
    let lines: Vec<&str> = raw
        .lines()
        .map(str::trim)
        .filter(|l| {
            ["NET ", "SESSION ", "DECLARED ", "ACK ", "DONE", "FAIL"]
                .iter()
                .any(|p| l.starts_with(p))
        })
        .collect();
    assert_eq!(lines.len(), 5, "raw output:\n{raw}");
    assert_eq!(
        lines[..3],
        [
            "NET addr=10.10.20.2/24",
            "SESSION open endpoint=tcp/10.10.20.1:7447",
            "DECLARED pub=coxswain/bench/hello sub=coxswain/bench/ack",
        ],
        "raw output:\n{raw}"
    );
    assert!(lines[3].starts_with("ACK after="), "raw output:\n{raw}");
    assert_eq!(lines[4], "DONE", "raw output:\n{raw}");
}
