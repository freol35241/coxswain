//! zenoh on the real NUCLEO-H753ZI, pure Rust on both ends: zenoh-nostd on
//! the board, the zenoh crate here.
//!
//! Runs crates/coxswain-conn-h753's zenoh_check, which connects over TCP to
//! `ENDPOINT`, publishes `HELLO n` on `coxswain/bench/hello` once a second,
//! and exits when it receives `ACK` on `coxswain/bench/ack`. Twice, with the
//! same firmware: first straight to a zenoh peer this test opens there, then
//! through a zenohd router listening there instead, with this test as a
//! client of it (the vessel's shape: several consumers, one router). One
//! test, so the two runs never share the board at once.
//!
//! Opt-in like h753_net: `COXSWAIN_H753_PROBE=1` and `COXSWAIN_H753_ETH=1`;
//! the router half needs zenohd on PATH (.devcontainer/postCreate.sh).

mod common;
use common::{build_h753_bin, require_h753, run_on_h753};

use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};
use zenoh::Wait;

/// zenoh_check's `ENDPOINT`.
const ENDPOINT: &str = "tcp/10.10.20.1:7447";
const FIRST_HELLO_TIMEOUT: Duration = Duration::from_secs(90);
const ROUTER_BRING_UP: Duration = Duration::from_secs(10);

fn config(pairs: &[(&str, String)]) -> zenoh::Config {
    let mut config = zenoh::Config::default();
    config
        .insert_json5("scouting/multicast/enabled", "false")
        .unwrap();
    config
        .insert_json5("scouting/gossip/enabled", "false")
        .unwrap();
    for (key, value) in pairs {
        config.insert_json5(key, value).unwrap();
    }
    config
}

/// Kills zenohd when the test ends, pass or fail.
struct Reaped(Child);
impl Drop for Reaped {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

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
    let elf = build_h753_bin("zenoh_check");

    // Peer to peer: the board's one link ends at this test's session.
    let peer = zenoh::open(config(&[
        ("mode", "\"peer\"".into()),
        ("listen/endpoints", format!("[\"{ENDPOINT}\"]")),
    ]))
    .wait()
    .expect("open the host zenoh peer");
    exchange(&peer, &elf, "peer");
    // The board's end of the link died with the firmware's exit, so close
    // times out waiting on it; what matters is that the listener is gone
    // before zenohd binds the same endpoint.
    let _ = peer.close().wait();

    // Through a router: the board and this test are both its clients.
    let mut zenohd = Command::new("zenohd")
        .args(["--listen", ENDPOINT, "--no-multicast-scouting"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .map(Reaped)
        .expect("zenohd on PATH (see .devcontainer/postCreate.sh)");
    let client_config = || {
        config(&[
            ("mode", "\"client\"".into()),
            ("connect/endpoints", format!("[\"{ENDPOINT}\"]")),
        ])
    };
    let deadline = Instant::now() + ROUTER_BRING_UP;
    let client = loop {
        match zenoh::open(client_config()).wait() {
            Ok(session) => break session,
            Err(e) => {
                assert!(Instant::now() < deadline, "zenohd never became ready: {e}");
                std::thread::sleep(Duration::from_millis(100));
            }
        }
    };
    exchange(&client, &elf, "router");
    // zenohd exits if it cannot bind ENDPOINT, as it would if the peer's
    // listener had outlived its close; alive now means the run above went
    // through it.
    assert!(
        zenohd.0.try_wait().unwrap().is_none(),
        "zenohd exited: the router run did not go through it"
    );
    let _ = client.close().wait();
}

/// One run of zenoh_check against `session`: wait for a HELLO, answer ACK,
/// and check the board's own account of it.
fn exchange(session: &zenoh::Session, elf: &Path, what: &str) {
    let hellos = session
        .declare_subscriber("coxswain/bench/hello")
        .wait()
        .unwrap();
    let elf = elf.to_path_buf();
    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    let sample = hellos
        .recv_timeout(FIRST_HELLO_TIMEOUT)
        .expect("subscriber closed")
        .unwrap_or_else(|| panic!("{what}: no HELLO from the board"));
    let payload = sample.payload().to_bytes();
    assert!(
        payload.starts_with(b"HELLO "),
        "{what}: unexpected payload {:?}",
        String::from_utf8_lossy(&payload)
    );
    session.put("coxswain/bench/ack", "ACK").wait().unwrap();

    let (status, raw) = board_run.join().unwrap();
    assert!(
        status.success(),
        "{what}: zenoh_check exited with {status:?}; raw output:\n{raw}"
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
    assert_eq!(lines.len(), 5, "{what}: raw output:\n{raw}");
    assert_eq!(
        lines[..3],
        [
            "NET addr=10.10.20.2/24",
            "SESSION open endpoint=tcp/10.10.20.1:7447",
            "DECLARED pub=coxswain/bench/hello sub=coxswain/bench/ack",
        ],
        "{what}: raw output:\n{raw}"
    );
    assert!(
        lines[3].starts_with("ACK after="),
        "{what}: raw output:\n{raw}"
    );
    assert_eq!(lines[4], "DONE", "{what}: raw output:\n{raw}");
}
