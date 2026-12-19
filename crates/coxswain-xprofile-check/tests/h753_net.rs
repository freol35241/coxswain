//! Ethernet on the real NUCLEO-H753ZI, over a cable to the host.
//!
//! Runs crates/coxswain-conn-h753's net_check, which brings the link up on
//! the static bench address and sends `HELLO n` over UDP once a second. The
//! test receives one, pings the board, and answers `ACK`, on which the
//! firmware exits. That covers both directions of UDP, ARP both ways, and
//! the stack answering ICMP on its own.
//!
//! Opt-in twice: `COXSWAIN_H753_PROBE=1` as for every board test (it
//! reflashes the board), and `COXSWAIN_H753_ETH=1` for a bench where the
//! board's Ethernet is cabled to a host port holding `HOST` below.

mod common;
use common::{build_h753_bin, require_h753, run_on_h753};

use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::process::Command;
use std::time::Duration;

/// crates/coxswain-conn-h753/src/lib.rs `net::HOST` and `net::BOARD`, and
/// net_check's `PORT`.
const HOST: Ipv4Addr = Ipv4Addr::new(10, 10, 20, 1);
const BOARD: Ipv4Addr = Ipv4Addr::new(10, 10, 20, 2);
const PORT: u16 = 47_800;

/// Long enough for the build-and-flash before the first HELLO; net_check
/// gives up on its own after 60 unanswered hellos.
const FIRST_HELLO_TIMEOUT: Duration = Duration::from_secs(90);

#[test]
fn udp_and_ping_over_ethernet_on_nucleo_h753() {
    let Some(()) = require_h753("h753_net") else {
        return;
    };
    if std::env::var_os("COXSWAIN_H753_ETH").is_none() {
        eprintln!(
            "h753_net: skipping; set COXSWAIN_H753_ETH=1 with the board's Ethernet cabled to a \
             host port that has {HOST}/24."
        );
        return;
    }
    let socket = UdpSocket::bind(SocketAddr::from((HOST, PORT)))
        .unwrap_or_else(|e| panic!("bind {HOST}:{PORT}: {e}; does a host port hold {HOST}/24?"));
    socket.set_read_timeout(Some(FIRST_HELLO_TIMEOUT)).unwrap();

    let elf = build_h753_bin("net_check");
    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    let mut buf = [0u8; 64];
    let (len, from) = socket.recv_from(&mut buf).expect("no HELLO from the board");
    assert!(
        buf[..len].starts_with(b"HELLO "),
        "unexpected datagram {:?} from {from}",
        String::from_utf8_lossy(&buf[..len])
    );
    assert_eq!(from, SocketAddr::from((BOARD, PORT)));

    let ping = Command::new("ping")
        .args(["-c", "3", "-W", "1", &BOARD.to_string()])
        .output()
        .expect("run ping");
    assert!(
        ping.status.success(),
        "the board did not answer ping:\n{}",
        String::from_utf8_lossy(&ping.stdout)
    );

    socket.send_to(b"ACK", from).unwrap();
    let (status, raw) = board_run.join().unwrap();
    assert!(
        status.success(),
        "net_check exited with {status:?}; raw output:\n{raw}"
    );

    // The firmware's own lines, without probe-rs's or embassy-net's.
    let lines: Vec<&str> = raw
        .lines()
        .map(str::trim)
        .filter(|l| {
            ["LINK ", "NET ", "ACK ", "DONE"]
                .iter()
                .any(|p| l.starts_with(p))
        })
        .collect();
    assert_eq!(lines.len(), 4, "raw output:\n{raw}");
    assert_eq!(
        lines[..2],
        ["LINK up", "NET addr=10.10.20.2/24"],
        "raw output:\n{raw}"
    );
    assert!(
        lines[2].starts_with("ACK from=10.10.20.1:47800 after="),
        "raw output:\n{raw}"
    );
    assert_eq!(lines[3], "DONE", "raw output:\n{raw}");
}
