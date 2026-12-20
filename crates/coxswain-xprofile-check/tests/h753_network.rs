//! The conn node's network from the manifest (D-045) and its wall clock
//! from SNTP (D-044), on the real NUCLEO-H753ZI.
//!
//! The manifest gives the board an address the factory network does not
//! use (10.10.20.3), the bench router as `[keelson] connect`, and an SNTP
//! server: this test, on an unprivileged port of the host's end of the
//! link. What it checks: SNTP requests come from the manifest's address;
//! the board's `entity_health` reports its clock source as `ntp`, and its
//! envelopes are stamped with the host's time, not uptime.
//!
//! Opt-in like h753_net: `COXSWAIN_H753_PROBE=1` and `COXSWAIN_H753_ETH=1`,
//! and zenohd on PATH. Rewrites program flash and both manifest banks.

mod common;
use common::{
    BANK_A, BANK_B, BENCH_ZENOH_ENDPOINT as ENDPOINT, Content, EXAMPLE, Zenohd, blob,
    build_h753_bench_bin, require_h753_eth, run_on_h753, scratch_dir, write_bank,
};

use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use coxswain_keelson::keys::{self, COXSWAIN, subject};
use coxswain_keelson::proto::{core as kcore, keelson};
use prost::Message;
use zenoh::Wait;

const BOARD: Ipv4Addr = Ipv4Addr::new(10, 10, 20, 3);
const SNTP: &str = "10.10.20.1:12323";
const EXIT_AFTER_TICKS: u32 = 200;
const SYNCED_TIMEOUT: Duration = Duration::from_secs(60);
/// Bench link, same host: a stamp further off than this is not SNTP time.
const STAMP_TOLERANCE_S: f64 = 1.0;

fn manifest() -> String {
    format!(
        "{EXAMPLE}\n[keelson]\nconnect = \"{ENDPOINT}\"\n\n[conn_node.network]\n\
         address = \"{BOARD}/24\"\nntp = \"{SNTP}\"\n"
    )
}

const NTP_TO_UNIX_S: u64 = 2_208_988_800;

fn ntp_now() -> [u8; 8] {
    let now = SystemTime::now().duration_since(UNIX_EPOCH).unwrap();
    let secs = (now.as_secs() + NTP_TO_UNIX_S) as u32;
    let frac = ((u64::from(now.subsec_nanos()) << 32) / 1_000_000_000) as u32;
    let mut out = [0u8; 8];
    out[..4].copy_from_slice(&secs.to_be_bytes());
    out[4..].copy_from_slice(&frac.to_be_bytes());
    out
}

/// A stratum-2 SNTP server that answers every client request until the
/// test drops the returned stop flag's last holder, recording who asked.
fn sntp_server(socket: UdpSocket, peers: Arc<Mutex<Vec<SocketAddr>>>, stop: Arc<()>) {
    socket
        .set_read_timeout(Some(Duration::from_millis(200)))
        .unwrap();
    let mut buf = [0u8; 128];
    while Arc::strong_count(&stop) > 1 {
        let Ok((n, peer)) = socket.recv_from(&mut buf) else {
            continue;
        };
        if n < 48 || buf[0] & 0x07 != 3 {
            continue;
        }
        peers.lock().unwrap().push(peer);
        let received = ntp_now();
        let mut reply = [0u8; 48];
        reply[0] = 4 << 3 | 4; // LI 0, version 4, server
        reply[1] = 2;
        reply[24..32].copy_from_slice(&buf[40..48]); // originate = their transmit
        reply[32..40].copy_from_slice(&received);
        reply[40..48].copy_from_slice(&ntp_now());
        let _ = socket.send_to(&reply, peer);
    }
}

fn unix_now_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs_f64()
}

#[test]
fn network_and_sntp_from_the_manifest_on_nucleo_h753() {
    let Some(()) = require_h753_eth("h753_network") else {
        return;
    };

    let source = manifest();
    let blob = blob(&source);
    let compiled = coxswain_manifest::compile(&source).unwrap();
    let base = compiled.keelson.base_path.as_str().to_string();
    let entity = compiled.vessel_id.as_str().to_string();

    let dir = scratch_dir("h753_network");
    write_bank(&dir, "bank_a.bin", BANK_A, &Content::Blob(blob));
    write_bank(&dir, "bank_b.bin", BANK_B, &Content::Erased);
    let elf = build_h753_bench_bin(
        "conn",
        &[(
            "COXSWAIN_CONN_EXIT_AFTER_TICKS",
            &EXIT_AFTER_TICKS.to_string(),
        )],
    );

    let peers = Arc::new(Mutex::new(Vec::new()));
    let stop = Arc::new(());
    let socket = UdpSocket::bind(SNTP).expect("bind the bench SNTP port");
    let server = {
        let (peers, stop) = (peers.clone(), stop.clone());
        std::thread::spawn(move || sntp_server(socket, peers, stop))
    };

    let (_zenohd, client) = Zenohd::start(ENDPOINT);
    let sub = client
        .declare_subscriber(keys::pubsub_key(
            &base,
            &entity,
            subject::ENTITY_HEALTH,
            COXSWAIN,
        ))
        .wait()
        .unwrap();

    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    // The first samples may predate the first sync: wait for one that
    // says ntp, then check its stamp against this host's clock.
    let deadline = Instant::now() + SYNCED_TIMEOUT;
    let (stamp, sources) = loop {
        let left = deadline.saturating_duration_since(Instant::now());
        let sample = sub
            .recv_timeout(left)
            .expect("subscriber closed")
            .expect("no entity_health reporting an ntp clock");
        let received_at = unix_now_s();
        let envelope = kcore::Envelope::decode(sample.payload().to_bytes().as_ref()).unwrap();
        let health = keelson::EntityHealth::decode(envelope.payload.as_slice()).unwrap();
        let clock = health
            .sources
            .iter()
            .find(|s| s.name == "conn_node")
            .and_then(|s| s.subjects.iter().find(|s| s.name == "clock"))
            .and_then(|s| s.checks.first())
            .map(|c| c.detail.clone())
            .expect("conn_node/clock check");
        if clock == "ntp" {
            let at = envelope.enclosed_at.unwrap();
            let stamp = at.seconds as f64 + f64::from(at.nanos) * 1e-9;
            break (stamp - received_at, health.sources.len());
        }
        assert_eq!(clock, "unsynced", "before the first sync");
    };
    eprintln!("h753_network: board stamp minus host receive time {stamp:+.3} s");
    assert_eq!(sources, 3);
    // The stamp precedes delivery by the publish path's latency, never by
    // more than the tolerance, and never lies in the future by more.
    assert!(
        stamp.abs() < STAMP_TOLERANCE_S,
        "stamp off the host clock by {stamp:.3} s"
    );

    let (status, raw) = board_run.join().unwrap();
    drop(stop);
    server.join().unwrap();
    assert!(
        status.success(),
        "conn exited with {status:?}; raw output:\n{raw}"
    );
    assert!(
        raw.contains("NET address=10.10.20.3/24 source=manifest router=tcp/10.10.20.1:7447"),
        "raw output:\n{raw}"
    );
    assert!(raw.contains("CLOCK ntp synced"), "raw output:\n{raw}");
    // D-046: the first sync is an info line, the network one says where
    // its address came from.
    assert!(
        raw.contains("LOG info clock: synced by NTP")
            && raw
                .contains("LOG info network 10.10.20.3/24 (manifest), router tcp/10.10.20.1:7447"),
        "raw output:\n{raw}"
    );
    let peers = peers.lock().unwrap();
    assert!(!peers.is_empty());
    assert!(
        peers.iter().all(|p| p.ip() == BOARD),
        "SNTP requests from {peers:?}, not the manifest's address"
    );
}
