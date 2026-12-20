//! The conn node's zenoh uplink on the real NUCLEO-H753ZI, and the rule
//! that it never holds up the control loop (crates/coxswain-conn-h753's
//! `conn`, D-043).
//!
//! zenohd runs on the host's end of the bench link, and this test
//! subscribes to the board's Keelson `conn_state` through it. Mid-run the router is
//! killed and, a few seconds later, restarted: the board must notice, keep
//! ticking throughout, reconnect, and resume publishing. Checked on the
//! board's side: every report tick present, the worst tick lateness small,
//! the uplink up, down, and up again.
//!
//! Opt-in like h753_net: `COXSWAIN_H753_PROBE=1` and `COXSWAIN_H753_ETH=1`,
//! and zenohd on PATH. Rewrites program flash and both manifest banks.

mod common;
use common::{
    BANK_A, BANK_B, BENCH_ZENOH_ENDPOINT as ENDPOINT, Content, EXAMPLE, Zenohd, blob,
    build_h753_bench_bin, require_h753_eth, run_on_h753, scratch_dir, write_bank,
};

use std::time::{Duration, Instant};

use coxswain_keelson::keys::{self, COXSWAIN, subject};
use coxswain_keelson::proto::core as kcore;
use prost::Message;
use zenoh::Wait;
/// 40 s of ticks: enough for flashing to finish, one outage, and the
/// reconnect, with the board still running when the test is done with it.
const EXIT_AFTER_TICKS: u32 = 400;
const REPORT_EVERY: u32 = 10;
const FIRST_STATUS_TIMEOUT: Duration = Duration::from_secs(60);
const OUTAGE: Duration = Duration::from_secs(3);
/// The board's backoff tops out at 2 s, and a reconnect takes well under
/// a second on the bench.
const RECONNECT_TIMEOUT: Duration = Duration::from_secs(10);
/// A tick that starts this late has been held up by something.
const TICK_LATE_MAX_US: u64 = 1_000;

/// The next `conn_state`'s envelope stamp, in seconds. Unsynced on the
/// bench (D-044), so it is the board's uptime: later samples, later stamps.
fn next_stamp(
    sub: &zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>,
    timeout: Duration,
    what: &str,
) -> i64 {
    let sample = sub
        .recv_timeout(timeout)
        .expect("subscriber closed")
        .unwrap_or_else(|| panic!("no conn_state from the board {what}"));
    kcore::Envelope::decode(sample.payload().to_bytes().as_ref())
        .ok()
        .and_then(|e| e.enclosed_at)
        .unwrap_or_else(|| panic!("conn_state {what} is not a stamped envelope"))
        .seconds
}

#[test]
fn uplink_survives_a_router_restart_without_delaying_ticks() {
    let Some(()) = require_h753_eth("h753_uplink") else {
        return;
    };

    let dir = scratch_dir("h753_uplink");
    write_bank(&dir, "bank_a.bin", BANK_A, &Content::Blob(blob(EXAMPLE)));
    write_bank(&dir, "bank_b.bin", BANK_B, &Content::Erased);
    let elf = build_h753_bench_bin(
        "conn",
        &[(
            "COXSWAIN_CONN_EXIT_AFTER_TICKS",
            &EXIT_AFTER_TICKS.to_string(),
        )],
    );

    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    let key = keys::pubsub_key(
        manifest.keelson.base_path.as_str(),
        manifest.vessel_id.as_str(),
        subject::CONN_STATE,
        COXSWAIN,
    );

    let (zenohd, client) = Zenohd::start(ENDPOINT);
    let sub = client.declare_subscriber(&key).wait().unwrap();
    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    let before = next_stamp(&sub, FIRST_STATUS_TIMEOUT, "before the outage");

    drop(sub);
    let _ = client.close().wait();
    drop(zenohd);
    let outage_started = Instant::now();
    std::thread::sleep(OUTAGE);

    let (_zenohd, client) = Zenohd::start(ENDPOINT);
    let sub = client.declare_subscriber(&key).wait().unwrap();
    let after = next_stamp(&sub, RECONNECT_TIMEOUT, "after zenohd restarted");
    eprintln!(
        "h753_uplink: conn_state stamped {before} s before the outage, {after} s {:?} after it \
         began",
        outage_started.elapsed()
    );
    assert!(after > before, "stamp went from {before} s to {after} s");

    let (status, raw) = board_run.join().unwrap();
    assert!(
        status.success(),
        "conn exited with {status:?}; raw output:\n{raw}"
    );
    let lines: Vec<&str> = raw.lines().map(str::trim).collect();

    // The loop never stalled: every report tick, in order, none missing.
    let ticks: Vec<u32> = lines
        .iter()
        .filter_map(|l| l.strip_prefix("TICK "))
        .map(|rest| rest.split(' ').next().unwrap().parse().unwrap())
        .collect();
    let expected: Vec<u32> = (1..=EXIT_AFTER_TICKS / REPORT_EVERY)
        .map(|n| n * REPORT_EVERY)
        .collect();
    assert_eq!(ticks, expected, "raw output:\n{raw}");
    assert!(
        !lines.iter().any(|l| l.starts_with("RESET cause=iwdg")),
        "raw output:\n{raw}"
    );

    let late_us: u64 = lines
        .iter()
        .find_map(|l| l.strip_prefix("TIMING tick_late_max_us="))
        .unwrap_or_else(|| panic!("no TIMING line; raw output:\n{raw}"))
        .parse()
        .unwrap();
    assert!(
        late_us <= TICK_LATE_MAX_US,
        "a tick started {late_us} us late; raw output:\n{raw}"
    );

    let uplink: Vec<&str> = lines
        .iter()
        .copied()
        .filter(|l| l.starts_with("UPLINK "))
        .collect();
    assert!(
        uplink.len() >= 3
            && uplink[0] == format!("UPLINK up endpoint={ENDPOINT}")
            && uplink[1] == "UPLINK down"
            && uplink[2] == format!("UPLINK up endpoint={ENDPOINT}"),
        "uplink lines {uplink:?}; raw output:\n{raw}"
    );
    // DONE follows TIMING; probe-rs adds its own lines after both.
    let timing = lines.iter().position(|l| l.starts_with("TIMING ")).unwrap();
    assert_eq!(
        lines.get(timing + 1).copied(),
        Some("DONE"),
        "raw output:\n{raw}"
    );
}
