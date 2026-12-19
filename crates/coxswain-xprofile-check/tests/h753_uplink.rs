//! The conn node's zenoh uplink on the real NUCLEO-H753ZI, and the rule
//! that it never holds up the control loop (crates/coxswain-conn-h753's
//! `conn`, D-043).
//!
//! zenohd runs on the host's end of the bench link, and this test
//! subscribes to the board's status through it. Mid-run the router is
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
use zenoh::Wait;

/// conn's `STATUS_KEY`.
const STATUS_KEY: &str = "coxswain/h753/status";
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

/// The tick a status payload reports: `tick=<n> mode=..`.
fn status_tick(payload: &[u8]) -> u32 {
    let text = std::str::from_utf8(payload).expect("status is text");
    text.strip_prefix("tick=")
        .and_then(|rest| rest.split(' ').next())
        .and_then(|n| n.parse().ok())
        .unwrap_or_else(|| panic!("unexpected status {text:?}"))
}

fn next_status(
    sub: &zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>,
    timeout: Duration,
    what: &str,
) -> (u32, String) {
    let sample = sub
        .recv_timeout(timeout)
        .expect("subscriber closed")
        .unwrap_or_else(|| panic!("no status from the board {what}"));
    let payload = sample.payload().to_bytes();
    (
        status_tick(&payload),
        String::from_utf8_lossy(&payload).into_owned(),
    )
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

    let (zenohd, client) = Zenohd::start(ENDPOINT);
    let sub = client.declare_subscriber(STATUS_KEY).wait().unwrap();
    let board_run = std::thread::spawn(move || run_on_h753(&elf));

    let (before, first) = next_status(&sub, FIRST_STATUS_TIMEOUT, "before the outage");
    assert!(
        first.contains(" mode=normal conn="),
        "status without a supervisor: {first:?}"
    );

    drop(sub);
    let _ = client.close().wait();
    drop(zenohd);
    let outage_started = Instant::now();
    std::thread::sleep(OUTAGE);

    let (_zenohd, client) = Zenohd::start(ENDPOINT);
    let sub = client.declare_subscriber(STATUS_KEY).wait().unwrap();
    let (after, _) = next_status(&sub, RECONNECT_TIMEOUT, "after zenohd restarted");
    eprintln!(
        "h753_uplink: status tick {before} before the outage, {after} {:?} after it began",
        outage_started.elapsed()
    );
    assert!(after > before, "tick went from {before} to {after}");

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
