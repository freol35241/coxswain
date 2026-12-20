//! Actuator outputs from the conn node, hardware in the loop (TASKS Phase
//! 8, D-047): the board's `actuator_uart` bus rides the ST-LINK's virtual
//! COM port (USART3) to the bench host, where the simulated boat (tests/
//! common/hil.rs) reads its `$CXOUT` lines, drives the hull with them, and
//! answers with `$CXPWR` power reports, as the actuator MCU would.
//!
//! What it checks: a well-formed line per control tick, with no gap the
//! far end's 500 ms dead-man would trip on; the disarmed zero-demand
//! calibration on every channel; no lines once the control loop stops; and
//! the board taking the power reports without a power failsafe.
//!
//! The board cannot be armed over the network yet, so guidance never runs
//! here and the hull stays at rest: this checks the link, not the loop.
//!
//! Opt-in like h753_sensors: `COXSWAIN_H753_PROBE=1` and
//! `COXSWAIN_H753_ETH=1`. Rewrites program flash and both manifest banks.

mod common;
use common::{
    BANK_A, BANK_B, Content, blob, build_h753_bench_bin, require_h753_eth, run_on_h753,
    scratch_dir, write_bank,
};

use std::time::{Duration, Instant};

use common::hil;

const HIL: &str = include_str!("hil.toml");
const EXIT_AFTER_TICKS: u32 = 150;
/// The control tick, and the most a line may be late by before the far
/// end's dead-man (recommended 500 ms) comes into view.
const TICK: Duration = Duration::from_millis(100);
const MAX_GAP: Duration = Duration::from_millis(250);

#[test]
fn outputs_go_out_every_tick_and_power_reports_come_back() {
    let Some(()) = require_h753_eth("h753_outputs") else {
        return;
    };

    let manifest = coxswain_manifest::compile(HIL).unwrap();
    let dir = scratch_dir("h753_outputs");
    write_bank(&dir, "bank_a.bin", BANK_A, &Content::Blob(blob(HIL)));
    write_bank(&dir, "bank_b.bin", BANK_B, &Content::Erased);
    let elf = build_h753_bench_bin(
        "conn",
        &[(
            "COXSWAIN_CONN_EXIT_AFTER_TICKS",
            &EXIT_AFTER_TICKS.to_string(),
        )],
    );

    let plant = hil::start(&manifest, true);
    let (status, raw) = run_on_h753(&elf);
    let exited = Instant::now();
    // Long enough for any line still in flight, and for one that should
    // not be.
    std::thread::sleep(Duration::from_secs(1));
    let report = plant.stop();
    assert!(
        status.success(),
        "conn exited with {status:?}; raw output:\n{raw}"
    );

    // probe-rs returns once the board has halted; the ST-LINK may still
    // hand over what was on the wire, but nothing new.
    let after = report
        .lines
        .iter()
        .filter(|l| l.at > exited + TICK * 2)
        .count();
    assert_eq!(after, 0, "lines after the control loop stopped");

    assert!(
        report.bad_lines.len() <= 1,
        "malformed lines (one may be cut by the reset): {:#?}",
        report.bad_lines
    );
    // Disarmed: zero demand, rendered as each channel's calibrated centre.
    let zero = [1500u16, 1500];
    assert!(
        report.lines.iter().all(|l| l.us == zero),
        "a line other than {zero:?}: {:?}",
        report.lines.iter().find(|l| l.us != zero)
    );

    // One line a tick, from the first to the last.
    let (first, last) = (
        report.lines.first().expect("no $CXOUT lines").at,
        report.lines.last().unwrap().at,
    );
    let span = last - first;
    let rate = (report.lines.len() - 1) as f64 / span.as_secs_f64();
    let gap = report
        .lines
        .windows(2)
        .map(|w| w[1].at - w[0].at)
        .max()
        .unwrap();
    eprintln!(
        "h753_outputs: {} lines over {:.1} s ({rate:.2} Hz), longest gap {} ms; {} power reports sent",
        report.lines.len(),
        span.as_secs_f64(),
        gap.as_millis(),
        report.power_reports,
    );
    assert!(
        report.lines.len() as u32 > EXIT_AFTER_TICKS * 3 / 4,
        "{} lines for {EXIT_AFTER_TICKS} ticks",
        report.lines.len()
    );
    assert!((9.5..10.5).contains(&rate), "{rate:.2} lines a second");
    assert!(gap < MAX_GAP, "a {} ms gap between lines", gap.as_millis());

    assert!(
        raw.contains("LOG info bus sim_actuators: 2 channels out on usart3 at 115200 baud"),
        "raw output:\n{raw}"
    );
    let millivolts = (hil::VOLTAGE_V * 1000.0).round() as i32;
    assert!(
        raw.contains(&format!(
            "LOG info bus sim_actuators: first power report ({millivolts} mV)"
        )),
        "raw output:\n{raw}"
    );
    assert!(
        !raw.contains("power report rejected") && !raw.contains("usart3 write failed"),
        "raw output:\n{raw}"
    );
    // The sensors are up and the reports in bounds: no failsafe at the end.
    let last_tick = raw
        .lines()
        .rfind(|l| l.contains("TICK "))
        .expect("no TICK line");
    assert!(
        last_tick.contains("level=nominal failsafe=none"),
        "{last_tick}\nraw output:\n{raw}"
    );
    if let Some(timing) = raw.lines().find(|l| l.contains("TIMING ")) {
        eprintln!("h753_outputs: {}", timing.trim());
    }
}
