//! A crashed conn node's last words (D-046) on the real NUCLEO-H753ZI.
//!
//! The board, commissioned with the example manifest, crashes on purpose
//! at a tick: a panic, or a write to reserved memory (a hard fault). The
//! crash spins until the watchdog resets it, as on a vessel with no probe
//! attached (probe-rs catches neither the reset nor the fault here). The
//! next boot, safe after the watchdog, publishes what the crash was as a
//! fatal `log_message`, read with the hosted Observer, and says it once.
//!
//! Opt-in like h753_keelson: `COXSWAIN_H753_PROBE=1` and
//! `COXSWAIN_H753_ETH=1`, and zenohd on PATH. Rewrites program flash and
//! both manifest banks.

mod common;
use common::{
    BANK_A, BANK_B, BENCH_ZENOH_ENDPOINT as ENDPOINT, Content, EXAMPLE, Zenohd, blob,
    build_h753_bench_bin, require_h753_eth, run_on_h753_with, scratch_dir, write_bank,
};

use std::sync::Mutex;
use std::sync::mpsc::Receiver;
use std::time::Duration;

use coxswain_keelson::proto::foxglove::log::Level;
use coxswain_keelson::{LogUpdate, Observer};

const TIMEOUT: Duration = Duration::from_secs(90);
const CRASH_AT_TICK: u32 = 40;
/// Enough after the crash for the second boot to connect and publish.
const EXIT_AFTER_TICKS: u32 = 100;

/// Crashes the board with `hook` and returns the second boot's lines, up
/// to and including the fatal one, and the run's raw output.
fn crash(test: &str, hook: &str) -> (Vec<LogUpdate>, String) {
    // One board: the tests here take turns.
    static BOARD: Mutex<()> = Mutex::new(());
    let _board = BOARD.lock().unwrap_or_else(|e| e.into_inner());
    let blob = blob(EXAMPLE);
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    let dir = scratch_dir(test);
    write_bank(&dir, "bank_a.bin", BANK_A, &Content::Blob(blob));
    write_bank(&dir, "bank_b.bin", BANK_B, &Content::Erased);
    let elf = build_h753_bench_bin(
        "conn",
        &[
            (
                "COXSWAIN_CONN_EXIT_AFTER_TICKS",
                &EXIT_AFTER_TICKS.to_string(),
            ),
            (hook, &CRASH_AT_TICK.to_string()),
        ],
    );

    let (_zenohd, client) = Zenohd::start(ENDPOINT);
    let mut observer = Observer::new(
        client,
        manifest.keelson.base_path.as_str(),
        manifest.vessel_id.as_str(),
    );
    let logs = observer.subscribe_logs().unwrap();

    let board_run = std::thread::spawn(move || {
        run_on_h753_with(&elf, &["--no-catch-reset", "--no-catch-hardfault"])
    });
    let lines = second_boot(&logs);
    let (status, raw) = board_run.join().unwrap();
    assert!(
        status.success(),
        "conn exited with {status:?}; raw output:\n{raw}"
    );
    (lines, raw)
}

/// From the boot after the watchdog's to its first fatal line. A stale
/// record from before this run could make the first boot say something
/// fatal too; only the second counts.
fn second_boot(logs: &Receiver<LogUpdate>) -> Vec<LogUpdate> {
    let mut seen = Vec::new();
    let mut lines: Option<Vec<LogUpdate>> = None;
    loop {
        let line = logs
            .recv_timeout(TIMEOUT)
            .unwrap_or_else(|_| panic!("no fatal line after a watchdog reset; got {seen:#?}"));
        seen.push(line.clone());
        if line.message.starts_with("boot: reset iwdg") {
            lines = Some(Vec::new());
        }
        if let Some(lines) = lines.as_mut() {
            lines.push(line.clone());
            if line.level == Level::Fatal {
                return lines.clone();
            }
        }
    }
}

fn check(test: &str, lines: &[LogUpdate], raw: &str, what: impl Fn(&str) -> bool) {
    let boot = &lines[0];
    assert_eq!(boot.level, Level::Warning, "{boot:?}");
    assert!(
        boot.message.ends_with("mode safe reason=watchdog-reset"),
        "{boot:?}"
    );
    let fatal = lines.last().unwrap();
    assert_eq!(
        lines.len(),
        2,
        "the fatal line follows the boot's: {lines:#?}"
    );
    assert_eq!(fatal.name, "coxswain-conn-h753");
    let (uptime, words) = fatal
        .message
        .strip_prefix("previous boot crashed at ")
        .and_then(|rest| rest.split_once(" s uptime: "))
        .unwrap_or_else(|| panic!("{fatal:?}"));
    let uptime: f64 = uptime.parse().unwrap();
    eprintln!("{test}: {}", fatal.message);
    // Tick 40 is 4 s after the loop starts, which is after boot.
    assert!((4.0..6.0).contains(&uptime), "{fatal:?}");
    assert!(what(words), "{fatal:?}");
    assert!(
        raw.contains("RESET cause=iwdg") && raw.contains("LASTWORDS ") && raw.contains("DONE"),
        "raw output:\n{raw}"
    );
    // A boot takes the record as it says it: once per crash. (A first
    // boot cannot find one: the boot after any crash took it, and noise
    // after a power-on fails the checksum.)
    assert_eq!(raw.matches("LASTWORDS ").count(), 1, "raw output:\n{raw}");
}

#[test]
fn a_panic_is_published_on_the_next_boot() {
    let Some(()) = require_h753_eth("h753_last_words") else {
        return;
    };
    let (lines, raw) = crash("h753_last_words_panic", "COXSWAIN_CONN_PANIC_AT_TICK");
    check("h753_last_words", &lines, &raw, |words| {
        words.starts_with("panicked at ")
            && words.contains("src/bin/conn.rs:")
            && words.ends_with(&format!(": bench panic at tick {CRASH_AT_TICK}"))
    });
}

#[test]
fn a_hard_fault_is_published_on_the_next_boot() {
    let Some(()) = require_h753_eth("h753_last_words") else {
        return;
    };
    let (lines, raw) = crash("h753_last_words_fault", "COXSWAIN_CONN_FAULT_AT_TICK");
    check("h753_last_words", &lines, &raw, |words| {
        let Some(rest) = words.strip_prefix("hard fault at pc 0x") else {
            return false;
        };
        // In the firmware's flash.
        u32::from_str_radix(&rest[..8], 16).is_ok_and(|pc| (0x0800_0000..0x0810_0000).contains(&pc))
    });
}
