//! The conn node (TASKS Phase 8).
//!
//! Boot: read and clear the reset cause, select a manifest bank, decide the
//! mode, start the watchdog (`conn_node.watchdog_ms`, or the firmware
//! default without a manifest). Then, every 100 ms: estimator health and
//! state, supervisor tick, feed the watchdog.
//!
//! Safe mode (no valid manifest, or the last reset was the watchdog's)
//! never grants the conn to autonomy (D-013). With no manifest there is no
//! vessel config, so the supervisor does not run at all; what it should run
//! on there is an open decision.
//!
//! No sensor input and no outputs yet: the estimator never initializes,
//! and the supervisor sees no position. Lines, for coxswain-xprofile-check's
//! bench test:
//!
//! ```text
//! RESET cause=<name>
//! MANIFEST bank=<A|B> hash=<hex> vessel=<id> revision=<n>
//! MANIFEST none a=<reason> b=<reason>
//! MODE normal | MODE safe reason=<no-manifest|watchdog-reset>
//! WATCHDOG timeout_ms=<n>
//! TICK <n> conn=<unheld|held:id> arming=<disarmed|armed> level=<..> failsafe=<..>
//! TICK <n> supervisor=none          (no manifest)
//! ```
//!
//! Bench hooks, compiled in only when set at build time, so a production
//! build has none of them:
//! - `COXSWAIN_CONN_EXIT_AFTER_TICKS=<n>`: print `DONE` and exit after n
//!   ticks.
//! - `COXSWAIN_CONN_STALL_AT_TICK=<n>`: at tick n, print `STALL` and stop
//!   feeding the watchdog (not on a boot after a watchdog reset).
//!
//! With either set, the firmware also waits at boot for the probe to attach
//! to RTT, which a board without a probe would wait for forever.
#![no_std]
#![no_main]

use cortex_m_semihosting::debug;
use defmt::println;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker};
use {defmt_rtt as _, panic_probe as _};

use coxswain_conn_h753::boot::{self, hex, reason};
use coxswain_conn_h753::node::{self, Mode};
use coxswain_conn_h753::reset::{self, Cause};
use coxswain_conn_h753::{clocks, rtt, watchdog};
use coxswain_contract::{ArmingState, ConnState, HealthLevel, PowerStatus, Timestamp};
use coxswain_estimator::Estimator;
use coxswain_manifest::{Bank, CompiledManifest, Selection};
use coxswain_supervisor::{FailsafeCause, Supervisor};

const TICK: Duration = Duration::from_millis(100);
/// One status line a second.
const REPORT_EVERY: u32 = 10;

const EXIT_AFTER_TICKS: Option<u32> = parse(option_env!("COXSWAIN_CONN_EXIT_AFTER_TICKS"));
const STALL_AT_TICK: Option<u32> = parse(option_env!("COXSWAIN_CONN_STALL_AT_TICK"));
const BENCH: bool = EXIT_AFTER_TICKS.is_some() || STALL_AT_TICK.is_some();

/// A build-time decimal, or a build failure.
const fn parse(value: Option<&str>) -> Option<u32> {
    let Some(value) = value else {
        return None;
    };
    let bytes = value.as_bytes();
    assert!(!bytes.is_empty(), "bench hook set but empty");
    let mut n: u32 = 0;
    let mut i = 0;
    while i < bytes.len() {
        assert!(bytes[i].is_ascii_digit(), "bench hook must be a decimal");
        n = n * 10 + (bytes[i] - b'0') as u32;
        i += 1;
    }
    Some(n)
}

fn now() -> Timestamp {
    Timestamp::from_nanos(Instant::now().as_micros() * 1_000)
}

fn conn_name(conn: ConnState) -> (&'static str, u16) {
    match conn {
        ConnState::Unheld => ("unheld", 0),
        ConnState::Held(id) => ("held", id.0),
    }
}

fn failsafe_name(cause: Option<FailsafeCause>) -> &'static str {
    match cause {
        None => "none",
        Some(FailsafeCause::Stop) => "stop",
        Some(FailsafeCause::CriticalVoltage) => "critical-voltage",
        Some(FailsafeCause::PositionDegraded) => "position-degraded",
        Some(FailsafeCause::GeofenceBreach) => "geofence-breach",
        Some(FailsafeCause::ClaimantLost) => "claimant-lost",
    }
}

fn level_name(level: HealthLevel) -> &'static str {
    match level {
        HealthLevel::Nominal => "nominal",
        HealthLevel::Degraded => "degraded",
        HealthLevel::Fault => "fault",
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // First, so the flags describe this boot's reset and nothing else.
    let cause = reset::take_cause();
    let p = embassy_stm32::init(clocks());
    if BENCH {
        rtt::wait_for_host();
    }
    println!("RESET cause={=str}", cause.name());

    // The decode needs deep stack, and the manifest stays for the node's
    // life: a static slot (see boot::select).
    let manifest = cortex_m::singleton!(: Option<CompiledManifest> = None).unwrap();
    let selection = boot::select(manifest);
    match selection {
        Selection::Active { bank, hash, .. } => {
            let m = manifest
                .as_ref()
                .expect("select fills the manifest for an active bank");
            let hash = hex(&hash);
            println!(
                "MANIFEST bank={=str} hash={=str} vessel={=str} revision={=u32}",
                match bank {
                    Bank::A => "A",
                    Bank::B => "B",
                },
                core::str::from_utf8(&hash).unwrap(),
                m.vessel_id.as_str(),
                m.revision,
            );
        }
        Selection::SafeMode { a, b } => {
            println!("MANIFEST none a={=str} b={=str}", reason(a), reason(b));
        }
    }

    let mode = node::mode(cause, &selection);
    println!("MODE {=str}", mode.name());

    let timeout_ms = manifest
        .as_ref()
        .map_or(watchdog::DEFAULT_TIMEOUT_MS, |m| m.conn_node.watchdog_ms);
    let mut wdg = watchdog::start(p.IWDG1, timeout_ms);
    println!("WATCHDOG timeout_ms={=u32}", timeout_ms);

    // No manifest, no vessel config: nothing for the supervisor to run on.
    let mut services = manifest.as_ref().map(|m| {
        let cfg = node::vessel_config(m, mode);
        (Estimator::new(&cfg), Supervisor::new(&cfg))
    });

    let mut ticker = Ticker::every(TICK);
    let mut tick: u32 = 0;
    loop {
        ticker.next().await;
        tick += 1;
        let t = now();

        if let Some((estimator, supervisor)) = services.as_mut() {
            let health = estimator.health(t);
            let state = estimator.state(t);
            // No power sensing yet: a non-finite voltage is "no report",
            // which the supervisor treats as no power link.
            let power = PowerStatus {
                t,
                voltage_v: f64::NAN,
            };
            let directive = supervisor.tick(t, &health, state.as_ref(), &power);
            if mode != Mode::Normal {
                // Safe mode's promise, checked every tick.
                assert!(
                    !matches!(directive.conn, ConnState::Held(id) if id == coxswain_contract::AUTONOMY),
                    "safe mode granted the conn to autonomy"
                );
            }
            if tick.is_multiple_of(REPORT_EVERY) {
                let (conn, holder) = conn_name(directive.conn);
                println!(
                    "TICK {=u32} conn={=str}:{=u16} arming={=str} level={=str} failsafe={=str}",
                    tick,
                    conn,
                    holder,
                    match directive.arming {
                        ArmingState::Disarmed => "disarmed",
                        ArmingState::Armed => "armed",
                    },
                    level_name(health.level),
                    failsafe_name(directive.failsafe),
                );
            }
        } else if tick.is_multiple_of(REPORT_EVERY) {
            println!("TICK {=u32} supervisor=none", tick);
        }

        if STALL_AT_TICK == Some(tick) && cause != Cause::IndependentWatchdog {
            println!("STALL");
            loop {
                cortex_m::asm::nop();
            }
        }
        wdg.pet();

        if EXIT_AFTER_TICKS == Some(tick) {
            println!("DONE");
            debug::exit(debug::EXIT_SUCCESS);
        }
    }
}
