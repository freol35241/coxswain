//! The conn node (TASKS Phase 8).
//!
//! Boot: read and clear the reset cause, select a manifest bank, decide the
//! mode, bring the network up, start the watchdog (`conn_node.watchdog_ms`,
//! or the firmware default without a manifest). Then, every 100 ms:
//! estimator health and state, supervisor tick, feed the watchdog.
//!
//! Two priorities. The control loop runs on an interrupt executor, above
//! everything at thread level: the network stack and the zenoh uplink
//! (D-043) can be slow, dead or reconnecting without delaying a tick. The
//! loop hands the uplink its status through a `Signal`, which overwrites
//! and never waits. The board's address and router come from the manifest
//! (D-045), or are the factory ones. The uplink connects to the router
//! and, once a second, publishes Keelson telemetry as a hosted vessel does
//! (`entity_health`, `conn_state`, `manifest`, coxswain-keelson-wire),
//! stamped by the node's wall clock (D-044), set from the GNSS receiver's
//! RMC when it gives a valid one, else by an SNTP task when the manifest
//! names a server. On any failure the uplink
//! drops the session and reconnects with backoff. With no manifest there
//! is no vessel identity, so it publishes a text status instead.
//!
//! The node's log for the operator (D-046): short lines on Keelson's
//! `log_message` (boot, network, uplink, clock, conn changes), queued where
//! they happen and sent, stamped with when, once the uplink can; those
//! below the manifest's `keelson.log_level` are not queued. Every line is
//! also on RTT as `LOG <level> <text>`. A panic or a hard fault keeps its
//! last words in RAM that survives the watchdog reset it ends in, and the
//! next boot publishes them as a fatal line.
//!
//! Safe mode (no valid manifest, or the last reset was the watchdog's)
//! never grants the conn to autonomy (D-013). With no manifest there is no
//! vessel config, so the supervisor does not run at all; what it should run
//! on there is an open decision.
//!
//! Sensors: each `nmea0183_udp` bus in the manifest gets a task that
//! listens on its port, drops datagrams from anyone but its pinned
//! sender, runs the GNSS-over-0183 driver hosted runs (wired by the same
//! rules, coxswain-drivers' `manifest` feature) and queues what it
//! decodes, stamped on receipt, for the control loop to ingest at the
//! next tick. Other bus kinds are not wired yet, and say so at boot. The
//! uplink publishes the fused state with the status, as hosted's
//! `location_fix` and `heading_true_north_deg` under `coxswain/estimator`.
//! No outputs yet. Lines, for coxswain-xprofile-check's bench test:
//!
//! ```text
//! RESET cause=<name>
//! MANIFEST bank=<A|B> hash=<hex> vessel=<id> revision=<n>
//! MANIFEST none a=<reason> b=<reason>
//! MODE normal | MODE safe reason=<no-manifest|watchdog-reset>
//! WATCHDOG timeout_ms=<n>
//! TICK <n> conn=<unheld|held:id> arming=<disarmed|armed> level=<..> failsafe=<..>
//! TICK <n> supervisor=none          (no manifest)
//! UPLINK up endpoint=<endpoint>      (each time a session opens)
//! UPLINK down                        (each time one ends)
//! LOG <level> <text>                 (each log line, D-046)
//! LASTWORDS <text>                   (the previous boot's crash, once)
//! TIMING tick_late_max_us=<n>        (before DONE)
//! ```
//!
//! Bench hooks, compiled in only when set at build time, so a production
//! build has none of them:
//! - `COXSWAIN_CONN_EXIT_AFTER_TICKS=<n>`: print `DONE` and exit after n
//!   ticks.
//! - `COXSWAIN_CONN_STALL_AT_TICK=<n>`: at tick n, print `STALL` and stop
//!   feeding the watchdog (not on a boot after a watchdog reset).
//! - `COXSWAIN_CONN_PANIC_AT_TICK=<n>`: panic at tick n (not on a boot
//!   after a watchdog reset), for the last words.
//! - `COXSWAIN_CONN_FAULT_AT_TICK=<n>`: at tick n, write to the reserved
//!   addresses below DTCM, a hard fault (likewise).
//!
//! With either set, the firmware also waits at boot for the probe to attach
//! to RTT, which a board without a probe would wait for forever.
#![no_std]
#![no_main]

use core::cell::RefCell;
use core::fmt::Write as _;

use cortex_m_semihosting::debug;
use coxswain_keelson_wire::{
    self as keelson, ClockSource, ConnCause, ConnChange, ConnWatch, Level, LogQueue, Text,
    WallClock, sntp,
};
use defmt::println;
use defmt_rtt as _;
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_futures::select::{Either3, select, select3};
use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{ConfigV4, IpAddress, IpEndpoint, Ipv4Address, Runner, Stack, StackResources};
use embassy_stm32::interrupt::{self, InterruptExt, Priority};
use embassy_stm32::peripherals::IWDG1;
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker, Timer, with_deadline};
use zenoh_nostd::session::zenoh;
use zenoh_nostd::session::{Endpoint, Session};

use coxswain_conn_h753::boot::{self, hex, reason};
use coxswain_conn_h753::helm::{self, Helm};
use coxswain_conn_h753::node::{self, Mode};
use coxswain_conn_h753::reset::{self, Cause};
use coxswain_conn_h753::uplink::{Config, SessionSlot, TcpLinkManager};
use coxswain_conn_h753::{clocks, entropy, last_words, net, rtt, usart3, watchdog};
use coxswain_contract::{
    ArmingState, BoundedList, ConnState, EstimatorHealth, HealthLevel, MAX_EFFECTORS, Measurement,
    PowerStatus, Timestamp, VesselState,
};
use coxswain_core::Core;
use coxswain_drivers::actuator_serial::{ActuatorSerialDriver, PowerReportReader, PwmChannel};
use coxswain_drivers::gnss0183::{self, Gnss0183Driver, GnssTime};
use coxswain_drivers::manifest::{gnss0183_config, serial_channels};
use coxswain_drivers::output::{ActuatorSink, OutputBackend, OutputFrame};
use coxswain_manifest::{Bank, BusEntry, BusKind, CompiledManifest, LogLevel, Selection, SocketV4};
use coxswain_supervisor::{Directive, FailsafeCause};
use embassy_stm32::Peri;
use embassy_stm32::peripherals::{PD8, PD9, USART3};
use embassy_stm32::usart::{BufferedUartRx, BufferedUartTx};

const TICK: Duration = Duration::from_millis(100);
/// One status line a second, on RTT and on the uplink.
const REPORT_EVERY: u32 = 10;

/// SNTP (D-044): poll once a minute and a bit (the RFC 4330 minimum is
/// 15 s; once a minute keeps holdover far away), and retry sooner while
/// the server is not answering.
const SNTP_POLL: Duration = Duration::from_secs(64);
const SNTP_RETRY: Duration = Duration::from_secs(4);
const SNTP_TIMEOUT: Duration = Duration::from_secs(2);
/// With no manifest there is no vessel identity to publish Keelson under:
/// an uncommissioned board says only this text status, here.
const STATUS_KEY: &str = "coxswain/h753/status";
/// Room for the largest sealed message (entity_health, ~700 bytes).
const PAYLOAD_MAX: usize = 1536;
const BACKOFF_MIN: Duration = Duration::from_millis(250);
const BACKOFF_MAX: Duration = Duration::from_secs(2);

/// The control loop's executor: a spare interrupt (UART4 is unused on this
/// board), above thread mode, where main, the network and the uplink run.
static CONTROL: InterruptExecutor = InterruptExecutor::new();

#[embassy_stm32::pac::interrupt]
unsafe fn UART4() {
    // SAFETY: UART4 is reserved for CONTROL and nothing else enables it.
    unsafe { CONTROL.on_interrupt() }
}

/// The node's wall clock (D-044): set by the SNTP task, read by the uplink
/// to stamp telemetry. Never by the control loop.
static CLOCK: Mutex<CriticalSectionRawMutex, RefCell<WallClock>> =
    Mutex::new(RefCell::new(WallClock::new()));

/// Conn changes (D-038), from the control loop to the uplink. A queue, not
/// a `Signal`: every one is published, those during an outage once the
/// uplink is back, each stamped with when it happened.
static EVENTS: Channel<CriticalSectionRawMutex, Event, EVENT_QUEUE> = Channel::new();
const EVENT_QUEUE: usize = 16;

#[derive(Clone, Copy)]
struct Event {
    at: Timestamp,
    change: ConnChange,
}

/// The node's log (D-046), from anywhere to the uplink: nothing queued
/// until boot knows the manifest's level, and nothing at all without a
/// manifest, which leaves nowhere to send it. ~7 KB.
static LOG: Mutex<CriticalSectionRawMutex, RefCell<LogQueue<Timestamp, LOG_QUEUE>>> =
    Mutex::new(RefCell::new(LogQueue::new(None)));
const LOG_QUEUE: usize = 32;
/// Wakes the uplink for a queued line.
static LOG_READY: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// The process name on each line.
const LOG_NAME: &str = "coxswain-conn-h753";

/// Logs a line at a level: on RTT always, and queued for Keelson if the
/// level is enabled. Never waits: callable from the control loop.
macro_rules! log {
    ($level:ident, $($arg:tt)+) => {
        record(Level::$level, file!(), line!(), format_args!($($arg)+))
    };
}

fn record(level: Level, file: &'static str, line: u32, args: core::fmt::Arguments<'_>) {
    let text = Text::<{ keelson::LOG_TEXT_MAX }>::truncated(args);
    println!("LOG {=str} {=str}", level.name(), text.as_str());
    let at = now();
    let queued = LOG.lock(|q| {
        let mut q = q.borrow_mut();
        let queued = q.enabled(level);
        q.push(at, level, file, line, format_args!("{}", text.as_str()));
        queued
    });
    if queued {
        LOG_READY.signal(());
    }
}

/// Sensor measurements, from the bus tasks to the control loop, which
/// ingests them at the next tick. A full queue (the loop stalled) loses
/// the newest, counted in the log.
static MEASUREMENTS: Channel<CriticalSectionRawMutex, Measurement, MEASUREMENT_QUEUE> =
    Channel::new();
const MEASUREMENT_QUEUE: usize = 32;
/// How many `nmea0183_udp` buses the firmware can listen on.
const UDP_BUSES: usize = 2;
/// The largest datagram taken; an NMEA burst is a few hundred bytes.
const DATAGRAM_MAX: usize = 1024;

/// Each tick's per-effector physical outputs, from the control loop to the
/// actuator link, which renders and writes them. Latest wins: the line
/// rate is the far end's keepalive, so one per tick, never a backlog.
static OUTPUTS: Signal<CriticalSectionRawMutex, BoundedList<f64, MAX_EFFECTORS>> = Signal::new();
/// The latest power report from the actuator link, for the next tick.
static POWER: Signal<CriticalSectionRawMutex, PowerStatus> = Signal::new();
/// The ST-LINK virtual COM port's pins, for the one actuator link that can
/// use them (D-047).
struct Usart3Pins {
    usart: Peri<'static, USART3>,
    rx: Peri<'static, PD9>,
    tx: Peri<'static, PD8>,
}

/// The latest status, from the control loop to the uplink.
static STATUS: Signal<CriticalSectionRawMutex, Status> = Signal::new();

#[derive(Clone, Copy)]
struct Status {
    tick: u32,
    mode: Mode,
    /// The tick's estimator health and supervisor directive; None with no
    /// manifest, where no supervisor runs.
    supervision: Option<(EstimatorHealth, Directive)>,
    /// The fused state, once the estimator has one.
    state: Option<VesselState>,
}

/// Who the node publishes as: from the manifest, for the node's life.
#[derive(Clone, Copy)]
struct Identity {
    base_path: &'static str,
    entity_id: &'static str,
    /// What the command interfaces are served on (helm.rs).
    rpc_key: &'static str,
    hash: [u8; 32],
    revision: u32,
    self_sufficient: bool,
}

const EXIT_AFTER_TICKS: Option<u32> = parse(option_env!("COXSWAIN_CONN_EXIT_AFTER_TICKS"));
const STALL_AT_TICK: Option<u32> = parse(option_env!("COXSWAIN_CONN_STALL_AT_TICK"));
const PANIC_AT_TICK: Option<u32> = parse(option_env!("COXSWAIN_CONN_PANIC_AT_TICK"));
const FAULT_AT_TICK: Option<u32> = parse(option_env!("COXSWAIN_CONN_FAULT_AT_TICK"));
const BENCH: bool = EXIT_AFTER_TICKS.is_some()
    || STALL_AT_TICK.is_some()
    || PANIC_AT_TICK.is_some()
    || FAULT_AT_TICK.is_some();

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

fn cause_name(cause: ConnCause) -> &'static str {
    match cause {
        ConnCause::Granted => "granted",
        ConnCause::Preempted => "preempted",
        ConnCause::Released => "released",
        ConnCause::HandedOver => "handed-over",
        ConnCause::HolderLost => "holder-lost",
        ConnCause::Armed => "armed",
        ConnCause::Disarmed => "disarmed",
        ConnCause::Stopped => "stopped",
        ConnCause::Failsafe => "failsafe",
    }
}

fn arming_name(arming: ArmingState) -> &'static str {
    match arming {
        ArmingState::Disarmed => "disarmed",
        ArmingState::Armed => "armed",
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
async fn main(spawner: Spawner) {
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

    let manifest: &'static Option<CompiledManifest> = manifest;
    let identity = match (selection, manifest.as_ref()) {
        (Selection::Active { hash, .. }, Some(m)) => Some(Identity {
            base_path: m.keelson.base_path.as_str(),
            entity_id: m.vessel_id.as_str(),
            rpc_key: {
                let key = cortex_m::singleton!(: Text<{ helm::KEY_MAX }> = Text::new()).unwrap();
                let _ = write!(
                    key,
                    "{}/@v0/{}/@rpc/**",
                    m.keelson.base_path.as_str(),
                    m.vessel_id.as_str()
                );
                key.as_str()
            },
            hash,
            revision: m.revision,
            self_sufficient: m.conn_node.self_sufficient,
        }),
        _ => None,
    };

    // D-046: with an identity to publish under, the manifest's level;
    // without one, nothing is queued. Then the boot, in one line.
    if let (Some(_), Some(m)) = (&identity, manifest.as_ref()) {
        let min = match m.keelson.log_level {
            LogLevel::Debug => Level::Debug,
            LogLevel::Info => Level::Info,
            LogLevel::Warning => Level::Warning,
            LogLevel::Error => Level::Error,
        };
        LOG.lock(|q| q.borrow_mut().set_min(Some(min)));
    }
    let boot_level = if mode == Mode::Normal && cause != Cause::IndependentWatchdog {
        Level::Info
    } else {
        Level::Warning
    };
    match (selection, manifest.as_ref()) {
        (Selection::Active { bank, hash, .. }, Some(m)) => record(
            boot_level,
            file!(),
            line!(),
            format_args!(
                "boot: reset {}, manifest bank {} revision {} hash {}, mode {}",
                cause.name(),
                match bank {
                    Bank::A => "A",
                    Bank::B => "B",
                },
                m.revision,
                core::str::from_utf8(&hex(&hash)[..8]).unwrap_or("?"),
                mode.name(),
            ),
        ),
        _ => record(
            boot_level,
            file!(),
            line!(),
            format_args!(
                "boot: reset {}, no valid manifest, mode {}",
                cause.name(),
                mode.name()
            ),
        ),
    }

    // The previous boot's crash, if it ended in one: said once, here.
    if let Some(words) = last_words::take() {
        println!("LASTWORDS {=str}", words.text.as_str());
        let uptime = words.uptime_ms;
        match words.wall_s {
            Some(wall_s) => record(
                Level::Fatal,
                "",
                0,
                format_args!(
                    "previous boot crashed at {}.{:03} s uptime, unix {}: {}",
                    uptime / 1000,
                    uptime % 1000,
                    wall_s,
                    words.text.as_str()
                ),
            ),
            None => record(
                Level::Fatal,
                "",
                0,
                format_args!(
                    "previous boot crashed at {}.{:03} s uptime: {}",
                    uptime / 1000,
                    uptime % 1000,
                    words.text.as_str()
                ),
            ),
        }
    }

    // The network comes up before the watchdog starts: bringing the MAC
    // and PHY up takes longer than the shortest watchdog a manifest may
    // set. Both network tasks run at thread level, below the control loop.
    entropy::seed(p.RNG);
    let device = net::device(net::Pins {
        eth: p.ETH,
        sma: p.ETH_SMA,
        ref_clk: p.PA1,
        mdio: p.PA2,
        crs_dv: p.PA7,
        mdc: p.PC1,
        rx_d0: p.PC4,
        rx_d1: p.PC5,
        tx_en: p.PG11,
        tx_d0: p.PG13,
        tx_d1: p.PB13,
    });
    // D-045: the manifest's network, with the router it names; without
    // one, the factory network and router.
    let network = manifest.as_ref().and_then(|m| m.conn_node.network);
    let router = match (network, manifest.as_ref()) {
        (Some(_), Some(m)) => m
            .keelson
            .connect
            .as_ref()
            .expect("the compiler requires connect with a network")
            .as_str(),
        _ => net::ROUTER,
    };
    let config = net::config(network.as_ref());
    if let ConfigV4::Static(cfg) = &config.ipv4 {
        println!(
            "NET address={} source={=str} router={=str}",
            cfg.address,
            if network.is_some() {
                "manifest"
            } else {
                "factory"
            },
            router,
        );
        log!(
            Info,
            "network {} ({}), router {}",
            cfg.address,
            if network.is_some() {
                "manifest"
            } else {
                "factory"
            },
            router,
        );
    }
    // The uplink's TCP, SNTP's UDP, and one per sensor bus.
    let resources =
        cortex_m::singleton!(: StackResources<{ 2 + UDP_BUSES }> = StackResources::new()).unwrap();
    let (stack, runner) = embassy_net::new(device, config, resources, net::seed());
    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(uplink_task(stack, router, identity, mode).unwrap());
    if let Some(server) = network.and_then(|n| n.ntp) {
        spawner.spawn(sntp_task(stack, server).unwrap());
    }
    let mut vcp = Some(Usart3Pins {
        usart: p.USART3,
        rx: p.PD9,
        tx: p.PD8,
    });
    if let Some(m) = manifest.as_ref() {
        for bus in m.buses.iter() {
            open_bus(&spawner, stack, &mut vcp, bus, m);
        }
    }

    let timeout_ms = manifest
        .as_ref()
        .map_or(watchdog::DEFAULT_TIMEOUT_MS, |m| m.conn_node.watchdog_ms);
    let wdg = watchdog::start(p.IWDG1, timeout_ms);
    println!("WATCHDOG timeout_ms={=u32}", timeout_ms);
    log!(Debug, "watchdog {} ms", timeout_ms);

    // No manifest, no vessel config: nothing for the supervisor to run on.
    let services = manifest.as_ref().map(|m| {
        let mut core = Core::new(&node::vessel_config(m, mode));
        let at = now();
        let wall = CLOCK.lock(|c| c.borrow().now(at));
        // A manifest whose stations the core cannot register has no
        // command path: the vessel still runs, and says why.
        let helm = match Helm::new(m, &mut core, at, wall) {
            Ok(helm) => Some(helm),
            Err(e) => {
                log!(Error, "commands: registering the stations failed: {:?}", e);
                None
            }
        };
        let watch = ConnWatch::new(core.conn(), core.arming());
        (core, watch, helm)
    });

    interrupt::UART4.set_priority(Priority::P6);
    let control_spawner = CONTROL.start(interrupt::UART4);
    control_spawner.spawn(control(wdg, services, mode, cause).unwrap());
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, net::Device>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn control(
    mut wdg: IndependentWatchdog<'static, IWDG1>,
    mut services: Option<(Core, ConnWatch, Option<Helm>)>,
    mode: Mode,
    cause: Cause,
) {
    let mut ticker = Ticker::every(TICK);
    let start = Instant::now();
    let mut late_max = Duration::from_ticks(0);
    let mut tick: u32 = 0;
    let mut rejection_logged = false;
    loop {
        ticker.next().await;
        tick += 1;
        let scheduled = start + TICK * tick;
        late_max = late_max.max(Instant::now().saturating_duration_since(scheduled));
        let t = now();

        let mut supervision = None;
        let mut fused = None;
        if let Some((core, watch, helm)) = services.as_mut() {
            // What the buses decoded since the last tick, in arrival order.
            while let Ok(m) = MEASUREMENTS.try_receive() {
                if let Err(rejection) = core.ingest(&m)
                    && !rejection_logged
                {
                    log!(
                        Warning,
                        "measurement rejected (continuing, logged once): {:?}",
                        rejection
                    );
                    rejection_logged = true;
                }
            }
            // The owner's streams, then the calls, in arrival order.
            if let Some(helm) = helm.as_mut() {
                while let Ok(sample) = helm::SAMPLES.try_receive() {
                    helm.sample(sample, core, t);
                }
                while let Ok((seq, call)) = helm::CALLS.try_receive() {
                    let wall = CLOCK.lock(|c| c.borrow().now(t));
                    let (answer, trigger) = helm.handle(call, core, t, wall);
                    let _ = helm::ANSWERS.try_send((seq, answer));
                    if let Some(trigger) = trigger
                        && let Some(change) = watch.after(trigger, core.conn(), core.arming())
                    {
                        helm.conn_changed(core, wall);
                        conn_changed(tick, t, change);
                    }
                    helm::publish_streams(helm);
                }
            }
            // Without an actuator link's reports the core keeps "no
            // report", which the supervisor treats as no power link.
            if let Some(power) = POWER.try_take() {
                core.power(power);
            }
            let out = core.tick(t);
            let (health, d) = (out.health, out.directive);
            fused = out.state;
            if let Some(outputs) = out.outputs {
                OUTPUTS.signal(outputs.values);
            }
            if mode != Mode::Normal {
                // Safe mode's promise, checked every tick.
                assert!(
                    !matches!(d.conn, ConnState::Held(id) if id == coxswain_contract::AUTONOMY),
                    "safe mode granted the conn to autonomy"
                );
            }
            if let Some(change) = watch.after_tick(&d) {
                if let Some(helm) = helm.as_mut() {
                    let wall = CLOCK.lock(|c| c.borrow().now(t));
                    helm.conn_changed(core, wall);
                    helm::publish_streams(helm);
                }
                conn_changed(tick, t, change);
            }
            if let Some(helm) = helm.as_mut() {
                let wall = CLOCK.lock(|c| c.borrow().now(t));
                helm.after_tick(core, t, wall);
            }
            supervision = Some((health, d));
        }

        if tick.is_multiple_of(REPORT_EVERY) {
            match &supervision {
                Some((health, d)) => {
                    let (conn, holder) = conn_name(d.conn);
                    println!(
                        "TICK {=u32} conn={=str}:{=u16} arming={=str} level={=str} failsafe={=str}",
                        tick,
                        conn,
                        holder,
                        arming_name(d.arming),
                        level_name(health.level),
                        failsafe_name(d.failsafe),
                    );
                }
                None => println!("TICK {=u32} supervisor=none", tick),
            }
            STATUS.signal(Status {
                tick,
                mode,
                supervision,
                state: fused,
            });
        }

        if PANIC_AT_TICK == Some(tick) && cause != Cause::IndependentWatchdog {
            panic!("bench panic at tick {}", tick);
        }
        if FAULT_AT_TICK == Some(tick) && cause != Cause::IndependentWatchdog {
            // SAFETY: none; a bench-only fault on purpose. Reserved on the
            // H7, as the stack's overflow guard relies on (memory.x).
            unsafe { core::ptr::write_volatile(0x1fff_fff0 as *mut u32, 0) };
        }
        if STALL_AT_TICK == Some(tick) && cause != Cause::IndependentWatchdog {
            println!("STALL");
            loop {
                cortex_m::asm::nop();
            }
        }
        wdg.pet();

        if EXIT_AFTER_TICKS == Some(tick) {
            println!("TIMING tick_late_max_us={=u64}", late_max.as_micros());
            println!("DONE");
            debug::exit(debug::EXIT_SUCCESS);
        }
    }
}

/// Keeps one zenoh session open to the router, publishing each status the
/// control loop signals; on any failure, drops it and reconnects with
/// backoff. Runs at thread level: nothing here can delay a tick. The wall
/// clock's only reader (D-044).
#[embassy_executor::task]
async fn uplink_task(
    stack: Stack<'static>,
    router: &'static str,
    identity: Option<Identity>,
    mode: Mode,
) -> ! {
    stack.wait_config_up().await;
    let config = cortex_m::singleton!(: Config = Config::new(TcpLinkManager::new(stack))).unwrap();
    static SESSION: SessionSlot = SessionSlot::new();
    let mut backoff = BACKOFF_MIN;
    loop {
        let Ok(endpoint) = Endpoint::try_from(router) else {
            // The compiler checked it; a board that cannot parse it says
            // so and stays off the network rather than guess.
            println!("UPLINK bad endpoint={=str}", router);
            log!(Error, "uplink: bad endpoint {}", router);
            loop {
                Timer::after_secs(3600).await;
            }
        };
        // SAFETY: the one task that opens it, and every session it opened
        // is closed below before the next open.
        if let Some(session) = unsafe { SESSION.open(config, endpoint) }.await {
            println!("UPLINK up endpoint={=str}", router);
            log!(Info, "uplink up {}", router);
            backoff = BACKOFF_MIN;
            match &identity {
                Some(id) => {
                    select3(
                        session.run(),
                        publish_keelson(session, id, mode),
                        helm::serve(session, id.rpc_key, id.base_path, id.entity_id, helm_log),
                    )
                    .await;
                }
                None => {
                    select(session.run(), publish_text(session)).await;
                }
            };
            println!("UPLINK down");
            log!(Warning, "uplink down");
            // Every future that borrowed the session ended with the
            // select; the queries it left queued go now.
            helm::drop_queries();
            // SAFETY: opened above, and nothing borrows it any more.
            unsafe { SESSION.close() };
        }
        Timer::after(backoff).await;
        backoff = (backoff * 2).min(BACKOFF_MAX);
    }
}

/// The node's Keelson telemetry, once a second as the hosted vessel's:
/// `entity_health`, `conn_state` and `manifest`, under the `coxswain`
/// source. Returns when a put fails. No liveliness tokens yet: zenoh-nostd
/// cannot declare them (D-044).
async fn publish_keelson(session: &Session<'_, Config>, id: &Identity, mode: Mode) {
    let key = |subject| {
        keelson::pubsub_key::<128>(id.base_path, id.entity_id, subject, keelson::COXSWAIN)
    };
    let fused_key = |subject| {
        keelson::pubsub_key::<128>(id.base_path, id.entity_id, subject, keelson::ESTIMATOR)
    };
    let (
        Ok(health_key),
        Ok(conn_key),
        Ok(event_key),
        Ok(manifest_key),
        Ok(log_key),
        Ok(fix_key),
        Ok(heading_key),
    ) = (
        key(keelson::subject::ENTITY_HEALTH),
        key(keelson::subject::CONN_STATE),
        key(keelson::subject::CONN_EVENT),
        key(keelson::subject::MANIFEST),
        key(keelson::subject::LOG_MESSAGE),
        fused_key(keelson::subject::LOCATION_FIX),
        fused_key(keelson::subject::HEADING_TRUE_NORTH_DEG),
    )
    else {
        println!("UPLINK key too long");
        log!(Error, "uplink: key too long");
        return;
    };
    macro_rules! declare {
        ($key:expr) => {{
            let Ok(ke) = zenoh::keyexpr::new($key.as_str()) else {
                println!("UPLINK invalid key");
                log!(Error, "uplink: invalid key {}", $key.as_str());
                return;
            };
            let Ok(publisher) = session.declare_publisher(ke).finish().await else {
                return;
            };
            publisher
        }};
    }
    let health_pub = declare!(health_key);
    let conn_pub = declare!(conn_key);
    let event_pub = declare!(event_key);
    let manifest_pub = declare!(manifest_key);
    let log_pub = declare!(log_key);
    let fix_pub = declare!(fix_key);
    let heading_pub = declare!(heading_key);

    // A status from before this session is stale: wait for the next one.
    STATUS.reset();
    let mut buf = [0u8; PAYLOAD_MAX];
    loop {
        // Seal each into the one buffer, then put it; a put that fails
        // means the session is gone. A message too large for the buffer is
        // a bug here, not a network fault: reported, and the rest still go.
        macro_rules! send {
            ($publisher:expr, $t:expr, $body:expr) => {
                match keelson::seal(&mut buf, $t, $body) {
                    Ok(n) => {
                        if $publisher.put(&buf[..n]).finish().await.is_err() {
                            return;
                        }
                    }
                    Err(_) => {
                        println!("UPLINK payload over {=usize} bytes", PAYLOAD_MAX);
                        log!(Error, "uplink: payload over {} bytes", PAYLOAD_MAX);
                    }
                }
            };
        }
        // Queued log lines, oldest first, each stamped with when it was
        // logged and sealed now. One whose put fails stays queued.
        while let Some(entry) = LOG.lock(|q| q.borrow().front()) {
            let (logged, t) = CLOCK.lock(|c| {
                let c = c.borrow();
                (c.now(entry.at), c.now(now()))
            });
            send!(log_pub, t, |w| keelson::log(
                w,
                logged,
                entry.level,
                entry.text.as_str(),
                LOG_NAME,
                entry.file,
                entry.line
            ));
            LOG.lock(|q| q.borrow_mut().ack(&entry));
        }
        let status = match select3(EVENTS.receive(), STATUS.wait(), LOG_READY.wait()).await {
            // An event first: stamped with when it happened. One lost to a
            // failed put is gone; the snapshot after it still says where
            // the conn is.
            Either3::First(event) => {
                let t = CLOCK.lock(|c| c.borrow().now(event.at));
                send!(event_pub, t, |w| keelson::conn_event(w, &event.change));
                continue;
            }
            Either3::Second(status) => status,
            Either3::Third(()) => continue,
        };
        let Some((health, directive)) = status.supervision else {
            continue;
        };
        let at = now();
        let (t, clock) = CLOCK.lock(|c| {
            let c = c.borrow();
            (c.now(at), c.status(at))
        });
        let node = keelson::ConnNodeHealth {
            clock,
            mode: mode.name(),
            safe_mode: mode != Mode::Normal,
        };
        send!(health_pub, t, |w| keelson::entity_health(
            w, t, &health, &directive, &node
        ));
        send!(conn_pub, t, |w| keelson::conn_state(
            w,
            directive.conn,
            directive.arming
        ));
        if let Some(state) = &status.state {
            send!(fix_pub, t, |w| keelson::location_fix(w, t, state));
            send!(heading_pub, t, |w| keelson::heading_true_north_deg(
                w, t, state
            ));
        }
        send!(manifest_pub, t, |w| keelson::manifest_info(
            w,
            &id.hash,
            id.revision,
            id.self_sufficient
        ));
    }
}

/// A change of conn or arming: on RTT, to the uplink as a `conn_event`, and
/// in the log.
fn conn_changed(tick: u32, t: Timestamp, change: ConnChange) {
    println!(
        "EVENT tick={=u32} cause={=str} failsafe={=str}",
        tick,
        cause_name(change.cause),
        failsafe_name(change.failsafe),
    );
    // Never waits: a full queue (the uplink down that long) loses the
    // event, and says so.
    if EVENTS.try_send(Event { at: t, change }).is_err() {
        println!("EVENT dropped tick={=u32}", tick);
        log!(Warning, "conn event dropped, queue full: {}", change);
    }
    record(
        change.log_level(),
        file!(),
        line!(),
        format_args!("{change}"),
    );
}

/// The command server's log lines, into the firmware's log.
fn helm_log(level: Level, args: core::fmt::Arguments<'_>) {
    record(level, file!(), line!(), args);
}

/// Starts what reads `bus`, if this firmware can; says so if not.
fn open_bus(
    spawner: &Spawner,
    stack: Stack<'static>,
    vcp: &mut Option<Usart3Pins>,
    bus: &'static BusEntry,
    m: &'static CompiledManifest,
) {
    let id = bus.id.as_str();
    match bus.kind {
        BusKind::Nmea0183Udp => match gnss0183_config(bus, m.sensors.as_slice()) {
            Some(config) => match nmea0183_udp_task(stack, bus, config) {
                Ok(task) => spawner.spawn(task),
                Err(_) => log!(
                    Error,
                    "bus {}: not opened, this firmware listens on at most {} UDP buses",
                    id,
                    UDP_BUSES
                ),
            },
            None => log!(
                Warning,
                "bus {}: no gnss or heading sensor on it uses driver nmea0183; not opened",
                id
            ),
        },
        BusKind::ActuatorUart if bus.port.as_str() == "usart3" => {
            let channels = serial_channels(m, id);
            let Some(pins) = vcp.take() else {
                log!(
                    Error,
                    "bus {}: usart3 is taken by another bus; not opened",
                    id
                );
                return;
            };
            let tx_buf = cortex_m::singleton!(: [u8; 256] = [0; 256]).unwrap();
            let rx_buf = cortex_m::singleton!(: [u8; 256] = [0; 256]).unwrap();
            match usart3::open(pins.usart, pins.rx, pins.tx, bus.rate, tx_buf, rx_buf) {
                Ok(uart) => {
                    let (tx, rx) = uart.split();
                    log!(
                        Info,
                        "bus {}: {} channels out on usart3 at {} baud",
                        id,
                        channels.len(),
                        bus.rate
                    );
                    spawner.spawn(actuator_tx_task(tx, bus, channels).unwrap());
                    spawner.spawn(actuator_rx_task(rx, bus).unwrap());
                }
                Err(_) => log!(Error, "bus {}: usart3 at {} baud refused", id, bus.rate),
            }
        }
        kind => log!(
            Warning,
            "bus {}: kind {:?} is not wired on this firmware yet; not opened",
            id,
            kind
        ),
    }
}

/// Writes each tick's outputs as one `$CXOUT` line (coxswain-drivers'
/// actuator serial backend, as hosted's). The line rate is the far end's
/// dead-man: when the control loop stops, so do the lines.
#[embassy_executor::task]
async fn actuator_tx_task(
    mut tx: BufferedUartTx<'static>,
    bus: &'static BusEntry,
    channels: BoundedList<PwmChannel, MAX_EFFECTORS>,
) -> ! {
    use embedded_io_async::Write as _;
    /// The one line `write_outputs` emits per call.
    struct Line {
        buf: [u8; 128],
        len: usize,
    }
    impl ActuatorSink for Line {
        fn emit(&mut self, frame: OutputFrame<'_>) {
            if let OutputFrame::Serial(bytes) = frame {
                let n = bytes.len().min(self.buf.len());
                self.buf[..n].copy_from_slice(&bytes[..n]);
                self.len = n;
            }
        }
    }
    let mut backend = ActuatorSerialDriver::new(channels);
    let mut failed = false;
    loop {
        let values = OUTPUTS.wait().await;
        let mut line = Line {
            buf: [0; 128],
            len: 0,
        };
        backend.write_outputs(values.as_slice(), &mut line);
        if tx.write_all(&line.buf[..line.len]).await.is_err() && !failed {
            log!(Error, "bus {}: usart3 write failed", bus.id.as_str());
            failed = true;
        }
    }
}

/// The far end's `$CXPWR` power reports, to the control loop.
#[embassy_executor::task]
async fn actuator_rx_task(mut rx: BufferedUartRx<'static>, bus: &'static BusEntry) -> ! {
    use embedded_io_async::Read as _;
    let id = bus.id.as_str();
    let mut reader = PowerReportReader::new();
    let (mut reports, mut bad) = (0u32, 0u32);
    let mut buf = [0u8; 64];
    loop {
        let Ok(n) = rx.read(&mut buf).await else {
            continue;
        };
        let at = now();
        for &byte in &buf[..n] {
            match reader.push(byte, at) {
                Some(Ok(power)) => {
                    reports += 1;
                    if reports == 1 {
                        log!(
                            Info,
                            "bus {}: first power report ({} mV)",
                            id,
                            (power.voltage_v * 1000.0) as i32
                        );
                    }
                    POWER.signal(power);
                }
                Some(Err(e)) => {
                    bad += 1;
                    if bad == 1 || bad.is_multiple_of(100) {
                        log!(
                            Warning,
                            "bus {}: power report rejected ({:?}), {} so far",
                            id,
                            e,
                            bad
                        );
                    }
                }
                None => {}
            }
        }
    }
}

/// One `nmea0183_udp` bus: datagrams on its port from its pinned sender
/// (any, unpinned) into the GNSS-over-0183 driver, measurements to the
/// control loop.
#[embassy_executor::task(pool_size = UDP_BUSES)]
async fn nmea0183_udp_task(
    stack: Stack<'static>,
    bus: &'static BusEntry,
    config: gnss0183::Config,
) -> ! {
    let id = bus.id.as_str();
    stack.wait_config_up().await;
    let mut rx_meta = [PacketMetadata::EMPTY; 8];
    let mut tx_meta = [PacketMetadata::EMPTY; 1];
    let mut rx_buf = [0u8; 4 * DATAGRAM_MAX];
    let mut tx_buf = [0u8; 0];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    if socket.bind(bus.listen_port).is_err() {
        log!(
            Error,
            "bus {}: cannot listen on UDP {}",
            id,
            bus.listen_port
        );
        loop {
            Timer::after_secs(3600).await;
        }
    }
    log!(Info, "bus {}: listening on UDP {}", id, bus.listen_port);
    let pinned = bus
        .source_ip
        .map(|ip| IpAddress::Ipv4(Ipv4Address::from(ip)));
    let mut driver = Gnss0183Driver::new(config);
    let (mut foreign, mut bad, mut full) = (0u32, 0u32, 0u32);
    let mut buf = [0u8; DATAGRAM_MAX];
    loop {
        let Ok((n, meta)) = socket.recv_from(&mut buf).await else {
            continue;
        };
        if pinned.is_some_and(|ip| meta.endpoint.addr != ip) {
            // D-014: only the pinned sender is this bus.
            foreign += 1;
            if foreign == 1 || foreign.is_multiple_of(100) {
                log!(
                    Warning,
                    "bus {}: dropped a datagram from {}, not the pinned sender; {} so far",
                    id,
                    meta.endpoint.addr,
                    foreign
                );
            }
            continue;
        }
        // Stamped on receipt: every sentence in it was sent together.
        let at = now();
        for &byte in &buf[..n] {
            match driver.push(byte, at) {
                Some(Ok(batch)) => {
                    for m in batch.iter() {
                        if MEASUREMENTS.try_send(*m).is_err() {
                            full += 1;
                            if full == 1 || full.is_multiple_of(100) {
                                log!(
                                    Warning,
                                    "bus {}: measurement queue full, {} dropped so far",
                                    id,
                                    full
                                );
                            }
                        }
                    }
                }
                Some(Err(e)) => {
                    bad += 1;
                    if bad == 1 || bad.is_multiple_of(100) {
                        log!(
                            Warning,
                            "bus {}: sentence rejected ({:?}), {} so far",
                            id,
                            e,
                            bad
                        );
                    }
                }
                None => {}
            }
            if let Some(time) = driver.take_time() {
                gnss_time(time);
            }
        }
    }
}

/// Keeps the wall clock synced from the manifest's SNTP server (D-044).
#[embassy_executor::task]
async fn sntp_task(stack: Stack<'static>, server: SocketV4) -> ! {
    stack.wait_config_up().await;
    let mut rx_meta = [PacketMetadata::EMPTY; 2];
    let mut tx_meta = [PacketMetadata::EMPTY; 2];
    let mut rx_buf = [0u8; 2 * sntp::PACKET_LEN];
    let mut tx_buf = [0u8; 2 * sntp::PACKET_LEN];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    socket.bind(0).expect("a fresh socket binds");
    let remote = IpEndpoint::new(IpAddress::Ipv4(Ipv4Address::from(server.ip)), server.port);
    let [a, b, c, d] = server.ip;
    // A failure is a warning once, then debug until a sync succeeds.
    let mut failing = false;
    loop {
        let wait = match sync_once(&socket, remote).await {
            Ok(()) => {
                failing = false;
                SNTP_POLL
            }
            Err(why) => {
                println!("CLOCK ntp no-sync why={=str}", why);
                let level = if failing {
                    Level::Debug
                } else {
                    Level::Warning
                };
                record(
                    level,
                    file!(),
                    line!(),
                    format_args!(
                        "clock: no sync from NTP {a}.{b}.{c}.{d}:{} ({why})",
                        server.port
                    ),
                );
                failing = true;
                SNTP_RETRY
            }
        };
        Timer::after(wait).await;
    }
}

/// Syncs the clock from a valid RMC's UTC (D-044): the best source, so it
/// replaces NTP at once and only another GNSS time replaces it while
/// fresh. Said when GNSS takes over, not on every sentence.
fn gnss_time(time: GnssTime) {
    let (was, holdover, before, taken) = CLOCK.lock(|c| {
        let mut c = c.borrow_mut();
        let status = c.status(time.at);
        let before = c.now(time.at);
        (
            status.source,
            status.holdover,
            before,
            c.sync(ClockSource::Gnss, time.at, time.unix_ns),
        )
    });
    if !taken || (was == ClockSource::Gnss && !holdover) {
        return;
    }
    let step_ms = (time.unix_ns
        - (i128::from(before.seconds) * 1_000_000_000 + i128::from(before.nanos)))
        / 1_000_000;
    match was {
        ClockSource::Unsynced => log!(Info, "clock: synced by GNSS"),
        _ => log!(
            Info,
            "clock: synced by GNSS, was {}, step {} ms",
            was.name(),
            step_ms
        ),
    }
    println!(
        "CLOCK gnss synced unix_s={=i64} step_ms={=i64}",
        (time.unix_ns / 1_000_000_000) as i64,
        step_ms as i64
    );
}

/// One SNTP exchange; on a good reply, syncs the clock.
async fn sync_once(socket: &UdpSocket<'_>, remote: IpEndpoint) -> Result<(), &'static str> {
    let mut nonce = [0u8; 8];
    getrandom::getrandom(&mut nonce).map_err(|_| "rng")?;
    let nonce = u64::from_le_bytes(nonce);
    let sent = now();
    socket
        .send_to(&sntp::request(nonce), remote)
        .await
        .map_err(|_| "send")?;
    let deadline = Instant::now() + SNTP_TIMEOUT;
    let mut buf = [0u8; sntp::PACKET_LEN];
    loop {
        let (n, meta) = with_deadline(deadline, socket.recv_from(&mut buf))
            .await
            .map_err(|_| "timeout")?
            .map_err(|_| "recv")?;
        let arrived = now();
        if meta.endpoint != remote {
            continue;
        }
        let reply = match sntp::parse(&buf[..n], nonce) {
            Ok(reply) => reply,
            // Another exchange's reply, late: keep waiting for ours.
            Err(sntp::Reject::NotOurs) => continue,
            Err(sntp::Reject::Unsynchronized) => return Err("server-unsynchronized"),
            Err(_) => return Err("bad-reply"),
        };
        let wall = reply.wall_at_arrival(sent.as_nanos(), arrived.as_nanos());
        let (was, before, taken) = CLOCK.lock(|c| {
            let mut c = c.borrow_mut();
            let was = c.status(arrived).source;
            let before = c.now(arrived);
            (was, before, c.sync(ClockSource::Ntp, arrived, wall))
        });
        let step_ms = (wall
            - (i128::from(before.seconds) * 1_000_000_000 + i128::from(before.nanos)))
            / 1_000_000;
        match (taken, was) {
            // A better source (GNSS) is in force: nothing changed.
            (false, _) => {}
            (true, ClockSource::Unsynced) => log!(Info, "clock: synced by NTP"),
            (true, _) => log!(Debug, "clock: resynced by NTP, step {} ms", step_ms),
        }
        println!(
            "CLOCK ntp synced unix_s={=i64}",
            (wall / 1_000_000_000) as i64
        );
        return Ok(());
    }
}

/// An uncommissioned board's text status. Returns when a put fails.
async fn publish_text(session: &Session<'_, Config>) {
    let key = zenoh::keyexpr::new(STATUS_KEY).unwrap();
    let Ok(publisher) = session.declare_publisher(key).finish().await else {
        return;
    };
    // A status from before this session is stale: wait for the next one.
    STATUS.reset();
    loop {
        let status = STATUS.wait().await;
        let mut line = Line::new();
        status_line(&mut line, &status);
        if publisher.put(line.as_bytes()).finish().await.is_err() {
            return;
        }
    }
}

/// `tick=<n> mode=<..> conn=<..>:<id> arming=<..> level=<..> failsafe=<..>`,
/// or `tick=<n> mode=<..> supervisor=none`.
fn status_line(out: &mut Line, s: &Status) {
    let _ = write!(out, "tick={} mode={}", s.tick, s.mode.name());
    match &s.supervision {
        Some((health, d)) => {
            let (conn, holder) = conn_name(d.conn);
            let _ = write!(
                out,
                " conn={}:{} arming={} level={} failsafe={}",
                conn,
                holder,
                arming_name(d.arming),
                level_name(health.level),
                failsafe_name(d.failsafe),
            );
        }
        None => {
            let _ = write!(out, " supervisor=none");
        }
    }
}

/// A fixed buffer to format one status line into; anything past it is cut.
struct Line {
    buf: [u8; 160],
    len: usize,
}

impl Line {
    fn new() -> Self {
        Self {
            buf: [0; 160],
            len: 0,
        }
    }
    fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

/// When the crash happened, for its last words: uptime, and the wall time
/// if the clock was synced. The clock may be mid-update in the code that
/// crashed; then without it.
fn crash_time() -> (u64, Option<i64>) {
    let at = now();
    let wall = CLOCK.lock(|c| {
        c.try_borrow()
            .ok()
            .and_then(|c| (c.status(at).source != ClockSource::Unsynced).then(|| c.now(at).seconds))
    });
    (at.as_nanos() / 1_000_000, wall)
}

/// panic-probe's handler, plus the last words (D-046).
#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    static PANICKED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
    cortex_m::interrupt::disable();
    if !PANICKED.swap(true, core::sync::atomic::Ordering::Relaxed) {
        let (uptime_ms, wall_s) = crash_time();
        match info.location() {
            Some(l) => last_words::keep(
                uptime_ms,
                wall_s,
                format_args!(
                    "panicked at {}:{}:{}: {}",
                    l.file(),
                    l.line(),
                    l.column(),
                    info.message()
                ),
            ),
            None => last_words::keep(
                uptime_ms,
                wall_s,
                format_args!("panicked: {}", info.message()),
            ),
        }
        defmt::error!("{}", defmt::Display2Format(info));
    }
    last_words::hard_fault()
}

/// A fault that was not a panic's: its address, for the next boot to say
/// (D-046). Then spins until the watchdog resets, as the default handler
/// did; a debug probe halts here first.
#[cortex_m_rt::exception]
unsafe fn HardFault(frame: &cortex_m_rt::ExceptionFrame) -> ! {
    let (uptime_ms, wall_s) = crash_time();
    last_words::keep(
        uptime_ms,
        wall_s,
        format_args!(
            "hard fault at pc {:#010x}, lr {:#010x}",
            frame.pc(),
            frame.lr()
        ),
    );
    loop {
        cortex_m::asm::nop();
    }
}
