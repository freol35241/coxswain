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
//! stamped by the node's wall clock (D-044), which an SNTP task keeps
//! synced when the manifest names a server. On any failure the uplink
//! drops the session and reconnects with backoff. With no manifest there
//! is no vessel identity, so it publishes a text status instead.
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
//! UPLINK up endpoint=<endpoint>      (each time a session opens)
//! UPLINK down                        (each time one ends)
//! TIMING tick_late_max_us=<n>        (before DONE)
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

use core::cell::RefCell;
use core::fmt::Write as _;

use cortex_m_semihosting::debug;
use coxswain_keelson_wire::{
    self as keelson, ClockSource, ConnCause, ConnChange, ConnWatch, WallClock, sntp,
};
use defmt::println;
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_futures::select::{Either, select};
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
use {defmt_rtt as _, panic_probe as _};

use coxswain_conn_h753::boot::{self, hex, reason};
use coxswain_conn_h753::node::{self, Mode};
use coxswain_conn_h753::reset::{self, Cause};
use coxswain_conn_h753::uplink::{Config, TcpLinkManager};
use coxswain_conn_h753::{clocks, entropy, net, rtt, watchdog};
use coxswain_contract::{
    ArmingState, ConnState, EstimatorHealth, HealthLevel, PowerStatus, Timestamp,
};
use coxswain_estimator::Estimator;
use coxswain_manifest::{Bank, CompiledManifest, Selection, SocketV4};
use coxswain_supervisor::{Directive, FailsafeCause, Supervisor};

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

/// The latest status, from the control loop to the uplink.
static STATUS: Signal<CriticalSectionRawMutex, Status> = Signal::new();

#[derive(Clone, Copy)]
struct Status {
    tick: u32,
    mode: Mode,
    /// The tick's estimator health and supervisor directive; None with no
    /// manifest, where no supervisor runs.
    supervision: Option<(EstimatorHealth, Directive)>,
}

/// Who the node publishes as: from the manifest, for the node's life.
#[derive(Clone, Copy)]
struct Identity {
    base_path: &'static str,
    entity_id: &'static str,
    hash: [u8; 32],
    revision: u32,
    self_sufficient: bool,
}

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
            hash,
            revision: m.revision,
            self_sufficient: m.conn_node.self_sufficient,
        }),
        _ => None,
    };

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
    }
    let resources = cortex_m::singleton!(: StackResources<3> = StackResources::new()).unwrap();
    let (stack, runner) = embassy_net::new(device, config, resources, net::seed());
    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(uplink_task(stack, router, identity, mode).unwrap());
    if let Some(server) = network.and_then(|n| n.ntp) {
        spawner.spawn(sntp_task(stack, server).unwrap());
    }

    let timeout_ms = manifest
        .as_ref()
        .map_or(watchdog::DEFAULT_TIMEOUT_MS, |m| m.conn_node.watchdog_ms);
    let wdg = watchdog::start(p.IWDG1, timeout_ms);
    println!("WATCHDOG timeout_ms={=u32}", timeout_ms);

    // No manifest, no vessel config: nothing for the supervisor to run on.
    let services = manifest.as_ref().map(|m| {
        let cfg = node::vessel_config(m, mode);
        let supervisor = Supervisor::new(&cfg);
        let watch = ConnWatch::new(supervisor.conn(), supervisor.arming());
        (Estimator::new(&cfg), supervisor, watch)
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
    mut services: Option<(Estimator, Supervisor, ConnWatch)>,
    mode: Mode,
    cause: Cause,
) {
    let mut ticker = Ticker::every(TICK);
    let start = Instant::now();
    let mut late_max = Duration::from_ticks(0);
    let mut tick: u32 = 0;
    loop {
        ticker.next().await;
        tick += 1;
        let scheduled = start + TICK * tick;
        late_max = late_max.max(Instant::now().saturating_duration_since(scheduled));
        let t = now();

        let mut supervision = None;
        if let Some((estimator, supervisor, watch)) = services.as_mut() {
            let health = estimator.health(t);
            let state = estimator.state(t);
            // No power sensing yet: a non-finite voltage is "no report",
            // which the supervisor treats as no power link.
            let power = PowerStatus {
                t,
                voltage_v: f64::NAN,
            };
            let d = supervisor.tick(t, &health, state.as_ref(), &power);
            if mode != Mode::Normal {
                // Safe mode's promise, checked every tick.
                assert!(
                    !matches!(d.conn, ConnState::Held(id) if id == coxswain_contract::AUTONOMY),
                    "safe mode granted the conn to autonomy"
                );
            }
            if let Some(change) = watch.after_tick(&d) {
                println!(
                    "EVENT tick={=u32} cause={=str} failsafe={=str}",
                    tick,
                    cause_name(change.cause),
                    failsafe_name(change.failsafe),
                );
                // Never waits: a full queue (the uplink down that long)
                // loses the event, and says so.
                if EVENTS.try_send(Event { at: t, change }).is_err() {
                    println!("EVENT dropped tick={=u32}", tick);
                }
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
            });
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
    let config = Config::new(TcpLinkManager::new(stack));
    let mut backoff = BACKOFF_MIN;
    loop {
        let Ok(endpoint) = Endpoint::try_from(router) else {
            // The compiler checked it; a board that cannot parse it says
            // so and stays off the network rather than guess.
            println!("UPLINK bad endpoint={=str}", router);
            loop {
                Timer::after_secs(3600).await;
            }
        };
        let builder = zenoh::session!(Config: config);
        if let Ok(session) = builder.connect(endpoint).await {
            println!("UPLINK up endpoint={=str}", router);
            backoff = BACKOFF_MIN;
            match &identity {
                Some(id) => select(session.run(), publish_keelson(&session, id, mode)).await,
                None => select(session.run(), publish_text(&session)).await,
            };
            println!("UPLINK down");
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
    let (Ok(health_key), Ok(conn_key), Ok(event_key), Ok(manifest_key)) = (
        key(keelson::subject::ENTITY_HEALTH),
        key(keelson::subject::CONN_STATE),
        key(keelson::subject::CONN_EVENT),
        key(keelson::subject::MANIFEST),
    ) else {
        println!("UPLINK key too long");
        return;
    };
    macro_rules! declare {
        ($key:expr) => {{
            let Ok(ke) = zenoh::keyexpr::new($key.as_str()) else {
                println!("UPLINK invalid key");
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
                    Err(_) => println!("UPLINK payload over {=usize} bytes", PAYLOAD_MAX),
                }
            };
        }
        let status = match select(EVENTS.receive(), STATUS.wait()).await {
            // An event first: stamped with when it happened. One lost to a
            // failed put is gone; the snapshot after it still says where
            // the conn is.
            Either::First(event) => {
                let t = CLOCK.lock(|c| c.borrow().now(event.at));
                send!(event_pub, t, |w| keelson::conn_event(w, &event.change));
                continue;
            }
            Either::Second(status) => status,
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
        send!(manifest_pub, t, |w| keelson::manifest_info(
            w,
            &id.hash,
            id.revision,
            id.self_sufficient
        ));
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
    loop {
        let wait = match sync_once(&socket, remote).await {
            Ok(()) => SNTP_POLL,
            Err(why) => {
                println!("CLOCK ntp no-sync why={=str}", why);
                SNTP_RETRY
            }
        };
        Timer::after(wait).await;
    }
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
        CLOCK.lock(|c| c.borrow_mut().sync(ClockSource::Ntp, arrived, wall));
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
