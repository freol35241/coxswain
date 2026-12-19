//! Bring-up rung: zenoh, pure Rust (zenoh-nostd over embassy-net). Opens a
//! session over TCP to the host (`ENDPOINT`), publishes `HELLO n` on
//! `coxswain/bench/hello` once a second, and subscribes to
//! `coxswain/bench/ack`. Ends with `DONE` and a semihosting exit when an
//! `ACK` arrives, or a failing exit after `GIVE_UP_AFTER` hellos.
#![no_std]
#![no_main]

use core::sync::atomic::{AtomicBool, Ordering};

use defmt::println;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_net::{Runner, StackResources};
use embassy_time::Timer;
use zenoh_nostd::session::zenoh;
use zenoh_nostd::session::{Endpoint, Session};
use {defmt_rtt as _, panic_probe as _};

use coxswain_conn_h753::uplink::{Config, TcpLinkManager};
use coxswain_conn_h753::{clocks, entropy, net, rtt};

/// The host side: a zenoh peer listening on the host's bench address.
const ENDPOINT: &str = "tcp/10.10.20.1:7447";
const GIVE_UP_AFTER: u32 = 60;

static ACKED: AtomicBool = AtomicBool::new(false);

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, net::Device>) -> ! {
    runner.run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(clocks());
    rtt::wait_for_host();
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
    let resources = cortex_m::singleton!(: StackResources<3> = StackResources::new()).unwrap();
    let (stack, runner) = embassy_net::new(device, net::config(None), resources, net::seed());
    spawner.spawn(net_task(runner).unwrap());
    stack.wait_config_up().await;
    println!("NET addr={}/{=u8}", net::BOARD, net::PREFIX_LEN);

    let config = Config::new(TcpLinkManager::new(stack));
    let builder = zenoh::session!(Config: config);
    let session = match builder.connect(Endpoint::try_from(ENDPOINT).unwrap()).await {
        Ok(session) => session,
        Err(_) => fail("could not open the zenoh session"),
    };
    println!("SESSION open endpoint={=str}", ENDPOINT);

    match select(session.run(), exchange(&session)).await {
        Either::First(_) => fail("the zenoh session ended"),
        Either::Second(Ok(n)) => {
            println!("ACK after={=u32}", n);
            println!("DONE");
            cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_SUCCESS);
        }
        Either::Second(Err(why)) => fail(why),
    }
    loop {
        cortex_m::asm::wfi();
    }
}

/// Publishes hellos until an ACK arrives; returns how many it took.
async fn exchange(session: &Session<'_, Config>) -> Result<u32, &'static str> {
    let hello = zenoh::keyexpr::new("coxswain/bench/hello").unwrap();
    let ack = zenoh::keyexpr::new("coxswain/bench/ack").unwrap();
    let _subscriber = session
        .declare_subscriber(ack)
        .callback_sync(|sample| {
            if sample.payload() == b"ACK" {
                ACKED.store(true, Ordering::Release);
            }
        })
        .finish()
        .await
        .map_err(|_| "could not declare the subscriber")?;
    let publisher = session
        .declare_publisher(hello)
        .finish()
        .await
        .map_err(|_| "could not declare the publisher")?;
    println!("DECLARED pub=coxswain/bench/hello sub=coxswain/bench/ack");

    let mut line = [0u8; 16];
    for n in 1..=GIVE_UP_AFTER {
        let len = hello_line(&mut line, n);
        if publisher.put(&line[..len]).finish().await.is_err() {
            return Err("put failed");
        }
        Timer::after_secs(1).await;
        if ACKED.load(Ordering::Acquire) {
            return Ok(n);
        }
    }
    Err("no ACK")
}

fn fail(why: &str) -> ! {
    println!("FAIL {=str}", why);
    cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_FAILURE);
    loop {
        cortex_m::asm::wfi();
    }
}

/// `HELLO n` into `buf`, returning its length.
fn hello_line(buf: &mut [u8; 16], n: u32) -> usize {
    buf[..6].copy_from_slice(b"HELLO ");
    let mut digits = [0u8; 10];
    let mut len = 0;
    let mut v = n;
    loop {
        digits[len] = b'0' + (v % 10) as u8;
        len += 1;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    for i in 0..len {
        buf[6 + i] = digits[len - 1 - i];
    }
    6 + len
}
