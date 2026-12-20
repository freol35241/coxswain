//! Bring-up rung: Ethernet. Brings the PHY and the network stack up on the
//! static bench address (`net::BOARD`), then sends `HELLO n` over UDP to
//! the host once a second until the host answers `ACK`. The host also pings
//! the board meanwhile, which the stack answers on its own. Ends with
//! `DONE` and a semihosting exit, or a failing exit after `GIVE_UP_AFTER`
//! hellos with no answer.
#![no_std]
#![no_main]

use defmt::{println, warn};
use embassy_executor::Spawner;
use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{IpEndpoint, Runner, StackResources};
use embassy_time::{Duration, with_timeout};
use {defmt_rtt as _, panic_probe as _};

use coxswain_conn_h753::{clocks, net, rtt};

/// The UDP port the board sends from and the host listens on.
const PORT: u16 = 47_800;
const GIVE_UP_AFTER: u32 = 60;

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, net::Device>) -> ! {
    runner.run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(clocks());
    rtt::wait_for_host();

    let mac = net::mac_address();
    println!(
        "MAC {=u8:02x}:{=u8:02x}:{=u8:02x}:{=u8:02x}:{=u8:02x}:{=u8:02x}",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    );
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
    let resources = cortex_m::singleton!(: StackResources<2> = StackResources::new()).unwrap();
    let (stack, runner) = embassy_net::new(device, net::config(None), resources, net::seed());
    spawner.spawn(net_task(runner).unwrap());

    stack.wait_link_up().await;
    println!("LINK up");
    stack.wait_config_up().await;
    println!("NET addr={}/{=u8}", net::BOARD, net::PREFIX_LEN);

    let rx_meta = cortex_m::singleton!(: [PacketMetadata; 4] = [PacketMetadata::EMPTY; 4]).unwrap();
    let rx_buf = cortex_m::singleton!(: [u8; 512] = [0; 512]).unwrap();
    let tx_meta = cortex_m::singleton!(: [PacketMetadata; 4] = [PacketMetadata::EMPTY; 4]).unwrap();
    let tx_buf = cortex_m::singleton!(: [u8; 512] = [0; 512]).unwrap();
    let mut socket = UdpSocket::new(stack, rx_meta, rx_buf, tx_meta, tx_buf);
    socket.bind(PORT).unwrap();
    let host = IpEndpoint::new(net::HOST.into(), PORT);

    let mut line = [0u8; 16];
    for n in 1..=GIVE_UP_AFTER {
        let len = hello(&mut line, n);
        if let Err(e) = socket.send_to(&line[..len], host).await {
            warn!("send HELLO {}: {}", n, e);
        }
        let reply = with_timeout(
            Duration::from_secs(1),
            socket.recv_from_with(|data, meta| (data == b"ACK", meta.endpoint)),
        )
        .await;
        if let Ok((true, from)) = reply {
            println!("ACK from={} after={=u32}", from, n);
            println!("DONE");
            cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_SUCCESS);
        }
    }
    println!("FAIL no ACK after {=u32} hellos", GIVE_UP_AFTER);
    cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_FAILURE);
    loop {
        cortex_m::asm::wfi();
    }
}

/// `HELLO n` into `buf`, returning its length.
fn hello(buf: &mut [u8; 16], n: u32) -> usize {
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
