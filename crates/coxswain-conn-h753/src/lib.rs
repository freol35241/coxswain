//! Board support shared by the bring-up binaries in src/bin.
#![no_std]

/// Core clock the configuration below produces, for converting DWT cycle
/// counts to time.
pub const SYSCLK_HZ: u32 = 400_000_000;

/// 400 MHz from the internal oscillator: HSI 64 MHz / 4 * 50 = 800 MHz VCO,
/// /2 for the core. HSI rather than HSE because the NUCLEO's 8 MHz HSE is the
/// ST-LINK's MCO output, which depends on solder-bridge settings; the board
/// spec is an output (D-016), so the first rung takes no dependency on them.
/// 400 MHz needs VOS1 only; 480 MHz needs VOS0 and revision V silicon.
pub fn clocks() -> embassy_stm32::Config {
    use embassy_stm32::rcc::*;

    let mut config = embassy_stm32::Config::default();
    config.rcc.hsi = Some(HSIPrescaler::DIV1);
    config.rcc.csi = true;
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL50,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV8),
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.apb3_pre = APBPrescaler::DIV2;
    config.rcc.apb4_pre = APBPrescaler::DIV2;
    config.rcc.voltage_scale = VoltageScale::Scale1;
    config
}

/// Boot-time manifest bank selection (D-013, D-017) over the H7's flash.
pub mod helm;
pub mod boot {
    use coxswain_manifest::{CompiledManifest, ReadError, Selection};

    include!(concat!(env!("OUT_DIR"), "/manifest_pubkey.rs"));

    /// Manifest bank A: the first 128 KiB sector of flash bank 2, which
    /// memory.x leaves out of the program's FLASH region. One sector per
    /// bank, so either can be erased and rewritten without touching the
    /// other.
    pub const BANK_A: usize = 0x0810_0000;
    /// Manifest bank B: the second sector of flash bank 2.
    pub const BANK_B: usize = 0x0812_0000;
    /// One H7 flash sector.
    pub const BANK_LEN: usize = 128 * 1024;

    /// Reads both banks in place and picks one (see
    /// `coxswain_manifest::select`), decoding into `manifest`. Pass a slot
    /// in a static: the manifest is ~16 KiB and the decode alone needs
    /// tens of KiB of stack.
    pub fn select(manifest: &mut Option<CompiledManifest>) -> Selection {
        // SAFETY: both ranges are internal flash, always mapped and readable
        // on the STM32H753; nothing in this firmware writes flash, so the
        // bytes cannot change while borrowed.
        let (a, b) = unsafe {
            (
                core::slice::from_raw_parts(BANK_A as *const u8, BANK_LEN),
                core::slice::from_raw_parts(BANK_B as *const u8, BANK_LEN),
            )
        };
        coxswain_manifest::select(a, b, &MANIFEST_PUBKEY, manifest)
    }

    /// Lowercase hex of a 32-byte hash. The result is always ASCII.
    pub fn hex(bytes: &[u8; 32]) -> [u8; 64] {
        const DIGITS: &[u8; 16] = b"0123456789abcdef";
        let mut out = [0u8; 64];
        for (pair, byte) in out.chunks_exact_mut(2).zip(bytes) {
            pair[0] = DIGITS[usize::from(byte >> 4)];
            pair[1] = DIGITS[usize::from(byte & 0x0f)];
        }
        out
    }

    /// A short, stable name for each rejection, for logs and the bench test.
    pub fn reason(e: ReadError) -> &'static str {
        match e {
            ReadError::Truncated => "truncated",
            ReadError::BadMagic => "bad-magic",
            ReadError::BadVersion(_) => "bad-version",
            ReadError::BadCrc => "bad-crc",
            ReadError::BadSignature => "bad-signature",
            ReadError::Decode => "decode",
        }
    }
}

/// Why the chip last reset, from RCC_RSR (RM0433 8.7.36).
pub mod reset {
    use embassy_stm32::pac::RCC;

    #[derive(Copy, Clone, Debug, PartialEq, Eq, defmt::Format)]
    pub enum Cause {
        /// IWDG1 expired: the firmware stopped feeding it. Boots into safe
        /// mode once there are outputs to make safe (TASKS Phase 8, D-027).
        IndependentWatchdog,
        WindowWatchdog,
        /// An illegal Stop or Standby entry.
        LowPower,
        /// SYSRESETREQ: a debug probe's reset, or the firmware's own.
        Software,
        PowerOn,
        Brownout,
        /// NRST pulled low from outside, such as the NUCLEO's reset button.
        Pin,
        /// No flag set: the flags were cleared and nothing reset since.
        Unknown,
    }

    impl Cause {
        /// A short, stable name for logs and the bench test.
        pub fn name(self) -> &'static str {
            match self {
                Self::IndependentWatchdog => "iwdg",
                Self::WindowWatchdog => "wwdg",
                Self::LowPower => "low-power",
                Self::Software => "software",
                Self::PowerOn => "power-on",
                Self::Brownout => "brownout",
                Self::Pin => "pin",
                Self::Unknown => "unknown",
            }
        }
    }

    /// Reads the reset cause and clears the flags, so the next boot sees only
    /// its own reset. Call once, early in boot.
    ///
    /// The flags accumulate until cleared, and several are set together:
    /// every internal reset also drives NRST, setting the pin flag, and a
    /// power-on sets the brownout flag too. So the most specific cause wins.
    pub fn take_cause() -> Cause {
        let rsr = RCC.rsr().read();
        let cause = if rsr.iwdg1rstf() {
            Cause::IndependentWatchdog
        } else if rsr.wwdg1rstf() {
            Cause::WindowWatchdog
        } else if rsr.lpwrrstf() {
            Cause::LowPower
        } else if rsr.sftrstf() {
            Cause::Software
        } else if rsr.porrstf() {
            Cause::PowerOn
        } else if rsr.borrstf() {
            Cause::Brownout
        } else if rsr.pinrstf() {
            Cause::Pin
        } else {
            Cause::Unknown
        };
        RCC.rsr().modify(|w| w.set_rmvf(true));
        cause
    }
}

/// A crash's last words (D-046): what a panic or a hard fault was, kept in
/// RAM that a reset leaves alone, for the next boot to publish. The node
/// then has no network to say it on: a crash ends in a watchdog reset.
///
/// The record sits in `.uninit`, which cortex-m-rt neither zeroes nor
/// loads. After a power-on it holds whatever the SRAM came up with, so a
/// magic number and a checksum tell a record from noise.
pub mod last_words {
    use core::mem::MaybeUninit;
    use core::ptr::{addr_of, addr_of_mut};

    use coxswain_keelson_wire::Text;

    /// The longest message kept; longer ones are cut, ending in `...`.
    pub const MAX: usize = 160;
    const MAGIC: u32 = 0x4c57_5244; // "LWRD"

    #[derive(Copy, Clone)]
    #[repr(C)]
    struct Record {
        magic: u32,
        len: u32,
        uptime_ms: u64,
        /// Unix seconds, if the wall clock was synced; else `i64::MIN`.
        wall_s: i64,
        text: [u8; MAX],
        check: u32,
    }

    impl Record {
        fn checksum(&self) -> u32 {
            // FNV-1a over everything before `check`.
            let mut h: u32 = 0x811c_9dc5;
            let mut eat = |bytes: &[u8]| {
                for &b in bytes {
                    h = (h ^ u32::from(b)).wrapping_mul(0x0100_0193);
                }
            };
            eat(&self.magic.to_le_bytes());
            eat(&self.len.to_le_bytes());
            eat(&self.uptime_ms.to_le_bytes());
            eat(&self.wall_s.to_le_bytes());
            eat(&self.text);
            h
        }
    }

    #[unsafe(link_section = ".uninit.LAST_WORDS")]
    static mut RECORD: MaybeUninit<Record> = MaybeUninit::uninit();

    /// What the previous boot said before it went.
    pub struct Words {
        pub uptime_ms: u64,
        pub wall_s: Option<i64>,
        pub text: Text<MAX>,
    }

    fn pending() -> bool {
        // SAFETY: plain old data, read whole; any bit pattern is a valid
        // `Record`, and only the checksum decides whether it is one.
        let r = unsafe { addr_of!(RECORD).cast::<Record>().read_volatile() };
        r.magic == MAGIC && r.check == r.checksum() && r.len as usize <= MAX
    }

    /// Keeps the crash's words, unless some are already kept: a panic ends
    /// in a hard fault, whose handler must not overwrite the panic's.
    /// Called with interrupts off, from the panic or fault handler only.
    pub fn keep(uptime_ms: u64, wall_s: Option<i64>, what: core::fmt::Arguments<'_>) {
        if pending() {
            return;
        }
        let text = Text::<MAX>::truncated(what);
        let mut r = Record {
            magic: MAGIC,
            len: text.as_str().len() as u32,
            uptime_ms,
            wall_s: wall_s.unwrap_or(i64::MIN),
            text: [0; MAX],
            check: 0,
        };
        r.text[..text.as_str().len()].copy_from_slice(text.as_str().as_bytes());
        r.check = r.checksum();
        // SAFETY: single core, interrupts off, and nothing else writes it.
        unsafe { addr_of_mut!(RECORD).cast::<Record>().write_volatile(r) };
    }

    /// The previous boot's last words, if it left any; cleared, so they are
    /// said once. Call once, early in boot.
    pub fn take() -> Option<Words> {
        if !pending() {
            return None;
        }
        // SAFETY: as in `pending`; boot runs before anything else could
        // touch it.
        let r = unsafe { addr_of!(RECORD).cast::<Record>().read_volatile() };
        unsafe { addr_of_mut!(RECORD).cast::<u32>().write_volatile(0) };
        let text = core::str::from_utf8(&r.text[..r.len as usize]).unwrap_or("(not UTF-8)");
        Some(Words {
            uptime_ms: r.uptime_ms,
            wall_s: (r.wall_s != i64::MIN).then_some(r.wall_s),
            text: Text::truncated(format_args!("{text}")),
        })
    }

    /// Ends a crash as panic-probe does: a hard fault, which a debug probe
    /// catches and which otherwise spins until the watchdog resets.
    pub fn hard_fault() -> ! {
        const SHCSR: *mut u32 = 0xE000_ED24usize as _;
        const USGFAULTENA: u32 = 1 << 18;
        // SAFETY: clearing UsageFault enable escalates the `udf` below to a
        // hard fault; nothing else uses UsageFault.
        unsafe {
            let shcsr = SHCSR.read_volatile();
            SHCSR.write_volatile(shcsr & !USGFAULTENA);
        }
        cortex_m::asm::udf()
    }
}

/// USART3, which the NUCLEO wires to its ST-LINK's virtual COM port: the
/// HIL bench's actuator link to the host (D-047), port `usart3` in the
/// manifest. Interrupt-driven and buffered both ways, so a writer never
/// waits on the wire unless its buffer is full.
pub mod usart3 {
    use embassy_stm32::peripherals::{PD8, PD9, USART3};
    use embassy_stm32::usart::{self, BufferedUart};
    use embassy_stm32::{Peri, bind_interrupts};

    bind_interrupts!(struct Irqs {
        USART3 => usart::BufferedInterruptHandler<USART3>;
    });

    /// 8N1 at `baud`, on PD9 (RX) and PD8 (TX).
    pub fn open(
        usart: Peri<'static, USART3>,
        rx: Peri<'static, PD9>,
        tx: Peri<'static, PD8>,
        baud: u32,
        tx_buf: &'static mut [u8],
        rx_buf: &'static mut [u8],
    ) -> Result<BufferedUart<'static>, usart::ConfigError> {
        let mut config = usart::Config::default();
        config.baudrate = baud;
        BufferedUart::new(usart, rx, tx, tx_buf, rx_buf, Irqs, config)
    }
}

/// The independent watchdog (IWDG1), clocked from the LSI and so
/// independent of the main clock tree.
pub mod watchdog {
    use embassy_stm32::Peri;
    use embassy_stm32::pac::DBGMCU;
    use embassy_stm32::peripherals::IWDG1;
    use embassy_stm32::wdg::IndependentWatchdog;

    /// The timeout when no manifest gives one (`conn_node.watchdog_ms`):
    /// five 100 ms control ticks.
    pub const DEFAULT_TIMEOUT_MS: u32 = 500;

    /// Starts IWDG1 with `timeout_ms`, which the manifest compiler keeps
    /// within 101..=32 768 ms. Once started it cannot be stopped short of a
    /// reset; call `pet` at least every `timeout_ms`.
    ///
    /// Frozen while a debugger halts the core. The bench halts it to flash
    /// and at the end of every run (a semihosting exit leaves it halted),
    /// and a watchdog firing then left a stale reset flag for the next boot
    /// to misread, or reset the chip under the probe mid-connect. Without a
    /// debugger the core is never halted, so this changes nothing in
    /// service.
    pub fn start(
        iwdg: Peri<'static, IWDG1>,
        timeout_ms: u32,
    ) -> IndependentWatchdog<'static, IWDG1> {
        DBGMCU.apb4fzr1().modify(|w| w.set_iwdg1(true));
        let mut wdg = IndependentWatchdog::new(iwdg, timeout_ms * 1000);
        wdg.unleash();
        wdg
    }
}

/// How the conn node boots, from the reset cause and the manifest banks.
pub mod node {
    use coxswain_contract::{ConnGrantDefault, VesselConfig};
    use coxswain_manifest::{CompiledManifest, Selection};

    use crate::reset::Cause;

    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum Mode {
        Normal,
        /// The supervisor never grants the conn to autonomy (D-013).
        Safe(SafeReason),
    }

    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum SafeReason {
        /// Neither manifest bank verified.
        NoManifest,
        /// The last reset was the watchdog's: the previous boot hung. Safe
        /// even with a valid manifest (TASKS Phase 8).
        WatchdogReset,
    }

    impl Mode {
        /// A short, stable name for logs and the bench test.
        pub fn name(self) -> &'static str {
            match self {
                Self::Normal => "normal",
                Self::Safe(SafeReason::NoManifest) => "safe reason=no-manifest",
                Self::Safe(SafeReason::WatchdogReset) => "safe reason=watchdog-reset",
            }
        }
    }

    pub fn mode(cause: Cause, selection: &Selection) -> Mode {
        match selection {
            Selection::SafeMode { .. } => Mode::Safe(SafeReason::NoManifest),
            Selection::Active { .. } if cause == Cause::IndependentWatchdog => {
                Mode::Safe(SafeReason::WatchdogReset)
            }
            Selection::Active { .. } => Mode::Normal,
        }
    }

    /// The config the estimator and supervisor run on. In safe mode the
    /// conn starts unheld whatever the manifest says
    /// (`conn_grant_default`), so autonomy is never granted at boot.
    /// Nothing on the H7 can request the conn yet; when claimant traffic
    /// arrives, safe mode must gate it there too.
    pub fn vessel_config(manifest: &CompiledManifest, mode: Mode) -> VesselConfig {
        let mut cfg = manifest.config;
        if mode != Mode::Normal {
            cfg.supervisor.conn_grant_default = ConnGrantDefault::None;
        }
        cfg
    }
}

/// The defmt RTT channel the probe reads.
pub mod rtt {
    /// Spins until a host has attached to RTT, so no tick line is lost.
    ///
    /// defmt-rtt starts its up channel in non-blocking mode, dropping writes
    /// that do not fit its buffer, and `probe-rs run` only finds the control
    /// block after the firmware is already running: a ~1 KB tick line every
    /// ~1 ms overflows the buffer before the host attaches, and the first few
    /// ticks vanish (3 to 9 on the bench). The same after a reset with the
    /// probe attached: probe-rs re-attaches only once the new boot has set the
    /// control block up again. On attaching, probe-rs switches the
    /// channel to block-if-full, the same flag defmt-rtt reads as "host
    /// connected"; from then on writes wait for the host instead of dropping.
    /// The flags word sits at a fixed offset in the SEGGER RTT control block:
    /// 16-byte id, max_up and max_down (u32 each), then up channel 0's name,
    /// buffer, size, write and read (u32 each) before its flags.
    pub fn wait_for_host() {
        const UP0_FLAGS_OFFSET: usize = 16 + 4 + 4 + 5 * 4;
        const MODE_MASK: u32 = 0b11;
        const MODE_BLOCK_IF_FULL: u32 = 2;

        unsafe extern "C" {
            static _SEGGER_RTT: u8;
        }
        let flags = (&raw const _SEGGER_RTT)
            .wrapping_add(UP0_FLAGS_OFFSET)
            .cast::<u32>();
        // SAFETY: defmt-rtt defines _SEGGER_RTT with the layout above, and the
        // flags word is an aligned u32 the probe writes over the debug port.
        while unsafe { flags.read_volatile() } & MODE_MASK != MODE_BLOCK_IF_FULL {}
    }
}

/// Ethernet on the NUCLEO-H753ZI: the on-board LAN8742A PHY over RMII.
pub mod net {
    use embassy_net::{Ipv4Address, Ipv4Cidr, StaticConfigV4};
    use embassy_stm32::eth::{self, Ethernet, GenericPhy, PacketQueue, Sma};
    use embassy_stm32::peripherals::{
        ETH, ETH_SMA, PA1, PA2, PA7, PB13, PC1, PC4, PC5, PG11, PG13,
    };
    use embassy_stm32::{Peri, bind_interrupts};

    bind_interrupts!(struct Irqs {
        ETH => eth::InterruptHandler;
    });

    /// The factory network (D-045), for a board whose manifest declares
    /// none, or that has no manifest: the bench's point-to-point link to
    /// the host's second Ethernet port. Static, as a vessel's conn node is:
    /// no DHCP server is assumed on a boat's network.
    pub const BOARD: Ipv4Address = Ipv4Address::new(10, 10, 20, 2);
    pub const HOST: Ipv4Address = Ipv4Address::new(10, 10, 20, 1);
    pub const PREFIX_LEN: u8 = 24;
    /// The factory router: zenohd on the bench host.
    pub const ROUTER: &str = "tcp/10.10.20.1:7447";

    /// The manifest's network, or the factory one.
    pub fn config(network: Option<&coxswain_manifest::NetworkEntry>) -> embassy_net::Config {
        let (address, prefix_len, gateway) = match network {
            Some(n) => (
                Ipv4Address::from(n.address),
                n.prefix_len,
                n.gateway.map(Ipv4Address::from),
            ),
            None => (BOARD, PREFIX_LEN, None),
        };
        embassy_net::Config::ipv4_static(StaticConfigV4 {
            address: Ipv4Cidr::new(address, prefix_len),
            gateway,
            dns_servers: Default::default(),
        })
    }

    pub type Device = Ethernet<'static, ETH, GenericPhy<Sma<'static, ETH_SMA>>>;

    /// The Ethernet pins and peripherals, as the NUCLEO-H753ZI wires them.
    pub struct Pins {
        pub eth: Peri<'static, ETH>,
        pub sma: Peri<'static, ETH_SMA>,
        pub ref_clk: Peri<'static, PA1>,
        pub mdio: Peri<'static, PA2>,
        pub crs_dv: Peri<'static, PA7>,
        pub mdc: Peri<'static, PC1>,
        pub rx_d0: Peri<'static, PC4>,
        pub rx_d1: Peri<'static, PC5>,
        pub tx_en: Peri<'static, PG11>,
        pub tx_d0: Peri<'static, PG13>,
        pub tx_d1: Peri<'static, PB13>,
    }

    /// Brings the MAC and PHY up. Call once: the packet queue is a single
    /// static, and a second call panics.
    pub fn device(pins: Pins) -> Device {
        // DMA descriptors and buffers. A static, so in AXI SRAM (memory.x),
        // which the Ethernet DMA can reach; it cannot address DTCM.
        let queue = cortex_m::singleton!(: PacketQueue<4, 4> = PacketQueue::new())
            .expect("net::device called twice");
        Ethernet::new(
            queue,
            pins.eth,
            Irqs,
            pins.ref_clk,
            pins.crs_dv,
            pins.rx_d0,
            pins.rx_d1,
            pins.tx_d0,
            pins.tx_d1,
            pins.tx_en,
            mac_address(),
            pins.sma,
            pins.mdio,
            pins.mdc,
        )
    }

    /// A locally administered unicast MAC (first octet 0x02) folded from
    /// the chip's 96-bit unique id, so each board keeps one address across
    /// boots without one being assigned.
    pub fn mac_address() -> [u8; 6] {
        let id = embassy_stm32::uid::uid();
        let mut mac = [0x02, 0, 0, 0, 0, 0];
        for (i, byte) in id.iter().enumerate() {
            mac[1 + i % 5] ^= byte;
        }
        mac
    }

    /// The network stack's random seed (TCP sequence numbers, ephemeral
    /// ports), from the unique id. Not secret: the network is trusted
    /// (D-034). Distinct per board, which is what the seed is for.
    pub fn seed() -> u64 {
        let id = embassy_stm32::uid::uid();
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for byte in id {
            h = (h ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
        h
    }
}

/// Entropy for the one consumer that needs it: zenoh-nostd's session id,
/// which it draws through `getrandom`. Seeded once at boot from the H7's
/// hardware RNG, then stretched with SplitMix64. A per-boot id is all Zenoh
/// asks for; nothing here is a secret (the network is trusted, D-034).
pub mod entropy {
    use core::cell::Cell;

    use critical_section::Mutex;
    use embassy_stm32::peripherals::RNG;
    use embassy_stm32::rng::{self, Rng};
    use embassy_stm32::{Peri, bind_interrupts};

    bind_interrupts!(struct Irqs {
        HASH_RNG => rng::InterruptHandler<RNG>;
    });

    static STATE: Mutex<Cell<Option<u64>>> = Mutex::new(Cell::new(None));

    /// Seeds the generator from the hardware RNG. Call once at boot, before
    /// anything opens a zenoh session.
    pub fn seed(rng: Peri<'static, RNG>) {
        let seed = Rng::new(rng, Irqs).next_u64();
        critical_section::with(|cs| STATE.borrow(cs).set(Some(seed)));
    }

    fn fill(dest: &mut [u8]) -> Result<(), getrandom::Error> {
        critical_section::with(|cs| {
            let cell = STATE.borrow(cs);
            let mut state = cell.get().ok_or(getrandom::Error::UNSUPPORTED)?;
            for chunk in dest.chunks_mut(8) {
                state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
                let mut z = state;
                z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
                z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
                z ^= z >> 31;
                chunk.copy_from_slice(&z.to_le_bytes()[..chunk.len()]);
            }
            cell.set(Some(state));
            Ok(())
        })
    }

    getrandom::register_custom_getrandom!(fill);
}

/// zenoh-nostd over embassy-net (D-043): TCP links for one zenoh session at
/// a time, the uplink toward the vessel's router (or, on the bench, a host
/// peer).
/// Written here rather than taken from zenoh-nostd's own embassy platform
/// crate, which pins an older embassy-net than this firmware's.
pub mod uplink {
    use core::cell::{Cell, UnsafeCell};
    use core::net::SocketAddr;

    use core::mem::MaybeUninit;
    use embassy_net::tcp::{TcpReader, TcpSocket, TcpWriter};
    use embassy_net::{IpAddress, IpEndpoint, Stack};
    use embedded_io_async::{Read, Write};
    use zenoh_nostd::platform::{
        Endpoint, LinkError, ZLink, ZLinkInfo, ZLinkManager, ZLinkRx, ZLinkTx,
    };
    use zenoh_nostd::session::zenoh::storage::RawOrBox;

    use zenoh_nostd::session::{
        FixedCapacityGetCallbacks, FixedCapacityQueryableCallbacks, FixedCapacitySubCallbacks,
        Resources, Session, SessionBuilder, TransportLinkManager, ZSessionConfig,
    };

    /// zenoh's batch size on this link, and the size of each TCP buffer.
    pub const MTU: usize = 2048;

    /// One TCP connection's buffers, in a static: a link borrows them for
    /// as long as it lives, and zenoh-nostd's session resources hold the
    /// link, so the borrow must not tie the link to anything shorter.
    struct Slot {
        rx: UnsafeCell<[u8; MTU]>,
        tx: UnsafeCell<[u8; MTU]>,
        in_use: Cell<bool>,
    }

    /// One TCP connection at a time, reused across reconnects: a link takes
    /// the buffers and gives them back when it is dropped.
    pub struct TcpLinkManager {
        stack: Stack<'static>,
        slot: &'static Slot,
    }

    impl TcpLinkManager {
        /// Call once: the buffers are a single static, and a second call
        /// panics.
        pub fn new(stack: Stack<'static>) -> Self {
            let slot = cortex_m::singleton!(: Slot = Slot {
                rx: UnsafeCell::new([0; MTU]),
                tx: UnsafeCell::new([0; MTU]),
                in_use: Cell::new(false),
            })
            .unwrap();
            Self { stack, slot }
        }

        fn endpoint(endpoint: &Endpoint<'_>) -> Result<IpEndpoint, LinkError> {
            if endpoint.protocol().as_str() != "tcp" {
                return Err(LinkError::CouldNotParseProtocol);
            }
            match SocketAddr::try_from(endpoint.address())? {
                SocketAddr::V4(v4) => Ok(IpEndpoint::new(IpAddress::Ipv4(*v4.ip()), v4.port())),
                SocketAddr::V6(_) => Err(LinkError::CouldNotConnect),
            }
        }

        fn link(&self) -> Result<TcpLink, LinkError> {
            let slot = self.slot;
            if slot.in_use.replace(true) {
                return Err(LinkError::CouldNotConnect);
            }
            // SAFETY: in_use makes this the only borrow of the buffers until
            // the TcpLink holding it drops, which drops the socket first and
            // only then clears in_use. Single core, thread mode only: the
            // Cell is never touched concurrently.
            let (rx, tx) = unsafe { (&mut *slot.rx.get(), &mut *slot.tx.get()) };
            Ok(TcpLink {
                socket: Some(TcpSocket::new(self.stack, rx, tx)),
                slot,
            })
        }
    }

    impl ZLinkManager for TcpLinkManager {
        type Link<'a>
            = TcpLink
        where
            Self: 'a;

        async fn connect(&self, endpoint: Endpoint<'_>) -> Result<TcpLink, LinkError> {
            let remote = Self::endpoint(&endpoint)?;
            let mut link = self.link()?;
            let socket = link.socket();
            socket
                .connect(remote)
                .await
                .map_err(|_| LinkError::CouldNotConnect)?;
            socket.set_nagle_enabled(false);
            Ok(link)
        }

        async fn listen(&self, endpoint: Endpoint<'_>) -> Result<TcpLink, LinkError> {
            let local = Self::endpoint(&endpoint)?;
            let mut link = self.link()?;
            let socket = link.socket();
            socket
                .accept(local)
                .await
                .map_err(|_| LinkError::CouldNotConnect)?;
            socket.set_nagle_enabled(false);
            Ok(link)
        }
    }

    pub struct TcpLink {
        /// Always Some until drop, which takes it to drop it before
        /// releasing the buffers.
        socket: Option<TcpSocket<'static>>,
        slot: &'static Slot,
    }

    impl TcpLink {
        fn socket(&mut self) -> &mut TcpSocket<'static> {
            self.socket.as_mut().expect("socket present until drop")
        }
    }

    impl Drop for TcpLink {
        fn drop(&mut self) {
            if let Some(mut socket) = self.socket.take() {
                // RST to the peer if the connection is still up; the stack
                // forgets the socket when it drops.
                socket.abort();
            }
            self.slot.in_use.set(false);
        }
    }

    pub struct TcpLinkTx<'a>(TcpWriter<'a>);
    pub struct TcpLinkRx<'a>(TcpReader<'a>);

    macro_rules! streamed_link_info {
        ($($ty:ty),*) => {$(
            impl ZLinkInfo for $ty {
                fn mtu(&self) -> u16 {
                    MTU as u16
                }
                fn is_streamed(&self) -> bool {
                    true
                }
            }
        )*};
    }
    streamed_link_info!(TcpLink, TcpLinkTx<'_>, TcpLinkRx<'_>);

    async fn write_all(w: &mut impl Write, buf: &[u8]) -> Result<(), LinkError> {
        w.write_all(buf).await.map_err(|_| LinkError::LinkTxFailed)
    }
    async fn read(r: &mut impl Read, buf: &mut [u8]) -> Result<usize, LinkError> {
        match r.read(buf).await {
            // A closed connection reads as 0 bytes; zenoh must see a failure.
            Ok(0) | Err(_) => Err(LinkError::LinkRxFailed),
            Ok(n) => Ok(n),
        }
    }
    async fn read_exact(r: &mut impl Read, buf: &mut [u8]) -> Result<(), LinkError> {
        r.read_exact(buf).await.map_err(|_| LinkError::LinkRxFailed)
    }

    impl ZLinkTx for TcpLink {
        async fn write_all(&mut self, buf: &[u8]) -> Result<(), LinkError> {
            write_all(self.socket(), buf).await
        }
    }
    impl ZLinkTx for TcpLinkTx<'_> {
        async fn write_all(&mut self, buf: &[u8]) -> Result<(), LinkError> {
            write_all(&mut self.0, buf).await
        }
    }
    impl ZLinkRx for TcpLink {
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, LinkError> {
            read(self.socket(), buf).await
        }
        async fn read_exact(&mut self, buf: &mut [u8]) -> Result<(), LinkError> {
            read_exact(self.socket(), buf).await
        }
    }
    impl ZLinkRx for TcpLinkRx<'_> {
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, LinkError> {
            read(&mut self.0, buf).await
        }
        async fn read_exact(&mut self, buf: &mut [u8]) -> Result<(), LinkError> {
            read_exact(&mut self.0, buf).await
        }
    }

    impl ZLink for TcpLink {
        type Tx<'b> = TcpLinkTx<'b>;
        type Rx<'b> = TcpLinkRx<'b>;

        fn split(&mut self) -> (TcpLinkTx<'_>, TcpLinkRx<'_>) {
            let (rx, tx) = self.socket().split();
            (TcpLinkTx(tx), TcpLinkRx(rx))
        }
    }

    /// The session's configuration: buffer sizes and callback capacities
    /// (the sizes zenoh-nostd's own examples use on a microcontroller).
    pub struct Config {
        transports: TransportLinkManager<TcpLinkManager>,
    }

    impl Config {
        /// Needs `entropy::seed` first: the session id is drawn here.
        pub fn new(links: TcpLinkManager) -> Self {
            Self {
                transports: links.into(),
            }
        }
    }

    impl ZSessionConfig for Config {
        type LinkManager = TcpLinkManager;
        type Buff = [u8; MTU];
        type SubCallbacks<'res> = FixedCapacitySubCallbacks<'res, 8, RawOrBox<56>, RawOrBox<600>>;
        type GetCallbacks<'res> = FixedCapacityGetCallbacks<'res, 8, RawOrBox<1>, RawOrBox<32>>;
        type QueryableCallbacks<'res> =
            FixedCapacityQueryableCallbacks<'res, Self, 8, RawOrBox<32>, RawOrBox<952>>;

        fn transports(&self) -> &TransportLinkManager<TcpLinkManager> {
            &self.transports
        }

        fn buff(&self) -> [u8; MTU] {
            [0; MTU]
        }
    }

    /// Static storage for one session at a time. Serving queries takes a
    /// `'static` session (zenoh-nostd), but the uplink opens a new one on
    /// every reconnect, and a session must be dropped to give its TCP
    /// socket and link buffers back: zenoh-nostd's own static builder can
    /// be used once only and never drops. This one is opened, closed, and
    /// opened again.
    pub struct SessionSlot {
        resources: UnsafeCell<MaybeUninit<Resources<'static, Config>>>,
        session: UnsafeCell<MaybeUninit<Session<'static, Config>>>,
    }

    // SAFETY: only the uplink task touches it (see `open`).
    unsafe impl Sync for SessionSlot {}

    impl Default for SessionSlot {
        fn default() -> Self {
            Self::new()
        }
    }

    impl SessionSlot {
        pub const fn new() -> Self {
            Self {
                resources: UnsafeCell::new(MaybeUninit::uninit()),
                session: UnsafeCell::new(MaybeUninit::uninit()),
            }
        }

        /// Connects a session in the slot.
        ///
        /// # Safety
        ///
        /// One task only, and one session at a time: after a successful
        /// open, `close` must be called before the next `open`, and nothing
        /// that borrows the session (a query, a future, a subscriber) may
        /// be alive when it is.
        pub async unsafe fn open(
            &'static self,
            config: &'static Config,
            endpoint: Endpoint<'_>,
        ) -> Option<&'static Session<'static, Config>> {
            // SAFETY: the slot is empty (the caller's contract), so these
            // are the only references to it.
            let resources = unsafe { (*self.resources.get()).write(Resources::default()) };
            match SessionBuilder::new(resources, config)
                .connect(endpoint)
                .await
            {
                Ok(session) => Some(unsafe { (*self.session.get()).write(session) }),
                Err(_) => {
                    // SAFETY: the failed builder borrowed the resources
                    // only for the attempt.
                    unsafe { (*self.resources.get()).assume_init_drop() };
                    None
                }
            }
        }

        /// Drops the open session and its resources, which gives the link
        /// back.
        ///
        /// # Safety
        ///
        /// After a successful `open` only, with nothing borrowing the
        /// session left (see `open`).
        pub unsafe fn close(&'static self) {
            // SAFETY: both are initialized and unborrowed (the caller's
            // contract); the session borrows the resources, so it goes
            // first.
            unsafe {
                (*self.session.get()).assume_init_drop();
                (*self.resources.get()).assume_init_drop();
            }
        }
    }
}
