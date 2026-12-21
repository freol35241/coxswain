//! Helpers the integration tests share: spawning tools with captured
//! output, and building, flashing and running crates/coxswain-conn-h753's
//! binaries on the NUCLEO-H753ZI. Each test file compiles this module on its
//! own and uses only part of it.
#![allow(dead_code)]

pub mod hil;

use std::io::Read;
use std::net::{SocketAddr, UdpSocket};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

pub const BUILD_TIMEOUT: Duration = Duration::from_secs(300);
pub const PROBE_TIMEOUT: Duration = Duration::from_secs(180);
pub const H753_CHIP: &str = "STM32H753ZITx";

/// `None` (skip) unless `COXSWAIN_H753_PROBE` is set. Opt-in, not probed:
/// a debug probe on the bus does not mean the board on it may be reflashed.
pub fn require_h753(what: &str) -> Option<()> {
    if std::env::var_os("COXSWAIN_H753_PROBE").is_none() {
        eprintln!(
            "{what}: skipping the NUCLEO-H753ZI run; set COXSWAIN_H753_PROBE=1 with the board \
             attached and probe-rs on PATH to flash and run it."
        );
        return None;
    }
    Some(())
}

/// Builds one of crates/coxswain-conn-h753's binaries in release, with the
/// root .cargo/config.toml's flags left in force (flip-link and link.x are
/// that crate's real link setup), and returns the ELF's path.
pub fn build_h753_bin(bin: &str) -> PathBuf {
    build_h753(bin, &[], "target")
}

/// `build_h753_bin` with build-time bench hooks set in the environment (the
/// `conn` binary's `COXSWAIN_CONN_*`). Built into its own target directory,
/// so a bench build never sits where the production binary is expected.
pub fn build_h753_bench_bin(bin: &str, hooks: &[(&str, &str)]) -> PathBuf {
    build_h753(bin, hooks, "target/bench")
}

fn build_h753(bin: &str, env: &[(&str, &str)], target_dir: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("coxswain-conn-h753");
    let mut cmd = Command::new(env!("CARGO"));
    cmd.current_dir(&dir).envs(env.iter().copied()).args([
        "build",
        "--release",
        "--target",
        "thumbv7em-none-eabihf",
        "--target-dir",
        target_dir,
        "--bin",
        bin,
    ]);
    let (status, output) = spawn_and_capture(
        cmd,
        BUILD_TIMEOUT,
        &format!("cargo build --bin {bin} (conn-h753)"),
    );
    assert!(
        status.success(),
        "cargo build of coxswain-conn-h753 {bin} failed:\n{output}"
    );
    dir.join(target_dir)
        .join("thumbv7em-none-eabihf")
        .join("release")
        .join(bin)
}

/// Flashes and runs `elf` on the attached board; `probe-rs run` returns
/// when the firmware exits over semihosting, with its exit status.
pub fn run_on_h753(elf: &Path) -> (std::process::ExitStatus, String) {
    run_on_h753_with(elf, &[])
}

/// `run_on_h753` with extra `probe-rs run` arguments.
pub fn run_on_h753_with(elf: &Path, extra: &[&str]) -> (std::process::ExitStatus, String) {
    let mut cmd = Command::new("probe-rs");
    cmd.args(["run", "--chip", H753_CHIP]).args(extra).arg(elf);
    spawn_and_capture(cmd, PROBE_TIMEOUT, "probe-rs run")
}

/// Spawns `cmd` with piped stdout/stderr, drains both concurrently on
/// dedicated threads (a `cargo build`'s combined output can exceed the OS
/// pipe buffer, and reading only after the child exits would deadlock a
/// child still blocked on a full pipe), and waits up to `budget` before
/// killing it. Returns the exit status and the interleaved stdout+stderr.
pub fn spawn_and_capture(
    mut cmd: Command,
    budget: Duration,
    what: &str,
) -> (std::process::ExitStatus, String) {
    let mut child = cmd
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap_or_else(|e| panic!("spawn {what}: {e}"));
    let mut stdout = child.stdout.take().unwrap();
    let mut stderr = child.stderr.take().unwrap();
    let out_handle = std::thread::spawn(move || {
        let mut s = String::new();
        let _ = stdout.read_to_string(&mut s);
        s
    });
    let err_handle = std::thread::spawn(move || {
        let mut s = String::new();
        let _ = stderr.read_to_string(&mut s);
        s
    });

    let deadline = Instant::now() + budget;
    let status = loop {
        if let Some(status) = child.try_wait().expect("poll child status") {
            break status;
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            panic!("{what} timed out after {budget:?}");
        }
        std::thread::sleep(Duration::from_millis(50));
    };

    let mut out = out_handle.join().unwrap();
    out.push_str(&err_handle.join().unwrap());
    (status, out)
}

// Manifest banks, for the tests that commission the board.

/// crates/coxswain-conn-h753/src/lib.rs `boot::BANK_A` and `BANK_B`.
pub const BANK_A: u32 = 0x0810_0000;
pub const BANK_B: u32 = 0x0812_0000;

pub const EXAMPLE: &str = include_str!("../../../coxswain-manifest/tests/example.toml");
pub const RUDDERBOAT: &str = include_str!("../../../coxswain-manifest/tests/rudderboat.toml");
// The firmware's default key is this seed's public key (build.rs); a
// mismatch shows up as every case booting into safe mode.
const SEED: &[u8] = include_bytes!("../../../coxswain-manifest/tests/test_key.seed");

pub fn blob(source: &str) -> Vec<u8> {
    let manifest = coxswain_manifest::compile(source).expect("manifest compiles");
    coxswain_manifest::write(&manifest, SEED.try_into().expect("32-byte seed"))
}

/// What one bank holds for a case.
#[derive(Clone)]
pub enum Content {
    Blob(Vec<u8>),
    /// Erased flash: what a bank holds before anything is commissioned.
    Erased,
}

/// Writes `content` at `address`. probe-rs erases the whole sector it
/// touches first, so the bank's earlier contents never leak into a case:
/// for `Erased`, 32 bytes of 0xFF (one H7 flash word) erase the sector and
/// leave it reading as erased.
pub fn write_bank(dir: &Path, name: &str, address: u32, content: &Content) {
    let bytes = match content {
        Content::Blob(blob) => blob.clone(),
        Content::Erased => vec![0xFF; 32],
    };
    let path = dir.join(name);
    std::fs::write(&path, bytes).unwrap();
    let mut cmd = Command::new("probe-rs");
    cmd.args([
        "download",
        "--chip",
        H753_CHIP,
        "--binary-format",
        "bin",
        "--base-address",
        &format!("{address:#010x}"),
    ])
    .arg(&path);
    let (status, output) = spawn_and_capture(cmd, PROBE_TIMEOUT, "probe-rs download");
    assert!(
        status.success(),
        "probe-rs download to {address:#010x} failed:\n{output}"
    );
}

/// A fresh scratch directory per test process for the files a test writes.
pub fn scratch_dir(test: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("coxswain-{test}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

// zenoh on the bench network, for the tests that talk to the board over it.

/// The host's end of the bench link (crates/coxswain-conn-h753/src/lib.rs
/// `net::HOST`), where the board's uplink connects.
pub const BENCH_ZENOH_ENDPOINT: &str = "tcp/10.10.20.1:7447";

/// `None` (skip) unless `COXSWAIN_H753_ETH` is set as well: a bench with a
/// probe need not have the board's Ethernet cabled to the host.
pub fn require_h753_eth(what: &str) -> Option<()> {
    require_h753(what)?;
    if std::env::var_os("COXSWAIN_H753_ETH").is_none() {
        eprintln!(
            "{what}: skipping; set COXSWAIN_H753_ETH=1 with the board's Ethernet cabled to a \
             host port that has 10.10.20.1/24."
        );
        return None;
    }
    Some(())
}

/// A hermetic zenoh config: no scouting, no gossip, then `pairs`.
pub fn zenoh_config(pairs: &[(&str, String)]) -> zenoh::Config {
    let mut config = zenoh::Config::default();
    config
        .insert_json5("scouting/multicast/enabled", "false")
        .unwrap();
    config
        .insert_json5("scouting/gossip/enabled", "false")
        .unwrap();
    for (key, value) in pairs {
        config.insert_json5(key, value).unwrap();
    }
    config
}

/// A zenohd child, killed when dropped, pass or fail.
pub struct Zenohd(pub std::process::Child);

impl Zenohd {
    /// Starts zenohd listening on `endpoint` and returns it with a client
    /// session connected to it, once one connects.
    pub fn start(endpoint: &str) -> (Self, zenoh::Session) {
        use zenoh::Wait;
        let router = Command::new("zenohd")
            .args(["--listen", endpoint, "--no-multicast-scouting"])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .map(Zenohd)
            .expect("zenohd on PATH (see .devcontainer/postCreate.sh)");
        let deadline = Instant::now() + Duration::from_secs(10);
        let client = loop {
            match zenoh::open(zenoh_client_config(endpoint)).wait() {
                Ok(session) => break session,
                Err(e) => {
                    assert!(Instant::now() < deadline, "zenohd never became ready: {e}");
                    std::thread::sleep(Duration::from_millis(100));
                }
            }
        };
        (router, client)
    }

    /// Whether it is still running: zenohd exits if it cannot bind.
    pub fn alive(&mut self) -> bool {
        self.0.try_wait().unwrap().is_none()
    }
}

impl Drop for Zenohd {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

pub fn zenoh_client_config(endpoint: &str) -> zenoh::Config {
    zenoh_config(&[
        ("mode", "\"client\"".into()),
        ("connect/endpoints", format!("[\"{endpoint}\"]")),
    ])
}

const NTP_TO_UNIX_S: u64 = 2_208_988_800;

/// This host's time plus `offset_s`, as an NTP timestamp.
fn ntp_now(offset_s: f64) -> [u8; 8] {
    let now = SystemTime::now().duration_since(UNIX_EPOCH).unwrap()
        + Duration::from_secs_f64(offset_s.max(0.0))
        - Duration::from_secs_f64((-offset_s).max(0.0));
    let secs = (now.as_secs() + NTP_TO_UNIX_S) as u32;
    let frac = ((u64::from(now.subsec_nanos()) << 32) / 1_000_000_000) as u32;
    let mut out = [0u8; 8];
    out[..4].copy_from_slice(&secs.to_be_bytes());
    out[4..].copy_from_slice(&frac.to_be_bytes());
    out
}

/// A stratum-2 SNTP server that answers every client request until the
/// test drops the returned stop flag's last holder, recording who asked.
/// Its time is this host's plus `offset_s`: a wrong server, when not zero.
pub fn sntp_server(
    socket: UdpSocket,
    peers: Arc<Mutex<Vec<SocketAddr>>>,
    stop: Arc<()>,
    offset_s: f64,
) {
    socket
        .set_read_timeout(Some(Duration::from_millis(200)))
        .unwrap();
    let mut buf = [0u8; 128];
    while Arc::strong_count(&stop) > 1 {
        let Ok((n, peer)) = socket.recv_from(&mut buf) else {
            continue;
        };
        if n < 48 || buf[0] & 0x07 != 3 {
            continue;
        }
        peers.lock().unwrap().push(peer);
        let received = ntp_now(offset_s);
        let mut reply = [0u8; 48];
        reply[0] = 4 << 3 | 4; // LI 0, version 4, server
        reply[1] = 2;
        reply[24..32].copy_from_slice(&buf[40..48]); // originate = their transmit
        reply[32..40].copy_from_slice(&received);
        reply[40..48].copy_from_slice(&ntp_now(offset_s));
        let _ = socket.send_to(&reply, peer);
    }
}

pub fn unix_now_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs_f64()
}
