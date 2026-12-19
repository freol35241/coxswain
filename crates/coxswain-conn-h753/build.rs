//! Puts memory.x on the linker search path, adds defmt's linker script,
//! and bakes in the manifest public key (D-017).
//! cortex-m-rt's link.x, flip-link, and --nmagic come from the workspace
//! root's .cargo/config.toml, staged there for this crate.
use std::env;
use std::fs;
use std::path::PathBuf;

/// The public key of crates/coxswain-manifest/tests/test_key.seed, as
/// `coxswain-manifest pubkey --key` prints it. Used unless
/// COXSWAIN_MANIFEST_PUBKEY names another; who holds a real vessel's key is
/// still open (docs/manifest-schema.md), so the bench signs with the test
/// key. The bench's manifest boot test fails if this drifts from the seed.
const TEST_PUBKEY_HEX: &str = "55c630671ee92a9e1157a9062225a17eed77a9fe16a58e167826d74682872179";

fn main() {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy("memory.x", out_dir.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out_dir.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rustc-link-arg=-Tdefmt.x");

    println!("cargo:rerun-if-env-changed=COXSWAIN_MANIFEST_PUBKEY");
    let configured = env::var("COXSWAIN_MANIFEST_PUBKEY").ok();
    let hex = configured.as_deref().unwrap_or(TEST_PUBKEY_HEX);
    let key = parse_key(hex).unwrap_or_else(|| {
        panic!("COXSWAIN_MANIFEST_PUBKEY must be 64 hex digits (32 bytes), got {hex:?}")
    });
    fs::write(
        out_dir.join("manifest_pubkey.rs"),
        format!(
            "/// The key manifest blobs must be signed with (D-017).\n\
             pub const MANIFEST_PUBKEY: [u8; 32] = {key:?};\n\
             /// True when MANIFEST_PUBKEY is the committed test key.\n\
             pub const MANIFEST_PUBKEY_IS_TEST: bool = {};\n",
            configured.is_none(),
        ),
    )
    .unwrap();
}

fn parse_key(hex: &str) -> Option<[u8; 32]> {
    let hex = hex.trim();
    if hex.len() != 64 {
        return None;
    }
    let mut key = [0u8; 32];
    for (byte, pair) in key.iter_mut().zip(hex.as_bytes().chunks(2)) {
        *byte = u8::from_str_radix(std::str::from_utf8(pair).ok()?, 16).ok()?;
    }
    Some(key)
}
