//! Puts memory.x on the linker search path and adds defmt's linker script.
//! cortex-m-rt's link.x, flip-link, and --nmagic come from the workspace
//! root's .cargo/config.toml, staged there for this crate.
use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy("memory.x", out_dir.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out_dir.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rustc-link-arg=-Tdefmt.x");
}
