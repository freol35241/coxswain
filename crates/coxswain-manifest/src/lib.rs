//! Vessel manifest: TOML in, signed postcard blob out (D-013, D-017).
//!
//! Default build is the no_std blob reader the conn node firmware uses.
//! The "std" feature adds TOML parsing, validation, compilation onto
//! `coxswain_contract::VesselConfig` (D-022), signing, and the host tool.
#![cfg_attr(not(feature = "std"), no_std)]

mod blob;
mod types;

pub use blob::{Bank, ReadError, Selection, manifest_hash, read, read_bank, read_into, select};
pub use types::{
    ActuatorFailsafe, ActuatorFunction, ActuatorNodeEntry, BusEntry, BusKind, ChecksumMode,
    CompiledManifest, ConnNodeEntry, EffectorEntry, EffectorOutput, FixedStr32, HelmEntry,
    KeelsonEntry, LogLevel, NetworkEntry, Nmea0183Quirks, Nmea2000Quirks, PwmCalibration,
    RcClaimantEntry, RcEntry, SCHEMA_VERSION, SensorEntry, SocketV4, StationEntry,
};

#[cfg(feature = "std")]
mod compile;
#[cfg(feature = "std")]
mod toml_model;

#[cfg(feature = "std")]
pub use blob::{public_key, write};
#[cfg(feature = "std")]
pub use compile::{CompileError, ValidateError, compile, validate};
