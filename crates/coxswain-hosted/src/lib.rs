//! The hosted profile's library: the core it runs (coxswain-core,
//! re-exported), and the hosted-only pieces the binary and its tests share.

pub mod control;
pub mod log;
pub mod mission;

pub use coxswain_core::*;
pub use coxswain_keelson_wire::{ConnCause, ConnChange, ConnWatch, Trigger};
