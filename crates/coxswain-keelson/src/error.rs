use core::fmt;
use std::panic::{AssertUnwindSafe, catch_unwind};

/// Wraps a subscriber or queryable callback. Zenoh runs it on the thread that
/// receives everything on its link, and a panic there would end that thread:
/// a vessel that hears no stop and loses no holder, still driving on its last
/// order. Aborting instead lets the effectors' failsafes and systemd act
/// (D-027, D-041). `rpc::serve` answers its callers instead.
pub(crate) fn or_abort<T>(
    callback: impl Fn(T) + Send + Sync + 'static,
) -> impl Fn(T) + Send + Sync {
    move |value| {
        if catch_unwind(AssertUnwindSafe(|| callback(value))).is_err() {
            eprintln!("coxswain-keelson: panic in a bus callback, aborting");
            std::process::abort();
        }
    }
}

#[derive(Debug)]
pub enum Error {
    Zenoh(zenoh::Error),
    Decode(prost::DecodeError),
    /// Structurally valid protobuf that violates the protocol: a missing
    /// field. Strict by default.
    Protocol(&'static str),
    /// An RPC produced no reply within the timeout.
    Timeout,
    /// An RPC was refused.
    Refused {
        code: crate::rpc::Code,
        why: String,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Zenoh(e) => write!(f, "zenoh: {e}"),
            Error::Decode(e) => write!(f, "protobuf decode: {e}"),
            Error::Protocol(msg) => write!(f, "protocol: {msg}"),
            Error::Timeout => f.write_str("rpc timeout"),
            Error::Refused { code, why } => write!(f, "refused, {code:?}: {why}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<zenoh::Error> for Error {
    fn from(e: zenoh::Error) -> Self {
        Error::Zenoh(e)
    }
}

impl From<prost::DecodeError> for Error {
    fn from(e: prost::DecodeError) -> Self {
        Error::Decode(e)
    }
}
