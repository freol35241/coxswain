//! The vessel's log (D-046). Every line goes to stderr as `coxswain-hosted:
//! <text>`, as before; those at or above the manifest's `keelson.log_level`
//! are also queued for Keelson's `log_message`, which the control loop
//! drains each tick. Logging never blocks on the network: a line logged
//! before the session is up, or while puts fail, waits in the queue, and
//! past [`QUEUE`] lines the oldest go, counted.
//!
//! Log with [`log!`](crate::log!): `log!(Warning, "bus {id:?}: ...")`.

use std::sync::Mutex;
use std::time::SystemTime;

use coxswain_keelson_wire::{LogEntry, LogQueue};
use coxswain_manifest::LogLevel;

pub use coxswain_keelson_wire::Level;

/// The process name each line carries.
pub const NAME: &str = "coxswain-hosted";

/// Lines held for Keelson; ~50 KB.
pub const QUEUE: usize = 256;

/// Info and above until the manifest says otherwise: a line from before
/// it is read is as likely an error as anything.
static LOG: Mutex<LogQueue<SystemTime, QUEUE>> = Mutex::new(LogQueue::new(Some(Level::Info)));

fn queue() -> std::sync::MutexGuard<'static, LogQueue<SystemTime, QUEUE>> {
    // A panic elsewhere while holding it leaves the queue whole.
    LOG.lock().unwrap_or_else(|e| e.into_inner())
}

/// Logs a line at a level: `log!(Info, "first power report ({v:.1} V)")`.
#[macro_export]
macro_rules! log {
    ($level:ident, $($arg:tt)+) => {
        $crate::log::record(
            $crate::log::Level::$level,
            file!(),
            line!(),
            format_args!($($arg)+),
        )
    };
}

/// What [`log!`](crate::log!) calls.
pub fn record(level: Level, file: &'static str, line: u32, args: std::fmt::Arguments<'_>) {
    eprintln!("{NAME}: {args}");
    queue().push(SystemTime::now(), level, file, line, args);
}

/// The manifest's level: lines below it are no longer queued.
pub fn set_level(level: LogLevel) {
    queue().set_min(Some(wire_level(level)));
}

pub fn wire_level(level: LogLevel) -> Level {
    match level {
        LogLevel::Debug => Level::Debug,
        LogLevel::Info => Level::Info,
        LogLevel::Warning => Level::Warning,
        LogLevel::Error => Level::Error,
    }
}

/// As `foxglove.Log` numbers it.
pub fn foxglove_level(level: Level) -> coxswain_keelson::proto::foxglove::log::Level {
    use coxswain_keelson::proto::foxglove::log::Level as Wire;
    match level {
        Level::Debug => Wire::Debug,
        Level::Info => Wire::Info,
        Level::Warning => Wire::Warning,
        Level::Error => Wire::Error,
        Level::Fatal => Wire::Fatal,
    }
}

/// Sends queued lines, oldest first, until the queue is empty or `send`
/// fails; a failed line stays for the next drain. The lock is not held
/// while sending, so `send` may itself log.
pub fn drain<E>(mut send: impl FnMut(&LogEntry<SystemTime>) -> Result<(), E>) -> Result<(), E> {
    loop {
        let Some(entry) = queue().front() else {
            return Ok(());
        };
        send(&entry)?;
        queue().ack(&entry);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // One test: the queue is the process's, shared by every test thread.
    #[test]
    fn queued_at_the_level_and_kept_until_sent() {
        set_level(LogLevel::Warning);
        crate::log!(Info, "not queued");
        crate::log!(Warning, "queued {}", 1);
        crate::log!(Error, "queued {}", 2);

        let mut sent = Vec::new();
        // A failed send keeps the line.
        let failed: Result<(), ()> = drain(|_| Err(()));
        assert!(failed.is_err());
        drain(|e| {
            sent.push((e.level, e.text.as_str().to_string(), e.file, e.line > 0));
            Ok::<(), ()>(())
        })
        .unwrap();
        assert_eq!(
            sent,
            [
                (Level::Warning, "queued 1".to_string(), file!(), true),
                (Level::Error, "queued 2".to_string(), file!(), true),
            ]
        );
    }
}
