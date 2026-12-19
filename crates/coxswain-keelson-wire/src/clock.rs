//! The conn node's wall clock (D-044). The core never reads it: control
//! runs on monotonic time. It exists to stamp what the node publishes.
//!
//! One offset from monotonic to wall time, set by the best source heard:
//! GNSS over NTP over none. A fresh offset is replaced only by a source at
//! least as good; once it is stale, any synced source may replace it. A
//! stale offset is kept (holdover): a crystal drifts seconds a day, while
//! falling back to unsynced time would jump decades. Until the first sync,
//! wall time is the time since boot counted from the Unix epoch, which no
//! reader mistakes for a real date.

use coxswain_contract::Timestamp;

/// Where the offset came from, worst first.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ClockSource {
    Unsynced,
    Ntp,
    Gnss,
}

impl ClockSource {
    pub fn name(self) -> &'static str {
        match self {
            Self::Unsynced => "unsynced",
            Self::Ntp => "ntp",
            Self::Gnss => "gnss",
        }
    }
}

/// The clock's state for health telemetry.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ClockStatus {
    pub source: ClockSource,
    /// Synced once, not lately: the offset is held, not refreshed.
    pub holdover: bool,
}

/// A wall-clock instant, as `google.protobuf.Timestamp` carries it.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct WallTime {
    pub seconds: i64,
    pub nanos: i32,
}

impl WallTime {
    pub fn from_unix_nanos(nanos: i128) -> Self {
        Self {
            seconds: nanos.div_euclid(1_000_000_000) as i64,
            nanos: nanos.rem_euclid(1_000_000_000) as i32,
        }
    }
}

pub struct WallClock {
    /// Wall minus monotonic, in nanoseconds.
    offset_ns: i128,
    source: ClockSource,
    synced_at: Option<Timestamp>,
}

impl WallClock {
    /// How long a sync stays fresh. A GNSS receiver reports every second
    /// and an NTP client polls every few minutes; past this, the offset is
    /// in holdover and any synced source may replace it.
    pub const FRESH_FOR_NS: u64 = 15 * 60 * 1_000_000_000;

    pub const fn new() -> Self {
        Self {
            offset_ns: 0,
            source: ClockSource::Unsynced,
            synced_at: None,
        }
    }

    fn fresh(&self, now: Timestamp) -> bool {
        self.synced_at
            .is_some_and(|at| now.as_nanos().saturating_sub(at.as_nanos()) < Self::FRESH_FOR_NS)
    }

    /// A source says that at monotonic `at` the wall time was
    /// `wall_unix_ns`. Taken if the source is at least as good as the one
    /// in force, or that one is no longer fresh. Returns whether it was.
    pub fn sync(&mut self, source: ClockSource, at: Timestamp, wall_unix_ns: i128) -> bool {
        if source == ClockSource::Unsynced {
            return false;
        }
        if source < self.source && self.fresh(at) {
            return false;
        }
        self.offset_ns = wall_unix_ns - i128::from(at.as_nanos());
        self.source = source;
        self.synced_at = Some(at);
        true
    }

    pub fn now(&self, at: Timestamp) -> WallTime {
        WallTime::from_unix_nanos(i128::from(at.as_nanos()) + self.offset_ns)
    }

    pub fn status(&self, at: Timestamp) -> ClockStatus {
        ClockStatus {
            source: self.source,
            holdover: self.source != ClockSource::Unsynced && !self.fresh(at),
        }
    }
}

impl Default for WallClock {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000_000;
    fn t(s: u64) -> Timestamp {
        Timestamp::from_nanos(s * S)
    }
    const NOON: i128 = 1_766_145_600 * 1_000_000_000;

    #[test]
    fn unsynced_is_uptime_from_the_epoch() {
        let c = WallClock::new();
        assert_eq!(
            c.now(t(42)),
            WallTime {
                seconds: 42,
                nanos: 0
            }
        );
        assert_eq!(
            c.status(t(42)),
            ClockStatus {
                source: ClockSource::Unsynced,
                holdover: false
            }
        );
    }

    #[test]
    fn a_sync_sets_the_offset() {
        let mut c = WallClock::new();
        assert!(c.sync(ClockSource::Ntp, t(10), NOON));
        let later = c.now(t(70));
        assert_eq!(
            i128::from(later.seconds) * 1_000_000_000,
            NOON + 60 * 1_000_000_000
        );
    }

    #[test]
    fn a_worse_source_does_not_replace_a_fresh_better_one() {
        let mut c = WallClock::new();
        assert!(c.sync(ClockSource::Gnss, t(10), NOON));
        assert!(!c.sync(ClockSource::Ntp, t(20), NOON + 5 * S as i128));
        assert_eq!(c.status(t(20)).source, ClockSource::Gnss);
        // As good or better always wins.
        assert!(c.sync(ClockSource::Gnss, t(30), NOON + 21 * S as i128));
    }

    #[test]
    fn a_stale_offset_is_held_until_any_synced_source_replaces_it() {
        let mut c = WallClock::new();
        assert!(c.sync(ClockSource::Gnss, t(10), NOON));
        let stale = t(10 + WallClock::FRESH_FOR_NS / S + 1);
        // Held, not dropped back to uptime.
        assert_eq!(
            c.status(stale),
            ClockStatus {
                source: ClockSource::Gnss,
                holdover: true
            }
        );
        assert!(c.now(stale).seconds > 1_000_000_000);
        assert!(c.sync(ClockSource::Ntp, stale, NOON));
        assert_eq!(c.status(stale).source, ClockSource::Ntp);
    }

    #[test]
    fn unsynced_never_replaces_anything() {
        let mut c = WallClock::new();
        assert!(!c.sync(ClockSource::Unsynced, t(1), NOON));
        assert_eq!(c.now(t(1)).seconds, 1);
    }

    #[test]
    fn pre_epoch_splits_like_prost_timestamp() {
        assert_eq!(
            WallTime::from_unix_nanos(-1),
            WallTime {
                seconds: -1,
                nanos: 999_999_999
            }
        );
    }
}
