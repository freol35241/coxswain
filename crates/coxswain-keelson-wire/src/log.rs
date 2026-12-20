//! The log for the operator (D-046): short text lines on Keelson's
//! `log_message` subject as `foxglove.Log`, from the conn node and the
//! hosted vessel alike.
//!
//! A line is queued where it happens, never waiting, and sent when the
//! uplink can: a [`LogQueue`] holds the newest `N`, drops the oldest when
//! full and counts what it dropped, and a sender takes the front, puts it,
//! and acks it only once the put succeeded, so a line outlives an outage
//! the queue can hold. Lines below the manifest's `keelson.log_level` are
//! never queued; the local log (RTT, stderr) still gets every one.

use crate::pb::{Overflow, Writer};
use crate::{Text, WallTime, timestamp};

/// `foxglove.Log.Level`, numbered as on the wire.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum Level {
    Debug = 1,
    Info = 2,
    Warning = 3,
    Error = 4,
    Fatal = 5,
}

impl Level {
    pub fn name(self) -> &'static str {
        match self {
            Level::Debug => "debug",
            Level::Info => "info",
            Level::Warning => "warning",
            Level::Error => "error",
            Level::Fatal => "fatal",
        }
    }
}

/// The longest line, in bytes; longer ones are cut, ending in `...`.
pub const LOG_TEXT_MAX: usize = 160;

/// One queued line. `at` is whatever clock the queue's owner logs by; the
/// sender turns it into wall time.
#[derive(Clone, Debug)]
pub struct LogEntry<T> {
    pub at: T,
    pub level: Level,
    pub text: Text<LOG_TEXT_MAX>,
    pub file: &'static str,
    pub line: u32,
    /// What [`LogQueue::ack`] takes off: this line, or a count of dropped.
    ack: Ack,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Ack {
    Line(u32),
    Dropped(u32),
}

impl<const N: usize> core::fmt::Debug for Text<N> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self.as_str(), f)
    }
}

impl<const N: usize> Clone for Text<N> {
    fn clone(&self) -> Self {
        Self {
            buf: self.buf,
            len: self.len,
        }
    }
}

/// The newest `N` lines at or above a level, oldest first. No locking: the
/// owner wraps it in whatever mutex its target has.
pub struct LogQueue<T, const N: usize> {
    slots: [Option<LogEntry<T>>; N],
    head: usize,
    len: usize,
    seq: u32,
    min: Option<Level>,
    dropped: u32,
    dropped_at: Option<T>,
}

impl<T: Copy, const N: usize> LogQueue<T, N> {
    /// Queues lines at `min` and above; none with `min` None, the state of
    /// a node with nowhere to send them.
    pub const fn new(min: Option<Level>) -> Self {
        Self {
            slots: [const { None }; N],
            head: 0,
            len: 0,
            seq: 0,
            min,
            dropped: 0,
            dropped_at: None,
        }
    }

    pub fn set_min(&mut self, min: Option<Level>) {
        self.min = min;
    }

    /// Whether a line at `level` would be queued.
    pub fn enabled(&self, level: Level) -> bool {
        self.min.is_some_and(|min| level >= min)
    }

    /// Queues a line, if its level is enabled; when full, drops the oldest
    /// and counts it.
    pub fn push(
        &mut self,
        at: T,
        level: Level,
        file: &'static str,
        line: u32,
        args: core::fmt::Arguments<'_>,
    ) {
        if !self.enabled(level) || N == 0 {
            return;
        }
        if self.len == N {
            if let Some(oldest) = self.slots[self.head].take() {
                self.dropped = self.dropped.saturating_add(1);
                self.dropped_at = Some(oldest.at);
            }
            self.head = (self.head + 1) % N;
            self.len -= 1;
        }
        self.seq = self.seq.wrapping_add(1);
        self.slots[(self.head + self.len) % N] = Some(LogEntry {
            at,
            level,
            text: Text::truncated(args),
            file,
            line,
            ack: Ack::Line(self.seq),
        });
        self.len += 1;
    }

    /// The next line to send, left queued until [`ack`](Self::ack)ed: a
    /// warning counting dropped lines first, stamped with the newest of
    /// them, then the oldest queued.
    pub fn front(&self) -> Option<LogEntry<T>> {
        if let (n @ 1.., Some(at)) = (self.dropped, self.dropped_at) {
            return Some(LogEntry {
                at,
                level: Level::Warning,
                text: Text::truncated(format_args!("log: {n} lines dropped, queue full")),
                file: "",
                line: 0,
                ack: Ack::Dropped(n),
            });
        }
        if self.len == 0 {
            return None;
        }
        self.slots[self.head].clone()
    }

    /// Takes `sent` off, once it is out. A line dropped since
    /// [`front`](Self::front) returned it is already gone; drops since then
    /// stay counted.
    pub fn ack(&mut self, sent: &LogEntry<T>) {
        match sent.ack {
            Ack::Dropped(n) => {
                self.dropped -= n.min(self.dropped);
                if self.dropped == 0 {
                    self.dropped_at = None;
                }
            }
            Ack::Line(seq) => {
                let front = self.slots[self.head].as_ref().map(|e| e.ack);
                if self.len > 0 && front == Some(Ack::Line(seq)) {
                    self.slots[self.head] = None;
                    self.head = (self.head + 1) % N;
                    self.len -= 1;
                }
            }
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0 && self.dropped == 0
    }
}

/// `foxglove.Log`: `at` is when the line was logged, `name` the process or
/// node.
pub fn log(
    w: &mut Writer<'_>,
    at: WallTime,
    level: Level,
    message: &str,
    name: &str,
    file: &str,
    line: u32,
) -> Result<(), Overflow> {
    w.message(1, |w| timestamp(w, at))?;
    w.enumeration(2, level as i32)?;
    w.string(3, message)?;
    w.string(4, name)?;
    w.string(5, file)?;
    w.fixed32(6, line)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn push(q: &mut LogQueue<u32, 3>, at: u32, level: Level) {
        q.push(at, level, "f.rs", at, format_args!("line {at}"));
    }

    fn drain(q: &mut LogQueue<u32, 3>) -> [Option<(u32, Level)>; 5] {
        let mut out = [None; 5];
        for slot in &mut out {
            let Some(e) = q.front() else { break };
            *slot = Some((e.at, e.level));
            q.ack(&e);
        }
        out
    }

    #[test]
    fn below_the_level_is_never_queued() {
        let mut q = LogQueue::<u32, 3>::new(Some(Level::Info));
        push(&mut q, 1, Level::Debug);
        push(&mut q, 2, Level::Info);
        push(&mut q, 3, Level::Error);
        assert_eq!(
            drain(&mut q),
            [
                Some((2, Level::Info)),
                Some((3, Level::Error)),
                None,
                None,
                None
            ]
        );
        let mut off = LogQueue::<u32, 3>::new(None);
        push(&mut off, 1, Level::Fatal);
        assert!(off.is_empty());
    }

    #[test]
    fn full_drops_the_oldest_and_says_how_many_first() {
        let mut q = LogQueue::<u32, 3>::new(Some(Level::Debug));
        for at in 1..=5 {
            push(&mut q, at, Level::Info);
        }
        let first = q.front().unwrap();
        assert_eq!(first.text.as_str(), "log: 2 lines dropped, queue full");
        assert_eq!(first.at, 2, "stamped with the newest dropped");
        assert_eq!(
            drain(&mut q),
            [
                Some((2, Level::Warning)),
                Some((3, Level::Info)),
                Some((4, Level::Info)),
                Some((5, Level::Info)),
                None
            ]
        );
        assert!(q.is_empty());
    }

    #[test]
    fn unacked_stays_and_a_stale_ack_takes_nothing() {
        let mut q = LogQueue::<u32, 3>::new(Some(Level::Debug));
        push(&mut q, 1, Level::Info);
        let sent = q.front().unwrap();
        // Not acked: a failed put. Still there.
        assert_eq!(q.front().unwrap().at, 1);
        // Meanwhile the queue overflows past it.
        for at in 2..=4 {
            push(&mut q, at, Level::Info);
        }
        q.ack(&sent);
        assert_eq!(
            drain(&mut q),
            [
                Some((1, Level::Warning)),
                Some((2, Level::Info)),
                Some((3, Level::Info)),
                Some((4, Level::Info)),
                None
            ]
        );
    }

    #[test]
    fn long_lines_are_cut_at_a_char_boundary() {
        let mut q = LogQueue::<u32, 3>::new(Some(Level::Debug));
        let long = "å".repeat(LOG_TEXT_MAX);
        q.push(0, Level::Info, "", 0, format_args!("{long}"));
        let text = q.front().unwrap().text;
        assert!(text.as_str().ends_with("..."));
        assert!(text.as_str().len() <= LOG_TEXT_MAX);
        assert!(text.as_str().len() > LOG_TEXT_MAX - 5);
    }
}
