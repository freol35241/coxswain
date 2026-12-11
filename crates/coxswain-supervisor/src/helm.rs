//! What the conn holder has in force (D-041): an order, which stands until
//! replaced, or streams, which count only while their samples arrive.

use core::time::Duration;

use coxswain_contract::{ForceDemand, Setpoint, Timestamp};

/// One degree of freedom a stream can drive. An axis is an effort, as
/// `Setpoint::DirectEffort` carries.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Axis {
    Surge,
    Yaw,
}

/// The axes a holder connects streams to.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Axes {
    pub surge: bool,
    pub yaw: bool,
}

impl Axes {
    pub const ALL: Axes = Axes {
        surge: true,
        yaw: true,
    };
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum HelmError {
    NotHolder,
    /// A stop source is engaged (D-037).
    Stopped,
    /// Streams are connected. The holder disconnects them before it orders,
    /// so that an order never takes the helm out of someone's hands unasked.
    Streaming,
}

#[derive(Copy, Clone)]
pub(crate) enum Helm {
    Empty,
    Order(Setpoint),
    Streams(Streams),
}

#[derive(Copy, Clone)]
pub(crate) struct Streams {
    connected: Timestamp,
    /// The output before the streams were connected, kept until they speak.
    previous: Setpoint,
    surge: Option<Stream>,
    yaw: Option<Stream>,
}

/// A connected stream and its latest sample, newtons or newton metres.
#[derive(Copy, Clone, Default)]
struct Stream {
    last: Option<(f64, Timestamp)>,
}

impl Streams {
    pub(crate) fn new(axes: Axes, previous: Setpoint, now: Timestamp) -> Self {
        Self {
            connected: now,
            previous,
            surge: axes.surge.then(Stream::default),
            yaw: axes.yaw.then(Stream::default),
        }
    }

    pub(crate) fn sample(&mut self, axis: Axis, value: f64, now: Timestamp) {
        let stream = match axis {
            Axis::Surge => &mut self.surge,
            Axis::Yaw => &mut self.yaw,
        };
        if let Some(stream) = stream {
            stream.last = Some((value, now));
        }
    }

    /// A connected stream has been silent for longer than `window`. One that
    /// has never spoken is silent since it was connected.
    pub(crate) fn silent(&self, window: Duration, now: Timestamp) -> bool {
        [self.surge, self.yaw].iter().flatten().any(|stream| {
            let heard = stream.last.map_or(self.connected, |(_, t)| t);
            now.saturating_duration_since(heard) > window
        })
    }

    /// The setpoint the streams amount to. A stale stream is neutral, as is
    /// an axis with none. One not heard yet keeps the previous output for up
    /// to `stale_after`: the whole of it until any stream speaks, after which
    /// only an effort has a part that belongs to the axis still waiting.
    pub(crate) fn setpoint(&self, stale_after: Duration, now: Timestamp) -> Setpoint {
        let fresh = |t| now.saturating_duration_since(t) <= stale_after;
        let heard = [self.surge, self.yaw]
            .iter()
            .flatten()
            .any(|s| s.last.is_some());
        if !heard && fresh(self.connected) {
            return self.previous;
        }
        let (surge_n, yaw_nm) = match self.previous {
            Setpoint::DirectEffort(f) => (f.surge_n, f.yaw_nm),
            _ => (0.0, 0.0),
        };
        let value = |stream: Option<Stream>, previous: f64| match stream {
            Some(Stream {
                last: Some((value, t)),
            }) if fresh(t) => value,
            Some(Stream { last: None }) if fresh(self.connected) => previous,
            _ => 0.0,
        };
        Setpoint::DirectEffort(ForceDemand {
            surge_n: value(self.surge, surge_n),
            sway_n: 0.0,
            yaw_nm: value(self.yaw, yaw_nm),
        })
    }
}
