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
    pub const NONE: Axes = Axes {
        surge: false,
        yaw: false,
    };
    pub const ALL: Axes = Axes {
        surge: true,
        yaw: true,
    };
}

/// What is arriving on an axis.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Input {
    /// No stream connected.
    None,
    Live,
    Stale,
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

impl Helm {
    /// This helm with streams connected on `axes` in its place, which is how
    /// a change of hands leaves no gap (D-041): the old output drives on until
    /// the new streams speak, or goes stale when it would have anyway. So
    /// connecting again and again keeps nothing alive. `same_holder` says
    /// whose streams these replace: a holder's own keep the time they were
    /// last heard.
    pub(crate) fn connect(&self, axes: Axes, same_holder: bool, now: Timestamp) -> Helm {
        if axes == Axes::NONE {
            return match self {
                Helm::Streams(_) => Helm::Empty,
                _ => *self,
            };
        }
        let old = match self {
            Helm::Empty => Streams::default(),
            Helm::Order(sp) => Streams {
                order: Some((*sp, now)),
                ..Streams::default()
            },
            Helm::Streams(streams) => *streams,
        };
        let stream = |connect: bool, old: Option<Stream>| {
            connect.then(|| Stream {
                heard: old.filter(|_| same_holder).map_or(now, |s| s.heard),
                sample: old.and_then(|s| s.sample),
            })
        };
        Helm::Streams(Streams {
            order: old.order,
            surge: stream(axes.surge, old.surge),
            yaw: stream(axes.yaw, old.yaw),
        })
    }

    /// Ends the order in force, or the one streams are keeping.
    pub(crate) fn end_order(&mut self) {
        match self {
            Helm::Order(_) => *self = Helm::Empty,
            Helm::Streams(streams) => streams.order = None,
            Helm::Empty => {}
        }
    }
}

#[derive(Copy, Clone, Default)]
pub(crate) struct Streams {
    /// The order these streams ended, kept until one speaks, and when.
    order: Option<(Setpoint, Timestamp)>,
    surge: Option<Stream>,
    yaw: Option<Stream>,
}

/// A connected stream.
#[derive(Copy, Clone)]
struct Stream {
    /// Its latest sample, or when it was connected.
    heard: Timestamp,
    /// The latest sample in newtons or newton metres. Until it has one of its
    /// own, that of the stream it replaced.
    sample: Option<(f64, Timestamp)>,
}

impl Streams {
    pub(crate) fn sample(&mut self, axis: Axis, value: f64, now: Timestamp) {
        let stream = match axis {
            Axis::Surge => &mut self.surge,
            Axis::Yaw => &mut self.yaw,
        };
        if let Some(stream) = stream {
            *stream = Stream {
                heard: now,
                sample: Some((value, now)),
            };
            self.order = None;
        }
    }

    /// A stream not heard yet is live until it has had its chance.
    pub(crate) fn input(&self, axis: Axis, stale_after: Duration, now: Timestamp) -> Input {
        let stream = match axis {
            Axis::Surge => self.surge,
            Axis::Yaw => self.yaw,
        };
        match stream {
            None => Input::None,
            Some(s) if now.saturating_duration_since(s.heard) <= stale_after => Input::Live,
            Some(_) => Input::Stale,
        }
    }

    /// A connected stream has been silent for longer than `window`. One that
    /// has never spoken is silent since it was connected.
    pub(crate) fn silent(&self, window: Duration, now: Timestamp) -> bool {
        [self.surge, self.yaw]
            .iter()
            .flatten()
            .any(|stream| now.saturating_duration_since(stream.heard) > window)
    }

    /// The setpoint the streams amount to. An axis is neutral without a
    /// stream, and when its stream is stale.
    pub(crate) fn setpoint(&self, stale_after: Duration, now: Timestamp) -> Setpoint {
        let fresh = |t| now.saturating_duration_since(t) <= stale_after;
        if let Some((sp, ended)) = self.order
            && fresh(ended)
        {
            return sp;
        }
        let value = |stream: Option<Stream>| match stream.and_then(|s| s.sample) {
            Some((value, t)) if fresh(t) => value,
            _ => 0.0,
        };
        Setpoint::DirectEffort(ForceDemand {
            surge_n: value(self.surge),
            sway_n: 0.0,
            yaw_nm: value(self.yaw),
        })
    }
}
