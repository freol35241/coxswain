//! Keelson adapter at the process boundary (D-003, D-007, D-008).
//!
//! Two interfaces, opened separately (D-035): [`TelemetryPublisher`]
//! publishes raw and fused streams, health, conn state, and guidance
//! references under Keelson keyspace conventions; [`CommandServer`] serves
//! the interfaces that command the vessel. Their far sides are [`Observer`],
//! which can only watch, and [`StationClient`], which can command.
//!
//! Host-only. The core runs on injected monotonic time; wall-clock time
//! enters here at the edge, as `SystemTime` parameters on every publish.

mod bus;
mod command;
mod control;
mod convert;
mod emergency_stop;
mod error;
pub mod keys;
mod observer;
pub mod proto;
pub mod rpc;
mod station;
mod telemetry;

pub use bus::{
    BusEffector, BusEffectorKind, BusInput, BusSensor, BusSensorKind, KeelsonBusInput,
    KeelsonBusOutput, KeelsonBusPeer, StdDefaults, StdSource,
};
pub use command::{CommandServer, Event};
pub use control::{
    AxisSample, Command, ControlAxisName, GROUP, Mapping, Ownership, Presence, Request, Streams,
    mapping,
};
pub use convert::{ned_cov_to_enu, wall_to_proto};
pub use emergency_stop::{EmergencyCall, EmergencyLatch};
pub use error::Error;
pub use observer::{ConnEventUpdate, HealthUpdate, LogUpdate, Observer, StateUpdate};
pub use proto::coxswain::Failsafe;
pub use proto::coxswain::conn_event_msg::Cause as ConnEventCause;
pub use station::StationClient;
pub use telemetry::{
    IoHealth, IoSource, SupervisorHealth, TelemetryPublisher, health_message, log_message,
    state_messages,
};
