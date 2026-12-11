//! The station's side of the command interface: asks for the conn, arms,
//! orders, and streams (D-041). Observing the vessel is [`crate::Observer`]'s
//! job; a station that does both holds one of each.

use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, SystemTime};

use prost::Message;
use zenoh::Wait;
use zenoh::liveliness::LivelinessToken;

use crate::control::{
    CONTROL_OWNERSHIP, GROUP, VEHICLE_CONTROL, VEHICLE_LIFECYCLE, VEHICLE_MISSION,
    VEHICLE_NAVIGATION,
};
use crate::convert::{seal, wall_to_proto};
use crate::error::Error;
use crate::keys::{self, COXSWAIN};
use crate::proto::keelson::interfaces::ErrorResponse;
use crate::proto::keelson::interfaces::common::CommandResult;
use crate::proto::keelson::interfaces::control_ownership as own;
use crate::proto::keelson::interfaces::vehicle_control::{
    ControlAxisMapping, ControlAxisMappingAck,
};
use crate::proto::keelson::interfaces::vehicle_lifecycle::{ArmRequest, ArmResponse};
use crate::proto::keelson::interfaces::vehicle_mission::{
    MissionUploadResponse, SetCurrentWaypointRequest, SetCurrentWaypointResponse,
};
use crate::proto::keelson::interfaces::vehicle_navigation as nav;
use crate::proto::keelson::{ControlOwnershipState, Mission, TimestampedFloat};
use crate::rpc::{Caller, Code, caller_attachment};

const RPC_TIMEOUT: Duration = Duration::from_secs(5);

pub struct StationClient {
    session: zenoh::Session,
    base_path: String,
    vessel_id: String,
    caller: Caller,
    next_request: AtomicU64,
    // What proves an owner that only gives orders alive: it goes with this
    // client's session.
    _token: LivelinessToken,
}

impl StationClient {
    pub fn new(
        session: zenoh::Session,
        base_path: &str,
        vessel_id: &str,
        caller: Caller,
    ) -> Result<Self, Error> {
        let (entity, source) = caller.entity_and_source();
        let token = session
            .liveliness()
            .declare_token(keys::source_token_key(base_path, entity, source))
            .wait()?;
        Ok(Self {
            session,
            base_path: base_path.to_string(),
            vessel_id: vessel_id.to_string(),
            caller,
            next_request: AtomicU64::new(0),
            _token: token,
        })
    }

    pub fn caller(&self) -> &Caller {
        &self.caller
    }

    /// One call. A refusal is [`Error::Refused`].
    pub fn call<R: Message + Default>(
        &self,
        interface: &str,
        procedure: &str,
        request: &impl Message,
    ) -> Result<R, Error> {
        let key = keys::interface_rpc_key(
            &self.base_path,
            &self.vessel_id,
            interface,
            procedure,
            COXSWAIN,
        );
        let replies = self
            .session
            .get(&key)
            .payload(request.encode_to_vec())
            .attachment(caller_attachment(&self.caller, None))
            .timeout(RPC_TIMEOUT)
            .wait()?;
        let reply = replies.recv().map_err(|_| Error::Timeout)?;
        match reply.result() {
            Ok(sample) => Ok(R::decode(sample.payload().to_bytes().as_ref())?),
            Err(e) => {
                let bytes = e.payload().to_bytes();
                // Zenoh reports its own timeout as an error reply, in text.
                if bytes.as_ref() == b"Timeout" {
                    return Err(Error::Timeout);
                }
                let e = ErrorResponse::decode(bytes.as_ref())?;
                Err(Error::Refused {
                    code: Code::try_from(e.code).unwrap_or(Code::Unspecified),
                    why: e.error_description,
                })
            }
        }
    }

    fn request_id(&self) -> String {
        let n = self.next_request.fetch_add(1, Ordering::Relaxed);
        let t = SystemTime::now()
            .duration_since(SystemTime::UNIX_EPOCH)
            .unwrap_or_default();
        format!("{}-{n}", t.as_nanos())
    }

    /// Asks for control, with the owner's consent if there is one.
    pub fn request_control(
        &self,
        mapping: Option<ControlAxisMapping>,
    ) -> Result<ControlOwnershipState, Error> {
        let request = own::RequestControl {
            request_id: self.request_id(),
            group: GROUP.into(),
            mapping,
            timeout_s: 0.0,
        };
        self.call(CONTROL_OWNERSHIP, "request", &request)
    }

    /// Takes control by rank, without consent.
    pub fn take_control(
        &self,
        mapping: Option<ControlAxisMapping>,
    ) -> Result<ControlOwnershipState, Error> {
        let request = own::TakeControl {
            request_id: self.request_id(),
            group: GROUP.into(),
            mapping,
            ..Default::default()
        };
        self.call(CONTROL_OWNERSHIP, "take", &request)
    }

    /// Hands control to the station that asked for it, or gives it up.
    pub fn release_control(&self, to: Option<&Caller>) -> Result<ControlOwnershipState, Error> {
        let request = own::ReleaseControl {
            request_id: self.request_id(),
            group: GROUP.into(),
            to: to.map(|c| c.as_str().to_string()).unwrap_or_default(),
        };
        self.call(CONTROL_OWNERSHIP, "release", &request)
    }

    pub fn arm(&self, arm: bool) -> Result<ArmResponse, Error> {
        let request = ArmRequest {
            timestamp: None,
            arm,
        };
        self.call(VEHICLE_LIFECYCLE, "arm", &request)
    }

    /// Connects streams in place of any connected; none disconnects them.
    pub fn set_mapping(&self, mapping: ControlAxisMapping) -> Result<(), Error> {
        self.call(VEHICLE_CONTROL, "set_control_mapping", &mapping)
            .map(|_: ControlAxisMappingAck| ())
    }

    pub fn set_cruise_speed(&self, speed_mps: f32) -> Result<CommandResult, Error> {
        let request = nav::SetCruiseSpeedRequest {
            speed_mps,
            ..Default::default()
        };
        self.call(VEHICLE_NAVIGATION, "set_cruise_speed", &request)
            .map(|r: nav::SetCruiseSpeedResponse| r.result())
    }

    pub fn set_heading(&self, heading_deg: f64) -> Result<CommandResult, Error> {
        let request = nav::SetSteeringOrderRequest {
            timestamp: None,
            order: Some(nav::SteeringOrder {
                frame: Some(nav::steering_order::Frame::HeadingDeg(heading_deg)),
                ..Default::default()
            }),
        };
        self.call(VEHICLE_NAVIGATION, "set_steering_order", &request)
            .map(|r: nav::SetSteeringOrderResponse| r.result())
    }

    /// Go to a position and stay there.
    pub fn set_target(
        &self,
        latitude_deg: f64,
        longitude_deg: f64,
    ) -> Result<CommandResult, Error> {
        let request = nav::NavigationTarget {
            latitude: latitude_deg,
            longitude: longitude_deg,
            ..Default::default()
        };
        self.call(VEHICLE_NAVIGATION, "set_navigation_target", &request)
            .map(|r: nav::NavigationTargetResponse| r.result())
    }

    /// Stores a route; [`Self::start_mission`] starts it.
    pub fn upload_mission(&self, mission: &Mission) -> Result<MissionUploadResponse, Error> {
        self.call(VEHICLE_MISSION, "upload_mission", mission)
    }

    /// Follows the stored route from its item `seq`.
    pub fn start_mission(&self, seq: u32) -> Result<SetCurrentWaypointResponse, Error> {
        let request = SetCurrentWaypointRequest {
            timestamp: None,
            seq,
        };
        self.call(VEHICLE_MISSION, "set_current_waypoint", &request)
    }

    /// One sample of a stream this station publishes, in percent. It steers
    /// only where a mapping connects it.
    pub fn publish_percent(&self, subject: &str, percent: f32) -> Result<(), Error> {
        let now = SystemTime::now();
        let msg = TimestampedFloat {
            timestamp: Some(wall_to_proto(now)),
            value: percent,
        };
        let (entity, source) = self.caller.entity_and_source();
        let key = keys::pubsub_key(&self.base_path, entity, subject, source);
        self.session.put(key, seal(now, &msg)).wait()?;
        Ok(())
    }
}
