//! Keelson's `vehicle_mission/v1` routes (D-041): what one may hold, and the
//! path it becomes. Uploading stores a route and never starts it.

use coxswain_contract::{BoundedList, GeoPoint};
use coxswain_keelson::proto::keelson::mission_item::Step;
use coxswain_keelson::proto::keelson::{
    Coordinate, CurrentMissionItem, Mission, MissionItem, MissionWaypoint,
};

/// One fewer than a path holds: a route starts where the vessel is.
pub const MAX_WAYPOINTS: usize = 15;

/// The least speed a path is followed at. Slower, a route or a target sits
/// near still while reported under way. A choice, not a physical limit.
pub const MIN_PATH_SPEED_MPS: f64 = 0.1;

/// Why a mission is not a route.
#[derive(Debug, PartialEq)]
pub enum MissionError {
    /// Malformed.
    Invalid(String),
    /// Well-formed, and not something this vessel does.
    Unsupported(String),
    TooLong,
}

/// A mission this vessel can follow.
#[derive(Clone, Debug)]
pub struct Route {
    mission: Mission,
    /// Each waypoint's index in `mission.items`, and where it is.
    waypoints: Vec<(u32, GeoPoint)>,
    /// The speed it asks for, if it asks for one.
    speed_mps: Option<f64>,
}

impl Route {
    /// Waypoints, after at most one speed. Anything else is refused by name,
    /// rather than sailed past.
    pub fn parse(mission: Mission) -> Result<Self, MissionError> {
        let mut waypoints = Vec::new();
        let mut speed_mps = None;
        for (i, item) in mission.items.iter().enumerate() {
            let invalid = |why: &str| Err(MissionError::Invalid(format!("item {i}: {why}")));
            let unsupported =
                |what: &str| Err(MissionError::Unsupported(format!("item {i}: {what}")));
            if !item.autocontinue && i + 1 < mission.items.len() {
                return unsupported("stopping until told to go on (autocontinue false)");
            }
            match &item.step {
                None => return invalid("no step"),
                Some(Step::Waypoint(w)) => {
                    let Some(position) = w.position.as_ref().and_then(position) else {
                        return invalid("no such position");
                    };
                    if let Some(what) = extra(w) {
                        return unsupported(what);
                    }
                    waypoints.push((i as u32, position));
                }
                Some(Step::ChangeSpeed(s)) => {
                    if !(s.speed_mps.is_finite() && s.speed_mps >= MIN_PATH_SPEED_MPS) {
                        return invalid("a speed is at least 0.1 m/s");
                    }
                    if !waypoints.is_empty() || speed_mps.is_some() {
                        return unsupported("changing speed on the way");
                    }
                    speed_mps = Some(s.speed_mps);
                }
                Some(Step::Loiter(_)) => return unsupported("loiter"),
                Some(Step::Delay(_)) => return unsupported("delay"),
                Some(Step::ReturnHome(_)) => return unsupported("return home"),
                Some(Step::SetHome(_)) => return unsupported("set home"),
            }
        }
        if waypoints.is_empty() {
            return Err(MissionError::Invalid("no waypoints".into()));
        }
        if waypoints.len() > MAX_WAYPOINTS {
            return Err(MissionError::TooLong);
        }
        Ok(Self {
            mission,
            waypoints,
            speed_mps,
        })
    }

    pub fn mission(&self) -> &Mission {
        &self.mission
    }

    pub fn speed_mps(&self) -> Option<f64> {
        self.speed_mps
    }

    /// The route from `here` through the first waypoint at or after item
    /// `seq`. `None` if there is none.
    pub fn start(&self, seq: u32, here: GeoPoint) -> Option<Run> {
        let first = self.waypoints.iter().position(|(item, _)| *item >= seq)?;
        let mut path = BoundedList::new();
        path.push(here).ok()?;
        for (_, position) in &self.waypoints[first..] {
            path.push(*position).ok()?;
        }
        Some(Run {
            route: self.clone(),
            first,
            path,
        })
    }
}

/// A route that was started.
#[derive(Clone, Debug)]
pub struct Run {
    route: Route,
    /// The waypoint the first leg goes to.
    first: usize,
    pub path: BoundedList<GeoPoint, 16>,
}

impl Run {
    /// The item guidance is on its way to on `leg` of the path, or, past the
    /// last, holding at.
    pub fn item(&self, leg: usize) -> CurrentMissionItem {
        let n = (self.first + leg).min(self.route.waypoints.len() - 1);
        let (seq, _) = self.route.waypoints[n];
        CurrentMissionItem {
            timestamp: None,
            seq,
            total_items: self.route.mission.items.len() as u32,
            item: self.route.mission.items.get(seq as usize).cloned(),
        }
    }
}

fn position(c: &Coordinate) -> Option<GeoPoint> {
    (c.latitude_deg.abs() <= 90.0 && c.longitude_deg.abs() <= 180.0).then(|| GeoPoint {
        lat_rad: c.latitude_deg.to_radians(),
        lon_rad: c.longitude_deg.to_radians(),
    })
}

/// What a waypoint asks for beyond going there.
fn extra(w: &MissionWaypoint) -> Option<&'static str> {
    if w.hold_time_s != 0.0 {
        Some("hold time")
    } else if w.acceptance_radius_m != 0.0 {
        Some("acceptance radius")
    } else if w.altitude_m != 0.0 {
        Some("altitude")
    } else {
        None
    }
}

/// A waypoint and nothing else.
pub fn waypoint(latitude_deg: f64, longitude_deg: f64) -> MissionItem {
    MissionItem {
        autocontinue: true,
        step: Some(Step::Waypoint(MissionWaypoint {
            position: Some(Coordinate {
                latitude_deg,
                longitude_deg,
            }),
            ..Default::default()
        })),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use coxswain_keelson::proto::keelson::{ChangeSpeed, Delay, Loiter, ReturnHome, SetHome};

    fn item(step: Step) -> MissionItem {
        MissionItem {
            autocontinue: true,
            step: Some(step),
        }
    }

    fn speed(speed_mps: f64) -> MissionItem {
        item(Step::ChangeSpeed(ChangeSpeed { speed_mps }))
    }

    fn parse(items: Vec<MissionItem>) -> Result<Route, MissionError> {
        Route::parse(Mission { items })
    }

    #[test]
    fn a_route_is_waypoints_after_a_speed() {
        let route = parse(vec![
            speed(2.5),
            waypoint(57.0, 11.0),
            waypoint(57.1, 11.0),
            waypoint(57.2, 11.0),
        ])
        .unwrap();
        assert_eq!(route.speed_mps(), Some(2.5));
        let here = GeoPoint {
            lat_rad: 0.9,
            lon_rad: 0.2,
        };
        // From the speed: the first waypoint is next. The vessel's own
        // position comes first, so that she goes to it.
        for (seq, points, next) in [(0, 4, 1), (1, 4, 1), (2, 3, 2), (3, 2, 3)] {
            let run = route.start(seq, here).unwrap();
            assert_eq!(run.path.len(), points, "from {seq}");
            assert_eq!(run.path.as_slice()[0], here);
            assert_eq!(run.item(0).seq, next, "from {seq}");
        }
        assert!(route.start(4, here).is_none());

        let run = route.start(2, here).unwrap();
        assert_eq!(run.item(1).seq, 3);
        // Holding at the last point.
        assert_eq!(run.item(2).seq, 3);
        let current = run.item(0);
        assert_eq!(current.total_items, 4);
        assert_eq!(current.item, Some(waypoint(57.1, 11.0)));
        assert_eq!(parse(vec![waypoint(57.0, 11.0)]).unwrap().speed_mps(), None);
    }

    #[test]
    fn what_it_cannot_do_it_refuses_by_name() {
        let mut held = waypoint(57.0, 11.0);
        held.autocontinue = false;
        let with = |change: fn(&mut MissionWaypoint)| {
            let mut item = waypoint(57.0, 11.0);
            let Some(Step::Waypoint(w)) = &mut item.step else {
                unreachable!()
            };
            change(w);
            item
        };
        for (bad, name) in [
            (item(Step::Loiter(Loiter::default())), "loiter"),
            (item(Step::Delay(Delay::default())), "delay"),
            (item(Step::ReturnHome(ReturnHome {})), "return home"),
            (item(Step::SetHome(SetHome::default())), "set home"),
            (speed(1.0), "changing speed"),
            (with(|w| w.hold_time_s = 1.0), "hold time"),
            (with(|w| w.acceptance_radius_m = 1.0), "acceptance radius"),
            (with(|w| w.altitude_m = 1.0), "altitude"),
            (held, "autocontinue"),
        ] {
            let got = parse(vec![waypoint(57.0, 11.0), bad, waypoint(57.0, 11.0)]);
            match got {
                Err(MissionError::Unsupported(why)) => {
                    assert!(why.starts_with("item 1: ") && why.contains(name), "{why}");
                }
                other => panic!("{name}: {other:?}"),
            }
        }
        // There is nothing after the last to go on to.
        assert!(parse(vec![held]).is_ok());
        assert!(parse(vec![speed(1.0), speed(2.0), waypoint(1.0, 1.0)]).is_err());
    }

    #[test]
    fn malformed_missions_are_invalid() {
        for items in [
            vec![],
            vec![speed(1.0)],
            vec![speed(0.0), waypoint(1.0, 1.0)],
            vec![speed(0.05), waypoint(1.0, 1.0)],
            vec![speed(f64::NAN), waypoint(1.0, 1.0)],
            vec![waypoint(91.0, 0.0)],
            vec![waypoint(0.0, f64::NAN)],
            vec![item(Step::Waypoint(MissionWaypoint::default()))],
            vec![MissionItem::default()],
        ] {
            let what = format!("{items:?}");
            assert!(
                matches!(parse(items), Err(MissionError::Invalid(_))),
                "{what}"
            );
        }
        let long = |n| parse(vec![waypoint(1.0, 1.0); n]);
        let route = long(MAX_WAYPOINTS).unwrap();
        let here = GeoPoint {
            lat_rad: 0.0,
            lon_rad: 0.0,
        };
        assert_eq!(route.start(0, here).unwrap().path.len(), 16);
        assert_eq!(long(MAX_WAYPOINTS + 1).unwrap_err(), MissionError::TooLong);
    }
}
