//! Generated protobuf types from the vendored protos (protos/README.md).

pub mod core {
    include!(concat!(env!("OUT_DIR"), "/core.rs"));
}

pub mod keelson {
    include!(concat!(env!("OUT_DIR"), "/keelson.rs"));

    pub mod interfaces {
        include!(concat!(env!("OUT_DIR"), "/keelson.interfaces.rs"));

        pub mod common {
            include!(concat!(env!("OUT_DIR"), "/keelson.interfaces.common.rs"));
        }

        pub mod control_ownership {
            include!(concat!(
                env!("OUT_DIR"),
                "/keelson.interfaces.control_ownership.rs"
            ));
        }

        pub mod emergency_stop {
            include!(concat!(
                env!("OUT_DIR"),
                "/keelson.interfaces.emergency_stop.rs"
            ));
        }

        pub mod vehicle_control {
            include!(concat!(
                env!("OUT_DIR"),
                "/keelson.interfaces.vehicle_control.rs"
            ));
        }

        pub mod vehicle_lifecycle {
            include!(concat!(
                env!("OUT_DIR"),
                "/keelson.interfaces.vehicle_lifecycle.rs"
            ));
        }

        pub mod vehicle_mission {
            include!(concat!(
                env!("OUT_DIR"),
                "/keelson.interfaces.vehicle_mission.rs"
            ));
        }

        pub mod vehicle_navigation {
            include!(concat!(
                env!("OUT_DIR"),
                "/keelson.interfaces.vehicle_navigation.rs"
            ));
        }
    }
}

pub mod foxglove {
    include!(concat!(env!("OUT_DIR"), "/foxglove.rs"));
}

pub mod coxswain {
    include!(concat!(env!("OUT_DIR"), "/coxswain.rs"));
}
