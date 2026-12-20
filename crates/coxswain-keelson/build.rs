fn main() {
    let protoc = protoc_bin_vendored::protoc_bin_path().expect("vendored protoc");
    let includes = protoc_bin_vendored::include_path().expect("vendored protoc includes");
    // Build scripts are single-threaded; set_var is safe here.
    unsafe { std::env::set_var("PROTOC", protoc) };
    prost_build::Config::new()
        // Keelson's comments indent examples, which rustdoc would compile
        // as doctests.
        .disable_comments(["."])
        .compile_protos(
            &[
                "protos/Envelope.proto",
                "protos/payloads/Primitives.proto",
                "protos/payloads/EntityHealth.proto",
                "protos/payloads/LocationFixQuality.proto",
                "protos/payloads/foxglove/LocationFix.proto",
                "protos/payloads/foxglove/Log.proto",
                "protos/payloads/ControlOwnershipEvent.proto",
                "protos/payloads/ControlOwnershipState.proto",
                "protos/payloads/EmergencyStopState.proto",
                "protos/interfaces/ControlOwnership.proto",
                "protos/interfaces/EmergencyStop.proto",
                "protos/interfaces/ErrorResponse.proto",
                "protos/interfaces/VehicleControl.proto",
                "protos/interfaces/VehicleLifecycle.proto",
                "protos/interfaces/VehicleMission.proto",
                "protos/interfaces/VehicleNavigation.proto",
                "protos/coxswain_conn.proto",
            ],
            &[
                std::path::Path::new("protos/payloads"),
                std::path::Path::new("protos/interfaces"),
                // Last: Keelson imports by bare name, and protoc names a
                // file by the first path that holds it.
                std::path::Path::new("protos"),
                &includes,
            ],
        )
        .expect("proto codegen");
}
