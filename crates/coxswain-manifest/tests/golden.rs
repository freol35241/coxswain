//! Golden-file tests: the Example vessel from docs/manifest-schema.md,
//! verbatim, plus one rejection case per validation rule and blob tampering.

use core::time::Duration;

use coxswain_manifest::{CompileError, LogLevel, ReadError, ValidateError};

const EXAMPLE: &str = include_str!("example.toml");

// Test key only; the seed is the ASCII string in tests/test_key.seed. Key
// custody (who signs real vessels) is parked, see DECISIONS/TASKS.
const SEED: &[u8] = include_bytes!("test_key.seed");

fn seed() -> [u8; 32] {
    SEED.try_into().expect("seed file is 32 bytes")
}

/// Patch the example vessel text; the anchor must exist so a doc edit that renames
/// it fails loudly here instead of silently testing nothing.
fn patched(anchor: &str, replacement: &str) -> String {
    assert!(
        EXAMPLE.contains(anchor),
        "anchor not found in example.toml: {anchor:?}"
    );
    EXAMPLE.replace(anchor, replacement)
}

fn expect_invalid(source: &str) -> ValidateError {
    match coxswain_manifest::compile(source) {
        Err(CompileError::Invalid(e)) => e,
        Err(CompileError::Toml(e)) => panic!("expected validation error, got parse error: {e}"),
        Ok(_) => panic!("expected validation error, manifest compiled"),
    }
}

fn example_blob() -> Vec<u8> {
    let manifest = coxswain_manifest::compile(EXAMPLE).expect("example compiles");
    coxswain_manifest::write(&manifest, &seed())
}

// ---------------------------------------------------------------- golden

#[test]
fn example_compiles_and_roundtrips() {
    let manifest = coxswain_manifest::compile(EXAMPLE).expect("example compiles");
    assert_eq!(manifest.vessel_id.as_str(), "example-vessel-01");
    assert_eq!(manifest.name.as_str(), "Example");
    assert_eq!(manifest.revision, 7);
    assert_eq!(manifest.schema_version, 14);
    assert_eq!(manifest.buses.len(), 6);
    assert_eq!(manifest.sensors.len(), 7);
    assert_eq!(manifest.actuator_nodes.len(), 3);
    assert_eq!(manifest.config.sensors.len(), 7);
    // the example vessel's actuator story is Cyphal actuator_nodes, no [[effector]]
    // table: an empty effector list is valid and means tau-direct legacy
    // behavior (D-026 fallback), not an error.
    assert!(manifest.effectors.is_empty());
    assert!(manifest.config.effectors.is_empty());
    // Example declares no [rc] section (optional, D-025); and no
    // power_stale_after_ms, so it takes the compiler's default.
    assert!(manifest.rc.is_none());
    assert_eq!(
        manifest.config.supervisor.power_stale_after,
        Duration::from_millis(3000)
    );
    // D-025: autonomy default, rc outranking it.
    let priorities = manifest.config.supervisor.claimant_priorities.as_slice();
    assert_eq!(
        priorities,
        &[
            coxswain_contract::ClaimantPriority {
                id: coxswain_contract::ClaimantId(0),
                priority: 0,
            },
            coxswain_contract::ClaimantPriority {
                id: coxswain_contract::ClaimantId(1),
                priority: 100,
            },
        ]
    );

    let blob = coxswain_manifest::write(&manifest, &seed());
    let read_back = coxswain_manifest::read(&blob, &coxswain_manifest::public_key(&seed()))
        .expect("blob verifies and decodes");
    assert_eq!(read_back, manifest);
}

#[test]
fn compilation_is_deterministic() {
    let a = example_blob();
    let b = example_blob();
    assert_eq!(a, b);
    assert_eq!(
        coxswain_manifest::manifest_hash(&a),
        coxswain_manifest::manifest_hash(&b)
    );
}

#[test]
fn estimator_lists_map_to_ids_in_order_of_appearance() {
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    let estimator = &manifest.config.estimator;
    // gnss_main=0, imu_main=1, mag_main=2, gyro_retrofit=3, ...
    assert_eq!(estimator.gnss.as_slice(), &[coxswain_contract_id(0)]);
    assert_eq!(estimator.imu.as_slice(), &[coxswain_contract_id(1)]);
    assert_eq!(
        estimator.heading.as_slice(),
        &[coxswain_contract_id(2), coxswain_contract_id(3)]
    );
}

fn coxswain_contract_id(n: u16) -> coxswain_contract::SensorId {
    coxswain_contract::SensorId(n)
}

#[test]
fn lever_arm_reaches_sensor_config() {
    // D-031: the manifest's `pos` compiles into `SensorEntry.lever_arm_m`
    // ([f64; 3]) and from there into `SensorConfig.lever_arm_m` ([f64; 2],
    // z dropped). gnss_main declares a non-zero antenna offset; sensors with
    // no `pos` (mag_main) fall back to zero.
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    let arms: Vec<[f64; 2]> = manifest
        .config
        .sensors
        .as_slice()
        .iter()
        .map(|s| s.lever_arm_m)
        .collect();
    // gnss_main=0, imu_main=1, mag_main=2, ...
    assert_eq!(arms[0], [1.20, 0.00]);
    assert_eq!(arms[1], [0.00, 0.00]);
    assert_eq!(arms[2], [0.0, 0.0]);
}

#[test]
fn staleness_defaults_per_role_and_quirk_override() {
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    let ages: Vec<Duration> = manifest
        .config
        .sensors
        .as_slice()
        .iter()
        .map(|s| s.max_age)
        .collect();
    let ms = Duration::from_millis;
    // gnss_main, imu_main, mag_main, gyro_retrofit (quirk 500), n2k_wind,
    // ais_main, battery_main.
    assert_eq!(
        ages,
        vec![
            ms(3000),
            ms(500),
            ms(1000),
            ms(500),
            ms(5000),
            ms(5000),
            ms(5000)
        ]
    );
}

#[test]
fn geofence_ring_drops_closing_vertex_and_converts_to_radians() {
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    let fence = &manifest.config.supervisor.geofence;
    assert!(fence.enabled);
    assert_eq!(fence.ring.len(), 4);
    let first = fence.ring.as_slice()[0];
    assert_eq!(first.lon_rad, 11.8912_f64.to_radians());
    assert_eq!(first.lat_rad, 57.6801_f64.to_radians());
}

// ------------------------------------------------- one rejection per rule

// Rule 1: every bus reference names a declared bus.
#[test]
fn rejects_unknown_bus_reference() {
    let src = patched("bus     = \"gnss_serial\"", "bus     = \"nope\"");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::UnknownBus { owner, bus } if owner == "gnss_main" && bus == "nope"
    ));
}

// Rule 2: unknown board profile.
#[test]
fn rejects_unknown_board() {
    let src = patched("\"nucleo-h753zi\"", "\"board-of-directors\"");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::UnknownBoard(b) if b == "board-of-directors"
    ));
}

// conn_node.watchdog_ms is the hardware watchdog timeout: longer than the
// 100 ms control tick, at most the H7 IWDG's 32 768 ms.
#[test]
fn rejects_watchdog_not_longer_than_the_tick() {
    let src = patched("watchdog_ms    = 250", "watchdog_ms    = 100");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::WatchdogOutOfRange(100)
    ));
}

#[test]
fn rejects_watchdog_longer_than_the_iwdg_counts() {
    let src = patched("watchdog_ms    = 250", "watchdog_ms    = 32769");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::WatchdogOutOfRange(32769)
    ));
    // The bound itself is allowed.
    let src = patched("watchdog_ms    = 250", "watchdog_ms    = 32768");
    coxswain_manifest::compile(&src).expect("32 768 ms is the IWDG's longest, allowed");
}

// Rule 2: port not on the board profile.
#[test]
fn rejects_port_not_on_profile() {
    let src = patched("port     = \"uart4\"", "port     = \"uart9\"");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::PortNotOnProfile { port, .. } if port == "uart9"
    ));
}

// Rule 3: duplicate physical port claim among buses.
#[test]
fn rejects_duplicate_port_claim() {
    let src = patched("port     = \"can2\"", "port     = \"can1\"");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::DuplicatePort { port } if port == "can1"
    ));
}

// Rule 3: unique bus ids.
#[test]
fn rejects_duplicate_bus_id() {
    let src = patched("id       = \"legacy_gyro\"", "id       = \"ctrl\"");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::DuplicateBusId(id) if id == "ctrl"
    ));
}

// Rule 3: unique sensor ids.
#[test]
fn rejects_duplicate_sensor_id() {
    let src = patched("id      = \"mag_main\"", "id      = \"gnss_main\"");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::DuplicateSensorId(id) if id == "gnss_main"
    ));
}

// Rule 3: unique actuator ids.
#[test]
fn rejects_duplicate_actuator_id() {
    let src = patched(
        "id        = \"thruster_stbd\"",
        "id        = \"thruster_port\"",
    );
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::DuplicateActuatorId(id) if id == "thruster_port"
    ));
}

// Rule 3: unique claimant ids (D-025).
#[test]
fn rejects_duplicate_claimant_id() {
    let src = patched("id       = 1", "id       = 0");
    assert_eq!(expect_invalid(&src), ValidateError::DuplicateClaimantId(0));
}

// Rule 4: estimator lists reference only inner_loop sensors.
#[test]
fn rejects_estimator_reference_to_enrichment_sensor() {
    // Demote gnss_main; the estimator.gnss list still names it.
    let src = patched(
        "license = \"inner_loop\"\npos     = [1.20, 0.00, -0.85]",
        "license = \"enrichment\"\npos     = [1.20, 0.00, -0.85]",
    );
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::EstimatorSensorNotInnerLoop { list: "gnss", sensor } if sensor == "gnss_main"
    ));
}

// Rule 4: right role family per list.
#[test]
fn rejects_estimator_reference_with_wrong_role() {
    let src = patched(
        "heading = [\"mag_main\", \"gyro_retrofit\"]",
        "heading = [\"mag_main\", \"battery_main\"]",
    );
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::EstimatorSensorWrongRole { list: "heading", sensor } if sensor == "battery_main"
    ));
}

// Rule 4: unknown sensor in an estimator list.
#[test]
fn rejects_estimator_reference_to_unknown_sensor() {
    let src = patched("gnss    = [\"gnss_main\"]", "gnss    = [\"ghost\"]");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::UnknownEstimatorSensor { list: "gnss", sensor } if sensor == "ghost"
    ));
}

// Rule 4b: a sensor listed twice in one estimator set (D-032).
#[test]
fn rejects_duplicate_sensor_in_estimator_list() {
    let src = patched(
        "heading = [\"mag_main\", \"gyro_retrofit\"]",
        "heading = [\"mag_main\", \"mag_main\"]",
    );
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::EstimatorSensorDuplicated { list: "heading", sensor } if sensor == "mag_main"
    ));
}

// Rule 5: role = "ais" forces license = "enrichment" (D-014).
#[test]
fn rejects_inner_loop_ais() {
    let src = patched(
        "license = \"enrichment\"               # role",
        "license = \"inner_loop\"               # role",
    );
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::AisMustBeEnrichment { sensor } if sensor == "ais_main"
    ));
}

// D-030: a sensor authors only the role-physics sub-table matching its `role`.
// A [sensor.imu] block on the gnss sensor is a placement error.
#[test]
fn rejects_wrong_role_subtable() {
    let src = patched(
        "[sensor.gnss]\npps     = \"pps1\"                     # timing input, if wired",
        "[sensor.gnss]\npps     = \"pps1\"\n[sensor.imu]\norientation = \"x_fwd_z_down\"",
    );
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::SensorSubtableUnexpected { sensor, sub }
            if sensor == "gnss_main" && sub == "imu"
    ));
}

// Rule 6: fossen_3dof requires exactly the eight fields.
#[test]
fn rejects_fossen_params_with_missing_field() {
    let src = patched("n_r       = -19.5\n", "");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::ParamsShape {
            model: "fossen_3dof",
            ..
        }
    ));
}

#[test]
fn rejects_fossen_params_with_extra_field() {
    let src = patched("n_r       = -19.5", "n_r       = -19.5\nbogus     = 1.0");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::ParamsShape {
            model: "fossen_3dof",
            ..
        }
    ));
}

// D-042: the sway-yaw terms are optional, and absent is zero.
#[test]
fn fossen_optional_fields_default_to_zero() {
    let src = patched(
        "y_uv      = -80.2     # sway-yaw damping per m/s ahead (D-042)\n",
        "",
    );
    let m = coxswain_manifest::compile(&src).unwrap();
    let coxswain_contract::ModelParams::Fossen3Dof(p) = m.config.estimator.model else {
        panic!("not fossen_3dof");
    };
    assert_eq!(p.y_uv, 0.0);
    assert_eq!(p.n_ur, -82.7);
}

// D-042: well formed is not enough; the model must accept them.
#[test]
fn rejects_fossen_params_the_model_rejects() {
    for (from, to, why) in [
        ("n_r       = -19.5", "n_r       = 19.5", "NotDamping"),
        (
            "mass_kg   = 210.0",
            "mass_kg   = -300.0",
            "NonPositiveInertia",
        ),
    ] {
        let src = patched(from, to);
        match expect_invalid(&src) {
            ValidateError::ParamsRejected(got) => assert_eq!(got, why),
            other => panic!("{other:?}"),
        }
    }
}

// Rule 6: constant_velocity takes no params table.
#[test]
fn rejects_constant_velocity_with_params() {
    let src = patched(
        "model   = \"fossen_3dof\"",
        "model   = \"constant_velocity\"",
    );
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::ParamsShape {
            model: "constant_velocity",
            ..
        }
    ));
}

#[test]
fn rejects_unknown_model() {
    let src = patched("model   = \"fossen_3dof\"", "model   = \"magic_8_ball\"");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::UnknownModel(m) if m == "magic_8_ball"
    ));
}

// Rule 7: geofence ring must be closed.
#[test]
fn rejects_unclosed_geofence_ring() {
    let src = patched(
        "  [11.8912, 57.6693],\n  [11.8912, 57.6801],\n]",
        "  [11.8912, 57.6693],\n]",
    );
    assert_eq!(expect_invalid(&src), ValidateError::GeofenceNotClosed);
}

// Rule 7: at least 4 TOML vertices.
#[test]
fn rejects_geofence_ring_with_too_few_vertices() {
    let src = patched(
        "  [11.8912, 57.6801],\n  [11.9204, 57.6801],\n  [11.9204, 57.6693],\n  [11.8912, 57.6693],\n  [11.8912, 57.6801],\n]",
        "  [11.8912, 57.6801],\n  [11.9204, 57.6801],\n  [11.8912, 57.6801],\n]",
    );
    assert_eq!(
        expect_invalid(&src),
        ValidateError::GeofenceTooFewVertices { got: 3 }
    );
}

// Rule 7: nonzero area.
#[test]
fn rejects_degenerate_geofence_ring() {
    let src = patched(
        "  [11.8912, 57.6801],\n  [11.9204, 57.6801],\n  [11.9204, 57.6693],\n  [11.8912, 57.6693],\n  [11.8912, 57.6801],\n]",
        "  [11.0, 57.0],\n  [11.5, 57.0],\n  [12.0, 57.0],\n  [11.0, 57.0],\n]",
    );
    assert_eq!(expect_invalid(&src), ValidateError::GeofenceDegenerate);
}

// Rule 7: simple ring, no self-intersection. Asymmetric bowtie: a symmetric
// one has zero area and would hit the degeneracy check instead.
#[test]
fn rejects_self_intersecting_geofence_ring() {
    let src = patched(
        "  [11.9204, 57.6693],\n  [11.8912, 57.6693],",
        "  [11.8912, 57.6693],\n  [11.9500, 57.6693],",
    );
    assert_eq!(
        expect_invalid(&src),
        ValidateError::GeofenceSelfIntersecting
    );
}

// Rule 8: Cyphal node ids unique per bus, sensors and actuators together.
#[test]
fn rejects_duplicate_node_id_on_bus() {
    // battery_main takes thruster_port's node id on the ctrl bus.
    let src = patched("node_id = 21", "node_id = 11");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::DuplicateNodeId { bus, node_id: 11 } if bus == "ctrl"
    ));
}

// Rule 9: inner_loop on nmea0183_udp requires source_ip pinning (D-014).
#[test]
fn rejects_inner_loop_on_unpinned_udp_bus() {
    let src = patched("bus     = \"legacy_gyro\"", "bus     = \"ais_udp\"");
    let src = src.replace(
        "source_ip   = \"192.168.10.40\"  # guards against a second sender; promotion is moot here, AIS never promotes (D-014)\n",
        "",
    );
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::InnerLoopUdpUnpinned { sensor, bus }
            if sensor == "gyro_retrofit" && bus == "ais_udp"
    ));
}

// Rule 9: inner_loop on a network bus requires segment = "conn" (D-014).
#[test]
fn rejects_inner_loop_on_udp_bus_outside_conn_segment() {
    let src = patched("bus     = \"legacy_gyro\"", "bus     = \"ais_udp\"");
    let src = src.replace("segment     = \"conn\"", "segment     = \"shore\"");
    assert!(matches!(
        expect_invalid(&src),
        ValidateError::InnerLoopUdpBadSegment { sensor, bus }
            if sensor == "gyro_retrofit" && bus == "ais_udp"
    ));
}

// Rule 10: schema_version must be 13. A prior-version manifest (schema_version
// 11) is rejected outright now, same doctrine as every prior bump.
#[test]
fn rejects_unknown_schema_version() {
    let src = patched("schema_version = 14", "schema_version = 11");
    assert_eq!(
        expect_invalid(&src),
        ValidateError::UnsupportedSchemaVersion(11)
    );
}

// D-041: a stream goes stale before its owner is lost, and not at once.
#[test]
fn stream_stale_bounds() {
    for (ms, ok) in [
        (0, false),
        (199, false),
        (200, true),
        (1000, true),
        (1001, false),
    ] {
        let src = patched(
            "stream_stale_ms         = 500",
            &format!("stream_stale_ms = {ms}"),
        );
        assert_eq!(coxswain_manifest::compile(&src).is_ok(), ok, "{ms} ms");
    }
}

// The Keelson base path defaults to Keelson's own (D-038).
#[test]
fn keelson_base_path_defaults_to_keelson() {
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    assert_eq!(manifest.keelson.base_path.as_str(), "keelson");
    assert_eq!(manifest.keelson.connect, None);
    assert_eq!(manifest.conn_node.network, None);
}

/// The example with `extra` appended: TOML lets a later table define
/// `[keelson]` and `[conn_node.network]`.
fn with(extra: &str) -> String {
    format!("{EXAMPLE}\n{extra}\n")
}

#[test]
fn keelson_section_is_compiled() {
    let manifest = coxswain_manifest::compile(&with(
        "[keelson]\nbase_path = \"rise/fleet\"\nconnect = \"tls/router.example:7447\"",
    ))
    .unwrap();
    assert_eq!(manifest.keelson.base_path.as_str(), "rise/fleet");
    assert_eq!(
        manifest.keelson.connect.map(|c| c.as_str().to_string()),
        Some("tls/router.example:7447".into())
    );
}

// D-045: the base path left [manifest] for [keelson].
#[test]
fn keelson_base_path_is_no_longer_a_manifest_field() {
    let src = patched(
        "vessel_id      = \"example-vessel-01\"",
        "vessel_id      = \"example-vessel-01\"\nkeelson_base_path = \"rise/fleet\"",
    );
    assert!(matches!(
        coxswain_manifest::compile(&src),
        Err(CompileError::Toml(_))
    ));
}

#[test]
fn rejects_malformed_keelson_base_path() {
    for bad in [
        "",
        "rise/",
        "/rise",
        "rise//fleet",
        "@v0",
        "rise/*",
        "a$b",
        "a?b",
        "a#b",
    ] {
        let src = with(&format!("[keelson]\nbase_path = {bad:?}"));
        assert_eq!(
            expect_invalid(&src),
            ValidateError::KeelsonBasePathInvalid {
                base_path: bad.to_string()
            },
            "{bad:?}"
        );
    }
}

#[test]
fn rejects_malformed_keelson_connect() {
    for bad in ["", "tcp", "/10.0.0.1:7447", "tcp/", "TCP/10.0.0.1:7447"] {
        let src = with(&format!("[keelson]\nconnect = {bad:?}"));
        assert!(
            matches!(
                expect_invalid(&src),
                ValidateError::KeelsonConnectInvalid { .. }
            ),
            "{bad:?}"
        );
    }
    let long = format!("tcp/{}:7447", "a".repeat(30));
    assert!(matches!(
        expect_invalid(&with(&format!("[keelson]\nconnect = {long:?}"))),
        ValidateError::KeelsonConnectInvalid { .. }
    ));
}

const BENCH_KEELSON: &str = "[keelson]\nconnect = \"tcp/10.10.20.1:7447\"";

fn network(body: &str) -> String {
    with(&format!("{BENCH_KEELSON}\n[conn_node.network]\n{body}"))
}

#[test]
fn network_is_compiled() {
    let m = coxswain_manifest::compile(&network(
        "address = \"10.10.20.3/24\"\ngateway = \"10.10.20.254\"\nntp = \"192.168.1.10\"",
    ))
    .unwrap();
    assert_eq!(
        m.conn_node.network,
        Some(coxswain_manifest::NetworkEntry {
            address: [10, 10, 20, 3],
            prefix_len: 24,
            gateway: Some([10, 10, 20, 254]),
            ntp: Some(coxswain_manifest::SocketV4 {
                ip: [192, 168, 1, 10],
                port: 123
            }),
        })
    );
    let m = coxswain_manifest::compile(&network(
        "address = \"10.10.20.3/24\"\nntp = \"10.10.20.1:12323\"",
    ))
    .unwrap();
    let net = m.conn_node.network.unwrap();
    assert_eq!(net.gateway, None);
    assert_eq!(
        net.ntp,
        Some(coxswain_manifest::SocketV4 {
            ip: [10, 10, 20, 1],
            port: 12323
        })
    );
}

#[test]
fn rejects_unusable_network() {
    for (body, field) in [
        ("address = \"10.10.20.3\"", "address"),
        ("address = \"10.10.20.300/24\"", "address"),
        ("address = \"10.10.020.3/24\"", "address"),
        ("address = \"10.10.20.3/31\"", "address"),
        ("address = \"10.10.20.0/24\"", "address"),
        ("address = \"10.10.20.255/24\"", "address"),
        (
            "address = \"10.10.20.3/24\"\ngateway = \"10.10.21.1\"",
            "gateway",
        ),
        (
            "address = \"10.10.20.3/24\"\ngateway = \"10.10.20.3\"",
            "gateway",
        ),
        ("address = \"10.10.20.3/24\"\nntp = \"10.10.20.1:0\"", "ntp"),
        ("address = \"10.10.20.3/24\"\nntp = \"10.10.20.1:x\"", "ntp"),
        // Off the subnet with no gateway.
        ("address = \"10.10.20.3/24\"\nntp = \"192.168.1.10\"", "ntp"),
    ] {
        match expect_invalid(&network(body)) {
            ValidateError::NetworkInvalid { field: f, .. } => assert_eq!(f, field, "{body}"),
            e => panic!("{body}: {e:?}"),
        }
    }
}

#[test]
fn a_networked_node_needs_a_reachable_tcp_router() {
    let net = "[conn_node.network]\naddress = \"10.10.20.3/24\"";
    assert_eq!(
        expect_invalid(&with(net)),
        ValidateError::KeelsonConnectRequired
    );
    for connect in [
        "udp/10.10.20.1:7447",
        "tcp/router.local:7447",
        "tcp/10.10.20.1",
        "tcp/192.168.1.1:7447",
    ] {
        let src = with(&format!("[keelson]\nconnect = {connect:?}\n{net}"));
        assert!(
            matches!(
                expect_invalid(&src),
                ValidateError::KeelsonConnectInvalid { .. }
            ),
            "{connect}"
        );
    }
    // Through a gateway, off the subnet is fine.
    let src = with(&format!(
        "[keelson]\nconnect = \"tcp/192.168.1.1:7447\"\n{net}\ngateway = \"10.10.20.1\""
    ));
    coxswain_manifest::compile(&src).unwrap();
}

#[test]
fn rejects_network_on_hosted() {
    let src = network("address = \"10.10.20.3/24\"").replace(
        "board          = \"nucleo-h753zi\"",
        "board          = \"hosted\"",
    );
    assert_eq!(expect_invalid(&src), ValidateError::NetworkOnHosted);
}

// ------------------------------------------------------------- tampering

#[test]
fn tampered_payload_fails_crc() {
    let mut blob = example_blob();
    blob[20] ^= 0x01;
    assert_eq!(
        coxswain_manifest::read(&blob, &coxswain_manifest::public_key(&seed())),
        Err(ReadError::BadCrc)
    );
}

#[test]
fn tampered_signature_fails_verification() {
    let mut blob = example_blob();
    let last = blob.len() - 1;
    blob[last] ^= 0x01;
    assert_eq!(
        coxswain_manifest::read(&blob, &coxswain_manifest::public_key(&seed())),
        Err(ReadError::BadSignature)
    );
}

#[test]
fn wrong_public_key_fails_verification() {
    let blob = example_blob();
    let other = coxswain_manifest::public_key(&[7u8; 32]);
    assert_eq!(
        coxswain_manifest::read(&blob, &other),
        Err(ReadError::BadSignature)
    );
}

#[test]
fn truncated_blob_is_rejected() {
    let blob = example_blob();
    let truncated = &blob[..blob.len() - 10];
    assert_eq!(
        coxswain_manifest::read(truncated, &coxswain_manifest::public_key(&seed())),
        Err(ReadError::Truncated)
    );
}

/// A crafted `payload_len` near `u32::MAX` must fail cleanly (`Truncated`),
/// not panic: found via the thumbv7em cross-profile check
/// (coxswain-xprofile-check), which runs `read` against this exact input on
/// a real 32-bit `usize`, where the framing arithmetic (`HEADER_LEN +
/// payload_len`, etc.) used to overflow before this file's `checked_add`
/// fix. `usize` is 64-bit here, so this host test alone would never have
/// caught the bug; it now guards the fix.
#[test]
fn huge_declared_payload_len_is_rejected_not_overflowed() {
    let mut header = [0u8; 10];
    header[0..4].copy_from_slice(b"CXMN");
    header[4..6].copy_from_slice(&coxswain_manifest::SCHEMA_VERSION.to_le_bytes());
    header[6..10].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(
        coxswain_manifest::read(&header, &coxswain_manifest::public_key(&seed())),
        Err(ReadError::Truncated)
    );
}

#[test]
fn wrong_magic_is_rejected() {
    let mut blob = example_blob();
    blob[0] = b'X';
    assert_eq!(
        coxswain_manifest::read(&blob, &coxswain_manifest::public_key(&seed())),
        Err(ReadError::BadMagic)
    );
}

#[test]
fn wrong_header_version_is_rejected() {
    let mut blob = example_blob();
    blob[4] = 15;
    assert_eq!(
        coxswain_manifest::read(&blob, &coxswain_manifest::public_key(&seed())),
        Err(ReadError::BadVersion(15))
    );
}

// The pre-bump wire version (4) is not just "some other version": it used to
// be valid, so it gets its own case rather than riding on the generic
// wrong-version test above.
#[test]
fn old_schema_version_blob_is_rejected() {
    let mut blob = example_blob();
    blob[4] = 4;
    assert_eq!(
        coxswain_manifest::read(&blob, &coxswain_manifest::public_key(&seed())),
        Err(ReadError::BadVersion(4))
    );
}

// ------------------------------------------------------------- host tool

#[test]
fn host_tool_compiles_and_inspects() {
    use std::process::Command;

    let tool = env!("CARGO_BIN_EXE_coxswain-manifest");
    let dir = std::env::temp_dir().join(format!("coxswain-manifest-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let toml_path = dir.join("example.toml");
    let seed_path = dir.join("test.seed");
    let blob_path = dir.join("example.cxmanifest");
    std::fs::write(&toml_path, EXAMPLE).unwrap();
    std::fs::write(&seed_path, SEED).unwrap();

    let validate = Command::new(tool)
        .args(["validate", toml_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(validate.status.success(), "validate failed: {validate:?}");

    let compile = Command::new(tool)
        .args([
            "compile",
            toml_path.to_str().unwrap(),
            "--key",
            seed_path.to_str().unwrap(),
            "-o",
            blob_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(compile.status.success(), "compile failed: {compile:?}");

    let pubkey_hex: String = coxswain_manifest::public_key(&seed())
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    let inspect = Command::new(tool)
        .args([
            "inspect",
            blob_path.to_str().unwrap(),
            "--pubkey",
            &pubkey_hex,
        ])
        .output()
        .unwrap();
    assert!(inspect.status.success(), "inspect failed: {inspect:?}");
    let stdout = String::from_utf8(inspect.stdout).unwrap();
    assert!(stdout.contains("example-vessel-01"));
    assert!(stdout.contains("revision:  7"));
    // The hash inspect prints is the hash compile printed.
    let compiled_hash = String::from_utf8(compile.stdout).unwrap();
    assert!(stdout.contains(compiled_hash.trim()));

    std::fs::remove_dir_all(&dir).ok();
}

// ------------------------------------------------------- stations (D-041)

/// The example with its autonomy claimant given these fields.
fn with_autonomy(fields: &str) -> String {
    patched(
        "name     = \"autonomy\"",
        &format!("name     = \"autonomy\"\n{fields}"),
    )
}

#[test]
fn stations_compile() {
    let src = with_autonomy("caller = \"sv-aurora/nav\"\nmay_reset = true")
        + "\n[helm]\nmax_surge_n = 100.0\nmax_yaw_nm = 50.0\n";
    let m = coxswain_manifest::compile(&src).unwrap();
    let stations = m.stations.as_slice();
    assert_eq!(stations.len(), 1);
    assert_eq!(
        (
            stations[0].id,
            stations[0].caller.as_str(),
            stations[0].may_reset
        ),
        (0, "sv-aurora/nav", true)
    );
    assert_eq!(m.helm.unwrap().max_surge_n, 100.0);
    // Survives the blob.
    let blob = coxswain_manifest::write(&m, &seed());
    let read = coxswain_manifest::read(&blob, &coxswain_manifest::public_key(&seed())).unwrap();
    assert_eq!(read.stations, m.stations);
    assert_eq!(read.helm, m.helm);

    let m = coxswain_manifest::compile(EXAMPLE).unwrap();
    assert!(m.stations.is_empty() && m.helm.is_none());
}

#[test]
fn bad_stations_are_refused() {
    for fields in [
        "caller = \"aurora\"\nmay_reset = true",
        "caller = \"Aurora/nav\"\nmay_reset = true",
        "caller = \"aurora/*\"\nmay_reset = true",
        // The vessel's own token would keep these alive for ever.
        "caller = \"example-vessel-01/coxswain\"\nmay_reset = true",
        "caller = \"example-vessel-01/coxswain/nav\"\nmay_reset = true",
        "may_reset = true",
    ] {
        assert!(
            matches!(
                expect_invalid(&with_autonomy(fields)),
                ValidateError::Claimant { id: 0, .. }
            ),
            "{fields}"
        );
    }
    assert_eq!(
        expect_invalid(&with_autonomy("caller = \"a/b\"")),
        ValidateError::NobodyMayReset
    );
    let twice = with_autonomy("caller = \"a/b\"\nmay_reset = true")
        + "\n[[claimant]]\nname = \"x\"\nid = 5\npriority = 0\ncaller = \"a/b\"\n";
    assert!(matches!(
        expect_invalid(&twice),
        ValidateError::Claimant { id: 5, .. }
    ));
    // One more than the supervisor can register beside AUTONOMY.
    let mut many = EXAMPLE.replace(
        "name     = \"rc\"\nid       = 1\npriority = 100",
        "name = \"x\"\nid = 99\npriority = 0",
    );
    many = many.replace(
        "name     = \"autonomy\"\nid       = 0",
        "name = \"first\"\nid = 10\ncaller = \"a/first\"\nmay_reset = true",
    );
    for id in 11..18 {
        many += &format!(
            "\n[[claimant]]\nname = \"x\"\nid = {id}\npriority = 0\ncaller = \"a/c{id}\"\n"
        );
    }
    assert!(matches!(
        expect_invalid(&many),
        ValidateError::TooMany {
            what: "claimants",
            ..
        }
    ));
    let anchor = "conn_grant_default      = \"none\"";
    let boot = format!(
        "{}\n[[claimant]]\nname = \"x\"\nid = 5\npriority = 0\ncaller = \"a/b\"\nmay_reset = true\n",
        patched(anchor, "conn_grant_default = \"autonomy\"")
    );
    assert_eq!(expect_invalid(&boot), ValidateError::BootHolderHasNoCaller);
    let named = boot.replace(
        "name     = \"autonomy\"",
        "name = \"autonomy\"\ncaller = \"a/nav\"",
    );
    assert!(coxswain_manifest::compile(&named).is_ok());
    let helm = format!("{EXAMPLE}\n[helm]\nmax_surge_n = 0.0\nmax_yaw_nm = 50.0\n");
    assert_eq!(
        expect_invalid(&helm),
        ValidateError::HelmMaximumNotPositive {
            field: "max_surge_n"
        }
    );
}

// D-046: the log level defaults to info and takes Foxglove's names.
#[test]
fn keelson_log_level_is_compiled() {
    let manifest = coxswain_manifest::compile(EXAMPLE).unwrap();
    assert_eq!(manifest.keelson.log_level, LogLevel::Info);
    for (name, level) in [
        ("debug", LogLevel::Debug),
        ("info", LogLevel::Info),
        ("warning", LogLevel::Warning),
        ("error", LogLevel::Error),
    ] {
        let manifest =
            coxswain_manifest::compile(&with(&format!("[keelson]\nlog_level = {name:?}"))).unwrap();
        assert_eq!(manifest.keelson.log_level, level, "{name}");
    }
}

#[test]
fn rejects_unknown_keelson_log_level() {
    for bad in ["fatal", "warn", "INFO", ""] {
        let src = with(&format!("[keelson]\nlog_level = {bad:?}"));
        assert!(
            coxswain_manifest::compile(&src).is_err(),
            "{bad:?} accepted"
        );
    }
}
