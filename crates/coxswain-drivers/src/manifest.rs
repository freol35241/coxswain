//! Driver configs from the compiled manifest, shared by every profile that
//! runs these drivers (hosted, the conn node), so a bus is wired by the
//! same rules wherever it terminates.

use coxswain_contract::{BoundedList, EffectorKind, MAX_EFFECTORS, SensorRole};
use coxswain_manifest::{
    BusEntry, ChecksumMode, CompiledManifest, EffectorOutput, Nmea0183Quirks, SensorEntry,
};
use coxswain_nmea0183::Quirks;

use crate::actuator_serial::PwmChannel;
use crate::gnss0183;

/// Position std when GGA carries no HDOP: GGA carries no quality figure
/// worth trusting beyond HDOP (see gnss0183's crude-and-known-to-be-crude
/// doc comment).
pub const NMEA0183_FALLBACK_STD_M: f64 = 25.0;
/// HDT carries no quality figure at all, so every heading gets this.
pub const NMEA0183_HEADING_STD_RAD: f64 = 0.02;

/// The GNSS-over-0183 driver's config for `bus`: the `nmea0183` sensors
/// on it with a gnss or heading role, their talker and sentence filter,
/// and the bus's checksum mode. None if no such sensor is on it.
pub fn gnss0183_config(bus: &BusEntry, sensors: &[SensorEntry]) -> Option<gnss0183::Config> {
    let (mut position, mut heading, mut quirks) = (None, None, None);
    for s in sensors
        .iter()
        .filter(|s| s.bus.as_str() == bus.id.as_str() && s.driver.as_str() == "nmea0183")
    {
        match s.role {
            SensorRole::Gnss => position = Some(s.id),
            SensorRole::Heading => heading = Some(s.id),
            _ => {}
        }
        quirks = quirks.or(s.nmea0183);
    }
    // Whichever side is absent falls back to the other's id: a bus with no
    // sensor declared for that role never produces the matching sentence
    // (GGA vs. HDT), so the placeholder id is never actually attributed.
    let (position_sensor, heading_sensor) = match (position, heading) {
        (None, None) => return None,
        (Some(p), h) => (p, h.unwrap_or(p)),
        (None, Some(h)) => (h, h),
    };
    Some(gnss0183::Config {
        position_sensor,
        heading_sensor,
        uere_m: gnss0183::DEFAULT_UERE_M,
        fallback_std_m: NMEA0183_FALLBACK_STD_M,
        heading_std_rad: NMEA0183_HEADING_STD_RAD,
        filter: accept_filter(quirks),
        quirks: Quirks {
            checksum_required: matches!(bus.checksum, ChecksumMode::Required),
        },
    })
}

/// Translates the manifest's raw talker/sentence strings (carried opaque by
/// the compiler; the schema doc says resolution is the driver layer's job)
/// into `gnss0183::AcceptFilter`. An unrecognized sentence name is dropped
/// rather than rejected: this driver only understands GGA/RMC/HDT/VTG/GST,
/// and a filter entry that can never match anything would silently starve
/// it rather than failing loudly, so an unknown name is treated the same as
/// "not listed" (accept everything on that axis).
fn accept_filter(quirks: Option<Nmea0183Quirks>) -> gnss0183::AcceptFilter {
    let mut filter = gnss0183::AcceptFilter::default();
    let Some(q) = quirks else { return filter };
    for t in q.talkers.iter() {
        let bytes = t.as_str().as_bytes();
        if bytes.len() == 2 {
            let _ = filter.talkers.push([bytes[0], bytes[1]]);
        }
    }
    for s in q.sentences.iter() {
        let kind = match s.as_str() {
            "GGA" => Some(gnss0183::SentenceKind::Gga),
            "RMC" => Some(gnss0183::SentenceKind::Rmc),
            "HDT" => Some(gnss0183::SentenceKind::Hdt),
            "VTG" => Some(gnss0183::SentenceKind::Vtg),
            "GST" => Some(gnss0183::SentenceKind::Gst),
            _ => None,
        };
        if let Some(kind) = kind {
            let _ = filter.sentences.push(kind);
        }
    }
    filter
}

/// The `$CXOUT` channels of one `actuator_uart` bus, in wire order: each
/// serial effector on it with its PWM calibration and physical limits.
/// The compiler has refused a bus whose channels are not contiguous from
/// 0, so channel `n` is the `n`th field.
pub fn serial_channels(
    manifest: &CompiledManifest,
    bus_id: &str,
) -> BoundedList<PwmChannel, MAX_EFFECTORS> {
    let effectors = manifest.effectors.as_slice();
    let on_channel = |wanted: u16| {
        effectors
            .iter()
            .enumerate()
            .find_map(|(i, entry)| match entry.output {
                // Serial outputs only; Cyphal effectors are driven by the
                // Cyphal actuator path (D-029), not rendered to $CXOUT.
                EffectorOutput::Serial { channel, pwm }
                    if channel == wanted && entry.bus.as_str() == bus_id =>
                {
                    let (max_pos, max_neg) =
                        effector_limits(&manifest.config.effectors.as_slice()[i].kind);
                    Some(PwmChannel {
                        effector_index: i,
                        us_min: pwm.us_min,
                        us_center: pwm.us_center,
                        us_max: pwm.us_max,
                        reversed: pwm.reversed,
                        max_pos,
                        max_neg,
                    })
                }
                _ => None,
            })
    };
    let mut out = BoundedList::new();
    let mut channel = 0;
    while let Some(ch) = on_channel(channel) {
        let _ = out.push(ch);
        channel += 1;
    }
    out
}

/// An effector's largest physical output each way: thrust in newtons, or
/// rudder angle in radians.
fn effector_limits(kind: &EffectorKind) -> (f64, f64) {
    match *kind {
        EffectorKind::FixedThruster {
            max_thrust_fwd_n,
            max_thrust_rev_n,
            ..
        } => (max_thrust_fwd_n, max_thrust_rev_n),
        EffectorKind::Rudder { max_angle_rad, .. } => (max_angle_rad, max_angle_rad),
    }
}
