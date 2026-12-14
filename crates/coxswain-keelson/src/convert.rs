//! Contract <-> protobuf conversions and Envelope framing. Everything on the
//! wire rides `core.Envelope`; everything inside the process is a contract
//! type. Angles are radians inside, degrees on the wire (Keelson subjects
//! are degree-valued); positions are radians inside, degrees on the wire.

use std::time::{SystemTime, UNIX_EPOCH};

use coxswain_contract::Covariance;
use prost::Message;

use crate::error::Error;
use crate::proto::core::Envelope;

pub fn wall_to_proto(t: SystemTime) -> prost_types::Timestamp {
    // Pre-epoch wall clocks saturate to the epoch; not worth carrying.
    let d = t.duration_since(UNIX_EPOCH).unwrap_or_default();
    prost_types::Timestamp {
        seconds: d.as_secs() as i64,
        nanos: d.subsec_nanos() as i32,
    }
}

pub(crate) fn proto_to_wall(t: &prost_types::Timestamp) -> Result<SystemTime, Error> {
    let seconds = u64::try_from(t.seconds).map_err(|_| Error::Protocol("pre-epoch timestamp"))?;
    let nanos = u32::try_from(t.nanos).map_err(|_| Error::Protocol("negative timestamp nanos"))?;
    Ok(UNIX_EPOCH + std::time::Duration::new(seconds, nanos))
}

/// Wrap a payload message in a `core.Envelope` and encode it.
pub(crate) fn seal(t_wall: SystemTime, payload: &impl Message) -> Vec<u8> {
    Envelope {
        enclosed_at: Some(wall_to_proto(t_wall)),
        payload: payload.encode_to_vec(),
    }
    .encode_to_vec()
}

/// Decode a `core.Envelope` and return (enclosed_at, payload bytes). An
/// envelope without enclosed_at is rejected: strict by default.
pub(crate) fn open(bytes: &[u8]) -> Result<(SystemTime, Vec<u8>), Error> {
    let envelope = Envelope::decode(bytes)?;
    let enclosed_at = envelope
        .enclosed_at
        .as_ref()
        .ok_or(Error::Protocol("envelope missing enclosed_at"))?;
    Ok((proto_to_wall(enclosed_at)?, envelope.payload))
}

/// Heading for the wire: radians (NED, clockwise from true north) to degrees
/// wrapped to [0, 360).
pub(crate) fn heading_deg(heading_rad: f64) -> f64 {
    heading_rad.to_degrees().rem_euclid(360.0)
}

/// NED state covariance (order [n, e, psi, u, v, r]) to the ENU 9-element
/// row-major position covariance of foxglove.LocationFix. Up is unmodelled
/// in the 3-DOF state, so the third row/column is zero and the fix must be
/// marked APPROXIMATED.
pub fn ned_cov_to_enu(cov: &Covariance) -> [f64; 9] {
    [
        cov[1][1], cov[1][0], 0.0, // E row: ee, en, eu
        cov[0][1], cov[0][0], 0.0, // N row: ne, nn, nu
        0.0, 0.0, 0.0, // U row
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ned_cov_to_enu_swaps_n_and_e() {
        let mut cov: Covariance = [[0.0; 6]; 6];
        cov[0][0] = 1.0; // nn
        cov[1][1] = 4.0; // ee
        cov[0][1] = 0.5; // ne
        cov[1][0] = 0.5; // en
        let enu = ned_cov_to_enu(&cov);
        assert_eq!(enu, [4.0, 0.5, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0, 0.0]);
    }

    #[test]
    fn heading_wraps_to_0_360() {
        assert!((heading_deg(-core::f64::consts::FRAC_PI_2) - 270.0).abs() < 1e-9);
        assert!((heading_deg(3.0 * core::f64::consts::PI) - 180.0).abs() < 1e-9);
        assert_eq!(heading_deg(0.0), 0.0);
    }

    #[test]
    fn envelope_seal_open_roundtrip() {
        let t = UNIX_EPOCH + std::time::Duration::new(1_700_000_000, 123_456_789);
        let inner = crate::proto::coxswain::ManifestInfo {
            revision: 7,
            ..Default::default()
        };
        let bytes = seal(t, &inner);
        let (t2, payload) = open(&bytes).unwrap();
        assert_eq!(t, t2);
        assert_eq!(
            crate::proto::coxswain::ManifestInfo::decode(payload.as_slice()).unwrap(),
            inner
        );
    }
}
