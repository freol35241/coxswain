//! SNTP (RFC 4330) for the conn node's wall clock (D-044): the request,
//! the checks on a reply, and the wall time it implies. No I/O: the board
//! sends and receives, this only reads and writes the 48 bytes.

pub const PACKET_LEN: usize = 48;

/// Seconds from the NTP epoch (1900) to the Unix epoch (1970).
const NTP_TO_UNIX_S: i128 = 2_208_988_800;
const NS: i128 = 1_000_000_000;

/// Why a reply was not used.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Reject {
    Short,
    /// Not mode 4 (server).
    NotServer,
    /// Leap indicator 3 or stratum 0 (kiss-o'-death) or past 15: the server
    /// has no time to give.
    Unsynchronized,
    /// The originate timestamp is not our transmit nonce: a stale or
    /// spoofed reply.
    NotOurs,
    NoTransmitTime,
}

/// A client request whose transmit timestamp is `nonce`, which a server
/// echoes as the originate timestamp. Not a time: the board's own wall
/// clock may be decades off, and the reply is matched by it, nothing else.
pub fn request(nonce: u64) -> [u8; PACKET_LEN] {
    let mut p = [0u8; PACKET_LEN];
    p[0] = 4 << 3 | 3; // LI 0, version 4, mode 3 (client)
    p[40..48].copy_from_slice(&nonce.to_be_bytes());
    p
}

/// A server's receive and transmit times, Unix nanoseconds.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Reply {
    pub received_ns: i128,
    pub transmitted_ns: i128,
}

/// An NTP timestamp as Unix nanoseconds. Era 0 ends in 2036: a seconds
/// field below 2^31 is read as era 1, so this holds from 1968 to 2104.
fn unix_ns(ts: [u8; 8]) -> i128 {
    let secs = u32::from_be_bytes([ts[0], ts[1], ts[2], ts[3]]);
    let frac = u32::from_be_bytes([ts[4], ts[5], ts[6], ts[7]]);
    let era = if secs < 1 << 31 { 1i128 << 32 } else { 0 };
    let secs = i128::from(secs) + era - NTP_TO_UNIX_S;
    secs * NS + ((i128::from(frac) * NS) >> 32)
}

fn field(p: &[u8], at: usize) -> [u8; 8] {
    let mut out = [0u8; 8];
    out.copy_from_slice(&p[at..at + 8]);
    out
}

pub fn parse(p: &[u8], nonce: u64) -> Result<Reply, Reject> {
    if p.len() < PACKET_LEN {
        return Err(Reject::Short);
    }
    if p[0] & 0x07 != 4 {
        return Err(Reject::NotServer);
    }
    let stratum = p[1];
    if p[0] >> 6 == 3 || stratum == 0 || stratum > 15 {
        return Err(Reject::Unsynchronized);
    }
    if field(p, 24) != nonce.to_be_bytes() {
        return Err(Reject::NotOurs);
    }
    let transmit = field(p, 40);
    if transmit == [0; 8] {
        return Err(Reject::NoTransmitTime);
    }
    Ok(Reply {
        received_ns: unix_ns(field(p, 32)),
        transmitted_ns: unix_ns(transmit),
    })
}

impl Reply {
    /// The wall time when the reply arrived, for a request sent at
    /// monotonic `sent_ns` and answered at `arrived_ns`: the server's
    /// transmit time plus half the round trip spent off the server.
    pub fn wall_at_arrival(&self, sent_ns: u64, arrived_ns: u64) -> i128 {
        let round_trip = i128::from(arrived_ns.saturating_sub(sent_ns));
        let in_server = (self.transmitted_ns - self.received_ns).max(0);
        self.transmitted_ns + (round_trip - in_server).max(0) / 2
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2026-12-19T12:00:00Z.
    const NOON_UNIX: u64 = 1_766_145_600;

    fn ntp(unix_s: u64, frac: u32) -> [u8; 8] {
        let secs = (unix_s + NTP_TO_UNIX_S as u64) as u32;
        let mut out = [0u8; 8];
        out[..4].copy_from_slice(&secs.to_be_bytes());
        out[4..].copy_from_slice(&frac.to_be_bytes());
        out
    }

    fn reply(nonce: u64) -> [u8; PACKET_LEN] {
        let mut p = [0u8; PACKET_LEN];
        p[0] = 4 << 3 | 4;
        p[1] = 2;
        p[24..32].copy_from_slice(&nonce.to_be_bytes());
        p[32..40].copy_from_slice(&ntp(NOON_UNIX, 0));
        p[40..48].copy_from_slice(&ntp(NOON_UNIX, 1 << 31));
        p
    }

    #[test]
    fn a_request_is_a_v4_client_carrying_the_nonce() {
        let p = request(0x0102_0304_0506_0708);
        assert_eq!(p[0], 0x23);
        assert_eq!(&p[40..], &[1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(p[1..40].iter().all(|&b| b == 0));
    }

    #[test]
    fn a_reply_reads_as_unix_time() {
        let r = parse(&reply(7), 7).unwrap();
        assert_eq!(r.received_ns, i128::from(NOON_UNIX) * NS);
        assert_eq!(r.transmitted_ns, i128::from(NOON_UNIX) * NS + NS / 2);
    }

    #[test]
    fn era_1_after_2036() {
        // 2040-01-01: NTP seconds have wrapped past 2^32.
        let unix_2040: u64 = 2_208_988_800;
        let secs = ((unix_2040 + NTP_TO_UNIX_S as u64) % (1 << 32)) as u32;
        let mut ts = [0u8; 8];
        ts[..4].copy_from_slice(&secs.to_be_bytes());
        assert_eq!(unix_ns(ts), i128::from(unix_2040) * NS);
    }

    #[test]
    fn rejects_what_is_not_a_usable_answer() {
        assert_eq!(parse(&reply(7)[..47], 7), Err(Reject::Short));
        assert_eq!(parse(&reply(7), 8), Err(Reject::NotOurs));
        let mut p = reply(7);
        p[0] = 4 << 3 | 3;
        assert_eq!(parse(&p, 7), Err(Reject::NotServer));
        for (b0, stratum) in [(3 << 6 | 4 << 3 | 4, 2), (4 << 3 | 4, 0), (4 << 3 | 4, 16)] {
            let mut p = reply(7);
            p[0] = b0;
            p[1] = stratum;
            assert_eq!(parse(&p, 7), Err(Reject::Unsynchronized));
        }
        let mut p = reply(7);
        p[40..48].fill(0);
        assert_eq!(parse(&p, 7), Err(Reject::NoTransmitTime));
    }

    #[test]
    fn arrival_adds_half_the_network_time() {
        let r = Reply {
            received_ns: 1_000 * NS,
            transmitted_ns: 1_000 * NS + 2_000_000, // 2 ms in the server
        };
        // 10 ms round trip, 2 of them in the server: 4 ms back.
        assert_eq!(
            r.wall_at_arrival(5_000_000, 15_000_000),
            1_000 * NS + 6_000_000
        );
        // Clock steps never make the estimate earlier than transmit.
        assert_eq!(r.wall_at_arrival(15, 5), r.transmitted_ns);
    }
}
