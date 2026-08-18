//! Keeping track of the aircraft heard.
//!
//! Aircraft do not send everything at once. Identification, position and
//! velocity arrive in separate messages seconds apart, and a position needs
//! two messages of opposite parity, so what is known about an aircraft is
//! assembled over time rather than read from one frame.
//!
//! Fixed capacity and no allocation: this runs on the same board as the
//! sample reader.

use crate::message::{decode, position, Payload};

/// Aircraft tracked at once. Rarely approached outside a busy airport, and an
/// overflow drops the least recently heard rather than the newcomer.
pub const CAPACITY: usize = 48;

/// How long without a message before an aircraft is forgotten, in
/// milliseconds. Aircraft transmit every second or so, so a minute of silence
/// means out of range rather than quiet.
pub const EXPIRY_MS: u64 = 60_000;

#[derive(Clone, Copy, Default)]
struct Cpr {
    lat: u32,
    lon: u32,
    at_ms: u64,
    valid: bool,
}

#[derive(Clone, Copy)]
pub struct Aircraft {
    pub icao: u32,
    pub callsign: [u8; 8],
    pub has_callsign: bool,
    pub altitude_ft: Option<i32>,
    pub ground_speed_kt: Option<f32>,
    pub heading_deg: Option<f32>,
    pub vertical_rate_fpm: Option<i32>,
    pub latitude: Option<f32>,
    pub longitude: Option<f32>,
    pub messages: u32,
    pub last_seen_ms: u64,
    even: Cpr,
    odd: Cpr,
}

impl Aircraft {
    const fn new(icao: u32, now_ms: u64) -> Self {
        Self {
            icao,
            callsign: [b' '; 8],
            has_callsign: false,
            altitude_ft: None,
            ground_speed_kt: None,
            heading_deg: None,
            vertical_rate_fpm: None,
            latitude: None,
            longitude: None,
            messages: 0,
            last_seen_ms: now_ms,
            even: Cpr { lat: 0, lon: 0, at_ms: 0, valid: false },
            odd: Cpr { lat: 0, lon: 0, at_ms: 0, valid: false },
        }
    }
}

#[derive(Default)]
pub struct Stats {
    /// Frames whose parity checked out.
    pub accepted: u32,
    /// Preambles found that failed parity. Mostly noise, and a useful sign of
    /// how hard the receiver is working.
    pub rejected: u32,
}

pub struct Tracker {
    aircraft: [Option<Aircraft>; CAPACITY],
    pub stats: Stats,
}

impl Default for Tracker {
    fn default() -> Self {
        Self::new()
    }
}

impl Tracker {
    pub const fn new() -> Self {
        Self {
            aircraft: [None; CAPACITY],
            stats: Stats { accepted: 0, rejected: 0 },
        }
    }

    /// Notes a frame that failed parity.
    pub fn note_rejected(&mut self) {
        self.stats.rejected = self.stats.rejected.saturating_add(1);
    }

    /// Folds one valid frame into what is known.
    ///
    /// Returns the aircraft's address when the frame was understood.
    pub fn ingest(&mut self, frame: &[u8], now_ms: u64) -> Option<u32> {
        let message = decode(frame)?;
        self.stats.accepted = self.stats.accepted.saturating_add(1);

        let index = self.slot_for(message.icao, now_ms)?;
        let entry = self.aircraft[index].as_mut()?;
        entry.last_seen_ms = now_ms;
        entry.messages = entry.messages.saturating_add(1);

        match message.payload {
            Payload::Identification { callsign } => {
                entry.callsign = callsign;
                entry.has_callsign = true;
            }
            Payload::Velocity {
                ground_speed_kt,
                heading_deg,
                vertical_rate_fpm,
            } => {
                entry.ground_speed_kt = Some(ground_speed_kt);
                entry.heading_deg = Some(heading_deg);
                entry.vertical_rate_fpm = Some(vertical_rate_fpm);
            }
            Payload::Position {
                altitude_ft,
                odd,
                lat_cpr,
                lon_cpr,
            } => {
                if altitude_ft.is_some() {
                    entry.altitude_ft = altitude_ft;
                }
                let slot = if odd { &mut entry.odd } else { &mut entry.even };
                *slot = Cpr {
                    lat: lat_cpr,
                    lon: lon_cpr,
                    at_ms: now_ms,
                    valid: true,
                };

                // A pair only gives a position if both halves are recent. An
                // aircraft moves, so pairing a fresh message with a stale one
                // puts it somewhere it has not been.
                if entry.even.valid
                    && entry.odd.valid
                    && entry.even.at_ms.abs_diff(entry.odd.at_ms) < 10_000
                {
                    let even_newer = entry.even.at_ms >= entry.odd.at_ms;
                    if let Some((lat, lon)) = position(
                        entry.even.lat,
                        entry.even.lon,
                        entry.odd.lat,
                        entry.odd.lon,
                        even_newer,
                    ) {
                        entry.latitude = Some(lat);
                        entry.longitude = Some(lon);
                    }
                }
            }
            Payload::Other { .. } => {}
        }

        Some(message.icao)
    }

    fn slot_for(&mut self, icao: u32, now_ms: u64) -> Option<usize> {
        if let Some(i) = self
            .aircraft
            .iter()
            .position(|a| a.is_some_and(|a| a.icao == icao))
        {
            return Some(i);
        }
        if let Some(i) = self.aircraft.iter().position(|a| a.is_none()) {
            self.aircraft[i] = Some(Aircraft::new(icao, now_ms));
            return Some(i);
        }
        // Full: replace whichever has been silent longest, so a busy sky
        // keeps the aircraft actually transmitting rather than the first ones
        // heard.
        let oldest = self
            .aircraft
            .iter()
            .enumerate()
            .min_by_key(|(_, a)| a.map(|a| a.last_seen_ms).unwrap_or(0))
            .map(|(i, _)| i)?;
        self.aircraft[oldest] = Some(Aircraft::new(icao, now_ms));
        Some(oldest)
    }

    /// Forgets aircraft not heard from recently.
    pub fn expire(&mut self, now_ms: u64) {
        for slot in self.aircraft.iter_mut() {
            if let Some(a) = slot {
                if now_ms.saturating_sub(a.last_seen_ms) > EXPIRY_MS {
                    *slot = None;
                }
            }
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = &Aircraft> {
        self.aircraft.iter().filter_map(|a| a.as_ref())
    }

    pub fn count(&self) -> usize {
        self.aircraft.iter().filter(|a| a.is_some()).count()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;

    const fn hex(text: &[u8; 28]) -> [u8; 14] {
        const fn nibble(c: u8) -> u8 {
            match c {
                b'0'..=b'9' => c - b'0',
                b'A'..=b'F' => c - b'A' + 10,
                _ => 0,
            }
        }
        let mut out = [0u8; 14];
        let mut i = 0;
        while i < 14 {
            out[i] = (nibble(text[i * 2]) << 4) | nibble(text[i * 2 + 1]);
            i += 1;
        }
        out
    }

    const IDENT: [u8; 14] = hex(b"8D4840D6202CC371C32CE0576098");
    const POS_EVEN: [u8; 14] = hex(b"8D40621D58C382D690C8AC2863A7");
    const POS_ODD: [u8; 14] = hex(b"8D40621D58C386435CC412692AD6");
    const VELOCITY: [u8; 14] = hex(b"8D485020994409940838175B284F");

    #[test]
    fn what_is_known_accumulates_across_messages() {
        // An aircraft sends identification, position and velocity separately,
        // so none of them alone is a complete picture.
        let mut t = Tracker::new();
        t.ingest(&POS_EVEN, 1_000);
        t.ingest(&POS_ODD, 1_500);

        let a = t.iter().find(|a| a.icao == 0x40621D).expect("tracked");
        assert_eq!(a.altitude_ft, Some(38_000));
        assert!(a.latitude.is_some(), "a pair should give a position");
        assert!(!a.has_callsign, "no identification message was sent");
        assert_eq!(a.messages, 2);
    }

    #[test]
    fn one_position_message_alone_gives_no_position() {
        // The single most common misunderstanding about ADS-B: a position
        // message does not contain a position.
        let mut t = Tracker::new();
        t.ingest(&POS_EVEN, 1_000);
        let a = t.iter().next().expect("tracked");
        assert!(a.latitude.is_none());
        assert_eq!(a.altitude_ft, Some(38_000), "altitude does arrive alone");
    }

    #[test]
    fn a_stale_half_is_not_paired_with_a_fresh_one() {
        // Aircraft move. Pairing messages far apart in time puts one somewhere
        // it has never been, which looks like a plausible position.
        let mut t = Tracker::new();
        t.ingest(&POS_EVEN, 1_000);
        t.ingest(&POS_ODD, 60_000);
        let a = t.iter().next().expect("tracked");
        assert!(a.latitude.is_none(), "stale pair should be refused");
    }

    #[test]
    fn different_aircraft_get_different_entries() {
        let mut t = Tracker::new();
        t.ingest(&IDENT, 100);
        t.ingest(&VELOCITY, 200);
        assert_eq!(t.count(), 2);
        let ident = t.iter().find(|a| a.icao == 0x4840D6).unwrap();
        assert_eq!(&ident.callsign, b"KLM1023 ");
        let vel = t.iter().find(|a| a.icao == 0x485020).unwrap();
        assert!(vel.ground_speed_kt.is_some());
    }

    #[test]
    fn silent_aircraft_are_forgotten() {
        let mut t = Tracker::new();
        t.ingest(&IDENT, 1_000);
        t.expire(1_000 + EXPIRY_MS / 2);
        assert_eq!(t.count(), 1, "still recent");
        t.expire(1_000 + EXPIRY_MS + 1);
        assert_eq!(t.count(), 0, "should have expired");
    }

    #[test]
    fn a_full_table_drops_the_quietest_not_the_newest() {
        // A busy sky should keep the aircraft actually transmitting.
        let mut t = Tracker::new();
        for i in 0..CAPACITY as u64 {
            let mut frame = IDENT;
            frame[1] = i as u8;
            // Parity will fail, so ingest directly through the table instead.
            let _ = frame;
            t.aircraft[i as usize] = Some(Aircraft::new(0x100000 + i as u32, i * 10));
        }
        assert_eq!(t.count(), CAPACITY);

        // The oldest entry is the one at time 0.
        t.ingest(&IDENT, 999_999);
        assert!(
            t.iter().any(|a| a.icao == 0x4840D6),
            "the new aircraft should have been admitted"
        );
        assert!(
            !t.iter().any(|a| a.icao == 0x100000),
            "the quietest should have been dropped"
        );
    }

    #[test]
    fn rejected_frames_are_counted_separately() {
        let mut t = Tracker::new();
        t.note_rejected();
        t.note_rejected();
        t.ingest(&IDENT, 10);
        assert_eq!(t.stats.rejected, 2);
        assert_eq!(t.stats.accepted, 1);
    }
}
