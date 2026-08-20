//! Keeping track of the ships currently being heard.
//!
//! A position report carries no name and a static report carries no position,
//! so a useful display needs both merged under the vessel's MMSI. Ships report
//! every few seconds under way and every few minutes at anchor, so entries are
//! held far longer than an aircraft's would be.

use crate::message::{decode, Message, Position};

/// Vessels held at once.
///
/// A busy harbour puts a few dozen in range; beyond that the oldest is
/// dropped, which is preferable to refusing the newest.
pub const CAPACITY: usize = 48;

#[derive(Debug, Clone)]
pub struct Ship {
    pub mmsi: u32,
    /// Six-bit ASCII, space padded. Empty until a type 5 message arrives.
    pub name: [u8; 20],
    pub has_name: bool,
    pub callsign: [u8; 7],
    pub latitude: Option<f32>,
    pub longitude: Option<f32>,
    pub speed_kt: Option<f32>,
    pub course_deg: Option<f32>,
    pub heading_deg: Option<u16>,
    /// Class B is the recreational and small-craft fleet, and worth
    /// distinguishing: it transmits far less often and at lower power.
    pub class_b: bool,
    pub messages: u32,
    pub last_seen_ms: u64,
}

impl Ship {
    fn new(mmsi: u32, now_ms: u64) -> Self {
        Self {
            mmsi,
            name: [b' '; 20],
            has_name: false,
            callsign: [b' '; 7],
            latitude: None,
            longitude: None,
            speed_kt: None,
            course_deg: None,
            heading_deg: None,
            class_b: false,
            messages: 0,
            last_seen_ms: now_ms,
        }
    }
}

#[derive(Default, Clone, Copy)]
pub struct Stats {
    pub accepted: u32,
    pub rejected: u32,
}

pub struct Tracker {
    ships: [Option<Ship>; CAPACITY],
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
            ships: [const { None }; CAPACITY],
            stats: Stats { accepted: 0, rejected: 0 },
        }
    }

    pub fn note_rejected(&mut self) {
        self.stats.rejected = self.stats.rejected.wrapping_add(1);
    }

    /// Folds one checked frame in. Returns the vessel's MMSI if it decoded.
    pub fn ingest(&mut self, body: &[u8], now_ms: u64) -> Option<u32> {
        let message = decode(body)?;
        self.stats.accepted = self.stats.accepted.wrapping_add(1);

        let mmsi = match &message {
            Message::PositionReport { mmsi, .. } | Message::Static { mmsi, .. } => *mmsi,
        };
        let slot = self.slot_for(mmsi, now_ms)?;
        let ship = self.ships[slot].as_mut()?;
        ship.messages = ship.messages.saturating_add(1);
        ship.last_seen_ms = now_ms;

        match message {
            Message::PositionReport { position, speed, course, heading, class_b, .. } => {
                // Position is overwritten only when present: a report without
                // a fix must not erase the last known one.
                if let Some(Position { latitude, longitude }) = position {
                    ship.latitude = Some(latitude);
                    ship.longitude = Some(longitude);
                }
                if speed.is_some() {
                    ship.speed_kt = speed;
                }
                if course.is_some() {
                    ship.course_deg = course;
                }
                if heading.is_some() {
                    ship.heading_deg = heading;
                }
                ship.class_b = class_b;
            }
            Message::Static { name, callsign, .. } => {
                ship.name = name;
                ship.has_name = true;
                ship.callsign = callsign;
            }
        }
        Some(mmsi)
    }

    /// Finds this vessel's slot, taking a free or stalest one if it is new.
    fn slot_for(&mut self, mmsi: u32, now_ms: u64) -> Option<usize> {
        if let Some(i) = self.ships.iter().position(|s| s.as_ref().is_some_and(|s| s.mmsi == mmsi)) {
            return Some(i);
        }
        if let Some(i) = self.ships.iter().position(Option::is_none) {
            self.ships[i] = Some(Ship::new(mmsi, now_ms));
            return Some(i);
        }
        // Full: displace whichever has been quiet longest.
        let (i, _) = self
            .ships
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.as_ref().map(|s| (i, s.last_seen_ms)))
            .min_by_key(|&(_, seen)| seen)?;
        self.ships[i] = Some(Ship::new(mmsi, now_ms));
        Some(i)
    }

    /// Drops vessels not heard from in `timeout_ms`.
    pub fn expire(&mut self, now_ms: u64, timeout_ms: u64) {
        for slot in self.ships.iter_mut() {
            if let Some(ship) = slot {
                if now_ms.saturating_sub(ship.last_seen_ms) > timeout_ms {
                    *slot = None;
                }
            }
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = &Ship> {
        self.ships.iter().filter_map(Option::as_ref)
    }

    pub fn len(&self) -> usize {
        self.ships.iter().filter(|s| s.is_some()).count()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    fn position_frame(mmsi: u32, lat_deg: i32, lon_deg: i32) -> [u8; 21] {
        let mut p = [0u8; 21];
        let fields: &[(usize, usize, u32)] = &[
            (0, 6, 1),
            (8, 30, mmsi),
            (61, 28, ((lon_deg * 600_000) as u32) & 0x0fff_ffff),
            (89, 27, ((lat_deg * 600_000) as u32) & 0x07ff_ffff),
        ];
        for &(offset, len, value) in fields {
            for i in 0..len {
                if (value >> (len - 1 - i)) & 1 == 1 {
                    p[(offset + i) / 8] |= 1 << (7 - (offset + i) % 8);
                }
            }
        }
        p
    }

    #[test]
    fn a_position_and_a_name_merge_under_one_mmsi() {
        // The whole reason a tracker exists: position reports carry no name
        // and static reports carry no position.
        let mut t = Tracker::new();
        t.ingest(&position_frame(265_547_250, 60, 5), 1_000);

        let mut static_frame = [0u8; 53];
        static_frame[0] = 5 << 2; // message type 5
        for (i, c) in b"NORDLYS".iter().enumerate() {
            let v = (*c - b'@') as u32;
            for b in 0..6 {
                if (v >> (5 - b)) & 1 == 1 {
                    let bit = 112 + i * 6 + b;
                    static_frame[bit / 8] |= 1 << (7 - bit % 8);
                }
            }
        }
        for b in 0..30 {
            if (265_547_250u32 >> (29 - b)) & 1 == 1 {
                static_frame[(8 + b) / 8] |= 1 << (7 - (8 + b) % 8);
            }
        }
        t.ingest(&static_frame, 1_100);

        assert_eq!(t.len(), 1, "should be one vessel, not two");
        let ship = t.iter().next().unwrap();
        assert_eq!(ship.mmsi, 265_547_250);
        assert!(ship.has_name);
        assert_eq!(core::str::from_utf8(&ship.name).unwrap().trim_end(), "NORDLYS");
        assert!((ship.latitude.unwrap() - 60.0).abs() < 1e-3);
    }

    #[test]
    fn a_report_without_a_fix_does_not_erase_the_last_position() {
        let mut t = Tracker::new();
        t.ingest(&position_frame(1, 55, 10), 0);
        // 181/91 degrees: the "not available" sentinels.
        t.ingest(&position_frame(1, 91, 181), 100);
        let ship = t.iter().next().unwrap();
        assert!((ship.latitude.unwrap() - 55.0).abs() < 1e-3, "position was erased");
    }

    #[test]
    fn quiet_vessels_expire() {
        let mut t = Tracker::new();
        t.ingest(&position_frame(7, 1, 1), 0);
        t.expire(60_000, 600_000);
        assert_eq!(t.len(), 1, "expired too eagerly");
        t.expire(700_000, 600_000);
        assert_eq!(t.len(), 0, "should have expired");
    }

    #[test]
    fn a_full_tracker_displaces_the_stalest_vessel() {
        let mut t = Tracker::new();
        for i in 0..CAPACITY as u32 {
            t.ingest(&position_frame(1000 + i, 1, 1), i as u64 * 10);
        }
        assert_eq!(t.len(), CAPACITY);
        t.ingest(&position_frame(9999, 2, 2), 100_000);
        assert_eq!(t.len(), CAPACITY);
        assert!(t.iter().any(|s| s.mmsi == 9999), "newest vessel was refused");
        assert!(!t.iter().any(|s| s.mmsi == 1000), "stalest was not displaced");
    }
}
