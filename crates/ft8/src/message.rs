//! Unpacking the 77-bit payload into text.
//!
//! The last three bits, `i3`, select the message type; for `i3 = 0` three
//! more, `n3`, select a subtype. Handled here, as in ft8_lib:
//!
//! | i3.n3 | example                     |                       |
//! |-------|-----------------------------|-----------------------|
//! | 1, 2  | `CQ SM0ABC JO89`, `G4X F5Y R-07` | standard; 2 adds /P |
//! | 4     | `<SM0ABC> PJ4/K1ABC RR73`   | one non-standard call |
//! | 5     | `<SM5AB> <G4XYZ> R 570012 JO89KK` | EU VHF contest  |
//! | 0.2   | `SM5AB/P R 570012 JO89KK`   | EU VHF, older form    |
//! | 0.0   | `TNX BOB 73 GL`             | free text, 13 chars   |
//! | 0.5   | `123456789ABCDEF012`        | telemetry, 18 hex     |
//!
//! The other contest formats and DXpedition mode are not decoded and yield
//! `None`.
//!
//! Non-standard callsigns travel as hashes. A receiver can only print one if
//! it has seen the full call before, so [`CallsignTable`] remembers every
//! call it decodes; an unknown hash prints as `<...>`.

use core::fmt;

const NTOKENS: u32 = 2_063_592;
const MAX22: u32 = 4_194_304;
const MAXGRID4: u16 = 32_400;

const FULL: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./?";
const ALNUM_SPACE_SLASH: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/";
const ALNUM_SPACE: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const LETTERS_SPACE: &[u8] = b" ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const ALNUM: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const NUMERIC: &[u8] = b"0123456789";

/// A short ASCII string with inline storage: a message, or one of its fields.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Text {
    buf: [u8; 40],
    len: u8,
}

impl Text {
    pub const fn new() -> Self {
        Self { buf: [0; 40], len: 0 }
    }

    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn as_str(&self) -> &str {
        // Only ASCII is ever pushed.
        core::str::from_utf8(&self.buf[..self.len as usize]).unwrap_or("")
    }

    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn push(&mut self, c: u8) {
        if (self.len as usize) < self.buf.len() {
            self.buf[self.len as usize] = c;
            self.len += 1;
        }
    }

    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn push_str(&mut self, s: &str) {
        for &c in s.as_bytes() {
            self.push(c);
        }
    }

    /// Appends `bytes` without leading and trailing spaces.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn push_trimmed(&mut self, bytes: &[u8]) {
        let start = bytes.iter().position(|&c| c != b' ').unwrap_or(bytes.len());
        let end = bytes.iter().rposition(|&c| c != b' ').map_or(start, |e| e + 1);
        for &c in &bytes[start..end] {
            self.push(c);
        }
    }

    /// Appends a field, separated by a space unless it is the first.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn push_field(&mut self, field: &Text) {
        if field.is_empty() {
            return;
        }
        if !self.is_empty() {
            self.push(b' ');
        }
        self.push_str(field.as_str());
    }

    /// Appends `value` as `width` digits, with a sign if negative or if
    /// `full_sign`.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn push_number(&mut self, value: i32, width: u32, full_sign: bool) {
        if value < 0 {
            self.push(b'-');
        } else if full_sign {
            self.push(b'+');
        }
        let value = value.unsigned_abs();
        for place in (0..width).rev() {
            self.push(b'0' + (value / 10u32.pow(place) % 10) as u8);
        }
    }
}

impl Default for Text {
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn default() -> Self {
        Self::new()
    }
}

impl fmt::Display for Text {
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl fmt::Debug for Text {
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

/// Which hash a lookup is by.
#[derive(Clone, Copy)]
enum Hash {
    Bits22,
    Bits12,
}

const TABLE_SIZE: usize = 256;

/// Calls older than this many slots are forgotten.
const MAX_AGE: u8 = 10;

#[derive(Clone, Copy)]
struct Entry {
    call: [u8; 11],
    len: u8,
    n22: u32,
    age: u8,
}

const EMPTY: Entry = Entry { call: [0; 11], len: 0, n22: 0, age: 0 };

/// Recently decoded callsigns, found again by their hashes.
pub struct CallsignTable {
    entries: [Entry; TABLE_SIZE],
}

impl CallsignTable {
    pub const fn new() -> Self {
        Self { entries: [EMPTY; TABLE_SIZE] }
    }

    /// Ages every entry by one slot and forgets the old ones. Call once per
    /// slot.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn end_slot(&mut self) {
        for e in self.entries.iter_mut().filter(|e| e.len > 0) {
            if e.age > MAX_AGE {
                *e = EMPTY;
            } else {
                e.age += 1;
            }
        }
    }

    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn slot(hash10: u32) -> usize {
        (hash10 as usize * 23) % TABLE_SIZE
    }

    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn add(&mut self, call: &[u8]) {
        let Some(n22) = hash22(call) else {
            return;
        };
        let len = call.len().min(11);
        let start = Self::slot((n22 >> 12) & 0x3FF);
        let mut free = None;
        for probe in 0..TABLE_SIZE {
            let i = (start + probe) % TABLE_SIZE;
            let e = &mut self.entries[i];
            if e.len == 0 {
                free = Some(i);
                break;
            }
            if e.n22 == n22 && e.call[..e.len as usize] == call[..len] {
                e.age = 0;
                return;
            }
        }
        // A full table overwrites the home slot rather than probing forever.
        let i = free.unwrap_or(start);
        let mut entry = Entry { call: [0; 11], len: len as u8, n22, age: 0 };
        entry.call[..len].copy_from_slice(&call[..len]);
        self.entries[i] = entry;
    }

    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn lookup(&self, kind: Hash, hash: u32) -> Option<&[u8]> {
        let shift = match kind {
            Hash::Bits22 => 0,
            Hash::Bits12 => 10,
        };
        let start = Self::slot((hash >> (12 - shift)) & 0x3FF);
        for probe in 0..TABLE_SIZE {
            let e = &self.entries[(start + probe) % TABLE_SIZE];
            if e.len == 0 {
                return None;
            }
            if e.n22 >> shift == hash {
                return Some(&e.call[..e.len as usize]);
            }
        }
        None
    }

    /// `<CALL>` if the hash is known, `<...>` if not.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn bracketed(&self, kind: Hash, hash: u32) -> Text {
        let mut t = Text::new();
        match self.lookup(kind, hash) {
            Some(call) => {
                t.push(b'<');
                for &c in call {
                    t.push(c);
                }
                t.push(b'>');
            }
            None => t.push_str("<...>"),
        }
        t
    }
}

impl Default for CallsignTable {
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn default() -> Self {
        Self::new()
    }
}

/// The 22-bit hash WSJT-X gives a callsign of up to 11 characters.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn hash22(call: &[u8]) -> Option<u32> {
    let mut n58: u64 = 0;
    for i in 0..11 {
        let j = match call.get(i) {
            Some(&c) => ALNUM_SPACE_SLASH.iter().position(|&x| x == c)? as u64,
            None => 0,
        };
        n58 = 38 * n58 + j;
    }
    Some(((47_055_833_459u64.wrapping_mul(n58) >> (64 - 22)) & 0x3F_FFFF) as u32)
}

/// Unpacks a payload into text, or `None` for a type not handled or a field
/// that does not decode.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
pub fn unpack(payload: &[u8; 10], calls: &mut CallsignTable) -> Option<Text> {
    let i3 = (payload[9] >> 3) & 0x07;
    let n3 = ((payload[8] << 2) & 0x04) | ((payload[9] >> 6) & 0x03);
    match (i3, n3) {
        (1 | 2, _) => unpack_standard(payload, i3, calls),
        (4, _) => Some(unpack_nonstandard(payload, calls)),
        (5, _) => Some(unpack_eu_vhf(payload, calls)),
        (0, 0) => Some(unpack_free_text(payload)),
        (0, 2) => unpack_eu_vhf_old(payload, calls),
        (0, 5) => Some(unpack_telemetry(payload)),
        _ => None,
    }
}

#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn unpack_standard(p: &[u8; 10], i3: u8, calls: &mut CallsignTable) -> Option<Text> {
    let n29a = (p[0] as u32) << 21 | (p[1] as u32) << 13 | (p[2] as u32) << 5 | (p[3] as u32) >> 3;
    let n29b = (p[3] as u32 & 0x07) << 26 | (p[4] as u32) << 18 | (p[5] as u32) << 10 | (p[6] as u32) << 2 | (p[7] as u32) >> 6;
    let ir = (p[7] & 0x20) >> 5;
    let igrid4 = (p[7] as u16 & 0x1F) << 10 | (p[8] as u16) << 2 | (p[9] as u16) >> 6;

    let to = unpack28(n29a >> 1, (n29a & 1) as u8, i3, calls)?;
    let de = unpack28(n29b >> 1, (n29b & 1) as u8, i3, calls)?;
    let extra = unpack_grid(igrid4, ir);

    let mut t = Text::new();
    t.push_field(&to);
    t.push_field(&de);
    t.push_field(&extra);
    Some(t)
}

/// A 28-bit call field: a token, a hashed call, or a standard call.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn unpack28(n28: u32, ip: u8, i3: u8, calls: &mut CallsignTable) -> Option<Text> {
    let mut t = Text::new();
    if n28 < NTOKENS {
        match n28 {
            0 => t.push_str("DE"),
            1 => t.push_str("QRZ"),
            2 => t.push_str("CQ"),
            3..=1002 => {
                t.push_str("CQ ");
                t.push_number(n28 as i32 - 3, 3, false);
            }
            1003..=532_443 => {
                let mut n = n28 - 1003;
                let mut letters = [b' '; 4];
                for c in letters.iter_mut().rev() {
                    *c = LETTERS_SPACE[(n % 27) as usize];
                    n /= 27;
                }
                t.push_str("CQ ");
                t.push_trimmed(&letters);
            }
            _ => return None,
        }
        return Some(t);
    }

    let n28 = n28 - NTOKENS;
    if n28 < MAX22 {
        return Some(calls.bracketed(Hash::Bits22, n28));
    }

    let mut n = n28 - MAX22;
    let mut c = [b' '; 6];
    c[5] = LETTERS_SPACE[(n % 27) as usize];
    n /= 27;
    c[4] = LETTERS_SPACE[(n % 27) as usize];
    n /= 27;
    c[3] = LETTERS_SPACE[(n % 27) as usize];
    n /= 27;
    c[2] = NUMERIC[(n % 10) as usize];
    n /= 10;
    c[1] = ALNUM[(n % 36) as usize];
    n /= 36;
    c[0] = *ALNUM_SPACE.get((n % 37) as usize)?;

    if c.starts_with(b"3D0") && c[3] != b' ' {
        // Eswatini: 3DA0XYZ is sent as 3D0XYZ.
        t.push_str("3DA0");
        t.push_trimmed(&c[3..]);
    } else if c[0] == b'Q' && c[1].is_ascii_uppercase() {
        // Guinea: 3XA0XYZ is sent as QA0XYZ.
        t.push_str("3X");
        t.push_trimmed(&c[1..]);
    } else {
        t.push_trimmed(&c);
    }
    if t.as_str().len() < 3 {
        return None;
    }
    if ip != 0 {
        match i3 {
            1 => t.push_str("/R"),
            2 => t.push_str("/P"),
            _ => return None,
        }
    }
    calls.add(t.as_str().as_bytes());
    Some(t)
}

/// The third field of a standard message: grid, report or acknowledgement.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn unpack_grid(igrid4: u16, ir: u8) -> Text {
    let mut t = Text::new();
    if igrid4 <= MAXGRID4 {
        if ir > 0 {
            t.push_str("R ");
        }
        let mut n = igrid4;
        let d3 = b'0' + (n % 10) as u8;
        n /= 10;
        let d2 = b'0' + (n % 10) as u8;
        n /= 10;
        let l1 = b'A' + (n % 18) as u8;
        n /= 18;
        let l0 = b'A' + (n % 18) as u8;
        for c in [l0, l1, d2, d3] {
            t.push(c);
        }
        return t;
    }
    match igrid4 - MAXGRID4 {
        1 => {}
        2 => t.push_str("RRR"),
        3 => t.push_str("RR73"),
        4 => t.push_str("73"),
        irpt => {
            if ir > 0 {
                t.push(b'R');
            }
            t.push_number(irpt as i32 - 35, 2, true);
        }
    }
    t
}

#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn unpack_nonstandard(p: &[u8; 10], calls: &mut CallsignTable) -> Text {
    let n12 = (p[0] as u32) << 4 | (p[1] as u32) >> 4;
    let mut n58 = (p[1] as u64 & 0x0F) << 54;
    for (i, shift) in [46, 38, 30, 22, 14, 6].into_iter().enumerate() {
        n58 |= (p[2 + i] as u64) << shift;
    }
    n58 |= p[8] as u64 >> 2;
    let iflip = (p[8] >> 1) & 1;
    let nrpt = ((p[8] & 1) << 1) | (p[9] >> 7);
    let icq = (p[9] >> 6) & 1;

    let mut chars = [b' '; 11];
    for c in chars.iter_mut().rev() {
        *c = ALNUM_SPACE_SLASH[(n58 % 38) as usize];
        n58 /= 38;
    }
    let mut plain = Text::new();
    plain.push_trimmed(&chars);
    if plain.as_str().len() >= 3 {
        calls.add(plain.as_str().as_bytes());
    }
    let hashed = calls.bracketed(Hash::Bits12, n12);

    let (first, second) = if iflip != 0 { (plain, hashed) } else { (hashed, plain) };
    let mut t = Text::new();
    if icq != 0 {
        t.push_str("CQ");
        t.push_field(&second);
    } else {
        t.push_field(&first);
        t.push_field(&second);
        match nrpt {
            1 => t.push_str(" RRR"),
            2 => t.push_str(" RR73"),
            3 => t.push_str(" 73"),
            _ => {}
        }
    }
    t
}

/// The first 71 bits, right-aligned in nine bytes.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn bits71(p: &[u8; 10]) -> [u8; 9] {
    let mut out = [0u8; 9];
    let mut carry = 0u8;
    for i in 0..9 {
        out[i] = (carry << 7) | (p[i] >> 1);
        carry = p[i] & 1;
    }
    out
}

/// Bits `start..start + len` of the payload, counting from the first.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn field(p: &[u8; 10], start: u32, len: u32) -> u32 {
    let all = p.iter().fold(0u128, |acc, &b| acc << 8 | b as u128);
    ((all >> (80 - start - len)) & ((1u128 << len) - 1)) as u32
}

/// Report, serial and locator, as the EU VHF contest sends them:
/// ` R 570012 JO89KK`.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn push_exchange(t: &mut Text, ir: u32, irpt: u32, serial: u32, mut g: u32) {
    let mut grid = [0u8; 6];
    for (i, radix) in [24u32, 24, 10, 10, 18, 18].into_iter().enumerate() {
        let digit = (g % radix) as u8;
        g /= radix;
        grid[5 - i] = match radix {
            10 => b'0' + digit,
            _ => b'A' + digit,
        };
    }
    if ir != 0 {
        t.push_str(" R");
    }
    t.push(b' ');
    t.push_number(52 + irpt as i32, 2, false);
    t.push_number(serial as i32, 4, false);
    t.push(b' ');
    for c in grid {
        t.push(c);
    }
}

/// The EU VHF exchange as WSJT-X 2.0 defined it, type 0.2: one call in full,
/// a /P flag, R, report, a 12-bit serial and the locator. Later versions send
/// type 5 instead; this is kept in case anyone still sends the old form.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn unpack_eu_vhf_old(p: &[u8; 10], calls: &mut CallsignTable) -> Option<Text> {
    let mut t = unpack28(field(p, 0, 28), field(p, 28, 1) as u8, 2, calls)?;
    push_exchange(&mut t, field(p, 29, 1), field(p, 30, 3), field(p, 33, 12), field(p, 45, 25));
    Some(t)
}

/// An EU VHF contest exchange: both calls as hashes, report, serial number
/// and a six-character locator.
///
/// The layout is WSJT-X's: a 12-bit hash of the first call, a 22-bit hash of
/// the second, the R flag, the report less 52 in three bits, an 11-bit serial
/// and a 25-bit locator. Both calls are hashes, so they print as `<...>` until
/// the station has been heard in a message that carries its call in full --
/// typically its `CQ TEST`.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn unpack_eu_vhf(p: &[u8; 10], calls: &mut CallsignTable) -> Text {
    let n12 = field(p, 0, 12);
    let n22 = field(p, 12, 22);
    let mut t = Text::new();
    t.push_field(&calls.bracketed(Hash::Bits12, n12));
    t.push_field(&calls.bracketed(Hash::Bits22, n22));
    push_exchange(&mut t, field(p, 34, 1), field(p, 35, 3), field(p, 38, 11), field(p, 49, 25));
    t
}

#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn unpack_free_text(p: &[u8; 10]) -> Text {
    let mut b = bits71(p);
    let mut chars = [b' '; 13];
    for c in chars.iter_mut().rev() {
        // Long division of the 71-bit number by 42.
        let mut rem = 0u16;
        for byte in b.iter_mut() {
            rem = (rem << 8) | *byte as u16;
            *byte = (rem / 42) as u8;
            rem %= 42;
        }
        *c = FULL[rem as usize];
    }
    let mut t = Text::new();
    t.push_trimmed(&chars);
    t
}

#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn unpack_telemetry(p: &[u8; 10]) -> Text {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut t = Text::new();
    for byte in bits71(p) {
        t.push(HEX[(byte >> 4) as usize]);
        t.push(HEX[(byte & 0x0F) as usize]);
    }
    t
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// Packs a standard message the way WSJT-X does, for the few fields the
    /// tests need: two standard calls (or CQ) and a grid or report.
    pub(crate) fn pack_std(to: u32, de: u32, ir: u8, igrid4: u16) -> [u8; 10] {
        let n29a = to << 1;
        let n29b = de << 1;
        let mut bits: u128 = 0;
        bits = (bits << 29) | n29a as u128;
        bits = (bits << 29) | n29b as u128;
        bits = (bits << 1) | ir as u128;
        bits = (bits << 15) | igrid4 as u128;
        bits = (bits << 3) | 1; // i3 = 1
        let bits = bits << (80 - 77);
        let mut p = [0u8; 10];
        for (i, b) in p.iter_mut().enumerate() {
            *b = (bits >> (72 - 8 * i)) as u8;
        }
        p
    }

    /// n28 of a standard call, by the inverse of `unpack28`.
    pub(crate) fn call28(call: &str) -> u32 {
        let mut c = [b' '; 6];
        let b = call.as_bytes();
        // Right-align so the digit lands in position 2.
        let digit = b.iter().rposition(|x| x.is_ascii_digit()).unwrap();
        let shift = 2 - digit;
        c[shift..shift + b.len()].copy_from_slice(b);
        let idx = |table: &[u8], ch: u8| table.iter().position(|&x| x == ch).unwrap() as u32;
        let mut n = idx(ALNUM_SPACE, c[0]);
        n = n * 36 + idx(ALNUM, c[1]);
        n = n * 10 + idx(NUMERIC, c[2]);
        n = n * 27 + idx(LETTERS_SPACE, c[3]);
        n = n * 27 + idx(LETTERS_SPACE, c[4]);
        n = n * 27 + idx(LETTERS_SPACE, c[5]);
        NTOKENS + MAX22 + n
    }

    pub(crate) fn grid(g: &str) -> u16 {
        let b = g.as_bytes();
        ((b[0] - b'A') as u16 * 18 + (b[1] - b'A') as u16) * 100 + (b[2] - b'0') as u16 * 10 + (b[3] - b'0') as u16
    }

    /// An EU VHF contest payload, by the inverse of `unpack_eu_vhf`.
    pub(crate) fn pack_eu_vhf(call1: &str, call2: &str, r: bool, report: u8, serial: u16, locator: &str) -> [u8; 10] {
        let n22a = hash22(call1.as_bytes()).unwrap();
        let n22b = hash22(call2.as_bytes()).unwrap();
        let l = locator.as_bytes();
        let mut g = 0u128;
        for (i, radix) in [18u128, 18, 10, 10, 24, 24].into_iter().enumerate() {
            let base = if radix == 10 { b'0' } else { b'A' };
            g = g * radix + (l[i] - base) as u128;
        }
        let mut bits: u128 = (n22a >> 10) as u128;
        bits = (bits << 22) | n22b as u128;
        bits = (bits << 1) | r as u128;
        bits = (bits << 3) | (report - 52) as u128;
        bits = (bits << 11) | serial as u128;
        bits = (bits << 25) | g;
        bits = (bits << 3) | 5; // i3 = 5
        let bits = bits << 3;
        let mut p = [0u8; 10];
        for (i, b) in p.iter_mut().enumerate() {
            *b = (bits >> (72 - 8 * i)) as u8;
        }
        p
    }

    #[test]
    fn an_eu_vhf_exchange_unpacks_once_its_calls_are_known() {
        let mut calls = CallsignTable::new();
        let p = pack_eu_vhf("0X0AAA", "0X0BBB", true, 57, 12, "JO89KK");
        assert_eq!(unpack(&p, &mut calls).unwrap().as_str(), "<...> <...> R 570012 JO89KK");

        // Heard in full once, for example in their CQs, they resolve.
        let cq = pack_std(2, call28("0X0AAA"), 0, grid("JO89"));
        unpack(&cq, &mut calls).unwrap();
        let cq = pack_std(2, call28("0X0BBB"), 0, grid("JO99"));
        unpack(&cq, &mut calls).unwrap();
        assert_eq!(unpack(&p, &mut calls).unwrap().as_str(), "<0X0AAA> <0X0BBB> R 570012 JO89KK");

        let p = pack_eu_vhf("0X0BBB", "0X0AAA", false, 59, 2047, "AA00AA");
        assert_eq!(unpack(&p, &mut calls).unwrap().as_str(), "<0X0BBB> <0X0AAA> 592047 AA00AA");
    }

    #[test]
    fn the_older_eu_vhf_form_unpacks() {
        let mut calls = CallsignTable::new();
        // 28-bit call, /P, R, report - 52, 12-bit serial, 25-bit locator,
        // a spare bit, n3 = 2, i3 = 0.
        let g = ((((9u128 * 18 + 14) * 10 + 8) * 10 + 9) * 24 + 10) * 24 + 10; // JO89KK
        let mut bits: u128 = call28("0X0AAA") as u128;
        bits = (bits << 1) | 1;
        bits = (bits << 1) | 1;
        bits = (bits << 3) | 7;
        bits = (bits << 12) | 3001;
        bits = (bits << 25) | g;
        bits = (bits << 1 << 3 | 2) << 3;
        let bits = bits << 3;
        let mut p = [0u8; 10];
        for (i, b) in p.iter_mut().enumerate() {
            *b = (bits >> (72 - 8 * i)) as u8;
        }
        assert_eq!(unpack(&p, &mut calls).unwrap().as_str(), "0X0AAA/P R 593001 JO89KK");
    }

    #[test]
    fn a_cq_with_a_grid_unpacks() {
        let mut calls = CallsignTable::new();
        let p = pack_std(2, call28("SM0ABC"), 0, grid("JO89"));
        assert_eq!(unpack(&p, &mut calls).unwrap().as_str(), "CQ SM0ABC JO89");
    }

    #[test]
    fn reports_and_acknowledgements_unpack() {
        let mut calls = CallsignTable::new();
        let a = call28("G4ABC");
        let b = call28("F5XYZ");
        let cases = [
            (0, MAXGRID4 + 35 - 7, "G4ABC F5XYZ -07"),
            (1, MAXGRID4 + 35 + 5, "G4ABC F5XYZ R+05"),
            (0, MAXGRID4 + 3, "G4ABC F5XYZ RR73"),
            (0, MAXGRID4 + 4, "G4ABC F5XYZ 73"),
            (0, MAXGRID4 + 1, "G4ABC F5XYZ"),
            (1, grid("IO91"), "G4ABC F5XYZ R IO91"),
        ];
        for (ir, igrid4, text) in cases {
            assert_eq!(unpack(&pack_std(a, b, ir, igrid4), &mut calls).unwrap().as_str(), text);
        }
    }

    #[test]
    fn a_decoded_call_resolves_its_hash_later() {
        let mut calls = CallsignTable::new();
        let n22 = hash22(b"SM0ABC").unwrap();
        // Unknown before it has been seen.
        let p = pack_std(NTOKENS + n22, call28("G4ABC"), 0, MAXGRID4 + 4);
        assert_eq!(unpack(&p, &mut calls).unwrap().as_str(), "<...> G4ABC 73");
        // Seen in a CQ, then known.
        unpack(&pack_std(2, call28("SM0ABC"), 0, grid("JO89")), &mut calls).unwrap();
        assert_eq!(unpack(&p, &mut calls).unwrap().as_str(), "<SM0ABC> G4ABC 73");
    }

    #[test]
    fn forgotten_after_max_age_slots() {
        let mut calls = CallsignTable::new();
        calls.add(b"SM0ABC");
        let n22 = hash22(b"SM0ABC").unwrap();
        for _ in 0..=MAX_AGE {
            calls.end_slot();
        }
        assert!(calls.lookup(Hash::Bits22, n22).is_some());
        calls.end_slot();
        assert!(calls.lookup(Hash::Bits22, n22).is_none());
    }

    #[test]
    fn free_text_unpacks() {
        // "TNX 73 GL" as a 71-bit base-42 number, left-aligned in 77 bits
        // with i3 = n3 = 0.
        let text = b"    TNX 73 GL";
        let mut n: u128 = 0;
        for &c in text {
            n = n * 42 + FULL.iter().position(|&x| x == c).unwrap() as u128;
        }
        let bits = n << (80 - 71);
        let mut p = [0u8; 10];
        for (i, b) in p.iter_mut().enumerate() {
            *b = (bits >> (72 - 8 * i)) as u8;
        }
        assert_eq!(unpack(&p, &mut CallsignTable::new()).unwrap().as_str(), "TNX 73 GL");
    }
}
