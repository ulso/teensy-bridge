//! Hand-written JSON helpers.
//!
//! Shared by the receivers that report positions. Written by hand rather than
//! with a serialiser: the shapes are fixed, the board has no allocator, and a
//! dependency would cost more than the few lines it saves.

/// Writes a number with exactly five decimal places.
///
/// Five is what a latitude or longitude needs: about a metre at the equator,
/// finer than any of these receivers can resolve, and short enough not to
/// suggest more precision than exists.
pub fn write_fixed5(out: &mut heapless::String<4096>, value: f32) {
    use core::fmt::Write;
    let scaled = (value * 100_000.0) as i32;
    if scaled < 0 {
        let _ = out.push('-');
    }
    let magnitude = scaled.unsigned_abs();
    let _ = write!(out, "{}.{:05}", magnitude / 100_000, magnitude % 100_000);
}
