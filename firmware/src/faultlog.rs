//! A fault record that survives the reset.
//!
//! When the CPU locks up there is no chance to log anything: a lockup is what
//! happens when a fault is taken while already handling one, and by then the
//! logger may be exactly what is broken. Writing a few raw words into memory
//! that the reset does not clear, and reporting them on the way back up, is
//! the only account that survives.
//!
//! The record lives in `.uninit` so that startup does not zero it, and is
//! guarded by a magic number because uninitialised memory after a power-on is
//! whatever it happened to be.

use core::cell::UnsafeCell;

/// Marks the record as written rather than left over.
const MAGIC: u32 = 0xFA17_0BAD;

#[repr(C)]
pub struct Record {
    magic: u32,
    /// Which handler ran, as an index into [`KIND`].
    kind: u32,
    pc: u32,
    lr: u32,
    /// `SCB.CFSR`: which fault, and why.
    cfsr: u32,
    /// `SCB.HFSR`: in particular whether a configurable fault escalated.
    hfsr: u32,
    /// `SCB.BFAR`/`MMFAR`: the address that could not be accessed.
    far: u32,
    /// Last [`phase`] breadcrumb before the fault.
    phase: u32,
}

pub const KIND: [&str; 6] = [
    "hard fault",
    "bus fault",
    "usage fault",
    "memory management",
    "panic",
    "stall",
];

/// [`KIND`] index for a panic, which is not a hardware fault but is recorded
/// the same way so it survives the reset that follows it.
pub const PANIC: u32 = 4;

/// [`KIND`] index for a watchdog pre-reset stall, where the processor was
/// still running but the executor had not been scheduled for seconds.
pub const STALL: u32 = 5;

/// What the breadcrumb values mean.
pub const PHASE: [&str; 11] = [
    "none",
    "usb device interrupt",
    "usb host interrupt",
    "rtl_tcp",
    "spectrum",
    "audio",
    "http",
    "sample stream",
    "adsb decode",
    "ais decode",
    "ft8",
];

struct Cell(UnsafeCell<Record>);
// SAFETY: written only from a fault handler, which cannot be re-entered
// meaningfully, and read only at boot before any task runs.
unsafe impl Sync for Cell {}

#[unsafe(link_section = ".uninit")]
static RECORD: Cell = Cell(UnsafeCell::new(Record {
    magic: 0,
    kind: 0,
    pc: 0,
    lr: 0,
    cfsr: 0,
    hfsr: 0,
    far: 0,
    phase: 0,
}));

/// Which subsystem last ran, for faults that cannot be traced to a PC.
///
/// An imprecise bus fault is reported when a buffered write drains, which can
/// be several instructions after the store and in a different function, so the
/// stacked PC does not identify the culprit. A breadcrumb costs one store and
/// says which subsystem was executing, which is enough to narrow the search.
#[unsafe(link_section = ".uninit")]
static BREADCRUMB: Cell32 = Cell32(UnsafeCell::new(0));

struct Cell32(UnsafeCell<u32>);
// SAFETY: a single word, written with volatile stores from one context at a
// time and read only from a fault handler or at boot.
unsafe impl Sync for Cell32 {}

/// Marks the running subsystem. Indexes [`PHASE`].
#[inline(always)]
pub fn phase(which: u32) {
    // SAFETY: a plain word store to a static.
    unsafe { core::ptr::write_volatile(BREADCRUMB.0.get(), which) };
}

/// Stores what just went wrong. Uses no logging and no locks, deliberately.
pub fn record(kind: u32, pc: u32, lr: u32) {
    // SAFETY: raw MMIO reads of the fault status registers.
    let scb = unsafe { &*cortex_m::peripheral::SCB::PTR };
    let cfsr = scb.cfsr.read();
    let hfsr = scb.hfsr.read();
    // BFAR and MMFAR share an address; which one is valid is in CFSR, and the
    // caller can tell them apart from that.
    let far = scb.bfar.read();

    // SAFETY: exclusive -- no task runs during a fault handler, and the only
    // other access is at boot.
    unsafe {
        core::ptr::write_volatile(
            RECORD.0.get(),
            Record {
                magic: MAGIC,
                kind,
                pc,
                lr,
                cfsr,
                hfsr,
                far,
                // A read of a static word, covered by the block above.
                phase: core::ptr::read_volatile(BREADCRUMB.0.get()),
            },
        );
    }
}

/// Logs a fault recorded before the last reset, if there was one.
pub fn report() {
    // SAFETY: nothing else is running yet.
    let r = unsafe { core::ptr::read_volatile(RECORD.0.get()) };
    if r.magic != MAGIC {
        return;
    }
    // Clear first, so a fault while reporting cannot loop on the same record.
    // SAFETY: as above.
    unsafe { (*RECORD.0.get()).magic = 0 };

    if r.kind == STALL {
        // The PC here is the instruction the watchdog interrupted, which is
        // the loop that was refusing to yield -- the whole point of taking the
        // interrupt half a second before the reset instead of just resetting.
        defmt::error!(
            "STALL BEFORE RESET: pc={=u32:#010x} lr={=u32:#010x} during {=str}",
            r.pc,
            r.lr,
            PHASE[(r.phase as usize).min(PHASE.len() - 1)]
        );
        return;
    }
    if r.kind == PANIC {
        // `pc` carries the panic's source line: a panic has no faulting
        // address, and the line is what actually locates it.
        defmt::error!(
            "PANIC BEFORE RESET: line {=u32} during {=str}",
            r.pc,
            PHASE[(r.phase as usize).min(PHASE.len() - 1)]
        );
        return;
    }
    defmt::error!(
        "FAULT BEFORE RESET: {=str} during {=str} | pc={=u32:#010x} lr={=u32:#010x} cfsr={=u32:#010x} hfsr={=u32:#010x} far={=u32:#010x}",
        KIND[(r.kind as usize).min(KIND.len() - 1)],
        PHASE[(r.phase as usize).min(PHASE.len() - 1)],
        r.pc,
        r.lr,
        r.cfsr,
        r.hfsr,
        r.far,
    );
}

/// Routes bus, usage and memory-management faults to their own handlers.
///
/// Without this they all escalate to `HardFault`, which runs at priority -1;
/// a further fault there is a lockup, and a lockup reports nothing at all.
/// Catching them at their own priority keeps the handler in a state where it
/// can still record what happened.
pub fn enable_configurable_faults() {
    // SAFETY: a single write to SHCSR, which nothing else in this firmware
    // touches.
    unsafe {
        let scb = &*cortex_m::peripheral::SCB::PTR;
        // MEMFAULTENA | BUSFAULTENA | USGFAULTENA
        scb.shcsr.modify(|v| v | (1 << 16) | (1 << 17) | (1 << 18));
    }
}
