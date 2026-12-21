//! Runtime memory layout.
//!
//! Replaces the linker script `teensy4-bsp` generates through its `rt`
//! feature, which controls nothing else -- the board support module is not
//! gated on it.
//!
//! The i.MX RT has no internal flash: code is stored in the external QSPI chip
//! and copied into instruction memory at boot, and that memory is carved from
//! the same 512 KiB of FlexRAM as the data. The board support crate splits the
//! sixteen 32 KiB banks six for code and ten for data, which suits a typical
//! sketch. It does not suit this firmware, which ran out of instruction space
//! three times while over a hundred kilobytes of data memory sat unused.
//!
//! Seven and nine moves 32 KiB from data to code: instruction memory goes
//! from 192 to 224 KiB and data from 320 to 288 KiB. The banks are shared, so
//! this is a trade, and data is the binding side -- the statics, task arenas
//! and network buffers need about 273 KiB, so nine banks is the most that can
//! go to code without moving data out to OCRAM.

use imxrt_rt::{Family, FlexRamBanks, Memory, RuntimeBuilder};

fn main() {
    RuntimeBuilder::from_flexspi(Family::Imxrt1060, 1984 * 1024)
        .flexram_banks(FlexRamBanks {
            ocram: 0,
            itcm: 7,
            dtcm: 9,
        })
        // No allocator: nothing uses a heap, and FT4's work area needs the
        // OCRAM.
        .heap(Memory::Ocram)
        .heap_size(0)
        .heap_size_env_override("TEENSY4_HEAP_SIZE")
        .stack(Memory::Dtcm)
        .stack_size(48 * 1024)
        .stack_size_env_override("TEENSY4_STACK_SIZE")
        .vectors(Memory::Dtcm)
        .text(Memory::Itcm)
        .data(Memory::Dtcm)
        .bss(Memory::Dtcm)
        .uninit(Memory::Ocram)
        .linker_script_name("t4link.x")
        .build()
        .unwrap();
    println!("cargo:rerun-if-changed=build.rs");
}
