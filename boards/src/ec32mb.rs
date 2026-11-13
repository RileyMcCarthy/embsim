//! The **Parallax P2-EC32MB** — a Propeller 2 module you can buy, as a board.
//!
//! An off-the-shelf module is the most useful thing a simulator can ship: it is
//! the same part on every desk, so a test written against it means the same
//! thing everywhere, and a CPU model driving it is being driven by real
//! topology rather than by a harness someone invented.
//!
//! The P2-EC32MB is the P2 Edge module ([`crate::edge_module`], which
//! describes the processor slot, the power tree and the shared SPI bus)
//! with 32 MB of PSRAM: four `APS6404L` parts, `U302`–`U305`, each on a
//! nibble of `P40`–`P55` with a shared clock on `P56` and a shared select on
//! `P57`, each answering the SPI command set from an 8 MiB array. Those 18
//! pins never reach the card edge — 20 of `J203`'s fingers carry nothing on
//! this module — and the two white LEDs sit on `P38`/`P39` instead. 114
//! components in all.
//!
//! ```no_run
//! # use embsim_boards::ec32mb::Ec32mb;
//! # use embsim_boards::p2::P2Package;
//! let board = Ec32mb::new()
//!     .with_flash_image(std::fs::read("firmware.bin").unwrap())
//!     .with_p2(|_decl| Box::new(P2Package::held_in_reset()))
//!     .build()
//!     .expect("the module builds");
//! ```
//!
//! # Sources
//!
//! `netlists/p2_ec32mb.net`, transcribed from `P2-EC32MB-RevB-SCHEMATIC.pdf`
//! and carrying the vendor provenance notes in its header.

use embsim_board::PartRegistry;

use crate::catalog::{by_function, psram_model, PSRAM_TABLES};
use crate::edge_module::{EdgeModule, Variant};

pub use crate::edge_module::{
    dip_switch_poles, solder_link_poles, BROWNOUT_DETECTOR_PART, BUCK_PART, DIP_SWITCH_PART,
    FLASH_CAPACITY, FLASH_PART, FLASH_SELECT_POLE, FLASH_SELECT_SWITCH, INVERTER_PART,
    LAYOUT_NODE_PART, LDO_PART, MOUNTING_HOLE_PART, P2_PART, P59_PULL_DOWN_POLE, P59_PULL_UP_POLE,
    RAW_PCB_PART, SOCKET_PART, SOLDER_LINK_PART, TCXO_HZ, TCXO_PART,
};

/// The vendor netlist this board is built from.
pub const NETLIST: &str = include_str!("../netlists/p2_ec32mb.net");

/// Registry key for the four PSRAMs `U302`–`U305` — their `value`.
pub const PSRAM_PART: &str = "PSRAM 64Mbit";

/// The P2-EC32MB as a [`Variant`]: its netlist, and its four PSRAMs.
#[derive(Debug, Clone, Copy, Default)]
pub struct Ec32mbVariant;

impl Variant for Ec32mbVariant {
    const PART_NUMBER: &'static str = "P2-EC32MB";
    const NETLIST: &'static str = NETLIST;

    fn register_own(registry: &mut PartRegistry) {
        psram_model(by_function(&PSRAM_TABLES)).register(registry, PSRAM_PART);
    }
}

/// A P2-EC32MB module, with its processor slot to fill.
pub type Ec32mb = EdgeModule<Ec32mbVariant>;
