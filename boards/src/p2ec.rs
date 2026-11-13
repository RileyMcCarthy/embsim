//! The **Parallax P2-EC** — the plain P2 Edge module, no PSRAM, as a board.
//!
//! The P2-EC is the P2 Edge module ([`crate::edge_module`], which describes
//! the processor slot, the power tree and the shared SPI bus) with nothing
//! on its upper pins: **every P2 I/O, `P0`–`P63`, reaches its own `J203`
//! finger**, `P40`–`P57` included, and the two bank supplies the P2-EC32MB
//! keeps (`V40` on finger 77, `V48` on 67) are on the card edge too. A
//! carrier that wires something to `P40`–`P57` — the original MaD Edge
//! carrier's host-serial isolator on `P53`/`P55` — needs this module; on a
//! P2-EC32MB those fingers carry nothing.
//!
//! The rest is the P2-EC32MB's, part for part: the flash on `P58`–`P61`
//! beside the card socket, the 20 MHz TCXO buffered into `XI`, the option
//! switch `S301` (the same [`FLASH_SELECT_POLE`] and [`P59_PULL_DOWN_POLE`]),
//! the polarity FET, two bucks, eight LDOs and the brownout detector. The
//! two white LEDs are on **`P56`/`P57`** (`D601`/`D602`, through the inverter
//! `U601`, lit when the pin drives high and `S301` position 1 is closed), the
//! card-edge labels "P56/LED" and "P57/LED". 105 components in all.
//!
//! | card-edge finger | label | P2 pin | net |
//! |---|---|---|---|
//! | 40 … 3 | `P0` … `P37` | `P0` … `P37` | `P2_IO0` … `P2_IO37` |
//! | 80, 79 | `P38`, `P39` | `P38`, `P39` | `P2_IO38`, `P2_IO39` |
//! | 76 … 69 | `P40` … `P47` | `P40` … `P47` | `P2_IO40` … `P2_IO47` |
//! | 66 … 59 | `P48` … `P55` | `P48` … `P55` | `P2_IO48` … `P2_IO55` |
//! | 56, 55 | `P56/LED`, `P57/LED` | `P56`, `P57` | `P2_IO56`, `P2_IO57` |
//! | 54 … 51 | `P58/FLASH_MISO` … `P61/FLASH_CS` | `P58` … `P61` | `P2_IO58` … `P2_IO61` |
//! | 50, 49 | `P62/PRG_DBG_TXD`, `P63/PRG_DBG_RXD` | `P62`, `P63` | `P2_IO62_TXD`, `P2_IO63_RXD` |
//! | 47, 48, 58, 68, 78, 77, 67, 57 | `V00` … `V56` | — | `VIO_00_07` … `VIO_56_63` |
//! | 46 | `RESn` | `RESN` through `R201` | `P2_RESN_PROTECTED` |
//! | 41, 42 / 43–45 | `5V` / `GND` | — | `VIN_Edge` / `GND` |
//! | 1, 2 | `NC` | — | `NC_Net` |
//!
//! ```no_run
//! # use embsim_boards::p2ec::P2Ec;
//! # use embsim_boards::p2::P2Package;
//! let board = P2Ec::new()
//!     .with_flash_image(std::fs::read("firmware.bin").unwrap())
//!     .with_p2(|_decl| Box::new(P2Package::held_in_reset()))
//!     .build()
//!     .expect("the module builds");
//! ```
//!
//! # Sources
//!
//! `netlists/p2_ec.net`, transcribed from `P2-EC-RevD-SCHEMATIC.pdf` and
//! carrying the vendor provenance notes in its header.

use embsim_board::PartRegistry;

use crate::edge_module::{EdgeModule, Variant};

pub use crate::edge_module::{
    dip_switch_poles, solder_link_poles, BROWNOUT_DETECTOR_PART, BUCK_PART, DIP_SWITCH_PART,
    FLASH_CAPACITY, FLASH_PART, FLASH_SELECT_POLE, FLASH_SELECT_SWITCH, INVERTER_PART,
    LAYOUT_NODE_PART, LDO_PART, MOUNTING_HOLE_PART, P2_PART, P59_PULL_DOWN_POLE, P59_PULL_UP_POLE,
    RAW_PCB_PART, SOCKET_PART, SOLDER_LINK_PART, TCXO_HZ, TCXO_PART,
};

/// The vendor netlist this board is built from.
pub const NETLIST: &str = include_str!("../netlists/p2_ec.net");

/// The P2-EC as a [`Variant`]: its netlist, and no parts of its own — every
/// part it carries, the P2-EC32MB carries too.
#[derive(Debug, Clone, Copy, Default)]
pub struct P2EcVariant;

impl Variant for P2EcVariant {
    const PART_NUMBER: &'static str = "P2-EC";
    const NETLIST: &'static str = NETLIST;

    fn register_own(_registry: &mut PartRegistry) {}
}

/// A P2-EC module, with its processor slot to fill.
pub type P2Ec = EdgeModule<P2EcVariant>;
