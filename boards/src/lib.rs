//! embsim-boards — off-the-shelf boards and modules, ready to populate.
//!
//! A netlist on its own is a description; a board is that description with
//! something behind every component. This crate supplies both for hardware you
//! can buy, so a test can say "a Parallax P2-EC" and mean the same circuit
//! on every machine that runs it.
//!
//! Each board leaves its **processor** to the consumer. That is the useful
//! split: the CPU is usually what is under test, and everything around it —
//! the memories, the regulators, the card socket, the shared buses that make a
//! real module awkward — is the fixture that makes the test worth running.
//!
//! - [`p2ec`] — the Parallax P2-EC Propeller 2 module, every P2 I/O on its
//!   card edge
//! - [`ec32mb`] — the Parallax P2-EC32MB Propeller 2 module, the P2-EC with
//!   32 MB of PSRAM on `P40`–`P57`
//! - [`edge_module`] — what the two P2 Edge modules share, and the builder
//!   both are
//! - [`p2`] — the Propeller 2 package as a node: the 86-pin facade around
//!   a core (QEMU, an instruction-set simulator) or around no core at all,
//!   held in reset
//! - [`catalog`] — [`catalog::StandardCatalog`], the board kinds, part kinds
//!   and bench component kinds a project file names
//!   ([`embsim_board::Project`]), and the base registry that places every
//!   model here by its manufacturer part number; and
//!   [`catalog::CatalogSet`], catalogs composed into one, which a project's
//!   own kinds join
//!
//! There is no stub tier (`DESIGN.md` rule 1): every part on a board here
//! is a node whose class has behaviour, and a part nobody has modelled is
//! a build error naming it.

pub mod catalog;
pub mod ec32mb;
pub mod edge_module;
pub mod p2;
pub mod p2ec;
mod set;

/// `PROJECTS.md` at the workspace root: every Rust example in it runs as a
/// doc test of this crate, from this crate's directory, so the guide's code
/// is the code that builds.
#[cfg(doctest)]
#[doc = include_str!("../../PROJECTS.md")]
pub struct ProjectsGuide;
