//! The P2-EC carrier project live: its power tree from the carrier's
//! fingers, read on the card edge.
//!
//! `p2ec-carrier.toml` builds the catalog's `p2-ec` kind and powers it the
//! way a carrier does — 5 V on `J203` fingers 41/42, 0 V on 43–45 — in its
//! own `[[wire]]`s. Run past the bucks' soft-start, every bank supply finger
//! reads its LDO's 3.3 V, `V40` and `V48` among them (the two the P2-EC32MB
//! leaves unwired), and the two buck rails read the setpoints their dividers
//! give.
//!
//! Stepped (`TESTING.md` rule 9), its own binary: the clock re-anchored
//! stepped, the system started with time held, the case's thread a
//! registered actor, one virtual settle longer than every instant the
//! module arms, no `QuiescenceTimeout` at the end.

use std::path::PathBuf;

use embsim_board::{Finding, NetState, Project, SystemHandle};
use embsim_boards::catalog::StandardCatalog;
use embsim_boards::p2::P2_RESTART_DELAY_NS;
use embsim_core::virtual_clock::{self, ClockMode};
use embsim_models::oscillator::TG2520SMN_START_UP_NS;
use embsim_models::rail::{AP62301_SOFT_START_NS, AP62301_V_FB_VOLTS};
use rstest::rstest;
use vibes_behaviour::{behaviour, expect, Test};

/// The virtual time the run is handed before its rails are read: 10 ms,
/// longer than the longest chain the module arms from its supply — the
/// bucks' 2.5 ms soft-start, then the P2's 3 ms restart after its reset
/// releases, and the TCXO's 1 ms start-up.
const SETTLE_NS: u64 = 10_000_000;
const _: () =
    assert!(SETTLE_NS > AP62301_SOFT_START_NS + P2_RESTART_DELAY_NS + TG2520SMN_START_UP_NS);

/// The eight bank-supply fingers: printed label, finger number and the
/// bank rail the finger is on (Rev D page 2; `p2ec_project.rs` holds the
/// joins).
const BANK_FINGERS: [(&str, u32, &str); 8] = [
    ("V00", 47, "VIO_00_07"),
    ("V08", 48, "VIO_08_15"),
    ("V16", 58, "VIO_16_23"),
    ("V24", 68, "VIO_24_31"),
    ("V32", 78, "VIO_32_39"),
    ("V40", 77, "VIO_40_47"),
    ("V48", 67, "VIO_48_55"),
    ("V56", 57, "VIO_56_63"),
];

/// The LDOs' 3.3 V, from their value.
const LDO_V_SET: f64 = 3.3;
/// `U402`'s setpoint from its divider, `R401` 13.3 kΩ over `R403` 10.5 kΩ.
const U402_V_SET: f64 = AP62301_V_FB_VOLTS * (1.0 + 13.3 / 10.5);
/// `U403`'s, `R402` 37.4 kΩ over `R404` 10.5 kΩ.
const U403_V_SET: f64 = AP62301_V_FB_VOLTS * (1.0 + 37.4 / 10.5);

fn volts(system: &SystemHandle, net: &str) -> f64 {
    match system.net_state(net) {
        Some(NetState::Analog(volts)) => volts,
        other => panic!("{net}: expected an analog voltage, got {other:?}"),
    }
}

#[rstest]
fn the_p2ec_carrier_project_powers_every_bank_supply_finger() {
    behaviour!(Test {
        id: "project.p2ec-carrier-power-tree",
        covers: Some("boards/src/catalog.rs#StandardCatalog::board"),
        given: "the P2-EC from the board library, a project's wires putting 5 volts on its two \
                5V edge fingers and 0 volts on its three GND fingers, run past the soft-start",
    });
    expect!(
        "bank-fingers",
        "each of the eight bank-supply fingers, V00 to V56, reads 3.3 volts within a millivolt",
        "each is the output of a low-dropout regulator whose value names 3.3 volts"
    );
    expect!(
        "buck-rails",
        "the core rail reads 1.813 volts and the regulators' input rail 3.649 volts, each \
         within a millivolt",
        "each buck reads its own feedback divider from the netlist when it attaches"
    );
    let path: PathBuf = [env!("CARGO_MANIFEST_DIR"), "projects", "p2ec-carrier.toml"]
        .iter()
        .collect();
    let system = Project::load(&path)
        .expect("the project loads")
        .instantiate(&StandardCatalog)
        .expect("the project builds");

    virtual_clock::init_mode(ClockMode::Stepped, 1_000_000);
    let system: SystemHandle = system.hold_time().start().expect("the module starts");
    let actor = virtual_clock::register_actor("p2ec-project-power-case");
    system.release_time();
    virtual_clock::wait_virtual_ns(SETTLE_NS);

    for (label, finger, rail) in BANK_FINGERS {
        let net = format!("P2EC.{rail}");
        let v = volts(&system, &net);
        assert!(
            (v - LDO_V_SET).abs() < 1e-3,
            "{label} (finger {finger}, {net}) reads {v}"
        );
    }
    let core = volts(&system, "P2EC.Common_VDD");
    assert!((core - U402_V_SET).abs() < 1e-3, "Common_VDD reads {core}");
    assert!((core - 1.813).abs() < 1e-3, "Common_VDD reads {core}");
    let ldo_in = volts(&system, "P2EC.Common_LDOin");
    assert!(
        (ldo_in - U403_V_SET).abs() < 1e-3,
        "Common_LDOin reads {ldo_in}"
    );
    assert!((ldo_in - 3.649).abs() < 1e-3, "Common_LDOin reads {ldo_in}");

    let stalled: Vec<Finding> = system
        .findings()
        .into_iter()
        .filter(|finding| matches!(finding, Finding::QuiescenceTimeout { .. }))
        .collect();
    assert!(
        stalled.is_empty(),
        "the engine stopped waiting for the case's thread: {stalled:?}"
    );
    drop(actor);
    system.shutdown();
}
