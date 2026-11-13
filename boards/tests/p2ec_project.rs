//! The P2-EC, the plain P2 Edge module, as a board and as a project, built
//! only (no engine, no clock).
//!
//! * Its card edge: every P2 I/O on the finger its label names, the upper
//!   pins (`P40`–`P57`) included — the pins the P2-EC32MB keeps for its
//!   PSRAMs, and the ones the MaD Edge carrier's host serial is wired to
//!   (`P53`, `P55`).
//! * The parts a user reaches through those fingers: the LEDs on `P56`/`P57`,
//!   the flash and the card on `P58`–`P61`, the clock into `XI`, the reset,
//!   and the 5 V and ground fingers into the power tree.
//! * The catalog's `p2-ec` kind is the board `P2Ec` builds; the netlist
//!   surveyed alone asks for what the P2-EC32MB's does; `p2ec-carrier.toml`
//!   closes the two switch positions it names.
//!
//! The same project's power tree, live, is `p2ec_project_power.rs`.

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

use embsim_board::{netlist, Board, Project};
use embsim_boards::catalog::StandardCatalog;
use embsim_boards::ec32mb::Ec32mb;
use embsim_boards::p2::P2Package;
use embsim_boards::p2ec::{self, P2Ec};
use rstest::rstest;
use vibes_behaviour::{behaviour, expect, Test};

fn project(file: &str) -> Project {
    let path: PathBuf = [env!("CARGO_MANIFEST_DIR"), "projects", file]
        .iter()
        .collect();
    Project::load(&path).unwrap_or_else(|err| panic!("{file}: {err}"))
}

/// The P2-EC as `P2Ec` builds it, its processor slot holding a P2 package
/// with no core.
fn p2ec() -> Board {
    P2Ec::new()
        .with_p2(|_decl| Box::new(P2Package::held_in_reset()))
        .build()
        .expect("the P2-EC builds")
}

/// The P2-EC32MB, the same way.
fn ec32mb() -> Board {
    Ec32mb::new()
        .with_p2(|_decl| Box::new(P2Package::held_in_reset()))
        .build()
        .expect("the P2-EC32MB builds")
}

/// A built board's nets, each as the set of `REF.PIN` it joins, by name.
fn nets(board: &Board) -> BTreeMap<String, BTreeSet<String>> {
    board
        .nets()
        .iter()
        .map(|net| {
            let members = net
                .nodes
                .iter()
                .map(|node| format!("{}.{}", node.reference, node.pin))
                .collect();
            (net.name.clone(), members)
        })
        .collect()
}

/// The net `pin` (`"U100.P53"`) is on, if any.
fn net_of<'a>(nets: &'a BTreeMap<String, BTreeSet<String>>, pin: &str) -> Option<&'a str> {
    nets.iter()
        .find(|(_, members)| members.contains(pin))
        .map(|(name, _)| name.as_str())
}

/// Whether `a` and `b` (`"REF.PIN"`) are on one net.
fn joined(nets: &BTreeMap<String, BTreeSet<String>>, a: &str, b: &str) -> bool {
    matches!((net_of(nets, a), net_of(nets, b)), (Some(x), Some(y)) if x == y)
}

/// The card-edge fingers on the net `pin` is on.
fn fingers_with(nets: &BTreeMap<String, BTreeSet<String>>, pin: &str) -> Vec<u32> {
    let Some(name) = net_of(nets, pin) else {
        return Vec::new();
    };
    nets[name]
        .iter()
        .filter_map(|member| member.strip_prefix("J203."))
        .map(|finger| finger.parse().expect("a finger is a number"))
        .collect()
}

/// Each card-edge finger's printed label, from a module's bundled netlist.
fn finger_labels(text: &str) -> BTreeMap<u32, String> {
    let parsed = netlist::parse(text).expect("the bundled netlist parses");
    parsed
        .nets
        .iter()
        .flat_map(|net| &net.nodes)
        .filter(|node| node.reference == "J203")
        .map(|node| {
            (
                node.pin.parse().expect("a finger is a number"),
                node.pinfunction.clone().expect("every finger is labelled"),
            )
        })
        .collect()
}

/// The finger each of the upper pins `P40`–`P57` is printed on, read off
/// the vendor's card-edge drawing (Rev D page 2): P40–P47 on 76 down to 69,
/// P48–P55 on 66 down to 59, P56 and P57 on 56 and 55.
fn upper_finger(pin: u32) -> u32 {
    match pin {
        40..=47 => 76 - (pin - 40),
        48..=55 => 66 - (pin - 48),
        56 | 57 => 56 - (pin - 56),
        other => panic!("P{other} is not an upper pin"),
    }
}

#[rstest]
fn the_p2ec_card_edge_carries_every_p2_io_on_the_finger_that_names_it() {
    behaviour!(Test {
        id: "p2ec.card-edge",
        covers: Some("boards/netlists/p2_ec.net"),
        given: "the P2-EC from the board library, its processor slot holding a package that \
                runs no core",
    });
    expect!(
        "every-io-on-its-finger",
        "each of the processor's 64 I/O pins is on exactly one card-edge finger, the one whose \
         label begins with its name",
        "the module has no on-board memory on its upper pins, so the vendor routes every I/O \
         to the edge"
    );
    expect!(
        "upper-pins-placed",
        "P40 to P47 are on fingers 76 down to 69, P48 to P55 on 66 down to 59, and P56 and P57 \
         on 56 and 55",
        "the order the vendor's card-edge drawing prints; a carrier's socket numbers its pins \
         the same way"
    );
    expect!(
        "every-finger-wired",
        "every one of the 80 fingers is on a net"
    );
    expect!(
        "bank-supplies-on-fingers",
        "each of the eight bank-supply fingers, V00 to V56, is joined to the output of the \
         regulator that powers that bank of eight pins"
    );
    let board = p2ec();
    let nets = nets(&board);
    let labels = finger_labels(p2ec::NETLIST);

    for pin in 0..64u32 {
        let fingers = fingers_with(&nets, &format!("U100.P{pin}"));
        assert_eq!(fingers.len(), 1, "P{pin} is on fingers {fingers:?}");
        let label = &labels[&fingers[0]];
        let name = format!("P{pin}");
        assert!(
            label == &name || label.starts_with(&format!("{name}/")),
            "P{pin} is on finger {} labelled {label:?}",
            fingers[0]
        );
        if (40..=57).contains(&pin) {
            assert_eq!(fingers[0], upper_finger(pin), "P{pin}");
        }
    }

    for finger in 1..=80u32 {
        assert!(
            net_of(&nets, &format!("J203.{finger}")).is_some(),
            "finger {finger} is on no net"
        );
    }
    assert_eq!(labels.len(), 80);

    for (bank, ldo) in (0..8u32).zip(501..=508u32) {
        let label = format!("V{:02}", bank * 8);
        let (finger, _) = labels
            .iter()
            .find(|(_, l)| **l == label)
            .unwrap_or_else(|| panic!("{label} is a finger"));
        assert!(
            joined(&nets, &format!("J203.{finger}"), &format!("U{ldo}.OUT")),
            "{label} (finger {finger}) is the output of U{ldo}"
        );
    }
}

#[rstest]
fn the_host_serial_fingers_reach_the_processor_on_the_p2ec_alone() {
    behaviour!(Test {
        id: "p2ec.upper-fingers-against-the-ec32mb",
        covers: Some("boards/netlists/p2_ec.net"),
        given: "the P2-EC and the P2-EC32MB from the board library, at fingers 61 and 59, \
                where the MaD Edge carrier wires its host serial",
    });
    expect!(
        "p2ec-reaches",
        "on the P2-EC, finger 61 is joined to the processor's P53 and finger 59 to its P55",
        "both pins come to the edge on this module"
    );
    expect!(
        "ec32mb-empty",
        "on the P2-EC32MB the same two fingers are on no net, and P53 and P55 reach no finger",
        "on that module P53 and P55 serve a PSRAM, and its card edge leaves fingers 59 to 66 \
         unwired"
    );
    let ec = nets(&p2ec());
    assert!(joined(&ec, "J203.61", "U100.P53"));
    assert!(joined(&ec, "J203.59", "U100.P55"));

    let ec32 = nets(&ec32mb());
    for finger in ["J203.61", "J203.59"] {
        assert_eq!(net_of(&ec32, finger), None, "{finger} on the P2-EC32MB");
    }
    for pin in ["U100.P53", "U100.P55"] {
        assert!(net_of(&ec32, pin).is_some(), "{pin} is wired on-board");
        assert_eq!(fingers_with(&ec32, pin), Vec::<u32>::new(), "{pin}");
    }
}

#[rstest]
fn the_p2ec_leds_are_driven_from_p56_and_p57() {
    behaviour!(Test {
        id: "p2ec.leds",
        covers: Some("boards/netlists/p2_ec.net"),
        given: "the P2-EC from the board library",
    });
    expect!(
        "inverter-inputs",
        "the two inverters that drive the LEDs take their inputs from P56 and P57, the pins \
         whose fingers are labelled P56/LED and P57/LED"
    );
    expect!(
        "cathodes-sunk",
        "each white LED's cathode is on one inverter's output, and both anodes share one \
         resistor to the LED-enable switch",
        "an LED lights when its pin drives high and the switch's first position is closed"
    );
    let nets = nets(&p2ec());
    assert!(joined(&nets, "U100.P56", "U601.1A"));
    assert!(joined(&nets, "U100.P57", "U601.2A"));
    assert!(joined(&nets, "U100.P56", "J203.56"));
    assert!(joined(&nets, "U100.P57", "J203.55"));
    assert!(!joined(&nets, "U100.P38", "U601.1A"));

    assert!(joined(&nets, "D601.K", "U601.1Y"));
    assert!(joined(&nets, "D602.K", "U601.2Y"));
    assert!(joined(&nets, "D601.A", "D602.A"));
    assert!(joined(&nets, "D601.A", "R601.1"));
    assert!(joined(&nets, "R601.2", "S301.1_OFF"));
}

#[rstest]
fn the_p2ec_boot_flash_and_card_share_p58_to_p61() {
    behaviour!(Test {
        id: "p2ec.boot-memory",
        covers: Some("boards/netlists/p2_ec.net"),
        given: "the P2-EC from the board library",
    });
    expect!(
        "flash-pins",
        "the boot flash sends data on P58, takes data from P59 and its clock from P60"
    );
    expect!(
        "flash-select",
        "the flash's chip select is held off by a pull-up until the option switch's FLASH \
         position joins it to P61"
    );
    expect!(
        "card-pins",
        "the card socket takes its chip select from P60, its clock from P61 and its commands \
         from P59",
        "the vendor's boot table: the ROM reads the flash and the card on the same four pins, \
         with the clock and the select swapped"
    );
    expect!(
        "card-data",
        "the card's data out reaches P58 through a 240-ohm resistor"
    );
    let nets = nets(&p2ec());
    assert!(joined(&nets, "U100.P58", "U301.DO_IO1"));
    assert!(joined(&nets, "U100.P59", "U301.DI_IO0"));
    assert!(joined(&nets, "U100.P60", "U301.CLK"));
    assert!(joined(&nets, "U301.CSn", "S301.2_OFF"));
    assert!(joined(&nets, "U301.CSn", "R301.2"));
    assert!(joined(&nets, "U100.P61", "S301.2_ON"));
    assert!(!joined(&nets, "U100.P61", "U301.CSn"));

    assert!(joined(&nets, "U100.P60", "J301.CD_DAT3_CS"));
    assert!(joined(&nets, "U100.P61", "J301.CLK"));
    assert!(joined(&nets, "U100.P59", "J301.CMD_MOSI"));
    assert!(joined(&nets, "J301.DAT0_MISO", "R304.1"));
    assert!(joined(&nets, "U100.P58", "R304.2"));
}

#[rstest]
fn the_p2ec_clock_reset_and_supply_reach_the_processor() {
    behaviour!(Test {
        id: "p2ec.clock-reset-power",
        covers: Some("boards/netlists/p2_ec.net"),
        given: "the P2-EC from the board library",
    });
    expect!(
        "clock",
        "the processor's crystal input is driven by a pair of inverters fed from the 20 MHz \
         oscillator through a coupling capacitor"
    );
    expect!(
        "crystal-output-free",
        "the processor's crystal output is joined to nothing else"
    );
    expect!(
        "reset",
        "the processor's reset is pulled up to the top bank's supply and driven by the brownout \
         detector"
    );
    expect!(
        "reset-finger",
        "the RESn finger reaches the processor's reset through a 1 kilohm resistor"
    );
    expect!(
        "supply",
        "both 5V fingers are on the reverse-polarity transistor's input, and the three GND \
         fingers on the processor's ground"
    );
    let nets = nets(&p2ec());
    assert!(joined(&nets, "U100.XI", "U101.1Y"));
    assert!(joined(&nets, "X100.OUT", "C132.1"));
    assert!(joined(&nets, "C132.2", "U101.2A"));
    assert!(joined(&nets, "U101.2Y", "U101.1A"));
    assert_eq!(
        net_of(&nets, "U100.XO").map(|name| nets[name].len()),
        Some(1)
    );

    assert!(joined(&nets, "U100.RESN", "R100.1"));
    assert!(joined(&nets, "R100.2", "U508.OUT"));
    assert!(joined(&nets, "U100.RESN", "U404.OUT"));
    assert!(joined(&nets, "U100.RESN", "R201.2"));
    assert!(joined(&nets, "R201.1", "J203.46"));

    for finger in ["J203.41", "J203.42"] {
        assert!(joined(&nets, finger, "U401.D"), "{finger}");
    }
    for finger in ["J203.43", "J203.44", "J203.45"] {
        assert!(joined(&nets, finger, "U100.GND"), "{finger}");
    }
}

#[rstest]
fn the_p2ec_kind_is_the_board_p2ec_builds() {
    behaviour!(Test {
        id: "project.p2ec-kind-equals-the-module",
        covers: Some("boards/src/catalog.rs#StandardCatalog::board"),
        given: "the catalog's P2-EC board kind built by a project that seats a package running \
                no core in its processor slot, beside the board library's P2-EC with the same \
                package",
    });
    expect!(
        "same-parts-same-classes",
        "every one of the 105 parts has the same class on both boards",
        "the kind is the library module's netlist and registry, the processor slot left to \
         the project"
    );
    expect!(
        "same-nets",
        "every net has the same name and the same member pins on both boards"
    );
    let project = Project::parse(
        "[[board]]\nname = \"P2EC\"\nkind = \"p2-ec\"\n[[board.model]]\nvalue = \
         \"P2X8C4M64P\"\nkind = \"p2\"\n[board.model.options]\ncore = \"held-in-reset\"\n",
    )
    .expect("the text is a project");
    let from_project = project
        .build_board(&StandardCatalog, "P2EC")
        .expect("the project builds the module");
    let from_library = p2ec();

    let classes = |board: &Board| {
        board
            .nodes()
            .map(|(reference, class)| (reference.to_string(), class.clone()))
            .collect::<Vec<_>>()
    };
    let (project_classes, library_classes) = (classes(&from_project), classes(&from_library));
    assert_eq!(project_classes.len(), 105, "every part is a node");
    assert_eq!(project_classes, library_classes);
    assert_eq!(nets(&from_project), nets(&from_library));
}

/// What the netlist asks of a project before anything is assigned.
#[rstest]
fn the_p2ec_netlist_alone_asks_for_its_processor_its_switch_and_its_pin_tables() {
    behaviour!(Test {
        id: "project.p2ec-netlist-checklist",
        covers: Some("board/src/survey.rs#BoardSurvey::of"),
        given: "the P2-EC's transcribed netlist as a project board with no model assigned, \
                surveyed with every model the catalog places by manufacturer part number",
    });
    expect!(
        "needs-a-model",
        "the parts named as needing a model are exactly the processor, the DIP switch and \
         the two bill-of-materials lines with nothing electrical"
    );
    expect!(
        "pin-tables-listed",
        "each of the 15 parts placed by number is listed with the datasheet's numbered pins \
         beside the function names the netlist gives them",
        "the module's oscillator, two inverters, flash, two bucks, eight regulators and \
         brownout detector; it carries no memory beside the flash"
    );
    expect!(
        "connectors-listed",
        "the card-edge fingers, the card socket, the solder link and the two mounting holes \
         are listed as connectors"
    );
    let netlists: PathBuf = [env!("CARGO_MANIFEST_DIR"), "netlists"].iter().collect();
    let project =
        Project::parse("[[board]]\nname = \"P2EC\"\nkind = \"netlist\"\nnetlist = \"p2_ec.net\"\n")
            .expect("the text is a project")
            .relative_to(netlists);
    let survey = project
        .survey(&StandardCatalog, "P2EC")
        .expect("the board surveys");
    let needs: Vec<&str> = survey
        .needs_model
        .iter()
        .map(|part| part.reference.as_str())
        .collect();
    assert_eq!(needs, ["NC_Net", "PCB", "S301", "U100"]);
    assert!(!survey.compliant());

    let mismatched: BTreeSet<&str> = survey
        .mismatched
        .iter()
        .map(|part| part.reference.as_str())
        .collect();
    let expected: BTreeSet<&str> = [
        "U101", "U601", "X100", "U301", "U402", "U403", "U404", "U501", "U502", "U503", "U504",
        "U505", "U506", "U507", "U508",
    ]
    .into_iter()
    .collect();
    assert_eq!(mismatched, expected);

    let connectors: Vec<&str> = survey
        .connectors
        .iter()
        .map(|conn| conn.reference.as_str())
        .collect();
    assert_eq!(connectors, ["J101", "J203", "J301", "J701", "J702"]);
}

/// The catalog board kind, its slot filled by the file, two switch
/// positions closed.
#[rstest]
fn the_p2ec_carrier_project_closes_the_two_switch_positions_it_names() {
    behaviour!(Test {
        id: "project.p2ec-carrier-switch-positions",
        covers: Some("board/src/project.rs#Project::instantiate"),
        given: "the P2-EC from the board library, its processor slot given a package that runs \
                no core, with the project closing option-switch positions 2 (flash) and 4 (the \
                pull-down that boots from flash)",
    });
    expect!(
        "flash-select-joined",
        "the processor pin that selects the flash is joined to the flash's chip select",
        "position 2 is the flash-select contact, pole 1 in the switch's order"
    );
    expect!(
        "boot-pull-down-joined",
        "the pull-down resistor is joined to the boot-mode pin",
        "position 4 is the boot pull-down contact, pole 3"
    );
    expect!(
        "others-open",
        "the LED supply and the boot pull-up stay apart from what their open positions would \
         join"
    );
    let built = project("p2ec-carrier.toml")
        .instantiate(&StandardCatalog)
        .expect("the carrier project builds")
        .build()
        .expect("the system builds");
    assert!(built.names_are_merged("P2EC.P2_IO61", "P2EC.SPI_CS"));
    assert!(built.names_are_merged("P2EC.P2_IO59", "P2EC.Net-(S301-4_OFF)"));
    assert!(!built.names_are_merged("P2EC.Common_LDOin", "P2EC.DIPSW_LEDPWR"));
    assert!(!built.names_are_merged("P2EC.P2_IO59", "P2EC.Net-(S301-3_OFF)"));
}
