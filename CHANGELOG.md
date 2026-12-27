# Changelog

What each release of embsim changes for someone using it. Releases are
git tags, `vX.Y.Z`; while embsim is 0.x, a minor release may break what
the one before it promised, and says so here under **Breaking**.

## [Unreleased]

### Breaking

- `machine::quadrature_encoder::Config` has no `complements` field: an
  `output` field (`OutputStage`, below) says what drives the outputs.
  `Config::with_complements()` still makes the RS-422 line driver; a struct
  literal that named `complements: true` names `output:
  OutputStage::Rs422`, or ends `..Config::new(counts_per_mm)`.
- `Finding` has a new variant, `PairInBand` (below), and `PinDecl` a new
  field, `pair`: an exhaustive `match` over findings needs an arm for it,
  and a `PinDecl` written as a struct literal names it (`pair: None`) — the
  constructors and `with_*` builders set it.
- `HOST_RAIL_PINS` has a fifth pin, `DTR` (below): `host-serial` and
  `chrome-cdp` declare it, and a component that declares
  `HOST_RAIL_PINS` for a peer of its own gets it too. `embsim_cdp::
  Settings` has a new field, `invert_dtr`.
- Public items with no caller in embsim or MaD are gone.
  `embsim_core::virtual_clock`: `charge`, `DEFAULT_QUANTUM_US`,
  `clock_freq`, `virtual_cycles`, `virtual_ms` and `is_stepped` — the slice
  accounting and cycle count of the native HAL path. `init` and `init_mode`
  keep their `freq` argument and ignore it; read time with `virtual_ns` or
  `virtual_us`. `embsim_board`: `registry::normalize_part_name` (an identity
  function; `normalize_part` is the one that normalizes), `Region::is_on`
  and `UartDecoder::has_pending`. `embsim_models`:
  `isolation::iso67xx::Variant::has_channel`.

### Added

- **The Parallax P2-EC, as a board kind.** `kind = "p2-ec"` is the plain
  P2 Edge module (no PSRAM) from its vendor netlist,
  `boards/netlists/p2_ec.net`, a hand transcription of Parallax's
  P2-EC Rev D schematic (CC BY-SA 4.0, as the P2-EC32MB's): 105 parts, every
  one placed but the processor slot `U100`, exactly as `p2-ec32mb` is. Every
  P2 I/O, `P0`–`P63`, reaches the `J203` finger its label names — `P40`–`P57`
  included, which the P2-EC32MB keeps for its PSRAMs — and so do the `V40`
  and `V48` bank supplies; the two LEDs are on `P56`/`P57`. In Rust it is
  `embsim_boards::p2ec::P2Ec`, with the P2-EC32MB's builder
  (`with_flash_image`, `with_card`, `with_p2`, `registry`, `build`).
  `boards/projects/p2ec-carrier.toml` powers it from its fingers.
- **An SD card can take time to program a block.** The `sd-card` kind's
  `write_busy = "500us"` (`SdCard::with_write_busy`) holds the card's data
  line low for that long after each block it accepts, whether or not it is
  still selected, and the card takes nothing until it is done. Without it a
  block is programmed at once. Whoever clocks an `SdCard` tells it the time
  with `SdCard::set_now_ns`; `SdCardComponent` does.
- **DTR is a pin.** The host kinds' `DTR` is the adapter's data-terminal-
  ready output at the host's rail, active low by default and high while
  asserted with `invert_dtr = true` (`HostRailLine::set_dtr`,
  `set_dtr_inverted`). `chrome-cdp` moves it as Chrome does on Linux and
  macOS: `open()` asserts DTR, `setSignals({ dataTerminalReady })` sets it,
  a close or a pulled cable deasserts it, each at the slice the page asked
  in; the report counts the changes. `host-serial`'s stays deasserted (a
  PTY carries no modem lines).
- **`prop-plug-reset`**, a bench component kind
  (`embsim_models::prop_plug`): a Parallax Prop Plug's reset stage, a
  20 µs pulse sunk on its open-collector `RES` at each rising edge of its
  `DTR` input — what turns an app's DTR pulse into a Propeller reset.
- **A reset while the P2's core runs.** `RESN` read low after the START
  instant asks the core to enter reset (`P2Core::enter_reset`, default
  `false`); a core that can boot again releases its pads and stops, the
  package holds it as before its first START, and starts it anew 3 ms after
  `RESN` rises. `P2PackageHandle::resets` lists the instants; the run's
  report says each reset and each START after one. A core that cannot (the
  QEMU core) runs on, the reset delivered as information, as before.

- **The encoder's output stage** (`quadrature_encoder::OutputStage`,
  `Config::with_output`, [`NODES.md`](NODES.md) §20): `PushPull` (the
  default, as before), `Rs422` (the line driver `with_complements()`
  makes) and `NpnOpenCollector`, whose `A`, `B` (and `Z`) sink to the
  encoder's ground behind `drive_impedance_ohms` while their phase is low
  and are released while it is high, with no pull-up of their own: an
  encoder like MaD's, whose high is whatever the board pulls it to. A kind
  exposes the stage as an option by `OutputStage::NAMES` (`push-pull`,
  `rs422`, `npn-open-collector`). A step train carried as a rate counts
  through every stage.
- **A differential pair read inside its band is reported.**
  `PinDecl::with_pair(DifferentialPair { inverting, band, fail_safe })`
  declares a pair on its non-inverting input, and the engine watches it:
  a pair that spends time with its difference inside the band while a
  source other than the part's own input ports reaches it (a common-mode
  voltage applied) raises `Finding::PairInBand` once, at build or live when
  the engine's clock moves on, naming the pair, the difference, the common
  mode and the fail-safe level the part's output took. An open, shorted or
  terminated pair, which only the part's own ports reach, and a pair whose
  two legs change at one instant raise nothing; live, a pair that enters
  its band at a run's last instant, with the clock never moving on, is not
  judged. The `am26lv32` declares its
  four pairs (SLLS202H Table 8-1, §8.4.1): a single-ended encoder on the
  Edge carrier's `J20` with its `-` legs grounded is reported on `U25`'s
  pairs, the fail-safe high its outputs keep.
- **The `am26lv32`'s input range is checked.** Each `A` and `B` input
  declares SLLS202H's −0.3 V to 5.5 V common-mode input range (§6.3) and
  8 V absolute maximum (§6.1) against `GND`, `AM26LV32_INPUT_LIMITS`, so an
  input above 5.5 V — an open-collector encoder's leg pulled up to 12 V
  through 4.7 kΩ rests near 8.9 V — raises `Finding::PinAboveRecommended`
  on its pin, naming the 8 V. The −0.3 V floor and the ±5.8 V / ±12 V
  differential ratings are not checked.

### Changed

- **The two P2 Edge modules share one builder.** `embsim_boards::
  edge_module::EdgeModule` is the module with its processor slot to fill,
  over a `Variant` (its netlist, and the parts only it carries);
  `ec32mb::Ec32mb` is `EdgeModule<Ec32mbVariant>` and `p2ec::P2Ec`
  `EdgeModule<P2EcVariant>`. `Ec32mb`'s methods and the `ec32mb` constants
  are unchanged; the constants the modules share live in `edge_module` and
  each module re-exports them.
- **A bus clock costs about half the host time it did.** Every edge of a
  clock a node drives stops virtual time, and two engine costs rode on each
  stop: every advance broadcast to every parked thread, which then fought
  the engine for the scheduler lock, and every command a node's callback
  sent crossed the channel back to the engine thread it was already on.
  An advance now wakes threads only when it releases one, and the engine
  thread keeps its own callbacks' commands in a queue of its own. Nothing a
  node sees changes: the same waiters release at the same instants, and
  drives apply in enqueue order as before. Measured on MaD's board, the
  ROM's boot off the module's flash (a bit-banged SPI clock): 1.2 s of
  virtual time in 17.4 s instead of 33.8 s, at 62% less CPU.

### Fixed

- **An SD card leaves DO released until it has taken `CMD0` with chip
  select asserted** (`SdCard::in_spi_mode`, new). A card powers up in SD
  mode, and `SdCardComponent` drove DO whenever chip select was low, from
  power-up. On a P2-EC32MB with its flash select switch closed, every low
  half of the flash's clock (`P60`) selects the card, so each flash read
  put the card on `P58` against the flash and the net report showed
  contention on `P2_IO58`. A host that talks to the card without sending
  `CMD0` first now reads nothing back, as from a real card.

- **The W25Q128JV drives DO only while it shifts data, status or an ID
  out** (`SpiNorFlash::drives_do`, new): selected, DO stays at high
  impedance through the instruction and any address, and for an
  instruction that outputs nothing. It drove DO for as long as it was
  selected, which on a P2-EC32MB with its flash select switch closed held
  `P58` high through every low half of the card's clock (the card's clock
  is the flash's `/CS` there, and the flash's DO is the card's MISO), so a
  host that sampled MISO before each rising edge read `$FF` for every byte
  the card sent and the card never initialised. `SpiNorFlash::miso` reads the line released while the part
  is not driving it.
- **A P2 pad honours its mode word's `P_INVERT_OUTPUT` and
  `P_INVERT_IN`** (`embsim_boards::p2::pad_output_level` and
  `pad_input_level`, new, with the two constants): in a logic-mode word
  with `O` set the pad drives the inverse of `OUT`, through the `HHH`/`LLL`
  mode of the level it drives, and with `I` set its `IN` reads the inverse
  of its net. `pad_drive` read `OUT` as the level, so the word flexspin's
  SD driver writes on `P58` (a 15 kΩ pull, the output inverted, `OUT` = 0)
  was a 15 kΩ pull-down on the line the flash and the card share where
  silicon pulls it up. p2-qemu's pad bus decodes both bits the same way. A
  core that makes `IN` from `P2Pads::on_pad_sense` applies
  `pad_input_level`.

## [0.4.0] - 2026-10-12

### Added

- **`chrome-cdp`, the host's Chrome on the board** (`embsim-cdp`, in the
  `embsim` command's set). A bench component on `host-serial`'s four pins
  whose far end is Web Serial in every page of the host's Chrome, launched
  or attached to at the first slice. Every page, every dedicated worker and
  every worker those start is held from birth and its clock metered by the
  board's over the Chrome DevTools Protocol, a quantum (1 ms) at a time:
  timers, `Date.now()`, `performance.now()` and a WASM module's clock
  advance only with the board's, so a web app's timeouts hold in board
  time. Pages that share a renderer share one clock, granted once; a new
  document starts level with the board; a hidden page is metered too. The
  port follows Chrome's rules — a `close()` refused while a stream is
  locked, streams released a slice after their flush, a disconnect that
  errors both streams once the pipe is read, a replug that hands out a new
  `SerialPort`, a write paced by the line — and the cable can be pulled
  from the page (`__embsim.link('unplug')`) or from Rust. A drain barrier
  waits for a worker that owns the port's transferred stream to read what
  it was handed before the board's clock moves on. A stuck grant, a page
  that does not return (an unanswered dialog), a crash, a page Chrome made
  with a URL (which it does not hold) and a URL that does not open each stop
  the run saying which. Options: `baud`, `quantum`, `max_lead`,
  `stuck_after`, `chrome`, `devtools_port`, `headless`, `attach`, `url`,
  `usb_vendor_id`, `usb_product_id`, `granted` ([`PROJECTS.md`](PROJECTS.md)
  §5, [`NODES.md`](NODES.md) §19). `examples/chrome-ping` is a project with
  one, and a Playwright harness for it.
- `embsim_board::HostRailLine` and `HOST_RAIL_PINS`: a host's serial line at
  its own rail, the one `host-serial` attaches, for any bench host whose
  bytes come from elsewhere; `SerialLevelBridge::tx_idle`.
- `PartOptions::boolean`: a kind's `true`/`false` option, read as the
  project file wrote it.

### Changed

- **A project's committed `embsim.lock` is stale until refreshed.** Every
  runner now links `embsim-cdp`, and with it `tungstenite`'s dependency
  tree, so a runner's `--locked` build against a lock written by 0.3.0
  fails, and the tool says to remove the file and run again; the new
  `embsim.lock` it writes is the one to commit ([`PROJECTS.md`](PROJECTS.md)
  §10, "Its lock file is the project's"). `examples/custom-project`'s is
  refreshed.

### Fixed

- A virtual-clock actor that exits while another is still parked, after
  the last time authority was released, advances that parked actor so it
  resumes. `embsim check` on a board with an ADS122U04 depends on this:
  the converter's protocol thread leaves when its pipe closes, and a
  second thread parked on the clock has to be released by that exit.

## [0.3.0] - 2026-10-09

What a project like MaD needs from embsim to move onto a project file,
beyond 0.2.0: the Edge carrier's RS-422 parts in the standard catalog, an
ADS122U04 the firmware configures over its own pins, a plant of several
models as one component, and an encoder that presents RS-422 pairs.
[`MIGRATING-MAD.md`](MIGRATING-MAD.md) §2 lists what is still owed; the
host the board's clock meters is one, and `NODES.md` §18 records why it
will be the host's Chrome metered over DevTools, not a VM.

### Breaking

- **`ads122u04::Config` has no gain or reference.** The converter takes
  both from its registers (below), so `vref_mv` and `gain` are gone;
  `zero_offset` stays, and `Config::default()` replaces
  `Config::at_reset()`. `Ads122u04::sense(pin, volts)`, each analog pin
  against `AVSS`, replaces `set_voltage(mv)`; `INTERNAL_VREF_VOLTS`
  replaces `INTERNAL_VREF_MV`, and `RESET_GAIN` is gone (a gain is the
  register's).
- `machine::quadrature_encoder::Config` has a `complements` field (below):
  a struct literal names it, or ends `..Config::new(counts_per_mm)`.
- `Finding` has a new variant, `PinAboveRecommended` (below): an
  exhaustive `match` over it needs an arm for it.

### Added

- **`embsim_board::Assembly`: a plant as one component** (`NODES.md`
  §16). A bench component kind can return several components — embsim's
  models and a project's own — as one: `Assembly::member` renames each
  member's pins onto the assembly's, declarations kept;
  `Assembly::reference` measures pins against a return the assembly
  declares (a drive's `DRIVE_GND`, an encoder's `ENC_GND`); the members'
  wakes go through the assembly, each member woken at its own instants in
  the order added; and the links between members (a shaft turning an
  encoder, a carriage reaching a switch) are closures between their
  handles, run on the engine's thread inside the member that emits. The
  engine sees one node and records the same events as for the members
  apart. `PROJECTS.md` §10, "A plant: an `Assembly`", has the guide, with
  MaD's machine as the example.
- **`QuadratureEncoder` as an RS-422 encoder**
  (`quadrature_encoder::Config::with_complements`, `NODES.md` §17): `A-`,
  `B-` and, with an index, `Z-`, each driven to the inverse of its leg in
  the same publish, the pairs a differential receiver such as the Edge
  board's `U25` reads. `Config` has a `complements` field, `false` by
  default.
- **The Edge carrier's RS-422 pair in the standard catalog.** `am26ls31`,
  the AM26LS31 line driver (TI SLLS114N; the carrier's `U24`, placed by
  `AM26LS31CD`, `CDR`, `CDBR`, `CN` and `CNSR`), and `am26lv32`, the
  AM26LV32 line receiver (TI SLLS202H; the carrier's `U25`, placed by
  `AM26LV32IDR`, `IDRG4` and `INSR` and the obsolete `CD` and `ID`), each
  with its numbered pin table and its outputs driven from its own `VCC`.
  `boards/projects/edge-ec32-ds2.toml` builds with the standard catalog
  alone.
- **A pin's operating limits.** `PinDecl::with_limits(PinLimits {
  recommended, absolute_max, note })` declares a pin's range against its
  declared reference; the engine checks it against the solved net when the
  system is built and after every pass that moves the pin's net or its
  reference, and raises `Finding::PinAboveRecommended` once per excursion.
  The `am26lv32` declares `VCC` 3.0–3.6 V recommended, 6 V absolute.
- **Findings in plain words.** `Finding` implements `Display`: one line
  naming the net, the pins as `Reference.Pin` or the part, and what is
  wrong. `check` and `run` print it in place of the Rust form.

### Changed

- **The `ads122u04` kind converts as its register writes set it up**
  (`NODES.md` §15). Every conversion reads the register file the host
  writes over the part's own serial pins: the input multiplexer, the gain
  (the PGA's bypass included, which leaves every gain as it is and limits
  a pin read against `AVSS` to 4), and the reference — the internal
  2.048 V, `REFP − REFN`, or the analog supply as the part's pins sense it;
  the two system monitors convert at gain 1 against the internal reference
  whatever the gain and reference bits say (SBAS752B §8.3.9).
  A part held in reset or without both supplies goes back to its defaults,
  gain 1 against 2.048 V, as the RESET command already did; single-shot
  mode sends one conversion per START. MaD's firmware start-up, sent to the
  DS2 add-on's project, reads the force path's code at gain 128 against the
  3.3 V analog supply. The model's protocol thread ends when its part is
  dropped.
- `embsim check` names the pin table that fits a board's parts, as
  `survey` does: per group of parts placed with a table the netlist does
  not use, the `options.pins` table that declares the netlist's pins, or
  that no table of the model does (`fitting_option_table`,
  `BoardSurvey::pin_table_groups`, `PinTableGroup`).

## [0.2.0]

embsim is now a board simulator you use as a tool. 0.1.0 linked a
project's firmware C against Rust stand-ins for its HAL. 0.2.0 builds each
board from its vendor netlist, makes every part on it a node, and runs
the real firmware image on an instruction-set simulator inside the
processor's package. You describe the system in a project file and run it
with the `embsim` command; a project adds its own models, boards, cores and
bench parts in a Rust crate of its own. [`DESIGN.md`](DESIGN.md) has the
rules the engine keeps, [`PROJECTS.md`](PROJECTS.md) is the guide, and
[`MIGRATING-MAD.md`](MIGRATING-MAD.md) is a whole project's move onto it.

### Breaking

- **The HAL path is gone**, and with it five crates: `embsim-runtime`,
  `embsim-peripherals`, `embsim-p2` (`platforms/p2`), `embsim-build`
  (`build-support`) and the `examples/minimal` template. Firmware is no
  longer linked into the simulator as C behind `#[no_mangle]`
  trampolines. Its image runs on a CPU core in the processor's package, on
  a board built from its netlist. A 0.1.0 consumer, a platform crate plus a
  `Machine`, becomes a project file, plus a catalog crate for whatever
  embsim does not ship (below). `embsim_models::limit_switch`, a model of
  the HAL path, went with it. [`MIGRATING-MAD.md`](MIGRATING-MAD.md) works
  this through for MaD, the reference consumer.
- **A byte cannot cross a net unrouted.** The byte route
  (`StreamRole::Producer`/`Consumer`) is gone: a UART byte travels as
  levels on the wire, framed at its baud, so a fought or floating line
  breaks it the way it would on the board.
- **One interface between a part and the board** (below) replaces
  `PinKind`, `StreamRole`, `PinDecl::stream`, `pulse_tx`/`on_pulse` and the
  pulse commands. A step train is a `Drive::Periodic`, and `PulseSegment` is
  `PeriodicSchedule`, counted in nanoseconds. `NetState` is the engine's
  report of a net, not something a part is handed.
- **No stub tier.** `Stubbed`, `Ignored`, `from_netlist_with_stubs` and the
  `STUB_REFS` lists are gone. A part with no model is a build error that
  names it (`RegistryError::UnknownPart { reference, part, value }`).
- **Virtual time is counted in nanoseconds** (`virtual_ns`). Every
  microsecond call is still there, as a wrapper. Paced serial is exact to
  the nanosecond, so golden traces recorded with 0.1.0 move.

### Every component a node

- **The netlist is the model.** Every part on a board is a node, or the
  board refuses to build and names the part. Resistors and closed switch
  poles are conductances, and capacitors are single-pole closed forms.
  Diodes, LEDs, current regulators, FETs with their body diodes,
  transistors and optocouplers are piecewise-linear elements solved in one
  nodal solve. Regulators are rails with their soft-start. Oscillators,
  logic gates, supervisors, isolators, PSRAM, SPI NOR flash and SD cards
  are models, and every number in them cites its datasheet. There is no
  timestep: time enters only as instants armed on a stepped virtual clock.
- **The engine resolves every net.** It ranks the sources on a net by
  their strength, runs a solve only where comparable sources disagree,
  and reports what it finds: contention, floating inputs, rails down,
  domains with no reference, open drains no pull-up reaches, supply pins
  with no decoupling capacitor.
- **One interface between a part and the board.** A pin is declared once:
  its role, thresholds with hysteresis, reference and supply pins, clamps,
  input port, and whether it can source or sink. A part publishes one
  message, `Drive::{Thevenin, Current, Periodic}`, and is handed one,
  `Sense`: the node's voltage against the pin's reference, or none when
  nothing reaches it. Each receiver turns that voltage into a level itself.
- **Deterministic.** Instants are integer nanoseconds. In stepped mode a
  run's event log is identical across runs and processes, and golden
  traces hold it.

### Boards, models and the P2

- **`embsim-boards`** ships the Parallax P2-EC32MB, built from its vendor
  netlist, and the P2 package that any CPU core sits in. The package's
  START gate starts the core the datasheet's 3 ms after `RESN` releases
  with `VDD` in its window. Pads drive at their bank's supply with their
  `WRPIN` strength, and the crystal is the rate the board puts on `XI`.
- **`embsim-models`** adds the W25Q128JV SPI flash (a project can boot from
  a flash image with `image = "boot.bin"`), the SD card with a FAT16
  builder, the APS6404L PSRAM, and the regulators, gates, isolators,
  optocouplers, supervisor and oscillator the reference boards carry.
- **`embsim-p2-qemu`** runs the P2 on QEMU. It boots Parallax's own ROM
  off the module's flash over the nets, every edge at the guest's own
  nanosecond, and matches p2core state for state over 60 000 states.
- **`embsim-cpu-oracle`** reads and diffs ISS-against-silicon golden
  records.

### Projects and the `embsim` command

- **A project is a TOML file** that names the boards (a KiCad netlist, or
  a board a catalog ships), the model each part takes (`[[board.model]]`),
  the bench components, the wires (`[[wire]]`), the connectors that mate
  (`[[mate]]`), and the scenario. Each board is surveyed before it is
  built, and a kind is placed only on a part that is what the kind says.
  `requires-embsim = "0.2"` names the release a project is written for.
- **The `embsim` command** (`embsim-cli`):
  - `survey` lists a netlist's checklist;
  - `new` writes a starter project;
  - `check` builds the system with time held and says what is left;
  - `run` runs it in virtual time. `--for` sets how long, `--net` prints a
    net's state, `--pty` places a host serial port, and Ctrl-C ends the
    run with its summary. A part that fails — a P2 core whose program
    died — ends the run there, and the command exits non-zero;
  - `flash-image PROGRAM -o IMAGE` lays out a P2 program behind embsim's
    stage-1 loader as the boot flash the ROM boots, and a `w25q128jv` whose
    image a P2 would not boot says so at the run's first look;
  - `--version`, `check` and `run` say which release, git revision,
    compiler, target and profile the binary is.

  The command is also a library (`embsim_cli::run`, `main_with`,
  `shipped`, `runner_main`).
- **Bench components:** `host-serial` (a host's serial port as a PTY on
  the host's own rail) and `scripted-source` (a pin driven through timed
  steps).

### Extending embsim from a project

- **Catalog crates.** A project names Rust crates of its own in
  `[catalog] crates`. Each exports `register(&mut CatalogSet)`, which adds
  board kinds, part kinds, P2 core kinds and bench component kinds beside
  embsim's own. A name two catalogs both provide is refused where a
  project uses it, and the refusal names both catalogs.
- **The runner.** `embsim check` and `embsim run` build the project's
  crates and embsim into one binary, the runner, and hand the command line
  to it. Either the tool writes the runner beside the project (under
  `.embsim/`, with its lock kept as `embsim.lock` for you to commit), or the
  project owns one in its Cargo workspace (`[catalog] runner`), built
  `--locked`. The runner's embsim is the one the catalog crates depend on:
  a path, a git revision or a release. Cargo refuses two copies of embsim
  in one graph (`links = "embsim-core"`).
- `embsim new --catalog DIR` starts a catalog crate, `--own-runner` starts
  the runner crate beside it (with a `.gitignore` for its builds when it is
  a Cargo workspace of its own), and `--add-to PROJECT` names the crate in
  an existing project. The crate takes embsim from `--embsim PATH|URL@REF`
  when given; else from the tool's checkout when it sits in the project,
  or from embsim's repository at the tool's revision when a remote holds
  it, or, for a tool built from an unpushed commit or with uncommitted
  changes, from its checkout by path, saying why. `survey` and `new` take `--project FILE` to offer the
  project's own kinds. A command line the tool cannot parse still goes to
  the project's runner when the project names catalog crates, so an older
  `embsim` runs a newer project rather than refusing a flag it does not
  know.
- The structs a catalog fills in are `#[non_exhaustive]`, with
  constructors, so later releases can add fields without breaking catalog
  crates. Every sort of kind describes itself the same way (`KindInfo`).
- [`examples/custom-project`](examples/custom-project/README.md) is a
  complete worked example: a part model, a board, a P2 core and a bench
  instrument.

### QEMU as a separate install

- **QEMU is not linked into embsim.** Each P2 runs in a `qemu-system-p2` of
  its own. That program and embsim take turns in lockstep over a shared
  page, or over a socket pair with `EMBSIM_P2_QEMU_TRANSPORT=socket`. A
  board may carry several P2s, and the program exits when its node, or
  the process that started it, ends.
- `embsim qemu install` builds `qemu-system-p2` from QEMU v10.1.0 and the
  P2 target embsim carries, and installs it into
  `~/.embsim/qemu/<target identity>/` with QEMU's licence and the source
  it was built from. It needs git, a C compiler, ninja, pkg-config, glib
  and python3. `embsim qemu path` says which program a run would start
  and whether it fits. A project with `core = "qemu"` and no program
  installed is refused, and the error says how to install one.

### Releases and licences

- Each release attaches prebuilt `embsim` binaries for macOS (arm64 and
  x86_64) and Linux (x86_64, glibc 2.35 or newer), with SHA-256 checksums,
  and the P2 target's sources that `embsim qemu install` builds from. See
  the README's [Install](README.md#install).
- embsim's code is MIT in every crate. `embsim-boards` is
  `MIT AND CC-BY-SA-4.0`, because it compiles in a transcription of
  Parallax's CC BY-SA 4.0 P2-EC32MB schematic. `embsim-p2-qemu` is
  `MIT AND LGPL-2.1-or-later AND GPL-2.0-or-later`, because it embeds the
  P2 target's sources, which `embsim qemu install` builds from, in every
  binary. `qemu-system-p2` is a separate GPL-2.0 program that embsim runs
  and does not link.

### Fixed

- An actor parked on the virtual clock when the last time authority is
  released no longer sleeps forever.
- A serial PTY's path never deletes what it names:
  `embsim_core::serial_pty::Pty::new` replaces only a symlink and refuses
  a file or a directory, and drop removes the link only while it is still
  its own.

### Known issues

- Windows is not supported: the serial PTY and the QEMU channel use Unix
  APIs.
- No prebuilt `qemu-system-p2` yet: `embsim qemu install` builds it, so the
  P2 on QEMU needs a C toolchain.

## [0.1.0]

The first release: a software-in-the-loop framework that linked a
project's firmware C against Rust implementations of its HAL, with
emulated peripherals, device models and a virtual clock, extracted from
the MaD tensile tester.

[Unreleased]: https://github.com/RileyMcCarthy/embsim/compare/v0.4.0...HEAD
[0.4.0]: https://github.com/RileyMcCarthy/embsim/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/RileyMcCarthy/embsim/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/RileyMcCarthy/embsim/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/RileyMcCarthy/embsim/releases/tag/v0.1.0
