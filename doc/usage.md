# Usage

[日本語](usage.ja.md)

## Project settings

`veryl-gowin` reads an ordinary Veryl project. Its own settings go in the `[metadata.gowin]` table of
`Veryl.toml`:

```toml
[metadata.gowin]
top = "Top"                                   # top module
device = "GW2A-LV18PG256C8/I7"                # part number (package and speed grade)
family = "GW2A-18C"                           # Apicula's family name
constraints = ["constraints/pins.cst", "constraints/timing.sdc"]
sv_sources = ["ip/crc8.v"]                    # optional: SystemVerilog IP
gpio_pins = ["SSPI", "READY", "DONE"]         # optional: dual-purpose pins used as ordinary IO
serdes_csr = "ip/serdes.csr"                  # optional: CSR file of the SerDes (GW5AT-60B; see SerDes below)
bsram_collision = "forward"                   # optional: exact read-before-write on SDPB (see Memories below)
```

To use the Gowin primitives, add the wrapper library as a dependency:

```toml
[dependencies]
gowin = { path = "<path to this repository>/lib/gowin" }
```

### SystemVerilog projects

A design written in SystemVerilog (or Verilog) needs no Veryl project. Put a `gowin.toml` in the project directory,
with the same keys at the top level and no `Veryl.toml` next to it, and list every source file in `sv_sources`:

```toml
top = "top"
device = "GW1NR-LV9QN88PC6/I5"
family = "GW1N-9C"
sv_sources = ["rtl/top.sv", "rtl/uart.sv"]
constraints = ["top.cst", "top.sdc"]
```

`build`, `synth`, `front` and `estimate` then read the sources with the tool's own SystemVerilog front end (no Yosys
is needed). The word-level netlist goes through the same synthesis as a Veryl design, so ALUs, DSPs, BSRAM and SSRAM
are inferred in the same way. An array becomes a memory when it is always used one element at a time, and is written
with nonblocking assignments at a variable address in a clocked `always`, or only initialized and read at a variable
address (a ROM). Other arrays, such as a shift register written as an array or an array that a reset clears, are
flip-flops. All files are one compilation unit: a macro defined in one file is visible in the files after it. As in
Gowin EDA, the macro `SYNTHESIS` is not defined, and an identifier may be used before its declaration. Relative
`$readmemh` paths are looked up in the project directory, then next to the source files. `estimate --sv <file>`
(repeatable) does the same without any project file.

The front end reads the synthesizable part of the language: parameters (also `parameter type`), `generate`, packages,
interfaces (modport directions are not checked), packed and unpacked structs, unions and arrays, enums, functions and
tasks (also recursive ones), assignment patterns, streaming operators, `let`, `iff` on a clock edge, loops,
`defparam`, and `initial` for the initial values. Classes and events inside a procedure are errors. Delays,
assertions, `$display` and code between `// synthesis translate_off` and `translate_on` are ignored.

Setting the environment variable `VERYL_GOWIN_SV=yosys` reads the sources with Yosys instead (yosys-slang if it is
available, otherwise `read_verilog -sv`). It is there to compare the two front ends, and is never chosen automatically.

Gowin primitives (rPLL, OSER10, IOBUF, the DSP blocks and so on) can be instantiated directly, with the parameters
and ports of the `lib/gowin` wrappers and of Yosys's Gowin cell library (its declarations are built into the tool). The wrappers themselves also work, as the
SystemVerilog that `veryl build` writes for them.

On the examples, the SystemVerilog that `veryl build` writes was checked to be equivalent to the netlist from the
Veryl front end, and its synthesized size was within a few percent of it in most cases. Not supported: latches,
flip-flops with both an asynchronous set and an asynchronous reset, asynchronous loads of a non-constant value, and
`**` with a non-constant exponent (except when the base is a power of two).

## Constraints

- **CST**: `IO_LOC` (pin) and `IO_PORT` (IO standard, pull mode, drive strength, and so on). A statement can end
  with `;` or with the end of the line. Other statements produce a warning and are skipped.
- **External reference voltage** (GW5A, CST): `USE_VREF_DRIVER vref_b1 E5;` makes pin E5 bring in a reference
  voltage named `vref_b1`, and `IO_PORT "x" IO_TYPE=SSTL33_I VREF=vref_b1;` makes an SSTL/HSTL input compare against
  it (as in Gowin EDA). Checked against Gowin EDA 1.9.12 bitstreams on GW5AT-60B.
- **Embedded SDRAM** (GW1NR-9 with SDRAM, such as GW1NR-LV9QN88C6/I5; not the PSRAM QN88P): as in Gowin EDA, top
  ports named `O_sdram_clk`, `O_sdram_cke`, `O_sdram_cs_n`, `O_sdram_ras_n`, `O_sdram_cas_n`, `O_sdram_wen_n`,
  `O_sdram_dqm[1:0]`, `O_sdram_addr[11:0]`, `O_sdram_ba[1:0]` and `IO_sdram_dq[15:0]` go to the SDRAM's IOs without
  `IO_LOC` (they are not package pins), with IO_TYPE LVCMOS33 unless `IO_PORT` says otherwise. The IO locations are
  from Apicula's `doc/sdram.md`. Bank 2 (the SDRAM's DQ side) is fixed at 3.3 V, as in Gowin EDA (CT1136), so
  other IOs in bank 2 must be 3.3 V standards.
- **Placement regions** (CST): `GROUP g = { "*u_trace_tx/u_*" };` with `GRP_LOC g R[2:18]C[40:55];` keeps the
  matching logic (LUTs, FFs, ALUs, MUX2_LUTs, SSRAM) inside the rectangles (several allowed). `exclusive` after the
  rectangles keeps other logic out. Patterns use `*`; `/` and `.` both separate hierarchy levels. Synthesis drops
  the names of logic cells, so a cell matches by its own name (primitives) or the name of the signal it drives
  (FF outputs are named registers). An unnamed cell joins a region when all the cells it drives are in it. BSRAM
  matching a region takes BSRAM sites inside it (unlike Gowin EDA, which rejects BSRAM in a GRP_LOC), and other
  BSRAM stays out of exclusive regions. DSP and IO are not constrained. An ALU chain longer than the region is wide may overhang it if it spans the
  region's whole row.
- **PLL sites** (CST): `INS_LOC "u_pll" R10C56;` puts the rPLL instance `u_pll` (`*` allowed) at the PLL site of
  that tile. Without it, PLLs take the free sites in order. On GW2A-18C, Apicula's DB marks the two top sites
  (R10C1, R10C56) unusable, so they are used only through `INS_LOC`; Gowin EDA does place PLLs there.
  On GW5AT-60B the vendor names `PLL_T[0]`…`PLL_R[1]` are accepted for PLLA too. Apicula has three of its eight
  PLLA sites; the other five come from this tool's data (`scripts/gw5at60b_pll.py`) and are used after those three.
- **SDC**: `create_clock` is read (`-period`, `-name`, `-waveform` with a 50% duty cycle (a rise offset is ignored with a warning), `[get_ports …]`
  and `[get_nets …]`, where `/` separates hierarchy levels as in Gowin EDA). The outputs of PLLs, CLKDIV, CLKDIV2
  and DCS get their periods from the input clock and the parameters. `create_generated_clock` (`-source`,
  `-multiply_by`, `-divide_by`, `-invert`; `[get_pins {inst/sub/CLKOUT0}]`, `[get_ports …]` or `[get_nets …]`)
  sets the ratio and names the clock.
- **Paths between related clocks** are checked as Gowin EDA does. Two clocks are related when both come from the same
  `create_clock` clock through PLLs, CLKDIV/CLKDIV2 or a one-input LUT (a buffer or an inverter). Such a path must
  meet the smallest interval between a launch edge and the next capture edge (for 27 MHz → 74.25 MHz, 37.037 / 11 =
  3.367 ns). The PLL output clock arrives a fixed delay after its input clock, measured from Gowin EDA's reports:
  0.20 ns on GW1N, 1.54 ns on GW2A, 1.33 ns on GW5A-25A and 2.91 ns on GW5AT-60B. Paths are not checked when the
  edges cannot be placed: PLL outputs with a phase shift or a duty-cycle change, CLKDIV by 3.5, DCS outputs, and
  clocks whose source has no `create_clock`. `set_clock_groups` (`-asynchronous` or `-exclusive`) separates the
  clocks of different groups; a clock in no group stays related to its source, and a command with a single group
  separates that group from every other clock. Groups use the names from `create_clock` and
  `create_generated_clock`, net names, and Gowin EDA's automatic names for PLL outputs
  (`u_pll/PLLA_inst/CLKOUT0.default_gen_clk`). `set_false_path -from [get_clocks …] -to [get_clocks …]` (either side
  may be left out) removes the paths between those clocks. Paths between unrelated clocks are listed but not checked.
  Crossings that are synchronized on purpose need `set_clock_groups`, as they do in Gowin EDA, except in Veryl designs:
  there, clocks of different Veryl clock domains (`'a`, `'b`, …) are never checked against each other, because Veryl
  only accepts a crossing between domains inside `unsafe (cdc)`. Domains are followed through the hierarchy by the
  clock ports of each instance. To have a crossing checked (say, a PLL output that runs in step with its input),
  declare both clocks in the same domain. The build prints the domains it found.
- **Other SDC**: `set_false_path -from [get_pins {…/Q}]` (or `get_cells`, `get_regs`) removes the paths that start
  at the matching flip-flops from STA and from timing-driven placement and routing. The pattern uses Gowin EDA's names
  (`/` between levels, `*` allowed, an `_s<n>` suffix on a register name, `/Q` at the end); it is matched against all
  net names of the synthesized netlist. With flip-flops on both sides (`-from […] -to […]`), only the paths from the
  `-from` flip-flops to the `-to` flip-flops are removed. `report_*` commands are skipped. Other commands
  (`set_false_path` with only `-to` flip-flops or with `-through`, `set_max_delay`, and so on) produce a warning and
  are ignored.
- **`set_multicycle_path`** (`-setup`, `-hold`, `-start`, `-end`) applies to a pair of clocks (`-from` and/or
  `-to` with `[get_clocks …]`, or neither for all paths), or to the flip-flops on one side (`-from` or `-to` with
  `[get_pins …]`, `[get_cells …]`, `[get_regs …]` or a bare name, matched as for `set_false_path`; the other side
  left out), or to the paths between flip-flops on both sides. As in standard SDC, `-setup N` checks setup N − 1
  periods of the capture clock later (of the launch clock with `-start`) and moves the hold check along with it, so
  it is usually paired with `-hold N−1`. With `-from` on flip-flops, the period is that of the launching clock. The
  reported maximum frequency divides the path delay by the multiplier. `-through` and commands that mix flip-flops and clocks are not supported. Placement does not read
  multicycle constraints.

The clock constraints also steer synthesis. When every clock has enough slack, synthesis favors area;
otherwise it favors speed (see `--area` and `--speed` below).

## Primitives

Instantiate the Veryl wrappers in `lib/gowin` (`gowin::rPLL`, `gowin::OSER10`, ...). The wrappers have empty
bodies, and the tool turns them into Gowin cells.

| Group | Primitives |
|---|---|
| Clock | `rPLL`, `PLLA` (GW5A; dynamic phase shift with `DYN_DPA_EN`, other dynamic settings not supported), `OSCA` (GW5A; OSCOUT = 210 MHz / FREQ_DIV, and STA uses that period), `CLKDIV`, `CLKDIV2` (GW5AT-60B), `DCS` (GW1N; a logical DCS becomes one hardware DCS for each quadrant whose spine the clock uses), `DHCE` (`CEN` tied to 0: it becomes a wire; `CEN` from a signal: GW5AT-60B only, for clocks that go to IO logic FCLK or CLKDIV; a logical DHCE becomes one hardware DHCE on each HCLK the clock uses, and the clock is kept on that HCLK line. IO logic whose FCLK goes through a DHCE with a signal `CEN` is taken to leave reset while FCLK is stopped, so the reset arrival is not checked against the FCLK period; the spread of `CEN` arrivals over several DHCEs is reported instead) |
| IO logic | `OSER4`, `OSER8`, `OSER10`, `ODDR`, `IDES4`, `IDES8`, `IDES10`, `IDDR`, `IODELAY` (input or output, static delay on GW1N/GW2A/GW5AT-60B, plus the dynamic DLYSTEP delay on GW5AT-60B; an input delay must feed an IDES/IDDR) |
| Differential IO | `ELVDS_OBUF`, `TLVDS_OBUF`, `ELVDS_IBUF`, `TLVDS_IBUF`, `ELVDS_IOBUF`, `TLVDS_IOBUF` (`IO` and `IOB` connected straight to top-level inout ports) |
| Memory | `SDPB`, `pROM` (inferred memories need no wrapper; see below) |
| DSP | `MULTALU18X18`, `MULTADDALU18X18` (multiplications are inferred); GW5A: `MULT12X12`, `MULTALU27X18`, `MULTADDALU12X12`, `MULT27X36` (operator chains CASO → CASI, and MULTALU27X18 shift chains of the A input SOA → SIA, are placed in adjacent DSP tiles; multiplications are inferred) |
| JTAG | `GW_JTAG`, `JtagDr` (a data register reachable through the user JTAG instructions) |

### SerDes (GW5AT-60B)

The SerDes quad is used through `GTR12_QUADA` and `GTR12_UPARA`, the same primitives as in Gowin EDA, instantiated
from SystemVerilog (a SystemVerilog project, or `sv_sources` with a Veryl wrapper as in `examples/sv_ip`; there is
no Veryl wrapper for them, since Veryl would need every one of their several hundred ports connected).

- Connect them as Gowin EDA requires: `FABRIC_CM_LIFE_CLK_O` of the quad drives its `CK_AHB_I` and `UPAR_CLK` of
  `GTR12_UPARA`, and `AHB_RSTN` / `AHB_RSTN_O` and `TEST_DEC_EN` / `QUAD_CFG_TEST_DEC_EN` are joined. These two pairs
  are wired inside the chip and are not routed. Unconnected inputs are tied to 0, as Gowin EDA does.
- The quad's static configuration is the CSR file that Gowin EDA's SerDes IP writes (`serdes.csr`, lines
  `upar_write_driver(address,value)`). Give it as `serdes_csr`; the writes go into the bitstream in the same form
  and place as Gowin EDA puts them. Without it the bitstream has no CSR writes, and the design can write the
  registers itself through `GTR12_UPARA`.
- Not supported: `GTR12_PMACA` and the other GTR12 variants; driving `CLK_VIQ_I`, `QUAD_PCIE_CLK`, `PCIE_DIV2_REG`,
  `PCIE_DIV4_REG` or `PMAC_LN_RSTN` from logic (they can only be tied to a constant); and using the outputs
  `AHB_CLK_O`, `CKP_MIPI_*` and `CKN_MIPI_*` (they may be connected to wires that go nowhere, as in Gowin EDA's IP).
  The lane and reference clock pins (`LN0_RXP_I`, `LN0_TXP_O`, `REFCLKP0_I`, ...) are the dedicated pads: leave them
  unconnected or tie the inputs to 0, as Gowin EDA's IP does. Gowin EDA's encrypted SerDes IP (such as its UPAR arbiter) cannot be used.

### GW_JTAG (GW5AT-60B)

`GW_JTAG` can be instantiated with Gowin EDA's ports (SystemVerilog, with `tck_pad_i`, `tms_pad_i`, `tdi_pad_i` and
`tdo_pad_o`) or with the ports of the `lib/gowin` wrapper (no pad ports).

- The pad ports go to the dedicated JTAG pins; they may be connected to top-level ports directly or through
  IBUF / OBUF, which are then removed (the pins need no `IO_LOC`). When they are connected, the pins' IO is set as
  Gowin EDA sets it. Logic that also reads the TCK, TMS or TDI pad gets it from the pin's own wire to the fabric.
- `pause_dr_o` has no wire to the fabric (Gowin EDA does not route it either); logic connected to it reads 1, with a
  warning.
- `tck_o` is routed on ordinary wires; Gowin EDA takes it onto the global clocks through a path that is not in
  Apicula's database.

## What is inferred

- **Arithmetic**: adders, subtractors and comparators become ALU chains when that is smaller or faster than
  LUTs.
- **Multipliers**: `*` becomes MULT9X9, MULT18X18 or MULT36X36, including pre-adders and registers when the
  design allows. On GW5A it becomes MULT12X12 or MULTALU27X18 (wider products are split into 26 x 17 bit
  pieces and added in ALUs), taking FFs before and after into AREG/BREG/DREG and PREG/OREG. `(p ± q) * z` with
  p and q up to 26 bits signed and z up to 18 bits signed uses the pre-adder. A sum with one product that fits
  MULTALU27X18 (`a * b ± c`, `acc += a * b`, also with a clear) uses its C input and accumulator. A sum of exactly
  two products that fit 12 x 12 bits signed (`a * b ± c * d`, also accumulated) uses MULTADDALU12X12. Other sums
  of two or more products that fit MULTALU27X18 become a chain of MULTALU27X18 (CASO → CASI, placed in adjacent DSP
  tiles; the accumulator is in the last one). A product that fits 27 x 36 bits signed and would otherwise need two
  or more tiles becomes MULT27X36 (two adjacent tiles).
- **Memories**: arrays written in `always_ff` become BSRAM (SP, SDPB; read-address and output registers are
  absorbed), SSRAM (RAM16SDP4) or FFs, depending on size and read style. Memories up to 512 bits prefer SSRAM.
  Devices without SSRAM tiles (GW1NS-4) use FFs instead.
  A simple dual-port BSRAM (SDPB) whose read and write share a clock gives undefined data when the same address is
  read and written in one cycle (UG285). By default, as in Gowin EDA, nothing is added for this, so a read that should
  return the old value is undefined then. With `bsram_collision = "forward"` the write is delayed one clock and its
  value forwarded on a match, as Yosys does (about 2 FFs per data bit). A read that returns the newly written value is
  always forwarded.
- **Constant tables**: initialized read-only arrays become pROM or logic.
- Memories with more read ports than the block has are duplicated.
- **Reset**: inside `always_ff`, a variable (or bits of it) that `if_reset` does not assign keeps its value
  during reset, as in SystemVerilog. It becomes an FF without a reset that is held while the reset is active.

## Command-line options of `build`

| Option | Meaning |
|---|---|
| `--top <name>` | Override the top module |
| `-o <file>` | Output file (default `<dir>/build/gowin/<top>.fs`) |
| `--tries <n>` | Place and route with `n` seeds in parallel and keep the best timing (default 8) |
| `--route <n>` | Of the placed seeds, route only the `n` with the best estimated timing (default: all). If none gives a usable result, the next `n` are routed |
| `--seed <n>` | First seed |
| `--gpu` | Try the LC moves of placement on an NVIDIA GPU (needs a build with the feature `gpu`; see [GPU placement](gpu.md)) |
| `--fast` | Search less during placement (about 10–20% faster on large designs, fmax 1–2% lower on average) |
| `--area` | Favor fewer LUTs over speed |
| `--speed` | Favor speed even when the clock constraints have slack |
| `--no-io-ff` | Do not move FFs next to pads into the IO blocks |
| `--no-replicate` | When timing still fails, do not replicate the drivers of high-fanout nets on failing paths and place and route again. The placement after replication starts from the previous placement (copies go to the centroid of what they drive) with a short, low-temperature anneal. If that is not better than before replication, or still fails timing while the first place and route took 120 s or less, the design is also placed from scratch and the better result is kept |

The other subcommands (`front`, `synth`, `pnr`, `sta`, `pack`, `check-route`) run single stages; see `--help`.

## Estimating without place and route (`estimate`)

`veryl-gowin estimate [dir]` synthesizes the project as `build` does and prints, within seconds to tens of seconds:

- the cells (LUT, MUX2, ALU, FF, SSRAM, BSRAM, DSP) of the whole design and of each module instance (including its
  submodules),
- the fmax of each clock and the slowest paths, with their LUT levels and the start and end signals,
- the path with the most LUT levels.

No pins are assigned, so any module can be the top (`--top`); its ports are then left unconstrained. The device only
needs to be in Apicula's database.

| Option | Meaning |
|---|---|
| `--top <name>` | Module to synthesize |
| `--sv <file>` | Read these SystemVerilog files (repeatable) instead of the project in `dir` ([SystemVerilog projects](#systemverilog-projects)) |
| `-d <family>`, `--device <part>` | Device and part number (speed grade) instead of `[metadata.gowin]` |
| `--mhz <f>` | Frequency of the clocks that the SDC does not constrain; synthesis also targets it |
| `--paths <n>` | Number of slow paths to list (default 10; one per end signal) |
| `--area`, `--speed` | As for `build` |
| `-o <file>` | Also write the synthesized netlist |

The sizes are those of `build`. The per-module split is an estimate: synthesized cells keep no hierarchy, so a cell
goes to the module of the signal it drives, and unnamed logic goes to the common parent of the modules that use it.
The timing uses the same analysis as after routing, with wire delays from the fanout fitted to routed examples
(an input of a LUT is taken at the fastest pin, as routing puts critical signals there). Over 61 routed designs on
GW1N-9C, GW2A-18C and GW5A-25A the estimated fmax was 0.98 times the routed one in the median, and within −20% to
+25% for 49 of them; very small designs come out slower (down to 0.6 times), and GW1N designs with many DSPs or wide
multiplexers faster (up to 1.7 times), because their wires get longer in placement.

## Environment variables

| Variable | Meaning |
|---|---|
| `APYCULA_DIR` | Directory of the installed `apycula` package |
| `OSS_CAD_SUITE` | OSS CAD Suite directory (used to find Apicula, and Yosys for `VERYL_GOWIN_SV=yosys`) |
| `YOSYS` | Yosys executable (only for `VERYL_GOWIN_SV=yosys`) |
| `VERYL_GOWIN_SV` | `yosys` reads SystemVerilog with Yosys instead of the built-in front end, for comparison |
| `GOWIN_LOG` | Print informational messages (any value; `debug` also prints debug messages) |
| `GOWIN_ROUTE_DUMP` | When routing gives up on congestion, print the contested nodes and the nets that use them (any value) |
| `GOWIN_SYNTH_OPTS`, `GOWIN_PLACE_OPTS`, `GOWIN_ROUTE_OPTS` | Tuning knobs for experiments, e.g. `GOWIN_SYNTH_OPTS="ssram=0,dsp=0"` |

## Known limitations

- GW5A-25A PLLA clock input: when CLKIN comes straight from a pin that is a dedicated PLL input (pin functions `xPLLn_T_INm` and `LPLL1_C_IN1`, plus IOB12A, the true side of that pair), a PLLA without `INS_LOC` is placed at that PLL and takes the dedicated input, as the vendor tools do. The table was measured with vendor builds, one per pin. Otherwise the clock goes through the global network. Other PLLAs without `INS_LOC` take the free PLLs in the middle columns (top, then bottom) before the corner ones: on the Primer 25K DisplayPort design, the serial-clock PLL worked at R1C46 but lost the link at R1C1 and R1C92.
- Families: GW1N-9C, GW2A-18/18C and GW1NS-4, and no PLLVR (GW1NS-4). GW5A-25A: `build` for LUTs, FFs, ALUs, IO, BSRAM, PLLA, OSCA, IO logic and CLKDIV, and DSP blocks (instantiated, or inferred from `*` only), with FFs next to pads put into the IO blocks as on the other families (GW5A has no GW_JTAG), and STA does not time the IO logic or DSP (no data in the DB); `pack` also takes a netlist routed by nextpnr. Its input-only banks get the BANK_VCCIO of their IO standard as on the other families, where gowin_pack uses 1.2 V. GW5AT-60B: `build` for LUTs, FFs, ALUs, IO, BSRAM, SSRAM, PLLA, OSCA and DSP blocks (as on GW5A-25A; Apicula's database lists no DSP tile type for it, so the tiles with DSP BELs are used) and FFs in the IO blocks; CLKDIV, CLKDIV2 and IO logic that needs HCLK, from this tool's own HCLK data (Apicula's database has none for it), with the fast clock from a GCLK pin on the same side, from a GCLK pin on another side through the bridges between HCLKs (two one-way chains, HCLK 0 → 3 → 4 → 1 → 2 and 2 → 1 → 4 → 3 → 0), or from a PLL or the fabric through the global network or general routing into the HCLK entry (L2HCLK) (pins J16, L6 and M17 take plain IO only: Apicula's database has no IO logic pins for them); the SerDes quad (`GTR12_QUADA`, `GTR12_UPARA`) and `GW_JTAG` from this tool's own data, untested on hardware; the input-only banks are handled as on GW5A-25A.
- SDC: `create_clock`, `create_generated_clock`, `set_clock_groups`, part of `set_false_path` and of `set_multicycle_path`; no `set_max_delay`, input or output delays. Timing-driven placement and routing also work on paths between related clocks (their criticality is the needed time over the edge interval).
