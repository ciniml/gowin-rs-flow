# gowin-rs-flow

[![CI](https://github.com/ciniml/gowin-rs-flow/actions/workflows/ci.yml/badge.svg)](https://github.com/ciniml/gowin-rs-flow/actions/workflows/ci.yml)

[日本語](README.ja.md)

An FPGA toolchain written in Rust that turns [Veryl](https://veryl-lang.org/) designs into bitstreams for
GOWIN FPGAs. Synthesis, packing, placement, routing, static timing analysis and bitstream generation all run
in Rust, with no vendor tools and no Yosys or nextpnr on the main path.

> **Status: experimental.** The flow runs real designs on real boards. For example, it builds a RV32IMAC SoC
> with a DDR3 controller and HDMI output for the Tang Primer 20K, and that SoC boots Linux. Expect rough edges,
> though: the command-line interface, the messages and the docs are still mostly in Japanese, and options change
> without notice.

## What it does

- **Front end.** Reads the elaborated IR of the Veryl analyzer directly, without going through SystemVerilog,
  and lowers it to a word-level netlist (WIR).
- **Synthesis.** Infers ALUs, DSP multipliers, BSRAM and SSRAM, does area- or delay-oriented LUT mapping and
  FF optimizations, and maps clock enables and set/reset.
- **Place and route.** Packing, simulated-annealing placement, PathFinder routing including the global clock
  network, and IO logic (OSER/IDES/IODELAY), PLL (rPLL), differential IO and JTAG.
- **Static timing analysis.** Delay models built from Apicula's timing tables. It reports fmax per clock.
- **Bitstream generation.** Writes `.fs` files that `openFPGALoader` can load.
- **SystemVerilog, optional.** Modules listed in `sv_sources` are read by the tool's own SystemVerilog front end
  and synthesized together with the Veryl design. A design written entirely in SystemVerilog can also be built, from a
  `gowin.toml` ([usage](doc/usage.md#systemverilog-projects)).

## Supported devices

| Family | Boards checked on hardware |
|---|---|
| GW1N-9C (GW1NR-9) | Tang Nano 9K |
| GW2A-18C (GW2A-18, GW2AR-18) | Tang Nano 20K, Tang Primer 20K |
| GW5A-25A | Tang Primer 25K (the DisplayPort design under "Synthesis examples") |
| GW1NS-4 | builds and passes equivalence checking, not yet tried on hardware (PLLVR is not supported yet) |

GW5A-25A (Tang Primer 25K) is in progress. On hardware, the DisplayPort design under "Synthesis examples" has been checked to work. `build` runs the whole flow for designs made of LUTs, FFs, ALUs, IO, BSRAM, PLLA (`gowin::PLLA`), the internal oscillator OSCA (`gowin::OSCA`), IO logic (ODDR/IDDR, OSER/IDES 4/8/10) and CLKDIV. The GW5A DSP blocks (`gowin::MULT12X12`, `gowin::MULTALU27X18`, `gowin::MULTADDALU12X12`, `gowin::MULT27X36`, with CASO → CASI operator chains and SOA → SIA shift chains of the A input) can be instantiated and placed, and `*` is inferred as MULT12X12, MULTALU27X18 or MULT27X36 (Yosys builds it from LUTs); the FFs around it go into the DSP registers, and `a * b + c`, accumulators and pre-adders (`(p + q) * z`) use MULTALU27X18 small `a * b + c * d` uses MULTADDALU12X12, and longer sums of products become MULTALU27X18 chains. The DB has no timing data for them either, so STA does not time paths through them. FFs next to pads go into the IO blocks as on the other families (`--no-io-ff` turns this off). GW5A has no GW_JTAG. The DB has no timing data for the GW5A IO logic, so STA does not time paths through it. The bitstream generator (`pack`) also handles netlists placed and routed by nextpnr-himbaechel, and writes the same bitstream as gowin_pack for LUTs, FFs, ALUs, IO, BSRAM (with initial values), DSP (MULT12X12, MULTADDALU12X12, MULTALU27X18), IO logic, CLKDIV, OSCA and PLLA.

GW5AT-60B (Tang Mega 60K, Tang Console 60K) has not been tried on hardware yet. `build` runs the whole flow for designs made of LUTs, FFs, ALUs, IO, BSRAM, SSRAM, PLLA, OSCA and DSP blocks, and writes the same bitstream as gowin_pack (for DSP blocks, as gowin_pack with the GW5A-25A DSP code it lacks for this chip). The DSP blocks were also checked against the vendor's bitstreams, with the same placement given to the vendor: their configuration bits matched on 9 designs. FFs next to pads are put into the IO blocks as on the other families; gowin_pack has no IO FFs for this chip, so they were checked against the vendor's bitstreams in the same way. The routing model follows nextpnr's for this chip, with wires that turn back at or jump over the empty area at the top left; it was checked against nodes built by nextpnr's procedure, since nextpnr has no chip database for it yet. Apicula's database has no HCLK or CLKDIV for this chip; this tool adds them from its own data file (see [doc/apicula-and-vendor-data.md](doc/apicula-and-vendor-data.md)), so CLKDIV and IO logic that needs HCLK (OSER/IDES 4/8/10) work too, and were checked against the vendor's bitstreams with each of the 20 GCLK pins as the fast clock. The fast clock must come from a GCLK pin on the same side as the IO logic; clocks from the fabric or from another side's HCLK are not supported yet. The SerDes hard block (`GTR12_QUADA` with `GTR12_UPARA`, instantiated from SystemVerilog) can be used too: where its ports meet the fabric was measured with the vendor tools and is kept in this tool's own data as the HCLK is, and the CSR file of the vendor's SerDes IP goes into the bitstream as the vendor writes it (see [doc/usage.md](doc/usage.md#serdes-gw5at-60b)). The connections of the quad's inputs were checked against the vendor's bitstream; the SerDes has not been run on hardware. `GW_JTAG` works on this chip too, from the same kind of data: its configuration and pad bits match the vendor's bitstream. Other families are not supported.

## Requirements

- Rust (stable, edition 2024)
- **Project Apicula** (the `apycula` Python package), for the chip databases. The databases are read at run time
  from your installation; this repository does not contain them. The tool looks in `APYCULA_DIR`, then
  `OSS_CAD_SUITE`, then `~/opt/oss-cad-suite*`, then the `python3` on `PATH`. It is tested with Apicula 0.36:
  the version shipped in OSS CAD Suite 2026-11-21, or `pip install apycula==0.36`.
- Optional:
  - **Yosys** (from OSS CAD Suite) for the verification scripts.
  - `openFPGALoader` to load bitstreams.

## Build and use

```sh
cargo build --release
target/release/veryl-gowin build examples/blink      # -> examples/blink/build/gowin/Top.fs
openFPGALoader -b tangnano9k examples/blink/build/gowin/Top.fs
```

Settings go in the `[metadata.gowin]` table of the project's `Veryl.toml`:

```toml
[metadata.gowin]
top = "Top"
device = "GW1NR-LV9QN88PC6/I5"
family = "GW1N-9C"
constraints = ["constraints/tangnano9k.cst", "constraints/tangnano9k.sdc"]
# sv_sources = ["ip/foo.v"]   # SystemVerilog IP
```

Gowin primitives (rPLL, BSRAM, OSER10, ...) are instantiated through the Veryl wrappers in `lib/gowin`.
Other subcommands:

| Subcommand | What it does |
|---|---|
| `front` | Lowers Veryl to a pre-synthesis netlist (Yosys JSON) |
| `synth` | Synthesizes to Gowin cells |
| `estimate` | Synthesizes and estimates size per module and the slowest paths, without place and route ([usage](doc/usage.md#estimating-without-place-and-route-estimate)) |
| `pnr` | Places and routes a synthesized netlist |
| `sta` | Runs timing analysis on a routed netlist |
| `pack` | Writes a bitstream from a routed netlist |
| `check-route` | Checks a routed netlist against the routing model |

`--help` on each subcommand lists its options.

## Synthesis examples

Results of `veryl-gowin build` with default options for some of the examples in `examples/`
(2026-12-22). LUT counts logic LUTs only: route-through LUTs in front of FFs and the LUTs that SSRAM uses are
excluded. The fmax figures are this tool's own timing analysis, and they change a little with the placement seed.

| Example | Device (board) | LUT | ALU | FF | BSRAM / DSP | fmax |
|---|---|---|---|---|---|---|
| `blink` | GW1NR-9 (Tang Nano 9K) | 45 | 0 | 30 | | 119.9 MHz |
| `hdmi_hw`: 1280x720 color bars over HDMI (OSER10, ELVDS) | GW1NR-9 (Tang Nano 9K) | 391 | 46 | 191 | | pclk 121.8 MHz |
| `mem2r_hw`: memory with two read ports (BSRAM duplication) | GW1NR-9 (Tang Nano 9K) | 294 | 26 | 272 | SDPB 3 | 103.2 MHz |
| `padd_hw`: DSP pre-adders | GW1NR-9 (Tang Nano 9K) | 427 | 84 | 322 | MULT18X18 3, MULT9X9 2 | 91.5 MHz |
| `mul36_hw`: 36-bit DSP multipliers | GW1NR-9 (Tang Nano 9K) | 462 | 26 | 322 | MULT36X36 2, MULTALU36X18 4 | 95.5 MHz |
| `sha256_tp20k`: one SHA-256 round per cycle | GW2A-18 (Tang Primer 20K) | 2323 | 646 | 1845 | | 101.2 MHz |

Two larger designs from other repositories, built from local copies (2026-12-22). Both builds were proven
equivalent to their synthesized netlists with `scripts/equiv_unpack.py`:

| Design | Device (board) | LUT | ALU | FF | BSRAM / DSP / SSRAM | fmax |
|---|---|---|---|---|---|---|
| [cpu_riscv_veryl](https://github.com/ciniml/cpu_riscv_veryl): RV32IMAC CPU and SoC with DDR3, microSD and Ethernet | GW2A-18 (Tang Primer 20K) | 15525 | 1220 | 8566 | SDPB 27, SDPX9B 3, MULT36X36 1, SSRAM 48 | CPU clock 35.4 MHz |
| [ethernet_hub75](https://github.com/ciniml/fpga_samples/tree/main/eda/ethernet_hub75): UDP frames over RMII Ethernet to HUB75 LED panels | GW2A-18 (Tang Primer 20K) | 3118 | 314 | 1556 | SDPB 44, SSRAM 34 | sys_clk 87.5 MHz, rx_clk 122.0 MHz |

The CPU boots OpenSBI and Linux 5.15 to the login prompt on the board. For this tool, its top level was
rewritten in Veryl (the original is SystemVerilog). ethernet_hub75 has not been run on hardware yet.

A GW5A-25A design built entirely from SystemVerilog (`gowin.toml`) (2026-12-28):

| Design | Device (board) | LUT | ALU | FF | BSRAM / DSP | fmax |
|---|---|---|---|---|---|---|
| [display_port_typec](https://github.com/ciniml/fpga_samples/tree/main/eda/display_port_typec) (`BOARD=pmod_dp`): test pattern to a Pmod DisplayPort board over 4 lanes (OSER10), with AUX and HPD run by a FemtoRV | GW5A-25A (Tang Primer 25K) | 9549 | 718 | 4551 | SDPB 18, pROM 1, MULT27X36 2 | clock_byte 172.1 MHz (constraint 162 MHz) |

On the board the CPU boots, 4-lane link training passes, and the main link's bit error rate is at the level of
the vendor-built bitstream (0 to 0.6 errors/s per lane).

## Verification

Each stage is checked against an independent reference:

- **Synthesis.** Formal equivalence and bounded model checking against the front end's netlist with Yosys
  (`scripts/equiv_front.sh`, `scripts/equiv_synth.sh`, `scripts/bmc_synth.sh`).
- **Whole flow.** The bitstream is decoded with Apicula's `gowin_unpack` and proven equivalent to the
  synthesized netlist (`scripts/equiv_unpack.py`).
- **Timing.** Compared with nextpnr's timing analysis (`scripts/cmp_sta.py`).
- **Hardware.** The examples in `examples/` are checked on real boards.

The scripts in `scripts/hw_bsram_be/` run GOWIN EDA to observe its output while studying the bitstream
format. They need a GOWIN EDA installation of your own, and they are not
needed to use the tool.

## Documentation

- [Usage](doc/usage.md): project settings, constraints, primitives, inference, options
- [Architecture](doc/architecture.md): the stages, the crates and how each stage is verified
- [Apicula and vendor data](doc/apicula-and-vendor-data.md): what comes from Apicula and how the rest was studied
- [GPU placement](doc/gpu.md): placing on an NVIDIA GPU (optional build feature)

## Relationship to other projects

- **[Project Apicula](https://github.com/YosysHQ/apicula).** This toolchain depends on Apicula's chip
  databases, which are read at run time. The bitstream generator is a Rust port of the GW1N/GW2A parts of
  Apicula's `gowin_pack.py`.
- **[nextpnr](https://github.com/YosysHQ/nextpnr).** The routing-graph rules, the delay rules and some packing
  rules follow nextpnr's Gowin architecture.

See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for their licenses and the list of ported parts.

On vendor data:

- This repository does not contain GOWIN's software, its data files or chip databases derived from them.
- The documentation records how the bitstream format and the timing were studied. That work observed the
  output of the official tools (black-box fuzzing); it did not decompile vendor binaries.

This project is not affiliated with or endorsed by GOWIN Semiconductor.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option. Parts derived from other projects keep their original notices; see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
