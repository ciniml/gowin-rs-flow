# Architecture

[日本語](architecture.ja.md)

```text
Veryl sources
  │  veryl-analyzer (elaborated IR)
  ▼
gowin-front ──▶ WIR (word-level netlist)            ◀── gowin-sv (SystemVerilog, optional)
  │
  ▼
gowin-synth ──▶ Gowin cells (LUT1-4, MUX2_LUT5-8, ALU, DFF*, BSRAM, SSRAM, DSP, IO, IO logic, PLL)
  │
  ▼
gowin-place ──▶ packing and placement             ◀── gowin-chipdb (Apicula's database, read at run time)
  │
  ▼
gowin-route ──▶ routing
  │
  ├──▶ gowin-sta    static timing analysis (picks the best of several seeds)
  ▼
gowin-bitgen ──▶ .fs bitstream
```

The netlists between the stages can be written as Yosys JSON. A synthesized netlist can be placed and routed
with nextpnr-himbaechel, and a netlist placed and routed by nextpnr can be packed with `veryl-gowin pack`.
These exchange points are how each stage was checked against the existing open-source flow.

## Crates

| Crate | Role |
|---|---|
| `wir` | Word-level netlist: cells whose values are bundles of nets. Yosys JSON reader and writer |
| `gowin-front` | Lowers the elaborated IR of the Veryl analyzer to WIR: expressions, `always_ff`/`always_comb`, memories, instances, primitive wrappers |
| `gowin-sv` | SystemVerilog front end: preprocessor, parser, elaboration, and symbolic execution of the processes to WIR |
| `gowin-synth` | Synthesis: IO buffers, clock enables, memory mapping, multipliers and DSP registers, FF optimizations, ALU chains, AIG-based LUT mapping |
| `gowin-chipdb` | Reads Apicula's chip database and builds the routing graph, the BELs and the fuse tables |
| `gowin-place` | Packing (LUT+FF, ALU chains, wide multiplexers, SSRAM, BSRAM, DSP, IO and IO logic) and simulated-annealing placement |
| `gowin-route` | PathFinder routing, the global clock network and long wires |
| `gowin-sta` | Static timing analysis with Apicula's delay tables, per clock domain |
| `gowin-bitgen` | Fuses for each cell and wire, and the bitstream file |
| `veryl-gowin` | The command-line tool that ties the stages together |

## Synthesis

1. Insert IO buffers on the top-level ports.
2. Turn hold multiplexers in front of FFs into clock enables, and constant-select multiplexers into synchronous
   resets.
3. Map memories to BSRAM, SSRAM or FFs. Read-address and output registers are absorbed into BSRAM.
4. Map multiplications to DSP blocks and absorb the registers around them.
5. Remove FFs that never change, using an inductive proof over all candidate FFs together. Merge duplicate FFs.
6. Map adders, subtractors and comparators to ALU chains when that is smaller than LUTs.
7. Convert the remaining logic to an AIG and map it to LUT4 and MUX2_LUT5–8. The mapping uses cut enumeration
   with structural choices, area recovery, and a delay model that includes the ALU, SSRAM and DSP paths.
   When every clock constraint has slack, the mapping favors area.

## Place and route

- Placement is simulated annealing over packed units, with the cost being the half-perimeter wire length.
  The temperature schedule follows VPR. Designs of 3000 units or more first get a global placement (quadratic wire length
  with recursive bisection spreading, close to SimPL), are legalized onto the nearest free sites, and are then annealed
  from a low temperature over a small range. Without it, large designs ended up spread thinly over the whole chip.
- Routing is PathFinder over the routing graph built from Apicula's database. Clocks go on the global network.
  Some high-fanout nets go on long wires: on GW2A-18, nets that reach the resets of several IO logic blocks; on
  GW5AT-60B, up to 8 nets of fanout 64 or more whose farthest sink is much farther than the nearest free entry.
- Several seeds are placed and routed in parallel, and the result with the best timing is kept.
  If timing still fails, the drivers (LUTs and FFs) of nets with a fanout of 16 or more on paths with less than
  0.5 ns of slack are replicated, each copy taking a group of sinks that are close together in the placement, and
  the design is placed and routed again. The better of the two results is kept.

## Verification

| What | How |
|---|---|
| Front end | Formal equivalence against Yosys's own reading of the SystemVerilog that Veryl emits (`scripts/equiv_front.sh`) |
| SystemVerilog front end | Bounded model checking, register-by-register equivalence and random simulation against the netlist that Yosys (yosys-slang) reads from the same sources (`VERYL_GOWIN_SV=yosys`) |
| Synthesis | Equivalence and bounded model checking between the front-end netlist and the synthesized netlist (`scripts/equiv_synth.sh`, `scripts/bmc_synth.sh`) |
| Routing | `veryl-gowin check-route` checks every routed path against the routing model |
| Packing | `scripts/check_pack.py` checks the packing rules of the placed netlist |
| Bitstream | The bitstream is decoded with Apicula's `gowin_unpack` and proven equivalent to the synthesized netlist (`scripts/equiv_unpack.py`) |
| Bitstream generation | Byte-for-byte comparison with the output of Apicula's `gowin_pack` for the same routed netlist (`scripts/cmp_bitgen.sh`) |
| Timing | Arrival times compared with nextpnr's timing analysis (`scripts/cmp_sta.py`) |
| Hardware | The `*_hw` and `*_tp20k` examples run self-checks on Tang Nano 9K, Tang Nano 20K and Tang Primer 20K |
