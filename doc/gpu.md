# Placement on the GPU

[日本語](gpu.ja.md)

The annealing placer can try the moves of LUT+FF pairs (LCs) on an NVIDIA GPU with CUDA. It is off by default and is
built only with the cargo feature `gpu`:

```sh
cargo build --release --features veryl-gowin/gpu
target/release/veryl-gowin build --gpu <dir>
target/release/veryl-gowin build --gpu --route 4 <dir>   # route only the 4 placements with the best estimate
```

`--gpu` is also accepted by `pnr`. Without the feature, `--gpu` stops with an error; the build without the feature has no
extra dependencies and gives the same results as before.

## Requirements

- An NVIDIA GPU and driver, and the CUDA 12 NVRTC library (`libnvrtc.so`). The libraries are opened at run time
  (cudarc's dynamic loading), so the CUDA toolkit is not needed to build. The kernel is compiled by NVRTC when the
  first seed starts.
- Only tried on a Tesla V100 (`sm_70`) with CUDA 12. CUDA 13 dropped Volta, so stay on CUDA 12 for that GPU.
- Devices up to 256 × 256 tiles.

## How it works

At each temperature the GPU tries the LC moves and the CPU does the rest: ALU chains, MUX2_LUT groups, SSRAM, DSP, LCs
with many connections, LCs inside a placement region, and the timing analysis. One GPU step has two kernels:

1. **propose**: each thread picks one move, computes its cost change on the current placement and decides whether to
   accept it. An accepted move marks the slices and nets it touches with its number.
2. **apply**: only the moves whose marks all survived are applied; the others are dropped. The cost change of a dropped
   move is not counted, and the same fraction of tries is treated as not made.

Moves in one step never share a slice (two LUTs; the FF control-signal rule is closed inside it), so the placement rules
always hold. Moves may share a net; the cost change used to accept them is then approximate, but the bounding boxes are
recomputed from the placement after each step.

The seeds placed in parallel (`--tries`) are put into one kernel launch by a dispatcher thread. Each seed's steps depend
only on that seed, so the result does not depend on which seeds share a launch: the same seed gives the same placement
whether it runs alone or with 31 others. The results differ from the CPU placer's, and may differ between GPU models
(the rounding of `expf`).

## Results

`pnr --tries 8` on the synthesized netlist of the Tang Console 60K USB 3.0 design (GW5AT-60B, pclk constrained to
125 MHz), 4 groups of 8 seeds (32 seeds). "P&R" is the time to place and route the 8 seeds of the first group.

| | pclk mean of 32 seeds | Seeds meeting 125 MHz | Seeds below 110 MHz | Best of each group (MHz) | P&R |
|---|---:|---:|---:|---|---:|
| CPU | 126.1 MHz | 24 | 2 | 131.3, 133.1, 133.1, 135.5 | 26.6 s |
| GPU | 124.7 MHz | 19 | 3 | 133.6, 133.1, 132.9, 133.8 | 21.1 s |

For one seed, placement takes 12.9 s on the CPU and 6.7 s with the GPU; routing takes 5.5 s either way. In an earlier
measurement with `build`, `--route 4` always routed the best placement of the group.

On a private SoC that nearly fills a GW2A-18C (17,000 LUTs), measured during development with `pnr` and its clock
constraints:

| | Time | CPU time | CPU clock |
|---|---:|---:|---:|
| CPU, 8 seeds, all routed | 124 s | 845 s | 43.78 MHz |
| GPU, 8 seeds, 4 routed | 68 s | 297 s | 45.42 MHz |

Other designs (default options, one build each):

| Design | Device | CPU: P&R, slowest clock | GPU: P&R, slowest clock |
|---|---|---|---|
| RISC-V CPU with trace link | GW2A-18C | 38.7 s, 37.72 MHz | 33.2 s, 36.51 MHz |
| RISC-V CPU | GW2A-18C | 40.3 s, 35.82 MHz | 67.6 s (placed twice, see below), 37.11 MHz |
| DisplayPort | GW5A-25A | 24.0 s, 179.08 MHz | 21.8 s, 179.66 MHz |

All met their constraints. The second GPU run of the RISC-V CPU was placed and routed twice because the IO logic reset
of the first result arrived too close to an FCLK edge; one round took 33.5 s against 39.7 s on the CPU.

In short: on large designs the GPU makes placement faster and lets more seeds be tried in the same time; it helps most
when placement, not routing, takes the time. The quality per seed is about the same, slightly better on some designs and
slightly worse on others. On small designs the CPU
is faster (sha256 on a GW2A-18C: GPU 10.9 s, CPU 7.3 s for 16 seeds).

## Environment variables for experiments

| Variable | Meaning |
|---|---|
| `GOWIN_PLACE_STATS` | Also print the GPU statistics: tries, conflicts, time in the GPU, transfers, and how seeds shared launches |
| `GOWIN_GPU_OPTS` | Tuning, e.g. `GOWIN_GPU_OPTS="max_prop=1024,loose=0"` |
| `GOWIN_GPU_KTIME` | Wait after each kernel and measure its time (slower) |
