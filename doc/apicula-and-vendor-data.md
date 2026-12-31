# Apicula and vendor data

[日本語](apicula-and-vendor-data.ja.md)

## What comes from Project Apicula

- **Chip databases, at run time.** `gowin-chipdb` reads `<family>.msgpack.xz` and `attrids.py` from the
  `apycula` package installed on your machine. The package is found through `APYCULA_DIR`, then
  `OSS_CAD_SUITE`, then `~/opt/oss-cad-suite*`, then the `python3` on `PATH`. The databases are not stored
  in this repository; the one exception is the auxiliary data file described below.
  The tool is tested with Apicula 0.36 (the development build in OSS CAD Suite 2026-11-21, and the PyPI release, which gives the same bitstreams
  for the examples). The database format
  is not a stable interface, so other versions may fail to load.
- **Code ported to Rust.** The bitstream generator is a port of the GW1N/GW2A parts of `gowin_pack.py` and
  `bslib.py`. The routing-graph rules, the delay rules and some packing rules follow nextpnr's Gowin
  architecture. [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md) lists the ported parts and reproduces the
  MIT (Apicula) and ISC (nextpnr) notices.
- **Reference tools for verification.** `gowin_unpack` and `gowin_pack` are used by the verification scripts.

## What this project added on its own

Some features needed knowledge that Apicula's database did not have, for example:

- the fuses of the FFs inside the IO blocks
- the long-wire network of GW2A-18 and GW5AT-60B (on GW5AT-60B: the entry points, the center crossbar, its enable fuses and the spine taps)
- the behavior of BSRAM byte enables and of DSP clock enables on real chips
- the timing of the reset into the IO logic

This knowledge was obtained only by:

- **Observing the output of the vendor tools**: building small designs with GOWIN EDA and comparing the
  resulting bitstreams (black-box fuzzing, the method of Project X-Ray, Project Trellis and Apicula's own
  fuzzers).
- **Measuring real chips**: reading back memory contents and signals over JTAG and UART.

This project does not decompile, disassemble or modify vendor software, does not decrypt the vendor's encrypted
files, and does not redistribute vendor software or data files. Findings are recorded as facts (fuse positions,
timing values) in the source comments.

## Auxiliary data

Apicula's database for GW5AT-60B has no HCLK or CLKDIV. This tool adds them from
`crates/gowin-chipdb/data/gw5at60b_hclk.json`, which is built into the program and merged into the database when
it is loaded. The file holds the HCLK switch boxes (their PIPs and fuse positions), the wires that join them to the
GCLK pins, the IO logic and the global clock, the CLKDIV sites and which HCLK each IO uses.

- The PIPs and fuse positions come from the HCLK table (wire table 48) of the vendor's `GW5AT-60B.fse`, the same
  file Apicula builds its databases from. The table has the same layout as GW5A-25A's, so the wires are named as
  in Apicula's GW5A-25A database.
- What the table does not give was measured from the vendor's bitstreams: for each of the 20 GCLK pins and each
  side, a small design (IDES4 with CLKDIV) went through the vendor tools, and the bitstreams were compared. The
  entry from the fabric (L2HCLK) was measured with FFs clocking four OSER4s on each side, and the bridges between
  HCLKs with 10 GCLK pins, each clocking an OSER4 on each of the other four sides.
- `scripts/gw5at60b_hclk.py` writes the file again from a GOWIN EDA installation (`--ide` or `GOWIN_IDE`) and
  Apicula. Its reader of the `.fse` file follows Apicula's `fse_parser`.

The SerDes blocks (`GTR12_QUADA`, `GTR12_UPARA`) are not in Apicula's database either. Where their ports meet the
fabric is in `crates/gowin-chipdb/data/gw5at60b_gtr.json`, built in and merged in the same way: for each port bit,
the tile and the wire it uses.

- It was measured with the vendor tools on plain test designs. In 10 designs every input bit is tied to 0 or 1
  following one bit of its number; in 20 more, each output bit is captured by an FF or not, in the same way (with
  the complement as a check). The vendor's routing was then decoded with Apicula's database and followed back from
  each wire to its driver. No vendor binary or encrypted IP was read.
- `scripts/gw5at60b_gtr.py` makes the test designs, runs them through GOWIN EDA and writes the file again.

`GW_JTAG` is not in Apicula's database for this chip either. `crates/gowin-chipdb/data/gw5at60b_jtag.json` holds
where its ports meet the fabric, the tile of its configuration bits, the wires from the JTAG pins to the fabric
and the IO bits Gowin EDA sets on those pins (two of them have no IO in Apicula's database).

- The wires come from the `JtagIns` / `JtagOuts` tables of the vendor's `.dat`, read with Apicula's `dat_parser`.
  The tiles and bits were measured on plain test designs as for the SerDes (outputs captured by FFs in binary-coded
  runs, and bitstreams compared with and without GW_JTAG and its pads).
- `scripts/gw5at60b_jtag.py` makes the test designs, runs them through GOWIN EDA and writes the file again.



- To use this tool you need Apicula, not GOWIN EDA. Apicula builds its databases from GOWIN EDA's data files;
  see Apicula's documentation for how it does so.
- If you run GOWIN EDA yourself, for example with the scripts in `scripts/hw_bsram_be/`, you are bound by its
  license agreement.
- GOWIN and the device names are trademarks of their owner. This project is not affiliated with or endorsed by
  GOWIN Semiconductor.
- This document is not legal advice.
