# Apicula and vendor data

[日本語](apicula-and-vendor-data.ja.md)

## What comes from Project Apicula

- **Chip databases, at run time.** `gowin-chipdb` reads `<family>.msgpack.xz` and `attrids.py` from the
  `apycula` package installed on your machine. The package is found through `APYCULA_DIR`, then
  `OSS_CAD_SUITE`, then `~/opt/oss-cad-suite*`, then the `python3` on `PATH`. Nothing derived from these
  databases is stored in this repository.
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
- the long-wire network of GW2A-18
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

## Notes for users

- To use this tool you need Apicula, not GOWIN EDA. Apicula builds its databases from GOWIN EDA's data files;
  see Apicula's documentation for how it does so.
- If you run GOWIN EDA yourself, for example with the scripts in `scripts/hw_bsram_be/`, you are bound by its
  license agreement.
- GOWIN and the device names are trademarks of their owner. This project is not affiliated with or endorsed by
  GOWIN Semiconductor.
- This document is not legal advice.
