# Third-party notices

Parts of this project are ports of, or follow closely, code from the projects below.
Their copyright notices and permission notices are reproduced here as their licenses require.

本プロジェクトの一部は、下のプロジェクトのコードを移植したもの、またはそれに沿って書いたものです。
それぞれのライセンスの求めに従い、著作権表示と許諾表示をここに載せます。

## Project Apicula (MIT)

<https://github.com/YosysHQ/apicula> (ported from revision bd8c167, 2026-11-19)

Ported / derived parts (移植した部分):

- `crates/gowin-bitgen`: the GW1N / GW2A parts of `apycula/gowin_pack.py` (bitstream generation:
  BEL, IO, IOLOGIC, PLL, BSRAM, DSP fuses, unused-wire fuses, bitstream framing)
- `crates/gowin-chipdb`: reader for Apicula's chip database (`<device>.msgpack.xz`, `attrids.py`)
- `crates/gowin-bitgen/src/bitstream.rs`: `apycula/bslib.py` (`write_bitstream`)
- `crates/gowin-sta/src/delay.rs`: use of Apicula's timing tables
- `scripts/gw5at60b_hclk.py`: the `.fse` reader of `apycula/fse_parser.py` (`read_fse`), and the HCLK wire names and
  default PIPs of `apycula/chipdb.py` / `wirenames.py` for GW5A-25A
- `scripts/gw5at60b_jtag.py`: the `.dat` reader of `apycula/dat_parser.py` and the wire names of
  `apycula/wirenames.py` (used through Apicula)
- `scripts/gw5at60b_gtr.py`: the frame reading of `apycula/bslib.py` (used through Apicula), and the wires that
  span tiles as nextpnr's Gowin `create_nodes_with_empty_area` makes them

The chip databases themselves are **not** included in this repository. They are read at run time
from the user's own Apicula installation.

チップのデータベースはこのリポジトリに含めていません。実行時に、利用者がインストールした Apicula から読みます。

```text
MIT License

Copyright (c) 2019 Pepijn de Vos

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## nextpnr (ISC)

<https://github.com/YosysHQ/nextpnr> (ported from revision 15b77f5, 2026-11-20)

Ported / derived parts (移植した部分):

- `crates/gowin-chipdb/src/arch.rs`, `crates/gowin-sta/src/delay.rs`: the routing-graph and delay rules of
  `himbaechel/uarch/gowin/gowin_arch_gen.py`
- `crates/gowin-place/src/bsram.rs`: `himbaechel/uarch/gowin/pack_bsram.cc`
- `crates/gowin-place/src/dsp.rs`: `pack_dsp.cc` (MULT9X9 / MULT18X18)
- `crates/gowin-place/src/iologic.rs`: `pack_io.cc` (differential IO, IOLOGIC, CLKDIV)
- `crates/gowin-place/src/pack.rs`: `pack_luts.cc` (`pack_alus`), `gowin.cc` (`slice_valid`, `create_passthrough_luts`)
- the placed netlist format (`NEXTPNR_BEL`, the JSON written by `--write`) for interoperability

```text
Copyright (C) 2018-2020 Claire Xenia Wolf <claire@yosyshq.com>
Copyright (C) 2018-2020 gatecat <gatecat@ds0.me>
Copyright (C) 2018-2020 Dan Gisselquist <dan@symbioticeda.com>
Copyright (C) 2018-2020 Serge Bazanski <q3k@q3k.org>
Copyright (C) 2018-2020 Miodrag Milanovic <micko@yosyshq.com>
Copyright (C) 2018-2020 Eddie Hung <eddieh@ece.ubc.ca>

Permission to use, copy, modify, and/or distribute this software for any
purpose with or without fee is hereby granted, provided that the above
copyright notice and this permission notice appear in all copies.

THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
```

## Yosys (ISC)

<https://github.com/YosysHQ/yosys> (from the version in OSS CAD Suite 2026-11-21, revision 11d972c)

Ported / derived parts (移植した部分):

- `crates/veryl-gowin/src/gowin_prims_yosys.v`: the port and parameter declarations of the Gowin primitives, made by
  `scripts/yosys_prims.py` from `techlibs/gowin/cells_sim.v` and `cells_xtra_*.v` (no cell models)

```text
ISC License

Copyright (C) 2012 - 2026  Claire Xenia Wolf <claire@yosyshq.com>

Permission to use, copy, modify, and/or distribute this software for any
purpose with or without fee is hereby granted, provided that the above
copyright notice and this permission notice appear in all copies.

THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
```
