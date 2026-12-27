#!/usr/bin/env python3
"""Make the port/parameter declarations of the Gowin primitives for the SV front end from Yosys' cell libraries.

Yosys の Gowin のセルのライブラリ (cells_sim.v・cells_xtra_<ファミリー>.v) から、SV フロントエンド用の宣言
(ポートとパラメータだけ) を作る。

usage: yosys_prims.py <share/yosys/gowin> > crates/veryl-gowin/src/gowin_prims_yosys.v
"""
import re
import sys
from pathlib import Path

FAMS = ["gw1n", "gw2a", "gw5a"]


def blocks(path):
    t = path.read_text()
    t = re.sub(r"/\*.*?\*/", "", t, flags=re.S)
    t = re.sub(r"//[^\n]*", "", t)
    t = re.sub(r"\(\*.*?\*\)", "", t, flags=re.S)
    t = re.sub(r"\bspecify\b.*?\bendspecify\b", "", t, flags=re.S)
    for m in re.finditer(r"^module\s+(\w+)\b(.*?)^endmodule", t, flags=re.S | re.M):
        yield m[1], header(m[1], m[2])


def header(name, body):
    """The port list and, from the body, only parameter / port declarations."""
    head, rest = body.split(";", 1)
    out = ["module " + name + " " + " ".join(head.split()) + ";"]
    for s in rest.split(";"):
        s = " ".join(s.split())
        s = re.sub(r"^`(ifdef|ifndef|else|endif)\b( \w+)?\s*", "", s)
        if re.match(r"(parameter|localparam|input|output|inout)\b", s):
            out.append(s + ";")
    return "\n".join(out + ["endmodule"])


def main():
    d = Path(sys.argv[1])
    sim = dict(blocks(d / "cells_sim.v"))
    xtra = {f: {n: b for n, b in blocks(d / f"cells_xtra_{f}.v") if n not in sim} for f in FAMS}
    print("// Port and parameter declarations of the Gowin primitives, made by scripts/yosys_prims.py from the cell")
    print("// libraries of Yosys (techlibs/gowin/cells_sim.v, cells_xtra_*.v; ISC license, see THIRD_PARTY_NOTICES.md).")
    print("// Gowin のプリミティブの宣言。ファミリーで違うものは `ifdef で分ける。")
    for n, b in sorted(sim.items()):
        print(b)
    for n in sorted(set().union(*xtra.values())):
        kinds = {}
        for f in FAMS:
            if n in xtra[f]:
                kinds.setdefault(xtra[f][n], []).append(f)
        if len(kinds) == 1:
            print(next(iter(kinds)))
            continue
        for b, fs in kinds.items():
            for f in fs:
                print(f"`ifdef PRIM_{f.upper()}\n{b}\n`endif")


main()
