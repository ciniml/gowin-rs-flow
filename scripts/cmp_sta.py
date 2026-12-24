#!/usr/bin/env python3
"""veryl-gowin sta と nextpnr のタイミング解析を、終点ごとの到着時刻で比べる。

  scripts/cmp_sta.py <mapped.json> <cst> [--seeds 3] [--device ...] [--family ...]

nextpnr で配置配線し、詳細タイミングレポート（終点ごとの最大遅延）を出させ、その配置配線結果を veryl-gowin sta で
解析して、到着時刻（ps）と最大周波数が一致するかを調べる。nextpnr の BSRAM の遅延は READ_MODE によらず
バイパスの値で、ROM は解析しないので、veryl-gowin sta も --nextpnr-bsram-timing で同じ扱いにして比べる。
クロックごとに到着時刻の差が一定なら、クロックの遅延の差として報告して一致とみなす（GW5A では HCLK の PIP の遅延の
種類が nextpnr と違う）。
"""
import argparse, json, os, shutil, subprocess, sys, tempfile

ap = argparse.ArgumentParser()
ap.add_argument("mapped"); ap.add_argument("cst")
ap.add_argument("--seeds", type=int, default=3)
ap.add_argument("--device", default="GW1NR-LV9QN88PC6/I5")
ap.add_argument("--family", default="GW1N-9C")
a = ap.parse_args()
OSS = os.environ.get('OSS_CAD_SUITE') or os.path.dirname(os.path.dirname(shutil.which('yosys') or '/nonexistent/bin/yosys'))
VG = os.environ.get("VERYL_GOWIN", os.path.join(os.path.dirname(__file__), "../target/release/veryl-gowin"))
bad = 0
for seed in range(1, a.seeds + 1):
    with tempfile.TemporaryDirectory() as t:
        subprocess.run([f"{OSS}/bin/nextpnr-himbaechel", "-q", "--seed", str(seed), "--json", a.mapped, "--write", f"{t}/pnr.json",
                        "--report", f"{t}/rep.json", "--detailed-timing-report", "--device", a.device,
                        "--vopt", f"family={a.family}", "--vopt", f"cst={a.cst}"], check=True, stderr=subprocess.DEVNULL)
        out = subprocess.run([VG, "sta", f"{t}/pnr.json", "--device", a.device, "-d", a.family, "--endpoints", f"{t}/ep.json",
                              "--nextpnr-bsram-timing"],
                             check=True, capture_output=True, text=True)
        rep, ep = json.load(open(f"{t}/rep.json")), json.load(open(f"{t}/ep.json"))
    gold = {}
    for n in rep["detailed_net_timings"]:
        for e in n["endpoints"]:
            if e["event"] == "async":
                continue
            k = (e["cell"], e["port"], e["event"])
            gold.setdefault(k, []).append(round(e["delay"][1] * 1000))
    mine = {}
    for e in ep:
        mine.setdefault((e["cell"], e["port"], e["to"]), []).append(e["ps"])
    diffs = [(k, sorted(gold.get(k, [])), sorted(mine.get(k, []))) for k in sorted(set(gold) | set(mine))
             if sorted(gold.get(k, [])) != sorted(mine.get(k, []))]
    fm = {k: round(v["achieved"], 2) for k, v in rep["fmax"].items()}
    ours = {}
    for l in out.stdout.splitlines():
        if l.startswith("クロック "):
            clk = l.split()[1].split("（")[0]
        elif "最大周波数" in l:
            ours[clk] = float(l.split()[1])
    # 送り側と受け側のクロックの遅延が同じだけずれているだけなら（HCLK の PIP の遅延の種類が nextpnr と違う GW5A など）、
    # クロックごとに差が一定になる。そのときはクロックの遅延の差として報告し、一致とみなす
    offset = {}
    if diffs and all(len(g) == 1 and len(m) == 1 for _, g, m in diffs) and set(gold) == set(mine):
        for k in gold:
            offset.setdefault(k[2], set()).add(mine[k][0] - gold[k][0])
        if all(len(v) == 1 for v in offset.values()):
            offset = {c: v.pop() for c, v in offset.items()}
            diffs = []
        else:
            offset = {}
    ok = not diffs and len(fm) == len(ours) and all(k in ours and abs(ours[k] - v) < 0.011 for k, v in fm.items())
    bad += not ok
    print(f"seed {seed}: 終点 {len(gold)}、不一致 {len(diffs)}、Fmax nextpnr {fm} / veryl-gowin {ours} {'一致' if ok else '不一致'}"
          + (f"（クロックの遅延の差 {offset} ps を除いて）" if offset else ""))
    for d in diffs[:8]:
        print("   ", *d)
sys.exit(bad != 0)
