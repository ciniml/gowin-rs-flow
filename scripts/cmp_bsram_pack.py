#!/usr/bin/env python3
"""BSRAM のパッキングを nextpnr と比べる（同じ合成済みネットリストを両方で配置配線したもの）。

  scripts/cmp_bsram_pack.py <nextpnr の pnr.json> <veryl-gowin の pnr.json>

BSRAM のセルごとに、種別・BSRAM_SUBTYPE・パラメータ（整数は値で比べる）と、各ピンのつながり先を比べる。
つながり先は、入力ピンならネットの駆動元（セル名とポート、または GND / VCC）、出力ピンならネットの利用者の組。
出力レジスタの手当てで足した FF（*_cache_dff$*）は、種別と CE・RESET/CLEAR・CLK・Q のつながり先も比べる
（つながっていない RESET/CLEAR は GND と同じとみなす）。
素通しの LUT は飛ばして、その先の FF までたどる。LUT の入力ピンはどちらも並べ替えるので、LUT はセル名だけで比べる。
"""
import json, sys

BSRAM = ('SP', 'SDP', 'DP', 'ROM')

def load(path):
    m = next(iter(json.load(open(path))['modules'].values()))
    names = {}
    for n, v in m['netnames'].items():
        for b in v['bits']:
            names.setdefault(b, n)
    drv, users = {}, {}
    for cn, c in m['cells'].items():
        for p, bits in c['connections'].items():
            for b in bits:
                if c['port_directions'].get(p) == 'output':
                    drv[b] = (cn, p)
                else:
                    users.setdefault(b, []).append((cn, p))
    return m, names, drv, users

def canon(ctx, b, out):
    m, names, drv, users = ctx
    if isinstance(b, str):
        return 'GND' if b == '0' else 'VCC'
    n = names.get(b, '')
    if n in ('$PACKER_GND', '$PACKER_VCC'):
        return n[8:]
    if not out:
        d = drv.get(b)
        if d and m['cells'][d[0]]['type'] in ('GOWIN_GND', 'GOWIN_VCC'):
            return m['cells'][d[0]]['type'][6:]
        return d
    def norm(u, p):
        return (u, 'I*') if m['cells'][u]['type'].startswith('LUT') else (u, p)
    res = []
    for u, p in users.get(b, []):
        if u.endswith('_passthrough_lut$'):
            q = m['cells'][u]['connections']['F'][0]
            res += [norm(*x) for x in users.get(q, [])]
        else:
            res.append(norm(u, p))
    return tuple(sorted(res))

def pval(v):
    if isinstance(v, int):
        return v
    s = v.rstrip()
    if s and set(s) <= {'0', '1'} and len(s) <= 32:
        return int(s, 2)
    return s

def cell_sig(ctx, cn):
    m = ctx[0]
    c = m['cells'][cn]
    sig = {'type': c['type'], 'sub': c['attributes'].get('BSRAM_SUBTYPE', '').strip()}
    sig.update({f'P:{k}': pval(v) for k, v in c['parameters'].items()})
    for p, bits in c['connections'].items():
        sig[f'C:{p}'] = canon(ctx, bits[0], c['port_directions'][p] == 'output') if bits else None
    return sig

def ff_sigs(ctx, bsram):
    m = ctx[0]
    res = {}
    for cn, c in m['cells'].items():
        if cn.startswith(bsram + '_cache_dff$') and not cn.endswith('_passthrough_lut$'):
            s = {'type': c['type']}
            for p in ('CE', 'RESET', 'CLEAR', 'CLK'):
                if p in c['connections']:
                    bits = c['connections'][p]
                    # つながっていない RESET/CLEAR は無効（GND と同じ）
                    s[p] = canon(ctx, bits[0], False) if bits else ('GND' if p in ('RESET', 'CLEAR') else None)
            s['Q'] = canon(ctx, c['connections']['Q'][0], True)
            res[cn] = s
    return res

ref, rs = load(sys.argv[1]), load(sys.argv[2])
cells = sorted(n for n, c in ref[0]['cells'].items() if c['type'] in BSRAM)
cells_rs = sorted(n for n, c in rs[0]['cells'].items() if c['type'] in BSRAM)
bad = 0
if cells != cells_rs:
    print('BSRAM のセルが違う:', cells, cells_rs); bad += 1
for cn in cells:
    if cn not in rs[0]['cells']:
        continue
    a, b = cell_sig(ref, cn), cell_sig(rs, cn)
    for k in sorted(set(a) | set(b)):
        # つながっていない出力ピン（利用者なし）は、片方にだけあってもよい
        if k.startswith('C:') and a.get(k, ()) in ((), None) and b.get(k, ()) in ((), None):
            continue
        if a.get(k) != b.get(k):
            print(f'{cn} {k}: nextpnr {a.get(k)!r} / veryl-gowin {b.get(k)!r}'); bad += 1
    fa, fb = ff_sigs(ref, cn), ff_sigs(rs, cn)
    if fa != fb:
        print(f'{cn} の出力レジスタの FF が違う:\n  nextpnr {fa}\n  veryl-gowin {fb}'); bad += 1
if bad:
    sys.exit(f'不一致 {bad} 件')
print(f'一致: BSRAM {len(cells)} 個')
