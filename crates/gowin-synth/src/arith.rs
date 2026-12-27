//! 加減算・大小比較を ALU のキャリーチェーンにする。
//!
//! Yosys の `techlibs/gowin/arith_map.v` と同じく ALU_MODE=2（ADDSUB）を使う:
//! `S = I3 ? I0^I1 : I0^~I1`、`SUM = S^CIN`、`COUT = S ? CIN : I0`。
//! - 加算: I3=1、先頭の CIN=0
//! - 減算・比較: I3=0、先頭の CIN=1（a + ~b + 1）。最後の COUT は a >= b（符号なし）
//! - 符号付き比較は最上位ビットを反転して符号なし比較にする
//! - `s ? a - b : a + b`（`s ? -x : x` も）は I3 を s から作って 1 本の鎖にする（[`map_addsub`]）
//!
//! ALU にしないもの（LUT の論理にする。Gowin の公式ツールも、定数との比較や小さな加算に ALU を使わない）:
//! - 片方が定数の大小比較（`h < 1280` など）。定数との比較は LUT のほうが小さく、遅延も短い
//! - 幅が `alu_min_width` 以下の加減算・比較
//!
//! 鎖にする前に [`trim_arith`] で、下位の計算のいらないビットを外しておく
//! （`x + 4` は 2 ビット目から、`x + {y, 1'b0}` は 1 ビット目から）。

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use wir::{CellId, CellKind, Design, Net, Param, Value};

use crate::SynthOptions;

fn is_const(v: &Value) -> bool {
    v.iter().all(|n| matches!(n, Net::Zero | Net::One))
}

/// 定数の値 → 2 の補数で符号を反転した値（同じ幅）。
fn negate(v: &Value) -> Value {
    let mut out = Vec::with_capacity(v.width());
    let mut carry = true; // ~v + 1
    for n in v.iter() {
        let b = !matches!(n, Net::One);
        out.push(Net::from_bool(b ^ carry));
        carry &= b;
    }
    Value(out)
}

/// 加減算の下位の、計算のいらないビットを外して細くする（ALU の割り当てより前、FF の定数化より前に行う）。
///
/// - `a + b`: 下位で片方が定数 0 のビットは、もう片方をそのまま出す。上のビットだけの加算を新しく作る
/// - `a - b`（b が定数）: `a + (-b)` にして、加算と同じようにする
/// - `a - b`（b が定数でない）: b の下位の定数 0 のビットは a をそのまま出す（借りが出ない）
///
/// 外したビットが定数とわかると、その先の FF が定数になったり（`ffopt::const_ffs`）、
/// その FF を足す加算の下位ビットがまた外れたりする。
pub fn trim_arith(d: &mut Design) {
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for i in 0..d.cells.len() {
        let id = CellId(i as u32);
        let (a, b, add) = match d.cells[i].kind.clone() {
            CellKind::Add(a, b) => if is_const(&a) { (b, a, true) } else { (a, b, true) },
            CellKind::Sub(a, b) if is_const(&b) => (a, negate(&b), true),
            CellKind::Sub(a, b) => (a, b, false),
            _ => continue,
        };
        let w = a.width();
        let mut low = Vec::new();
        while low.len() < w {
            let k = low.len();
            match (a.bit(k), b.bit(k), add) {
                (Net::Zero, n, true) | (n, Net::Zero, true) | (n, Net::Zero, false) => low.push(n),
                _ => break,
            }
        }
        let k = low.len();
        let const_sub = matches!(&d.cells[i].kind, CellKind::Sub(_, b) if is_const(b));
        if k == 0 && !const_sub {
            continue;
        }
        let mut out = low;
        if k < w {
            let (ha, hb) = (a.slice(k, w - k), b.slice(k, w - k));
            let hi = d.add_value(if add { CellKind::Add(ha, hb) } else { CellKind::Sub(ha, hb) });
            out.extend(hi.iter().copied());
        }
        for (j, n) in out.into_iter().enumerate() {
            replace.insert(Net::Cell(id, j as u32), n);
        }
    }
    d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
}

/// 値の各ビットを反転する（定数はそのまま反転し、`Not` の出力は `Not` の入力に戻す）。
fn invert(d: &mut Design, v: &Value) -> Value {
    Value(v.iter().map(|&n| match n {
        Net::Zero => Net::One,
        Net::One => Net::Zero,
        Net::Cell(c, k) => match &d.cell(c).kind {
            CellKind::Not(x) => x.bit(k as usize),
            _ => d.add_value(CellKind::Not(n.into())).bit(0),
        },
        Net::Undef => d.add_value(CellKind::Not(n.into())).bit(0),
    }).collect())
}

/// 値の定数（すべてのビットが定数で、64 ビットまで）。
fn const_u64(v: &Value) -> Option<u64> {
    if v.width() > 64 {
        return None;
    }
    v.iter().enumerate().try_fold(0u64, |a, (k, n)| Some(a | (n.as_const()? as u64) << k))
}

/// `v` = `x + (sel ? ct : cf)`（2^w を法として）の形: (x, sel, cf, ct, 加減算の数)。sel がなければ cf = ct。
fn affine(d: &Design, v: &Value, depth: usize) -> (Value, Option<Net>, u64, u64, usize) {
    let w = v.width();
    let mask = if w >= 64 { u64::MAX } else { (1u64 << w) - 1 };
    let leaf = (v.clone(), None, 0, 0, 0);
    let Some(Net::Cell(c, 0)) = v.iter().next().copied() else { return leaf };
    if depth > 8 || w > 64 || !v.iter().enumerate().all(|(k, n)| *n == Net::Cell(c, k as u32)) {
        return leaf;
    }
    let add = |(x, s, f, t, n): (Value, Option<Net>, u64, u64, usize), k: u64| (x, s, f.wrapping_add(k) & mask, t.wrapping_add(k) & mask, n + 1);
    match &d.cell(c).kind {
        CellKind::Add(a, b) if a.width() == w && b.width() == w => match (const_u64(a), const_u64(b)) {
            (_, Some(k)) => add(affine(d, a, depth + 1), k),
            (Some(k), _) => add(affine(d, b, depth + 1), k),
            _ => leaf,
        },
        CellKind::Sub(a, b) if a.width() == w && b.width() == w => match const_u64(b) {
            Some(k) => add(affine(d, a, depth + 1), k.wrapping_neg()),
            None => leaf,
        },
        CellKind::Mux { sel, f, t } if f.width() == w => {
            let (xf, sf, ff, _, nf) = affine(d, f, depth + 1);
            let (xt, st, ft, _, nt) = affine(d, t, depth + 1);
            if sf.is_some() || st.is_some() || xf != xt || nf + nt == 0 {
                return leaf;
            }
            (xf, Some(*sel), ff, ft, nf + nt)
        }
        _ => leaf,
    }
}

/// 定数を足し引きした値の選択と、さらに定数を足すもの（`K + (s ? x - 1 : x + 1)` など）を、
/// `x + (s ? K - 1 : K + 1)` の 1 つの加算にする。定数の選択はビットごとに定数か s か ~s なので、LUT も要らない。
/// 跳ねるロゴの位置（test_pattern_generator の `logo_x_next = dx ? x - 1 : x + 1` と、それに定数を足した 3 つの境界）で、
/// 加算が軸ごとに 5 つから 4 つになり、境界までの鎖が 1 本になる。加減算を 2 つ以上まとめられるときだけ。
pub fn fold_const_select(d: &mut Design) -> usize {
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let n_orig = d.cells.len();
    for i in 0..n_orig {
        let id = CellId(i as u32);
        let w = match &d.cells[i].kind {
            CellKind::Add(a, _) | CellKind::Sub(a, _) => a.width(),
            CellKind::Mux { f, .. } => f.width(),
            _ => continue,
        };
        if w < 2 || w > 64 {
            continue;
        }
        let out = Value((0..w).map(|k| Net::Cell(id, k as u32)).collect());
        let (x, sel, cf, ct, n) = affine(d, &out, 0);
        if n < 2 || is_const(&x) {
            continue;
        }
        let k = match sel {
            None => Value((0..w).map(|b| Net::from_bool((cf >> b) & 1 == 1)).collect()),
            Some(s) => {
                let ns = d.add_value(CellKind::Not(s.into())).bit(0);
                Value((0..w).map(|b| match ((cf >> b) & 1, (ct >> b) & 1) {
                    (0, 0) => Net::Zero,
                    (1, 1) => Net::One,
                    (0, _) => s,
                    _ => ns,
                }).collect())
            }
        };
        log::debug!("定数の選択をまとめる: 加減算 {n} 個を 1 つにする（{w} ビット、{:?}）", d.cells[i].name);
        let r = if cf == 0 && ct == 0 { x } else { d.add_value(CellKind::Add(x, k)) };
        for b in 0..w {
            replace.insert(Net::Cell(id, b as u32), r.bit(b));
        }
    }
    let n = replace.len();
    if n > 0 {
        d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
    }
    n
}

/// 鎖を短くする書き換え（[`share_sub_lt`] より前に行う）。
///
/// - `(p + q) + 1`（内側の加算の使い道がこれだけ）は `p - ~q` にする（1 本の鎖。先頭の CIN = 1 を使う）。
///   FemtoRV の `{1'b1, ~b} + {1'b0, a} + 33'b1` は `{0, a} - {0, b}` になる
/// - 符号なしの `a < b` で、片方の上位のビットがすべて定数 0 なら、上位は OR の木にして下位だけを比べる:
///   a の上位が 0 なら `|b_hi | (a_lo < b_lo)`、b の上位が 0 なら `~|a_hi & (a_lo < b_lo)`。
///   割り算の 1 歩の `divisor <= {31'b0, dividend}`（63 ビット）は 32 ビットの比較になり、同じ値の引き算とまとまる
pub fn shorten_arith(d: &mut Design) {
    let refs = crate::mul::ref_counts(d);
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let one = |v: &Value| v.width() > 0 && v.bit(0) == Net::One && v.iter().skip(1).all(|n| *n == Net::Zero);
    for i in 0..d.cells.len() {
        let id = CellId(i as u32);
        match d.cells[i].kind.clone() {
            CellKind::Add(a, b) if one(&a) || one(&b) => {
                let x = if one(&b) { a } else { b };
                let Some(Net::Cell(c, _)) = x.iter().next().copied() else { continue };
                let whole = x.iter().enumerate().all(|(k, n)| *n == Net::Cell(c, k as u32));
                if !whole || refs.get(&c) != Some(&x.width()) {
                    continue;
                }
                let CellKind::Add(p, q) = d.cell(c).kind.clone() else { continue };
                if p.width() != x.width() {
                    continue;
                }
                // 定数の多い方を引く側にする（反転が定数で済む）
                let (p, q) = if q.iter().filter(|n| n.as_const().is_none()).count() > p.iter().filter(|n| n.as_const().is_none()).count() { (q, p) } else { (p, q) };
                let nq = invert(d, &q);
                log::debug!("鎖を短くする: (p + q) + 1 → p - ~q（{} ビット、{:?}）", x.width(), d.cells[i].name);
                let s = d.add_value(CellKind::Sub(p, nq));
                for k in 0..x.width() {
                    replace.insert(Net::Cell(id, k as u32), s.bit(k));
                }
            }
            CellKind::Lt { a, b, signed: false } => {
                let w = a.width();
                let top0 = |v: &Value| (0..w).rev().take_while(|&k| v.bit(k) == Net::Zero).count();
                let (za, zb) = (top0(&a), top0(&b));
                let (z, a_zero) = if za >= zb { (za, true) } else { (zb, false) };
                // 両方が 0 の上位は比べなくてよい。片方だけ 0 の上位が 2 ビット以上あるときだけ（1 ビットなら鎖のままでよい）
                let both = za.min(zb);
                let lo = w - z;
                if z - both < 2 || lo == 0 {
                    continue;
                }
                log::debug!("鎖を短くする: {w} ビットの比較を {lo} ビットにする（{:?}）", d.cells[i].name);
                let other = if a_zero { &b } else { &a };
                let hi = other.slice(lo, w - both - lo);
                let any = d.add_value(CellKind::ReduceOr(hi)).bit(0);
                let lt = d.add_value(CellKind::Lt { a: a.slice(0, lo), b: b.slice(0, lo), signed: false }).bit(0);
                let r = if a_zero {
                    d.add_value(CellKind::Or(any.into(), lt.into())).bit(0)
                } else {
                    let none = d.add_value(CellKind::Not(any.into())).bit(0);
                    d.add_value(CellKind::And(none.into(), lt.into())).bit(0)
                };
                replace.insert(Net::Cell(id, 0), r);
            }
            _ => {}
        }
    }
    d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
}

/// 同じ 2 つの値の引き算と大小比較（`a - b`、`a < b` の符号なし・符号付き）を 1 つの引き算にまとめる。
/// 1 ビット広げた `{0, a} - {0, b}` の最上位が借り（符号なしの `a < b`）、
/// 符号付きの `a < b` はそれに `a`・`b` の最上位を XOR したもの（最上位が同じなら順序は同じ、違えば逆）。
/// 割り算の 1 歩（`r >= d` なら `r - d`）や、ALU の SUB・SLT・SLTU、分岐の BLT・BLTU が同じ値を比べて引く。
/// 2 つ以上そろったときだけまとめる（比較だけなら比較のままの方が小さい）。
pub fn share_sub_lt(d: &mut Design) -> usize {
    // (a, b) → (Sub, 符号なし Lt, 符号付き Lt) のセル
    let mut groups: HashMap<(Value, Value), [Vec<usize>; 3]> = HashMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        let (a, b, k) = match &c.kind {
            CellKind::Sub(a, b) if !is_const(b) => (a, b, 0),
            CellKind::Lt { a, b, signed } if !is_const(a) && !is_const(b) => (a, b, if *signed { 2 } else { 1 }),
            _ => continue,
        };
        if a.width() < 2 || a.width() != b.width() {
            continue;
        }
        groups.entry((a.clone(), b.clone())).or_default()[k].push(i);
    }
    let mut keys: Vec<_> = groups.into_iter().filter(|(_, g)| g.iter().filter(|v| !v.is_empty()).count() >= 2).collect();
    keys.sort_by_key(|(_, g)| g.iter().flatten().min().copied());
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for ((a, b), g) in &keys {
        let w = a.width();
        let s = d.add_value(CellKind::Sub(a.resize(w + 1, false), b.resize(w + 1, false)));
        let borrow = s.bit(w);
        for &i in &g[0] {
            for j in 0..w {
                replace.insert(Net::Cell(CellId(i as u32), j as u32), s.bit(j));
            }
        }
        for &i in &g[1] {
            replace.insert(Net::Cell(CellId(i as u32), 0), borrow);
        }
        if !g[2].is_empty() {
            let x = d.add_value(CellKind::Xor(Value::new(vec![a.bit(w - 1)]), Value::new(vec![b.bit(w - 1)])));
            let lt = d.add_value(CellKind::Xor(x, Value::new(vec![borrow]))).bit(0);
            for &i in &g[2] {
                replace.insert(Net::Cell(CellId(i as u32), 0), lt);
            }
        }
    }
    d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
    keys.len()
}

/// 加減算・比較の種類（[`map_arith`] で LUT にするものを選ぶ単位）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ArithOp {
    Add,
    /// ほぼ定数を足すだけの加算（[`nearly_const`]。カウンタや PC の更新）。LUT にしても桁上げが浅い木で済む。
    Inc,
    Sub,
    Lt,
}

/// 変わるビットが 2 つ以下の値か（`+ 1`、`- 1`、`+ {len, 1'b0}` の足す側）。
pub fn nearly_const(v: &Value) -> bool {
    v.iter().filter(|n| !matches!(n, Net::Zero | Net::One)).count() <= 2
}

/// ALU にする候補の (種類, 幅) を返す（`alu_min_width` を超え、片方が定数の比較でないもの）。
fn alu_class(k: &CellKind, opts: &SynthOptions) -> Option<(ArithOp, usize)> {
    let (op, w) = match k {
        CellKind::Add(a, b) if nearly_const(a) || nearly_const(b) => (ArithOp::Inc, a.width()),
        CellKind::Add(a, _) => (ArithOp::Add, a.width()),
        CellKind::Sub(a, _) => (ArithOp::Sub, a.width()),
        CellKind::Lt { a, b, .. } if !is_const(a) && !is_const(b) => (ArithOp::Lt, a.width()),
        _ => return None,
    };
    (w > opts.alu_min_width).then_some((op, w))
}

/// 設計にある、ALU にする候補の (種類, 幅) の集合。
pub fn alu_classes(d: &Design, opts: &SynthOptions) -> BTreeSet<(ArithOp, usize)> {
    d.cells.iter().filter_map(|c| alu_class(&c.kind, opts)).collect()
}

/// `s ? a - b : a + b` を、I3 で加減算を切り替える 1 本の ALU の鎖にする（公式ツールと同じ）。
///
/// 加算の側は `a + b` のほか、`a` が定数 0 なら `b` そのもの（`s ? -x : x`）でもよい。加算・減算のセルの出力を
/// この Mux のほかが使わず、`alu_lut_max_width` より広く、減算を LUT にすると決めていない（`lut`）ときだけ行う。減算は CIN = 1 で始まるので、先頭に s から CIN を作る ALU を置く
/// （I0 = 0・I1 = s・CIN = 1 で、I3 = 1 なら COUT = s、I3 = 0 なら COUT = ~s）。戻り値はまとめた数。
pub fn map_addsub(d: &mut Design, opts: &SynthOptions, lut: &BTreeSet<(ArithOp, usize)>) -> usize {
    let mut users: HashMap<CellId, usize> = HashMap::new();
    for c in &d.cells {
        let mut seen: HashSet<CellId> = HashSet::new();
        c.kind.for_each_input(|n| {
            if let Net::Cell(id, _) = n
                && seen.insert(id)
            {
                *users.entry(id).or_default() += 1;
            }
        });
    }
    for v in d.outputs.values() {
        for n in v.iter() {
            if let Net::Cell(id, _) = n {
                *users.entry(*id).or_default() += 2;
            }
        }
    }
    let whole = |d: &Design, v: &Value| -> Option<CellId> {
        let Net::Cell(id, 0) = v.bit(0) else { return None };
        let ok = v.iter().enumerate().all(|(k, n)| *n == Net::Cell(id, k as u32));
        (ok && d.cells[id.0 as usize].output_width(d) == v.width()).then_some(id)
    };
    let mut n_done = 0;
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for i in 0..d.cells.len() {
        let CellKind::Mux { sel, f, t } = d.cells[i].kind.clone() else { continue };
        let w = f.width();
        // LUT にするかを選ぶ幅（`alu_lut_max_width` 以下）は、選ぶ見積もり（磨く前の LUT マップ）が ALU に偏るので触らない
        if w <= opts.alu_min_width.max(opts.alu_lut_max_width) {
            continue;
        }
        // (減算の側が t か, a, b)
        let mut found = None;
        for (sub_t, sv, av) in [(true, &t, &f), (false, &f, &t)] {
            let Some(sid) = whole(d, sv) else { continue };
            let CellKind::Sub(a, b) = &d.cells[sid.0 as usize].kind else { continue };
            if users.get(&sid) != Some(&1) || alu_class(&d.cells[sid.0 as usize].kind, opts).is_none_or(|c| lut.contains(&c)) {
                continue;
            }
            let add_ok = match whole(d, av) {
                Some(aid) => match &d.cells[aid.0 as usize].kind {
                    CellKind::Add(x, y) => {
                        users.get(&aid) == Some(&1) && ((x == a && y == b) || (x == b && y == a))
                    }
                    _ => false,
                },
                None => false,
            } || (a.iter().all(|n| *n == Net::Zero) && av == b);
            if add_ok {
                found = Some((sub_t, a.clone(), b.clone()));
                break;
            }
        }
        let Some((sub_t, a, b)) = found else { continue };
        // 加算のとき I3 = 1。sub_t なら s = 1 で減算なので I3 = ~s
        let i3 = if sub_t { d.add_value(CellKind::Not(sel.into())).bit(0) } else { sel };
        let alu = |d: &mut Design, i0: Net, i1: Net, i3: Net, cin: Net| -> Value {
            let mut params = BTreeMap::new();
            params.insert("ALU_MODE".into(), Param::Int(2));
            d.add_value(CellKind::Target {
                prim: "ALU".into(),
                params,
                inputs: vec![
                    ("I0".to_string(), Value::from(i0)),
                    ("I1".into(), Value::from(i1)),
                    ("I3".into(), Value::from(i3)),
                    ("CIN".into(), Value::from(cin)),
                ],
                outputs: vec![("COUT".into(), 1), ("SUM".into(), 1)],
            })
        };
        let mut c = alu(d, Net::Zero, sel, Net::from_bool(sub_t), Net::One).bit(0);
        for k in 0..w {
            let out = alu(d, a.bit(k), b.bit(k), i3, c);
            c = out.bit(0);
            replace.insert(Net::Cell(CellId(i as u32), k as u32), out.bit(1));
        }
        log::debug!("加減算の切り替え: {w} ビット（{:?}）", d.cells[i].name);
        n_done += 1;
    }
    if n_done > 0 {
        d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
        wir::clean::clean(d);
        log::debug!("加減算の切り替えを 1 本の鎖に: {n_done} 個");
    }
    n_done
}

/// 加減算・比較を ALU の鎖にする。`lut` にある (種類, 幅) は ALU にせず、あとの LUT マップに任せる。
pub fn map_arith(d: &mut Design, opts: &SynthOptions, lut: &BTreeSet<(ArithOp, usize)>) {
    map_addsub(d, opts, lut);
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for i in 0..d.cells.len() {
        let id = CellId(i as u32);
        let Some(class) = alu_class(&d.cells[i].kind, opts) else { continue };
        if lut.contains(&class) {
            continue;
        }
        match d.cells[i].kind.clone() {
            CellKind::Add(a, b) => {
                let (a, b) = if is_const(&a) { (b, a) } else { (a, b) };
                let (sum, _) = chain(d, &a, &b, true, Net::Zero);
                for (k, n) in sum.iter().enumerate() {
                    replace.insert(Net::Cell(id, k as u32), *n);
                }
            }
            CellKind::Sub(a, b) => {
                let (sum, _) = chain(d, &a, &b, false, Net::One);
                for (k, n) in sum.iter().enumerate() {
                    replace.insert(Net::Cell(id, k as u32), *n);
                }
            }
            CellKind::Lt { a, b, signed } => {
                let (a, b) = if signed { (flip_msb(d, &a), flip_msb(d, &b)) } else { (a, b) };
                let (_, cout) = chain(d, &a, &b, false, Net::One);
                // a < b ⇔ !(a >= b)
                let lt = d.add_value(CellKind::Not(cout.into())).bit(0);
                replace.insert(Net::Cell(id, 0), lt);
            }
            _ => unreachable!(),
        }
    }
    d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
}

/// 合成を終えた設計の大きさの見積もり（配置で使う LUT の位置の数）。[`Area::total`]
pub fn area_estimate(d: &Design, cin_mux: bool) -> usize {
    area(d, cin_mux).total()
}

/// 配置で使う LUT の位置の内訳（[`area`]）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Area {
    /// 論理の LUT
    pub lut: usize,
    /// 論理の ALU
    pub alu: usize,
    /// 配置で足す ALU（鎖の先頭のキャリー生成と、COUT を論理で使う鎖の末尾）
    pub chain: usize,
    /// FF の D に入れる素通しの LUT
    pub pass: usize,
}

impl Area {
    pub fn total(&self) -> usize {
        self.lut + self.alu + self.chain + self.pass
    }
}

/// 合成を終えた設計で配置に使う LUT の位置の内訳。
///
/// LUT と ALU の数に、配置で足されるものを加える: 鎖ごとの先頭の ALU、COUT を論理で使う鎖の末尾の ALU、
/// FF の D に入れる素通しの LUT（D が、まだ FF を受けていない LUT の F か ALU の SUM でないとき）。
/// `cin_mux`（GW5A）なら鎖の先頭はスライスの CIN のマルチプレクサで作るので、先頭の ALU は足さない。
pub fn area(d: &Design, cin_mux: bool) -> Area {
    let mut a = Area::default();
    let mut f_out: HashSet<Net> = HashSet::new();
    // ALU の COUT → (ALU, 次の ALU)
    let mut cout_of: HashMap<CellId, Net> = HashMap::new();
    let mut alus: Vec<CellId> = Vec::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Target { prim, outputs, .. } = &c.kind else { continue };
        let id = CellId(i as u32);
        if prim.starts_with("LUT") {
            a.lut += 1;
            f_out.insert(Net::Cell(id, 0));
        } else if prim == "ALU" {
            a.alu += 1;
            let k = outputs.iter().position(|(p, _)| p == "COUT").unwrap_or(0);
            cout_of.insert(id, Net::Cell(id, k as u32));
            f_out.insert(Net::Cell(id, 1 - k as u32));
            alus.push(id);
        }
    }
    let alu_cout: HashSet<Net> = cout_of.values().copied().collect();
    // COUT の使い手: ALU の CIN と、それ以外（論理・出力）
    let mut next: HashMap<Net, Vec<CellId>> = HashMap::new();
    let mut used_cout: HashSet<Net> = HashSet::new();
    let mut claimed: HashSet<Net> = HashSet::new();
    for (i, c) in d.cells.iter().enumerate() {
        let mut is_alu = false;
        if let CellKind::Target { prim, inputs, .. } = &c.kind {
            is_alu = prim == "ALU";
            if is_alu && let Some((_, v)) = inputs.iter().find(|(p, _)| p == "CIN") {
                next.entry(v.bit(0)).or_default().push(CellId(i as u32));
            }
            if prim.starts_with("DFF")
                && let Some((_, v)) = inputs.iter().find(|(p, _)| p == "D")
            {
                let dn = v.bit(0);
                if !(f_out.contains(&dn) && claimed.insert(dn)) {
                    a.pass += 1;
                }
            }
        }
        if !is_alu {
            c.kind.for_each_input(|x| {
                if alu_cout.contains(&x) {
                    used_cout.insert(x);
                }
            });
        }
    }
    for v in d.outputs.values() {
        for x in v.iter() {
            if alu_cout.contains(x) {
                used_cout.insert(*x);
            }
        }
    }
    // 鎖ごと（配置のパッキングと同じ）: 先頭のキャリー生成（GW5A は CIN のマルチプレクサで、足さない）、COUT を論理で使う末尾の
    // 取り出し、長さをそろえる詰め物（GW5A は奇数の鎖ごと、ほかは奇数の鎖を 2 本ずつ続けて、余った 1 本だけ）
    let follows = |c: &Net| next.get(c).is_some_and(|v| v.len() == 1);
    let mut odd = 0;
    for &h in &alus {
        let cin = match &d.cells[h.0 as usize].kind {
            CellKind::Target { inputs, .. } => inputs.iter().find(|(p, _)| p == "CIN").map(|(_, v)| v.bit(0)),
            _ => None,
        };
        if cin.is_some_and(|c| alu_cout.contains(&c) && follows(&c)) {
            continue;
        }
        let mut len = usize::from(!cin_mux);
        let mut cur = h;
        loop {
            len += 1;
            let co = cout_of[&cur];
            if follows(&co) && !used_cout.contains(&co) {
                cur = next[&co][0];
                continue;
            }
            if used_cout.contains(&co) {
                len += 1;
                a.chain += 1;
            }
            break;
        }
        a.chain += usize::from(!cin_mux);
        if len % 2 == 1 {
            if cin_mux {
                a.chain += 1;
            } else {
                odd += 1;
            }
        }
    }
    a.chain += odd % 2;
    a
}

/// ALU のチェーンを作る。戻り値は (SUM の並び, 最後の COUT)。
///
/// 下位で、桁上げが最初の値（加算 0、減算 1）のまま変わらないとわかる桁は ALU にしない:
/// 加算で片方が 0、減算・比較で b が 0、a が 1、a と b が同じ。[`trim_arith`] は比較を見ず、メモリの割り当てなどのあとで
/// 定数になった桁も見ていない。
fn chain(d: &mut Design, a: &Value, b: &Value, add: bool, cin: Net) -> (Vec<Net>, Net) {
    let mut c = cin;
    let mut sum = Vec::with_capacity(a.width());
    for k in 0..a.width() {
        if c == cin {
            let (x, y) = (a.bit(k), b.bit(k));
            let known = match (add, x, y) {
                (true, Net::Zero, n) | (true, n, Net::Zero) | (false, n, Net::Zero) => Some(n),
                (false, x, y) if x == y => Some(Net::Zero),
                (false, Net::One, y) => Some(d.add_value(CellKind::Not(y.into())).bit(0)),
                _ => None,
            };
            if let Some(n) = known {
                sum.push(n);
                continue;
            }
        }
        let mut params = BTreeMap::new();
        params.insert("ALU_MODE".into(), Param::Int(2));
        let inputs = vec![
            ("I0".to_string(), Value::from(a.bit(k))),
            ("I1".into(), Value::from(b.bit(k))),
            ("I3".into(), Value::from(Net::from_bool(add))),
            ("CIN".into(), Value::from(c)),
        ];
        let out = d.add_value(CellKind::Target {
            prim: "ALU".into(),
            params,
            inputs,
            outputs: vec![("COUT".into(), 1), ("SUM".into(), 1)],
        });
        c = out.bit(0);
        sum.push(out.bit(1));
    }
    (sum, c)
}

fn flip_msb(d: &mut Design, v: &Value) -> Value {
    let mut nv = v.clone();
    let w = v.width();
    nv.0[w - 1] = d.add_value(CellKind::Not(v.bit(w - 1).into())).bit(0);
    nv
}

#[cfg(test)]
mod tests {
    use super::*;

    fn val(d: &Design, ins: &[u64], v: &Value) -> u64 {
        v.iter()
            .enumerate()
            .map(|(i, n)| {
                (match n {
                    Net::One => 1,
                    Net::Cell(c, b) => (cell(d, ins, *c) >> b) & 1,
                    _ => 0,
                }) << i
            })
            .sum()
    }
    fn cell(d: &Design, ins: &[u64], c: CellId) -> u64 {
        let m = |v: &Value| (1u64 << v.width()) - 1;
        match &d.cell(c).kind {
            CellKind::Input { port } => ins[*port],
            CellKind::Sub(a, b) => val(d, ins, a).wrapping_sub(val(d, ins, b)) & m(a),
            CellKind::Add(a, b) => val(d, ins, a).wrapping_add(val(d, ins, b)) & m(a),
            CellKind::Xor(a, b) => val(d, ins, a) ^ val(d, ins, b),
            CellKind::And(a, b) => val(d, ins, a) & val(d, ins, b),
            CellKind::Or(a, b) => val(d, ins, a) | val(d, ins, b),
            CellKind::Not(a) => !val(d, ins, a) & m(a),
            CellKind::ReduceOr(a) => (val(d, ins, a) != 0) as u64,
            CellKind::Mux { sel, f, t } => match val(d, ins, &Value::from(*sel)) {
                0 => val(d, ins, f),
                _ => val(d, ins, t),
            },
            CellKind::Lt { a, b, signed } => {
                let w = a.width();
                let sx = |x: u64| if *signed && x >> (w - 1) & 1 == 1 { x as i64 - (1 << w) } else { x as i64 };
                (sx(val(d, ins, a)) < sx(val(d, ins, b))) as u64
            }
            CellKind::Target { prim, inputs, .. } if prim == "ALU" => {
                let pin = |p: &str| val(d, ins, &inputs.iter().find(|(q, _)| q == p).unwrap().1);
                let (i0, i1, i3, cin) = (pin("I0"), pin("I1"), pin("I3"), pin("CIN"));
                let s = if i3 == 1 { i0 ^ i1 } else { i0 ^ i1 ^ 1 };
                let cout = if s == 1 { cin } else { i0 };
                cout | (s ^ cin) << 1
            }
            k => panic!("{k:?}"),
        }
    }

    /// `(p + q) + 1` は 1 本の引き算に、上位が片方 0 の比較は狭い比較になり、値は変わらない
    #[test]
    fn shorten_add_one_and_zero_top_lt() {
        let mut d = Design::new("t");
        let a = d.add_input("a", 3);
        let b = d.add_input("b", 3);
        // {1, ~b} + {0, a} + 1（4 ビット）
        let nb = d.add_value(CellKind::Not(b.clone()));
        let p = Value::new(nb.iter().copied().chain([Net::One]).collect());
        let q = a.resize(4, false);
        let s = d.add_value(CellKind::Add(p, q));
        let sum = d.add_value(CellKind::Add(s, Value::new(vec![Net::One, Net::Zero, Net::Zero, Net::Zero])));
        // {0, 0, 0, a} < {b, a}（6 ビット）と、その逆
        let wide_a = a.resize(6, false);
        let ba = Value::new(a.iter().chain(b.iter()).copied().collect());
        let lt1 = d.add_value(CellKind::Lt { a: wide_a.clone(), b: ba.clone(), signed: false });
        let lt2 = d.add_value(CellKind::Lt { a: ba, b: wide_a, signed: false });
        d.add_output("s", sum);
        d.add_output("l1", lt1);
        d.add_output("l2", lt2);
        let eval = |d: &Design| -> Vec<Vec<u64>> {
            (0..64u64).map(|x| d.outputs.values().map(|o| val(d, &[x & 7, x >> 3], o)).collect()).collect()
        };
        let before = eval(&d);
        shorten_arith(&mut d);
        assert_eq!(before, eval(&d));
        assert!(d.cells.iter().filter(|c| matches!(c.kind, CellKind::Sub(..))).count() == 1);
        assert!(d.cells.iter().any(|c| matches!(&c.kind, CellKind::Lt { a, .. } if a.width() == 3)));
    }

    /// `K + (s ? x - 1 : x + 3)` と、さらに定数を引いたものは、x に定数の選択を足す 1 つの加算になる
    #[test]
    fn fold_constant_select_into_one_add() {
        let mut d = Design::new("t");
        let x = d.add_input("x", 4);
        let s = d.add_input("s", 1);
        let k = |c: u64| Value::new((0..4).map(|b| Net::from_bool((c >> b) & 1 == 1)).collect());
        let xm = d.add_value(CellKind::Sub(x.clone(), k(1)));
        let xp = d.add_value(CellKind::Add(x.clone(), k(3)));
        let xn = d.add_value(CellKind::Mux { sel: s.bit(0), f: xp, t: xm });
        let l = d.add_value(CellKind::Add(k(9), xn.clone()));
        let r = d.add_value(CellKind::Sub(l.clone(), k(5)));
        d.add_output("n", xn);
        d.add_output("l", l);
        d.add_output("r", r);
        let eval = |d: &Design| -> Vec<Vec<u64>> {
            (0..32u64).map(|v| d.outputs.values().map(|o| val(d, &[v & 15, v >> 4], o)).collect()).collect()
        };
        let before = eval(&d);
        assert_eq!(fold_const_select(&mut d), 3 * 4);
        wir::clean::clean(&mut d);
        assert_eq!(before, eval(&d));
        let adds = d.cells.iter().filter(|c| matches!(c.kind, CellKind::Add(..) | CellKind::Sub(..))).count();
        assert_eq!(adds, 3);
    }

    /// `s ? a - b : a + b`・`s ? b + a : a - b`・`s ? -x : x` は 1 本の加減算の鎖になり、値は変わらない
    #[test]
    fn addsub_mux_becomes_one_chain() {
        let mut d = Design::new("t");
        let a = d.add_input("a", 8);
        let b = d.add_input("b", 8);
        let s = d.add_input("s", 1);
        let sub = d.add_value(CellKind::Sub(a.clone(), b.clone()));
        let add = d.add_value(CellKind::Add(a.clone(), b.clone()));
        let m1 = d.add_value(CellKind::Mux { sel: s.bit(0), f: add, t: sub });
        let sub = d.add_value(CellKind::Sub(a.clone(), b.clone()));
        let add = d.add_value(CellKind::Add(b.clone(), a.clone()));
        let m2 = d.add_value(CellKind::Mux { sel: s.bit(0), f: sub, t: add });
        let neg = d.add_value(CellKind::Sub(Value::new(vec![Net::Zero; 8]), b.clone()));
        let m3 = d.add_value(CellKind::Mux { sel: s.bit(0), f: b.clone(), t: neg });
        d.add_output("m1", m1);
        d.add_output("m2", m2);
        d.add_output("m3", m3);
        let eval = |d: &Design| -> Vec<Vec<u64>> {
            (0..1u64 << 17).map(|v| d.outputs.values().map(|o| val(d, &[v & 255, (v >> 8) & 255, v >> 16], o)).collect()).collect()
        };
        let before = eval(&d);
        assert_eq!(map_addsub(&mut d, &SynthOptions::default(), &BTreeSet::new()), 3);
        assert_eq!(before, eval(&d));
        assert!(!d.cells.iter().any(|c| matches!(c.kind, CellKind::Add(..) | CellKind::Sub(..) | CellKind::Mux { .. })));
    }

    /// 桁上げが決まっている下位の桁は ALU にしない
    #[test]
    fn chain_skips_digits_with_known_carry() {
        let alus = |d: &Design| d.cells.iter().filter(|c| matches!(&c.kind, CellKind::Target { .. })).count();
        let mut d = Design::new("t");
        let a = d.add_input("a", 4);
        let mk = |low: [Net; 2]| Value::new(vec![low[0], low[1], a.bit(2), a.bit(3)]);
        // a - {a[3:2], 00}: 下位 2 桁は a のまま
        let b = mk([Net::Zero; 2]);
        let (sum, _) = chain(&mut d, &a, &b, false, Net::One);
        assert_eq!((alus(&d), &sum[..2]), (0, &[a.bit(0), a.bit(1)][..]));
        // 加算: 桁上げが出るかもしれない桁からあとは、0 を足す桁も残す
        let b = Value::new(vec![Net::Zero, a.bit(3), Net::Zero, Net::Zero]);
        let (sum, _) = chain(&mut d, &a, &b, true, Net::Zero);
        assert_eq!((alus(&d), sum[0]), (3, a.bit(0)));
        // 減算で a が 1 の桁は !b で、桁上げは 1 のまま
        let (sum, cout) = chain(&mut d, &Value::new(vec![Net::One; 4]), &a, false, Net::One);
        assert_eq!((alus(&d), cout), (3, Net::One));
        assert!(sum.iter().all(|n| matches!(n, Net::Cell(c, 0) if matches!(d.cell(*c).kind, CellKind::Not(_)))));
    }

    /// 4 ビットの a - b、a < b（符号なし・符号付き）を 1 つの 5 ビットの引き算にまとめても、全部の入力で値が同じ
    #[test]
    fn sub_and_compares_share_one_subtractor() {
        let mut d = Design::new("t");
        let a = d.add_input("a", 4);
        let b = d.add_input("b", 4);
        let s = d.add_value(CellKind::Sub(a.clone(), b.clone()));
        let lu = d.add_value(CellKind::Lt { a: a.clone(), b: b.clone(), signed: false });
        let ls = d.add_value(CellKind::Lt { a: a.clone(), b: b.clone(), signed: true });
        d.add_output("s", s);
        d.add_output("lu", lu);
        d.add_output("ls", ls);
        let outs = |d: &Design, x: u64, y: u64| d.outputs.values().map(|v| val(d, &[x, y], v)).collect::<Vec<_>>();
        let before: Vec<Vec<u64>> = (0..256).map(|k| outs(&d, k & 15, k >> 4)).collect();
        assert_eq!(share_sub_lt(&mut d), 1);
        let subs = d.cells.iter().filter(|c| matches!(&c.kind, CellKind::Sub(..))).count();
        assert_eq!(subs, 2); // 元の Sub は使われなくなって残る（clean で消える）
        for (k, e) in before.iter().enumerate() {
            assert_eq!(&outs(&d, k as u64 & 15, k as u64 >> 4), e, "a={} b={}", k & 15, k >> 4);
        }
        assert!(d.outputs.values().all(|v| v.iter().all(|n| match n {
            Net::Cell(c, _) => !matches!(&d.cell(*c).kind, CellKind::Lt { .. }),
            _ => true,
        })));
    }
}
