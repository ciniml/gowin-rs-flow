//! 加減算・大小比較を ALU のキャリーチェーンにする。
//!
//! Yosys の `techlibs/gowin/arith_map.v` と同じく ALU_MODE=2（ADDSUB）を使う:
//! `S = I3 ? I0^I1 : I0^~I1`、`SUM = S^CIN`、`COUT = S ? CIN : I0`。
//! - 加算: I3=1、先頭の CIN=0
//! - 減算・比較: I3=0、先頭の CIN=1（a + ~b + 1）。最後の COUT は a >= b（符号なし）
//! - 符号付き比較は最上位ビットを反転して符号なし比較にする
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

/// 加減算・比較を ALU の鎖にする。`lut` にある (種類, 幅) は ALU にせず、あとの LUT マップに任せる。
pub fn map_arith(d: &mut Design, opts: &SynthOptions, lut: &BTreeSet<(ArithOp, usize)>) {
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

/// 合成を終えた設計の大きさの見積もり（配置で使う LUT の位置の数）。
///
/// LUT と ALU の数に、配置で足されるものを加える: 鎖ごとの先頭の ALU、COUT を論理で使う鎖の末尾の ALU、
/// FF の D に入れる素通しの LUT（D が、まだ FF を受けていない LUT の F か ALU の SUM でないとき）。
pub fn area_estimate(d: &Design) -> usize {
    let mut n = 0;
    let mut alu_cout: HashSet<Net> = HashSet::new();
    let mut f_out: HashSet<Net> = HashSet::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Target { prim, outputs, .. } = &c.kind else { continue };
        let id = CellId(i as u32);
        if prim.starts_with("LUT") {
            n += 1;
            f_out.insert(Net::Cell(id, 0));
        } else if prim == "ALU" {
            n += 1;
            let k = outputs.iter().position(|(p, _)| p == "COUT").unwrap_or(0);
            alu_cout.insert(Net::Cell(id, k as u32));
            f_out.insert(Net::Cell(id, 1 - k as u32));
        }
    }
    // 鎖の先頭（CIN が ALU の COUT でない）と末尾（COUT を ALU 以外が使う）
    let mut used_cout: HashSet<Net> = HashSet::new();
    let mut claimed: HashSet<Net> = HashSet::new();
    for c in &d.cells {
        let mut is_alu = false;
        if let CellKind::Target { prim, inputs, .. } = &c.kind {
            is_alu = prim == "ALU";
            if is_alu
                && let Some((_, v)) = inputs.iter().find(|(p, _)| p == "CIN")
                && !alu_cout.contains(&v.bit(0))
            {
                n += 1;
            }
            if prim.starts_with("DFF")
                && let Some((_, v)) = inputs.iter().find(|(p, _)| p == "D")
            {
                let dn = v.bit(0);
                if !(f_out.contains(&dn) && claimed.insert(dn)) {
                    n += 1;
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
    n + used_cout.len()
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
            CellKind::Xor(a, b) => val(d, ins, a) ^ val(d, ins, b),
            CellKind::Lt { a, b, signed } => {
                let w = a.width();
                let sx = |x: u64| if *signed && x >> (w - 1) & 1 == 1 { x as i64 - (1 << w) } else { x as i64 };
                (sx(val(d, ins, a)) < sx(val(d, ins, b))) as u64
            }
            k => panic!("{k:?}"),
        }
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
