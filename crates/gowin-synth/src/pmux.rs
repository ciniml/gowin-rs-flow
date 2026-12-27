//! 排他な選択の連鎖を AND-OR にする。
//!
//! `case x { C1: v1, C2: v2, …, default: d }` は、フロントで `x == C1 ? v1 : (x == C2 ? v2 : … d)` という Mux の連鎖になる。
//! 連鎖のままでは段数が腕の数だけ要る（AIG の balance も Mux は崩せない）。
//! ラベルがどれも定数で互いに違えば、選択は高々 1 つしか成り立たないので、
//! `(x == C1 & v1) | (x == C2 & v2) | … | (どれでもない & d)` と書ける。OR を木にすれば段数は腕の数の log になる。
//!
//! FF の CE の取り出し（Mux の連鎖をたどって保持の条件を探す）のあとに行う。

use std::collections::HashSet;

use wir::{CellId, CellKind, Design, Net, Value};

/// これより短い連鎖はそのまま（Mux 2 つなら段数はほとんど変わらない）。
const MIN_ARMS: usize = 3;

/// `n` が `x == 定数` の Eq セルの出力なら (x, 定数) を返す。
fn eq_const(d: &Design, n: Net) -> Option<(Value, Vec<bool>)> {
    let Net::Cell(c, 0) = n else { return None };
    let CellKind::Eq(a, b) = &d.cells[c.index()].kind else { return None };
    let cv = |v: &Value| v.iter().map(|n| n.as_const()).collect::<Option<Vec<bool>>>();
    if let Some(k) = cv(b) {
        Some((a.clone(), k))
    } else {
        cv(a).map(|k| (b.clone(), k))
    }
}

/// 連鎖の次の Mux: `f` が Mux `m`（同じ幅）の出力を同じ位置に並べたものなら m を返す。
/// 定数のビットもよい。そのビットで m の両方の入力が同じ定数なら m の出力もその定数で、`clean` が置き換えただけ
/// （SV から通すと、どの腕でも 0 の上位のビットがこうなる）。
fn chain_next(d: &Design, f: &Value) -> Option<CellId> {
    let m = f.iter().find_map(|n| match *n {
        Net::Cell(c, _) => Some(c),
        _ => None,
    })?;
    let CellKind::Mux { f: mf, t: mt, .. } = &d.cells[m.index()].kind else { return None };
    if mf.width() != f.width() {
        return None;
    }
    f.iter().enumerate().all(|(i, n)| {
        *n == Net::Cell(m, i as u32)
            || n.as_const().is_some_and(|c| mt.bit(i).as_const() == Some(c) && mf.bit(i).as_const() == Some(c))
    })
    .then_some(m)
}

/// 変えた連鎖の数を返す。
pub fn parallel_mux(d: &mut Design) -> usize {
    // 外側の Mux（あとから作られる）から見て、変えた連鎖に入った Mux は飛ばす
    let mut used: HashSet<CellId> = HashSet::new();
    let mut count = 0;
    for root in (0..d.cells.len()).rev() {
        let rid = CellId(root as u32);
        if used.contains(&rid) || !matches!(d.cells[root].kind, CellKind::Mux { .. }) {
            continue;
        }
        // 連鎖を集める
        let mut arms: Vec<(Net, Value)> = Vec::new();
        let mut keys: HashSet<Vec<bool>> = HashSet::new();
        let mut subject: Option<Value> = None;
        let mut members: Vec<CellId> = Vec::new();
        let mut cur = rid;
        let default = loop {
            let CellKind::Mux { sel, f, t } = &d.cells[cur.index()].kind else { unreachable!() };
            let ok = match eq_const(d, *sel) {
                Some((x, k)) if subject.as_ref().is_none_or(|s| *s == x) && !keys.contains(&k) => {
                    keys.insert(k);
                    subject = Some(x);
                    true
                }
                _ => false,
            };
            if !ok {
                // ここから先は連鎖に入らない: このセルの出力を既定値にする
                break Value::new((0..f.width() as u32).map(|i| Net::Cell(cur, i)).collect());
            }
            arms.push((*sel, t.clone()));
            members.push(cur);
            match chain_next(d, f) {
                Some(m) => cur = m,
                None => break f.clone(),
            }
        };
        if arms.len() < MIN_ARMS {
            continue;
        }
        log::debug!("pmux: {} 本の腕の連鎖（幅 {}）を並列の選択にする", arms.len(), default.width());
        used.extend(&members);
        // 既定値が連鎖の途中のセル自身（連鎖に入らなかった Mux）を指すことがある。その Mux は残る
        let w = default.width();
        let rep = |n: Net| Value::new(vec![n; w]);
        let mut terms: Vec<Value> = Vec::new();
        let mut sels: Vec<Net> = Vec::new();
        for (s, v) in &arms {
            sels.push(*s);
            let a = d.add(CellKind::And(rep(*s), v.clone()));
            terms.push(Value::new((0..w as u32).map(|i| Net::Cell(a, i)).collect()));
        }
        let any = or_tree_1(d, &sels);
        let none = d.add(CellKind::Not(Value::new(vec![any])));
        let a = d.add(CellKind::And(rep(Net::Cell(none, 0)), default));
        terms.push(Value::new((0..w as u32).map(|i| Net::Cell(a, i)).collect()));
        let out = or_tree(d, &terms);
        d.cells[root].kind = CellKind::Buf(out);
        count += 1;
    }
    count
}

fn or_tree(d: &mut Design, xs: &[Value]) -> Value {
    if xs.len() == 1 {
        return xs[0].clone();
    }
    let (l, r) = (or_tree(d, &xs[..xs.len() / 2]), or_tree(d, &xs[xs.len() / 2..]));
    let w = l.width();
    let c = d.add(CellKind::Or(l, r));
    Value::new((0..w as u32).map(|i| Net::Cell(c, i)).collect())
}

fn or_tree_1(d: &mut Design, xs: &[Net]) -> Net {
    or_tree(d, &xs.iter().map(|&n| Value::new(vec![n])).collect::<Vec<_>>()).bit(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// 組合せのセルだけの設計を、入力の値（ポートの順にビットを並べたもの）で評価する。
    fn eval(d: &Design, ins: &[bool]) -> Vec<bool> {
        fn net(d: &Design, memo: &mut HashMap<CellId, Vec<bool>>, ins: &[bool], n: Net) -> bool {
            match n {
                Net::Zero | Net::Undef => false,
                Net::One => true,
                Net::Cell(c, b) => cell(d, memo, ins, c)[b as usize],
            }
        }
        fn val(d: &Design, memo: &mut HashMap<CellId, Vec<bool>>, ins: &[bool], v: &Value) -> Vec<bool> {
            v.iter().map(|&n| net(d, memo, ins, n)).collect()
        }
        fn cell(d: &Design, memo: &mut HashMap<CellId, Vec<bool>>, ins: &[bool], c: CellId) -> Vec<bool> {
            if let Some(v) = memo.get(&c) {
                return v.clone();
            }
            let r = match &d.cell(c).kind {
                CellKind::Input { port } => {
                    let off: usize = d.ports[..*port].iter().map(|p| p.width).sum();
                    ins[off..off + d.ports[*port].width].to_vec()
                }
                CellKind::Buf(a) => val(d, memo, ins, a),
                CellKind::Not(a) => val(d, memo, ins, a).into_iter().map(|x| !x).collect(),
                CellKind::And(a, b) => val(d, memo, ins, a).into_iter().zip(val(d, memo, ins, b)).map(|(x, y)| x & y).collect(),
                CellKind::Or(a, b) => val(d, memo, ins, a).into_iter().zip(val(d, memo, ins, b)).map(|(x, y)| x | y).collect(),
                CellKind::Eq(a, b) => vec![val(d, memo, ins, a) == val(d, memo, ins, b)],
                CellKind::Mux { sel, f, t } => {
                    if net(d, memo, ins, *sel) {
                        val(d, memo, ins, t)
                    } else {
                        val(d, memo, ins, f)
                    }
                }
                k => panic!("評価できないセル {k:?}"),
            };
            memo.insert(c, r.clone());
            r
        }
        let mut memo = HashMap::new();
        let outs: Vec<Value> = d.outputs.values().cloned().collect();
        outs.iter().flat_map(|v| val(d, &mut memo, ins, v)).collect()
    }

    /// x == 5 ? v0 : x == 1 ? v1 : x == 6 ? v2 : x == 1 ? v3 : y == 2 ? v3 : dflt
    /// （4 つ目はラベルの重複、5 つ目は別の値との比較なので、連鎖は 3 つ目まで）
    #[test]
    fn case_chain_becomes_and_or() {
        let mut d = Design::new("t");
        let x = d.add_input("x", 3);
        let y = d.add_input("y", 3);
        let v: Vec<Value> = (0..4).map(|i| d.add_input(format!("v{i}"), 2)).collect();
        let dflt = d.add_input("d", 2);
        let eq = |d: &mut Design, s: &Value, k: u64| d.add_value(CellKind::Eq(s.clone(), Value::from_u64(k, 3))).bit(0);
        let mut acc = dflt;
        for (s, k, i) in [(&y, 2, 3), (&x, 1, 3), (&x, 6, 2), (&x, 1, 1), (&x, 5, 0)] {
            let sel = eq(&mut d, s, k);
            acc = d.add_value(CellKind::Mux { sel, f: acc, t: v[i].clone() });
        }
        d.add_output("o", acc);
        let nin: usize = d.ports.iter().filter(|p| p.dir == wir::PortDir::Input).map(|p| p.width).sum();
        let before: Vec<Vec<bool>> = (0..1u32 << nin).map(|m| eval(&d, &(0..nin).map(|i| m >> i & 1 == 1).collect::<Vec<_>>())).collect();
        assert_eq!(parallel_mux(&mut d), 1);
        for (m, b) in before.iter().enumerate() {
            let ins: Vec<bool> = (0..nin).map(|i| m >> i & 1 == 1).collect();
            assert_eq!(&eval(&d, &ins), b, "入力 {m:#x}");
        }
    }

    /// 上位のビットがどの腕でも 0 で、`clean` が外側の Mux の入力を定数 0 に置き換えた連鎖も並列にする。
    /// `bad` なら内側の 1 つの腕だけ上位のビットを 1 にする（外側の 0 とは違うので、そこで連鎖を切る）。
    fn const_bits_chain(bad: bool) -> (Design, usize) {
        let mut d = Design::new("t");
        let x = d.add_input("x", 3);
        let v: Vec<Value> = (0..4).map(|i| d.add_input(format!("v{i}"), 2)).collect();
        let dflt = d.add_input("d", 2);
        let ext = |v: &Value, top: Net| Value::new(vec![v.bit(0), v.bit(1), top]);
        let mut acc = ext(&dflt, Net::Zero);
        for (i, k) in [5u64, 1, 6, 2].into_iter().enumerate() {
            let sel = d.add_value(CellKind::Eq(x.clone(), Value::from_u64(k, 3))).bit(0);
            let top = if bad && i == 1 { Net::One } else { Net::Zero };
            let m = d.add(CellKind::Mux { sel, f: acc.clone(), t: ext(&v[i], top) });
            acc = Value::new(vec![Net::Cell(m, 0), Net::Cell(m, 1), Net::Zero]);
        }
        d.add_output("o", Value::new(vec![acc.bit(0), acc.bit(1)]));
        let nin: usize = d.ports.iter().filter(|p| p.dir == wir::PortDir::Input).map(|p| p.width).sum();
        (d, nin)
    }

    #[test]
    fn chain_with_const_bits() {
        for bad in [false, true] {
            let (mut d, nin) = const_bits_chain(bad);
            let before: Vec<Vec<bool>> =
                (0..1u32 << nin).map(|m| eval(&d, &(0..nin).map(|i| m >> i & 1 == 1).collect::<Vec<_>>())).collect();
            // bad: 外側の 2 つの腕（6・2）は 3 つに満たないので変えない
            assert_eq!(parallel_mux(&mut d), if bad { 0 } else { 1 }, "bad={bad}");
            for (m, b) in before.iter().enumerate() {
                let ins: Vec<bool> = (0..nin).map(|i| m >> i & 1 == 1).collect();
                assert_eq!(&eval(&d, &ins), b, "bad={bad} 入力 {m:#x}");
            }
        }
    }
}
