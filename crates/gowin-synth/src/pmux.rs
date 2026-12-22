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

/// `v` がセル `c` の出力をそのまま全部並べたものなら c を返す。
fn whole_output(v: &Value) -> Option<CellId> {
    let Net::Cell(c, 0) = v.bit(0) else { return None };
    v.iter().enumerate().all(|(i, n)| *n == Net::Cell(c, i as u32)).then_some(c)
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
            match whole_output(f) {
                Some(m) if matches!(&d.cells[m.index()].kind, CellKind::Mux { f: f2, .. } if f2.width() == f.width()) => cur = m,
                _ => break f.clone(),
            }
        };
        if arms.len() < MIN_ARMS {
            continue;
        }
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
}
