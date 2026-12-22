//! 多項の加算の連鎖を木にする。
//!
//! `a + b + c + d + e` はフロントで左から `(((a + b) + c) + d) + e` の Add の連鎖になる。
//! 桁上げの連鎖（ALU）を 4 段つなぐので、段数は項の数に比例する。
//! 途中の和がほかで使われていなければ、足す順は自由（2^w の剰余で結合・交換できる）なので、
//! 早く決まる項どうしから足す（ハフマン符号と同じ組み方）。項がそろう時刻が同じなら釣り合った木になる。

use std::collections::{BinaryHeap, HashMap};

use wir::{CellId, CellKind, Design, Net, Value};

/// セルの出力の段数の見積もり（加算 2、そのほかの組合せセル 1、順序セル・入力 0）。
fn levels(d: &Design) -> Vec<u32> {
    let n = d.cells.len();
    let mut lv = vec![u32::MAX; n];
    for root in 0..n {
        if lv[root] != u32::MAX {
            continue;
        }
        // 反復の深さ優先（組合せループはないとする。あれば途中の値で打ち切る）
        let mut stack = vec![(root, false)];
        while let Some((c, ready)) = stack.pop() {
            if lv[c] != u32::MAX && !ready {
                continue;
            }
            let kind = &d.cells[c].kind;
            if kind.is_sequential_or_source() {
                lv[c] = 0;
                continue;
            }
            let mut ins: Vec<usize> = Vec::new();
            kind.for_each_input(|net| {
                if let Net::Cell(x, _) = net {
                    ins.push(x.index());
                }
            });
            if ready {
                let m = ins.iter().map(|&x| if lv[x] == u32::MAX { 0 } else { lv[x] }).max().unwrap_or(0);
                let cost = match kind {
                    CellKind::Add(..) | CellKind::Sub(..) => 2,
                    CellKind::Buf(_) => 0,
                    _ => 1,
                };
                lv[c] = m + cost;
                continue;
            }
            lv[c] = u32::MAX - 1; // 処理中
            stack.push((c, true));
            for x in ins {
                if lv[x] == u32::MAX {
                    stack.push((x, false));
                }
            }
        }
    }
    lv
}

/// `v` がセル `c` の出力をそのまま全部並べたものなら c を返す。
fn whole_output(v: &Value) -> Option<CellId> {
    let Net::Cell(c, 0) = v.bit(0) else { return None };
    v.iter().enumerate().all(|(i, n)| *n == Net::Cell(c, i as u32)).then_some(c)
}

/// 木にした連鎖の数を返す。
pub fn balance_adds(d: &mut Design) -> usize {
    let n = d.cells.len();
    // 各セルの出力を参照している数（セルの入力と出力ポート）
    let mut refs = vec![0u32; n];
    for c in &d.cells {
        let mut seen: Vec<usize> = Vec::new();
        c.kind.for_each_input(|net| {
            if let Net::Cell(x, _) = net
                && !seen.contains(&x.index())
            {
                seen.push(x.index());
            }
        });
        for x in seen {
            refs[x] += 1;
        }
    }
    for v in d.outputs.values() {
        for net in v.iter() {
            if let Net::Cell(x, _) = net {
                refs[x.index()] += 1;
            }
        }
    }
    let lv = levels(d);
    // 連鎖の途中（ほかの Add だけが使う Add）か
    let inner = |d: &Design, v: &Value| -> Option<CellId> {
        let c = whole_output(v)?;
        let CellKind::Add(a, _) = &d.cells[c.index()].kind else { return None };
        (refs[c.index()] == 1 && a.width() == v.width()).then_some(c)
    };
    // 根: 途中でない Add
    let mut is_inner = vec![false; n];
    for c in 0..n {
        if let CellKind::Add(a, b) = &d.cells[c].kind {
            for v in [a, b] {
                if let Some(x) = inner(d, v) {
                    is_inner[x.index()] = true;
                }
            }
        }
    }
    let mut count = 0;
    for root in 0..n {
        if is_inner[root] || !matches!(d.cells[root].kind, CellKind::Add(..)) {
            continue;
        }
        // 項を集める
        let mut terms: Vec<(u32, Value)> = Vec::new();
        let mut stack = vec![root];
        let mut members = 0;
        while let Some(c) = stack.pop() {
            members += 1;
            let CellKind::Add(a, b) = d.cells[c].kind.clone() else { unreachable!() };
            for v in [a, b] {
                match inner(d, &v) {
                    Some(x) => stack.push(x.index()),
                    None => {
                        let t = v.iter().filter_map(|net| if let Net::Cell(x, _) = net { Some(lv[x.index()]) } else { None }).max().unwrap_or(0);
                        terms.push((t, v));
                    }
                }
            }
        }
        if members < 2 {
            continue;
        }
        let w = terms[0].1.width();
        // 早い 2 つを足して戻す（同じ時刻なら入った順）
        let mut heap: BinaryHeap<std::cmp::Reverse<(u32, usize)>> = BinaryHeap::new();
        let mut vals: HashMap<usize, Value> = HashMap::new();
        for (i, (t, v)) in terms.into_iter().enumerate() {
            heap.push(std::cmp::Reverse((t, i)));
            vals.insert(i, v);
        }
        let mut next = vals.len();
        while heap.len() > 2 {
            let std::cmp::Reverse((t1, i1)) = heap.pop().unwrap();
            let std::cmp::Reverse((t2, i2)) = heap.pop().unwrap();
            let s = d.add(CellKind::Add(vals.remove(&i1).unwrap(), vals.remove(&i2).unwrap()));
            vals.insert(next, Value::new((0..w as u32).map(|b| Net::Cell(s, b)).collect()));
            heap.push(std::cmp::Reverse((t1.max(t2) + 2, next)));
            next += 1;
        }
        let std::cmp::Reverse((_, i1)) = heap.pop().unwrap();
        let std::cmp::Reverse((_, i2)) = heap.pop().unwrap();
        d.cells[root].kind = CellKind::Add(vals.remove(&i1).unwrap(), vals.remove(&i2).unwrap());
        count += 1;
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(d: &Design, ins: &[u64], v: &Value, w: usize) -> u64 {
        let net = |n: &Net| -> u64 {
            match n {
                Net::One => 1,
                Net::Cell(c, b) => (cell(d, ins, *c, w) >> b) & 1,
                _ => 0,
            }
        };
        v.iter().enumerate().map(|(i, n)| net(n) << i).sum()
    }
    fn cell(d: &Design, ins: &[u64], c: CellId, w: usize) -> u64 {
        match &d.cell(c).kind {
            CellKind::Input { port } => ins[*port],
            CellKind::Add(a, b) => (eval(d, ins, a, w) + eval(d, ins, b, w)) & ((1 << w) - 1),
            CellKind::Xor(a, b) => eval(d, ins, a, w) ^ eval(d, ins, b, w),
            k => panic!("{k:?}"),
        }
    }
    fn depth(d: &Design, v: &Value) -> usize {
        match whole_output(v).map(|c| &d.cell(c).kind) {
            Some(CellKind::Add(a, b)) => 1 + depth(d, a).max(depth(d, b)),
            _ => 0,
        }
    }

    /// (((a + b) + c) + d) + 遅い項 は ((a + b) + (c + d)) + 遅い項 になり（加算の深さ 4 → 3）、値は変わらない
    #[test]
    fn chain_becomes_tree() {
        let mut d = Design::new("t");
        let x: Vec<Value> = (0..6).map(|i| d.add_input(format!("x{i}"), 8)).collect();
        // 3 段の論理を通る遅い項
        let mut late = x[4].clone();
        for _ in 0..3 {
            late = d.add_value(CellKind::Xor(late, x[5].clone()));
        }
        let mut acc = x[0].clone();
        for v in [&x[1], &x[2], &x[3], &late] {
            acc = d.add_value(CellKind::Add(acc, v.clone()));
        }
        d.add_output("o", acc.clone());
        assert_eq!(depth(&d, &acc), 4);
        let cases: Vec<Vec<u64>> = (0..50u64).map(|k| (0..6).map(|i| (k * 37 + i * 101 + k * k * i) & 0xff).collect()).collect();
        let before: Vec<u64> = cases.iter().map(|c| eval(&d, c, &acc, 8)).collect();
        assert_eq!(balance_adds(&mut d), 1);
        let out = d.outputs.values().next().unwrap().clone();
        assert_eq!(depth(&d, &out), 3);
        // 遅い項は最後に足す
        let CellKind::Add(a, b) = &d.cell(whole_output(&out).unwrap()).kind else { panic!() };
        assert!(whole_output(a) == whole_output(&late) || whole_output(b) == whole_output(&late));
        for (c, e) in cases.iter().zip(before) {
            assert_eq!(eval(&d, c, &out, 8), e);
        }
    }
}
