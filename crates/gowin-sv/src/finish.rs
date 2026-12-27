//! 下ろした後の仕上げ: 階層をまたいだ定数の畳み込み、使わない上位のビットの切り捨て、ラッチ・多重駆動・駆動なしの検出。

use std::collections::HashMap;

use anyhow::{Result, bail};
use wir::{CellId, CellKind, Design, FfReset, FlipFlop, Net, Value};

use crate::build::{Bits, Build};

/// 使われていれば問題になる場所に置く印のセルの名前（後ろに説明の番号）。
pub const MARK: &str = "$mark";
/// 印の説明の先頭: 駆動のない信号（失敗にはせず、x として続ける）。
pub const UNDRIVEN: &str = "undriven:";

pub fn finish(mut d: Design, marks: &[String]) -> Result<Design> {
    wir::clean::clean(&mut d);
    simplify(&mut d);
    // 残った印
    let mut undriven = Vec::new();
    let mut bad = Vec::new();
    let mut to_x = Vec::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Target { prim, .. } = &c.kind else { continue };
        let Some(k) = prim.strip_prefix(MARK).and_then(|k| k.parse::<usize>().ok()) else { continue };
        match marks[k].strip_prefix(UNDRIVEN) {
            Some(n) => undriven.push(n.to_string()),
            None => bad.push(marks[k].clone()),
        }
        to_x.push(Net::Cell(CellId(i as u32), 0));
    }
    if !bad.is_empty() {
        bad.sort();
        bad.dedup();
        bail!("{}", bad.join("\n"));
    }
    if !undriven.is_empty() {
        undriven.sort();
        undriven.dedup();
        let n = undriven.len();
        undriven.truncate(10);
        eprintln!("SV: 駆動のない信号が {n} 個ある（x とする）: {}{}", undriven.join(", "), if n > 10 { " …" } else { "" });
        let to_x: std::collections::HashSet<Net> = to_x.into_iter().collect();
        d.map_all_nets(|n| if to_x.contains(&n) { Net::Undef } else { n });
        wir::clean::clean(&mut d);
        simplify(&mut d);
    }
    wir::clean::trim_unused_msbs(&mut d);
    wir::clean::clean(&mut d);
    break_word_loops(&mut d)?;
    // 同じ式をまとめる。モジュールごとに書いた `!rst_n` が 1 つのネットになり、合成が同期リセットとして取り出せる
    // （使う FF の数で決めるため）。使う幅の違うものを 1 つにしないように、上位のビットを切った後で行う
    wir::clean::cse(&mut d);
    wir::clean::clean(&mut d);
    sync_resets(&mut d);
    Ok(d)
}

/// 同期リセットに取り出す信号の、使う FF のビット数の下限（gowin-synth の `extract_srst` と同じ。スライスの 2 つの FF は
/// リセットの入力を共有するので、少ない FF だけで使う信号を取り出すと詰め込みが悪くなる）。
const SRST_MIN_BITS: usize = 8;

/// 同期リセットをビットごとに取り出す: `d[i] = rst ? 定数 : x` → リセット `rst`（値は定数）、`d[i] = x`。
///
/// gowin-synth も語の全体が定数のものは取り出すが、初期値のない FF を 0 で始まるとみなす（Veryl の決まり）ので、1 にするリセットは
/// 取り出さない。SV では初期値のない FF は不定なので、どちらの値でもよい。`{x, 31'b0}` のように一部のビットだけが定数の
/// 代入もあるので、ビットごとに見て、リセットの違うビットは別の FF に分ける。
/// 同じ値にする条件が続くもの（`rst ? 0 : cnt == N ? 0 : cnt + 1`）は OR して 1 本にする（残る和がそのまま ALU に載る）。
/// 初期値がリセットの値と違うビットは触らない（Gowin の FF は電源投入時にリセットの値になる）。
fn sync_resets(d: &mut Design) {
    /// D のビットの先頭に続く、同じ値にする選択。
    struct Chain {
        value: bool,
        /// (選択の信号, 正論理か)
        sels: Vec<(Net, bool)>,
        /// `rest[k]`: 選択を k + 1 個外した残り
        rest: Vec<Net>,
    }
    let chain = |d: &Design, mut n: Net, init: Option<bool>| {
        let mut r = Chain { value: false, sels: Vec::new(), rest: Vec::new() };
        while let Net::Cell(c, k) = n
            && let CellKind::Mux { sel, f, t } = &d.cell(c).kind
        {
            let (f, t) = (f.bit(k as usize), t.bit(k as usize));
            let (high, v, x) = match (t.as_const(), f.as_const()) {
                (Some(v), None) => (true, v, f),
                (None, Some(v)) => (false, v, t),
                _ => break,
            };
            if x == Net::Undef || init.is_some_and(|i| i != v) || (!r.sels.is_empty() && r.value != v) {
                break;
            }
            r.value = v;
            r.sels.push((*sel, high));
            r.rest.push(x);
            n = x;
        }
        r
    };
    let mut found: Vec<(usize, Vec<Chain>)> = Vec::new();
    let mut count: HashMap<Vec<(Net, bool)>, usize> = HashMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Dff(ff) = &c.kind else { continue };
        if ff.reset.is_some() || ff.ce.is_some() {
            continue;
        }
        let r: Vec<Chain> = (0..ff.d.width()).map(|k| chain(d, ff.d.bit(k), ff.init.as_ref().map(|v| v[k]))).collect();
        for c in &r {
            for n in 1..=c.sels.len() {
                *count.entry(c.sels[..n].to_vec()).or_default() += 1;
            }
        }
        found.push((i, r));
    }
    let mut nets: HashMap<Vec<(Net, bool)>, (Net, bool)> = HashMap::new();
    let mut map: HashMap<Net, Net> = HashMap::new();
    for (i, r) in found {
        let CellKind::Dff(ff) = d.cells[i].kind.clone() else { unreachable!() };
        // リセットの同じビットをまとめる
        let mut groups: Vec<(&[(Net, bool)], Vec<usize>)> = Vec::new();
        for (k, c) in r.iter().enumerate() {
            let n = (1..=c.sels.len()).rev().find(|n| count[&c.sels[..*n]] >= SRST_MIN_BITS).unwrap_or(0);
            match groups.iter_mut().find(|g| g.0 == &c.sels[..n]) {
                Some(g) => g.1.push(k),
                None => groups.push((&c.sels[..n], vec![k])),
            }
        }
        if groups.iter().all(|g| g.0.is_empty()) {
            continue;
        }
        let whole = groups.len() == 1;
        for (sels, bits) in groups {
            let n = sels.len();
            let reset = (n > 0).then(|| {
                let (net, active_high) = *nets.entry(sels.to_vec()).or_insert_with(|| match sels {
                    [one] => *one,
                    _ => {
                        let or = sels.iter().fold(None, |acc: Option<Net>, (s, high)| {
                            let s = if *high { *s } else { d.add_value(CellKind::Not(Value::from(*s))).bit(0) };
                            Some(acc.map_or(s, |a| d.add_value(CellKind::Or(Value::from(a), Value::from(s))).bit(0)))
                        });
                        (or.unwrap(), true)
                    }
                });
                FfReset { net, active_high, asynchronous: false, value: bits.iter().map(|&k| r[k].value).collect() }
            });
            let kind = CellKind::Dff(FlipFlop {
                d: Value(bits.iter().map(|&k| if n > 0 { r[k].rest[n - 1] } else { ff.d.bit(k) }).collect()),
                reset,
                init: ff.init.as_ref().map(|v| bits.iter().map(|&k| v[k]).collect()),
                ..ff.clone()
            });
            if whole {
                d.cells[i].kind = kind;
                break;
            }
            let id = d.add(kind);
            for (j, &k) in bits.iter().enumerate() {
                map.insert(Net::Cell(CellId(i as u32), k as u32), Net::Cell(id, j as u32));
            }
        }
    }
    d.map_all_nets(|n| *map.get(&n).unwrap_or(&n));
    wir::clean::cse(d);
    wir::clean::clean(d);
}

/// 定数の入力で決まるセルを畳む（モジュールの入力に定数をつないだものなど。式の中の定数は下ろすときに畳んである）。
fn simplify(d: &mut Design) {
    for _ in 0..200 {
        let mut b = Build { d: std::mem::take(d) };
        let mut map: HashMap<Net, Net> = HashMap::new();
        let mut changed = false;
        for i in 0..b.d.cells.len() {
            let id = CellId(i as u32);
            let kind = b.d.cells[i].kind.clone();
            let n = b.d.cells.len();
            let out: Bits = match &kind {
                CellKind::Mux { sel, f, t } => {
                    // 選択の鎖の幅を変えない（合成が鎖を見つけられるように）。両側が同じビットだけを通す
                    match sel.as_const() {
                        Some(true) => t.0.clone(),
                        Some(false) => f.0.clone(),
                        None if *sel == Net::Undef => f.0.clone(),
                        None => (0..f.width()).map(|k| if f.bit(k) == t.bit(k) { f.bit(k) } else { Net::Cell(id, k as u32) }).collect(),
                    }
                }
                CellKind::Not(a) => b.not(&a.0),
                CellKind::And(x, y) => b.bitwise('&', &x.0, &y.0),
                CellKind::Or(x, y) => b.bitwise('|', &x.0, &y.0),
                CellKind::Xor(x, y) => b.bitwise('^', &x.0, &y.0),
                CellKind::Add(x, y) => b.addv(&x.0, &y.0),
                CellKind::Sub(x, y) => b.subv(&x.0, &y.0),
                CellKind::Mul(x, y) => b.mulv(&x.0, &y.0),
                CellKind::Eq(x, y) => vec![b.eq(&x.0, &y.0)],
                CellKind::Lt { a, b: c, signed } => vec![b.lt(&a.0, &c.0, *signed)],
                CellKind::ReduceAnd(x) => vec![b.reduce_and(&x.0)],
                CellKind::ReduceOr(x) => vec![b.reduce_or(&x.0)],
                CellKind::ReduceXor(x) => vec![b.reduce_xor(&x.0)],
                CellKind::Mem(m) => {
                    if m.writes.iter().any(|w| w.en.iter().all(|e| *e == Net::Zero)) {
                        let mut m = m.clone();
                        m.writes.retain(|w| w.en.iter().any(|e| *e != Net::Zero));
                        b.d.cells[i].kind = CellKind::Mem(m);
                        changed = true;
                    }
                    continue;
                }
                _ => continue,
            };
            if b.d.cells.len() == n + 1 && b.d.cells[n].kind == kind {
                b.d.cells.truncate(n);
                continue;
            }
            for (k, x) in out.into_iter().enumerate() {
                let old = Net::Cell(id, k as u32);
                if x != old {
                    map.insert(old, x);
                }
            }
        }
        *d = b.d;
        let resolve = |n: Net| {
            let mut n = n;
            for _ in 0..1000 {
                match map.get(&n) {
                    Some(x) => n = *x,
                    None => break,
                }
            }
            n
        };
        d.map_all_nets(|n| {
            let r = resolve(n);
            changed |= r != n;
            r
        });
        wir::clean::clean(d);
        if !changed {
            return;
        }
    }
}

/// 語の単位では輪に見えても、ビットごとに見ればつながっていないもの（`c[i+1] = f(c[i])` を 1 つの選択にまとめたなど）を、
/// ビットごとのセルに分ける。分けても残る輪は、組合せループかラッチ。
fn break_word_loops(d: &mut Design) -> Result<()> {
    while let Some(cycle) = wir::check::find_comb_loop(d) {
        let mut map: HashMap<Net, Net> = HashMap::new();
        for id in &cycle {
            let kind = d.cell(*id).kind.clone();
            let w = d.cell(*id).output_width(d);
            if w < 2 {
                continue;
            }
            let one = |v: &Value, i: usize| Value::from(v.bit(i));
            for i in 0..w {
                let k = match &kind {
                    CellKind::Mux { sel, f, t } => CellKind::Mux { sel: *sel, f: one(f, i), t: one(t, i) },
                    CellKind::And(a, b) => CellKind::And(one(a, i), one(b, i)),
                    CellKind::Or(a, b) => CellKind::Or(one(a, i), one(b, i)),
                    CellKind::Xor(a, b) => CellKind::Xor(one(a, i), one(b, i)),
                    CellKind::Not(a) => CellKind::Not(one(a, i)),
                    _ => break,
                };
                map.insert(Net::Cell(*id, i as u32), d.add_value(k).bit(0));
            }
        }
        if map.is_empty() {
            let mut names: Vec<&String> = d
                .names
                .iter()
                .filter(|(_, v)| v.iter().any(|n| matches!(n, Net::Cell(c, _) if cycle.contains(c))))
                .map(|(n, _)| n)
                .collect();
            names.truncate(8);
            let names: Vec<&str> = names.into_iter().map(String::as_str).collect();
            bail!(
                "組合せ回路が自分の値に戻っている: {}（代入しない場合のある変数はラッチになる。ラッチは使えない）",
                if names.is_empty() { "名前のない信号".to_string() } else { names.join(", ") }
            );
        }
        d.map_all_nets(|n| *map.get(&n).unwrap_or(&n));
        wir::clean::clean(d);
    }
    Ok(())
}
