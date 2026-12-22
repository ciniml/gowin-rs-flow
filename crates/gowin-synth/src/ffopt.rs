//! FF の最適化。

use std::collections::HashMap;

use wir::{CellId, CellKind, Design, Net, Value};

use crate::aig::{self, Blaster, LIT_FALSE, LIT_TRUE, Lit};

/// 値の変わらない FF のビットを定数にする。
///
/// 電源投入時の値（リセットがあればリセットの値。`ffmap` と同じく、なければ 0）を v とする。値が v から変わらない FF の
/// Q の使い手を定数 v につなぎ替える（FF は使い手がなくなり、あとの `clean` で消える）。
/// 初期値（init）がリセットの値と違う FF は触らない。
///
/// 帰納法で決める: 候補の FF がどれも v のままだと仮定して（Q を定数 v にして）、どの候補の次の値（CE が 0 なら保持、
/// そうでなければ D）も v になれば、候補はずっと v のまま。v にならない候補を外し、残りで確かめ直すことを、変わらなく
/// なるまで繰り返す。D が定数 v のもの、D が自分の Q のもの（保持）のほか、互いに値を保ち合う FF の組
/// （`if ok { known = 1 }` の ok が定数 0 の FF で決まるものや、リセットを D の論理に含む FF）も見つかる。
///
/// D はビットごとに AIG に展開して比べる。多ビットの Mux の一部のビットだけが `sel ? Q : Q` になっている場合
/// （`x += 4` の下位 2 ビットなど）も見つかる。
pub fn const_ffs(d: &mut Design) {
    // (Q, 値)
    let mut cand: Vec<(Net, bool)> = Vec::new();
    for (i, cell) in d.cells.iter().enumerate() {
        let id = CellId(i as u32);
        match &cell.kind {
            CellKind::Dff(ff) => {
                for b in 0..ff.d.width() {
                    let v = ff.reset.as_ref().is_some_and(|r| r.value[b]);
                    if ff.init.as_ref().is_none_or(|init| init[b] == v) {
                        cand.push((Net::Cell(id, b as u32), v));
                    }
                }
            }
            // ffmap のあとの Gowin の DFF 系（電源投入時の値は INIT。リセットの値と同じにしてある）
            CellKind::Target { prim, params, inputs, .. } if prim.starts_with("DFF") && inputs.iter().any(|(p, _)| p == "D") => {
                let v = matches!(params.get("INIT"), Some(wir::Param::Bits(b)) if b.first() == Some(&true));
                cand.push((Net::Cell(id, 0), v));
            }
            _ => {}
        }
    }
    loop {
        let t: &Design = d;
        let mut bl = Blaster::new(t);
        for &(q, v) in &cand {
            bl.bind(q, if v { LIT_TRUE } else { LIT_FALSE });
        }
        let before = cand.len();
        cand.retain(|&(q, v)| {
            let Net::Cell(id, b) = q else { return false };
            let (dn, ce) = match &t.cell(id).kind {
                CellKind::Dff(ff) => (ff.d.bit(b as usize), ff.ce),
                CellKind::Target { inputs, .. } => {
                    let get = |n: &str| inputs.iter().find(|(p, _)| p == n).map(|(_, x)| x.bit(0));
                    let Some(dn) = get("D") else { return false };
                    (dn, get("CE"))
                }
                _ => return false,
            };
            // 次の値が v でなくなる条件: CE かつ D ≠ v
            let ce = ce.map_or(LIT_TRUE, |c| bl.lit(c));
            let dl = bl.lit(dn);
            let bad = bl.aig.and(ce, if v { aig::not(dl) } else { dl });
            conj_false(&bl.aig, bad)
        });
        if cand.len() == before {
            break;
        }
    }
    let replace: HashMap<Net, Net> = cand.iter().map(|&(q, v)| (q, Net::from_bool(v))).collect();
    map_nets(d, &replace);
}

/// `l` が 0 と分かるか。反転していない AND の木をたどった葉に、0 か、x と !x の両方があれば 0。
/// 同期リセットを D と CE の論理に含む FF（CE = rst | 条件、D = !rst & …）の、次の値が変わる条件
/// `rst & !rst & …` を見つけるためのもの。
fn conj_false(g: &aig::Aig, l: Lit) -> bool {
    let mut leaves: std::collections::HashSet<Lit> = std::collections::HashSet::new();
    let mut stack = vec![l];
    let mut expanded = 0;
    while let Some(x) = stack.pop() {
        if x == LIT_FALSE || leaves.contains(&aig::not(x)) {
            return true;
        }
        if !aig::lit_compl(x)
            && expanded < 256
            && let aig::Node::And(a, b) = g.nodes[aig::lit_node(x) as usize]
        {
            expanded += 1;
            stack.push(a);
            stack.push(b);
            continue;
        }
        leaves.insert(x);
    }
    false
}

/// 同じ FF（ffmap のあとの Gowin の DFF 系で、種類・パラメータが同じ、入力が AIG で同じ）を 1 つにまとめる。
/// 複数の部品に同じ信号のパイプラインがあるとき（hdmi_hw の 3 チャネルの `de_r` など）に効く。
/// まとめた FF の次の段も同じになりうるので、変わらなくなるまで繰り返す。
pub fn merge_ffs(d: &mut Design) {
    loop {
        let mut replace: HashMap<Net, Net> = HashMap::new();
        let mut bl = Blaster::new(d);
        let mut seen: HashMap<FfKey, Net> = HashMap::new();
        for (i, cell) in d.cells.iter().enumerate() {
            let CellKind::Target { prim, params, inputs, .. } = &cell.kind else { continue };
            if !prim.starts_with("DFF") {
                continue;
            }
            // 入力はどれも AIG のリテラルで比べる（リセットの反転の Not は元の FF ごとに別のセルになっている）
            let mut ins: Vec<(String, Lit)> = inputs.iter().map(|(p, v)| (p.clone(), bl.lit(v.bit(0)))).collect();
            ins.sort();
            let key = (prim.clone(), format!("{params:?}"), ins);
            let q = Net::Cell(CellId(i as u32), 0);
            match seen.get(&key) {
                Some(&first) => {
                    replace.insert(q, first);
                }
                None => {
                    seen.insert(key, q);
                }
            }
        }
        if !map_nets(d, &replace) {
            break;
        }
    }
}

/// FF の種類・パラメータ（の文字列）・入力のリテラル。
type FfKey = (String, String, Vec<(String, Lit)>);

/// ネットをつなぎ替える。つなぎ替えたものがあれば true。
fn map_nets(d: &mut Design, replace: &HashMap<Net, Net>) -> bool {
    let mut changed = false;
    d.map_all_nets(|n| match replace.get(&n) {
        Some(&c) => {
            changed = true;
            c
        }
        None => n,
    });
    changed
}

/// D 入力が「保持」（Q を選ぶ）を含むマルチプレクサなら、クロックイネーブルに変える。
///
/// - `d = sel ? X : Q` → `ce = sel`, `d = X`
/// - `d = sel ? Q : X` → `ce = !sel`, `d = X`
/// - 既に CE がある場合は AND を取る。入れ子の if（`if a { if b { x } }`）にも効くよう繰り返す。
pub fn extract_ce(d: &mut Design) {
    for i in 0..d.cells.len() {
        let id = CellId(i as u32);
        loop {
            let CellKind::Dff(ff) = &d.cells[i].kind else { break };
            // 同期リセットは CE より優先（WIR の FF、Yosys の $sdffe、Gowin の DFFRE/DFFSE とも）なので、
            // `D = ce ? x : Q` の CE を取り出しても意味は変わらない
            let q = d.output(id);
            let Some((sel, hold_on_true, other)) = hold_mux(d, &ff.d, &q) else { break };
            let new_ce = if hold_on_true { not(d, sel) } else { sel };
            let CellKind::Dff(ff) = &d.cells[i].kind else { unreachable!() };
            let ce = match ff.ce {
                None => new_ce,
                Some(old) => and(d, old, new_ce),
            };
            let CellKind::Dff(ff) = &mut d.cells[i].kind else { unreachable!() };
            ff.d = other;
            ff.ce = Some(ce);
        }
    }
}

/// 同期リセットを FF に取り出す: `d = rst ? C : X`（C は定数）→ リセット `rst`（値 C）、`d = X`。
/// `d = rst ? X : C` は負論理のリセットにする。
///
/// リセットの型でない信号（`i_rst: input logic`）で `if i_rst { x = 0; } else { … }` と書いた FF は、リセットが D の論理に
/// 入り、シンクロナイザ（`x_w1 = x`）では 1 ビットごとに LUT が要る。DFFR・DFFS などの RESET・SET に入れれば要らない。
/// スライスの 2 つの FF は RESET・SET の入力を共有するので、[`SRST_MIN_BITS`] ビット以上の FF で使われる信号だけを取り出す。
/// CE のある FF（リセットが CE の下にある）と、初期値がリセットの値と違う FF（初期値がなければ 0 とみなす）は触らない。[`extract_ce`] より前に呼ぶ。
pub fn extract_srst(d: &mut Design) {
    // (FF, sel, C が sel = 1 の側か, C, X)
    let mut found: Vec<(usize, Net, bool, Vec<bool>, Value)> = Vec::new();
    let konst = |v: &Value| v.iter().map(|n| match n {
        Net::Zero => Some(false),
        Net::One => Some(true),
        _ => None,
    }).collect::<Option<Vec<bool>>>();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Dff(ff) = &c.kind else { continue };
        if ff.reset.is_some() || ff.ce.is_some() {
            continue;
        }
        let Net::Cell(m, 0) = ff.d.bit(0) else { continue };
        if d.output(m) != ff.d {
            continue;
        }
        let CellKind::Mux { sel, f, t } = &d.cell(m).kind else { continue };
        let (on_true, val, other) = match (konst(t), konst(f)) {
            (Some(v), None) => (true, v, f.clone()),
            (None, Some(v)) => (false, v, t.clone()),
            _ => continue,
        };
        // 電源投入時の値（ffmap はリセットの値にする）を変えない: 初期値がなければ 0 にリセットするものだけ
        if ff.init.as_ref().map_or(val.iter().any(|&b| b), |init| *init != val) {
            continue;
        }
        found.push((i, *sel, on_true, val, other));
    }
    let mut bits: HashMap<Net, usize> = HashMap::new();
    for (_, sel, _, val, _) in &found {
        *bits.entry(*sel).or_default() += val.len();
    }
    for (i, sel, on_true, value, other) in found {
        if bits[&sel] < SRST_MIN_BITS {
            continue;
        }
        let CellKind::Dff(ff) = &mut d.cells[i].kind else { unreachable!() };
        ff.reset = Some(wir::FfReset { net: sel, active_high: on_true, asynchronous: false, value });
        ff.d = other;
    }
}

/// 同期リセットに取り出す信号の、使う FF のビット数の下限（[`extract_srst`]）。
const SRST_MIN_BITS: usize = 8;

/// ビットごとにクロックイネーブルを取り出す（[`extract_ce`] の語単位では取れないもの）。
///
/// D のビットから Mux をたどり、Q のビットに行き着く条件（保持の条件）H を作る。
/// `ce = !H`（元の CE があれば AND）にして、D は Q の葉を外した Mux にする。
/// - `trap ? tval : (we ? wdata : Q)` → `ce = trap | we`、`d = trap ? tval : wdata`
/// - 一部のビットだけ書く語（`x[31:0] = w` の上位）や、カウンタの止める条件（`inh ? Q : Q + 1`）にも効く。
///
/// CE の違うビットは別の FF に分ける。保持の条件のないビットはそのまま残す。
pub fn extract_ce_bits(d: &mut Design) {
    let mut memo: HashMap<(u8, Net, Net, Net), Net> = HashMap::new();
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let n = d.cells.len();
    for i in 0..n {
        let id = CellId(i as u32);
        let CellKind::Dff(ff) = &d.cells[i].kind else { continue };
        let ff = ff.clone();
        let w = ff.d.width();
        let mut hold = Vec::with_capacity(w);
        let mut newd = Vec::with_capacity(w);
        for b in 0..w {
            let (h, r) = hold_cond(d, &mut memo, ff.d.bit(b), Net::Cell(id, b as u32), 8);
            match r {
                // どのときも保持（D = Q）は const_ffs に任せる
                None => {
                    hold.push(Net::Zero);
                    newd.push(ff.d.bit(b));
                }
                Some(r) => {
                    hold.push(h);
                    newd.push(r);
                }
            }
        }
        if hold.iter().all(|h| *h == Net::Zero) {
            continue;
        }
        // 保持の条件ごとにビットを分ける
        let mut groups: Vec<(Net, Vec<usize>)> = Vec::new();
        for (b, h) in hold.iter().enumerate() {
            match groups.iter_mut().find(|(g, _)| g == h) {
                Some((_, v)) => v.push(b),
                None => groups.push((*h, vec![b])),
            }
        }
        for (h, bits) in groups {
            let ce = if h == Net::Zero {
                ff.ce
            } else {
                let nh = mk(d, &mut memo, 1, h, Net::Zero, Net::Zero);
                Some(match ff.ce {
                    None => nh,
                    Some(old) => mk(d, &mut memo, 2, old, nh, Net::Zero),
                })
            };
            let nff = wir::FlipFlop {
                clk: ff.clk,
                posedge: ff.posedge,
                d: Value(bits.iter().map(|&b| if h == Net::Zero { ff.d.bit(b) } else { newd[b] }).collect()),
                ce,
                reset: ff.reset.as_ref().map(|r| wir::FfReset {
                    value: bits.iter().map(|&b| r.value[b]).collect(),
                    ..r.clone()
                }),
                init: ff.init.as_ref().map(|v| bits.iter().map(|&b| v[b]).collect()),
            };
            let nid = d.add(CellKind::Dff(nff));
            for (j, &b) in bits.iter().enumerate() {
                replace.insert(Net::Cell(id, b as u32), Net::Cell(nid, j as u32));
            }
        }
    }
    map_nets(d, &replace);
}

/// `n` が `q` になる条件と、`q` の葉を外した `n` を返す（`q` にしかならないなら None）。Mux だけをたどる。
fn hold_cond(d: &mut Design, memo: &mut HashMap<(u8, Net, Net, Net), Net>, n: Net, q: Net, depth: u32) -> (Net, Option<Net>) {
    if n == q {
        return (Net::One, None);
    }
    if depth == 0 {
        return (Net::Zero, Some(n));
    }
    let Some((sel, fb, tb)) = as_mux(d, n) else { return (Net::Zero, Some(n)) };
    let (hf, rf) = hold_cond(d, memo, fb, q, depth - 1);
    let (ht, rt) = hold_cond(d, memo, tb, q, depth - 1);
    if hf == Net::Zero && ht == Net::Zero {
        return (Net::Zero, Some(n));
    }
    // H = sel ? ht : hf
    let h = mk(d, memo, 3, sel, hf, ht);
    let r = match (rf, rt) {
        (None, None) => None,
        (None, Some(x)) | (Some(x), None) => Some(x),
        (Some(a), Some(b)) if a == fb && b == tb => Some(n),
        (Some(a), Some(b)) => Some(mk(d, memo, 3, sel, a, b)),
    };
    (h, r)
}

/// ネット `n` が 1 ビットの選択なら (sel, f, t)（`sel ? t : f`）を返す。Mux のほか、バイトマスクの書き込みで使う
/// `(a & ~s) | (b & s)` の形（AND・OR の入力の順は問わない）も選択と見る。
fn as_mux(d: &Design, n: Net) -> Option<(Net, Net, Net)> {
    let Net::Cell(c, k) = n else { return None };
    let k = k as usize;
    match &d.cell(c).kind {
        CellKind::Mux { sel, f, t } => Some((*sel, f.bit(k), t.bit(k))),
        CellKind::Or(x, y) => {
            let and_of = |m: Net| -> Option<(Net, Net)> {
                let Net::Cell(c, k) = m else { return None };
                match &d.cell(c).kind {
                    CellKind::And(a, b) => Some((a.bit(k as usize), b.bit(k as usize))),
                    _ => None,
                }
            };
            let not_of = |m: Net| -> Option<Net> {
                let Net::Cell(c, k) = m else { return None };
                match &d.cell(c).kind {
                    CellKind::Not(a) => Some(a.bit(k as usize)),
                    _ => None,
                }
            };
            let (x1, x2) = and_of(x.bit(k))?;
            let (y1, y2) = and_of(y.bit(k))?;
            // x = f & ~s、y = t & s（または x と y が逆）
            for (xs, ys) in [((x1, x2), (y1, y2)), ((y1, y2), (x1, x2))] {
                for (f, ns) in [(xs.0, xs.1), (xs.1, xs.0)] {
                    let Some(sv) = not_of(ns) else { continue };
                    for (t, s2) in [(ys.0, ys.1), (ys.1, ys.0)] {
                        if s2 == sv {
                            return Some((sv, f, t));
                        }
                    }
                }
            }
            None
        }
        _ => None,
    }
}

/// 1 ビットの論理（op 1: Not a、2: And a b、3: Mux a ? c : b）を、同じものは使い回して作る。
fn mk(d: &mut Design, memo: &mut HashMap<(u8, Net, Net, Net), Net>, op: u8, a: Net, b: Net, c: Net) -> Net {
    // 定数をたたむ
    match op {
        1 => match a {
            Net::Zero => return Net::One,
            Net::One => return Net::Zero,
            _ => {}
        },
        2 => {
            if a == Net::Zero || b == Net::Zero {
                return Net::Zero;
            }
            if a == Net::One {
                return b;
            }
            if b == Net::One || a == b {
                return a;
            }
        }
        _ => {
            if a == Net::One || b == c {
                return c;
            }
            if a == Net::Zero {
                return b;
            }
            if b == Net::Zero && c == Net::One {
                return a;
            }
            if b == Net::Zero {
                return mk(d, memo, 2, a, c, Net::Zero);
            }
            if c == Net::Zero {
                let na = mk(d, memo, 1, a, Net::Zero, Net::Zero);
                return mk(d, memo, 2, na, b, Net::Zero);
            }
        }
    }
    if let Some(&r) = memo.get(&(op, a, b, c)) {
        return r;
    }
    let kind = match op {
        1 => CellKind::Not(a.into()),
        2 => CellKind::And(a.into(), b.into()),
        _ => CellKind::Mux { sel: a, f: b.into(), t: c.into() },
    };
    let r = d.add_value(kind).bit(0);
    memo.insert((op, a, b, c), r);
    r
}

/// `v` が `Q` を一方の入力とする Mux の出力全体なら (sel, Q 側が t か, もう一方) を返す。
fn hold_mux(d: &Design, v: &Value, q: &Value) -> Option<(Net, bool, Value)> {
    let Net::Cell(c, 0) = v.bit(0) else { return None };
    if d.output(c) != *v {
        return None;
    }
    let CellKind::Mux { sel, f, t } = &d.cell(c).kind else { return None };
    if f == q {
        Some((*sel, false, t.clone()))
    } else if t == q {
        Some((*sel, true, f.clone()))
    } else {
        None
    }
}

fn not(d: &mut Design, a: Net) -> Net {
    match a {
        Net::Zero => Net::One,
        Net::One => Net::Zero,
        _ => d.add_value(CellKind::Not(a.into())).bit(0),
    }
}

fn and(d: &mut Design, a: Net, b: Net) -> Net {
    d.add_value(CellKind::And(a.into(), b.into())).bit(0)
}

/// CE を D の論理に入れる: D = CE ? D : Q にして CE を外す。
///
/// D のどのビットも LUT にならないもの（定数・FF・メモリ・入力・プリミティブの出力）なら、配置で FF の前に素通しの LUT が
/// 要る（GW2A・GW1N の FF の D は同じ LC の LUT からしか入らない）。CE がこの FF にしか使われていなければ、CE の論理と
/// D を選ぶ Mux を 1 つの LUT にでき、素通しの LUT が要らなくなる（dcache の valid の 256 ビット: D = 1、CE = 番地の
/// 一致 & 詰める）。CE の論理が大きくても、素通しの LUT の代わりに Mux の LUT が 1 つ増えるだけなので数は増えない。
pub fn fold_ce(d: &mut Design) {
    let mut uses: HashMap<Net, usize> = HashMap::new();
    for c in &d.cells {
        c.kind.for_each_input(|n| *uses.entry(n).or_insert(0) += 1);
    }
    for o in d.outputs.values() {
        for n in o.iter() {
            *uses.entry(*n).or_insert(0) += 1;
        }
    }
    let needs_pass = |d: &Design, n: Net| match n {
        Net::Zero | Net::One => true,
        // パッドの値を取り込む FF は IO の中に入れる（CE も IO ロジックにある）ので触らない
        Net::Cell(c, _) => match &d.cells[c.index()].kind {
            CellKind::Target { prim, .. } => !prim.contains("BUF"),
            k => matches!(k, CellKind::Dff(_) | CellKind::Mem(_) | CellKind::Input { .. }),
        },
        Net::Undef => false,
    };
    let n = d.cells.len();
    for i in 0..n {
        let CellKind::Dff(ff) = &d.cells[i].kind else { continue };
        let Some(ce) = ff.ce else { continue };
        if !matches!(ce, Net::Cell(..)) || uses.get(&ce).copied().unwrap_or(0) != 1 {
            continue;
        }
        if !ff.d.iter().all(|b| needs_pass(d, *b)) {
            continue;
        }
        let w = ff.d.width();
        let q = Value((0..w).map(|b| Net::Cell(CellId(i as u32), b as u32)).collect());
        let dv = ff.d.clone();
        let nd = d.add_value(CellKind::Mux { sel: ce, f: q, t: dv });
        let CellKind::Dff(ff) = &mut d.cells[i].kind else { unreachable!() };
        ff.d = nd;
        ff.ce = None;
    }
}
