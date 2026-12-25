//! 積と和の組み合わせ（`a * b + c`、`a * b - c * d`、`acc += a * b`）を DSP の積和（MULTALU18X18・MULTADDALU18X18）にする。
//! [`crate::mul`] の前に動かす（ここで使わなかった乗算はそのあと MULT9X9・MULT18X18 などになる）。
//! GW5A（[`SynthOptions::dsp5a_tiles`]）では、積 1 つの和を MULTALU27X18 に、符号付き 12x12 に収まる積ちょうど 2 つでほかの項の
//! ない和を MULTADDALU12X12 にする（[`build5a`]）。積 3 つ以上か、12x12 に収まらない積 2 つの和は MULTALU27X18 の鎖にする
//! （[`build5a_chain`]）。タイルが足りなければ、積を 1 つ残してほかを C に回す。
//!
//! **和の木**: 幅 w（≤ 54）の `Add`・`Sub` から、使い道がその和だけの同じ幅の `Add`・`Sub`・`Mul` をたどり、符号付きの項の並びにする。
//! 積の項は、両方の入力の意味のある幅が 18 ビット以下（[`crate::mul`] と同じ判定）のもの。積が 1 つなら MULTALU18X18、
//! 2 つなら MULTADDALU18X18。3 つ以上なら演算子の鎖（CASO → CASI）でつなぐ（[`build_chain`]。マクロが 1 つしか空いていなければ
//! 2 つまで使い、残りはほかの項）。ほかの項は 1 つの値 C にまとめる（足し引きの
//! セルを作る）。DSP の結果は 54 ビットで、和の下位 w ビットだけ使うので、C の上位を 0 で埋めてよい。
//! - MULTALU18X18 はモード 0（ACC ± A*B ± C。ACCLOAD = 0 なら ACC は 0）。CASI を足すモード 1 は鎖の途中・最後だけで使う
//!   （鎖でなければ前のマクロの出力が入ってしまうことがある。`gowin-place` の dsp.rs）
//! - MULTADDALU18X18 はモード 0（A0*B0 ± A1*B1 ± C）。累算はモード 1（ACC + A0*B0 ± A1*B1。C は使えない）。
//!   1 つ目の積は足すものでなければならない（両方引くなら 2 つ目はほかの項にする）
//!
//! **累算**: 和の木の根の出力の使い道が FF だけ（FF の D = 和）で、項の 1 つがその FF の Q なら、出力のレジスタ（OUT_REG）に
//! FF を取り込み、その項を ACC にする（ACCLOAD = 1）。項が `sel ? 0 : Q`（またはその逆）の形なら ACCLOAD = !sel。
//! FF の D が `sel ? 0 : 和` なら（FF にリセットがないとき）DSP の RESET（同期）を sel（CE があれば sel & CE）にする。
//! 取り込める FF の条件は [`crate::dspreg`] と同じ（立ち上がり、リセット値 0、初期値 0 か不定）。
//! `clr ? a * b : acc + a * b` は前もって `a * b + (clr ? 0 : acc)` に直す（2 つの積が同じ入力のとき）。
//!
//! 前後の FF の入力・出力のレジスタへの取り込みは [`crate::dspreg`] で行う。

use std::collections::{BTreeMap, HashMap};

use wir::{CellId, CellKind, Design, FlipFlop, Net, Param, Value};

use crate::SynthOptions;
use crate::dspreg::{Ctl, ff_ctl};
use crate::mul::{Ops5a, nonzero_bits, operand_shape, preadd5a, shape5a};

/// DSP の積和の結果の幅。
const MAX_W: usize = 54;
/// MULTALU18X18・MULTADDALU18X18 が使う 9x9 の枠（マクロ 1 つ）。
pub const ALU_SLOTS: usize = 4;

/// v がセル c の出力の全ビットをそのまま並べたものなら c。
fn whole(d: &Design, v: &Value) -> Option<CellId> {
    let Net::Cell(c, 0) = v.bit(0) else { return None };
    let ok = v.iter().enumerate().all(|(i, n)| *n == Net::Cell(c, i as u32)) && d.cells[c.index()].output_width(d) == v.width();
    ok.then_some(c)
}

/// セルごとの出力のビットが参照される回数（入力・出力ポートを含む）。
fn ref_counts(d: &Design) -> HashMap<CellId, usize> {
    let mut m: HashMap<CellId, usize> = HashMap::new();
    let mut f = |n: Net| {
        if let Net::Cell(c, _) = n {
            *m.entry(c).or_default() += 1;
        }
    };
    for c in &d.cells {
        c.kind.for_each_input(&mut f);
    }
    for v in d.outputs.values() {
        v.iter().for_each(|n| f(*n));
    }
    m
}

/// v がセルの出力の下位ビットをそのまま並べたもので、そのセルの使い道がこの 1 か所だけなら、そのセル。
fn sole_prefix(refs: &HashMap<CellId, usize>, v: &Value) -> Option<CellId> {
    let Net::Cell(c, 0) = v.bit(0) else { return None };
    let ok = v.iter().enumerate().all(|(i, n)| *n == Net::Cell(c, i as u32)) && refs.get(&c).copied().unwrap_or(0) == v.width();
    ok.then_some(c)
}

/// セルごとに、参照される出力のビットの最上位 + 1。
fn used_widths(d: &Design) -> HashMap<CellId, usize> {
    let mut m: HashMap<CellId, usize> = HashMap::new();
    let mut f = |n: Net| {
        if let Net::Cell(c, b) = n {
            let e = m.entry(c).or_default();
            *e = (*e).max(b as usize + 1);
        }
    };
    for c in &d.cells {
        c.kind.for_each_input(&mut f);
    }
    for v in d.outputs.values() {
        v.iter().for_each(|n| f(*n));
    }
    m
}

/// v がセルの出力の全体で、その使い道がこの 1 か所だけなら、そのセル。
fn sole(d: &Design, refs: &HashMap<CellId, usize>, v: &Value) -> Option<CellId> {
    let c = whole(d, v)?;
    (refs.get(&c).copied().unwrap_or(0) == v.width()).then_some(c)
}

/// v が積 c（幅 k）の出力を上にゼロ拡張か符号拡張したもので、積の本当の値が k ビットに収まり、c の使い道がここだけなら
/// (c, 符号拡張か)。
fn ext_prod(d: &Design, refs: &HashMap<CellId, usize>, v: &Value) -> Option<(CellId, bool)> {
    let Net::Cell(c, 0) = v.bit(0) else { return None };
    let CellKind::Mul(a, b) = &d.cells[c.index()].kind else { return None };
    let k = a.width();
    if k == 0 || k >= v.width() || !(0..k).all(|i| v.bit(i) == Net::Cell(c, i as u32)) {
        return None;
    }
    let uses = v.iter().filter(|n| matches!(n, Net::Cell(x, _) if *x == c)).count();
    if refs.get(&c).copied().unwrap_or(0) != uses {
        return None;
    }
    let (na, sa) = operand_shape(a);
    let (nb, sb) = operand_shape(b);
    if na + nb > k {
        return None;
    }
    let hi = &v.0[k..];
    let signed = match (sa, sb) {
        (false, false) if hi.iter().all(|n| *n == Net::Zero) => false,
        (true, true) if hi.iter().all(|n| *n == v.bit(k - 1)) => true,
        _ => return None,
    };
    Some((c, signed))
}

/// 加算・減算の入力が、狭い積の出力を拡張したもの（[`ext_prod`]）なら、入力の幅の積に作り直す。SV を slang で読むと、
/// 文脈の幅より狭い積を作って上を埋める（Veryl からは入力と同じ幅の積）。和の木（[`flatten`]）は同じ幅の積しか見ない。
/// 合成の初め（[`crate::narrow`] が上が 0 の和を狭くする前）に動かす。
pub(crate) fn widen_ext_muls(d: &mut Design) {
    let refs = ref_counts(d);
    let mut any = false;
    for i in 0..d.cells.len() {
        let (CellKind::Add(x, y) | CellKind::Sub(x, y)) = &d.cells[i].kind else { continue };
        let mut ops = [x.clone(), y.clone()];
        let mut changed = false;
        for v in ops.iter_mut() {
            let Some((c, signed)) = ext_prod(d, &refs, v) else { continue };
            let CellKind::Mul(a, b) = d.cells[c.index()].kind.clone() else { unreachable!() };
            let w = v.width();
            *v = d.add_value(CellKind::Mul(a.resize(w, signed), b.resize(w, signed)));
            // 古い積はもう使わない（後の乗算の割り当てで DSP を使わないように消しておく）
            d.cells[c.index()].kind = CellKind::Buf(Value::zero(a.width()));
            changed = true;
        }
        if changed {
            any = true;
            let [x, y] = ops;
            d.cells[i].kind = match d.cells[i].kind {
                CellKind::Add(..) => CellKind::Add(x, y),
                _ => CellKind::Sub(x, y),
            };
        }
    }
    if any {
        wir::clean::clean(d);
    }
}

/// 積を DSP の積和に入れられるか（両方の入力が 18 ビット以下）。(A, 符号付きか, B, 符号付きか)
fn product(d: &Design, c: CellId, opts: &SynthOptions) -> Option<(Value, bool, Value, bool)> {
    let CellKind::Mul(a, b) = &d.cells[c.index()].kind else { return None };
    let (na, sa) = operand_shape(a);
    let (nb, sb) = operand_shape(b);
    if na == 0 || nb == 0 || na > 18 || nb > 18 || na.max(nb) < opts.dsp_min_width {
        return None;
    }
    let few = |v: &Value| v.is_const() && nonzero_bits(v) <= 2;
    if few(a) || few(b) {
        return None;
    }
    let ext = |v: &Value, n: usize, s: bool| -> Value {
        Value((0..18).map(|i| if i < n { v.bit(i) } else if s { v.bit(n - 1) } else { Net::Zero }).collect())
    };
    Some((ext(a, na, sa), sa, ext(b, nb, sb), sb))
}

/// GW5A: 積を MULTALU27X18 に入れられるか。前置加算器で作れる `(p ± q) * z` か（[`preadd5a`]）、符号付きとして片方が
/// 27 ビット、もう片方が 18 ビット以下のもの。
fn product5a(d: &Design, refs: &HashMap<CellId, usize>, c: CellId, opts: &SynthOptions) -> Option<Ops5a> {
    let CellKind::Mul(a, b) = &d.cells[c.index()].kind else { return None };
    if let Some(ops) = preadd5a(d, refs, a, b, opts, false) {
        return Some(ops);
    }
    let (na, sa) = shape5a(a, a.width());
    let (nb, sb) = shape5a(b, b.width());
    if na == 0 || nb == 0 || na.max(nb) < opts.dsp_min_width {
        return None;
    }
    let few = |v: &Value| v.is_const() && nonzero_bits(v) <= 2;
    if few(a) || few(b) {
        return None;
    }
    let (wa, wb) = (na + usize::from(!sa), nb + usize::from(!sb));
    let ((x, nx, sx), (y, ny, sy)) = if wa <= 27 && wb <= 18 {
        ((a, na, sa), (b, nb, sb))
    } else if wb <= 27 && wa <= 18 {
        ((b, nb, sb), (a, na, sa))
    } else {
        return None;
    };
    let ext = |v: &Value, n: usize, s: bool, k: usize| -> Value {
        Value((0..k).map(|i| if i < n { v.bit(i) } else if s { v.bit(n - 1) } else { Net::Zero }).collect())
    };
    Some(Ops5a { a: ext(x, nx, sx, 27), b: ext(y, ny, sy, 18), pre: None })
}

/// 積を積和に入れられるか（GW5A なら [`product5a`]、ほかは [`product`]）。
fn is_prod(d: &Design, refs: &HashMap<CellId, usize>, c: CellId, opts: &SynthOptions) -> bool {
    if opts.dsp5a_tiles > 0 { product5a(d, refs, c, opts).is_some() } else { product(d, c, opts).is_some() }
}

/// GW5A: 積が MULTADDALU12X12 の 12x12（符号付き）に収まるか。(A, B)（12 ビットに拡張）
fn small12(d: &Design, c: CellId, opts: &SynthOptions) -> Option<(Value, Value)> {
    let CellKind::Mul(a, b) = &d.cells[c.index()].kind else { return None };
    let w = a.width();
    let (na, sa) = shape5a(a, w);
    let (nb, sb) = shape5a(b, w);
    let sw = |n: usize, s: bool| n + usize::from(!s);
    if na == 0 || nb == 0 || sw(na, sa) > 12 || sw(nb, sb) > 12 || na.max(nb) < opts.dsp_min_width {
        return None;
    }
    let ext = |v: &Value, n: usize, s: bool| -> Value {
        Value((0..12).map(|i| if i < n { v.bit(i) } else if s { v.bit(n - 1) } else { Net::Zero }).collect())
    };
    Some((ext(a, na, sa), ext(b, nb, sb)))
}

/// 2 つの乗算が同じ入力か（順番は問わない）。
fn same_mul(d: &Design, x: CellId, y: CellId) -> bool {
    match (&d.cells[x.index()].kind, &d.cells[y.index()].kind) {
        (CellKind::Mul(a, b), CellKind::Mul(c, e)) => (a == c && b == e) || (a == e && b == c),
        _ => false,
    }
}

#[derive(Clone, Debug)]
enum Term {
    Prod(CellId),
    Other(Value),
}

/// 和の木を項に分ける（sign: true なら引く）。
fn flatten(d: &Design, refs: &HashMap<CellId, usize>, v: &Value, neg: bool, opts: &SynthOptions, out: &mut Vec<(bool, Term)>) {
    if let Some(c) = sole(d, refs, v) {
        match &d.cells[c.index()].kind {
            CellKind::Add(x, y) => {
                flatten(d, refs, x, neg, opts, out);
                flatten(d, refs, y, neg, opts, out);
                return;
            }
            CellKind::Sub(x, y) => {
                flatten(d, refs, x, neg, opts, out);
                flatten(d, refs, y, !neg, opts, out);
                return;
            }
            CellKind::Mul(..) if is_prod(d, refs, c, opts) => {
                out.push((neg, Term::Prod(c)));
                return;
            }
            _ => {}
        }
    }
    if v.iter().all(|n| *n == Net::Zero) {
        return;
    }
    out.push((neg, Term::Other(v.clone())));
}

/// `sel ? f : t` の片方が 0 で、もう片方が x なら (sel, 0 が t 側か)。下位 x の幅のビットだけを比べる（上位は使わない）。
fn zero_mux(d: &Design, refs: &HashMap<CellId, usize>, v: &Value, x: &Value) -> Option<(Net, bool)> {
    let m = sole(d, refs, v)?;
    let CellKind::Mux { sel, f, t } = &d.cells[m.index()].kind else { return None };
    let n = x.width();
    if f.width() < n {
        return None;
    }
    let z = |v: &Value| v.slice(0, n).iter().all(|n| *n == Net::Zero);
    if f.slice(0, n) == *x && z(t) {
        Some((*sel, true))
    } else if t.slice(0, n) == *x && z(f) {
        Some((*sel, false))
    } else {
        None
    }
}

/// 項 v（の下位 w ビット）が `sel ? 0 : Q` の形か（Mux が式の幅でも、Q の幅で作ってから広げたものでもよい）。
fn acc_mux(d: &Design, refs: &HashMap<CellId, usize>, v: &Value, q: &Value, w: usize) -> Option<(Net, bool)> {
    zero_mux(d, refs, v, q).or_else(|| zero_mux(d, refs, &v.slice(0, w), q))
}

fn not(d: &mut Design, n: Net) -> Net {
    match n {
        Net::Zero => Net::One,
        Net::One => Net::Zero,
        _ => d.add_value(CellKind::Not(n.into())).bit(0),
    }
}

/// FF の全ビットの制御がそろっていて取り込めるなら、その制御。
fn ff_ctl_all(ff: &FlipFlop) -> Option<Ctl> {
    let c = ff_ctl(ff, 0)?;
    (1..ff.d.width()).all(|j| ff_ctl(ff, j) == Some(c)).then_some(c)
}

/// `clr ? a * b : acc + a * b` を `a * b + (clr ? 0 : acc)` に直す（引く形も同じ）。
fn factor_mux(d: &mut Design, opts: &SynthOptions) {
    let refs = ref_counts(d);
    for i in 0..d.cells.len() {
        let CellKind::Mux { sel, f, t } = d.cells[i].kind.clone() else { continue };
        let w = f.width();
        if w > MAX_W {
            continue;
        }
        // (和の側, 積の側, 和が t 側か)
        for (s_v, p_v, s_is_t) in [(&t, &f, true), (&f, &t, false)] {
            let (Some(s), Some(p)) = (sole(d, &refs, s_v), whole(d, p_v)) else { continue };
            if !is_prod(d, &refs, p, opts) {
                continue;
            }
            let CellKind::Add(x, y) = d.cells[s.index()].kind.clone() else { continue };
            let (prod_v, other) = match (whole(d, &x), whole(d, &y)) {
                (Some(m), _) if same_mul(d, m, p) => (x.clone(), y.clone()),
                (_, Some(m)) if same_mul(d, m, p) => (y.clone(), x.clone()),
                _ => continue,
            };
            let z = Value::zero(w);
            let (mf, mt) = if s_is_t { (z, other) } else { (other, z) };
            let m = d.add_value(CellKind::Mux { sel, f: mf, t: mt });
            d.cells[i].kind = CellKind::Add(prod_v, m);
            break;
        }
    }
    wir::clean::clean(d);
}

/// 和の木を積和にする。使った 9x9 の枠の数を返す。
pub fn map_muladd(d: &mut Design, opts: &SynthOptions, slots: usize) -> usize {
    if !opts.dsp || !opts.dsp_alu {
        return 0;
    }
    // GW5A は MULTALU27X18 か MULTADDALU12X12（`slots` はタイルの数、1 つの積和で 1 タイル）
    let g5 = opts.dsp5a_tiles > 0;
    let (unit, max_w) = if g5 { (1, MAX_W5A) } else { (ALU_SLOTS, MAX_W) };
    factor_mux(d, opts);
    let refs = ref_counts(d);
    let used_w = used_widths(d);
    // 根: Add・Sub で、使い道が同じ幅の和の木の一部（使い道がその和だけ）でないもの
    let mut child = vec![false; d.cells.len()];
    for c in &d.cells {
        if let CellKind::Add(x, y) | CellKind::Sub(x, y) = &c.kind {
            for v in [x, y] {
                if let Some(k) = sole(d, &refs, v) {
                    child[k.index()] = true;
                }
            }
        }
    }
    // FF の D がセルの出力（の下位ビット）なら、そのセル → FF
    let mut ff_of: HashMap<CellId, CellId> = HashMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        if let CellKind::Dff(ff) = &c.kind {
            if let Some(k) = sole_prefix(&refs, &ff.d) {
                ff_of.insert(k, CellId(i as u32));
            }
        }
    }
    // Mux の片方の入力がセルの出力（の下位ビット）で、使い道がその Mux だけなら、そのセル → Mux
    let mut mux_of: HashMap<CellId, CellId> = HashMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        if let CellKind::Mux { f, t, .. } = &c.kind {
            for v in [f, t] {
                if let Some(k) = sole_prefix(&refs, v) {
                    mux_of.insert(k, CellId(i as u32));
                }
            }
        }
    }
    let mut used = 0;
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let n = d.cells.len();
    for i in 0..n {
        if child[i] || used + unit > slots {
            continue;
        }
        let root = CellId(i as u32);
        let (CellKind::Add(_, _) | CellKind::Sub(_, _)) = &d.cells[i].kind else { continue };
        // 使うのは下位 w ビット（和の幅が 54 より広くても、使うビットが 54 以下ならよい）
        let w = used_w.get(&root).copied().unwrap_or(0);
        if !(2..=max_w).contains(&w) {
            continue;
        }
        let mut terms = Vec::new();
        flatten(d, &refs, &d.output(root), false, opts, &mut terms);
        let mut prods: Vec<(bool, CellId)> = Vec::new();
        let mut others: Vec<(bool, Value)> = Vec::new();
        let macros = (slots - used) / ALU_SLOTS;
        let n_prods = terms.iter().filter(|(_, t)| matches!(t, Term::Prod(_))).count();
        // 積が 3 つ以上で、マクロが 2 つ以上空いていれば鎖にする
        let chain = !g5 && n_prods >= 3 && macros >= 2;
        // GW5A は積をすべて集める（鎖にするか、1 つ残してほかを C に回すかは後で決める）
        let cap = if g5 { usize::MAX } else { 2 };
        for (neg, t) in terms {
            match t {
                Term::Prod(c) if prods.len() < cap || chain => prods.push((neg, c)),
                Term::Prod(c) => others.push((neg, d.output(c))),
                Term::Other(v) => others.push((neg, v)),
            }
        }
        if prods.is_empty() || (prods.len() == 1 && others.is_empty()) {
            continue;
        }
        if prods.len() == 2 && !chain && !g5 {
            if prods[0].0 && !prods[1].0 {
                prods.swap(0, 1);
            }
            if prods[0].0 {
                // 両方引く: 2 つ目はほかの項に
                let (neg, c) = prods.pop().unwrap();
                others.push((neg, d.output(c)));
            }
        }
        // 累算: 根の使い道が FF（D = 和、または sel ? 0 : 和）
        let mut acc: Option<(CellId, Ctl, Net, Option<Net>)> = None; // (FF, 制御, ACCLOAD, 同期の RESET)
        let fc = ff_of.get(&root).copied().map(|f| (f, None)).or_else(|| {
            // sel ? 0 : 和 → FF
            let m = *mux_of.get(&root)?;
            let f = *ff_of.get(&m)?;
            let mw = d.cells[m.index()].output_width(d);
            let (sel, zero_t) = zero_mux(d, &refs, &d.output(m), &d.output(root).slice(0, mw))?;
            Some((f, Some((sel, zero_t))))
        });
        if let Some((f, clr)) = fc {
            let CellKind::Dff(ff) = &d.cells[f.index()].kind else { unreachable!() };
            let q = d.output(f);
            // FF は使う w ビットすべて（狭い FF は上位を使わないので w が FF の幅になる）
            let q_ok = q.width() == w;
            let ctl = ff_ctl_all(ff).filter(|c| q_ok && (clr.is_none() || c.reset.is_none()));
            if let Some(ctl) = ctl {
                // 項に Q（または sel ? 0 : Q）があるか（足すもの）
                let pos = others
                    .iter()
                    .position(|(neg, v)| !neg && (v.slice(0, w) == q || acc_mux(d, &refs, v, &q, w).is_some()));
                // MULTADDALU18X18 のモード 1 は C を使えない（鎖なら最後の MULTALU18X18 のモード 1 で累算する）
                // GW5A は積 2 つでも C か MULTADDALU12X12 で累算できる
                let fits = pos.is_some_and(|_| g5 || chain || prods.len() == 1 || others.len() == 1);
                if let (Some(p), true) = (pos, fits) {
                    let (_, v) = others.remove(p);
                    let load = if v.slice(0, w) == q {
                        Net::One
                    } else {
                        let (sel, zero_t) = acc_mux(d, &refs, &v, &q, w).unwrap();
                        if zero_t { not(d, sel) } else { sel }
                    };
                    let rst = clr.map(|(sel, zero_t)| {
                        let r = if zero_t { sel } else { not(d, sel) };
                        match ctl.ce {
                            Some(ce) => d.add_value(CellKind::And(r.into(), ce.into())).bit(0),
                            None => r,
                        }
                    });
                    acc = Some((f, ctl, load, rst));
                }
            }
        }
        if chain {
            used += build_chain(d, opts, i, w, root, prods, others, acc, macros, &mut replace) * ALU_SLOTS;
            continue;
        }
        if g5 {
            let k = prods.len();
            let all_small = prods.iter().all(|p| small12(d, p.1, opts).is_some());
            // 積 2 つ: どちらも 12x12 に収まり、ほかの項がなければ MULTADDALU12X12
            let pair = k == 2 && others.is_empty() && all_small;
            // 積 3 つ以上、または 12x12 に収まらない積 2 つは、MULTALU27X18 の鎖（CASO → CASI）。タイルが足りなければ鎖にしない
            let none_small = prods.iter().all(|p| small12(d, p.1, opts).is_none());
            if !pair && (k >= 3 || (k == 2 && none_small)) && used + k <= slots {
                build5a_chain(d, &refs, opts, i, w, root, &prods, others, acc, &mut replace);
                used += k;
                continue;
            }
            // そうでなければ 12x12 に収まらない積を 1 つ MULTALU27X18 に残し、ほかの積は C に（その乗算は後の map_mul で
            // DSP にする）
            if k >= 2 && !pair {
                if let Some(j) = prods.iter().position(|p| small12(d, p.1, opts).is_none()) {
                    prods.swap(0, j);
                }
                for (neg, c) in prods.drain(1..) {
                    others.push((neg, d.output(c)));
                }
            }
            build5a(d, &refs, opts, i, w, root, &prods, others, acc, &mut replace);
            used += 1;
            continue;
        }
        // C（ほかの項の下位 w ビットをまとめる）
        let others: Vec<(bool, Value)> = others.into_iter().map(|(n, v)| (n, v.slice(0, w))).collect();
        let (c_val, c_sub) = combine(d, &others, w);
        let c54 = Value((0..MAX_W).map(|k| if k < w { c_val.bit(k) } else { Net::Zero }).collect());
        let mut params: BTreeMap<String, Param> = BTreeMap::new();
        let bit = |b: bool| Param::Bits(vec![b]);
        let mut inputs: Vec<(String, Value)> = Vec::new();
        let name;
        let prim;
        if prods.len() == 1 {
            let (neg, m) = prods[0];
            let (a, sa, b, sb) = product(d, m, opts).unwrap();
            prim = "MULTALU18X18";
            params.insert("MULTALU18X18_MODE".into(), Param::Int(0));
            params.insert("B_ADD_SUB".into(), bit(neg));
            params.insert("C_ADD_SUB".into(), bit(c_sub));
            inputs.push(("A".into(), a));
            inputs.push(("B".into(), b));
            inputs.push(("C".into(), c54));
            inputs.push(("D".into(), Value::zero(MAX_W)));
            inputs.push(("ASIGN".into(), Net::from_bool(sa).into()));
            inputs.push(("BSIGN".into(), Net::from_bool(sb).into()));
            inputs.push(("DSIGN".into(), Net::Zero.into()));
            name = format!("$muladd{i}$multalu18x18");
        } else {
            let (_, m0) = prods[0];
            let (neg1, m1) = prods[1];
            let (a0, sa0, b0, sb0) = product(d, m0, opts).unwrap();
            let (a1, sa1, b1, sb1) = product(d, m1, opts).unwrap();
            prim = "MULTADDALU18X18";
            params.insert("MULTADDALU18X18_MODE".into(), Param::Int(if acc.is_some() { 1 } else { 0 }));
            params.insert("B_ADD_SUB".into(), bit(neg1));
            params.insert("C_ADD_SUB".into(), bit(c_sub));
            inputs.push(("A0".into(), a0));
            inputs.push(("B0".into(), b0));
            inputs.push(("A1".into(), a1));
            inputs.push(("B1".into(), b1));
            inputs.push(("C".into(), c54));
            inputs.push(("ASIGN".into(), Value(vec![Net::from_bool(sa0), Net::from_bool(sa1)])));
            inputs.push(("BSIGN".into(), Value(vec![Net::from_bool(sb0), Net::from_bool(sb1)])));
            name = format!("$muladd{i}$multaddalu18x18");
        }
        let (load, clk, ce, rst, asynchronous) = match acc {
            Some((_, ctl, load, rst)) => {
                params.insert("OUT_REG".into(), bit(true));
                let (r, a) = match (rst, ctl.reset) {
                    (Some(r), _) => (r, false),
                    (None, None) => (Net::Zero, false),
                    (None, Some((n, true, a))) => (n, a),
                    (None, Some((n, false, a))) => (not(d, n), a),
                };
                (load, ctl.clk, ctl.ce.unwrap_or(Net::One), r, a)
            }
            None => (Net::Zero, Net::Zero, Net::Zero, Net::Zero, false),
        };
        params.insert("MULT_RESET_MODE".into(), Param::Str(if asynchronous { "ASYNC" } else { "SYNC" }.into()));
        inputs.push(("ACCLOAD".into(), load.into()));
        inputs.push(("CE".into(), ce.into()));
        inputs.push(("CLK".into(), clk.into()));
        inputs.push(("RESET".into(), rst.into()));
        let cell = d.add_named(
            CellKind::Target { prim: prim.into(), params, inputs, outputs: vec![("DOUT".into(), MAX_W)] },
            name,
        );
        let dout = d.output(cell);
        match acc {
            // FF の Q を DOUT に（FF は使われなくなって消える）
            Some((f, ..)) => {
                for k in 0..w {
                    replace.insert(Net::Cell(f, k as u32), dout.bit(k));
                }
            }
            None => {
                for k in 0..w {
                    replace.insert(Net::Cell(root, k as u32), dout.bit(k));
                }
            }
        }
        used += ALU_SLOTS;
    }
    d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
    wir::clean::clean(d);
    used
}

/// 累算の情報（FF, 制御, ACCLOAD, 同期の RESET）。
type Acc = Option<(CellId, Ctl, Net, Option<Net>)>;

/// GW5A の積和の結果の幅（MULTALU27X18 の DOUT）。
const MAX_W5A: usize = 48;

/// GW5A: 積和を MULTALU27X18 か MULTADDALU12X12 にする。積 1 つなら MULTALU27X18: DOUT = ACC ± A*B ± C（ADD_SUB_0 が積、ADD_SUB_1 が C の符号）。
/// ほかの項は C にまとめる（C_SEL = 1）。積 2 つ（`prods` が 2 個、ほかの項なし）なら MULTADDALU12X12 にする:
/// DOUT = ACC ± A0*B0 ± A1*B1（ADD_SUB_0・ADD_SUB_1 がそれぞれの積の符号）。
/// 累算なら出力のレジスタ（OREG）に FF を取り込み、ACC を DOUT の帰還にする
/// （ACCSEL = ACCLOAD。ACCLOAD が 1 に決まっていれば ACC_SEL = 1）。累算でなければ ACC は PRE_LOAD（0）。
#[allow(clippy::too_many_arguments)]
fn build5a(
    d: &mut Design,
    refs: &HashMap<CellId, usize>,
    opts: &SynthOptions,
    i: usize,
    w: usize,
    root: CellId,
    prods: &[(bool, CellId)],
    others: Vec<(bool, Value)>,
    acc: Acc,
    replace: &mut HashMap<Net, Net>,
) {
    let prim = if prods.len() == 2 { "multaddalu12x12" } else { "multalu27x18" };
    let cell = cell5a(d, refs, opts, format!("$muladd{i}${prim}"), w, prods, others, acc, None, false);
    replace_out(d, cell, w, root, acc, replace);
}

/// 積和の結果（DOUT の下位 w ビット）で、和の木の根（累算なら FF の Q）を置き換える（FF は使われなくなって消える）。
fn replace_out(d: &Design, cell: CellId, w: usize, root: CellId, acc: Acc, replace: &mut HashMap<Net, Net>) {
    let dout = d.output(cell);
    let src = match acc {
        Some((f, ..)) => f,
        None => root,
    };
    for k in 0..w {
        replace.insert(Net::Cell(src, k as u32), dout.bit(k));
    }
}

/// GW5A: 積の和を MULTALU27X18 の鎖（CASO → 次の CASI）にする。先頭はほかの項を C に足し、それぞれ ± 積 + CASI
/// （CASI_SEL = 1）を次へ渡す。累算は最後の DSP で行う。鎖の DSP は配置で続いたタイルに置く（`gowin-place` の dsp5a.rs）。
#[allow(clippy::too_many_arguments)]
fn build5a_chain(
    d: &mut Design,
    refs: &HashMap<CellId, usize>,
    opts: &SynthOptions,
    i: usize,
    w: usize,
    root: CellId,
    prods: &[(bool, CellId)],
    others: Vec<(bool, Value)>,
    acc: Acc,
    replace: &mut HashMap<Net, Net>,
) {
    let k = prods.len();
    let mut others = Some(others);
    let mut casi: Option<Value> = None;
    for (j, p) in prods.iter().enumerate() {
        let last = j + 1 == k;
        let name = if j == 0 { format!("$muladd{i}$multalu27x18") } else { format!("$muladd{i}_{j}$multalu27x18") };
        let o = if j == 0 { others.take().unwrap() } else { Vec::new() };
        let cell = cell5a(d, refs, opts, name, w, &[*p], o, if last { acc } else { None }, casi.take(), !last);
        if last {
            replace_out(d, cell, w, root, acc, replace);
        } else {
            casi = Some(d.output(cell).slice(MAX_W5A, MAX_W5A));
        }
    }
}

/// GW5A の積和の DSP 1 個（[`build5a`]）。`casi` があれば CASI に受けて足す（CASI_SEL = 1）。`caso` なら CASO も出力にする
/// （出力は DOUT（48 ビット）、続けて CASO（48 ビット））。
#[allow(clippy::too_many_arguments)]
fn cell5a(
    d: &mut Design,
    refs: &HashMap<CellId, usize>,
    opts: &SynthOptions,
    name: String,
    w: usize,
    prods: &[(bool, CellId)],
    others: Vec<(bool, Value)>,
    acc: Acc,
    casi: Option<Value>,
    caso: bool,
) -> CellId {
    let bit = |b: bool| Param::Bits(vec![b]);
    let mut params: BTreeMap<String, Param> = BTreeMap::new();
    let mut inputs: Vec<(String, Value)>;
    let two = prods.len() == 2;
    if two {
        debug_assert!(others.is_empty());
        let (a0, b0) = small12(d, prods[0].1, opts).unwrap();
        let (a1, b1) = small12(d, prods[1].1, opts).unwrap();
        params.insert("ADD_SUB_0".into(), bit(prods[0].0));
        params.insert("ADD_SUB_1".into(), bit(prods[1].0));
        inputs = vec![("A0".to_string(), a0), ("B0".into(), b0), ("A1".into(), a1), ("B1".into(), b1)];
    } else {
        let others: Vec<(bool, Value)> = others.into_iter().map(|(n, v)| (n, v.slice(0, w))).collect();
        let (c_val, c_sub) = combine(d, &others, w);
        let c48 = Value((0..MAX_W5A).map(|k| if k < w { c_val.bit(k) } else { Net::Zero }).collect());
        let (neg, m) = prods[0];
        let ops = product5a(d, refs, m, opts).unwrap();
        let (dv, psel, psub) = match ops.pre {
            Some((v, sub)) => (v, true, sub),
            None => (Value::zero(26), false, false),
        };
        for (k, v) in [("P_SEL", psel), ("A_SEL", false), ("P_ADDSUB", psub)] {
            params.insert(k.into(), bit(v));
        }
        params.insert("C_SEL".into(), bit(!others.is_empty()));
        params.insert("ADD_SUB_0".into(), bit(neg));
        params.insert("ADD_SUB_1".into(), bit(c_sub));
        inputs = vec![
            ("A".to_string(), ops.a),
            ("B".into(), ops.b),
            ("C".into(), c48),
            ("D".into(), dv),
            ("SIA".into(), Value::zero(27)),
        ];
        for p in ["PSEL", "ASEL", "CSEL", "PADDSUB"] {
            inputs.push((p.into(), Value::from(Net::Zero)));
        }
    }
    params.insert("CASI_SEL".into(), bit(casi.is_some()));
    inputs.push(("CASI".into(), casi.unwrap_or_else(|| Value::zero(MAX_W5A))));
    params.insert("PRE_LOAD".into(), Param::Bits(vec![false; MAX_W5A]));
    let (load, clk, ce, rst, asynchronous) = match acc {
        Some((_, ctl, load, rst)) => {
            for (s, v) in [("CLK", "CLK0"), ("CE", "CE0"), ("RESET", "RESET0")] {
                params.insert(format!("OREG_{s}"), Param::Str(v.into()));
            }
            let (r, a) = match (rst, ctl.reset) {
                (Some(r), _) => (r, false),
                (None, None) => (Net::Zero, false),
                (None, Some((n, true, a))) => (n, a),
                (None, Some((n, false, a))) => (not(d, n), a),
            };
            (load, ctl.clk, ctl.ce.unwrap_or(Net::One), r, a)
        }
        None => (Net::Zero, Net::Zero, Net::Zero, Net::Zero, false),
    };
    match load {
        Net::Zero | Net::One => params.insert("ACC_SEL".into(), bit(load == Net::One)),
        _ => params.insert("DYN_ACC_SEL".into(), Param::Str("TRUE".into())),
    };
    params.insert("MULT_RESET_MODE".into(), Param::Str(if asynchronous { "ASYNC" } else { "SYNC" }.into()));
    inputs.push(("CASISEL".into(), Value::from(Net::Zero)));
    inputs.push(("ACCSEL".into(), Value::from(if matches!(load, Net::Zero | Net::One) { Net::Zero } else { load })));
    inputs.push(("ADDSUB".into(), Value::zero(2)));
    inputs.push(("CLK".into(), Value(vec![clk, Net::Zero])));
    inputs.push(("CE".into(), Value(vec![ce, Net::Zero])));
    inputs.push(("RESET".into(), Value(vec![rst, Net::Zero])));
    let prim = if two { "MULTADDALU12X12" } else { "MULTALU27X18" };
    let mut outputs = vec![("DOUT".to_string(), MAX_W5A)];
    if caso {
        outputs.push(("CASO".into(), MAX_W5A));
    }
    d.add_named(CellKind::Target { prim: prim.into(), params, inputs, outputs }, name)
}

/// 3 つ以上の積の和を、演算子の鎖（CASO → CASI）でつないだ積和にする。使ったマクロの数を返す。
/// - 先頭: C（ほかの項）を足す。積 2 つなら MULTADDALU18X18 のモード 0、1 つなら MULTALU18X18 のモード 0
/// - 途中: 積 2 つなら MULTADDALU18X18 のモード 2（A0*B0 ± A1*B1 + CASI）、1 つなら MULTALU18X18 のモード 1（ACCLOAD = 0 で ± A*B + CASI）
/// - 累算なら最後は MULTALU18X18 のモード 1（ACC ± A*B + CASI、出力のレジスタ）
///
/// 2 つの積の組は 1 つ目が足すものでなければならないので、足す積と引く積を組にし、残りは足す積どうし、引く積は 1 つずつにする。
/// マクロが足りなければ、残りの積はほかの項にする。
#[allow(clippy::too_many_arguments)]
fn build_chain(
    d: &mut Design,
    opts: &SynthOptions,
    i: usize,
    w: usize,
    root: CellId,
    prods: Vec<(bool, CellId)>,
    mut others: Vec<(bool, Value)>,
    acc: Acc,
    macros: usize,
    replace: &mut HashMap<Net, Net>,
) -> usize {
    let mut pos: Vec<CellId> = prods.iter().filter(|p| !p.0).map(|p| p.1).collect();
    let mut neg: Vec<CellId> = prods.iter().filter(|p| p.0).map(|p| p.1).collect();
    pos.reverse();
    neg.reverse();
    let tail = acc.map(|_| match neg.pop() {
        Some(c) => (true, c),
        None => (false, pos.pop().unwrap()),
    });
    let cap = macros - usize::from(tail.is_some());
    let mut elems: Vec<Vec<(bool, CellId)>> = Vec::new();
    while elems.len() < cap && (!pos.is_empty() || !neg.is_empty()) {
        let e = match (pos.len(), neg.len()) {
            (p, n) if p > 0 && n > 0 => vec![(false, pos.pop().unwrap()), (true, neg.pop().unwrap())],
            (p, _) if p >= 2 => vec![(false, pos.pop().unwrap()), (false, pos.pop().unwrap())],
            (1, _) => vec![(false, pos.pop().unwrap())],
            _ => vec![(true, neg.pop().unwrap())],
        };
        elems.push(e);
    }
    for c in pos {
        others.push((false, d.output(c)));
    }
    for c in neg {
        others.push((true, d.output(c)));
    }
    if let Some(t) = tail {
        elems.push(vec![t]);
    }
    let others: Vec<(bool, Value)> = others.into_iter().map(|(n, v)| (n, v.slice(0, w))).collect();
    let (c_val, c_sub) = combine(d, &others, w);
    let c54 = Value((0..MAX_W).map(|k| if k < w { c_val.bit(k) } else { Net::Zero }).collect());
    let bit = |b: bool| Param::Bits(vec![b]);
    let n = elems.len();
    let mut casi: Option<Value> = None;
    let mut dout = Value::default();
    for (j, e) in elems.iter().enumerate() {
        let head = j == 0;
        let last = j + 1 == n;
        let mut params: BTreeMap<String, Param> = BTreeMap::new();
        let mut inputs: Vec<(String, Value)> = Vec::new();
        let prim;
        if e.len() == 1 {
            let (ng, m) = e[0];
            let (a, sa, b, sb) = product(d, m, opts).unwrap();
            prim = "MULTALU18X18";
            params.insert("MULTALU18X18_MODE".into(), Param::Int(if head { 0 } else { 1 }));
            params.insert("B_ADD_SUB".into(), bit(ng));
            params.insert("C_ADD_SUB".into(), bit(head && c_sub));
            inputs.push(("A".into(), a));
            inputs.push(("B".into(), b));
            inputs.push(("C".into(), if head { c54.clone() } else { Value::zero(MAX_W) }));
            inputs.push(("D".into(), Value::zero(MAX_W)));
            inputs.push(("ASIGN".into(), Net::from_bool(sa).into()));
            inputs.push(("BSIGN".into(), Net::from_bool(sb).into()));
            inputs.push(("DSIGN".into(), Net::Zero.into()));
        } else {
            let (_, m0) = e[0];
            let (ng1, m1) = e[1];
            let (a0, sa0, b0, sb0) = product(d, m0, opts).unwrap();
            let (a1, sa1, b1, sb1) = product(d, m1, opts).unwrap();
            prim = "MULTADDALU18X18";
            params.insert("MULTADDALU18X18_MODE".into(), Param::Int(if head { 0 } else { 2 }));
            params.insert("B_ADD_SUB".into(), bit(ng1));
            params.insert("C_ADD_SUB".into(), bit(head && c_sub));
            inputs.push(("A0".into(), a0));
            inputs.push(("B0".into(), b0));
            inputs.push(("A1".into(), a1));
            inputs.push(("B1".into(), b1));
            inputs.push(("C".into(), if head { c54.clone() } else { Value::zero(MAX_W) }));
            inputs.push(("ASIGN".into(), Value(vec![Net::from_bool(sa0), Net::from_bool(sa1)])));
            inputs.push(("BSIGN".into(), Value(vec![Net::from_bool(sb0), Net::from_bool(sb1)])));
        }
        if let Some(v) = casi.take() {
            inputs.push(("CASI".into(), v));
        }
        let (load, clk, ce, rst, asynchronous) = match acc {
            Some((_, ctl, load, rst)) if last => {
                params.insert("OUT_REG".into(), bit(true));
                let (r, a) = match (rst, ctl.reset) {
                    (Some(r), _) => (r, false),
                    (None, None) => (Net::Zero, false),
                    (None, Some((n, true, a))) => (n, a),
                    (None, Some((n, false, a))) => (not(d, n), a),
                };
                (load, ctl.clk, ctl.ce.unwrap_or(Net::One), r, a)
            }
            _ => (Net::Zero, Net::Zero, Net::Zero, Net::Zero, false),
        };
        params.insert("MULT_RESET_MODE".into(), Param::Str(if asynchronous { "ASYNC" } else { "SYNC" }.into()));
        inputs.push(("ACCLOAD".into(), load.into()));
        inputs.push(("CE".into(), ce.into()));
        inputs.push(("CLK".into(), clk.into()));
        inputs.push(("RESET".into(), rst.into()));
        let mut outputs = vec![("DOUT".to_string(), MAX_W)];
        if !last {
            outputs.push(("CASO".into(), MAX_W + 1));
        }
        let name = format!("$muladd{i}_{j}${}", prim.to_lowercase());
        let cell = d.add_named(CellKind::Target { prim: prim.into(), params, inputs, outputs }, name);
        let out = d.output(cell);
        dout = out.slice(0, MAX_W);
        if !last {
            casi = Some(out.slice(MAX_W, MAX_W + 1));
        }
    }
    let src = match acc {
        Some((f, ..)) => f,
        None => root,
    };
    for k in 0..w {
        replace.insert(Net::Cell(src, k as u32), dout.bit(k));
    }
    n
}

/// 符号付きの項の和を 1 つの値と「引くか」にまとめる（足す項があればそれを先頭に）。
fn combine(d: &mut Design, terms: &[(bool, Value)], w: usize) -> (Value, bool) {
    if terms.is_empty() {
        return (Value::zero(w), false);
    }
    let all_neg = terms.iter().all(|(neg, _)| *neg);
    let mut order: Vec<&(bool, Value)> = terms.iter().filter(|(n, _)| !n).collect();
    order.extend(terms.iter().filter(|(n, _)| *n));
    let mut v = order[0].1.clone();
    for (neg, x) in &order[1..] {
        // 全部引くときは足し合わせて C_ADD_SUB で引く
        v = if *neg && !all_neg { d.add_value(CellKind::Sub(v, x.clone())) } else { d.add_value(CellKind::Add(v, x.clone())) };
    }
    (v, all_neg)
}
