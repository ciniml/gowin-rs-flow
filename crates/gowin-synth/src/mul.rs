//! 乗算（WIR の `Mul`）を DSP の乗算器（MULT9X9・MULT18X18）か、部分積の加算（LUT と ALU で作る乗算器）にする。
//!
//! `Mul(a, b)` は幅 w の積の下位 w ビット（入力は w ビットに拡張済み）。
//!
//! **DSP**: 入力の上位ビットが定数 0（ゼロ拡張）か、あるビットの写し（符号拡張）かを見て、それぞれの入力の
//! 「意味のある幅」と符号の有無を求める。両方が 9 ビット以下なら MULT9X9、18 ビット以下なら MULT18X18 にする
//! （ASIGN・BSIGN で符号の有無を与える。Yosys の `synth_gowin` と同じく SIA・SIB・SEL は使わない。前後の FF は後の
//! [`crate::dspreg`] で乗算器の中のレジスタに取り込む）。
//! 積が DSP の出力（18・36 ビット）より広ければ、上位は符号拡張（どちらかが符号付き）か 0。
//! 18 ビットより広い入力は 18 ビットずつの切れ端に分ける（下位の切れ端は符号なし、最上位の切れ端だけ入力の符号に従う）。
//! 切れ端の組ごとに DSP で積を作り、位置をずらして `Add` で足す。積の下位 w ビットに効かない組（位置が w 以上）は作らない。
//! ただし両方が 36 ビット以下で切れ端の組がすべて要るなら、36 ビットの乗算器 1 個にする（[`wide_prim`]。Gowin EDA と同じ）:
//! 両方 18 ビットより広ければ MULT36X36、片方が 18 ビット以下なら MULTALU36X18（モード 0、C = 0）。
//! 必要な DSP の枠が足りなければ、その乗算は全部を部分積の加算にする。
//! 小さい乗算（大きい方の幅が `dsp_min_width` 未満）、0 でないビットが 2 個以下の定数を掛けるもの、DSP が足りないときは
//! 部分積の加算にする。
//!
//! **部分積の加算**: b のビットごとに部分積 `(a << i) & b[i]` を作り、順に足す。
//! - 定数 0 のビットの部分積は作らない。定数 1 のビットの部分積は a をずらしたもの（定数倍はシフトと加算になる）
//! - a の上位の定数 0 のビット（ゼロ拡張）は部分積の幅に入れない。累積値も「この位置より上は 0」を覚えておき、
//!   加算の幅を必要なだけ（桁上がりの 1 ビットを含む）にする
//! - 0 でないビットが少ない方を b にする
//!
//! 部分積の加算は WIR の `Add`（後の [`crate::arith`] で ALU のキャリーチェーンになる）と `And` で作る。
//!
//! **前置加算器**（[`padd_mul`]）: `(p ± q) * z` で、和（差）が 9・18 ビットに収まり z も同じ幅に収まるなら、DSP の前置加算器
//! （PADD9・PADD18）の出力を乗算器の A にする（Gowin EDA と同じ）。和はその幅で折り返さない値でなければならないので、
//! p・q の意味のある幅から和の取りうる範囲を求め、収まる幅を選ぶ（負になりうるなら乗算器の A を符号付きにする）。
//! `p ± q` の使い道がこの乗算だけのときだけ。配置で前置加算器と乗算器を 1 つの枠にまとめる（`gowin-place` の dsp.rs）。
//!
//! **GW5A**（[`SynthOptions::dsp5a_tiles`] が 0 でない）: MULT12X12・MULTALU27X18 にする（[`map_mul5a`]）。

use std::collections::{BTreeMap, HashMap};

use wir::{CellId, CellKind, Design, Net, Value};

use crate::SynthOptions;

/// DSP の残り。配置（`gowin-place` の dsp.rs）で置けるかを、マクロ（DSP の半分、9x9 の枠 4 つ）の単位で数える:
/// MULT36X36 はサイト（マクロ 2 つ）を丸ごと、MULTALU36X18 はマクロを丸ごと使い、MULT18X18 は 2 個、MULT9X9 は 4 個で
/// 1 マクロ（1 つのマクロに 9 ビットと 18 ビットを混ぜない）。配置は MULT36X36 を先に左のサイトから置き、残りのマクロは
/// 続いているので、マクロの数が足りれば置ける（隣り合う 9x9 の制御の共有、CE・CLK の数、鎖の向きの制約は数えない）。
pub(crate) struct Budget {
    /// 乗算器に使えるマクロの数（積和で使った分を除く）。
    macros: usize,
    n36: usize,
    nmac: usize,
    n18: usize,
    n9: usize,
}

impl Budget {
    /// 乗算器を足しても置けるなら足す。
    fn take(&mut self, n36: usize, nmac: usize, n18: usize, n9: usize) -> bool {
        let (a, b, c, e) = (self.n36 + n36, self.nmac + nmac, self.n18 + n18, self.n9 + n9);
        if 2 * a + b + c.div_ceil(2) + e.div_ceil(4) > self.macros {
            return false;
        }
        (self.n36, self.nmac, self.n18, self.n9) = (a, b, c, e);
        true
    }
}

/// `used`: 先に積和（[`crate::muladd`]）で使った 9x9 の枠の数（マクロを丸ごと使うので 4 の倍数）。
pub fn map_mul(d: &mut Design, opts: &SynthOptions, used: usize) {
    if opts.dsp5a_tiles > 0 {
        return map_mul5a(d, opts);
    }
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let mut slots = Budget { macros: if opts.dsp { opts.dsp_mult9_slots.saturating_sub(used) / 4 } else { 0 }, n36: 0, nmac: 0, n18: 0, n9: 0 };
    let refs = ref_counts(d);
    for i in 0..d.cells.len() {
        let id = CellId(i as u32);
        let CellKind::Mul(a, b) = d.cells[i].kind.clone() else { continue };
        let p = match padd_mul(d, &refs, &a, &b, opts, &mut slots, i).or_else(|| dsp_mul(d, &a, &b, opts, &mut slots, i)) {
            Some(p) => p,
            None => soft_mul(d, &a, &b),
        };
        for (k, n) in p.iter().enumerate() {
            replace.insert(Net::Cell(id, k as u32), *n);
        }
    }
    d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
}

/// 入力の意味のある幅と符号の有無: ゼロ拡張なら (幅, false)、符号拡張なら (幅, true)。狭い方を選ぶ。
pub(crate) fn operand_shape(v: &Value) -> (usize, bool) {
    let w = v.width();
    let zw = sig_width(v);
    // 最上位から同じネットが続く範囲の下端 k（v[k-1..w] がすべて同じ）。符号付きの幅は k
    let top = v.bit(w - 1);
    let mut k = w;
    while k > 1 && v.bit(k - 2) == top {
        k -= 1;
    }
    if top == Net::Zero || zw <= k { (zw, false) } else { (k, true) }
}

fn dsp_mul(d: &mut Design, a: &Value, b: &Value, opts: &SynthOptions, slots: &mut Budget, n: usize) -> Option<Vec<Net>> {
    let w = a.width();
    if w == 0 {
        return None;
    }
    let (na, sa) = operand_shape(a);
    let (nb, sb) = operand_shape(b);
    if na == 0 || nb == 0 || na.max(nb) < opts.dsp_min_width {
        return None;
    }
    // 定数を掛けるもので 0 でないビットが少なければシフトと加算の方が安い
    let few = |v: &Value| v.is_const() && nonzero_bits(v) <= 2;
    if few(a) || few(b) {
        return None;
    }
    // 18 ビットずつの切れ端（下位は符号なし、最上位だけ入力の符号に従う）。積の下位 w ビットに効く組だけ作る
    let la = limbs(a, na, sa);
    let lb = limbs(b, nb, sb);
    let mut pairs = Vec::new();
    for (i, (va, ra)) in la.iter().enumerate() {
        for (j, (vb, rb)) in lb.iter().enumerate() {
            let off = LIMB * (i + j);
            if off < w {
                pairs.push((off, va, *ra, vb, *rb));
            }
        }
    }
    // 36 ビットまでの入力で、切れ端の組がすべて要るなら、DSP の 36 ビットの乗算器 1 個にする（Gowin EDA と同じ。論理の加算器が
    // 要らない）: 36x36 は MULT36X36（72 ビット、DSP 1 個 = 8 枠）、36x18 は MULTALU36X18（54 ビット、マクロ 1 個 = 4 枠）
    let wide = na <= 2 * LIMB && nb <= 2 * LIMB && la.len() * lb.len() == pairs.len() && la.len().max(lb.len()) == 2;
    let ok = if wide {
        if la.len() == 2 && lb.len() == 2 { slots.take(1, 0, 0, 0) } else { slots.take(0, 1, 0, 0) }
    } else {
        let n9 = pairs.iter().filter(|(_, va, _, vb, _)| va.width() <= 9 && vb.width() <= 9).count();
        slots.take(0, 0, pairs.len() - n9, n9)
    };
    if !ok {
        return None;
    }
    if wide {
        let p = wide_prim(d, a, na, sa, b, nb, sb, format!("$mul{n}"));
        let fill = if sa || sb { p[p.len() - 1] } else { Net::Zero };
        return Some((0..w).map(|i| if i < p.len() { p[i] } else { fill }).collect());
    }
    let mut acc: Option<Vec<Net>> = None;
    for (k, (off, va, ra, vb, rb)) in pairs.into_iter().enumerate() {
        let p = dsp_prim(d, va, ra, vb, rb, if k == 0 { format!("$mul{n}") } else { format!("$mul{n}_{k}") });
        // 位置 off から上の w - off ビットに拡張（どちらかが符号付きなら積は符号付き）
        let fill = if ra || rb { p[p.len() - 1] } else { Net::Zero };
        let pp: Vec<Net> = (0..w - off).map(|i| if i < p.len() { p[i] } else { fill }).collect();
        acc = Some(match acc {
            None => {
                let mut v = vec![Net::Zero; off];
                v.extend(pp);
                v
            }
            Some(mut v) => {
                let x = Value(v[off..].to_vec());
                let s = d.add_value(CellKind::Add(x, Value(pp)));
                for i in off..w {
                    v[i] = s.bit(i - off);
                }
                v
            }
        });
    }
    acc
}

/// GW5A 系: 乗算を MULT12X12（符号付き 12x12、DSP のタイルに 2 個）か MULTALU27X18（符号付き 27x18、タイルに 1 個。
/// C・前置加算器・累算は使わない）にする。どちらも入力は符号付きなので、符号なしの入力は 1 ビット広げて 0 を入れる。
/// 広い入力は、広い方を 26 ビット、狭い方を 17 ビットずつの切れ端に分け（下位の切れ端は符号なし、最上位だけ入力の符号に
/// 従う）、切れ端の組ごとの積をずらして `Add` で足す（GW1N の [`dsp_mul`] と同じ）。両方の切れ端が符号付きで 12 ビットに
/// 収まる組は MULT12X12、それ以外は MULTALU27X18。タイルが足りなければ部分積の加算にする。
/// `(p ± q) * z` は前置加算器を使う（[`preadd5a`]）。
/// 符号付きとして 27 × 36 ビットに収まり、切れ端だと 2 タイル以上かかる積は MULT27X36（2 タイル）にする。
/// 前後の FF は後の [`crate::dspreg::absorb_dsp5a_regs`] で取り込む。
fn map_mul5a(d: &mut Design, opts: &SynthOptions) {
    // インスタンスした DSP の分を除く
    let full = crate::dspreg::dsp5a_tiles_used(d);
    let mut left = if opts.dsp { opts.dsp5a_tiles.saturating_sub(full) } else { 0 };
    // 推論した MULT12X12 の数（CLK・CE・RESET がすべて 0 なので、同士で組になる）
    let mut halves = 0usize;
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let refs = ref_counts(d);
    for i in 0..d.cells.len() {
        let id = CellId(i as u32);
        let CellKind::Mul(a, b) = d.cells[i].kind.clone() else { continue };
        let pre = if left > 0 { preadd5a(d, &refs, &a, &b, opts, left >= 2) } else { None };
        if let Some(ops) = pre {
            // B が 36 ビットなら MULT27X36（2 タイル）
            left -= if ops.b.width() == 36 { 2 } else { 1 };
            let prod = multalu5a_prim(d, &ops, format!("$mul{i}"));
            // 積は符号付き（45 ビットに収まる）
            for k in 0..a.width() {
                replace.insert(Net::Cell(id, k as u32), prod[k.min(prod.len() - 1)]);
            }
            continue;
        }
        let p = match dsp5a_mul(d, &a, &b, opts, &mut left, &mut halves, i) {
            Some(p) => p,
            None => soft_mul(d, &a, &b),
        };
        for (k, n) in p.iter().enumerate() {
            replace.insert(Net::Cell(id, k as u32), *n);
        }
    }
    d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
}

/// GW5A の乗算の入力の幅と符号（[`operand_shape`]）。積の下位 w ビットは入力の下位 w ビットだけで決まるので、
/// w ビットいっぱいの符号なしの入力は符号付きの w ビットとして扱ってよい（DSP の符号付きの入力に 1 ビット狭く収まる）。
pub(crate) fn shape5a(v: &Value, w: usize) -> (usize, bool) {
    let (n, s) = operand_shape(v);
    if !s && n == w && w > 0 { (w, true) } else { (n, s) }
}

/// 広い方・狭い方の入力の切れ端の幅（MULTALU27X18 の A・B の符号なしの幅）。
const LIMB5A: (usize, usize) = (26, 17);

/// `left`: 残りのタイル。`halves`: 使った MULT12X12 の数（2 個で 1 タイル）。
fn dsp5a_mul(
    d: &mut Design,
    a: &Value,
    b: &Value,
    opts: &SynthOptions,
    left: &mut usize,
    halves: &mut usize,
    n: usize,
) -> Option<Vec<Net>> {
    let w = a.width();
    if w == 0 {
        return None;
    }
    let (na, sa) = shape5a(a, w);
    let (nb, sb) = shape5a(b, w);
    if na == 0 || nb == 0 || na.max(nb) < opts.dsp_min_width {
        return None;
    }
    let few = |v: &Value| v.is_const() && nonzero_bits(v) <= 2;
    if few(a) || few(b) {
        return None;
    }
    // 広い方を x（26 ビットずつ）、狭い方を y（17 ビットずつ）に
    let ((x, nx, sx), (y, ny, sy)) = if na >= nb { ((a, na, sa), (b, nb, sb)) } else { ((b, nb, sb), (a, na, sa)) };
    // 符号付きの入力の最上位の切れ端は 1 ビット広くてよい（27・18 ビットの符号付き）
    let split = |v: &Value, nv: usize, s: bool, l: usize| -> Vec<(Value, bool)> {
        let k = (nv - usize::from(s)).div_ceil(l).max(1);
        (0..k).map(|i| (Value((i * l..if i + 1 == k { nv } else { (i + 1) * l }).map(|j| v.bit(j)).collect()), s && i + 1 == k)).collect()
    };
    let lx = split(x, nx, sx, LIMB5A.0);
    let ly = split(y, ny, sy, LIMB5A.1);
    let mut pairs = Vec::new();
    for (i, (vx, rx)) in lx.iter().enumerate() {
        for (j, (vy, ry)) in ly.iter().enumerate() {
            let off = LIMB5A.0 * i + LIMB5A.1 * j;
            if off < w {
                pairs.push((off, vx, *rx, vy, *ry));
            }
        }
    }
    // 符号付きとしての幅
    let sw = |v: &Value, s: bool| v.width() + usize::from(!s);
    let small = |p: &(usize, &Value, bool, &Value, bool)| sw(p.1, p.2) <= 12 && sw(p.3, p.4) <= 12;
    let n12 = pairs.iter().filter(|p| small(p)).count();
    let need = (pairs.len() - n12) + (*halves + n12).div_ceil(2) - halves.div_ceil(2);
    // 符号付きとして広い方が 36 ビット、狭い方が 27 ビットに収まり、切れ端だと 2 タイル以上なら MULT27X36（2 タイル）
    let sx_w = nx + usize::from(!sx);
    let sy_w = ny + usize::from(!sy);
    if sx_w <= 36 && sy_w <= 27 && need >= 2 && *left >= 2 {
        *left -= 2;
        let ext = |v: &Value, n: usize, s: bool, k: usize| -> Value {
            Value((0..k).map(|i| if i < n { v.bit(i) } else if s { v.bit(n - 1) } else { Net::Zero }).collect())
        };
        let ops = Ops5a { a: ext(y, ny, sy, 27), b: ext(x, nx, sx, 36), pre: None };
        let prod = mult27x36_prim(d, &ops, format!("$mul{n}"));
        return Some((0..w).map(|i| prod[i.min(62)]).collect());
    }
    // 広い方が 36 ビットに収まり、狭い方が 27 ビットを超えるなら、狭い方を 26 ビットずつに分けて MULT27X36 を並べる
    // （FemtoRV の 33x33: MULTALU27X18 の 4 組を 3 回足すより、MULT27X36 の 2 組を 1 回足す方が ALU が少ない。タイルは同じ）
    let k36 = (ny - usize::from(sy)).div_ceil(26);
    if sx_w <= 36 && sy_w > 27 && 2 * k36 <= need && 2 * k36 <= *left {
        *left -= 2 * k36;
        let ext = |v: &[Net], s: bool, k: usize| -> Value {
            Value((0..k).map(|i| if i < v.len() { v[i] } else if s { v[v.len() - 1] } else { Net::Zero }).collect())
        };
        let xb = ext(&(0..nx).map(|i| x.bit(i)).collect::<Vec<_>>(), sx, 36);
        let mut acc: Option<Vec<Net>> = None;
        for j in 0..k36 {
            let off = 26 * j;
            if off >= w {
                break;
            }
            let last = j + 1 == k36;
            let hi = if last { ny } else { off + 26 };
            let limb: Vec<Net> = (off..hi).map(|i| y.bit(i)).collect();
            // 下位の切れ端は符号なし（27 ビットの符号付きの A に 0 を足して入れる）、最上位だけ y の符号に従う
            let s = sy && last;
            let ops = Ops5a { a: ext(&limb, s, 27), b: xb.clone(), pre: None };
            let name = if j == 0 { format!("$mul{n}") } else { format!("$mul{n}_{j}") };
            let prod = mult27x36_prim(d, &ops, name);
            let pp: Vec<Net> = (0..w - off).map(|i| prod[i.min(62)]).collect();
            acc = Some(match acc {
                None => pp,
                Some(mut v) => {
                    let s = d.add_value(CellKind::Add(Value(v[off..].to_vec()), Value(pp)));
                    for i in off..w {
                        v[i] = s.bit(i - off);
                    }
                    v
                }
            });
        }
        return acc;
    }
    if need > *left {
        return None;
    }
    *left -= need;
    *halves += n12;
    let mut acc: Option<Vec<Net>> = None;
    for (k, p) in pairs.iter().enumerate() {
        let (off, vx, rx, vy, ry) = *p;
        let name = if k == 0 { format!("$mul{n}") } else { format!("$mul{n}_{k}") };
        let prod = dsp5a_prim(d, vx, rx, vy, ry, small(p), name);
        // 符号なし同士の積は 0 以上で、DSP の出力の上位は 0
        let fill = if rx || ry { prod[prod.len() - 1] } else { Net::Zero };
        let pp: Vec<Net> = (0..w - off).map(|i| if i < prod.len() { prod[i] } else { fill }).collect();
        acc = Some(match acc {
            None => {
                let mut v = vec![Net::Zero; off];
                v.extend(pp);
                v
            }
            Some(mut v) => {
                let s = d.add_value(CellKind::Add(Value(v[off..].to_vec()), Value(pp)));
                for i in off..w {
                    v[i] = s.bit(i - off);
                }
                v
            }
        });
    }
    acc
}

/// GW5A の MULTALU27X18 の積の入力: A（27 ビット）、B（18 ビット）、前置加算器を使うなら `pre` = (D（26 ビット）, 引くか)。
/// 前置加算器は A[25:0] ± D[25:0]（どちらも符号拡張して 27 ビット）を A の代わりに掛ける。
#[derive(Clone, Debug)]
pub(crate) struct Ops5a {
    pub a: Value,
    pub b: Value,
    pub pre: Option<(Value, bool)>,
}

/// GW5A: `(p ± q) * z`（どちらの入力が和でもよい）を前置加算器で作れるか。p・q が符号付きとして 26 ビット、z が 18 ビット
/// 以下で、`p ± q` の使い道がこの乗算だけのとき。前置加算器は折り返さない 27 ビットの和を作るが、積の下位 w ビットは
/// 和の下位 w ビットだけで決まるので、`Add`・`Sub` の w ビットの折り返しと同じ結果になる。和が k < w ビットに
/// 狭めてあり（0 か最上位の繰り返しで広げる）、k ビットで折り返しうるなら使わない。
/// `wide` なら z は 36 ビットまで（MULT27X36。B は 36 ビット）。
pub(crate) fn preadd5a(d: &Design, refs: &HashMap<CellId, usize>, a: &Value, b: &Value, opts: &SynthOptions, wide: bool) -> Option<Ops5a> {
    let w = a.width();
    if w == 0 {
        return None;
    }
    let few = |v: &Value| v.is_const() && nonzero_bits(v) <= 2;
    let sw = |n: usize, s: bool| n + usize::from(!s);
    let ext = |v: &Value, n: usize, s: bool, k: usize| -> Value {
        Value((0..k).map(|i| if i < n { v.bit(i) } else if s { v.bit(n - 1) } else { Net::Zero }).collect())
    };
    let range = |n: usize, s: bool| -> (i128, i128) { if s { (-(1i128 << (n - 1)), (1i128 << (n - 1)) - 1) } else { (0, (1i128 << n) - 1) } };
    for (x, z) in [(a, b), (b, a)] {
        let Net::Cell(c, 0) = x.bit(0) else { continue };
        // x = 和の出力の k ビット（[`crate::narrow`] で狭めたもの）を 0 か最上位の繰り返しで広げたもの
        let k = d.cells[c.index()].output_width(d);
        if k == 0 || k > w || !(0..k).all(|i| x.bit(i) == Net::Cell(c, i as u32)) {
            continue;
        }
        let zext = (k..w).all(|i| x.bit(i) == Net::Zero);
        let sext = (k..w).all(|i| x.bit(i) == Net::Cell(c, k as u32 - 1));
        let uses = x.iter().filter(|n| matches!(n, Net::Cell(e, _) if *e == c)).count();
        if !(zext || sext) || refs.get(&c).copied().unwrap_or(0) != uses {
            continue;
        }
        let (p, q, sub) = match &d.cells[c.index()].kind {
            CellKind::Add(p, q) => (p, q, false),
            CellKind::Sub(p, q) => (p, q, true),
            _ => continue,
        };
        // 和が w ビット（折り返す）なら p・q も w ビットに読み替えてよい
        let (np, sp) = if k == w { shape5a(p, w) } else { operand_shape(p) };
        let (nq, sq) = if k == w { shape5a(q, w) } else { operand_shape(q) };
        let (nz, sz) = shape5a(z, w);
        let zmax = if wide { 36 } else { 18 };
        if np == 0 || nq == 0 || nz == 0 || sw(np, sp) > 26 || sw(nq, sq) > 26 || sw(nz, sz) > zmax {
            continue;
        }
        // k < w なら、和が k ビットで折り返さず、広げた値がそのまま和であること
        if k < w {
            let ((pl, ph), (ql, qh)) = (range(np, sp), range(nq, sq));
            let (lo, hi) = if sub { (pl - qh, ph - ql) } else { (pl + ql, ph + qh) };
            let ok = if sext { lo >= -(1i128 << (k - 1)) && hi < (1i128 << (k - 1)) } else { lo >= 0 && hi < (1i128 << k) };
            if !ok {
                continue;
            }
        }
        if np.max(nq).max(nz) < opts.dsp_min_width || few(z) || p.is_const() || q.is_const() {
            continue;
        }
        let bw = if sw(nz, sz) > 18 { 36 } else { 18 };
        return Some(Ops5a { a: ext(p, np, sp, 27), b: ext(z, nz, sz, bw), pre: Some((ext(q, nq, sq, 26), sub)) });
    }
    None
}

/// GW5A の乗算器 1 個。`small` なら MULT12X12（積は 24 ビット）、そうでなければ MULTALU27X18（x を A、y を B。積は 48 ビット）。
fn dsp5a_prim(d: &mut Design, x: &Value, sx: bool, y: &Value, sy: bool, small: bool, name: String) -> Vec<Net> {
    let ext = |v: &Value, s: bool, k: usize| -> Value {
        let w = v.width();
        Value((0..k).map(|i| if i < w { v.bit(i) } else if s { v.bit(w - 1) } else { Net::Zero }).collect())
    };
    if !small {
        return multalu5a_prim(d, &Ops5a { a: ext(x, sx, 27), b: ext(y, sy, 18), pre: None }, name);
    }
    let mut inputs = vec![("A".to_string(), ext(x, sx, 12)), ("B".into(), ext(y, sy, 12))];
    for p in ["CLK", "CE", "RESET"] {
        inputs.push((p.into(), Value::zero(2)));
    }
    let cell = d.add_named(
        CellKind::Target { prim: "MULT12X12".into(), params: BTreeMap::new(), inputs, outputs: vec![("DOUT".into(), 24)] },
        format!("{name}$mult12x12"),
    );
    let dout = d.output(cell);
    (0..24).map(|i| dout.bit(i)).collect()
}

/// 積だけの MULTALU27X18（C・CASI を使わず、ACC は PRE_LOAD（0））。積は 48 ビット。
fn multalu5a_prim(d: &mut Design, ops: &Ops5a, name: String) -> Vec<Net> {
    if ops.b.width() == 36 {
        return mult27x36_prim(d, ops, name);
    }
    let (dv, psel, psub) = match &ops.pre {
        Some((v, sub)) => (v.clone(), true, *sub),
        None => (Value::zero(26), false, false),
    };
    let mut inputs = vec![
        ("A".to_string(), ops.a.clone()),
        ("B".into(), ops.b.clone()),
        ("C".into(), Value::zero(48)),
        ("D".into(), dv),
        ("SIA".into(), Value::zero(27)),
        ("CASI".into(), Value::zero(48)),
    ];
    for p in ["PSEL", "ASEL", "CSEL", "CASISEL", "PADDSUB", "ACCSEL"] {
        inputs.push((p.into(), Value::from(Net::Zero)));
    }
    inputs.push(("ADDSUB".into(), Value::zero(2)));
    for p in ["CLK", "CE", "RESET"] {
        inputs.push((p.into(), Value::zero(2)));
    }
    let mut params = BTreeMap::new();
    for (k, v) in [("P_SEL", psel), ("A_SEL", false), ("C_SEL", false), ("CASI_SEL", false), ("ACC_SEL", false), ("ADD_SUB_0", false), ("ADD_SUB_1", false), ("P_ADDSUB", psub)] {
        params.insert(k.into(), wir::Param::Bits(vec![v]));
    }
    params.insert("PRE_LOAD".into(), wir::Param::Bits(vec![false; 48]));
    let cell = d.add_named(
        CellKind::Target { prim: "MULTALU27X18".into(), params, inputs, outputs: vec![("DOUT".into(), 48)] },
        format!("{name}$multalu27x18"),
    );
    let dout = d.output(cell);
    (0..48).map(|i| dout.bit(i)).collect()
}

/// MULT27X36（A（27 ビット、前置加算器つき）× B（36 ビット）、符号付き）。積は 63 ビット。配置で鎖でつないだ 2 個の
/// MULTALU27X18 にする（`gowin-place` の dsp5a.rs）。
fn mult27x36_prim(d: &mut Design, ops: &Ops5a, name: String) -> Vec<Net> {
    let (dv, psel, psub) = match &ops.pre {
        Some((v, sub)) => (v.clone(), true, *sub),
        None => (Value::zero(26), false, false),
    };
    let mut inputs = vec![("A".to_string(), ops.a.clone()), ("B".into(), ops.b.clone()), ("D".into(), dv)];
    inputs.push(("PSEL".into(), Value::from(Net::Zero)));
    inputs.push(("PADDSUB".into(), Value::from(Net::Zero)));
    for p in ["CLK", "CE", "RESET"] {
        inputs.push((p.into(), Value::zero(2)));
    }
    let mut params = BTreeMap::new();
    params.insert("P_SEL".into(), wir::Param::Bits(vec![psel]));
    params.insert("P_ADDSUB".into(), wir::Param::Bits(vec![psub]));
    let cell = d.add_named(
        CellKind::Target { prim: "MULT27X36".into(), params, inputs, outputs: vec![("DOUT".into(), 63)] },
        format!("{name}$mult27x36"),
    );
    let dout = d.output(cell);
    (0..63).map(|i| dout.bit(i)).collect()
}

/// セルごとの出力のビットが参照される回数。
pub(crate) fn ref_counts(d: &Design) -> HashMap<CellId, usize> {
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

/// `(p ± q) * z`（どちらの入力が和でもよい）を前置加算器と乗算器にする。
fn padd_mul(
    d: &mut Design,
    refs: &HashMap<CellId, usize>,
    a: &Value,
    b: &Value,
    opts: &SynthOptions,
    slots: &mut Budget,
    n: usize,
) -> Option<Vec<Net>> {
    let w = a.width();
    if !opts.dsp || w == 0 {
        return None;
    }
    for (x, z) in [(a, b), (b, a)] {
        let Net::Cell(c, 0) = x.bit(0) else { continue };
        let whole = x.iter().enumerate().all(|(i, n)| *n == Net::Cell(c, i as u32))
            && d.cells[c.index()].output_width(d) == w
            && refs.get(&c).copied().unwrap_or(0) == w;
        if !whole {
            continue;
        }
        let (p, q, sub) = match &d.cells[c.index()].kind {
            CellKind::Add(p, q) => (p.clone(), q.clone(), false),
            CellKind::Sub(p, q) => (p.clone(), q.clone(), true),
            _ => continue,
        };
        let (np, sp) = operand_shape(&p);
        let (nq, sq) = operand_shape(&q);
        let (nz, sz) = operand_shape(z);
        if np == 0 || nq == 0 || nz == 0 {
            continue;
        }
        // 和（差）の取りうる範囲から、収まる幅と符号を決める（0 以上なら符号なし）
        let range = |n: usize, s: bool| -> (i128, i128) { if s { (-(1i128 << (n - 1)), (1i128 << (n - 1)) - 1) } else { (0, (1i128 << n) - 1) } };
        if np > 100 || nq > 100 {
            continue;
        }
        let ((pl, ph), (ql, qh)) = (range(np, sp), range(nq, sq));
        let (lo, hi) = if sub { (pl - qh, ph - ql) } else { (pl + ql, ph + qh) };
        let signed = lo < 0;
        let fits = |k: usize| if signed { lo >= -(1i128 << (k - 1)) && hi < (1i128 << (k - 1)) } else { hi < (1i128 << k) };
        let bits = (1..=18).find(|&k| fits(k)).unwrap_or(19);
        let k = if fits(9) && nz <= 9 {
            9
        } else if fits(18) && nz <= 18 {
            18
        } else {
            continue;
        };
        if bits.max(nz) < opts.dsp_min_width {
            continue;
        }
        let few = |v: &Value| v.is_const() && nonzero_bits(v) <= 2;
        if few(z) || p.is_const() || q.is_const() {
            continue;
        }
        if !(if k == 9 { slots.take(0, 0, 0, 1) } else { slots.take(0, 0, 1, 0) }) {
            return None;
        }
        let ext = |v: &Value, nv: usize, s: bool| -> Value {
            Value((0..k).map(|i| if i < nv { v.bit(i) } else if s { v.bit(nv - 1) } else { Net::Zero }).collect())
        };
        let zero = |m: usize| Value::zero(m);
        let mut params = BTreeMap::new();
        params.insert("ADD_SUB".into(), wir::Param::Bits(vec![sub]));
        for r in ["AREG", "BREG", "SOREG", "BSEL_MODE"] {
            params.insert(r.into(), wir::Param::Bits(vec![false]));
        }
        params.insert("PADD_RESET_MODE".into(), wir::Param::Str("SYNC".into()));
        let prim = if k == 9 { "PADD9" } else { "PADD18" };
        let inputs = vec![
            ("A".to_string(), ext(&p, np, sp)),
            ("B".into(), ext(&q, nq, sq)),
            ("ASEL".into(), Value::from(Net::Zero)),
            ("SI".into(), zero(k)),
            ("SBI".into(), zero(k)),
            ("CE".into(), Value::from(Net::Zero)),
            ("CLK".into(), Value::from(Net::Zero)),
            ("RESET".into(), Value::from(Net::Zero)),
        ];
        let pc = d.add_named(
            CellKind::Target { prim: prim.into(), params, inputs, outputs: vec![("DOUT".into(), k)] },
            format!("$mul{n}${}", prim.to_lowercase()),
        );
        let sum = d.output(pc);
        let prod = dsp_prim(d, &sum, signed, &Value((0..nz).map(|i| z.bit(i)).collect()), sz, format!("$mul{n}"));
        let fill = if signed || sz { prod[prod.len() - 1] } else { Net::Zero };
        return Some((0..w).map(|i| if i < prod.len() { prod[i] } else { fill }).collect());
    }
    None
}

/// 広い乗算を分ける切れ端の幅（MULT18X18 の符号なしの入力）。
const LIMB: usize = 18;

/// 意味のある幅 `n`・符号 `s` の入力を 18 ビットずつに分ける: (切れ端, 符号付きか)。最上位の切れ端だけが符号付きになりうる。
fn limbs(v: &Value, n: usize, s: bool) -> Vec<(Value, bool)> {
    let cnt = n.div_ceil(LIMB);
    (0..cnt)
        .map(|i| {
            let lo = LIMB * i;
            let hi = (lo + LIMB).min(n);
            (Value((lo..hi).map(|k| v.bit(k)).collect()), s && i + 1 == cnt)
        })
        .collect()
}

/// DSP の乗算器 1 個（両方 9 ビット以下なら MULT9X9、それ以外は MULT18X18）。積は 18・36 ビット。
fn dsp_prim(d: &mut Design, a: &Value, sa: bool, b: &Value, sb: bool, name: String) -> Vec<Net> {
    let (prim, k) = if a.width() <= 9 && b.width() <= 9 { ("MULT9X9", 9) } else { ("MULT18X18", 18) };
    // k ビットに拡張した入力（符号付きなら符号拡張、なければ 0）
    let ext = |v: &Value, s: bool| -> Value {
        let w = v.width();
        Value((0..k).map(|i| if i < w { v.bit(i) } else if s { v.bit(w - 1) } else { Net::Zero }).collect())
    };
    let inputs = vec![
        ("A".to_string(), ext(a, sa)),
        ("B".into(), ext(b, sb)),
        ("ASIGN".into(), Value::from(Net::from_bool(sa))),
        ("BSIGN".into(), Value::from(Net::from_bool(sb))),
        ("ASEL".into(), Value::from(Net::Zero)),
        ("BSEL".into(), Value::from(Net::Zero)),
        ("SIA".into(), Value::zero(k)),
        ("SIB".into(), Value::zero(k)),
        ("CE".into(), Value::from(Net::Zero)),
        ("CLK".into(), Value::from(Net::Zero)),
        ("RESET".into(), Value::from(Net::Zero)),
    ];
    let cell = d.add_named(
        CellKind::Target { prim: prim.into(), params: BTreeMap::new(), inputs, outputs: vec![("DOUT".into(), 2 * k)] },
        format!("{name}${}", prim.to_lowercase()),
    );
    let dout = d.output(cell);
    (0..2 * k).map(|i| dout.bit(i)).collect()
}

/// DSP の 36 ビットの乗算器 1 個。両方が 18 ビットより広ければ MULT36X36（積は 72 ビット）、片方が 18 ビット以下なら
/// MULTALU36X18 のモード 0（A が 18 ビットの側、B が 36 ビットの側。C = 0。積は 54 ビット）。
#[allow(clippy::too_many_arguments)]
fn wide_prim(d: &mut Design, a: &Value, na: usize, sa: bool, b: &Value, nb: usize, sb: bool, name: String) -> Vec<Net> {
    let ext = |v: &Value, n: usize, s: bool, k: usize| -> Value {
        Value((0..k).map(|i| if i < n { v.bit(i) } else if s { v.bit(n - 1) } else { Net::Zero }).collect())
    };
    let ctl = |inputs: &mut Vec<(String, Value)>| {
        for p in ["CE", "CLK", "RESET"] {
            inputs.push((p.into(), Value::from(Net::Zero)));
        }
    };
    let (prim, inputs, wo) = if na > LIMB && nb > LIMB {
        let mut inputs = vec![
            ("A".to_string(), ext(a, na, sa, 36)),
            ("B".into(), ext(b, nb, sb, 36)),
            ("ASIGN".into(), Value::from(Net::from_bool(sa))),
            ("BSIGN".into(), Value::from(Net::from_bool(sb))),
        ];
        ctl(&mut inputs);
        ("MULT36X36", inputs, 72)
    } else {
        // 18 ビット以下の側を A に
        let ((x, nx, sx), (y, ny, sy)) = if na <= LIMB { ((a, na, sa), (b, nb, sb)) } else { ((b, nb, sb), (a, na, sa)) };
        let mut inputs = vec![
            ("A".to_string(), ext(x, nx, sx, 18)),
            ("B".into(), ext(y, ny, sy, 36)),
            ("C".into(), Value::zero(54)),
            ("CASI".into(), Value::zero(55)),
            ("ACCLOAD".into(), Value::from(Net::Zero)),
            ("ASIGN".into(), Value::from(Net::from_bool(sx))),
            ("BSIGN".into(), Value::from(Net::from_bool(sy))),
        ];
        ctl(&mut inputs);
        ("MULTALU36X18", inputs, 54)
    };
    let mut params = BTreeMap::new();
    if prim == "MULTALU36X18" {
        params.insert("MULTALU36X18_MODE".into(), wir::Param::Int(0));
    }
    let mut outputs = vec![("DOUT".to_string(), wo)];
    if prim == "MULTALU36X18" {
        outputs.push(("CASO".into(), 55));
    }
    let cell = d.add_named(CellKind::Target { prim: prim.into(), params, inputs, outputs }, format!("{name}${}", prim.to_lowercase()));
    let dout = d.output(cell);
    (0..wo).map(|i| dout.bit(i)).collect()
}

/// 定数 0 でない最上位のビットの位置 + 1。
fn sig_width(v: &Value) -> usize {
    v.0.iter().rposition(|n| *n != Net::Zero).map_or(0, |p| p + 1)
}

pub(crate) fn nonzero_bits(v: &Value) -> usize {
    v.iter().filter(|n| **n != Net::Zero).count()
}

fn and1(d: &mut Design, a: Net, b: Net) -> Net {
    match (a, b) {
        (Net::Zero, _) | (_, Net::Zero) => Net::Zero,
        (Net::One, x) | (x, Net::One) => x,
        _ => d.add_value(CellKind::And(a.into(), b.into())).bit(0),
    }
}

/// 部分積の加算で作る積（下位 w ビット）。
pub fn soft_mul(d: &mut Design, a: &Value, b: &Value) -> Vec<Net> {
    let w = a.width();
    let (a, b) = if nonzero_bits(b) <= nonzero_bits(a) { (a, b) } else { (b, a) };
    let wa = sig_width(a);
    let mut acc = vec![Net::Zero; w];
    // acc のこの位置以上はすべて定数 0
    let mut h = 0usize;
    for i in 0..w {
        let bi = b.bit(i);
        if bi == Net::Zero || wa == 0 {
            continue;
        }
        // 部分積: 位置 i..t
        let t = (i + wa).min(w);
        let pp: Vec<Net> = (i..t).map(|k| and1(d, a.bit(k - i), bi)).collect();
        if h <= i {
            // 重ならない: そのまま置く
            acc[i..t].copy_from_slice(&pp);
            h = t;
            continue;
        }
        // 位置 i..top を足す（top は桁上がりの分を含む）
        let top = (h.max(t) + 1).min(w);
        let n = top - i;
        let x = Value((i..top).map(|k| acc[k]).collect());
        let y = Value((0..n).map(|k| if k < pp.len() { pp[k] } else { Net::Zero }).collect());
        let s = d.add_value(CellKind::Add(x, y));
        for k in 0..n {
            acc[i + k] = s.bit(k);
        }
        h = top;
    }
    acc
}
