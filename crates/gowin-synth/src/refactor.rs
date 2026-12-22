//! AIG の、大きめの範囲の組み直し（ABC の `refactor` に当たるもの）。
//!
//! [`crate::rewrite`] は 4 入力の範囲しか見ないので、離れたところにある同じ因子をまとめられない。ここではノード n ごとに、
//! 10 入力までの範囲（葉は、増え方の少ないものから手前へ広げて決める）の関数を真理値表にし、積和形（ISOP）を因数分解した式で
//! 作り直す。新しく要るノードが、n を外したときに消えるノードより少なければ置き換える。すでにあるノードは新しく作らないので数えない。
//!
//! 因数分解は R. Brayton の代数的な割り算（SIS の quick factor）: 2 回以上出るリテラルで割って、どの積にも共通のリテラルを除くことを
//! くり返して約数（核）を求め、積和形を「商 × 約数 + 余り」にする。

use crate::aig::{Aig, LIT_FALSE, LIT_TRUE, Lit, lit_compl, lit_node};
use crate::rewrite::{G, rebuild};

const MAX_LEAVES: usize = 10;
const WORDS: usize = (1 << MAX_LEAVES) / 64;
/// 範囲のノードの数の上限。
const MAX_NODES: usize = 100;
/// 積の数がこれより多い関数は見ない。
const MAX_CUBES: usize = 64;

type Tt = [u64; WORDS];
/// 積: リテラルの集合（ビット 2v = 変数 v、2v + 1 = その否定）。
type Cube = u32;

/// 6 変数の真理値表での各変数。
const PAT: [u64; 6] = [
    0xAAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000,
];

fn var(v: usize) -> Tt {
    std::array::from_fn(|w| match v {
        0..6 => PAT[v],
        _ if w >> (v - 6) & 1 == 1 => !0,
        _ => 0,
    })
}

fn zip(a: &Tt, b: &Tt, f: impl Fn(u64, u64) -> u64) -> Tt {
    std::array::from_fn(|w| f(a[w], b[w]))
}

/// 変数 v を 0・1 にした関数（v によらない真理値表）。
fn cofactors(t: &Tt, v: usize) -> (Tt, Tt) {
    if v < 6 {
        let (s, m) = (1 << v, var(v)[0]);
        (t.map(|x| (x & !m) | (x & !m) << s), t.map(|x| (x & m) | (x & m) >> s))
    } else {
        let b = 1 << (v - 6);
        (std::array::from_fn(|w| t[w & !b]), std::array::from_fn(|w| t[w | b]))
    }
}

/// Minato–Morreale の ISOP: `lo` ⊆ f ⊆ `hi` の冗長でない積和形と、その関数。積が多すぎれば None。
fn isop(lo: &Tt, hi: &Tt, k: usize, out: &mut Vec<Cube>) -> Option<Tt> {
    if lo.iter().all(|&w| w == 0) {
        return Some([0; WORDS]);
    }
    if hi.iter().all(|&w| w == !0) {
        out.push(0);
        return Some([!0; WORDS]);
    }
    if out.len() > MAX_CUBES {
        return None;
    }
    if k <= 6 {
        // どの語も同じ
        return Some([isop6(lo[0], hi[0], k, out); WORDS]);
    }
    // 関数が依存する、いちばん上の変数で分ける
    let mut v = k;
    let ((l0, l1), (h0, h1)) = loop {
        v -= 1;
        let (l, h) = (cofactors(lo, v), cofactors(hi, v));
        if l.0 != l.1 || h.0 != h.1 {
            break (l, h);
        }
    };
    let a = out.len();
    let f0 = isop(&zip(&l0, &h1, |x, y| x & !y), &h0, v, out)?;
    let b = out.len();
    let f1 = isop(&zip(&l1, &h0, |x, y| x & !y), &h1, v, out)?;
    let c = out.len();
    let rest = zip(&zip(&l0, &f0, |x, y| x & !y), &zip(&l1, &f1, |x, y| x & !y), |x, y| x | y);
    let f2 = isop(&rest, &zip(&h0, &h1, |x, y| x & y), v, out)?;
    out[a..b].iter_mut().for_each(|x| *x |= 2 << (2 * v));
    out[b..c].iter_mut().for_each(|x| *x |= 1 << (2 * v));
    let m = var(v);
    Some(std::array::from_fn(|w| f0[w] & !m[w] | f1[w] & m[w] | f2[w]))
}

/// 6 変数までの [`isop`]。
fn isop6(lo: u64, hi: u64, k: usize, out: &mut Vec<Cube>) -> u64 {
    if lo == 0 {
        return 0;
    }
    if hi == !0 {
        out.push(0);
        return !0;
    }
    let mut v = k;
    let ((l0, l1), (h0, h1), m) = loop {
        v -= 1;
        let (s, m) = (1 << v, PAT[v]);
        let cof = |x: u64| ((x & !m) | (x & !m) << s, (x & m) | (x & m) >> s);
        let (l, h) = (cof(lo), cof(hi));
        if l.0 != l.1 || h.0 != h.1 {
            break (l, h, m);
        }
    };
    let a = out.len();
    let f0 = isop6(l0 & !h1, h0, v, out);
    let b = out.len();
    let f1 = isop6(l1 & !h0, h1, v, out);
    let c = out.len();
    let f2 = isop6(l0 & !f0 | l1 & !f1, h0 & h1, v, out);
    out[a..b].iter_mut().for_each(|x| *x |= 2 << (2 * v));
    out[b..c].iter_mut().for_each(|x| *x |= 1 << (2 * v));
    f0 & !m | f1 & m | f2
}

/// 2 入力の AND と反転の式。
#[derive(Clone, Debug, PartialEq)]
enum Expr {
    Const(bool),
    /// 葉の番号と反転
    Leaf(usize, bool),
    And(Box<(Expr, Expr)>, bool),
}

impl Expr {
    fn not(self) -> Expr {
        match self {
            Expr::Const(b) => Expr::Const(!b),
            Expr::Leaf(v, n) => Expr::Leaf(v, !n),
            Expr::And(x, n) => Expr::And(x, !n),
        }
    }
    fn and(self, o: Expr) -> Expr {
        match (self, o) {
            (Expr::Const(false), _) | (_, Expr::Const(false)) => Expr::Const(false),
            (Expr::Const(true), x) | (x, Expr::Const(true)) => x,
            (x, y) => Expr::And(Box::new((x, y)), false),
        }
    }
    fn or(self, o: Expr) -> Expr {
        self.not().and(o.not()).not()
    }
}

/// 2 つずつ、木の形にまとめる。
fn tree(mut v: Vec<Expr>, op: fn(Expr, Expr) -> Expr, empty: bool) -> Expr {
    while v.len() > 1 {
        let mut it = v.into_iter();
        let mut next = Vec::new();
        while let Some(a) = it.next() {
            next.push(match it.next() {
                Some(b) => op(a, b),
                None => a,
            });
        }
        v = next;
    }
    v.pop().unwrap_or(Expr::Const(empty))
}

fn cube_expr(c: Cube) -> Expr {
    let lits = (0..2 * MAX_LEAVES).filter(|l| c >> l & 1 == 1).map(|l| Expr::Leaf(l / 2, l & 1 == 1)).collect();
    tree(lits, Expr::and, true)
}

fn sum_expr(f: &[Cube]) -> Expr {
    tree(f.iter().map(|&c| cube_expr(c)).collect(), Expr::or, false)
}

/// 全部の積に共通のリテラル。
fn common(f: &[Cube]) -> Cube {
    f.iter().fold(!0, |a, c| a & c)
}

/// いちばん多くの積に出るリテラル（`among` のうち）と、その数。
fn top_literal(f: &[Cube], among: Cube) -> Option<(Cube, usize)> {
    (0..2 * MAX_LEAVES)
        .map(|l| 1 << l)
        .filter(|l| among & l != 0)
        .map(|l| (l, f.iter().filter(|c| *c & l != 0).count()))
        .rev()
        .max_by_key(|x| x.1)
}

/// 代数的な割り算 f = d × 商 + 余り。
fn divide(f: &[Cube], d: &[Cube]) -> (Vec<Cube>, Vec<Cube>) {
    let part = |d: Cube| f.iter().filter(move |&&c| c & d == d).map(move |&c| c & !d);
    let mut q: Vec<Cube> = part(d[0]).collect();
    for &x in &d[1..] {
        let p: Vec<Cube> = part(x).collect();
        q.retain(|c| p.contains(c));
    }
    let r = f.iter().copied().filter(|c| !q.iter().any(|q| d.iter().any(|d| q | d == *c))).collect();
    (q, r)
}

/// 核の 1 つ（2 回以上出るリテラルがなくなるまで、いちばん多いリテラルで割る）。
fn divisor(f: &[Cube]) -> Option<Vec<Cube>> {
    let mut k = f.to_vec();
    let mut found = false;
    while let Some((l, n)) = top_literal(&k, !0)
        && n >= 2
    {
        found = true;
        k = k.into_iter().filter(|c| c & l != 0).collect();
        let c = common(&k);
        k.iter_mut().for_each(|x| *x &= !c);
    }
    found.then_some(k)
}

/// 積和形を因数分解した式。
fn factor(f: &[Cube]) -> Expr {
    if f.len() <= 1 {
        return sum_expr(f);
    }
    let Some(d) = divisor(f) else { return sum_expr(f) };
    let (q, _) = divide(f, &d);
    if q.len() == 1 {
        return factor_literal(f, q[0]);
    }
    let c = common(&q);
    let q: Vec<Cube> = q.into_iter().map(|x| x & !c).collect();
    let (d, r) = divide(f, &q);
    let c = common(&d);
    if c != 0 {
        return factor_literal(f, c);
    }
    factor(&q).and(factor(&d)).or(factor(&r))
}

/// `among` のリテラルのうち、いちばん多くの積に出るもので割る。
fn factor_literal(f: &[Cube], among: Cube) -> Expr {
    // どの積にも共通の因子も一緒にくくり出す
    let Some((l, _)) = top_literal(f, among) else { return sum_expr(f) };
    let (q, r) = divide(f, &[l]);
    let c = common(&q);
    let q: Vec<Cube> = q.into_iter().map(|x| x & !c).collect();
    cube_expr(c | l).and(factor(&q)).or(factor(&r))
}

/// 関数 `t`（`n` 変数）の、なるべく小さい式（正と負の小さい方）。
fn express(t: &Tt, n: usize) -> Option<Expr> {
    let size = |v: &[Cube]| v.iter().map(|c| c.count_ones()).sum::<u32>();
    let form = |t: &Tt| {
        let mut v = Vec::new();
        isop(t, t, n, &mut v).map(|_| v)
    };
    match (form(t), form(&t.map(|w| !w))) {
        (Some(p), Some(q)) if size(&q) < size(&p) => Some(factor(&q).not()),
        (Some(p), _) => Some(factor(&p)),
        (None, Some(q)) => Some(factor(&q).not()),
        _ => None,
    }
}

/// 式を作るのに新しく要るノードの数と、もうあるならそのリテラル。`freed`（置き換えで消えるノード）は使えば残るので、数える。
fn cost(g: &G, e: &Expr, leaves: &[u32], freed: &[u32], n: &mut usize) -> Option<Lit> {
    match e {
        Expr::Const(b) => Some(if *b { LIT_TRUE } else { LIT_FALSE }),
        Expr::Leaf(v, neg) => Some(leaves[*v] << 1 | *neg as Lit),
        Expr::And(x, neg) => {
            let (a, b) = (cost(g, &x.0, leaves, freed, n), cost(g, &x.1, leaves, freed, n));
            let l = match (a, b) {
                (Some(a), Some(b)) => g.find(a, b).filter(|&l| !freed.contains(&lit_node(l))),
                _ => None,
            };
            *n += l.is_none() as usize;
            l.map(|l| l ^ *neg as Lit)
        }
    }
}

fn build(g: &mut G, e: &Expr, leaves: &[u32]) -> Lit {
    match e {
        Expr::Const(b) => if *b { LIT_TRUE } else { LIT_FALSE },
        Expr::Leaf(v, neg) => leaves[*v] << 1 | *neg as Lit,
        Expr::And(x, neg) => {
            let (a, b) = (build(g, &x.0, leaves), build(g, &x.1, leaves));
            g.and(a, b) ^ *neg as Lit
        }
    }
}

/// n の範囲の葉（`MAX_LEAVES` 個まで）を決める。
fn cut(g: &G, n: u32, leaves: &mut Vec<u32>, inner: &mut Vec<u32>) {
    leaves.clear();
    inner.clear();
    leaves.push(n);
    while inner.len() < MAX_NODES {
        let seen = |q: u32| q == 0 || leaves.contains(&q) || inner.contains(&q);
        let next = leaves
            .iter()
            .enumerate()
            .filter_map(|(k, &l)| {
                let (a, b) = g.fanin[l as usize]?;
                Some((!seen(lit_node(a)) as usize + !seen(lit_node(b)) as usize, k))
            })
            .min()
            .filter(|m| leaves.len() + m.0 <= MAX_LEAVES + 1);
        let Some((_, k)) = next else { break };
        let v = leaves.swap_remove(k);
        inner.push(v);
        let (a, b) = g.fanin[v as usize].unwrap();
        for q in [lit_node(a), lit_node(b)] {
            if q != 0 && !leaves.contains(&q) && !inner.contains(&q) {
                leaves.push(q);
            }
        }
    }
    leaves.sort_unstable();
}

/// 範囲の中のノードの関数。
fn eval(g: &G, l: Lit, leaves: &[u32], inner: &[u32], val: &mut Vec<Option<Tt>>) -> Tt {
    let n = lit_node(l);
    let t = if n == 0 {
        [0; WORDS]
    } else if let Some(v) = leaves.iter().position(|&x| x == n) {
        var(v)
    } else {
        let k = inner.iter().position(|&x| x == n).expect("範囲の中のノード");
        match val[k] {
            Some(t) => t,
            None => {
                let (a, b) = g.fanin[n as usize].unwrap();
                let (x, y) = (eval(g, a, leaves, inner, val), eval(g, b, leaves, inner, val));
                let t = zip(&x, &y, |x, y| x & y);
                val[k] = Some(t);
                t
            }
        }
    };
    if lit_compl(l) { t.map(|w| !w) } else { t }
}

/// 1 回分。置き換えたノードの数を返す。
fn pass(g: &mut G, zero_cost: bool) -> usize {
    let (mut leaves, mut inner, mut val, mut freed) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut changed = 0;
    for i in 0..g.fanin.len() as u32 {
        if g.dead[i as usize] || g.fanin[i as usize].is_none() || g.refs[i as usize] == 0 {
            continue;
        }
        cut(g, i, &mut leaves, &mut inner);
        g.mffc(i, &leaves, &mut freed);
        // 2 入力の式より小さくはならない
        if freed.len() < 2 {
            continue;
        }
        val.clear();
        val.resize(inner.len(), None);
        let t = eval(g, i << 1, &leaves, &inner, &mut val);
        let Some(e) = express(&t, leaves.len()) else { continue };
        let mut n = 0;
        let lit = cost(g, &e, &leaves, &freed, &mut n);
        if lit.is_some_and(|l| lit_node(l) == i) || n > freed.len() || (n == freed.len() && !zero_cost) {
            continue;
        }
        changed += g.commit(i, &leaves, |g| build(g, &e, &leaves)) as usize;
    }
    changed
}

/// AIG を組み直す。`zero_cost` なら、ノードの数が同じでも形を変える。
pub fn refactor(aig: &Aig, pos: &[Lit], zero_cost: bool) -> (Aig, Vec<Lit>) {
    let mut g = G::new(aig, pos);
    if pass(&mut g, zero_cost) == 0 {
        return (aig.clone(), pos.to_vec());
    }
    match rebuild(&g, aig) {
        Some(r) if zero_cost || r.0.num_ands() <= aig.num_ands() => r,
        _ => (aig.clone(), pos.to_vec()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval_expr(e: &Expr) -> Tt {
        match e {
            Expr::Const(b) => [if *b { !0 } else { 0 }; WORDS],
            Expr::Leaf(v, n) => var(*v).map(|w| if *n { !w } else { w }),
            Expr::And(x, n) => zip(&eval_expr(&x.0), &eval_expr(&x.1), |a, b| a & b).map(|w| if *n { !w } else { w }),
        }
    }

    fn ands(e: &Expr) -> usize {
        match e {
            Expr::And(x, _) => 1 + ands(&x.0) + ands(&x.1),
            _ => 0,
        }
    }

    /// 因数分解した式が元の関数と同じ。
    #[test]
    fn express_keeps_function() {
        let mut x = 0x1234_5678_9ABC_DEF1u64;
        let mut rnd = || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x
        };
        for n in [5, 8, 10] {
            for _ in 0..50 {
                // ランダムな積の和
                let t = (0..6).fold([0; WORDS], |t, _| {
                    let c = (0..n).fold([!0; WORDS], |c, v| match rnd() % 3 {
                        0 => zip(&c, &var(v), |a, b| a & b),
                        1 => zip(&c, &var(v), |a, b| a & !b),
                        _ => c,
                    });
                    zip(&t, &c, |a, b| a | b)
                });
                assert_eq!(eval_expr(&express(&t, n).unwrap()), t);
            }
        }
    }

    /// (a | b) & (c | d | e) & f の積和形から、元の 5 個の演算の形に戻る。
    #[test]
    fn factors_product() {
        let or = |a: &Tt, b: &Tt| zip(a, b, |x, y| x | y);
        let and = |a: &Tt, b: &Tt| zip(a, b, |x, y| x & y);
        let t = and(&and(&or(&var(0), &var(1)), &or(&or(&var(2), &var(3)), &var(4))), &var(5));
        let mut v = Vec::new();
        isop(&t, &t, 6, &mut v).unwrap();
        assert_eq!(ands(&factor(&v)), 5);
    }

    /// ランダムな AIG を組み直しても（書き換え・同じノードのまとめも）、出力の関数が変わらない。
    #[test]
    fn graph_keeps_function() {
        let mut x = 0xDEAD_BEEF_1234_5677u64;
        let mut rnd = |n: usize| {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            (x >> 20) as usize % n
        };
        let sim = |g: &Aig, pos: &[Lit]| -> Vec<Tt> {
            let mut v: Vec<Tt> = Vec::new();
            let get = |v: &[Tt], l: Lit| v[lit_node(l) as usize].map(|w| if lit_compl(l) { !w } else { w });
            for nd in &g.nodes {
                v.push(match *nd {
                    crate::aig::Node::Const0 => [0; WORDS],
                    crate::aig::Node::Pi(k) => {
                        let wir::Net::Cell(c, _) = g.pis[k as usize] else { unreachable!() };
                        var(c.index())
                    }
                    crate::aig::Node::And(a, b) => zip(&get(&v, a), &get(&v, b), |a, b| a & b),
                });
            }
            pos.iter().map(|&l| get(&v, l)).collect()
        };
        for _ in 0..30 {
            let mut g = Aig::new();
            let mut lits: Vec<Lit> = (0..10).map(|i| g.add_pi(wir::Net::Cell(wir::CellId(i), 0))).collect();
            for _ in 0..200 {
                // 近くのノードどうしをつなぐ（深い形にする）
                let near = |r: usize, n: usize| if r < 10 { r } else { n - 1 - (r - 10).min(n - 1) };
                let n = lits.len();
                let (a, b) = (lits[near(rnd(40), n)], lits[near(rnd(40), n)]);
                let l = g.and(a ^ rnd(2) as Lit, b ^ rnd(2) as Lit);
                lits.push(l);
            }
            let pos: Vec<Lit> = lits[lits.len() - 20..].to_vec();
            let want = sim(&g, &pos);
            for zero in [false, true] {
                let (h, p) = refactor(&g, &pos, zero);
                assert_eq!(sim(&h, &p), want);
                let (h, p) = crate::rewrite::rewrite(&h, &p, 2, zero);
                assert_eq!(sim(&h, &p), want);
                let (h, p) = crate::fraig::fraig(&h, &p);
                assert_eq!(sim(&h, &p), want);
            }
        }
    }
}
