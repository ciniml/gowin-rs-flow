//! 遅い経路の論理を浅い形に作り直す（SOP balancing）。
//!
//! 文献: A. Mishchenko et al., "Delay optimization using SOP balancing," ICCAD 2011。
//!
//! ノードごとに 6 入力以下のカットを調べ、カットの関数を積和形（ISOP）にして、AND も OR も早く着く入力から順に
//! 2 つずつまとめたときの到着時刻を求める。いちばん早くなるカットで作り直すと、`if a { … } else if b { … }` のような
//! 直列の優先順位の論理が浅い木になる。論理は増えるので、必要時刻に間に合わないノードだけに使い、残りは元の AND のままにする。
//! 結果は LUT マップの選択肢（[`crate::choice`]）の 1 つにする。使うかどうかは LUT マップが決める。

use wir::fasthash::HashMap;
use std::rc::Rc;

use crate::aig::{Aig, LIT_FALSE, LIT_TRUE, Lit, Node, lit_compl, lit_node, not};

const K: usize = 6;
const MAX_CUTS: usize = 8;
/// 積の数がこれより多い形は使わない。
const MAX_CUBES: usize = 12;
/// AND 1 段の遅延（LUT 1 段 = 20 の単位。LUT 1 段に AND がおよそ 2.5 段入る）。
pub const D_AND: u32 = 8;

const VARS: [u64; K] = [
    0xAAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000,
];

/// 積: 正のリテラルの変数と、負のリテラルの変数。
type Cube = (u8, u8);

/// Minato–Morreale の ISOP。`lo` ⊆ f ⊆ `hi` の冗長でない積和形と、その関数。
fn isop(lo: u64, hi: u64, k: usize, out: &mut Vec<Cube>) -> u64 {
    if lo == 0 {
        return 0;
    }
    if hi == u64::MAX {
        out.push((0, 0));
        return u64::MAX;
    }
    let cof = |t: u64, v: usize| {
        let s = 1 << v;
        let (a, b) = (t & !VARS[v], t & VARS[v]);
        (a | a << s, b | b >> s)
    };
    // 関数が依存する、いちばん上の変数で分ける
    let v = (0..k).rev().find(|&v| cof(lo, v).0 != cof(lo, v).1 || cof(hi, v).0 != cof(hi, v).1).expect("定数でない");
    let ((l0, l1), (h0, h1)) = (cof(lo, v), cof(hi, v));
    let a = out.len();
    let f0 = isop(l0 & !h1, h0, v, out);
    let b = out.len();
    let f1 = isop(l1 & !h0, h1, v, out);
    let c = out.len();
    let f2 = isop(l0 & !f0 | l1 & !f1, h0 & h1, v, out);
    out[a..b].iter_mut().for_each(|x| x.1 |= 1 << v);
    out[b..c].iter_mut().for_each(|x| x.0 |= 1 << v);
    f0 & !VARS[v] | f1 & VARS[v] | f2
}

/// 早いものから 2 つずつまとめたときの到着時刻。
fn join_time(t: &mut Vec<u32>) -> u32 {
    while t.len() > 1 {
        t.sort_unstable_by(|a, b| b.cmp(a));
        let (_, y) = (t.pop(), t.pop().unwrap());
        t.push(y + D_AND);
    }
    t.pop().unwrap_or(0)
}

fn sop_time(cubes: &[Cube], at: &[u32], buf: &mut Vec<u32>, ors: &mut Vec<u32>) -> u32 {
    ors.clear();
    for &(p, n) in cubes {
        buf.clear();
        buf.extend(at.iter().enumerate().filter(|(i, _)| (p | n) >> i & 1 == 1).map(|(_, &a)| a));
        ors.push(join_time(buf));
    }
    join_time(ors)
}

/// 早いものから 2 つずつ AND する。
fn join(g: &mut Aig, v: &mut Vec<(u32, Lit)>) -> (u32, Lit) {
    while v.len() > 1 {
        v.sort_unstable_by(|a, b| b.cmp(a));
        let (x, y) = (v.pop().unwrap(), v.pop().unwrap());
        let l = g.and(x.1, y.1);
        v.push((y.0 + D_AND, l));
    }
    v.pop().unwrap_or((0, LIT_TRUE))
}

#[derive(Clone)]
struct Cut {
    leaves: Vec<u32>,
    tt: u64,
    time: u32,
    /// 否定の方を積和形にする。
    neg: bool,
}

fn merge(a: &[u32], b: &[u32]) -> Option<Vec<u32>> {
    let mut v = Vec::with_capacity(K);
    let (mut i, mut j) = (0, 0);
    while i < a.len() || j < b.len() {
        if v.len() == K {
            return None;
        }
        let x = match (a.get(i), b.get(j)) {
            (Some(&x), Some(&y)) => x.min(y),
            (Some(&x), None) | (None, Some(&x)) => x,
            _ => unreachable!(),
        };
        i += (a.get(i) == Some(&x)) as usize;
        j += (b.get(j) == Some(&x)) as usize;
        v.push(x);
    }
    Some(v)
}

/// 葉 `from` の真理値表を、葉 `to`（from を含む）の真理値表にする。
fn expand(tt: u64, from: &[u32], to: &[u32]) -> u64 {
    let mut t = tt;
    // 上の変数から順に、行き先の位置と入れ替える（from の k 番目 → to の位置 p ≥ k。p は空いている = 依存しない）
    for k in (0..from.len()).rev() {
        let p = to.iter().position(|&x| x == from[k]).unwrap();
        if p != k {
            let (sk, sp) = (1u32 << k, 1u32 << p);
            let up = t & VARS[k] & !VARS[p]; // k = 1, p = 0
            let dn = t & !VARS[k] & VARS[p];
            t = t & !(VARS[k] ^ VARS[p]) | up << (sp - sk) | dn >> (sp - sk);
        }
    }
    t
}

/// 戻り値: 作り直した AIG、出力、元のノード → 同じ関数のリテラル（作り直した AIG にないノードは None）。
/// `arrival`: 外部入力のノードの到着時刻（ほかのノードの分は見ない）。`required`: 出力のノードの必要時刻（出力でなければ u32::MAX）。
pub fn sop_balance(g: &Aig, pos: &[Lit], arrival: &[u32], required: &[u32]) -> (Aig, Vec<Lit>, Vec<Option<Lit>>) {
    let n = g.nodes.len();
    let mut at = vec![0u32; n];
    let mut cuts: Vec<Vec<Cut>> = vec![Vec::new(); n];
    let mut covers: HashMap<u64, Option<Rc<Vec<Cube>>>> = HashMap::default();
    let mut cover = |tt: u64| -> Option<Rc<Vec<Cube>>> {
        covers
            .entry(tt)
            .or_insert_with(|| {
                let mut v = Vec::new();
                isop(tt, tt, K, &mut v);
                (v.len() <= MAX_CUBES).then(|| Rc::new(v))
            })
            .clone()
    };
    let (mut b1, mut b2) = (Vec::new(), Vec::new());
    let trivial = |x: u32| Cut { leaves: vec![x], tt: VARS[0], time: 0, neg: false };
    for i in 0..n {
        let Node::And(a, b) = g.nodes[i] else {
            at[i] = arrival[i];
            continue;
        };
        let (na, nb) = (lit_node(a), lit_node(b));
        let direct = at[na as usize].max(at[nb as usize]) + D_AND;
        let mut cand: Vec<Cut> = Vec::new();
        let (ta, tb) = (trivial(na), trivial(nb));
        for x in cuts[na as usize].iter().chain([&ta]) {
            for y in cuts[nb as usize].iter().chain([&tb]) {
                let Some(leaves) = merge(&x.leaves, &y.leaves) else { continue };
                if cand.iter().any(|c| c.leaves == leaves) {
                    continue;
                }
                let tx = expand(x.tt, &x.leaves, &leaves) ^ if lit_compl(a) { u64::MAX } else { 0 };
                let ty = expand(y.tt, &y.leaves, &leaves) ^ if lit_compl(b) { u64::MAX } else { 0 };
                let tt = tx & ty;
                let ats: Vec<u32> = leaves.iter().map(|&l| at[l as usize]).collect();
                let mut time = u32::MAX;
                let mut neg = false;
                for ng in [false, true] {
                    if let Some(c) = cover(if ng { !tt } else { tt }) {
                        let t = sop_time(&c, &ats, &mut b1, &mut b2);
                        if t < time {
                            (time, neg) = (t, ng);
                        }
                    }
                }
                if time != u32::MAX {
                    cand.push(Cut { leaves, tt, time, neg });
                }
            }
        }
        cand.sort_by(|p, q| (p.time, p.leaves.len()).cmp(&(q.time, q.leaves.len())).then_with(|| p.leaves.cmp(&q.leaves)));
        cand.truncate(MAX_CUTS);
        at[i] = cand.first().map_or(direct, |c| c.time.min(direct));
        cuts[i] = cand;
    }
    // 必要時刻に間に合うなら元の AND、間に合わなければ間に合うカットのうち葉のいちばん少ないもの（なければいちばん早いもの）
    let mut req = required.to_vec();
    let mut need = vec![false; n];
    let mut pick: Vec<Option<usize>> = vec![None; n];
    for &l in pos {
        need[lit_node(l) as usize] = true;
    }
    for i in (0..n).rev() {
        let Node::And(a, b) = g.nodes[i] else { continue };
        if !need[i] {
            continue;
        }
        let (na, nb) = (lit_node(a) as usize, lit_node(b) as usize);
        let direct = at[na].max(at[nb]) + D_AND;
        if direct > req[i] && cuts[i].first().is_some_and(|c| c.time < direct) {
            let k = (0..cuts[i].len()).filter(|&k| cuts[i][k].time <= req[i]).min_by_key(|&k| cuts[i][k].leaves.len()).unwrap_or(0);
            let c = &cuts[i][k];
            pick[i] = Some(k);
            // 葉ごとの必要時刻: その葉だけが遅れたときに許される分（葉の遅れの余裕はカット全体の余裕で代える）
            let slack = req[i].saturating_sub(c.time);
            for &l in &c.leaves {
                let l = l as usize;
                need[l] = true;
                req[l] = req[l].min(at[l].saturating_add(slack));
            }
        } else {
            for l in [na, nb] {
                need[l] = true;
                req[l] = req[l].min(if req[i] == u32::MAX { u32::MAX } else { req[i].saturating_sub(D_AND) });
            }
        }
    }
    let mut out = Aig::new();
    let mut map: Vec<Lit> = vec![LIT_FALSE; n];
    let mut t2 = vec![0u32; n];
    for i in 0..n {
        match g.nodes[i] {
            Node::Const0 => {}
            Node::Pi(k) => {
                map[i] = out.add_pi(g.pis[k as usize]);
                t2[i] = arrival[i];
            }
            Node::And(..) if !need[i] => {}
            Node::And(a, b) => match pick[i] {
                None => {
                    let (na, nb) = (lit_node(a) as usize, lit_node(b) as usize);
                    map[i] = out.and(map[na] ^ (a & 1), map[nb] ^ (b & 1));
                    t2[i] = t2[na].max(t2[nb]) + D_AND;
                }
                Some(k) => {
                    let c = &cuts[i][k];
                    let cv = cover(if c.neg { !c.tt } else { c.tt }).unwrap();
                    let mut ors = Vec::new();
                    for &(p, m) in cv.iter() {
                        let mut v: Vec<(u32, Lit)> = Vec::new();
                        for (j, &l) in c.leaves.iter().enumerate() {
                            let l = l as usize;
                            if p >> j & 1 == 1 {
                                v.push((t2[l], map[l]));
                            } else if m >> j & 1 == 1 {
                                v.push((t2[l], not(map[l])));
                            }
                        }
                        let (t, x) = join(&mut out, &mut v);
                        ors.push((t, not(x)));
                    }
                    // OR = NOT(AND(NOT …))
                    let (t, x) = join(&mut out, &mut ors);
                    map[i] = if c.neg { x } else { not(x) };
                    t2[i] = t;
                }
            },
        }
    }
    let pos = pos.iter().map(|&l| map[lit_node(l) as usize] ^ (l & 1)).collect();
    let map = (0..n).map(|i| (need[i] && matches!(g.nodes[i], Node::And(..))).then_some(map[i])).collect();
    (out, pos, map)
}

#[cfg(test)]
mod tests {
    use super::*;
    use wir::{CellId, Net};

    fn eval(g: &Aig, pos: &[Lit], m: u64) -> Vec<bool> {
        let mut v = vec![false; g.nodes.len()];
        for (i, nd) in g.nodes.iter().enumerate() {
            v[i] = match *nd {
                Node::Const0 => false,
                Node::Pi(k) => {
                    let Net::Cell(_, b) = g.pis[k as usize] else { unreachable!() };
                    m >> b & 1 == 1
                }
                Node::And(a, b) => (v[lit_node(a) as usize] ^ lit_compl(a)) & (v[lit_node(b) as usize] ^ lit_compl(b)),
            };
        }
        pos.iter().map(|&l| v[lit_node(l) as usize] ^ lit_compl(l)).collect()
    }

    fn level(g: &Aig, l: Lit) -> u32 {
        let mut v = vec![0; g.nodes.len()];
        for (i, nd) in g.nodes.iter().enumerate() {
            if let Node::And(a, b) = *nd {
                v[i] = 1 + v[lit_node(a) as usize].max(v[lit_node(b) as usize]);
            }
        }
        v[lit_node(l) as usize]
    }

    /// ISOP が元の関数と同じこと（乱数の真理値表）。
    #[test]
    fn isop_matches() {
        let mut x = 0x1234_5678_9abc_def1u64;
        for _ in 0..2000 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let tt = x & x.rotate_left(21);
            let mut v = Vec::new();
            assert_eq!(isop(tt, tt, K, &mut v), tt);
            let f = v.iter().fold(0u64, |f, &(p, m)| {
                f | (0..K).fold(u64::MAX, |c, i| {
                    c & if p >> i & 1 == 1 { VARS[i] } else if m >> i & 1 == 1 { !VARS[i] } else { u64::MAX }
                })
            });
            assert_eq!(f, tt);
        }
    }

    /// 直列の優先順位のマルチプレクサ（if / else if …）が、同じ論理のまま浅くなること。
    #[test]
    fn priority_chain_gets_shallower() {
        let mut g = Aig::new();
        let pi: Vec<Lit> = (0..17).map(|i| g.add_pi(Net::Cell(CellId(0), i))).collect();
        let mut f = pi[16];
        for k in 0..8 {
            f = g.mux(pi[2 * k], f, pi[2 * k + 1]);
        }
        let n = g.nodes.len();
        let mut req = vec![u32::MAX; n];
        req[lit_node(f) as usize] = 0;
        let (h, p, _) = sop_balance(&g, &[f], &vec![0; n], &req);
        assert!(level(&h, p[0]) * 3 <= level(&g, f) * 2, "{} → {}", level(&g, f), level(&h, p[0]));
        for m in 0..1u64 << 17 {
            assert_eq!(eval(&g, &[f], m), eval(&h, &p, m));
        }
    }
}
