//! 少ない入力だけで決まる論理のかたまり（`case` で書いた定数表、命令のデコーダなど）を、真理値表から作り直す。
//!
//! `case` の定数表は「値の比較 → 結果の選択」の形に展開される。出力ごとに OR をまとめ直すような大きな組み替えは、
//! 局所的な書き換え（[`crate::rewrite`]）では見つからないので、SHA-256 の K（6 入力・32 出力）が LUT 347 個になっていた
//! （LUT4 4 個と MUX2 なら 1 出力 4 個、計 128 個）。
//!
//! 1. 台（外部入力の集合）が [`MAX_VARS`] 以下のノードのうち、外で使われるもの（PO か、台がもっと大きいノードの入力）を根とし、
//!    台が含まれるものどうしをまとめる。
//! 2. 根の真理値表から、4 変数の葉の関数（LUT4 になる）を残りの変数で選ぶ形を作る。葉の 4 変数は、全部の根で
//!    違う葉の関数がいちばん少なくなる組を選ぶ（反転は同じとみなす）。
//! 3. 元の形と作り直した形を同じ LUT マップで比べ（どちらも書き換えの前後の小さい方）、はっきり小さくなり、深くならないときだけ置き換える。

use std::collections::{BTreeMap, BTreeSet, HashSet};

use crate::SynthOptions;
use crate::aig::{Aig, LIT_FALSE, LIT_TRUE, Lit, Node, balance, lit_node};

const MAX_VARS: usize = 8;
/// これより小さいかたまり（AND の数）は見ない。
const MIN_ANDS: usize = 12;
/// 置き換える条件: 面積が元のこの割合以下で、これ以上減る。かたまりだけの見積もりは、全体でマップしたときと数個ずれるので、
/// 少ししか減らないものを置き換えると、全体ではかえって増えることがある（RV32IC で 16 個増えた）。
const MAX_RATIO: f32 = 0.7;
const MIN_GAIN: f32 = 5.0;

/// 8 変数までの真理値表。
type Tt = [u64; 4];

fn bit(t: &Tt, m: usize) -> bool {
    (t[m >> 6] >> (m & 63)) & 1 == 1
}

fn var_tt(k: usize) -> Tt {
    let mut t = [0; 4];
    for m in 0..256 {
        if (m >> k) & 1 == 1 {
            t[m >> 6] |= 1 << (m & 63);
        }
    }
    t
}

/// 論理のかたまりを作り直した AIG と出力を返す（置き換えるものがなければ None）。
pub fn resynth(g: &Aig, pos: &[Lit], opts: &SynthOptions) -> Option<(Aig, Vec<Lit>)> {
    let n = g.nodes.len();
    let mut live = vec![false; n];
    for &l in pos {
        live[lit_node(l) as usize] = true;
    }
    for i in (0..n).rev() {
        if let (true, Node::And(a, b)) = (live[i], g.nodes[i]) {
            live[lit_node(a) as usize] = true;
            live[lit_node(b) as usize] = true;
        }
    }
    // 台（None = MAX_VARS を超える）
    let mut sup: Vec<Option<Vec<u32>>> = vec![Some(Vec::new()); n];
    for i in 0..n {
        sup[i] = match g.nodes[i] {
            Node::Const0 => Some(Vec::new()),
            Node::Pi(_) => Some(vec![i as u32]),
            Node::And(a, b) => match (&sup[lit_node(a) as usize], &sup[lit_node(b) as usize]) {
                (Some(x), Some(y)) => {
                    let mut v = x.clone();
                    v.extend(y);
                    v.sort_unstable();
                    v.dedup();
                    (v.len() <= MAX_VARS).then_some(v)
                }
                _ => None,
            },
        };
    }
    // 外で使われるノード
    let mut exposed = vec![false; n];
    for &l in pos {
        exposed[lit_node(l) as usize] = true;
    }
    for i in 0..n {
        if let (true, None, Node::And(a, b)) = (live[i], &sup[i], g.nodes[i]) {
            exposed[lit_node(a) as usize] = true;
            exposed[lit_node(b) as usize] = true;
        }
    }
    // 台ごとにまとめる（大きい台から。含まれる台はそこへ入れる）
    let mut by_sup: BTreeMap<&Vec<u32>, Vec<u32>> = BTreeMap::new();
    for i in 0..n {
        if let (true, true, Node::And(..), Some(s)) = (live[i], exposed[i], g.nodes[i], &sup[i]) {
            by_sup.entry(s).or_default().push(i as u32);
        }
    }
    let mut sets: Vec<&Vec<u32>> = by_sup.keys().copied().collect();
    sets.sort_by_key(|s| std::cmp::Reverse(s.len()));
    let mut groups: Vec<(&Vec<u32>, Vec<u32>)> = Vec::new();
    for s in sets {
        match groups.iter_mut().find(|(t, _)| s.iter().all(|x| t.binary_search(x).is_ok())) {
            Some((_, r)) => r.extend(&by_sup[s]),
            None => groups.push((s, by_sup[s].clone())),
        }
    }
    // かたまりのノード（根から外部入力まで）
    let mut cones: Vec<(&Vec<u32>, BTreeSet<u32>)> = groups
        .into_iter()
        .filter(|(s, _)| s.len() > 4)
        .map(|(s, roots)| {
            let mut cone = BTreeSet::new();
            let mut st = roots;
            while let Some(x) = st.pop() {
                if let Node::And(a, b) = g.nodes[x as usize]
                    && cone.insert(x)
                {
                    st.extend([lit_node(a), lit_node(b)]);
                }
            }
            (s, cone)
        })
        .filter(|(_, c)| c.len() >= MIN_ANDS)
        .collect();
    cones.sort_by_key(|(_, c)| std::cmp::Reverse(c.len()));

    let mut out = Aig::new();
    let mut map: Vec<Option<Lit>> = vec![None; n];
    map[0] = Some(LIT_FALSE);
    for i in 0..n {
        if let Node::Pi(k) = g.nodes[i] {
            map[i] = Some(out.add_pi(g.pis[k as usize]));
        }
    }
    let mut used: HashSet<u32> = HashSet::new();
    let mut changed = false;
    for (s, cone) in cones {
        // ほかのかたまりと重なるものは、先に見た大きい方だけ
        if cone.iter().any(|x| used.contains(x)) {
            continue;
        }
        let roots: Vec<u32> = cone.iter().copied().filter(|&x| exposed[x as usize]).collect();
        // 元の形と真理値表
        let mut old = Aig::new();
        let mut lit: BTreeMap<u32, Lit> = BTreeMap::from([(0, LIT_FALSE)]);
        let mut tt: BTreeMap<u32, Tt> = BTreeMap::from([(0, [0; 4])]);
        for (k, &p) in s.iter().enumerate() {
            let Node::Pi(q) = g.nodes[p as usize] else { unreachable!() };
            lit.insert(p, old.add_pi(g.pis[q as usize]));
            tt.insert(p, var_tt(k));
        }
        for &x in &cone {
            let Node::And(a, b) = g.nodes[x as usize] else { unreachable!() };
            let (na, nb) = (lit_node(a), lit_node(b));
            let l = old.and(lit[&na] ^ (a & 1), lit[&nb] ^ (b & 1));
            lit.insert(x, l);
            let inv = |l: Lit| if l & 1 == 1 { u64::MAX } else { 0 };
            let (ta, tb) = (tt[&na], tt[&nb]);
            tt.insert(x, std::array::from_fn(|w| (ta[w] ^ inv(a)) & (tb[w] ^ inv(b))));
        }
        let old_pos: Vec<Lit> = roots.iter().map(|r| lit[r]).collect();
        let tts: Vec<Tt> = roots.iter().map(|r| tt[r]).collect();
        // 作り直した形
        let leaf = best_leaf_vars(&tts, s.len());
        let mut new = Aig::new();
        let vars: Vec<Lit> = old.pis.iter().map(|&p| new.add_pi(p)).collect();
        let new_pos: Vec<Lit> = tts.iter().map(|t| build(&mut new, t, &vars, &leaf)).collect();
        let area = |g: &Aig, p: &[Lit]| {
            let (b, q) = balance(g, p);
            let x = crate::lutmap::area_depth(&b, &q, opts);
            let (r, q) = crate::rewrite::rewrite(g, p, 2, false);
            let (b, q) = balance(&r, &q);
            let y = crate::lutmap::area_depth(&b, &q, opts);
            if y.0 < x.0 { y } else { x }
        };
        let ((a0, d0), (a1, d1)) = (area(&old, &old_pos), area(&new, &new_pos));
        if a1 > a0 * MAX_RATIO || a0 - a1 < MIN_GAIN || d1 > d0 {
            continue;
        }
        log::debug!("表: 入力 {}、出力 {}、AND {}: 面積 {a0:.1} → {a1:.1}、深さ {d0} → {d1}", s.len(), roots.len(), cone.len());
        changed = true;
        used.extend(&cone);
        let vars: Vec<Lit> = s.iter().map(|&p| map[p as usize].unwrap()).collect();
        for (&r, t) in roots.iter().zip(&tts) {
            map[r as usize] = Some(build(&mut out, t, &vars, &leaf));
        }
    }
    if !changed {
        return None;
    }
    // 残りを、置き換えた根で止めて写す（使わなくなった元のノードは入れない）
    let mut need = vec![false; n];
    for &l in pos {
        need[lit_node(l) as usize] = true;
    }
    for i in (0..n).rev() {
        if let (true, None, Node::And(a, b)) = (need[i], map[i], g.nodes[i]) {
            need[lit_node(a) as usize] = true;
            need[lit_node(b) as usize] = true;
        }
    }
    for i in 0..n {
        if let (true, None, Node::And(a, b)) = (need[i], map[i], g.nodes[i]) {
            let f = |l: Lit| map[lit_node(l) as usize].unwrap() ^ (l & 1);
            map[i] = Some(out.and(f(a), f(b)));
        }
    }
    let pos = pos.iter().map(|&l| map[lit_node(l) as usize].unwrap() ^ (l & 1)).collect();
    Some((out, pos))
}

/// 残りの変数 `rest` の値が `hi` のときの、葉の 4 変数 `leaf` の関数。
fn cofactor(t: &Tt, leaf: &[usize], rest: &[usize], hi: usize) -> u16 {
    let base: usize = rest.iter().enumerate().map(|(j, &v)| ((hi >> j) & 1) << v).sum();
    let l = |j: usize, lo: usize| ((lo >> j) & 1) << leaf[j];
    (0..16).fold(0, |a, lo| a | (bit(t, base | l(0, lo) | l(1, lo) | l(2, lo) | l(3, lo)) as u16) << lo)
}

fn rest_of(leaf: &[usize], n: usize) -> Vec<usize> {
    (0..n).filter(|v| !leaf.contains(v)).collect()
}

/// 葉にする 4 変数: 全部の出力で、違う葉の関数（定数と 1 変数のものは数えない）がいちばん少なくなる組。
fn best_leaf_vars(tts: &[Tt], n: usize) -> Vec<usize> {
    const VARS: [u16; 4] = [0xAAAA, 0xCCCC, 0xF0F0, 0xFF00];
    // 関数ごとの、最後に数えた組の番号
    let mut seen = vec![0u32; 1 << 16];
    let mut best: Option<(usize, Vec<usize>)> = None;
    'set: for m in (0u32..1 << n).filter(|m| m.count_ones() == 4) {
        let leaf: Vec<usize> = (0..n).filter(|v| (m >> v) & 1 == 1).collect();
        let rest = rest_of(&leaf, n);
        let mut k = 0;
        for t in tts {
            for hi in 0..1usize << rest.len() {
                let f = cofactor(t, &leaf, &rest, hi);
                let f = f.min(!f);
                if f != 0 && !VARS.contains(&f) && !VARS.contains(&!f) && std::mem::replace(&mut seen[f as usize], m) != m {
                    k += 1;
                    // いちばん少ない組より少なくならない
                    if best.as_ref().is_some_and(|b| k >= b.0) {
                        continue 'set;
                    }
                }
            }
        }
        if best.as_ref().is_none_or(|b| k < b.0) {
            best = Some((k, leaf));
        }
    }
    best.unwrap().1
}

/// 真理値表を、葉の 4 変数の関数を残りの変数で選ぶ形で作る。
fn build(g: &mut Aig, t: &Tt, vars: &[Lit], leaf: &[usize]) -> Lit {
    let rest = rest_of(leaf, vars.len());
    let lv: Vec<Lit> = leaf.iter().map(|&v| vars[v]).collect();
    let mut cur: Vec<Lit> = (0..1usize << rest.len())
        .map(|hi| {
            let f = cofactor(t, leaf, &rest, hi);
            // 反転どうしの関数を同じノードにする
            if f & 1 == 1 { lut4(g, !f, &lv) ^ 1 } else { lut4(g, f, &lv) }
        })
        .collect();
    for &v in &rest {
        cur = cur.chunks(2).map(|c| g.mux(vars[v], c[0], c[1])).collect();
    }
    cur[0]
}

fn lut4(g: &mut Aig, f: u16, vars: &[Lit]) -> Lit {
    fn rec(g: &mut Aig, f: u16, k: usize, vars: &[Lit]) -> Lit {
        // f は下位 2^k ビット
        let full = if k == 4 { u16::MAX } else { (1 << (1 << k)) - 1 };
        if f == 0 {
            return LIT_FALSE;
        }
        if f == full {
            return LIT_TRUE;
        }
        let half = 1 << (k - 1);
        let m = (1u16 << half) - 1;
        let lo = rec(g, f & m, k - 1, vars);
        let hi = rec(g, (f >> half) & m, k - 1, vars);
        g.mux(vars[k - 1], lo, hi)
    }
    rec(g, f, 4, vars)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(g: &Aig, pos: &[Lit], m: usize) -> Vec<bool> {
        let mut v = vec![false; g.nodes.len()];
        for (i, nd) in g.nodes.iter().enumerate() {
            v[i] = match *nd {
                Node::Const0 => false,
                Node::Pi(k) => {
                    let wir::Net::Cell(c, _) = g.pis[k as usize] else { unreachable!() };
                    (m >> c.0) & 1 == 1
                }
                Node::And(a, b) => (v[lit_node(a) as usize] ^ (a & 1 == 1)) & (v[lit_node(b) as usize] ^ (b & 1 == 1)),
            };
        }
        pos.iter().map(|&l| v[lit_node(l) as usize] ^ (l & 1 == 1)).collect()
    }

    /// 6 入力の `case` の表（比較の結果の OR）と、表の出力に外の入力を混ぜた論理。関数は変わらず、小さくなる。
    #[test]
    fn case_table_shrinks() {
        let mut g = Aig::new();
        let v: Vec<Lit> = (0..9).map(|i| g.add_pi(wir::Net::Cell(wir::CellId(i), 0))).collect();
        let mut x = 0x1234_5678_9ABC_DEF1u64;
        let mut pos = Vec::new();
        for _ in 0..8 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let mut o = LIT_FALSE;
            for m in 0..64 {
                if (x >> m) & 1 == 1 {
                    let hit = (0..6).fold(LIT_TRUE, |a, k| g.and(a, v[k] ^ ((m >> k) & 1 == 0) as Lit));
                    o = g.or(o, hit);
                }
            }
            pos.push(o);
        }
        // 表の外の論理（台が大きい）と、置き換えない小さな論理
        let t = g.xor(v[6], v[7]);
        let u = g.xor(t, v[8]);
        let w = g.xor(u, pos[0]);
        let z = g.and(w, pos[1] ^ 1);
        pos.extend([z, t]);
        let opts = SynthOptions::default();
        let (h, q) = resynth(&g, &pos, &opts).expect("置き換わる");
        for m in 0..512 {
            assert_eq!(eval(&g, &pos, m), eval(&h, &q, m), "{m:#x}");
        }
        let (a, b) = (crate::lutmap::area_depth(&g, &pos, &opts), crate::lutmap::area_depth(&h, &q, &opts));
        assert!(b.0 < a.0 * 0.7, "{a:?} → {b:?}");
    }
}
