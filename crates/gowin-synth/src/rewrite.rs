//! AIG の書き換え（ABC の `rewrite` に当たるもの）。
//!
//! ノード n の入力 4 つ以下のカットごとに、n の関数（カットの葉の真理値表）を最小の式（AND と反転の木）で作り直したときの
//! ノードの数を数える。いまの作り方を外したときに消えるノード（葉で止めた MFFC）より少なければ置き換える。新しい式の中の
//! AND がすでにグラフにあれば（構造ハッシュで見つかれば）新しく作らないので数えない（DAG を考えた数え方）。
//! 数が同じでも置き換える（`zero_cost`。ABC の `rewrite -z`）と、構造が変わってあとの書き換え・マップが効くことがある。
//!
//! 4 入力の関数の最小の式は、すべての関数（65536 個）について式の大きさ（AND の数。反転はただ）ごとに
//! 「小さい 2 つの式の AND」を数え上げて求める（[`table`]。初回に 30 ms ほど）。

use wir::fasthash::HashMap;
use std::sync::OnceLock;

use crate::aig::{Aig, LIT_FALSE, Lit, Node, lit_compl, lit_node, not};

/// 書き換えに使う式の大きさの上限（これより大きい関数は書き換えない）。
const MAX_SIZE: u8 = 10;
/// ノードあたりに残すカットの数。
const MAX_CUTS: usize = 12;

const VARS: [u16; 4] = [0xAAAA, 0xCCCC, 0xF0F0, 0xFF00];

/// 関数ごとの最小の式。`size` が u8::MAX なら MAX_SIZE までに見つからない。
/// 大きさ 0 は定数・変数（とその反転）。それ以外は f = (g & h) ^ neg。
struct Table {
    size: Vec<u8>,
    dec: Vec<(u16, u16, bool)>,
}

fn table() -> &'static Table {
    static T: OnceLock<Table> = OnceLock::new();
    T.get_or_init(|| {
        const N: usize = 1 << 16;
        let mut size = vec![u8::MAX; N];
        let mut dec = vec![(0u16, 0u16, false); N];
        let mut by: Vec<Vec<u16>> = vec![Vec::new()];
        for f in [0u16, 0xFFFF].into_iter().chain(VARS).chain(VARS.map(|v| !v)) {
            if size[f as usize] == u8::MAX {
                size[f as usize] = 0;
                by[0].push(f);
            }
        }
        for s in 1..=MAX_SIZE as usize {
            let mut new = Vec::new();
            for a in 0..s {
                let b = s - 1 - a;
                if a > b {
                    break;
                }
                for &g in &by[a] {
                    for &h in &by[b] {
                        let f = g & h;
                        // 補元は by に両方入っているので g & h だけでよい
                        for (x, neg) in [(f, false), (!f, true)] {
                            if size[x as usize] == u8::MAX {
                                size[x as usize] = s as u8;
                                dec[x as usize] = (g, h, neg);
                                new.push(x);
                            }
                        }
                    }
                }
            }
            by.push(new);
        }
        Table { size, dec }
    })
}

#[derive(Clone, Copy, Debug)]
struct Cut {
    leaves: [u32; 4],
    n: u8,
    tt: u16,
}

impl Cut {
    fn leaves(&self) -> &[u32] {
        &self.leaves[..self.n as usize]
    }
}

/// 葉の並び `from` の真理値表を、葉の並び `to`（`from` を含む）での真理値表にする。
///
/// 真理値表 `tt` は、葉でない変数によらない（その変数の値ごとに同じ並びを繰り返す）ので、上の葉から順に 1 つずつ上の変数と入れ替えて動かす。
pub(crate) fn expand(mut tt: u16, from: &[u32], to: &[u32]) -> u16 {
    // 変数 j と j + 1 を入れ替えるときの、（動かないビット、上へ動くビット）と動く幅
    const SWAP: [(u16, u16, u32); 3] = [(0x9999, 0x2222, 1), (0xC3C3, 0x0C0C, 2), (0xF00F, 0x00F0, 4)];
    let mut p = to.len();
    for i in (0..from.len()).rev() {
        p -= 1;
        while to[p] != from[i] {
            p -= 1;
        }
        for &(keep, up, s) in &SWAP[i..p] {
            tt = (tt & keep) | ((tt & up) << s) | ((tt >> s) & up);
        }
    }
    tt
}

/// 昇順の葉の並びの和集合（4 つを超えたら None）。
pub(crate) fn merge(x: &[u32], y: &[u32]) -> Option<([u32; 4], usize)> {
    let mut out = [0; 4];
    let (mut i, mut j, mut n) = (0, 0, 0);
    while i < x.len() || j < y.len() {
        if n == 4 {
            return None;
        }
        let (a, b) = (x.get(i).copied().unwrap_or(u32::MAX), y.get(j).copied().unwrap_or(u32::MAX));
        out[n] = a.min(b);
        i += (a <= b) as usize;
        j += (b <= a) as usize;
        n += 1;
    }
    Some((out, n))
}

/// 書き換えのための、ファンアウトを持つ AIG。
pub(crate) struct G {
    /// AND の入力（AND でなければ None）。
    pub fanin: Vec<Option<(Lit, Lit)>>,
    pub refs: Vec<u32>,
    fanouts: Vec<Vec<u32>>,
    strash: HashMap<(Lit, Lit), u32>,
    pub dead: Vec<bool>,
    /// 出力になっているか（なっていたことがあるか）。
    is_po: Vec<bool>,
    pos: Vec<Lit>,
}

fn key(a: Lit, b: Lit) -> (Lit, Lit) {
    if a <= b { (a, b) } else { (b, a) }
}

impl G {
    pub fn new(g: &Aig, pos: &[Lit]) -> G {
        let n = g.nodes.len();
        let mut s = G {
            fanin: vec![None; n],
            refs: vec![0; n],
            fanouts: vec![Vec::new(); n],
            strash: HashMap::default(),
            dead: vec![false; n],
            is_po: vec![false; n],
            pos: pos.to_vec(),
        };
        for (i, nd) in g.nodes.iter().enumerate() {
            if let Node::And(a, b) = *nd {
                s.fanin[i] = Some((a, b));
                s.strash.insert(key(a, b), i as u32);
                for l in [a, b] {
                    s.refs[lit_node(l) as usize] += 1;
                    s.fanouts[lit_node(l) as usize].push(i as u32);
                }
            }
        }
        for &l in pos {
            s.refs[lit_node(l) as usize] += 1;
            s.is_po[lit_node(l) as usize] = true;
        }
        s
    }

    /// n の参照を外したときに消えるノードを `freed` に入れる（参照の数は実際に減らす）。
    fn deref(&mut self, n: u32, freed: &mut Vec<u32>) {
        let Some((a, b)) = self.fanin[n as usize] else { return };
        freed.push(n);
        for l in [a, b] {
            let k = lit_node(l);
            self.refs[k as usize] -= 1;
            if self.refs[k as usize] == 0 {
                self.deref(k, freed);
            }
        }
    }

    fn reref(&mut self, n: u32) {
        let Some((a, b)) = self.fanin[n as usize] else { return };
        for l in [a, b] {
            let k = lit_node(l);
            if self.refs[k as usize] == 0 {
                self.reref(k);
            }
            self.refs[k as usize] += 1;
        }
    }

    /// 生きている AND (a, b) があればそのリテラル。
    pub fn find(&self, a: Lit, b: Lit) -> Option<Lit> {
        if let Some(l) = trivial_and(a, b) {
            return Some(l);
        }
        let &k = self.strash.get(&key(a, b))?;
        (!self.dead[k as usize]).then_some(k << 1)
    }

    pub fn and(&mut self, a: Lit, b: Lit) -> Lit {
        if let Some(l) = self.find(a, b) {
            return l;
        }
        let k = self.fanin.len() as u32;
        self.fanin.push(Some((a, b)));
        self.refs.push(0);
        self.fanouts.push(Vec::new());
        self.dead.push(false);
        self.is_po.push(false);
        self.strash.insert(key(a, b), k);
        for l in [a, b] {
            self.refs[lit_node(l) as usize] += 1;
            self.fanouts[lit_node(l) as usize].push(k);
        }
        k << 1
    }

    /// 葉を残したまま n を外したときに消えるノードを `freed` に入れる。
    pub fn mffc(&mut self, n: u32, leaves: &[u32], freed: &mut Vec<u32>) {
        for &l in leaves {
            self.refs[l as usize] += 1;
        }
        // n の使い手は新しいものに移るので、n はかならず消える
        freed.clear();
        let r = std::mem::take(&mut self.refs[n as usize]);
        self.deref(n, freed);
        self.reref(n);
        self.refs[n as usize] = r;
        for &l in leaves {
            self.refs[l as usize] -= 1;
        }
    }

    /// n を、葉 `leaves` の式（`build` が作る）で置き換える。同じノードになったら false。
    pub fn commit(&mut self, n: u32, leaves: &[u32], build: impl FnOnce(&mut G) -> Lit) -> bool {
        // 作るあいだ葉が消えないように参照を足しておく
        for &l in leaves {
            self.refs[l as usize] += 1;
        }
        // n 自身を新しい式の中で使うと閉路になるので、作るあいだは見つからないようにする
        self.dead[n as usize] = true;
        let lit = build(self);
        self.dead[n as usize] = false;
        let k = lit_node(lit);
        self.refs[k as usize] += 1;
        if k != n {
            self.replace(n, lit);
        }
        for &l in [k].iter().chain(leaves) {
            self.refs[l as usize] -= 1;
            if self.refs[l as usize] == 0 {
                self.kill(l);
            }
        }
        k != n
    }

    /// 参照のなくなったノードを消す。
    fn kill(&mut self, n: u32) {
        if self.dead[n as usize] {
            return;
        }
        let Some((a, b)) = self.fanin[n as usize] else { return };
        self.dead[n as usize] = true;
        if self.strash.get(&key(a, b)) == Some(&n) {
            self.strash.remove(&key(a, b));
        }
        for l in [a, b] {
            let k = lit_node(l);
            self.refs[k as usize] -= 1;
            if self.refs[k as usize] == 0 {
                self.kill(k);
            }
        }
    }

    /// n の使い手を、リテラル `to` につなぎ替える。
    fn replace(&mut self, n: u32, to: Lit) {
        let fo = std::mem::take(&mut self.fanouts[n as usize]);
        for m in fo {
            if self.dead[m as usize] {
                continue;
            }
            let Some((a, b)) = self.fanin[m as usize] else { continue };
            let sub = |l: Lit| if lit_node(l) == n { to ^ (l & 1) } else { l };
            let (na, nb) = (sub(a), sub(b));
            if (na, nb) == (a, b) {
                continue;
            }
            if self.strash.get(&key(a, b)) == Some(&m) {
                self.strash.remove(&key(a, b));
            }
            for l in [a, b] {
                if lit_node(l) == n {
                    self.refs[n as usize] -= 1;
                    self.refs[lit_node(to) as usize] += 1;
                    self.fanouts[lit_node(to) as usize].push(m);
                }
            }
            self.fanin[m as usize] = Some((na, nb));
            self.strash.entry(key(na, nb)).or_insert(m);
        }
        if !self.is_po[n as usize] {
            if self.refs[n as usize] == 0 {
                self.kill(n);
            }
            return;
        }
        self.is_po[lit_node(to) as usize] = true;
        for p in 0..self.pos.len() {
            let l = self.pos[p];
            if lit_node(l) == n {
                self.pos[p] = to ^ (l & 1);
                self.refs[n as usize] -= 1;
                self.refs[lit_node(to) as usize] += 1;
            }
        }
        if self.refs[n as usize] == 0 {
            self.kill(n);
        }
    }
}

fn trivial_and(a: Lit, b: Lit) -> Option<Lit> {
    if a == LIT_FALSE || b == LIT_FALSE || a == not(b) {
        Some(LIT_FALSE)
    } else if a == not(LIT_FALSE) {
        Some(b)
    } else if b == not(LIT_FALSE) || a == b {
        Some(a)
    } else {
        None
    }
}

/// 関数 f（葉 `leaves` の真理値表）の式を作るのに新しく要るノードの数。作れたリテラル（すべて既存なら）も返す。
/// `freed` のノード（置き換えで消えるはずのもの）は使ったら残るので、新しいノードと同じに数える。
fn cost(g: &G, f: u16, leaves: &[Lit], freed: &[u32], limit: u32) -> (u32, Option<Lit>) {
    let t = table();
    if t.size[f as usize] == 0 {
        return (0, Some(leaf_lit(f, leaves)));
    }
    let (a, b, neg) = t.dec[f as usize];
    let (ca, la) = cost(g, a, leaves, freed, limit);
    if ca > limit {
        return (ca, None);
    }
    let (cb, lb) = cost(g, b, leaves, freed, limit - ca);
    let mut c = ca + cb;
    let lit = match (la, lb) {
        (Some(x), Some(y)) => match g.find(x, y) {
            Some(l) if !freed.contains(&lit_node(l)) => Some(l ^ neg as Lit),
            _ => None,
        },
        _ => None,
    };
    if lit.is_none() {
        c += 1;
    }
    (c, lit)
}

fn leaf_lit(f: u16, leaves: &[Lit]) -> Lit {
    match f {
        0 => LIT_FALSE,
        0xFFFF => not(LIT_FALSE),
        _ => {
            for (i, &v) in VARS.iter().enumerate() {
                if f == v {
                    return leaves[i];
                }
                if f == !v {
                    return not(leaves[i]);
                }
            }
            unreachable!("葉でない関数 {f:04x}")
        }
    }
}

fn build(g: &mut G, f: u16, leaves: &[Lit]) -> Lit {
    let t = table();
    if t.size[f as usize] == 0 {
        return leaf_lit(f, leaves);
    }
    let (a, b, neg) = t.dec[f as usize];
    let x = build(g, a, leaves);
    let y = build(g, b, leaves);
    g.and(x, y) ^ neg as Lit
}

/// 関数 f（葉 `leaves` の真理値表）の最小の式を AIG に作る（[`MAX_SIZE`] より大きい関数は、上の変数で場合分けする）。
pub(crate) fn build_aig(g: &mut Aig, f: u16, leaves: &[Lit]) -> Lit {
    let t = table();
    match t.size[f as usize] {
        0 => leaf_lit(f, leaves),
        u8::MAX => {
            // 4 変数すべてに依存する（3 変数の関数は MAX_SIZE までに必ず見つかる）
            let (lo, hi) = (f & 0xFF, f >> 8);
            let (x, y) = (build_aig(g, lo | lo << 8, leaves), build_aig(g, hi | hi << 8, leaves));
            g.mux(leaves[3], x, y)
        }
        _ => {
            let (a, b, neg) = t.dec[f as usize];
            let (x, y) = (build_aig(g, a, leaves), build_aig(g, b, leaves));
            g.and(x, y) ^ neg as Lit
        }
    }
}

/// 1 回分の書き換え。
fn pass(g: &mut G, zero_cost: bool) -> usize {
    let n = g.fanin.len();
    // カット（いまのグラフで、番号順 = 位相順）
    let mut cuts: Vec<Vec<Cut>> = vec![Vec::new(); n];
    for i in 0..n {
        let triv = Cut { leaves: [i as u32, 0, 0, 0], n: 1, tt: VARS[0] };
        let Some((a, b)) = g.fanin[i] else {
            cuts[i] = vec![triv];
            continue;
        };
        if g.dead[i] {
            continue;
        }
        let mut cs: Vec<Cut> = Vec::new();
        let (na, nb) = (lit_node(a) as usize, lit_node(b) as usize);
        for ca in &cuts[na] {
            for cb in &cuts[nb] {
                let Some((leaves, nl)) = merge(ca.leaves(), cb.leaves()) else { continue };
                let l = &leaves[..nl];
                if l[0] == 0 || cs.iter().any(|x| x.leaves() == l) {
                    continue;
                }
                let mut ta = expand(ca.tt, ca.leaves(), l);
                let mut tb = expand(cb.tt, cb.leaves(), l);
                if lit_compl(a) {
                    ta = !ta;
                }
                if lit_compl(b) {
                    tb = !tb;
                }
                cs.push(Cut { leaves, n: nl as u8, tt: ta & tb });
            }
        }
        cs.sort_by_key(|c| c.n);
        cs.truncate(MAX_CUTS);
        cs.push(triv);
        cuts[i] = cs;
    }
    let t = table();
    let mut changed = 0;
    let mut freed = Vec::new();
    for i in 0..n {
        if g.dead[i] || g.fanin[i].is_none() || g.refs[i] == 0 {
            continue;
        }
        let mut best: Option<(i64, Cut)> = None;
        for c in &cuts[i] {
            if c.n == 1 && c.leaves[0] == i as u32 {
                continue;
            }
            if c.leaves().iter().any(|&l| g.dead[l as usize]) || t.size[c.tt as usize] == u8::MAX {
                continue;
            }
            g.mffc(i as u32, c.leaves(), &mut freed);
            let leaves = c.leaves.map(|l| l << 1);
            let (cst, lit) = cost(g, c.tt, &leaves, &freed, freed.len() as u32 + 1);
            // 同じノードになるなら意味がない
            if lit.is_some_and(|l| lit_node(l) == i as u32) {
                continue;
            }
            let gain = freed.len() as i64 - cst as i64;
            if (gain > 0 || (zero_cost && gain == 0 && !freed.is_empty())) && best.as_ref().is_none_or(|b| gain > b.0) {
                best = Some((gain, *c));
            }
        }
        let Some((_, c)) = best else { continue };
        let leaves = c.leaves.map(|l| l << 1);
        changed += g.commit(i as u32, c.leaves(), |g| build(g, c.tt, &leaves)) as usize;
    }
    changed
}

/// 位相順に並べ直した AIG を作る（構造ハッシュで同じノードはまとまる）。閉路があれば None。
pub(crate) fn rebuild(g: &G, orig: &Aig) -> Option<(Aig, Vec<Lit>)> {
    let mut out = Aig::new();
    let n = g.fanin.len();
    let mut map: Vec<Option<Lit>> = vec![None; n];
    map[0] = Some(LIT_FALSE);
    for (i, nd) in orig.nodes.iter().enumerate() {
        if let Node::Pi(k) = nd {
            map[i] = Some(out.add_pi(orig.pis[*k as usize]));
        }
    }
    // 0: 未訪問, 1: 訪問中, 2: 済み
    let mut state = vec![0u8; n];
    for &p in &g.pos {
        let mut stack = vec![(lit_node(p), false)];
        while let Some((k, post)) = stack.pop() {
            let k = k as usize;
            if map[k].is_some() {
                continue;
            }
            let (a, b) = g.fanin[k]?;
            if post {
                let x = map[lit_node(a) as usize]? ^ (a & 1);
                let y = map[lit_node(b) as usize]? ^ (b & 1);
                map[k] = Some(out.and(x, y));
                state[k] = 2;
                continue;
            }
            if state[k] == 1 {
                return None;
            }
            state[k] = 1;
            stack.push((k as u32, true));
            for l in [a, b] {
                if map[lit_node(l) as usize].is_none() {
                    stack.push((lit_node(l), false));
                }
            }
        }
    }
    let pos = g.pos.iter().map(|&p| map[lit_node(p) as usize].map(|l| l ^ (p & 1))).collect::<Option<Vec<_>>>()?;
    Some((out, pos))
}

/// AIG を書き換える。`rounds` 回くり返す。
pub fn rewrite(aig: &Aig, pos: &[Lit], rounds: usize, zero_cost: bool) -> (Aig, Vec<Lit>) {
    let mut cur = (aig.clone(), pos.to_vec());
    for _ in 0..rounds {
        let mut g = G::new(&cur.0, &cur.1);
        let changed = pass(&mut g, zero_cost);
        if changed == 0 {
            break;
        }
        match rebuild(&g, &cur.0) {
            Some(r) if r.0.num_ands() <= cur.0.num_ands() || zero_cost => cur = r,
            Some(_) => break,
            None => {
                log::warn!("AIG の書き換えで閉路ができたので、書き換えをやめる");
                break;
            }
        }
    }
    cur
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 葉を増やしても関数が同じ（すべての位置の組を、定義どおりの計算と比べる）。
    #[test]
    fn expand_keeps_function() {
        let to = [3, 5, 8, 9];
        for set in 1usize..16 {
            let pos: Vec<usize> = (0..4).filter(|i| set >> i & 1 == 1).collect();
            let from: Vec<u32> = pos.iter().map(|&p| to[p]).collect();
            for x in [0x6A3Cu16, 0x1EE8, 0xB2D4] {
                // 葉でない変数によらない真理値表
                let k = (1 << from.len()) - 1;
                let tt = (0..16).fold(0u16, |t, m| t | (x >> (m & k) & 1) << m);
                let want = (0..16usize).fold(0u16, |t, m| {
                    let i = pos.iter().enumerate().fold(0, |i, (j, &p)| i | (m >> p & 1) << j);
                    t | (tt >> i & 1) << m
                });
                assert_eq!(expand(tt, &from, &to), want);
            }
        }
    }

    #[test]
    fn table_sizes() {
        let t = table();
        assert_eq!(t.size[(0xAAAAu16 & 0xCCCC) as usize], 1);
        // XOR2 は 3
        assert_eq!(t.size[(0xAAAAu16 ^ 0xCCCC) as usize], 3);
        // MUX は 3
        assert_eq!(t.size[((0xAAAAu16 & 0xF0F0) | (0xCCCC & !0xF0F0)) as usize], 3);
        // 分解が正しい
        for f in 0..=0xFFFFu16 {
            if t.size[f as usize] > 0 && t.size[f as usize] != u8::MAX {
                let (g, h, neg) = t.dec[f as usize];
                assert_eq!(if neg { !(g & h) } else { g & h }, f);
                assert!(t.size[g as usize] + t.size[h as usize] < t.size[f as usize]);
            }
        }
    }

    /// 冗長な形 (a & b) | (a & c) | (a & d) を a & (b | c | d) にする。
    #[test]
    fn reduces_redundant() {
        let mut g = Aig::new();
        let v: Vec<Lit> = (0..4).map(|i| g.add_pi(wir::Net::Cell(wir::CellId(i), 0))).collect();
        let ab = g.and(v[0], v[1]);
        let ac = g.and(v[0], v[2]);
        let ad = g.and(v[0], v[3]);
        let o1 = g.or(ab, ac);
        let o = g.or(o1, ad);
        let (r, pos) = rewrite(&g, &[o], 2, false);
        assert!(r.num_ands() < g.num_ands(), "{} → {}", g.num_ands(), r.num_ands());
        // 関数が同じ
        let eval = |g: &Aig, l: Lit, m: usize| -> bool {
            let mut val = vec![false; g.nodes.len()];
            for (i, nd) in g.nodes.iter().enumerate() {
                val[i] = match *nd {
                    Node::Const0 => false,
                    Node::Pi(k) => (m >> k) & 1 == 1,
                    Node::And(a, b) => (val[lit_node(a) as usize] ^ lit_compl(a)) && (val[lit_node(b) as usize] ^ lit_compl(b)),
                };
            }
            val[lit_node(l) as usize] ^ lit_compl(l)
        };
        for m in 0..16 {
            assert_eq!(eval(&g, o, m), eval(&r, pos[0], m));
        }
    }
}
