//! AIG の、論理として同じノードをまとめる（ABC の `fraig` に当たるもの。functionally reduced AIG）。
//!
//! WIR の語レベルの演算を AIG に展開すると、形は違うが同じ関数のノード（同じ比較を別の形で作ったもの、
//! 定数になるノードなど）ができる。構造のハッシュではまとまらないので、次のようにまとめる。
//!
//! 1. ランダムな入力で全ノードをシミュレーションし、値の列（反転を同一視）が同じノードを同じ組の候補にする。
//! 2. 番号の小さい順に、組の代表（最初のノード）と同じかを、両方が使う外部入力（台）について全通りのシミュレーションで確かめる。
//!    台が [`MAX_SUPPORT`] を超える組は確かめられないので、まとめない。
//! 3. 同じとわかったノードは代表（反転なら反転したもの）に置き換えて、AIG を作り直す。

use std::hash::Hasher;

use wir::fasthash::{FastHasher, HashMap};

use crate::aig::{Aig, LIT_FALSE, Lit, Node, lit_compl, lit_node};

/// ランダムなシミュレーションの語数（× 64 パターン）。
const SIM_WORDS: usize = 64;
/// 全通りのシミュレーションで確かめる台の大きさの上限（2^16 = 65536 パターン）。
pub const MAX_SUPPORT: usize = 16;

/// 論理として同じノードをまとめた AIG と、出力のリテラルを返す。
pub fn fraig(g: &Aig, pos: &[Lit]) -> (Aig, Vec<Lit>) {
    let n = g.nodes.len();
    let same = equivalences(g);

    // 3. 作り直す
    let mut out = Aig::new();
    let mut map: Vec<Lit> = vec![LIT_FALSE; n];
    for i in 0..n {
        map[i] = match (g.nodes[i], same[i]) {
            (Node::Const0, _) => LIT_FALSE,
            (Node::Pi(k), _) => out.add_pi(g.pis[k as usize]),
            (Node::And(..), Some((r, inv))) => map[r as usize] ^ inv as Lit,
            (Node::And(a, b), None) => {
                let (x, y) = (map[lit_node(a) as usize] ^ (a & 1), map[lit_node(b) as usize] ^ (b & 1));
                out.and(x, y)
            }
        };
    }
    let pos = pos.iter().map(|&l| map[lit_node(l) as usize] ^ (l & 1)).collect();
    (out, pos)
}

/// AND ノードごとに、論理として同じ、番号の小さいノード（組の代表）と、反転かどうか。代表は AND・外部入力・定数 0 のどれか。
pub fn equivalences(g: &Aig) -> Vec<Option<(u32, bool)>> {
    let n = g.nodes.len();
    // 1. ランダムなシミュレーション
    let mut rng = 0x9E37_79B9_7F4A_7C15u64;
    let mut next = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };
    let mut sim: Vec<[u64; SIM_WORDS]> = vec![[0; SIM_WORDS]; n];
    for i in 0..n {
        match g.nodes[i] {
            Node::Const0 => {}
            Node::Pi(_) => {
                for w in sim[i].iter_mut() {
                    *w = next();
                }
            }
            Node::And(a, b) => {
                let mut v = [0u64; SIM_WORDS];
                for (k, w) in v.iter_mut().enumerate() {
                    *w = word(&sim, a, k) & word(&sim, b, k);
                }
                sim[i] = v;
            }
        }
    }
    // 台（外部入力の番号。MAX_SUPPORT を超えたら None）
    let mut sup: Vec<Option<Vec<u32>>> = vec![Some(Vec::new()); n];
    for i in 0..n {
        sup[i] = match g.nodes[i] {
            Node::Const0 => Some(Vec::new()),
            Node::Pi(k) => Some(vec![k]),
            Node::And(a, b) => match (&sup[lit_node(a) as usize], &sup[lit_node(b) as usize]) {
                (Some(x), Some(y)) => union(x, y),
                _ => None,
            },
        };
    }

    // 2. 組の代表と比べる（定数 0 のノードも組の代表になる）
    // 値の列のハッシュ → 代表。違う列のハッシュが偶然同じなら、比べて捨てる
    let mut rep: HashMap<u64, u32> = HashMap::default();
    rep.insert(sim_key(&sim[0]), 0);
    // 入力を代表に置き換えた形 → そのノード。同じ形のノードは、総当たりで確かめなくても同じとわかる
    let mut norm: Vec<Lit> = (0..n as u32).map(|i| i << 1).collect();
    let mut shape: HashMap<(Lit, Lit), u32> = HashMap::default();
    let mut fanin: Vec<Option<(Lit, Lit)>> = vec![None; n];
    let mut cone = Cone::new(n);
    let mut window = Window::default();
    // ノード → (同じノード, 反転か)
    let mut same: Vec<Option<(u32, bool)>> = vec![None; n];
    let mut merged = 0;
    for i in 0..n {
        let Node::And(a, b) = g.nodes[i] else {
            if matches!(g.nodes[i], Node::Pi(_)) {
                rep.entry(sim_key(&sim[i])).or_insert(i as u32);
            }
            continue;
        };
        let nl = |l: Lit| norm[lit_node(l) as usize] ^ (l & 1);
        let (x, y) = (nl(a), nl(b));
        fanin[i] = Some((x, y));
        let twin = *shape.entry((x.min(y), x.max(y))).or_insert(i as u32);
        let r = *rep.entry(sim_key(&sim[i])).or_insert(i as u32);
        if r == i as u32 {
            continue;
        }
        let inv = (sim[i][0] ^ sim[r as usize][0]) & 1 == 1;
        let flip = if inv { !0 } else { 0 };
        if sim[i].iter().zip(&sim[r as usize]).any(|(x, y)| *x != *y ^ flip) {
            continue;
        }
        let known = twin == r || (twin != i as u32 && same[twin as usize] == Some((r, inv)));
        let mut total = || {
            let s = match (&sup[i], &sup[r as usize]) {
                (Some(x), Some(y)) => union(x, y),
                _ => None,
            };
            s.is_some_and(|s| cone.equal(g, i as u32, r, inv, &s))
        };
        if known || window.equal(&fanin, i as u32, r, inv) || total() {
            same[i] = Some((r, inv));
            norm[i] = norm[r as usize] ^ inv as Lit;
            merged += 1;
        }
    }
    log::debug!("fraig: {merged} 個のノードが同じ");
    same
}

fn word(sim: &[[u64; SIM_WORDS]], l: Lit, k: usize) -> u64 {
    let w = sim[lit_node(l) as usize][k];
    if lit_compl(l) { !w } else { w }
}

/// 値の列（最初のビットが 0 になるよう反転したもの）のハッシュ。
fn sim_key(v: &[u64; SIM_WORDS]) -> u64 {
    let flip = if v[0] & 1 == 1 { !0 } else { 0 };
    let mut h = FastHasher::default();
    v.iter().for_each(|w| h.write_u64(w ^ flip));
    h.finish()
}

/// 昇順の並びの和集合（MAX_SUPPORT を超えたら None）。
fn union(x: &[u32], y: &[u32]) -> Option<Vec<u32>> {
    let mut out = Vec::with_capacity(x.len() + y.len());
    let (mut i, mut j) = (0, 0);
    while i < x.len() || j < y.len() {
        let v = if j == y.len() || (i < x.len() && x[i] < y[j]) {
            i += 1;
            x[i - 1]
        } else if i == x.len() || y[j] < x[i] {
            j += 1;
            y[j - 1]
        } else {
            i += 1;
            j += 1;
            x[i - 1]
        };
        out.push(v);
        if out.len() > MAX_SUPPORT {
            return None;
        }
    }
    Some(out)
}

/// 2 つのノードを、まわりの狭い範囲（窓）だけで比べる。
///
/// 外部入力までさかのぼると台が大きすぎるノードも、別の形に作り直したものなら、少し手前の（すでに同じとわかって代表に
/// まとめた）ノードから見て同じ関数になっている。葉を自由な変数とみなすので、窓の中で同じなら必ず同じ（逆は言えない）。
#[derive(Default)]
struct Window {
    nodes: Vec<u32>,
    leaves: Vec<u32>,
    val: HashMap<u32, [u64; WINDOW_WORDS]>,
}

const WINDOW_LEAVES: usize = 12;
const WINDOW_WORDS: usize = (1 << WINDOW_LEAVES) / 64;
const WINDOW_NODES: usize = 100;

impl Window {
    /// `fanin` は代表に置き換えた入力（AND でなければ None）。
    fn equal(&mut self, fanin: &[Option<(Lit, Lit)>], x: u32, r: u32, inv: bool) -> bool {
        self.nodes.clear();
        self.leaves.clear();
        self.leaves.extend([x, r]);
        // 葉を、増える葉が少ないものから（同じなら上のものから）入力に置き換えて広げる
        while self.nodes.len() < WINDOW_NODES {
            let grow = |l: u32| -> Option<usize> {
                let (a, b) = fanin[l as usize]?;
                Some([a, b].iter().filter(|&&q| lit_node(q) != 0 && !self.leaves.contains(&lit_node(q))).count())
            };
            let next = (self.leaves.iter().enumerate())
                .filter_map(|(k, &l)| Some((grow(l)?, std::cmp::Reverse(l), k)))
                .min()
                .filter(|m| self.leaves.len() + m.0 <= WINDOW_LEAVES + 1);
            let Some((.., k)) = next else { break };
            let v = self.leaves.swap_remove(k);
            self.nodes.push(v);
            let (a, b) = fanin[v as usize].unwrap();
            for q in [lit_node(a), lit_node(b)] {
                // 番号の大きい葉を先に展開するとは限らないので、展開済みのノードがまた入力に出てくることがある
                if q != 0 && !self.leaves.contains(&q) && !self.nodes.contains(&q) {
                    self.leaves.push(q);
                }
            }
        }
        if self.leaves.contains(&x) || self.leaves.contains(&r) && fanin[r as usize].is_some() {
            return false;
        }
        self.nodes.sort_unstable();
        self.val.clear();
        self.val.insert(0, [0; WINDOW_WORDS]);
        for (j, &l) in self.leaves.iter().enumerate() {
            self.val.insert(l, std::array::from_fn(|w| var_word(j, w)));
        }
        for &v in &self.nodes {
            let (a, b) = fanin[v as usize].unwrap();
            let get = |l: Lit| (&self.val[&lit_node(l)], if lit_compl(l) { !0 } else { 0 });
            let ((a, ia), (b, ib)) = (get(a), get(b));
            let t = std::array::from_fn(|w| (a[w] ^ ia) & (b[w] ^ ib));
            self.val.insert(v, t);
        }
        let flip = if inv { !0 } else { 0 };
        let zero = [0; WINDOW_WORDS];
        let vr = self.val.get(&r).unwrap_or(&zero);
        self.val[&x].iter().zip(vr).all(|(x, r)| *x == *r ^ flip)
    }
}

/// 2 つのノードを総当たりで比べるための作業場所（確保し直さないように使い回す）。
struct Cone {
    /// ノード → 円錐の中の番号（`stamp` が今の回のものだけ有効）
    at: Vec<u32>,
    stamp: Vec<u32>,
    round: u32,
    nodes: Vec<u32>,
    stack: Vec<u32>,
    val: Vec<[u64; BLOCK]>,
}

/// 一度に計算する語数（1 次キャッシュに収まるように分けて計算する）。
const BLOCK: usize = 16;

impl Cone {
    fn new(n: usize) -> Cone {
        Cone { at: vec![0; n], stamp: vec![0; n], round: 0, nodes: Vec::new(), stack: Vec::new(), val: Vec::new() }
    }

    /// ノード `x` と `r`（`inv` なら反転）が、台 `sup` のすべての値で等しいか。
    fn equal(&mut self, g: &Aig, x: u32, r: u32, inv: bool, sup: &[u32]) -> bool {
        // 2 つの円錐のノード（番号の昇順 = 位相順）
        self.round += 1;
        self.nodes.clear();
        self.stack.extend([x, r]);
        while let Some(v) = self.stack.pop() {
            if std::mem::replace(&mut self.stamp[v as usize], self.round) == self.round {
                continue;
            }
            self.nodes.push(v);
            if let Node::And(a, b) = g.nodes[v as usize] {
                self.stack.extend([lit_node(a), lit_node(b)]);
            }
        }
        self.nodes.sort_unstable();
        // 円錐の中の番号で書いた形
        enum Op {
            Const0,
            Var(usize),
            And(usize, u64, usize, u64),
        }
        let mut ops = Vec::with_capacity(self.nodes.len());
        for (k, &v) in self.nodes.iter().enumerate() {
            self.at[v as usize] = k as u32;
            let lit = |l: Lit| (self.at[lit_node(l) as usize] as usize, if lit_compl(l) { !0 } else { 0 });
            ops.push(match g.nodes[v as usize] {
                Node::Const0 => Op::Const0,
                Node::Pi(p) => Op::Var(sup.binary_search(&p).expect("台にない外部入力")),
                Node::And(a, b) => {
                    let ((a, ia), (b, ib)) = (lit(a), lit(b));
                    Op::And(a, ia, b, ib)
                }
            });
        }
        let (kx, kr) = (self.at[x as usize] as usize, self.at[r as usize] as usize);
        self.val.resize(self.val.len().max(ops.len()), [0; BLOCK]);
        let val = &mut self.val;
        let words = (1usize << sup.len()).div_ceil(64);
        // 変数が 6 個より少なくても、var_word は語の中で同じ並びを繰り返すので、語をそのまま比べてよい
        let flip = if inv { !0 } else { 0 };
        (0..words).step_by(BLOCK).all(|base| {
            for (k, op) in ops.iter().enumerate() {
                val[k] = match *op {
                    Op::Const0 => [0; BLOCK],
                    Op::Var(j) => std::array::from_fn(|w| var_word(j, base + w)),
                    Op::And(a, ia, b, ib) => {
                        let (a, b) = (&val[a], &val[b]);
                        std::array::from_fn(|w| (a[w] ^ ia) & (b[w] ^ ib))
                    }
                };
            }
            // words を超えた分は、使っていない変数の値が違うだけの繰り返し
            val[kx].iter().zip(&val[kr]).all(|(x, r)| *x == *r ^ flip)
        })
    }
}

/// 全通りのシミュレーションでの、j 番目の変数の w 語目（パターン p のビットは (p >> j) & 1）。
fn var_word(j: usize, w: usize) -> u64 {
    const PAT: [u64; 6] = [
        0xAAAA_AAAA_AAAA_AAAA,
        0xCCCC_CCCC_CCCC_CCCC,
        0xF0F0_F0F0_F0F0_F0F0,
        0xFF00_FF00_FF00_FF00,
        0xFFFF_0000_FFFF_0000,
        0xFFFF_FFFF_0000_0000,
    ];
    if j < 6 {
        PAT[j]
    } else if (w >> (j - 6)) & 1 == 1 {
        !0
    } else {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use wir::Net;

    #[test]
    fn merges_equivalent_nodes() {
        let mut g = Aig::new();
        let a = g.add_pi(Net::Zero);
        let b = g.add_pi(Net::One);
        let c = g.add_pi(Net::Undef);
        // (a & b) | (a & c) と a & (b | c) は同じ
        let x1 = g.and(a, b);
        let x2 = g.and(a, c);
        let x = g.or(x1, x2);
        let bc = g.or(b, c);
        let y = g.and(a, bc);
        // a ^ a' の形で作った定数 0: (a & b) & !(a & b) は and で消えるので、別の形にする
        let z1 = g.and(a, crate::aig::not(b));
        let z = g.and(z1, b);
        let (h, pos) = fraig(&g, &[x, y, z]);
        assert_eq!(pos[0], pos[1]);
        assert_eq!(pos[2], LIT_FALSE);
        assert!(h.num_ands() < g.num_ands());
    }

    #[test]
    fn keeps_different_nodes() {
        let mut g = Aig::new();
        let a = g.add_pi(Net::Zero);
        let b = g.add_pi(Net::One);
        let x = g.and(a, b);
        let y = g.or(a, b);
        let (_, pos) = fraig(&g, &[x, y]);
        assert_ne!(lit_node(pos[0]), lit_node(pos[1]));
    }
}
