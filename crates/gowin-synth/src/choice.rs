//! 選択肢つきの AIG（ABC の `dch` に当たるもの）。
//!
//! 同じ論理の AIG を何通りかの形（平衡化したもの、書き換えたもの、fraig の前の形など）で作り、1 つの AIG にまとめる。
//! 論理として同じノードの組（[`crate::fraig::equivalences`]）ごとに代表のノードを 1 つ決め、使い手はすべて代表につなぐ。
//! ほかの形のノードは代表の「選択肢」として残す。LUT マップは代表のカットに選択肢のカットも加えて選ぶので、
//! 1 つの形にしばられない。
//!
//! 出力の AIG は、入力が先、選択肢がその代表より先に来る順に並べる（LUT マップは番号順に処理すればよい）。
//! 選択肢の入力は代表だけにつながる。選択肢を加えると閉路になる（選択肢の手前に代表の先のノードがある）ものは捨てる。

use wir::fasthash::HashMap;

use crate::aig::{Aig, LIT_FALSE, Lit, Node, lit_node};

pub struct Choices {
    pub g: Aig,
    pub pos: Vec<Lit>,
    /// ノードごとの選択肢: (ノード, 反転か)。選択肢の関数 ^ 反転 = そのノードの関数。選択肢の番号は代表より小さい。
    pub alts: Vec<Vec<(u32, bool)>>,
}

/// 形の違う AIG（外部入力は同じネット。出力の並びも同じ）を選択肢つきの AIG にまとめる。出力は最初の AIG のもの。
///
/// 論理として同じノードは [`crate::fraig::equivalences`] で見つけるが、入力の多いノードは証明できないので見つからない。
/// `known` は、作り方から同じとわかっている組: (AIG の番号、最初の AIG のノード → その AIG のリテラル)。
pub fn build(structs: &[(&Aig, &[Lit])], known: &[(usize, Vec<Option<Lit>>)]) -> Choices {
    // 1. ひとつの AIG に入れる（同じ構造は構造ハッシュでまとまる）
    let mut u = Aig::new();
    let first = structs[0].0;
    let mut pi_of: HashMap<wir::Net, Lit> = HashMap::default();
    for &net in &first.pis {
        pi_of.insert(net, u.add_pi(net));
    }
    let mut pos = Vec::new();
    let mut maps: Vec<Vec<Lit>> = Vec::new();
    for (si, (g, ps)) in structs.iter().enumerate() {
        let mut map: Vec<Lit> = vec![LIT_FALSE; g.nodes.len()];
        for (i, nd) in g.nodes.iter().enumerate() {
            map[i] = match *nd {
                Node::Const0 => LIT_FALSE,
                Node::Pi(k) => {
                    let net = g.pis[k as usize];
                    *pi_of.entry(net).or_insert_with(|| u.add_pi(net))
                }
                Node::And(a, b) => u.and(map[lit_node(a) as usize] ^ (a & 1), map[lit_node(b) as usize] ^ (b & 1)),
            };
        }
        if si == 0 {
            pos = ps.iter().map(|&l| map[lit_node(l) as usize] ^ (l & 1)).collect();
        }
        maps.push(map);
    }
    // 2. 組と、代表だけの AIG（c）。選択肢は代表のあとに足す
    let mut same = crate::fraig::equivalences(&u);
    for (si, pairs) in known {
        for (i, l) in pairs.iter().enumerate() {
            let Some(l) = *l else { continue };
            let (x, y) = (maps[0][i], maps[*si][lit_node(l) as usize] ^ (l & 1));
            let (a, b) = if lit_node(x) < lit_node(y) { (x, y) } else { (y, x) };
            let (a, k) = (a ^ (b & 1), lit_node(b) as usize);
            if lit_node(a) as usize != k && same[k].is_none() && matches!(u.nodes[k], Node::And(..)) {
                same[k] = Some((lit_node(a), a & 1 == 1));
            }
        }
    }
    let n = u.nodes.len();
    let mut c = Aig::new();
    let mut lit_of: Vec<Lit> = vec![LIT_FALSE; n];
    for (i, nd) in u.nodes.iter().enumerate() {
        if let Node::Pi(k) = nd {
            lit_of[i] = c.add_pi(u.pis[*k as usize]);
        }
    }
    let rl = |lit_of: &[Lit], l: Lit| -> Lit { lit_of[lit_node(l) as usize] ^ (l & 1) };
    for i in 0..n {
        if let Node::And(a, b) = u.nodes[i] {
            lit_of[i] = match same[i] {
                Some((r, inv)) => lit_of[r as usize] ^ inv as Lit,
                None => {
                    let (x, y) = (rl(&lit_of, a), rl(&lit_of, b));
                    c.and(x, y)
                }
            };
        }
    }
    let mut calts: HashMap<u32, Vec<(u32, bool)>> = HashMap::default();
    for i in 0..n {
        let (Node::And(a, b), Some((r, inv))) = (u.nodes[i], same[i]) else { continue };
        let rlit = lit_of[r as usize];
        let rk = lit_node(rlit);
        if !matches!(c.nodes[rk as usize], Node::And(..)) {
            continue;
        }
        let (x, y) = (rl(&lit_of, a), rl(&lit_of, b));
        let m = c.and(x, y);
        let mk = lit_node(m);
        if mk == rk || !matches!(c.nodes[mk as usize], Node::And(..)) {
            continue;
        }
        // m ^ 反転 = i の関数、i = r ^ inv、r = rlit の関数 ^ 反転
        let ph = (m & 1 == 1) ^ inv ^ (rlit & 1 == 1);
        let list = calts.entry(rk).or_default();
        if !list.iter().any(|z| z.0 == mk) {
            list.push((mk, ph));
        }
    }
    let cpos: Vec<Lit> = pos.iter().map(|&l| rl(&lit_of, l)).collect();

    // 3. 順番（入力が先、選択肢が代表より先）。閉路になる選択肢は捨てる
    let cn = c.nodes.len();
    let mut state = vec![0u8; cn]; // 0: 未, 1: 途中, 2: 済み
    let mut order: Vec<u32> = Vec::new();
    let mut kept: HashMap<u32, Vec<(u32, bool)>> = HashMap::default();
    fn visit(
        c: &Aig,
        x: u32,
        calts: &HashMap<u32, Vec<(u32, bool)>>,
        state: &mut [u8],
        order: &mut Vec<u32>,
        kept: &mut HashMap<u32, Vec<(u32, bool)>>,
    ) -> bool {
        match state[x as usize] {
            1 => return false,
            2 => return true,
            _ => {}
        }
        state[x as usize] = 1;
        if let Node::And(a, b) = c.nodes[x as usize] {
            for l in [a, b] {
                if !visit(c, lit_node(l), calts, state, order, kept) {
                    state[x as usize] = 0;
                    return false;
                }
            }
        }
        if let Some(list) = calts.get(&x) {
            for &(m, ph) in list {
                if visit(c, m, calts, state, order, kept) {
                    kept.entry(x).or_default().push((m, ph));
                }
            }
        }
        state[x as usize] = 2;
        order.push(x);
        true
    }
    for &p in &cpos {
        let ok = visit(&c, lit_node(p), &calts, &mut state, &mut order, &mut kept);
        debug_assert!(ok, "出力の手前に閉路");
    }

    // 4. その順で作り直す
    let mut out = Aig::new();
    let mut map: Vec<Lit> = vec![LIT_FALSE; cn];
    for (i, nd) in c.nodes.iter().enumerate() {
        if let Node::Pi(k) = nd {
            map[i] = out.add_pi(c.pis[*k as usize]);
        }
    }
    for &x in &order {
        if let Node::And(a, b) = c.nodes[x as usize] {
            map[x as usize] = out.and(map[lit_node(a) as usize] ^ (a & 1), map[lit_node(b) as usize] ^ (b & 1));
        }
    }
    let mut alts: Vec<Vec<(u32, bool)>> = vec![Vec::new(); out.nodes.len()];
    for (x, list) in kept {
        let xl = map[x as usize];
        let xk = lit_node(xl);
        if !matches!(out.nodes[xk as usize], Node::And(..)) {
            continue;
        }
        for (m, ph) in list {
            let ml = map[m as usize];
            let mk = lit_node(ml);
            if mk >= xk || !matches!(out.nodes[mk as usize], Node::And(..)) || alts[xk as usize].iter().any(|z| z.0 == mk) {
                continue;
            }
            alts[xk as usize].push((mk, ph ^ (ml & 1 == 1) ^ (xl & 1 == 1)));
        }
    }
    let pos = cpos.iter().map(|&l| map[lit_node(l) as usize] ^ (l & 1)).collect();
    Choices { g: out, pos, alts }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(g: &Aig, m: usize) -> Vec<bool> {
        let mut val = vec![false; g.nodes.len()];
        for (i, nd) in g.nodes.iter().enumerate() {
            val[i] = match *nd {
                Node::Const0 => false,
                Node::Pi(k) => (m >> k) & 1 == 1,
                Node::And(a, b) => {
                    (val[lit_node(a) as usize] ^ (a & 1 == 1)) && (val[lit_node(b) as usize] ^ (b & 1 == 1))
                }
            };
        }
        val
    }

    #[test]
    fn alternatives_are_equivalent() {
        // (a & b) & c と a & (b & c)
        let mut g1 = Aig::new();
        let v: Vec<Lit> = (0..3).map(|i| g1.add_pi(wir::Net::Cell(wir::CellId(i), 0))).collect();
        let ab = g1.and(v[0], v[1]);
        let o1 = g1.and(ab, v[2]);
        let mut g2 = Aig::new();
        let w: Vec<Lit> = (0..3).map(|i| g2.add_pi(wir::Net::Cell(wir::CellId(i), 0))).collect();
        let bc = g2.and(w[1], w[2]);
        let o2 = g2.and(w[0], bc);
        let ch = build(&[(&g1, &[o1]), (&g2, &[o2])], &[]);
        let mut n_alts = 0;
        for m in 0..8 {
            let val = eval(&ch.g, m);
            for (x, list) in ch.alts.iter().enumerate() {
                for &(a, ph) in list {
                    assert!((a as usize) < x);
                    assert_eq!(val[a as usize] ^ ph, val[x]);
                    n_alts += 1;
                }
            }
            let p = ch.pos[0];
            assert_eq!(val[lit_node(p) as usize] ^ (p & 1 == 1), m == 7);
        }
        assert!(n_alts > 0);
    }
}
