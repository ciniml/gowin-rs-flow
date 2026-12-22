//! AIG（And-Inverter Graph）と、WIR の組合せセルからの変換（ビット展開）。

use wir::fasthash::HashMap;

use wir::{CellId, CellKind, Design, Net, Value};

/// リテラル = ノード番号 × 2 + 反転ビット。
pub type Lit = u32;
pub const LIT_FALSE: Lit = 0;
pub const LIT_TRUE: Lit = 1;

pub fn lit_node(l: Lit) -> u32 {
    l >> 1
}
pub fn lit_compl(l: Lit) -> bool {
    l & 1 == 1
}
pub fn not(l: Lit) -> Lit {
    l ^ 1
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Node {
    Const0,
    /// 外部入力（`pis` の添字）。
    Pi(u32),
    And(Lit, Lit),
}

#[derive(Default, Clone)]
pub struct Aig {
    pub nodes: Vec<Node>,
    /// 外部入力に対応する WIR のネット。
    pub pis: Vec<Net>,
    strash: HashMap<(Lit, Lit), u32>,
}

impl Aig {
    pub fn new() -> Self {
        Aig { nodes: vec![Node::Const0], pis: Vec::new(), strash: HashMap::default() }
    }

    pub fn add_pi(&mut self, net: Net) -> Lit {
        let n = self.nodes.len() as u32;
        self.nodes.push(Node::Pi(self.pis.len() as u32));
        self.pis.push(net);
        n << 1
    }

    pub fn and(&mut self, a: Lit, b: Lit) -> Lit {
        let (a, b) = if a <= b { (a, b) } else { (b, a) };
        if a == LIT_FALSE || a == not(b) {
            return LIT_FALSE;
        }
        if a == LIT_TRUE || a == b {
            return b;
        }
        if let Some(&n) = self.strash.get(&(a, b)) {
            return n << 1;
        }
        let n = self.nodes.len() as u32;
        self.nodes.push(Node::And(a, b));
        self.strash.insert((a, b), n);
        n << 1
    }

    pub fn or(&mut self, a: Lit, b: Lit) -> Lit {
        not(self.and(not(a), not(b)))
    }

    pub fn xor(&mut self, a: Lit, b: Lit) -> Lit {
        let x = self.and(a, not(b));
        let y = self.and(not(a), b);
        self.or(x, y)
    }

    /// s ? t : f
    pub fn mux(&mut self, s: Lit, f: Lit, t: Lit) -> Lit {
        if f == t {
            return f;
        }
        let x = self.and(s, t);
        let y = self.and(not(s), f);
        self.or(x, y)
    }

    pub fn num_ands(&self) -> usize {
        self.nodes.iter().filter(|n| matches!(n, Node::And(..))).count()
    }
}

/// AND の木の深さをならす（平衡化）。出力 `pos` から届かないノードは除く。
///
/// 反転なし・ファンアウト 1 でつながる AND をまとめて多入力の AND とみなし、浅い入力から順に 2 つずつ組み直す。
pub fn balance(g: &Aig, pos: &[Lit]) -> (Aig, Vec<Lit>) {
    let n = g.nodes.len();
    // 届くノードだけのファンアウト
    let mut live = vec![false; n];
    let mut fanout = vec![0u32; n];
    // 反転して使われる、または PO になるノードは木の途中にできない
    let mut root = vec![false; n];
    for &l in pos {
        live[lit_node(l) as usize] = true;
        root[lit_node(l) as usize] = true;
    }
    for i in (0..n).rev() {
        if let (true, Node::And(a, b)) = (live[i], g.nodes[i]) {
            for l in [a, b] {
                let k = lit_node(l) as usize;
                live[k] = true;
                fanout[k] += 1;
                if lit_compl(l) {
                    root[k] = true;
                }
            }
        }
    }
    let mut out = Aig::new();
    let mut level: Vec<u32> = vec![0];
    let mut map: Vec<Lit> = vec![LIT_FALSE; n];
    let level_of = |level: &[u32], l: Lit| level[lit_node(l) as usize];
    for i in 0..n {
        match g.nodes[i] {
            Node::Const0 => {}
            Node::Pi(k) => {
                map[i] = out.add_pi(g.pis[k as usize]);
                level.push(0);
            }
            Node::And(..) if live[i] && (root[i] || fanout[i] != 1) => {
                let mut leaves = Vec::new();
                let mut stack = vec![i];
                while let Some(x) = stack.pop() {
                    let Node::And(a, b) = g.nodes[x] else { unreachable!() };
                    for l in [a, b] {
                        let k = lit_node(l) as usize;
                        let inner = !lit_compl(l) && !root[k] && fanout[k] == 1 && matches!(g.nodes[k], Node::And(..));
                        if inner { stack.push(k) } else { leaves.push(map[k] ^ (l & 1)) }
                    }
                }
                leaves.sort_unstable();
                leaves.dedup();
                // 浅いものを末尾に置き、末尾から 2 つずつ取る
                leaves.sort_by_key(|&l| std::cmp::Reverse((level_of(&level, l), l)));
                while leaves.len() > 1 {
                    let (a, b) = (leaves.pop().unwrap(), leaves.pop().unwrap());
                    let x = out.and(a, b);
                    while level.len() < out.nodes.len() {
                        level.push(1 + level_of(&level, a).max(level_of(&level, b)));
                    }
                    let lv = level_of(&level, x);
                    let at = leaves.partition_point(|&l| level_of(&level, l) >= lv);
                    leaves.insert(at, x);
                }
                map[i] = leaves[0];
            }
            Node::And(..) => {}
        }
    }
    let pos = pos.iter().map(|&l| map[lit_node(l) as usize] ^ (l & 1)).collect();
    (out, pos)
}

/// AIG に展開できる（組合せの語レベル）セルか。
pub fn is_blastable(k: &CellKind) -> bool {
    matches!(
        k,
        CellKind::Buf(_)
            | CellKind::Not(_)
            | CellKind::And(..)
            | CellKind::Or(..)
            | CellKind::Xor(..)
            | CellKind::Mux { .. }
            | CellKind::Add(..)
            | CellKind::Sub(..)
            | CellKind::Eq(..)
            | CellKind::Lt { .. }
            | CellKind::ReduceAnd(_)
            | CellKind::ReduceOr(_)
            | CellKind::ReduceXor(_)
            | CellKind::Lut { .. }
    )
}

/// WIR → AIG の変換器。展開できないセルの出力・定数は外部入力になる。
pub struct Blaster<'d> {
    pub d: &'d Design,
    pub aig: Aig,
    pi_of: HashMap<Net, Lit>,
    cell_lits: HashMap<CellId, Vec<Lit>>,
}

impl<'d> Blaster<'d> {
    pub fn new(d: &'d Design) -> Self {
        Blaster { d, aig: Aig::new(), pi_of: HashMap::default(), cell_lits: HashMap::default() }
    }

    /// 展開しないセルの出力（FF の Q など）のリテラルを決めておく（定数と仮定して調べるとき）。
    pub fn bind(&mut self, net: Net, lit: Lit) {
        self.pi_of.insert(net, lit);
    }

    /// ネットのリテラル。必要なら駆動セルを（反復的に）展開する。
    pub fn lit(&mut self, net: Net) -> Lit {
        match net {
            Net::Zero | Net::Undef => LIT_FALSE,
            Net::One => LIT_TRUE,
            Net::Cell(c, b) => {
                if !is_blastable(&self.d.cell(c).kind) {
                    if let Some(l) = self.pi_of.get(&net) {
                        return *l;
                    }
                    let l = self.aig.add_pi(net);
                    self.pi_of.insert(net, l);
                    return l;
                }
                self.ensure(c);
                self.cell_lits[&c][b as usize]
            }
        }
    }

    /// セル `root` とその入力側の展開可能なセルを、帰納順に展開する（再帰を使わない）。
    fn ensure(&mut self, root: CellId) {
        if self.cell_lits.contains_key(&root) {
            return;
        }
        let mut stack = vec![(root, false)];
        while let Some((c, ready)) = stack.pop() {
            if self.cell_lits.contains_key(&c) {
                continue;
            }
            if ready {
                let lits = self.blast(c);
                self.cell_lits.insert(c, lits);
                continue;
            }
            stack.push((c, true));
            let mut deps = Vec::new();
            self.d.cell(c).kind.for_each_input(|n| {
                if let Net::Cell(x, _) = n
                    && is_blastable(&self.d.cell(x).kind)
                    && !self.cell_lits.contains_key(&x)
                {
                    deps.push(x);
                }
            });
            for x in deps {
                stack.push((x, false));
            }
        }
    }

    fn v(&mut self, v: &Value) -> Vec<Lit> {
        v.iter().map(|n| self.lit(*n)).collect()
    }

    fn blast(&mut self, c: CellId) -> Vec<Lit> {
        let kind = self.d.cell(c).kind.clone();
        match &kind {
            CellKind::Buf(a) => self.v(a),
            CellKind::Not(a) => self.v(a).into_iter().map(not).collect(),
            CellKind::And(a, b) | CellKind::Or(a, b) | CellKind::Xor(a, b) => {
                let (a, b) = (self.v(a), self.v(b));
                a.iter()
                    .zip(&b)
                    .map(|(x, y)| match &kind {
                        CellKind::And(..) => self.aig.and(*x, *y),
                        CellKind::Or(..) => self.aig.or(*x, *y),
                        _ => self.aig.xor(*x, *y),
                    })
                    .collect()
            }
            CellKind::Mux { sel, f, t } => {
                let s = self.lit(*sel);
                let (f, t) = (self.v(f), self.v(t));
                f.iter().zip(&t).map(|(x, y)| self.aig.mux(s, *x, *y)).collect()
            }
            CellKind::Add(a, b) => {
                let (x, y) = if crate::arith::nearly_const(a) { (b, a) } else { (a, b) };
                let inc = crate::arith::nearly_const(y);
                let (a, b) = (self.v(x), self.v(y));
                if inc { self.add_const(&a, &b) } else { self.ripple(&a, &b, LIT_FALSE).0 }
            }
            CellKind::Sub(a, b) => {
                let (a, b) = (self.v(a), self.v(b));
                let nb: Vec<Lit> = b.into_iter().map(not).collect();
                self.ripple(&a, &nb, LIT_TRUE).0
            }
            CellKind::Lt { a, b, signed } => {
                let (mut a, mut b) = (self.v(a), self.v(b));
                if *signed {
                    let w = a.len();
                    a[w - 1] = not(a[w - 1]);
                    b[w - 1] = not(b[w - 1]);
                }
                let nb: Vec<Lit> = b.into_iter().map(not).collect();
                vec![not(self.carry_tree(&a, &nb, LIT_TRUE))]
            }
            CellKind::Eq(a, b) => {
                let (a, b) = (self.v(a), self.v(b));
                let es: Vec<Lit> = a.iter().zip(&b).map(|(x, y)| not(self.aig.xor(*x, *y))).collect();
                vec![self.balanced(&es, |g, x, y| g.and(x, y), LIT_TRUE)]
            }
            CellKind::ReduceAnd(a) => {
                let a = self.v(a);
                vec![self.balanced(&a, |g, x, y| g.and(x, y), LIT_TRUE)]
            }
            CellKind::ReduceOr(a) => {
                let a = self.v(a);
                vec![self.balanced(&a, |g, x, y| g.or(x, y), LIT_FALSE)]
            }
            CellKind::ReduceXor(a) => {
                let a = self.v(a);
                vec![self.balanced(&a, |g, x, y| g.xor(x, y), LIT_FALSE)]
            }
            CellKind::Lut { table, inputs } => {
                let ins: Vec<Lit> = inputs.iter().map(|n| self.lit(*n)).collect();
                vec![self.lut(*table, &ins)]
            }
            _ => unreachable!("展開できないセル"),
        }
    }

    fn ripple(&mut self, a: &[Lit], b: &[Lit], cin: Lit) -> (Vec<Lit>, Lit) {
        let mut c = cin;
        let mut s = Vec::with_capacity(a.len());
        for (x, y) in a.iter().zip(b) {
            let p = self.aig.xor(*x, *y);
            s.push(self.aig.xor(p, c));
            let g = self.aig.and(*x, *y);
            let pc = self.aig.and(p, c);
            c = self.aig.or(g, pc);
        }
        (s, c)
    }

    /// ほぼ定数の値 b を足す。桁上げは 3 桁ずつまとめた木（[`Self::carries`]）で、幅が広くても浅い。
    /// 定数のビットでは (G, P) が (0, a) か (a, 1) なので、桁上げは AND か OR だけになる。
    fn add_const(&mut self, a: &[Lit], b: &[Lit]) -> Vec<Lit> {
        let gp: Vec<(Lit, Lit)> = a.iter().zip(b).map(|(x, y)| (self.aig.and(*x, *y), self.aig.or(*x, *y))).collect();
        let cs = self.carries(&gp, LIT_FALSE);
        (0..a.len())
            .map(|i| {
                let p = self.aig.xor(a[i], b[i]);
                self.aig.xor(p, cs[i])
            })
            .collect()
    }

    /// 桁ごとの (G, P) から、各桁に入る桁上げを求める。3 桁のまとまりの (G, P) を先に作り、まとまりに入る桁上げを
    /// 同じやり方で求めてから、中の桁に配る（中の桁は LUT 1 つで、まとまりの桁上げと下の 2 桁から出る）。
    fn carries(&mut self, gp: &[(Lit, Lit)], cin: Lit) -> Vec<Lit> {
        const RADIX: usize = 3;
        let heads = if gp.len() <= RADIX {
            vec![cin]
        } else {
            let groups: Vec<(Lit, Lit)> = gp
                .chunks(RADIX)
                .map(|ch| {
                    ch.iter().copied().reduce(|(gl, pl), (gh, ph)| {
                        let t = self.aig.and(ph, gl);
                        (self.aig.or(gh, t), self.aig.and(ph, pl))
                    })
                    .unwrap()
                })
                .collect();
            self.carries(&groups, cin)
        };
        let mut out = Vec::with_capacity(gp.len());
        for (ch, &head) in gp.chunks(RADIX).zip(&heads) {
            let mut c = head;
            for &(g, p) in ch {
                out.push(c);
                let t = self.aig.and(p, c);
                c = self.aig.or(g, t);
            }
        }
        out
    }

    /// a + b + cin の桁上げ（最上位から出るもの）だけを、(generate, propagate) の木で求める。
    /// 段数は幅の log。リップルにすると AND と OR が交互に並ぶので、AIG の balance でも浅くならない。
    fn carry_tree(&mut self, a: &[Lit], b: &[Lit], cin: Lit) -> Lit {
        // 最下位の桁に cin を含めておく: g0 = maj(a0, b0, cin)、p0 = 0
        let mut gp: Vec<(Lit, Lit)> = Vec::with_capacity(a.len());
        for (i, (x, y)) in a.iter().zip(b).enumerate() {
            if i == 0 {
                let p = self.aig.xor(*x, *y);
                let g = self.aig.and(*x, *y);
                let pc = self.aig.and(p, cin);
                gp.push((self.aig.or(g, pc), LIT_FALSE));
            } else {
                gp.push((self.aig.and(*x, *y), self.aig.xor(*x, *y)));
            }
        }
        if gp.is_empty() {
            return cin;
        }
        // 下位から 2 つずつまとめる: (G, P) = (g_hi | p_hi & g_lo, p_hi & p_lo)
        while gp.len() > 1 {
            let mut next = Vec::with_capacity(gp.len().div_ceil(2));
            for ch in gp.chunks(2) {
                if let [(gl, pl), (gh, ph)] = *ch {
                    let t = self.aig.and(ph, gl);
                    next.push((self.aig.or(gh, t), self.aig.and(ph, pl)));
                } else {
                    next.push(ch[0]);
                }
            }
            gp = next;
        }
        gp[0].0
    }

    fn balanced(&mut self, xs: &[Lit], f: impl Fn(&mut Aig, Lit, Lit) -> Lit + Copy, id: Lit) -> Lit {
        match xs.len() {
            0 => id,
            1 => xs[0],
            n => {
                let l = self.balanced(&xs[..n / 2], f, id);
                let r = self.balanced(&xs[n / 2..], f, id);
                f(&mut self.aig, l, r)
            }
        }
    }

    /// 真理値表から AIG を作る（シャノン展開）。
    fn lut(&mut self, table: u64, ins: &[Lit]) -> Lit {
        fn rec(g: &mut Aig, table: u64, ins: &[Lit], k: usize, base: u64) -> Lit {
            if k == 0 {
                return if (table >> base) & 1 == 1 { LIT_TRUE } else { LIT_FALSE };
            }
            let v = ins[k - 1];
            let lo = rec(g, table, ins, k - 1, base);
            let hi = rec(g, table, ins, k - 1, base + (1 << (k - 1)));
            g.mux(v, lo, hi)
        }
        if ins.len() <= 4 {
            let tt = (ins.len()..4).fold(table as u16, |t, j| (t & ((1u32 << (1 << j)) - 1) as u16) * (1 | 1 << (1 << j)));
            let leaves: [Lit; 4] = std::array::from_fn(|i| ins.get(i).copied().unwrap_or(LIT_FALSE));
            return crate::rewrite::build_aig(&mut self.aig, tt, &leaves);
        }
        rec(&mut self.aig, table, ins, ins.len(), 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// AIG のリテラルを、外部入力の値（WIR のネット → 値）で評価する。
    fn eval(g: &Aig, l: Lit, pi: &dyn Fn(Net) -> bool) -> bool {
        let mut v = vec![false; g.nodes.len()];
        for (i, n) in g.nodes.iter().enumerate() {
            v[i] = match *n {
                Node::Const0 => false,
                Node::Pi(k) => pi(g.pis[k as usize]),
                Node::And(a, b) => (v[lit_node(a) as usize] ^ lit_compl(a)) & (v[lit_node(b) as usize] ^ lit_compl(b)),
            };
        }
        v[lit_node(l) as usize] ^ lit_compl(l)
    }

    /// 比較（桁上げの木）と一致を、幅 1〜5 の全部の入力で確かめる。
    #[test]
    fn compare_and_eq_exhaustive() {
        for w in 1..=5usize {
            for signed in [false, true] {
                let mut d = Design::new("t");
                let a = d.add_input("a", w);
                let b = d.add_input("b", w);
                let lt = d.add_value(CellKind::Lt { a: a.clone(), b: b.clone(), signed }).bit(0);
                let eq = d.add_value(CellKind::Eq(a.clone(), b.clone())).bit(0);
                let mut bl = Blaster::new(&d);
                let (llt, leq) = (bl.lit(lt), bl.lit(eq));
                for x in 0..1u32 << w {
                    for y in 0..1u32 << w {
                        let pi = |n: Net| {
                            let i = a.iter().position(|&m| m == n);
                            match i {
                                Some(i) => x >> i & 1 == 1,
                                None => y >> b.iter().position(|&m| m == n).unwrap() & 1 == 1,
                            }
                        };
                        let sx = |v: u32| if signed { ((v << (32 - w)) as i32 >> (32 - w)) as i64 } else { v as i64 };
                        assert_eq!(eval(&bl.aig, llt, &pi), sx(x) < sx(y), "幅 {w} 符号 {signed}: {x} < {y}");
                        assert_eq!(eval(&bl.aig, leq, &pi), x == y);
                    }
                }
            }
        }
    }

    /// ほぼ定数の加算（桁上げの木）。1 が続く値を多く混ぜて、長い桁上げを通す。変わるビットが 2 つある形（PC + 命令長）も見る。
    #[test]
    fn add_const_carries() {
        for w in [1usize, 2, 3, 4, 7, 9, 10, 13, 28, 32, 64] {
            let m = if w == 64 { u64::MAX } else { (1 << w) - 1 };
            for (k, var) in [(1u64, 0u64), (u64::MAX, 0), (6, 0), (0x5a5a_0ff0_1234_8001, 0), (0, 3), (0, 6), (8, 0x21)] {
                let (k, var) = (k & m & !var, var & m);
                let mut d = Design::new("t");
                let a = d.add_input("a", w);
                let l = d.add_input("l", w);
                let b = Value::new((0..w).map(|i| if var >> i & 1 == 1 { l.bit(i) } else { Net::from_bool(k >> i & 1 == 1) }).collect());
                let s = d.add_value(CellKind::Add(a.clone(), b));
                let mut bl = Blaster::new(&d);
                let ls: Vec<Lit> = s.iter().map(|&n| bl.lit(n)).collect();
                let mut x = 0x9e37_79b9_7f4a_7c15u64;
                for t in 0..400u32 {
                    x = x.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                    // 下位 t%65 ビットをすべて 1 にする（w が小さいときは全部の値がほぼ出る）
                    let ones = if t % 65 == 64 { u64::MAX } else { (1 << (t % 65)) - 1 };
                    let va = (if t < 200 { x | ones } else { x & !ones }) & m;
                    let vl = x.rotate_left(17) & var;
                    let pi = |n: Net| match a.iter().position(|&q| q == n) {
                        Some(i) => va >> i & 1 == 1,
                        None => vl >> l.iter().position(|&q| q == n).unwrap() & 1 == 1,
                    };
                    let want = va.wrapping_add(k | vl) & m;
                    let got = ls.iter().enumerate().fold(0u64, |r, (i, &q)| r | (eval(&bl.aig, q, &pi) as u64) << i);
                    assert_eq!(got, want, "幅 {w}: {va:#x} + {:#x}", k | vl);
                }
            }
        }
    }
}
