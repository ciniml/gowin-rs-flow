//! LUT マップのあとの作り直し（ABC の `lutpack` に当たるもの）。
//!
//! LUT r と、r だけが使う手前の LUT（r の MFFC）のいくつかを 1 つのまとまりとみる。まとまりの関数を、葉（まとまりの外からの入力）
//! の真理値表で求め、それより少ない LUT4 で作れるなら置き換える。
//!
//! 少ない LUT で作れるかは Ashenhurst の分解で調べる: 入力の組 B（2〜4 個）について、B の値ごとの残りの入力の関数（列）が
//! 2 種類以下なら f = g(h(B), 残り) と書ける。B のうち 1 つは g にも入れてよい（共有。その値ごとに 2 種類以下ならよい）。
//! g をさらに分解して、LUT の数が予算に収まるかを調べる。
//!
//! 段数は増やさない: 葉の段数（LUT の段数。LUT・MUX2_LUT 以外の出力は 0）から新しい作り方の r の段数を求め、元の r の段数以下の
//! ときだけ置き換える。新しい LUT は r だけが使うので、ほかの経路の段数は変わらない。r の出力のネットはそのまま残す（r のセルを
//! 書き換える）。

use std::collections::BTreeMap;
use wir::fasthash::{HashMap, HashSet};

use wir::{CellId, CellKind, Design, Net, Param, Value};

/// まとまりの LUT（消せるもの）の数の上限。
const MAX_CLUSTER: usize = 4;
/// まとまりの葉の数の上限（真理値表は 2^葉 ビット）。
const MAX_LEAVES: usize = 10;
/// まとまりに入れてよい、ほかにも使われている（残す）LUT の数の上限。
const MAX_SHARED: usize = 1;
/// r から手前へたどる段数と、木の大きさの上限。
const MAX_DEPTH: usize = 3;
const MAX_TREE: usize = 10;

/// 語の中の変数 0〜5。
const VAR: [u64; 6] = [
    0xAAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000,
];

/// n 入力の真理値表（ビット m = 入力 i が m の i ビット目のときの値）。
#[derive(Clone, Debug)]
struct Tt {
    n: usize,
    w: Vec<u64>,
}

impl Tt {
    fn new(n: usize) -> Tt {
        Tt { n, w: vec![0; (1usize << n).div_ceil(64)] }
    }
    fn get(&self, m: usize) -> bool {
        (self.w[m >> 6] >> (m & 63)) & 1 == 1
    }
    fn set(&mut self, m: usize, v: bool) {
        if v {
            self.w[m >> 6] |= 1 << (m & 63);
        }
    }
    fn depends(&self, i: usize) -> bool {
        if i >= 6 {
            let s = 1 << (i - 6);
            return self.w.chunks(2 * s).any(|c| c[..s] != c[s..]);
        }
        let lo = !VAR[i] & mask(self.n);
        self.w.iter().any(|w| (w ^ (w >> (1 << i))) & lo != 0)
    }
}

/// 分解でできる LUT の入力。
#[derive(Clone, Copy, Debug)]
enum Src {
    /// まとまりの葉の番号。
    Leaf(usize),
    /// 作った LUT の番号（`Plan::luts` の添字）。
    Lut(usize),
}

#[derive(Clone, Debug, Default)]
struct Plan {
    /// (真理値表, 入力)。最後が r。
    luts: Vec<(u64, Vec<Src>)>,
}

/// `f`（入力 `vars`、それぞれの段数 `arr`）を `budget` 個以下の LUT4 で、段数 `req` 以下で作る。
fn decompose(f: &Tt, vars: &[Src], arr: &[u32], budget: usize, req: u32, plan: &mut Plan) -> Option<Src> {
    // 使っていない入力を除く
    let used: Vec<usize> = (0..f.n).filter(|&i| f.depends(i)).collect();
    if used.len() < f.n {
        let mut g = Tt::new(used.len());
        for m in 0..1usize << used.len() {
            let mut full = 0;
            for (j, &i) in used.iter().enumerate() {
                full |= ((m >> j) & 1) << i;
            }
            g.set(m, f.get(full));
        }
        let v: Vec<Src> = used.iter().map(|&i| vars[i]).collect();
        let a: Vec<u32> = used.iter().map(|&i| arr[i]).collect();
        return decompose(&g, &v, &a, budget, req, plan);
    }
    let n = f.n;
    if n == 0 || budget == 0 {
        return None;
    }
    if n <= 4 {
        let a = arr.iter().copied().max().unwrap_or(0) + 1;
        if a > req {
            return None;
        }
        plan.luts.push((f.w[0] & mask(n), vars.to_vec()));
        return Some(Src::Lut(plan.luts.len() - 1));
    }
    // LUT4 k 個の木の入力は 3k + 1 個まで
    if budget == 1 || n > 3 * budget + 1 {
        return None;
    }
    // 入力の組 B（2〜4 個）と、g にも入れる 1 つ（なしも）
    for bsize in (2..=4.min(n - 1)).rev() {
        for b in subsets(n, bsize) {
            let bmask: usize = b.iter().map(|&i| 1 << i).sum();
            let harr = b.iter().map(|&i| arr[i]).max().unwrap_or(0) + 1;
            if harr + 1 > req {
                continue;
            }
            let mut cols: Option<Option<Columns>> = None;
            for sh in std::iter::once(None).chain(b.iter().copied().map(Some)) {
                // g の入力: B 以外（と共有の 1 つ）と h
                let rest: Vec<usize> = (0..n).filter(|&i| bmask & (1 << i) == 0 || Some(i) == sh).collect();
                let gn = rest.len() + 1;
                if gn >= n || gn > 4 + 3 * (budget - 2) {
                    continue;
                }
                let Some(cols) = cols.get_or_insert_with(|| Columns::new(f, &b)) else { break };
                let Some((h, g)) = ashenhurst(cols, &b, &rest, sh) else { continue };
                let mark = plan.luts.len();
                // h
                let hv: Vec<Src> = b.iter().map(|&i| vars[i]).collect();
                plan.luts.push((h, hv));
                let hs = Src::Lut(plan.luts.len() - 1);
                let mut gv: Vec<Src> = rest.iter().map(|&i| vars[i]).collect();
                gv.push(hs);
                let mut ga: Vec<u32> = rest.iter().map(|&i| arr[i]).collect();
                ga.push(harr);
                if let Some(s) = decompose(&g, &gv, &ga, budget - 1, req, plan) {
                    return Some(s);
                }
                plan.luts.truncate(mark);
            }
        }
    }
    None
}

fn mask(n: usize) -> u64 {
    if n >= 6 { u64::MAX } else { (1u64 << (1 << n)) - 1 }
}

/// 0..n から k 個を選ぶ組（昇順）。
fn subsets(n: usize, k: usize) -> Vec<Vec<usize>> {
    let mut out = Vec::new();
    let mut cur = Vec::new();
    fn rec(s: usize, n: usize, k: usize, cur: &mut Vec<usize>, out: &mut Vec<Vec<usize>>) {
        if cur.len() == k {
            out.push(cur.clone());
            return;
        }
        for i in s..n {
            if n - i < k - cur.len() {
                break;
            }
            cur.push(i);
            rec(i + 1, n, k, cur, out);
            cur.pop();
        }
    }
    rec(0, n, k, &mut cur, &mut out);
    out
}

/// B の値ごとの列（B 以外の入力の値 → f。B 以外は 8 個までなので 256 ビット）。
struct Columns {
    /// B 以外の入力
    free: Vec<usize>,
    /// 違う列（出てきた順）と、B の値ごとのその番号
    kinds: Vec<[u64; 4]>,
    of: Vec<usize>,
}

impl Columns {
    /// 違う列が 4 種類を超えるなら None（共有の入力の値ごとに 2 種類以下にはならない）。
    fn new(f: &Tt, b: &[usize]) -> Option<Columns> {
        // B の変数を上の位置へ移すと、列は真理値表の連続した 2^nf ビットになる。vars = 位置 → 変数
        let nf = f.n - b.len();
        let mut w = [0u64; WORDS];
        w[..f.w.len()].copy_from_slice(&f.w);
        let mut vars: [usize; MAX_LEAVES] = std::array::from_fn(|i| i);
        let mut hi = nf;
        for &i in b.iter().filter(|&&i| i < nf) {
            while b.contains(&hi) {
                hi += 1;
            }
            swap_vars(&mut w[..f.w.len()], i, hi);
            vars.swap(i, hi);
            hi += 1;
        }
        // B の j 番目の変数の、列の番号でのビット
        let at: Vec<usize> = b.iter().map(|v| 1 << (vars[nf..f.n].iter().position(|x| x == v).unwrap())).collect();
        let mut c = Columns { free: vars[..nf].to_vec(), kinds: Vec::new(), of: Vec::new() };
        for bi in 0..1usize << b.len() {
            let k: usize = at.iter().enumerate().filter(|(j, _)| bi & (1 << j) != 0).map(|(_, a)| a).sum();
            let mut col = [0u64; 4];
            if nf >= 6 {
                let len = 1 << (nf - 6);
                col[..len].copy_from_slice(&w[k * len..(k + 1) * len]);
            } else {
                let m = k << nf;
                col[0] = (w[m >> 6] >> (m & 63)) & mask(nf);
            }
            let k = c.kinds.iter().position(|x| *x == col).unwrap_or_else(|| {
                c.kinds.push(col);
                c.kinds.len() - 1
            });
            if k == 4 {
                return None;
            }
            c.of.push(k);
        }
        Some(c)
    }
}

/// 真理値表の変数 i と j（i < j）を入れ替える。
fn swap_vars(w: &mut [u64], i: usize, j: usize) {
    if j < 6 {
        let (m, s) = (VAR[i] & !VAR[j], (1 << j) - (1 << i));
        for x in w {
            let t = ((*x >> s) ^ *x) & m;
            *x ^= t | t << s;
        }
        return;
    }
    let q = 1 << (j - 6);
    for c in w.chunks_mut(2 * q) {
        let (lo, hi) = c.split_at_mut(q);
        if i < 6 {
            let s = 1 << i;
            for (x, y) in lo.iter_mut().zip(hi) {
                let t = ((*x >> s) ^ *y) & !VAR[i];
                *y ^= t;
                *x ^= t << s;
            }
        } else {
            let p = 1 << (i - 6);
            for (x, y) in lo.chunks_mut(2 * p).zip(hi.chunks_mut(2 * p)) {
                x[p..].swap_with_slice(&mut y[..p]);
            }
        }
    }
}

/// f = g(h(B), rest) と書けるなら (h の真理値表, g)。g の入力は rest の順、最後が h。`cols` は f の B についての列。
/// `sh` は B のうち rest にも入っているもの。
fn ashenhurst(cols: &Columns, b: &[usize], rest: &[usize], sh: Option<usize>) -> Option<(u64, Tt)> {
    let free = &cols.free;
    let shj = sh.map(|s| b.iter().position(|&i| i == s).unwrap());
    // 共有の値ごとに列を 2 種類以下に分ける
    let mut class: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
    let mut h: u64 = 0;
    for (bi, c) in cols.of.iter().enumerate() {
        let s = shj.map_or(0, |j| (bi >> j) & 1);
        let cl = &mut class[s];
        let k = match cl.iter().position(|x| x == c) {
            Some(k) => k,
            None => {
                if cl.len() == 2 {
                    return None;
                }
                cl.push(*c);
                cl.len() - 1
            }
        };
        if k == 1 {
            h |= 1 << bi;
        }
    }
    // g の入力: rest の順（共有を含む）、最後が h
    let gn = rest.len() + 1;
    let mut g = Tt::new(gn);
    for m in 0..1usize << gn {
        let hv = (m >> rest.len()) & 1;
        let mut fi = 0;
        let mut s = 0;
        for (j, &i) in rest.iter().enumerate() {
            let v = (m >> j) & 1;
            if Some(i) == sh {
                s = v;
            } else {
                let fj = free.iter().position(|&x| x == i).unwrap();
                fi |= v << fj;
            }
        }
        let cl = &class[s];
        let col = cl.get(hv).or_else(|| cl.first());
        let v = col.is_some_and(|&c| (cols.kinds[c][fi >> 6] >> (fi & 63)) & 1 == 1);
        g.set(m, v);
    }
    Some((h, g))
}

/// LUT の情報（真理値表, 入力）。
fn lut_of(d: &Design, id: CellId) -> Option<(u64, Vec<Net>)> {
    let CellKind::Target { prim, params, inputs, .. } = &d.cell(id).kind else { return None };
    let k: usize = prim.strip_prefix("LUT")?.parse().ok()?;
    if !(1..=4).contains(&k) {
        return None;
    }
    let Some(Param::Bits(bits)) = params.get("INIT") else { return None };
    let tt = bits.iter().enumerate().fold(0u64, |a, (i, &b)| a | ((b as u64) << i));
    let names = ["I0", "I1", "I2", "I3"];
    let mut ins = Vec::new();
    for nm in &names[..k] {
        ins.push(inputs.iter().find(|(p, _)| p == nm)?.1.bit(0));
    }
    Some((tt, ins))
}

fn make_lut(tt: u64, ins: &[Net]) -> CellKind {
    let k = ins.len();
    let mut params = BTreeMap::new();
    params.insert("INIT".to_string(), Param::Bits((0..(1usize << k)).map(|i| (tt >> i) & 1 == 1).collect()));
    let names = ["I0", "I1", "I2", "I3"];
    let inputs = ins.iter().enumerate().map(|(i, n)| (names[i].to_string(), Value::from(*n))).collect();
    CellKind::Target { prim: format!("LUT{k}"), params, inputs, outputs: vec![("F".into(), 1)] }
}

/// まとまりの真理値表の語数の上限。
const WORDS: usize = (1 << MAX_LEAVES) / 64;

/// まとまり（木の LUT の集合 `set`）の関数の計算。
struct Eval<'a> {
    words: usize,
    luts: &'a [u64],
    ins: &'a [Vec<usize>],
    from: &'a [Option<usize>],
    set: u32,
    leaves: &'a [usize],
    /// 計算が済んだ LUT の集合と、その値
    done: u32,
    val: [[u64; WORDS]; MAX_TREE],
}

impl Eval<'_> {
    fn net(&mut self, x: usize) -> [u64; WORDS] {
        if let Some(j) = self.from[x].filter(|&j| self.set & (1 << j) != 0) {
            return self.lut(j);
        }
        let i = self.leaves.iter().position(|&l| l == x).expect("まとまりの葉");
        match i {
            0..6 => [VAR[i]; WORDS],
            _ => std::array::from_fn(|w| if (w >> (i - 6)) & 1 == 1 { !0 } else { 0 }),
        }
    }

    fn lut(&mut self, j: usize) -> [u64; WORDS] {
        if self.done & (1 << j) != 0 {
            return self.val[j];
        }
        let ins = &self.ins[j];
        let mut x = [[0; WORDS]; 4];
        for (q, &i) in ins.iter().enumerate() {
            x[q] = self.net(i);
        }
        let mut out = [0; WORDS];
        for (w, o) in out.iter_mut().enumerate().take(self.words) {
            for k in 0..1usize << ins.len() {
                if (self.luts[j] >> k) & 1 == 1 {
                    *o |= (0..ins.len()).fold(!0, |t, q| t & if (k >> q) & 1 == 1 { x[q][w] } else { !x[q][w] });
                }
            }
        }
        self.done |= 1 << j;
        self.val[j] = out;
        out
    }
}

/// 分解の結果の覚え（同じ関数・葉の段数・必要な段数・予算なら同じ結果。ビットごとに同じ形の論理が多い）。
///
/// 並行する試しでも使い回す（同じ設計を少しずつ変えて何度もまとめ直すので、ほとんどが同じ関数）。
#[derive(Default)]
pub struct Memo([std::sync::Mutex<HashMap<MemoKey, Option<Plan>>>; 32]);
type MemoKey = (usize, Vec<u64>, Vec<u32>, u32, usize);

impl Memo {
    fn get(&self, key: &MemoKey, make: impl FnOnce() -> Option<Plan>) -> Option<Plan> {
        let h = std::hash::BuildHasher::hash_one(&std::hash::BuildHasherDefault::<wir::fasthash::FastHasher>::default(), key);
        let shard = &self.0[h as usize % self.0.len()];
        if let Some(x) = shard.lock().unwrap().get(key) {
            return x.clone();
        }
        let x = make();
        shard.lock().unwrap().insert(key.clone(), x.clone());
        x
    }
}

/// 1 回分。減らした LUT の数を返す。
fn pass(d: &mut Design, memo: &Memo) -> usize {
    let n = d.cells.len();
    let luts: HashMap<CellId, (u64, Vec<Net>)> =
        (0..n).filter_map(|i| lut_of(d, CellId(i as u32)).map(|l| (CellId(i as u32), l))).collect();
    // 使われている回数（セルの入力と出力ポート）
    let mut fanout: HashMap<Net, usize> = HashMap::default();
    for c in &d.cells {
        c.kind.for_each_input(|x| *fanout.entry(x).or_default() += 1);
    }
    for v in d.outputs.values() {
        for x in v.iter() {
            *fanout.entry(*x).or_default() += 1;
        }
    }
    // 段数（LUT と MUX2_LUT で 1 段）。logic = LUT・MUX2_LUT の入力
    let mut logic: HashMap<CellId, Vec<Net>> = luts.iter().map(|(k, v)| (*k, v.1.clone())).collect();
    for (i, c) in d.cells.iter().enumerate() {
        if let CellKind::Target { prim, inputs, .. } = &c.kind
            && prim.starts_with("MUX2_LUT")
        {
            logic.insert(CellId(i as u32), inputs.iter().map(|(_, v)| v.bit(0)).collect());
        }
    }
    let mut arr: HashMap<CellId, u32> = HashMap::default();
    fn level(logic: &HashMap<CellId, Vec<Net>>, arr: &mut HashMap<CellId, u32>, id: CellId) -> u32 {
        if let Some(&a) = arr.get(&id) {
            return a;
        }
        let a = match logic.get(&id) {
            Some(ins) => {
                1 + ins
                    .iter()
                    .map(|x| match x {
                        Net::Cell(c, _) => level(logic, arr, *c),
                        _ => 0,
                    })
                    .max()
                    .unwrap_or(0)
            }
            None => 0,
        };
        arr.insert(id, a);
        a
    }
    let mut order: Vec<CellId> = logic.keys().copied().collect();
    for &id in &order {
        level(&logic, &mut arr, id);
    }
    order.sort_by_key(|id| (arr[id], id.0));
    // 必要な段数（全体の最大の段数を守る）
    let depth = order.iter().map(|c| arr[c]).max().unwrap_or(0);
    let mut req: HashMap<CellId, u32> = order.iter().map(|c| (*c, depth)).collect();
    for c in order.iter().rev() {
        let rc = req[c];
        for x in &logic[c] {
            if let Net::Cell(p, _) = x
                && let Some(e) = req.get_mut(p)
            {
                *e = (*e).min(rc.saturating_sub(1));
            }
        }
    }
    let lvl = |arr: &HashMap<CellId, u32>, x: &Net| match x {
        Net::Cell(c, _) => arr.get(c).copied().unwrap_or(0),
        _ => 0,
    };

    let mut done: HashSet<CellId> = HashSet::default();
    let mut saved = 0;
    for r in order {
        // 手前が作り直されて段数が変わったかもしれないので求め直す
        let a = 1 + logic[&r].iter().map(|x| lvl(&arr, x)).max().unwrap_or(0);
        arr.insert(r, a);
        if !luts.contains_key(&r) || done.contains(&r) {
            continue;
        }
        // r の手前の LUT の木（r から MAX_DEPTH 段まで）。mffc = r だけが使う（消せる）もの
        let mut tree: Vec<(CellId, usize, bool)> = vec![(r, 0, true)]; // (セル, 深さ, mffc)
        let mut i = 0;
        while i < tree.len() {
            let (c, dep, mffc) = tree[i];
            if dep < MAX_DEPTH {
                for x in &luts[&c].1 {
                    if let Net::Cell(p, 0) = x
                        && luts.contains_key(p)
                        && !done.contains(p)
                        && !tree.iter().any(|t| t.0 == *p)
                        && tree.len() < MAX_TREE
                    {
                        tree.push((*p, dep + 1, mffc && fanout.get(x) == Some(&1)));
                    }
                }
            }
            i += 1;
        }
        if tree.len() < 2 {
            continue;
        }
        let t = tree.len();
        // 木の LUT の入力のネットに番号を付ける。from = そのネットを作る木の LUT
        let mut nets: Vec<Net> = Vec::new();
        let mut from: Vec<Option<usize>> = Vec::new();
        let mut consts = 0u64;
        let ins: Vec<Vec<usize>> = tree
            .iter()
            .map(|(c, ..)| {
                let one = |x: &Net| {
                    nets.iter().position(|y| y == x).unwrap_or_else(|| {
                        consts |= (x.is_const() as u64) << nets.len();
                        nets.push(*x);
                        from.push(match x {
                            Net::Cell(p, 0) => tree.iter().position(|q| q.0 == *p),
                            _ => None,
                        });
                        nets.len() - 1
                    })
                };
                luts[c].1.iter().map(one).collect()
            })
            .collect();
        // 木の親（使い手のうち木の中で最初のもの）
        let parent: Vec<u32> = (0..t)
            .map(|j| (j > 0).then(|| (0..j).find(|&q| ins[q].iter().any(|&x| from[x] == Some(j))).unwrap()).map_or(0, |q| 1 << q))
            .collect();
        let tt: Vec<u64> = tree.iter().map(|(c, ..)| luts[c].0).collect();
        let mffc: u32 = (0..t).filter(|&j| tree[j].2).map(|j| 1 << j).sum();
        let mut best: Option<(usize, Vec<usize>, Plan, Vec<Net>)> = None;
        for set in (1u32..1 << t).step_by(2) {
            let km = (set & mffc).count_ones() as usize;
            let kn = (set & !mffc).count_ones() as usize;
            if !(2..=MAX_CLUSTER).contains(&km) || kn > MAX_SHARED {
                continue;
            }
            // いまのいちばん良いものより減らせない
            if best.as_ref().is_some_and(|b| b.0 >= km - 1) {
                continue;
            }
            let members = || (0..t).filter(|&j| set & (1 << j) != 0);
            if members().any(|j| j > 0 && set & parent[j] == 0) {
                continue;
            }
            // 葉（まとまりの外からの入力）。出てきた順
            let mut leaves = [0usize; MAX_LEAVES];
            let mut leaf_set = 0u64;
            let mut nl = 0;
            for &x in members().flat_map(|j| &ins[j]) {
                if from[x].is_some_and(|j| set & (1 << j) != 0) || leaf_set & (1 << x) != 0 {
                    continue;
                }
                leaf_set |= 1 << x;
                if nl < MAX_LEAVES {
                    leaves[nl] = x;
                }
                nl += 1;
            }
            if nl > MAX_LEAVES || leaf_set & consts != 0 {
                continue;
            }
            let leaves = &leaves[..nl];
            // まとまりの関数（真理値表をまとめて計算する）
            let mut ev = Eval { words: (1usize << nl).div_ceil(64), luts: &tt, ins: &ins, from: &from, set, leaves, done: 0, val: [[0; WORDS]; MAX_TREE] };
            let mut w = ev.lut(0)[..ev.words].to_vec();
            w[0] &= mask(nl);
            let f = Tt { n: nl, w };
            let la: Vec<u32> = leaves.iter().map(|&x| lvl(&arr, &nets[x])).collect();
            let vars: Vec<Src> = (0..nl).map(Src::Leaf).collect();
            let mut key = (f.n, f.w.clone(), la.clone(), req[&r], 0);
            for budget in 1..km {
                if best.as_ref().is_some_and(|b| b.0 >= km - budget) {
                    break;
                }
                key.4 = budget;
                let found = memo.get(&key, || {
                    let mut plan = Plan::default();
                    match decompose(&f, &vars, &la, budget, req[&r], &mut plan) {
                        Some(Src::Lut(last)) if last == plan.luts.len() - 1 => Some(plan),
                        _ => None,
                    }
                });
                if let Some(plan) = found {
                    let mm: Vec<usize> = members().filter(|&j| tree[j].2).collect();
                    best = Some((km - plan.luts.len(), mm, plan, leaves.iter().map(|&x| nets[x]).collect()));
                    break;
                }
            }
        }
        let Some((gain, members, plan, leaves)) = best else { continue };
        let la: Vec<u32> = leaves.iter().map(|x| lvl(&arr, x)).collect();
        if gain == 0 {
            continue;
        }
        // 置き換え: 最後の LUT で r を書き換え、ほかは新しいセル
        let mut made: Vec<Net> = Vec::new();
        let mut made_arr: Vec<u32> = Vec::new();
        let last = plan.luts.len() - 1;
        for (q, (tt, ins)) in plan.luts.iter().enumerate() {
            let nets: Vec<Net> = ins
                .iter()
                .map(|s| match s {
                    Src::Leaf(l) => leaves[*l],
                    Src::Lut(p) => made[*p],
                })
                .collect();
            let na = 1 + ins
                .iter()
                .map(|s| match s {
                    Src::Leaf(l) => la[*l],
                    Src::Lut(p) => made_arr[*p],
                })
                .max()
                .unwrap_or(0);
            made_arr.push(na);
            let kind = make_lut(*tt, &nets);
            if q == last {
                d.cell_mut(r).kind = kind;
                arr.insert(r, na);
                made.push(Net::Cell(r, 0));
            } else {
                let id = d.add(kind);
                done.insert(id);
                made.push(Net::Cell(id, 0));
            }
        }
        for &j in &members {
            done.insert(tree[j].0);
        }
        saved += gain;
    }
    saved
}

/// LUT マップで作った LUT と MUX2_LUT を、また LUT マップできる論理に戻す（利用者が置いた、名前のあるものはそのまま）。
pub fn unlut(d: &mut Design) {
    for i in 0..d.cells.len() {
        if d.cells[i].name.is_some() {
            continue;
        }
        if let Some((table, inputs)) = lut_of(d, CellId(i as u32)) {
            d.cells[i].kind = CellKind::Lut { table, inputs };
        } else if let CellKind::Target { prim, inputs, .. } = &d.cells[i].kind
            && prim.starts_with("MUX2_LUT")
        {
            let get = |p: &str| inputs.iter().find(|(q, _)| q == p).expect("MUX2_LUT の入力").1.clone();
            d.cells[i].kind = CellKind::Mux { sel: get("S0").bit(0), f: get("I0"), t: get("I1") };
        }
    }
}

/// LUT のまとまりを少ない LUT で作り直す。変わらなくなるまで（`rounds` 回まで）繰り返す。減らした LUT の数を返す。
pub fn lutpack(d: &mut Design, rounds: usize, memo: &Memo) -> usize {
    let mut total = 0;
    for _ in 0..rounds {
        let s = pass(d, memo);
        wir::clean::clean(d);
        total += s;
        if s == 0 {
            break;
        }
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 変数の入れ替えが、最小項の番号のビットの入れ替えと同じ。
    #[test]
    fn swap_vars_permutes_minterms() {
        let mut x = 0x9E37_79B9_7F4A_7C15u64;
        let w: Vec<u64> = (0..16).map(|_| { x ^= x << 13; x ^= x >> 7; x ^= x << 17; x }).collect();
        let get = |w: &[u64], m: usize| w[m >> 6] >> (m & 63) & 1;
        for j in 1..10 {
            for i in 0..j {
                let mut v = w.clone();
                swap_vars(&mut v, i, j);
                for m in 0..1024 {
                    let d = (m >> i ^ m >> j) & 1;
                    assert_eq!(get(&v, m), get(&w, m ^ (d << i | d << j)), "{i} {j} {m}");
                }
            }
        }
    }

    fn eval(plan: &Plan, leaves: &[bool]) -> bool {
        let mut v: Vec<bool> = Vec::new();
        for (tt, ins) in &plan.luts {
            let idx = ins.iter().enumerate().fold(0, |a, (q, s)| {
                let b = match s {
                    Src::Leaf(l) => leaves[*l],
                    Src::Lut(p) => v[*p],
                };
                a | ((b as usize) << q)
            });
            v.push((tt >> idx) & 1 == 1);
        }
        *v.last().unwrap()
    }

    fn check(n: usize, func: impl Fn(usize) -> bool, budget: usize) -> Option<usize> {
        let mut f = Tt::new(n);
        for m in 0..1 << n {
            f.set(m, func(m));
        }
        let vars: Vec<Src> = (0..n).map(Src::Leaf).collect();
        let mut plan = Plan::default();
        decompose(&f, &vars, &vec![0; n], budget, 100, &mut plan)?;
        for m in 0..1usize << n {
            let l: Vec<bool> = (0..n).map(|i| (m >> i) & 1 == 1).collect();
            assert_eq!(eval(&plan, &l), func(m), "m = {m}");
        }
        Some(plan.luts.len())
    }

    #[test]
    fn and7_in_two_luts() {
        assert_eq!(check(7, |m| m == 127, 3), Some(2));
    }

    #[test]
    fn xor_of_and_shared() {
        // (a & b & c & d) ^ (d | e | f) : d を共有して 2 個
        let f = |m: usize| ((m & 15) == 15) ^ (m & 0b111000 != 0);
        assert_eq!(check(6, f, 3), Some(2));
    }

    #[test]
    fn mux4_with_shared_select() {
        // 4:1 の MUX（6 入力）: h = s1 ? s0 : (s0 ? d1 : d0)、g = s1 ? (h ? d3 : d2) : h（s1 を共有）
        let f = |m: usize| (m >> (m & 3)) >> 2 & 1 == 1;
        assert_eq!(check(6, f, 3), Some(2));
    }

    #[test]
    fn parity8_needs_three() {
        let f = |m: usize| (m as u32).count_ones() % 2 == 1;
        assert_eq!(check(8, f, 2), None);
        assert_eq!(check(8, f, 3), Some(3));
    }
}
