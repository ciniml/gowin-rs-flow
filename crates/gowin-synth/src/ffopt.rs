//! FF の最適化。

use std::collections::HashMap;

use wir::{CellId, CellKind, Design, Net, Value};

use crate::aig::{self, Blaster, LIT_FALSE, LIT_TRUE, Lit};

/// 値の変わらない FF のビットを定数にする。
///
/// 電源投入時の値（リセットがあればリセットの値。`ffmap` と同じく、なければ 0）を v とする。値が v から変わらない FF の
/// Q の使い手を定数 v につなぎ替える（FF は使い手がなくなり、あとの `clean` で消える）。
/// 初期値（init）がリセットの値と違う FF は触らない。
///
/// 帰納法で決める: 候補の FF がどれも v のままだと仮定して（Q を定数 v にして）、どの候補の次の値（CE が 0 なら保持、
/// そうでなければ D）も v になれば、候補はずっと v のまま。v にならない候補を外し、残りで確かめ直すことを、変わらなく
/// なるまで繰り返す。D が定数 v のもの、D が自分の Q のもの（保持）のほか、互いに値を保ち合う FF の組
/// （`if ok { known = 1 }` の ok が定数 0 の FF で決まるものや、リセットを D の論理に含む FF）も見つかる。
///
/// D はビットごとに AIG に展開して比べる。多ビットの Mux の一部のビットだけが `sel ? Q : Q` になっている場合
/// （`x += 4` の下位 2 ビットなど）も見つかる。
pub fn const_ffs(d: &mut Design) {
    // (Q, 値)
    let mut cand: Vec<(Net, bool)> = Vec::new();
    for (i, cell) in d.cells.iter().enumerate() {
        let id = CellId(i as u32);
        match &cell.kind {
            CellKind::Dff(ff) => {
                for b in 0..ff.d.width() {
                    let v = ff.reset.as_ref().is_some_and(|r| r.value[b]);
                    if ff.init.as_ref().is_none_or(|init| init[b] == v) {
                        cand.push((Net::Cell(id, b as u32), v));
                    }
                }
            }
            // ffmap のあとの Gowin の DFF 系（電源投入時の値は INIT。リセットの値と同じにしてある）
            CellKind::Target { prim, params, inputs, .. } if prim.starts_with("DFF") && inputs.iter().any(|(p, _)| p == "D") => {
                let v = matches!(params.get("INIT"), Some(wir::Param::Bits(b)) if b.first() == Some(&true));
                cand.push((Net::Cell(id, 0), v));
            }
            _ => {}
        }
    }
    loop {
        let t: &Design = d;
        let mut bl = Blaster::new(t);
        for &(q, v) in &cand {
            bl.bind(q, if v { LIT_TRUE } else { LIT_FALSE });
        }
        let before = cand.len();
        cand.retain(|&(q, v)| {
            let Net::Cell(id, b) = q else { return false };
            let (dn, ce) = match &t.cell(id).kind {
                CellKind::Dff(ff) => (ff.d.bit(b as usize), ff.ce),
                CellKind::Target { inputs, .. } => {
                    let get = |n: &str| inputs.iter().find(|(p, _)| p == n).map(|(_, x)| x.bit(0));
                    let Some(dn) = get("D") else { return false };
                    (dn, get("CE"))
                }
                _ => return false,
            };
            // 次の値が v でなくなる条件: CE かつ D ≠ v
            let ce = ce.map_or(LIT_TRUE, |c| bl.lit(c));
            let dl = bl.lit(dn);
            let bad = bl.aig.and(ce, if v { aig::not(dl) } else { dl });
            conj_false(&bl.aig, bad)
        });
        if cand.len() == before {
            break;
        }
    }
    let replace: HashMap<Net, Net> = cand.iter().map(|&(q, v)| (q, Net::from_bool(v))).collect();
    map_nets(d, &replace);
}

/// `l` が 0 と分かるか。反転していない AND の木をたどった葉に、0 か、x と !x の両方があれば 0。
/// 同期リセットを D と CE の論理に含む FF（CE = rst | 条件、D = !rst & …）の、次の値が変わる条件
/// `rst & !rst & …` を見つけるためのもの。
fn conj_false(g: &aig::Aig, l: Lit) -> bool {
    let mut leaves: std::collections::HashSet<Lit> = std::collections::HashSet::new();
    let mut stack = vec![l];
    let mut expanded = 0;
    while let Some(x) = stack.pop() {
        if x == LIT_FALSE || leaves.contains(&aig::not(x)) {
            return true;
        }
        if !aig::lit_compl(x)
            && expanded < 256
            && let aig::Node::And(a, b) = g.nodes[aig::lit_node(x) as usize]
        {
            expanded += 1;
            stack.push(a);
            stack.push(b);
            continue;
        }
        leaves.insert(x);
    }
    false
}

/// 同じ FF（ffmap のあとの Gowin の DFF 系で、種類・パラメータが同じ、入力が AIG で同じ）を 1 つにまとめる。
/// 複数の部品に同じ信号のパイプラインがあるとき（hdmi_hw の 3 チャネルの `de_r` など）に効く。
///
/// 入力を比べるときは、FF の出力を組の代表の出力とみなす（自分や互いの出力を入力に使う FF もまとまる）。
/// 種類・パラメータごとに 1 つの組から始め、入力の違う FF を別の組に分けることを、分かれなくなるまで繰り返す。
/// 分かれなくなった組の FF は、初期値が同じで、毎クロック同じ値を入力に受けるので、いつも同じ値になる。
/// 値を保持する FF（`d1 <= v` を条件つきで行う 24 ビットのレジスタなど、D に自分の出力を選ぶ mux がある）でも、
/// 入力のビットが同じならまとまる: tpg_to_axis の 2 段の d0・d1（24 ビットずつ）は、色の値がバイトごとに
/// 同じビットなので 3 ビットずつになる。
pub fn merge_ffs(d: &mut Design) {
    let ffs: Vec<usize> = d
        .cells
        .iter()
        .enumerate()
        .filter(|(_, c)| matches!(&c.kind, CellKind::Target { prim, .. } if prim.starts_with("DFF")))
        .map(|(i, _)| i)
        .collect();
    if ffs.is_empty() {
        return;
    }
    // 組の番号（FF ごと）。最初は種類・パラメータで分ける
    let mut class: Vec<usize> = {
        let mut ids: HashMap<(String, String), usize> = HashMap::new();
        ffs.iter()
            .map(|&i| {
                let CellKind::Target { prim, params, .. } = &d.cells[i].kind else { unreachable!() };
                let n = ids.len();
                *ids.entry((prim.clone(), format!("{params:?}"))).or_insert(n)
            })
            .collect()
    };
    let mut n_class = class.iter().max().map_or(0, |m| m + 1);
    // 分かれなくなるまで（組の数は FF の数を超えないので、必ず終わる）
    loop {
        let mut bl = Blaster::new(d);
        // 組の代表の出力を外部入力にして、FF の出力をそれにつなぐ
        let mut rep_lit: Vec<Option<Lit>> = vec![None; n_class];
        for (k, &i) in ffs.iter().enumerate() {
            let q = Net::Cell(CellId(i as u32), 0);
            let l = *rep_lit[class[k]].get_or_insert_with(|| bl.aig.add_pi(q));
            bl.bind(q, l);
        }
        // 1 つだけの組はもう分かれないので、入力を見ない
        let mut size = vec![0usize; n_class];
        for &c in &class {
            size[c] += 1;
        }
        let mut ids: HashMap<(usize, Vec<(String, Lit)>), usize> = HashMap::new();
        let next: Vec<usize> = ffs
            .iter()
            .enumerate()
            .map(|(k, &i)| {
                let n = ids.len();
                if size[class[k]] == 1 {
                    return *ids.entry((class[k], Vec::new())).or_insert(n);
                }
                let CellKind::Target { inputs, .. } = &d.cells[i].kind else { unreachable!() };
                // 入力はどれも AIG のリテラルで比べる（リセットの反転の Not は元の FF ごとに別のセルになっている）
                let mut ins: Vec<(String, Lit)> = inputs.iter().map(|(p, v)| (p.clone(), bl.lit(v.bit(0)))).collect();
                ins.sort();
                *ids.entry((class[k], ins)).or_insert(n)
            })
            .collect();
        let n = ids.len();
        class = next;
        if n == n_class {
            break;
        }
        n_class = n;
    }
    if n_class == ffs.len() {
        return;
    }
    let mut rep: Vec<Option<Net>> = vec![None; n_class];
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for (k, &i) in ffs.iter().enumerate() {
        let q = Net::Cell(CellId(i as u32), 0);
        let r = *rep[class[k]].get_or_insert(q);
        if r != q {
            replace.insert(q, r);
        }
    }
    map_nets(d, &replace);
}

/// ネットをつなぎ替える。つなぎ替えたものがあれば true。
fn map_nets(d: &mut Design, replace: &HashMap<Net, Net>) -> bool {
    let mut changed = false;
    d.map_all_nets(|n| match replace.get(&n) {
        Some(&c) => {
            changed = true;
            c
        }
        None => n,
    });
    changed
}

/// D 入力が「保持」（Q を選ぶ）を含むマルチプレクサなら、クロックイネーブルに変える。
///
/// - `d = sel ? X : Q` → `ce = sel`, `d = X`
/// - `d = sel ? Q : X` → `ce = !sel`, `d = X`
/// - 既に CE がある場合は AND を取る。入れ子の if（`if a { if b { x } }`）にも効くよう繰り返す。
pub fn extract_ce(d: &mut Design) {
    for i in 0..d.cells.len() {
        let id = CellId(i as u32);
        loop {
            let CellKind::Dff(ff) = &d.cells[i].kind else { break };
            // 同期リセットは CE より優先（WIR の FF、Yosys の $sdffe、Gowin の DFFRE/DFFSE とも）なので、
            // `D = ce ? x : Q` の CE を取り出しても意味は変わらない
            let q = d.output(id);
            let Some((sel, hold_on_true, other)) = hold_mux(d, &ff.d, &q) else { break };
            let new_ce = if hold_on_true { not(d, sel) } else { sel };
            let CellKind::Dff(ff) = &d.cells[i].kind else { unreachable!() };
            let ce = match ff.ce {
                None => new_ce,
                Some(old) => and(d, old, new_ce),
            };
            let CellKind::Dff(ff) = &mut d.cells[i].kind else { unreachable!() };
            ff.d = other;
            ff.ce = Some(ce);
        }
    }
}

/// 同期リセットを FF に取り出す: `d = rst ? C : X`（C は定数）→ リセット `rst`（値 C）、`d = X`。
/// `d = rst ? X : C` は負論理のリセットにする。
///
/// リセットの型でない信号（`i_rst: input logic`）で `if i_rst { x = 0; } else { … }` と書いた FF は、リセットが D の論理に
/// 入り、シンクロナイザ（`x_w1 = x`）では 1 ビットごとに LUT が要る。DFFR・DFFS などの RESET・SET に入れれば要らない。
/// スライスの 2 つの FF は RESET・SET の入力を共有するので、[`SRST_MIN_BITS`] ビット以上の FF で使われる信号だけを取り出す。
/// CE のある FF（リセットが CE の下にある）と、初期値がリセットの値と違う FF（初期値がなければ 0 とみなす）は触らない。[`extract_ce`] より前に呼ぶ。
pub fn extract_srst(d: &mut Design) {
    // (FF, sel, C が sel = 1 の側か, C, X)
    let mut found: Vec<(usize, Net, bool, Vec<bool>, Value)> = Vec::new();
    let konst = |v: &Value| v.iter().map(|n| match n {
        Net::Zero => Some(false),
        Net::One => Some(true),
        _ => None,
    }).collect::<Option<Vec<bool>>>();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Dff(ff) = &c.kind else { continue };
        if ff.reset.is_some() || ff.ce.is_some() {
            continue;
        }
        let Net::Cell(m, 0) = ff.d.bit(0) else { continue };
        if d.output(m) != ff.d {
            continue;
        }
        let CellKind::Mux { sel, f, t } = &d.cell(m).kind else { continue };
        let (on_true, val, other) = match (konst(t), konst(f)) {
            (Some(v), None) => (true, v, f.clone()),
            (None, Some(v)) => (false, v, t.clone()),
            _ => continue,
        };
        // 電源投入時の値（ffmap はリセットの値にする）を変えない: 初期値がなければ 0 にリセットするものだけ
        if ff.init.as_ref().map_or(val.iter().any(|&b| b), |init| *init != val) {
            continue;
        }
        found.push((i, *sel, on_true, val, other));
    }
    let mut bits: HashMap<Net, usize> = HashMap::new();
    for (_, sel, _, val, _) in &found {
        *bits.entry(*sel).or_default() += val.len();
    }
    for (i, sel, on_true, value, other) in found {
        if bits[&sel] < SRST_MIN_BITS {
            continue;
        }
        let CellKind::Dff(ff) = &mut d.cells[i].kind else { unreachable!() };
        ff.reset = Some(wir::FfReset { net: sel, active_high: on_true, asynchronous: false, value });
        ff.d = other;
    }
}

/// 同期リセットに取り出す信号の、使う FF のビット数の下限（[`extract_srst`]）。
const SRST_MIN_BITS: usize = 8;

/// ビットごとにクロックイネーブルを取り出す（[`extract_ce`] の語単位では取れないもの）。
///
/// D のビットから Mux をたどり、Q のビットに行き着く条件（保持の条件）H を作る。
/// `ce = !H`（元の CE があれば AND）にして、D は Q の葉を外した Mux にする。
/// - `trap ? tval : (we ? wdata : Q)` → `ce = trap | we`、`d = trap ? tval : wdata`
/// - 一部のビットだけ書く語（`x[31:0] = w` の上位）や、カウンタの止める条件（`inh ? Q : Q + 1`）にも効く。
///
/// CE の違うビットは別の FF に分ける。保持の条件のないビットはそのまま残す。
pub fn extract_ce_bits(d: &mut Design, clock_periods: &HashMap<String, i64>) {
    let mut memo: HashMap<(u8, Net, Net, Net), Net> = HashMap::new();
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let n = d.cells.len();
    for i in 0..n {
        let id = CellId(i as u32);
        let CellKind::Dff(ff) = &d.cells[i].kind else { continue };
        let ff = ff.clone();
        let mut self_dep: HashMap<Net, bool> = HashMap::new();
        // 速いクロックの FF では FF 自身の値から決まる選択でたどるのをやめる（[`SELF_STOP_PERIOD`]）
        let fast = crate::clocks::period(d, clock_periods, ff.clk).is_some_and(|p| p < SELF_STOP_PERIOD as f64);
        let self_left = if fast { 0 } else { u32::MAX };
        let w = ff.d.width();
        let mut hold = Vec::with_capacity(w);
        let mut newd = Vec::with_capacity(w);
        for b in 0..w {
            // Mux を 12 段までたどる（8 段では DP の設定レジスタなどで保持の条件が見つからず、LUT が 40 個ほど多かった）
            let (h, r) = hold_cond(d, &mut memo, &mut self_dep, ff.d.bit(b), Net::Cell(id, b as u32), 12, self_left);
            match r {
                // どのときも保持（D = Q）は const_ffs に任せる
                None => {
                    hold.push(Net::Zero);
                    newd.push(ff.d.bit(b));
                }
                Some(r) => {
                    hold.push(h);
                    newd.push(r);
                }
            }
        }
        if hold.iter().all(|h| *h == Net::Zero) {
            continue;
        }
        // 保持の条件ごとにビットを分ける
        let mut groups: Vec<(Net, Vec<usize>)> = Vec::new();
        for (b, h) in hold.iter().enumerate() {
            match groups.iter_mut().find(|(g, _)| g == h) {
                Some((_, v)) => v.push(b),
                None => groups.push((*h, vec![b])),
            }
        }
        for (h, bits) in groups {
            let ce = if h == Net::Zero {
                ff.ce
            } else {
                let nh = mk(d, &mut memo, 1, h, Net::Zero, Net::Zero);
                Some(match ff.ce {
                    None => nh,
                    Some(old) => mk(d, &mut memo, 2, old, nh, Net::Zero),
                })
            };
            let nff = wir::FlipFlop {
                clk: ff.clk,
                posedge: ff.posedge,
                d: Value(bits.iter().map(|&b| if h == Net::Zero { ff.d.bit(b) } else { newd[b] }).collect()),
                ce,
                reset: ff.reset.as_ref().map(|r| wir::FfReset {
                    value: bits.iter().map(|&b| r.value[b]).collect(),
                    ..r.clone()
                }),
                init: ff.init.as_ref().map(|v| bits.iter().map(|&b| v[b]).collect()),
            };
            let nid = d.add(CellKind::Dff(nff));
            for (j, &b) in bits.iter().enumerate() {
                replace.insert(Net::Cell(id, b as u32), Net::Cell(nid, j as u32));
            }
        }
    }
    map_nets(d, &replace);
}

/// `n` が `q` になる条件と、`q` の葉を外した `n` を返す（`q` にしかならないなら None）。Mux だけをたどる。
///
/// 選択が FF 自身の値から決まるマルチプレクサ（`if (c != 15) c = c + 1` を続けた飽和カウンタなど）はたどらない。
/// そこから先の保持の条件は、データの計算を通るので深く、CE の経路が D より遅くなる（USB3 の受信の解析で LUT 9 段）。
fn hold_cond(
    d: &mut Design,
    memo: &mut HashMap<(u8, Net, Net, Net), Net>,
    self_dep: &mut HashMap<Net, bool>,
    n: Net,
    q: Net,
    depth: u32,
    self_left: u32,
) -> (Net, Option<Net>) {
    if n == q {
        return (Net::One, None);
    }
    if depth == 0 {
        return (Net::Zero, Some(n));
    }
    let Some((sel, fb, tb)) = as_mux(d, n) else { return (Net::Zero, Some(n)) };
    let Net::Cell(ff, _) = q else { return (Net::Zero, Some(n)) };
    let self_left = if self_left != u32::MAX && depends_on(d, self_dep, sel, ff) {
        if self_left == 0 {
            return (Net::Zero, Some(n));
        }
        self_left - 1
    } else {
        self_left
    };
    let (hf, rf) = hold_cond(d, memo, self_dep, fb, q, depth - 1, self_left);
    let (ht, rt) = hold_cond(d, memo, self_dep, tb, q, depth - 1, self_left);
    if hf == Net::Zero && ht == Net::Zero {
        return (Net::Zero, Some(n));
    }
    // H = sel ? ht : hf
    let h = mk(d, memo, 3, sel, hf, ht);
    let r = match (rf, rt) {
        (None, None) => None,
        (None, Some(x)) | (Some(x), None) => Some(x),
        (Some(a), Some(b)) if a == fb && b == tb => Some(n),
        (Some(a), Some(b)) => Some(mk(d, memo, 3, sel, a, b)),
    };
    (h, r)
}

/// `n` が FF `ff` の出力から、[`SHALLOW_SELF`] より多いセルを通って決まるか（`ff` の値をデータとして計算した結果）。
/// `cnt != MAX` のように FF の値から直接決まる浅い選択は含めない（普通のカウンタの CE になる）。
/// 調べるセルの数に上限があり、超えたら決まらないとみなす。
fn depends_on(d: &Design, memo: &mut HashMap<Net, bool>, n: Net, ff: CellId) -> bool {
    if let Some(&v) = memo.get(&n) {
        return v;
    }
    // 幅優先で、FF に届く最短の段数を数える
    let mut seen: std::collections::HashSet<CellId> = Default::default();
    let mut level = vec![n];
    let mut depth = 0usize;
    let mut found = None;
    'outer: while !level.is_empty() && seen.len() <= 512 {
        let mut next = Vec::new();
        for x in level {
            let Net::Cell(c, _) = x else { continue };
            if c == ff {
                found = Some(depth);
                break 'outer;
            }
            if !seen.insert(c) {
                continue;
            }
            let k = &d.cell(c).kind;
            if matches!(k, CellKind::Dff(_) | CellKind::Mem(_) | CellKind::Input { .. } | CellKind::Target { .. }) {
                continue;
            }
            k.for_each_input(|i| next.push(i));
        }
        level = next;
        depth += 1;
    }
    let v = found.is_some_and(|k| k > SHALLOW_SELF);
    memo.insert(n, v);
    v
}

/// [`depends_on`] で浅いとみなす、FF の出力から選択までのセルの数。
const SHALLOW_SELF: usize = 2;
/// これより短い周期（ps）の制約のあるクロックの FF だけ、[`hold_cond`] で FF 自身の値から決まる選択を止める。
/// 遅いクロックでは CE の経路が深くなっても間に合い、止めると CE のない FF が増えて大きくなる（20K の CPU の SoC で
/// 配置の見込みが 1.2% 増えた。FIFO のポインタ・PC など）。
const SELF_STOP_PERIOD: i64 = 10_000;

/// ネット `n` が 1 ビットの選択なら (sel, f, t)（`sel ? t : f`）を返す。Mux のほか、バイトマスクの書き込みで使う
/// `(a & ~s) | (b & s)` の形（AND・OR の入力の順は問わない）も選択と見る。
fn as_mux(d: &Design, n: Net) -> Option<(Net, Net, Net)> {
    let Net::Cell(c, k) = n else { return None };
    let k = k as usize;
    match &d.cell(c).kind {
        CellKind::Mux { sel, f, t } => Some((*sel, f.bit(k), t.bit(k))),
        CellKind::Or(x, y) => {
            let and_of = |m: Net| -> Option<(Net, Net)> {
                let Net::Cell(c, k) = m else { return None };
                match &d.cell(c).kind {
                    CellKind::And(a, b) => Some((a.bit(k as usize), b.bit(k as usize))),
                    _ => None,
                }
            };
            let not_of = |m: Net| -> Option<Net> {
                let Net::Cell(c, k) = m else { return None };
                match &d.cell(c).kind {
                    CellKind::Not(a) => Some(a.bit(k as usize)),
                    _ => None,
                }
            };
            let (x1, x2) = and_of(x.bit(k))?;
            let (y1, y2) = and_of(y.bit(k))?;
            // x = f & ~s、y = t & s（または x と y が逆）
            for (xs, ys) in [((x1, x2), (y1, y2)), ((y1, y2), (x1, x2))] {
                for (f, ns) in [(xs.0, xs.1), (xs.1, xs.0)] {
                    let Some(sv) = not_of(ns) else { continue };
                    for (t, s2) in [(ys.0, ys.1), (ys.1, ys.0)] {
                        if s2 == sv {
                            return Some((sv, f, t));
                        }
                    }
                }
            }
            None
        }
        _ => None,
    }
}

/// 1 ビットの論理（op 1: Not a、2: And a b、3: Mux a ? c : b）を、同じものは使い回して作る。
fn mk(d: &mut Design, memo: &mut HashMap<(u8, Net, Net, Net), Net>, op: u8, a: Net, b: Net, c: Net) -> Net {
    // 定数をたたむ
    match op {
        1 => match a {
            Net::Zero => return Net::One,
            Net::One => return Net::Zero,
            _ => {}
        },
        2 => {
            if a == Net::Zero || b == Net::Zero {
                return Net::Zero;
            }
            if a == Net::One {
                return b;
            }
            if b == Net::One || a == b {
                return a;
            }
        }
        _ => {
            if a == Net::One || b == c {
                return c;
            }
            if a == Net::Zero {
                return b;
            }
            if b == Net::Zero && c == Net::One {
                return a;
            }
            if b == Net::Zero {
                return mk(d, memo, 2, a, c, Net::Zero);
            }
            if c == Net::Zero {
                let na = mk(d, memo, 1, a, Net::Zero, Net::Zero);
                return mk(d, memo, 2, na, b, Net::Zero);
            }
        }
    }
    if let Some(&r) = memo.get(&(op, a, b, c)) {
        return r;
    }
    let kind = match op {
        1 => CellKind::Not(a.into()),
        2 => CellKind::And(a.into(), b.into()),
        _ => CellKind::Mux { sel: a, f: b.into(), t: c.into() },
    };
    let r = d.add_value(kind).bit(0);
    memo.insert((op, a, b, c), r);
    r
}

/// `v` が `Q` を一方の入力とする Mux の出力全体なら (sel, Q 側が t か, もう一方) を返す。
fn hold_mux(d: &Design, v: &Value, q: &Value) -> Option<(Net, bool, Value)> {
    let Net::Cell(c, 0) = v.bit(0) else { return None };
    if d.output(c) != *v {
        return None;
    }
    let CellKind::Mux { sel, f, t } = &d.cell(c).kind else { return None };
    if f == q {
        Some((*sel, false, t.clone()))
    } else if t == q {
        Some((*sel, true, f.clone()))
    } else {
        None
    }
}

fn not(d: &mut Design, a: Net) -> Net {
    match a {
        Net::Zero => Net::One,
        Net::One => Net::Zero,
        _ => d.add_value(CellKind::Not(a.into())).bit(0),
    }
}

fn and(d: &mut Design, a: Net, b: Net) -> Net {
    d.add_value(CellKind::And(a.into(), b.into())).bit(0)
}

/// CE を D の論理に入れる: D = CE ? D : Q にして CE を外す。
///
/// D のどのビットも LUT にならないもの（定数・FF・メモリ・入力・プリミティブの出力）なら、配置で FF の前に素通しの LUT が
/// 要る（GW2A・GW1N の FF の D は同じ LC の LUT からしか入らない）。CE がこの FF にしか使われていなければ、CE の論理と
/// D を選ぶ Mux を 1 つの LUT にでき、素通しの LUT が要らなくなる（dcache の valid の 256 ビット: D = 1、CE = 番地の
/// 一致 & 詰める）。CE の論理が大きくても、素通しの LUT の代わりに Mux の LUT が 1 つ増えるだけなので数は増えない。
pub fn fold_ce(d: &mut Design) {
    let mut uses: HashMap<Net, usize> = HashMap::new();
    for c in &d.cells {
        c.kind.for_each_input(|n| *uses.entry(n).or_insert(0) += 1);
    }
    for o in d.outputs.values() {
        for n in o.iter() {
            *uses.entry(*n).or_insert(0) += 1;
        }
    }
    let needs_pass = |d: &Design, n: Net| match n {
        Net::Zero | Net::One => true,
        // パッドの値を取り込む FF は IO の中に入れる（CE も IO ロジックにある）ので触らない
        Net::Cell(c, _) => match &d.cells[c.index()].kind {
            CellKind::Target { prim, .. } => !prim.contains("BUF"),
            k => matches!(k, CellKind::Dff(_) | CellKind::Mem(_) | CellKind::Input { .. }),
        },
        Net::Undef => false,
    };
    let n = d.cells.len();
    for i in 0..n {
        let CellKind::Dff(ff) = &d.cells[i].kind else { continue };
        let Some(ce) = ff.ce else { continue };
        if !matches!(ce, Net::Cell(..)) || uses.get(&ce).copied().unwrap_or(0) != 1 {
            continue;
        }
        if !ff.d.iter().all(|b| needs_pass(d, *b)) {
            continue;
        }
        let w = ff.d.width();
        let q = Value((0..w).map(|b| Net::Cell(CellId(i as u32), b as u32)).collect());
        let dv = ff.d.clone();
        let nd = d.add_value(CellKind::Mux { sel: ce, f: q, t: dv });
        let CellKind::Dff(ff) = &mut d.cells[i].kind else { unreachable!() };
        ff.d = nd;
        ff.ce = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    /// 自分の出力を保持する FF（`if s { q <= x }`）は、入力が同じならまとまる。入力が違えばまとめない
    #[test]
    fn merge_ffs_that_hold_their_own_value() {
        let mut d = Design::new("t");
        let clk = d.add_input("clk", 1).bit(0);
        let s = d.add_input("s", 1).bit(0);
        let x = d.add_input("x", 1).bit(0);
        let nx = d.add_value(CellKind::Not(x.into())).bit(0);
        let ff = |d: &mut Design, v: Net| {
            let q = d
                .add_value(CellKind::Target {
                    prim: "DFF".into(),
                    params: BTreeMap::new(),
                    inputs: vec![("CLK".into(), clk.into()), ("D".into(), Net::Zero.into())],
                    outputs: vec![("Q".into(), 1)],
                })
                .bit(0);
            let dn = d.add_value(CellKind::Mux { sel: s, f: q.into(), t: v.into() }).bit(0);
            let Net::Cell(c, _) = q else { unreachable!() };
            let CellKind::Target { inputs, .. } = &mut d.cells[c.index()].kind else { unreachable!() };
            inputs[1].1 = dn.into();
            q
        };
        let (a, b, c) = (ff(&mut d, x), ff(&mut d, x), ff(&mut d, nx));
        d.add_output("a", a.into());
        d.add_output("b", b.into());
        d.add_output("c", c.into());
        merge_ffs(&mut d);
        // 出力ポートの順（a, b, c）
        let mut o: Vec<(usize, Net)> = d.outputs.iter().map(|(k, v)| (*k, v.bit(0))).collect();
        o.sort();
        assert_eq!(o[0].1, o[1].1);
        assert_ne!(o[0].1, o[2].1);
    }
}
