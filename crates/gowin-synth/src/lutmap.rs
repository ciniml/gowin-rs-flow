//! LUT4 マッピング（優先カット）。
//!
//! 文献: A. Mishchenko et al., "Combinational and sequential mapping with priority cuts," ICCAD 2007、
//! "Improvements to Technology Mapping for LUT-Based FPGAs," IEEE TCAD 2007。
//!
//! 1. 組合せセルを AIG に展開する（[`crate::aig::Blaster`]）。外部出力（PO）は、展開できないセル
//!    （FF・ALU・IO バッファ）の入力と、トップの出力ポート。
//!    論理として同じノードをまとめ（[`crate::fraig`]）、AND の木の深さをならす（[`aig::balance`]）。
//! 2. 各 AND ノードについて 4 入力以下のカットを列挙し、優先度の高い C 個だけ残す。
//! 3. 深さ最小の被覆を選び、必要時刻（required time）を求める。
//! 4. 必要時刻を守る範囲で area flow が最小のカットに選び直す（面積回復）を数回。
//!    そのあと、新しく要る LUT の数（MFFC の大きさ）が最小のものに選び直す（exact area）を数回。
//! 5. 被覆の各根を LUT1〜4 のセルにする。

use std::collections::BTreeMap;

use wir::fasthash::{HashMap, HashSet};
use wir::{CellId, CellKind, Design, Net, Param, Value};

use crate::SynthOptions;
use crate::aig::{self, Aig, Blaster, Lit, Node};

const K: usize = 4;
/// 4 変数の真理値表での各変数のパターン。
const VAR_TT: [u16; 4] = [0xAAAA, 0xCCCC, 0xF0F0, 0xFF00];

/// 深さの単位（LUT 1 段 = LUT + その先の配線を 20 とする。GW1N で約 0.08 ns、GW2A で約 0.04 ns）。
const D_LUT: u32 = 20;
/// MUX2_LUT のデータ入力（下の LUT の出力から専用の配線で入る）と選択入力（一般の配線で入る）。
const D_MUX_DATA: u32 = 8;
const D_MUX_SEL: u32 = 22;
/// MUX2_LUT 自体の面積（置き場所の制約の分）。
const A_MUX: f32 = 0.1;

/// `node` = NOT(sel ? t : f) という構造（AIG の AND ノード）。
#[derive(Clone, Copy, Debug)]
struct MuxNode {
    sel: u32,
    f: Lit,
    t: Lit,
}

/// 構造として 2 入力マルチプレクサになっている AND ノードを調べる。
fn find_mux(g: &Aig, i: usize) -> Option<MuxNode> {
    let Node::And(x, y) = g.nodes[i] else { return None };
    if !aig::lit_compl(x) || !aig::lit_compl(y) {
        return None;
    }
    let (Node::And(a, b), Node::And(c, d)) = (g.nodes[aig::lit_node(x) as usize], g.nodes[aig::lit_node(y) as usize]) else {
        return None;
    };
    // x = s・t、y = !s・f
    for (s, t) in [(a, b), (b, a)] {
        for (n, f) in [(c, d), (d, c)] {
            if s == aig::not(n) {
                let sel = aig::lit_node(s);
                return Some(if aig::lit_compl(s) { MuxNode { sel, f: t, t: f } } else { MuxNode { sel, f, t } });
            }
        }
    }
    None
}

/// LUT のほかのセルの遅延（[`D_LUT`] と同じ単位。出力の先の配線を含む。COUT → CIN は専用の配線なので含まない）。
mod delay {
    pub const FF_Q: u32 = 16;
    /// BSRAM の出力レジスタなしの読み出し。
    pub const BSRAM: u32 = 60;
    /// レジスタを使わない DSP の入力から出力まで（36 ビットの乗算器と、そのほか）。
    pub const DSP36: u32 = 120;
    pub const DSP: u32 = 90;
    /// レジスタを使う DSP の出力と入力（どの段のレジスタを使うかによらない大まかな値）。
    pub const DSP_OUT: u32 = 40;
    pub const DSP_IN: u32 = 40;
    pub const SSRAM: u32 = 22;
    pub const ALU_I_COUT: u32 = 13;
    pub const ALU_I_SUM: u32 = 23;
    pub const ALU_CIN_COUT: u32 = 1;
    pub const ALU_CIN_SUM: u32 = 17;
    /// COUT を論理で使うときに通る、鎖の末尾の ALU。
    pub const ALU_TAIL: u32 = 17;
}

/// カットの葉のノード番号（昇順、[`K`] 個まで）。
#[derive(Clone, Copy, Debug, PartialEq)]
struct Leaves {
    v: [u32; K],
    n: u8,
}

impl std::ops::Deref for Leaves {
    type Target = [u32];
    fn deref(&self) -> &[u32] {
        &self.v[..self.n as usize]
    }
}

impl Leaves {
    fn merge(a: &Leaves, b: &Leaves) -> Option<Leaves> {
        crate::rewrite::merge(a, b).map(|(v, n)| Leaves { v, n: n as u8 })
    }

    /// 並べ替えの鍵（葉の並びの辞書順と同じ順）。
    fn key(&self) -> u128 {
        (0..K).fold(0, |a, i| a << 32 | self.get(i).map_or(0, |&l| l as u128 + 1))
    }
}

#[derive(Clone, Copy, Debug)]
struct Cut {
    leaves: Leaves,
    /// 葉を変数 0..k とする真理値表（ノードの正論理の関数）。
    tt: u16,
    depth: u32,
    area_flow: f32,
}

/// 組合せのセル（ALU・SSRAM の読み出し・レジスタを使わない DSP）の入力。
#[derive(Clone, Copy, Debug)]
enum GateIn {
    /// AIG のノード（論理の出力）。
    Node(u32),
    /// ほかの [`Gate`] の出力（ALU の COUT → CIN など）。
    Gate(u32),
}

/// LUT マップの外にある組合せのセルの、出力 1 本分。
#[derive(Clone, Debug, Default)]
struct Gate {
    ins: Vec<(GateIn, u32)>,
    /// 入力の到着によらない下限（FF などからの入力の分も入れておく）。
    base: u32,
    /// この出力を論理で使うときの AIG の外部入力のノードと、足す遅延。
    pi: Option<(u32, u32)>,
}

#[derive(Clone, Copy, Debug)]
enum Item {
    Node(u32),
    Gate(u32),
}

/// 入力ポート `port` を取り込むクロックのポートの名前。CLKA と CLKB を持つ BSRAM（SDPB・DPB など）では、
/// A の側（ADA・DI・DIA・WREA・CEA など）は CLKA、B の側（ADB・OCE・CEB など）は CLKB。ほかは最初の CLK で始まるポート。
fn clock_port<'a>(inputs: &'a [(String, Value)], port: &str) -> &'a str {
    let has = |p: &str| inputs.iter().any(|(q, _)| q == p);
    if has("CLKA") && has("CLKB") {
        return if port == "OCE" || port.ends_with('B') { "CLKB" } else { "CLKA" };
    }
    inputs.iter().find(|(p, _)| p.starts_with("CLK")).map_or("", |(p, _)| p.as_str())
}

/// LUT マップの外の遅延: 外部入力の到着時刻、ALU・SSRAM を通る経路、終点（クロックごとに目標を分ける）。
struct Timing {
    /// 計算の順（AIG のノードと Gate をまぜたトポロジカル順）。
    order: Vec<Item>,
    gates: Vec<Gate>,
    /// 外部入力のノード → 到着時刻（Gate の出力でないもの）。
    arrival: Vec<(u32, u32)>,
    /// 終点: (ノード, クロックの番号, ノードの先に足す遅延)。
    ends: Vec<(u32, usize, u32)>,
    clocks: usize,
    /// クロックごとの、制約の周期から決まる許される到着時刻（制約がなければ None）。
    budget: Vec<Option<u32>>,
    /// 調べる用: 終点のセルの名前（ログが debug のときだけ）
    end_names: Vec<String>,
    /// 到着時刻の下駄（[`FALSE_PATH_OFFSET`]。`set_false_path -from` がなければ 0）。
    offset: u32,
}

/// `set_false_path -from` の FF があるときの、ほかの始点の到着時刻の下駄。見ない FF の到着を 0、ほかをこれだけ遅くすると、
/// 見ない FF だけから届くノードの到着は下駄より小さいまま、ほかの始点から届くノードの到着は下駄 + 本来の値になる
/// （到着は max と + だけで決まるので）。目標・予算と比べるときは下駄を引く。
const FALSE_PATH_OFFSET: u32 = 1 << 24;

/// LUT マップの見積もり。
#[derive(Clone, Copy, Debug)]
pub struct Estimate {
    /// いちばん遅い終点の到着時刻（[`D_LUT`] の単位）。
    pub worst: u32,
    /// 予算の [`SLACK_RELAX`] 以内に収まるクロックを除いた、いちばん遅い終点の到着時刻（すべて収まれば 0）。
    pub worst_tight: u32,
    /// FF などの終点のあるクロックすべてに制約があり、見積もりで間に合う。
    pub met: bool,
}

impl Estimate {
    /// 面積と深さの点（小さいほど良い）。制約まで緩めているときは、間に合わない形を採らない。
    pub fn score(&self, area: f64, opts: &SynthOptions) -> f64 {
        match opts.relax && !self.met {
            true => f64::INFINITY,
            false => area * (self.worst.max(1) as f64).powf(opts.delay_weight),
        }
    }
}


/// 速さ優先の LUT マップで、間に合うクロックの深さの目標をゆるめる上限（予算に対する割合。配置配線の遅延は見積もりより
/// 大きくなりうるので、予算いっぱいにはしない）。
const SLACK_RELAX: f64 = 0.8;
impl Timing {
    /// AIG だけで見る（外部入力の到着は 0、終点は全部同じクロック）。
    fn plain(g: &Aig, pos: &[Lit]) -> Timing {
        Timing {
            order: (0..g.nodes.len() as u32).map(Item::Node).collect(),
            gates: Vec::new(),
            arrival: Vec::new(),
            ends: pos.iter().map(|&l| (aig::lit_node(l), 0, 0)).collect(),
            clocks: 1,
            budget: vec![None],
            end_names: Vec::new(),
            offset: 0,
        }
    }

    fn new(d: &Design, g: &Aig, alts: &[Vec<(u32, bool)>], po_nets: &[Net], po_lits: &[Lit], opts: &SynthOptions) -> Timing {
        let po: HashMap<Net, u32> = po_nets.iter().zip(po_lits).map(|(n, l)| (*n, aig::lit_node(*l))).collect();
        let mut pi: HashMap<Net, u32> = HashMap::default();
        for (i, n) in g.nodes.iter().enumerate() {
            if let Node::Pi(k) = n {
                pi.insert(g.pis[*k as usize], i as u32);
            }
        }
        let is_dsp = |prim: &str| ["MULT", "ALU54", "PADD"].iter().any(|p| prim.starts_with(p));
        // レジスタを使わない（クロックが定数の）DSP は、組合せのセルとして通り抜ける経路を見る
        let comb_dsp = |prim: &str, inputs: &[(String, Value)]| {
            is_dsp(prim) && !inputs.iter().any(|(p, v)| p.starts_with("CLK") && v.iter().any(|n| matches!(n, Net::Cell(..))))
        };
        // Gate の出力のネットに番号を付け、ほかのセルの出力の到着時刻を決める
        let mut gate_of: HashMap<Net, u32> = HashMap::default();
        let mut source: HashMap<Net, u32> = HashMap::default();
        let false_from: std::collections::HashSet<Net> = opts.false_path_from.iter()
            .filter_map(|(name, bit)| d.names.get(name).map(|v| (v, bit)))
            .flat_map(|(v, bit)| v.iter().enumerate().filter(move |(i, _)| bit.is_none_or(|b| b == *i)).map(|(_, n)| *n))
            .collect();
        let offset = if false_from.is_empty() { 0 } else { FALSE_PATH_OFFSET };
        for (i, c) in d.cells.iter().enumerate() {
            let CellKind::Target { prim, params, inputs, outputs } = &c.kind else { continue };
            let comb = comb_dsp(prim, inputs);
            let mut k = 0u32;
            for (port, w) in outputs {
                for _ in 0..*w {
                    let net = Net::Cell(CellId(i as u32), k);
                    k += 1;
                    if comb || prim == "ALU" || (prim == "RAM16SDP4" && port == "DO") {
                        let n = gate_of.len() as u32;
                        gate_of.insert(net, n);
                    } else {
                        let bsram = ["SP", "SDP", "DP", "pROM"].iter().any(|p| prim.starts_with(p));
                        let a = if prim.starts_with("DFF") && false_from.contains(&net) {
                            0
                        } else if prim.starts_with("DFF") {
                            offset + delay::FF_Q
                        } else if bsram {
                            let reg = params.iter().any(|(k, v)| k.starts_with("READ_MODE") && *v == Param::Int(1));
                            offset + if reg { delay::FF_Q } else { delay::BSRAM }
                        } else if is_dsp(prim) {
                            offset + delay::DSP_OUT
                        } else {
                            offset
                        };
                        source.insert(net, a);
                    }
                }
            }
        }
        let mut gates = vec![Gate::default(); gate_of.len()];
        let mut ends: Vec<(u32, usize, u32)> = Vec::new();
        let dbg = log::log_enabled!(log::Level::Debug);
        let mut end_names: Vec<String> = Vec::new();
        let name_of: HashMap<Net, String> = if dbg {
            d.names.iter().flat_map(|(k, v)| v.iter().enumerate().map(move |(i, n)| (*n, format!("{k}[{i}]")))).collect()
        } else {
            HashMap::default()
        };
        let mut clock_of: HashMap<Net, usize> = HashMap::default();
        for (i, c) in d.cells.iter().enumerate() {
            let id = CellId(i as u32);
            let CellKind::Target { prim, inputs, outputs, .. } = &c.kind else { continue };
            // Gate への入力
            let add = |gates: &mut Vec<Gate>, o: u32, n: Net, dl: u32| {
                let gt = &mut gates[o as usize];
                if let Some(&node) = po.get(&n) {
                    gt.ins.push((GateIn::Node(node), dl));
                } else if let Some(&s) = gate_of.get(&n) {
                    gt.ins.push((GateIn::Gate(s), dl));
                } else if let Some(a) = source.get(&n) {
                    gt.base = gt.base.max(a + dl);
                }
            };
            if prim == "ALU" {
                let mut k = 0u32;
                for (port, w) in outputs {
                    let out = Net::Cell(id, k);
                    k += *w as u32;
                    for (ip, v) in inputs {
                        let dl = match (ip == "CIN", port == "COUT") {
                            (true, true) => delay::ALU_CIN_COUT,
                            (true, false) => delay::ALU_CIN_SUM,
                            (false, true) => delay::ALU_I_COUT + opts.alu_in_extra,
                            (false, false) => delay::ALU_I_SUM + opts.alu_in_extra,
                        };
                        for n in v.iter() {
                            add(&mut gates, gate_of[&out], *n, dl);
                        }
                    }
                }
                continue;
            }
            if comb_dsp(prim, inputs) {
                // どの入力もどの出力にも効くので、全部の入力を集める Gate を間に置く
                let hub = gates.len() as u32;
                gates.push(Gate::default());
                for n in inputs.iter().flat_map(|(_, v)| v.iter()) {
                    add(&mut gates, hub, *n, 0);
                }
                let dl = if prim.contains("36X") { delay::DSP36 } else { delay::DSP };
                for k in 0..outputs.iter().map(|(_, w)| *w as u32).sum() {
                    gates[gate_of[&Net::Cell(id, k)] as usize].ins.push((GateIn::Gate(hub), dl));
                }
                continue;
            }
            let dsp = is_dsp(prim);
            for (ip, v) in inputs {
                // 入力の属するクロック（2 つのクロックを持つ BSRAM では、ポートの側のもの）
                let clk_port = clock_port(inputs, ip);
                let clk = inputs.iter().find(|(p, _)| *p == clk_port).map(|(_, v)| v.bit(0));
                // レジスタを使わない DSP のクロックは定数
                let clk = clk.filter(|n| matches!(n, Net::Cell(..)));
                let clocks = clock_of.len() + 1; // 0 はクロックのない終点
                let ck = clk.map_or(0, |n| *clock_of.entry(n).or_insert(clocks));
                for n in v.iter() {
                    if prim == "RAM16SDP4" && ip == "RAD" {
                        let mut k = 0u32;
                        for (port, w) in outputs {
                            for _ in 0..*w {
                                if port == "DO" {
                                    add(&mut gates, gate_of[&Net::Cell(id, k)], *n, delay::SSRAM);
                                }
                                k += 1;
                            }
                        }
                    } else if let Some(&node) = po.get(n) {
                        ends.push((node, ck, if dsp { delay::DSP_IN } else { 0 }));
                        if dbg {
                            end_names.push(format!("{prim} {}", name_of.get(&Net::Cell(id, 0)).map_or("", |s| s.as_str())));
                        }
                    }
                }
            }
        }
        // 両方の縁を使うクロックは、縁の間の半周期で見る
        let mut budget = vec![None; clock_of.len() + 1];
        for (&n, &k) in &clock_of {
            let edge = |neg: bool| {
                d.cells.iter().any(|c| {
                    matches!(&c.kind, CellKind::Target { prim, inputs, .. }
                        if prim.starts_with("DFFN") == neg && inputs.iter().any(|(p, v)| p.starts_with("CLK") && v.bit(0) == n))
                })
            };
            let scale = if edge(true) && edge(false) { 0.5 } else { 1.0 };
            budget[k] = crate::clocks::period(d, &opts.clock_periods, n).map(|p| (p * scale / opts.unit_ps) as u32);
        }
        for v in d.outputs.values() {
            ends.extend(v.iter().filter_map(|n| po.get(n)).map(|&node| (node, 0, 0)));
        }
        let mut arrival = Vec::new();
        for (net, &node) in &pi {
            if let Some(&o) = gate_of.get(net) {
                let Net::Cell(c, k) = *net else { unreachable!() };
                let CellKind::Target { prim, outputs, .. } = &d.cell(c).kind else { unreachable!() };
                let mut at = 0;
                let cout = prim == "ALU"
                    && outputs.iter().any(|(p, w)| {
                        let hit = p == "COUT" && k as usize >= at && (k as usize) < at + w;
                        at += w;
                        hit
                    });
                gates[o as usize].pi = Some((node, if cout { delay::ALU_TAIL } else { 0 }));
            } else {
                arrival.push((node, source.get(net).copied().unwrap_or(offset)));
            }
        }
        let pi_gate: HashMap<u32, u32> = gates.iter().enumerate().filter_map(|(i, g)| g.pi.map(|(n, _)| (n, i as u32))).collect();
        let (order, cut) = topo_order(g, alts, &gates, &pi_gate);
        if cut > 0 {
            // AIG には、関数としては効かない入力が構造の上だけ残ることがあり（LUT にすると消える）、ALU の出力から
            // 同じ ALU の入力に戻る見かけのループになる。ループの辺だけを見ないで、ほかの経路の遅延は見る
            log::debug!("LUT マップ: ALU・SSRAM を通るループの辺 {cut} 本を遅延の見積もりから外した");
        }
        if offset > 0 {
            log::debug!("LUT マップ: set_false_path -from の FF の出力 {} 本から出る経路を見ない", false_from.len());
        }
        Timing { order, gates, arrival, ends, clocks: clock_of.len() + 1, budget, end_names, offset }
    }
}

impl Timing {
    /// AND 1 段を [`crate::sop::D_AND`] として、ノードの到着時刻と、出力のノードの必要時刻（ほかは u32::MAX）を求める。
    /// 目標は、クロックごとのいちばん遅い終点の `percent` %。
    fn levels(&self, g: &Aig, percent: u32) -> (Vec<u32>, Vec<u32>) {
        use crate::sop::D_AND;
        let sub = |r: u32, d: u32| if r == u32::MAX { r } else { r.saturating_sub(d) };
        let n = g.nodes.len();
        let mut at = vec![0u32; n];
        let mut gate_at = vec![0u32; self.gates.len()];
        for &(i, a) in &self.arrival {
            at[i as usize] = a;
        }
        for &it in &self.order {
            match it {
                Item::Node(i) => {
                    if let Node::And(a, b) = g.nodes[i as usize] {
                        at[i as usize] = D_AND + at[aig::lit_node(a) as usize].max(at[aig::lit_node(b) as usize]);
                    }
                }
                Item::Gate(k) => {
                    let gt = &self.gates[k as usize];
                    let t = gt.ins.iter().fold(gt.base, |m, &(i, d)| {
                        m.max(d + match i {
                            GateIn::Node(n) => at[n as usize],
                            GateIn::Gate(s) => gate_at[s as usize],
                        })
                    });
                    gate_at[k as usize] = t;
                    if let Some((n, extra)) = gt.pi {
                        at[n as usize] = t + extra;
                    }
                }
            }
        }
        let mut target = vec![0; self.clocks];
        for &(i, c, d) in &self.ends {
            target[c] = target[c].max(at[i as usize] + d);
        }
        let mut req = vec![u32::MAX; n];
        let mut po_req = vec![u32::MAX; n];
        let mut gate_req = vec![u32::MAX; self.gates.len()];
        for &(i, c, d) in &self.ends {
            let o = self.offset.min(target[c]);
            let q = sub(o + (target[c] - o) * percent / 100, d);
            for r in [&mut req[i as usize], &mut po_req[i as usize]] {
                *r = (*r).min(q);
            }
        }
        for &it in self.order.iter().rev() {
            match it {
                Item::Node(i) => {
                    if let Node::And(a, b) = g.nodes[i as usize] {
                        let q = sub(req[i as usize], D_AND);
                        for l in [a, b] {
                            let r = &mut req[aig::lit_node(l) as usize];
                            *r = (*r).min(q);
                        }
                    }
                }
                Item::Gate(k) => {
                    let gt = &self.gates[k as usize];
                    let mut q = gate_req[k as usize];
                    if let Some((n, extra)) = gt.pi {
                        q = q.min(sub(req[n as usize], extra));
                    }
                    for &(i, d) in &gt.ins {
                        match i {
                            GateIn::Node(n) => {
                                for r in [&mut req[n as usize], &mut po_req[n as usize]] {
                                    *r = (*r).min(sub(q, d));
                                }
                            }
                            GateIn::Gate(s) => {
                                let r = &mut gate_req[s as usize];
                                *r = (*r).min(sub(q, d));
                            }
                        }
                    }
                }
            }
        }
        (at, po_req)
    }
}

/// AIG のノードと Gate をまぜたトポロジカル順（深さ優先、再帰なし）と、ループを切るために見なかった辺の数。
fn topo_order(g: &Aig, alts: &[Vec<(u32, bool)>], gates: &[Gate], pi_gate: &HashMap<u32, u32>) -> (Vec<Item>, usize) {
    let nn = g.nodes.len();
    let total = nn + gates.len();
    let deps = |v: usize, out: &mut Vec<usize>| {
        if v >= nn {
            out.extend(gates[v - nn].ins.iter().map(|(i, _)| match *i {
                GateIn::Node(n) => n as usize,
                GateIn::Gate(k) => nn + k as usize,
            }));
            return;
        }
        match g.nodes[v] {
            Node::And(a, b) => {
                out.extend([aig::lit_node(a) as usize, aig::lit_node(b) as usize]);
                out.extend(alts[v].iter().map(|&(m, _)| m as usize));
            }
            Node::Pi(_) => out.extend(pi_gate.get(&(v as u32)).map(|&k| nn + k as usize)),
            Node::Const0 => {}
        }
    };
    // 0 = まだ、1 = 途中、2 = 済み
    let mut state = vec![0u8; total];
    let mut order = Vec::with_capacity(total);
    let mut stack: Vec<(usize, bool)> = Vec::new();
    let mut ds = Vec::new();
    let mut cut = 0;
    for root in 0..total {
        stack.push((root, false));
        while let Some((v, done)) = stack.pop() {
            if done {
                state[v] = 2;
                order.push(if v < nn { Item::Node(v as u32) } else { Item::Gate((v - nn) as u32) });
                continue;
            }
            if state[v] != 0 {
                continue;
            }
            state[v] = 1;
            stack.push((v, true));
            ds.clear();
            deps(v, &mut ds);
            for &u in &ds {
                match state[u] {
                    0 => stack.push((u, false)),
                    1 => cut += 1,
                    _ => {}
                }
            }
        }
    }
    (order, cut)
}

/// LUT マップする論理と、それを作り直したいくつかの形。
pub struct Prepared {
    po_nets: Vec<Net>,
    /// FF の D に入るネット（FF の D には同じ位置の LUT の出力しか入らないので、MUX2_LUT の出力なら配置で素通しの LUT が要る）
    ff_d: Vec<Net>,
    /// [`Shape`] の順の AIG と出力
    shapes: Vec<(Aig, Vec<Lit>)>,
}

/// [`Prepared::shapes`] の添字。
#[derive(Clone, Copy, PartialEq, Debug)]
enum Shape {
    /// 同じ論理のノードをまとめて平衡化したもの
    Plain,
    /// 書き換えたもの（[`crate::rewrite`]）
    Rewritten,
    /// まとめる前のもの
    Original,
    /// 書き換えたものを、さらに大きな範囲で組み直したもの（[`crate::refactor`]）。2 通り
    Refactored,
    Restructured,
}

/// LUT マップのやり方。
#[derive(Clone, Copy, Debug)]
pub struct Recipe {
    /// 選択肢に使う形。最初のものの形を主にする（ないものは飛ばす）
    shapes: &'static [Shape],
    cuts: usize,
    /// ファンアウトの見積もりに、選択肢だけが使うところも数える（選択肢が多いと、共有を多めに見積もる）
    count_choices: bool,
    /// 遅い経路を積和形に組み直すのを重ねる回数の上限（重ねると浅くなるが、論理が増える）
    sop_rounds: usize,
}

/// 加減算の作り方を選ぶときの、軽いやり方。
pub const QUICK: Recipe =
    Recipe { shapes: &[Shape::Plain, Shape::Rewritten, Shape::Original], cuts: 8, count_choices: true, sop_rounds: 2 };

/// 選んだあとに、何通りも試して小さいものを採るためのやり方。どれが良いかは設計と回によって変わる。
pub const RECIPES: [Recipe; 5] = {
    use Shape::*;
    [
        Recipe { shapes: &[Plain, Rewritten, Refactored, Restructured], cuts: 16, count_choices: true, sop_rounds: 1 },
        Recipe { shapes: &[Plain, Rewritten, Refactored, Restructured], cuts: 8, count_choices: false, sop_rounds: 2 },
        Recipe { shapes: &[Restructured, Rewritten, Refactored, Plain], cuts: 8, count_choices: false, sop_rounds: 1 },
        Recipe { shapes: &[Plain, Rewritten, Original, Restructured], cuts: 8, count_choices: false, sop_rounds: 2 },
        Recipe { shapes: &[Restructured], cuts: 8, count_choices: true, sop_rounds: 2 },
    ]
};

/// 論理を AIG にして、形を作る。論理がなければ None。
/// `again` は、一度 LUT にしたものの作り直し: [`RECIPES`] に要る形も作る（定数表は作り直し済みなので見ない）。
pub fn prepare(d: &Design, opts: &SynthOptions, again: bool) -> Option<Prepared> {
    // PO を集める（展開できないセルの入力・出力ポートで、展開できるセルが駆動しているネット）
    let mut po_nets: Vec<Net> = Vec::new();
    let blastable = |d: &Design, n: Net| matches!(n, Net::Cell(c, _) if aig::is_blastable(&d.cell(c).kind));
    for c in &d.cells {
        if aig::is_blastable(&c.kind) {
            continue;
        }
        c.kind.for_each_input(|n| {
            if blastable(d, n) {
                po_nets.push(n);
            }
        });
    }
    for v in d.outputs.values() {
        for n in v.iter() {
            if blastable(d, *n) {
                po_nets.push(*n);
            }
        }
    }
    po_nets.sort();
    po_nets.dedup();
    if po_nets.is_empty() {
        return None;
    }
    let mut ff_d: Vec<Net> = Vec::new();
    for c in &d.cells {
        if let CellKind::Target { prim, inputs, .. } = &c.kind
            && prim.starts_with("DFF")
        {
            for (port, v) in inputs {
                if port == "D" {
                    ff_d.extend(v.iter().copied());
                }
            }
        }
    }
    ff_d.sort();
    ff_d.dedup();

    let mut bl = Blaster::new(d);
    let po_lits: Vec<Lit> = po_nets.iter().map(|n| bl.lit(*n)).collect();
    // 少ない入力で決まる定数表などを作り直す
    let (aig0, po_lits) = match opts.rom && !again {
        true => crate::rom::resynth(&bl.aig, &po_lits, opts),
        false => None,
    }
    .unwrap_or((bl.aig, po_lits));
    let (g0, pos0) = crate::fraig::fraig(&aig0, &po_lits);
    let mut shapes = vec![aig::balance(&g0, &pos0)];
    if opts.choices {
        use crate::refactor::refactor;
        use crate::rewrite::rewrite;
        let then = |x: (Aig, Vec<Lit>), f: &dyn Fn(&Aig, &[Lit]) -> (Aig, Vec<Lit>)| f(&x.0, &x.1);
        let rewritten = then(rewrite(&g0, &pos0, 2, false), &aig::balance);
        shapes.push(rewritten.clone());
        shapes.push(aig::balance(&aig0, &po_lits));
        if again {
            let (a, b) = std::thread::scope(|sc| {
                let a = sc.spawn(|| {
                    let x = then(refactor(&rewritten.0, &rewritten.1, false), &aig::balance);
                    let x = then(x, &|g, p| rewrite(g, p, 2, false));
                    then(x, &aig::balance)
                });
                // 同じ大きさの形に変えてから縮めると、別のところに行き着く
                let x = rewrite(&rewritten.0, &rewritten.1, 1, true);
                let x = then(x, &|g, p| refactor(g, p, false));
                let x = then(x, &|g, p| rewrite(g, p, 1, false));
                let x = then(x, &aig::balance);
                let x = then(x, &|g, p| refactor(g, p, true));
                let x = then(x, &|g, p| rewrite(g, p, 2, false));
                (a.join().expect("組み直しが止まった"), then(x, &aig::balance))
            });
            shapes.extend([a, b]);
        }
    }
    Some(Prepared { po_nets, ff_d, shapes })
}

impl Prepared {
    /// LUT マップする。結果は [`Mapped::emit`] で、`d`（[`prepare`] に渡したもの）に入れる。
    pub fn map(&self, d: &Design, opts: &SynthOptions, recipe: &Recipe) -> Mapped<'_> {
        let mut structs: Vec<(&Aig, &[Lit])> =
            recipe.shapes.iter().filter_map(|&k| self.shapes.get(k as usize)).map(|(g, p)| (g, p.as_slice())).collect();
        if structs.is_empty() {
            structs.push((&self.shapes[0].0, &self.shapes[0].1));
        }
        let mut known = Vec::new();
        let mut sops: Vec<(Aig, Vec<Lit>)> = Vec::new();
        if opts.choices && opts.sop {
            let no_alts = |g: &Aig| vec![Vec::new(); g.nodes.len()];
            let levels = |g: &Aig, p: &[Lit], pc: u32| Timing::new(d, g, &no_alts(g), &self.po_nets, p, opts).levels(g, pc);
            let base = structs[0];
            // 元のノード → 作り直した形のリテラル（外部入力は並びが変わるだけなので見ない）
            let mut from: Option<Vec<Option<Lit>>> = None;
            for _ in 0..opts.sop_rounds.min(recipe.sop_rounds) {
                let (b, p) = sops.last().map_or(base, |(g, p)| (g, p.as_slice()));
                let (at, req) = levels(b, p, opts.sop_target);
                let (g, p, m) = crate::sop::sop_balance(b, p, &at, &req);
                let m = match &from {
                    None => m,
                    Some(f) => f.iter().map(|l| l.and_then(|l| m[aig::lit_node(l) as usize].map(|x| x ^ (l & 1)))).collect(),
                };
                known.push((structs.len() + sops.len(), m.clone()));
                from = Some(m);
                sops.push((g, p));
            }
            structs.extend(sops.iter().map(|(g, p)| (g, p.as_slice())));
        }
        let crate::choice::Choices { g, pos, alts } = match structs[..] {
            [(g, p)] => crate::choice::Choices { g: g.clone(), pos: p.to_vec(), alts: vec![Vec::new(); g.nodes.len()] },
            _ => crate::choice::build(&structs, &known),
        };
        let mut to_ff = vec![false; g.nodes.len()];
        for (net, lit) in self.po_nets.iter().zip(&pos) {
            if self.ff_d.binary_search(net).is_ok() {
                to_ff[aig::lit_node(*lit) as usize] = true;
            }
        }
        let timing = Timing::new(d, &g, &alts, &self.po_nets, &pos, opts);
        let opts = SynthOptions { cuts_per_node: opts.cuts_per_node.max(recipe.cuts), ..opts.clone() };
        let mut mapper = Mapper::new(&g, &pos, to_ff, timing, &opts);
        mapper.alts = alts;
        if !recipe.count_choices {
            mapper.primary_fanout();
        }
        let (mapping, est) = mapper.run();
        Mapped { g, pos, mapping, po_nets: &self.po_nets, est }
    }
}

/// LUT マップの 1 回の結果。
pub struct Mapped<'a> {
    g: Aig,
    pos: Vec<Lit>,
    mapping: Mapping,
    /// 出力 `pos` に対応する元のネット
    po_nets: &'a [Net],
    pub est: Estimate,
}

impl Mapped<'_> {
    /// LUT を作り、元の論理の出力につなぎ替える。
    pub fn emit(&self, d: &mut Design) {
        let Mapped { g, pos: po_lits, mapping, po_nets, .. } = self;
        let mut po_pol: HashMap<u32, (bool, bool)> = HashMap::default();
        for l in po_lits {
            if matches!(g.nodes[aig::lit_node(*l) as usize], Node::And(..)) {
                let e = po_pol.entry(aig::lit_node(*l)).or_default();
                if aig::lit_compl(*l) { e.1 = true } else { e.0 = true }
            }
        }
        let neg_only = po_pol.into_iter().filter(|(_, (p, n))| *n && !*p).map(|(k, _)| k).collect();
        let mut emit = Emitter { d, g, mapping, pos: HashMap::default(), neg: HashMap::default(), neg_only };
        let mut replace: HashMap<Net, Net> = HashMap::default();
        for (net, lit) in po_nets.iter().zip(po_lits) {
            let n = emit.lit_net(*lit);
            replace.insert(*net, n);
        }
        d.map_all_nets(|n| *replace.get(&n).unwrap_or(&n));
    }
}

/// AIG を LUT にしたときの面積と深さ（形を比べるため。LUT は作らない）。
pub(crate) fn area_depth(g: &Aig, pos: &[Lit], opts: &SynthOptions) -> (f32, u32) {
    let mut m = Mapper::new(g, pos, vec![false; g.nodes.len()], Timing::plain(g, pos), opts);
    m.optimize();
    (m.area(), pos.iter().map(|&l| m.depth[aig::lit_node(l) as usize]).max().unwrap_or(0))
}

struct Mapper<'a> {
    g: &'a Aig,
    pos: &'a [Lit],
    opts: &'a SynthOptions,
    cuts: Vec<Vec<Cut>>,
    /// LUT 1 個で作るときの最良のカット。
    best: Vec<Option<Cut>>,
    mux: Vec<Option<MuxNode>>,
    /// MUX2_LUT で作るなら、その段数（1 = MUX2_LUT5 〜 4 = MUX2_LUT8）。
    wide: Vec<Option<usize>>,
    /// 選んだ作り方での深さと area flow。
    depth: Vec<u32>,
    flow: Vec<f32>,
    /// 推定ファンアウト数（area flow 用）。
    fanout: Vec<f32>,
    /// FF の D に入るノード。
    to_ff: Vec<bool>,
    timing: Timing,
    /// Gate の出力の到着時刻。
    gate_at: Vec<u32>,
    /// 選択肢（[`crate::choice`]）: 同じ関数の別の形のノードと反転。
    alts: Vec<Vec<(u32, bool)>>,
}

/// 被覆の結果: LUT にするノードとそのカット。
struct Mapping {
    best: Vec<Option<Cut>>,
    mux: Vec<Option<MuxNode>>,
    wide: Vec<Option<usize>>,
}

impl<'a> Mapper<'a> {
    fn new(g: &'a Aig, pos: &'a [Lit], to_ff: Vec<bool>, timing: Timing, opts: &'a SynthOptions) -> Self {
        let n = g.nodes.len();
        let mut fanout = vec![0f32; n];
        for node in &g.nodes {
            if let Node::And(a, b) = node {
                fanout[aig::lit_node(*a) as usize] += 1.0;
                fanout[aig::lit_node(*b) as usize] += 1.0;
            }
        }
        for l in pos {
            fanout[aig::lit_node(*l) as usize] += 1.0;
        }
        let mux = (0..n).map(|i| if opts.wide_luts { find_mux(g, i) } else { None }).collect();
        let mut depth = vec![0; n];
        for &(i, a) in &timing.arrival {
            depth[i as usize] = a;
        }
        Mapper {
            g,
            pos,
            opts,
            gate_at: vec![0; timing.gates.len()],
            timing,
            cuts: vec![Vec::new(); n],
            best: vec![None; n],
            mux,
            wide: vec![None; n],
            depth,
            flow: vec![0.0; n],
            fanout,
            to_ff,
            alts: vec![Vec::new(); n],
        }
    }

    fn run(mut self) -> (Mapping, Estimate) {
        self.optimize();
        // 下駄を引いた到着（見ない FF だけから届く終点は 0）
        let off = self.timing.offset;
        let t: Vec<u32> = self.targets().into_iter().map(|t| t.saturating_sub(off)).collect();
        // 終点のないクロックと、クロックのない終点（0 番）は見ない
        let met = t.iter().zip(&self.timing.budget).skip(1).all(|(&t, b)| t == 0 || b.is_some_and(|b| t <= b));
        if !self.timing.end_names.is_empty() {
            log::debug!("LUT マップの見積もり: 間に合う {met}、クロックごとの最長 {t:?}、予算 {:?}", self.timing.budget);
            for c in 1..t.len() {
                let mut w: Vec<(u32, &str)> = self.timing.ends.iter().enumerate().filter(|(_, e)| e.1 == c)
                    .map(|(i, &(n, _, dl))| ((self.depth[n as usize] + self.pass(n as usize, self.wide[n as usize].is_some()) + dl).saturating_sub(off), self.timing.end_names.get(i).map_or("", |s| s.as_str()))).collect();
                w.sort_by(|a, b| b.0.cmp(&a.0));
                w.dedup_by(|a, b| a.1.split('[').next() == b.1.split('[').next());
                log::debug!("  クロック {c} の遅い終点: {:?}", &w[..w.len().min(4)]);
            }
        }
        // 予算の SLACK_RELAX 以内のクロックを見ない最長（[`Estimate::worst_tight`]）
        let worst_tight = t.iter().zip(&self.timing.budget).enumerate()
            .filter(|(c, (t, b))| *c == 0 || b.is_none_or(|b| **t > (b as f64 * SLACK_RELAX) as u32))
            .map(|(_, (t, _))| *t).max().unwrap_or(0);
        let worst = t.into_iter().max().unwrap_or(0);
        let met = met && !self.opts.clock_periods.is_empty();
        (Mapping { best: self.best, mux: self.mux, wide: self.wide }, Estimate { worst, worst_tight, met })
    }

    fn optimize(&mut self) {
        self.select(None);
        // 目標の深さは、深さ優先で選んだときのもの（このあとの選び直しで守る）
        let mut target = self.targets();
        if self.opts.relax {
            // 制約に余裕があるクロックは、制約まで遅くしてよい
            for (t, b) in target.iter_mut().zip(&self.timing.budget) {
                *t = (*t).max(self.timing.offset + b.unwrap_or(0));
            }
        } else {
            // 速さ優先（ほかのクロックが間に合わない）でも、深さ優先で予算の SLACK_RELAX 以内に収まるクロックは、そこまで
            // 遅くしてよい（DisplayPort の clock_27 の CPU・AUX を、間に合わない clock_byte に合わせて速く作っていた）
            for (t, b) in target.iter_mut().zip(&self.timing.budget) {
                if let Some(b) = *b {
                    let lim = self.timing.offset + (b as f64 * SLACK_RELAX) as u32;
                    if *t <= lim {
                        *t = lim;
                    }
                }
            }
        }
        for _ in 0..self.opts.area_rounds {
            let req = self.required(&target);
            self.select(Some(&req));
        }
        for _ in 0..self.opts.exact_area_rounds {
            let req = self.required(&target);
            self.exact_area(&req);
        }
        if self.opts.eliminate {
            let req = self.required(&target);
            self.eliminate(&req);
        }
        debug_assert!(self.targets().iter().zip(&target).all(|(a, t)| a <= t), "面積の回復で深さの目標を破った");
        log::debug!("LUT マップ: クロックごとの最長 {target:?}");
    }

    /// ファンアウトの見積もりを、出力から（選択肢を通らずに）届くノードだけで数え直す。
    fn primary_fanout(&mut self) {
        let mut f = vec![0f32; self.g.nodes.len()];
        let mut seen = vec![false; f.len()];
        let mut stack: Vec<u32> = Vec::new();
        for &l in self.pos {
            f[aig::lit_node(l) as usize] += 1.0;
            stack.push(aig::lit_node(l));
        }
        while let Some(i) = stack.pop() {
            if std::mem::replace(&mut seen[i as usize], true) {
                continue;
            }
            if let Node::And(a, b) = self.g.nodes[i as usize] {
                for l in [a, b] {
                    f[aig::lit_node(l) as usize] += 1.0;
                    stack.push(aig::lit_node(l));
                }
            }
        }
        self.fanout = f;
    }

    /// 選んだ被覆の面積。
    fn area(&self) -> f32 {
        let roots: Vec<u32> = self.pos.iter().map(|&l| aig::lit_node(l)).collect();
        self.ref_leaves(&mut vec![0; self.g.nodes.len()], &roots)
    }

    fn leaf_depth(&self, n: u32) -> u32 {
        self.depth[n as usize]
    }

    fn leaf_af(&self, n: u32) -> f32 {
        self.flow[n as usize]
    }

    /// `lit` を専用の木（段数 `level` の MUX2_LUT、0 なら LUT）で作るときの葉: (ノード, 葉から出力までの遅延)、LUT の数。
    fn tree(&self, lit: Lit, level: usize) -> Option<(Vec<(u32, u32)>, f32)> {
        let n = lit as usize >> 1;
        if level == 0 {
            return Some(match &self.best[n] {
                Some(c) => (c.leaves.iter().map(|&l| (l, D_LUT)).collect(), 1.0),
                // 外部入力・定数はそのまま LUT1 に通す
                None => (vec![(n as u32, D_LUT)], 1.0),
            });
        }
        let m = self.mux[n]?;
        let (mut v, a) = self.tree(m.f, level - 1)?;
        let (w, b) = self.tree(m.t, level - 1)?;
        v.extend(w);
        for x in &mut v {
            x.1 += D_MUX_DATA;
        }
        v.push((m.sel, D_MUX_SEL));
        Some((v, a + b + A_MUX))
    }

    /// 選んだ作り方の葉と遅延。
    fn leaves(&self, i: usize) -> Vec<(u32, u32)> {
        self.tree((i as u32) << 1, self.wide[i].unwrap_or(0)).map(|x| x.0).unwrap_or_default()
    }

    /// カットを列挙して各ノードの最良カットを選ぶ。`req` があれば必要時刻を守りつつ面積優先。
    fn select(&mut self, req: Option<&Vec<u32>>) {
        /// カットの出どころ。
        #[derive(Clone, Copy)]
        enum Src {
            /// 2 つの入力のカットの組
            Merge(u32, u32),
            /// 選択肢のノードのカット（ノード, 反転, 番号）
            Alt(u32, bool, u32),
            /// 前の回に選んだもの
            Best,
        }
        let mut found: Vec<(u128, Leaves, Src)> = Vec::new();
        for o in 0..self.timing.order.len() {
            let i = match self.timing.order[o] {
                Item::Node(i) => i as usize,
                Item::Gate(k) => {
                    self.eval_gate(k as usize);
                    continue;
                }
            };
            let Node::And(a, b) = self.g.nodes[i] else { continue };
            let (na, nb) = (aig::lit_node(a), aig::lit_node(b));
            let (ca, cb) = (aig::lit_compl(a), aig::lit_compl(b));
            // 葉が同じカットは先に見つけたものだけを使うので、葉だけを先に集めて重複を除く
            found.clear();
            let fa = self.with_trivial(na);
            let fb = self.with_trivial(nb);
            for (p, x) in fa.iter().enumerate() {
                for (q, y) in fb.iter().enumerate() {
                    if let Some(leaves) = Leaves::merge(&x.leaves, &y.leaves) {
                        found.push((leaves.key(), leaves, Src::Merge(p as u32, q as u32)));
                    }
                }
            }
            // 選択肢のカット
            for &(m, ph) in &self.alts[i] {
                for (q, x) in self.cuts[m as usize].iter().enumerate() {
                    found.push((x.leaves.key(), x.leaves, Src::Alt(m, ph, q as u32)));
                }
            }
            // 前の回に選んだカットは必ず残す（候補は面積の順に絞るので、落ちると必要時刻を守れるものがなくなることがある）
            if req.is_some() && let Some(b) = &self.best[i] {
                found.push((b.leaves.key(), b.leaves, Src::Best));
            }
            found.sort_by_key(|x| x.0);
            found.dedup_by_key(|x| x.0);
            let not = |c: bool| if c { 0xFFFF } else { 0 };
            let mut cand: Vec<Cut> = Vec::with_capacity(found.len());
            cand.extend(found.iter().map(|&(_, leaves, src)| {
                let depth = || D_LUT + leaves.iter().map(|l| self.leaf_depth(*l)).max().unwrap_or(0);
                let (tt, depth) = match src {
                    Src::Merge(p, q) => {
                        let (x, y) = (&fa[p as usize], &fb[q as usize]);
                        let tx = expand(x.tt, &x.leaves, &leaves) ^ not(ca);
                        let ty = expand(y.tt, &y.leaves, &leaves) ^ not(cb);
                        (tx & ty, depth())
                    }
                    Src::Alt(m, ph, q) => {
                        let x = &self.cuts[m as usize][q as usize];
                        (x.tt ^ not(ph), x.depth)
                    }
                    Src::Best => (self.best[i].as_ref().unwrap().tt, depth()),
                };
                let area_flow = (1.0 + leaves.iter().map(|l| self.leaf_af(*l)).sum::<f32>()) / self.fanout[i].max(1.0);
                Cut { leaves, tt: tt & mask(leaves.len()), depth, area_flow }
            }));
            let limit = req.map(|r| r[i]).unwrap_or(u32::MAX);
            match req {
                None => cand.sort_by(|p, q| {
                    (p.depth, p.leaves.len()).cmp(&(q.depth, q.leaves.len())).then(p.area_flow.total_cmp(&q.area_flow))
                }),
                Some(_) => cand.sort_by(|p, q| {
                    let pv = p.depth > limit;
                    let qv = q.depth > limit;
                    pv.cmp(&qv).then(p.area_flow.total_cmp(&q.area_flow)).then(p.depth.cmp(&q.depth))
                }),
            }
            cand.truncate(self.opts.cuts_per_node);
            self.best[i] = cand.first().cloned();
            self.cuts[i] = cand;
            self.wide[i] = None;
            let Some(c) = &self.best[i] else { continue };
            (self.depth[i], self.flow[i]) = (c.depth, c.area_flow);
            // MUX2_LUT で作る方がよいか
            for level in 1..=4 {
                let Some((leaves, mut luts)) = self.tree((i as u32) << 1, level) else { break };
                let depth = leaves.iter().map(|&(l, d)| self.leaf_depth(l) + d).max().unwrap_or(0);
                // FF の D に入るなら素通しの LUT の分
                if self.to_ff[i] {
                    luts += 1.0;
                }
                let flow = (luts + leaves.iter().map(|&(l, _)| self.leaf_af(l)).sum::<f32>()) / self.fanout[i].max(1.0);
                let cur_pass = self.pass(i, self.wide[i].is_some());
                let better = match req {
                    None => (depth + self.pass(i, true), flow) < (self.depth[i] + cur_pass, self.flow[i]),
                    Some(_) => {
                        (depth + self.pass(i, true) > limit, flow, depth)
                            < (self.depth[i] + cur_pass > limit, self.flow[i], self.depth[i])
                    }
                };
                if better {
                    (self.wide[i], self.depth[i], self.flow[i]) = (Some(level), depth, flow);
                }
            }
        }
    }

    /// 選んだ作り方の面積（LUT の数。MUX2_LUT の木なら下の LUT と MUX、FF の D に入るなら素通しの LUT も）。
    fn choice_cost(&self, i: usize, wide: Option<usize>) -> f32 {
        match wide {
            None => 1.0,
            Some(level) => {
                let luts = self.tree((i as u32) << 1, level).map(|x| x.1).unwrap_or(1.0);
                luts + if self.to_ff[i] { 1.0 } else { 0.0 }
            }
        }
    }

    /// 葉を使う（参照を数える）。参照が 0 から 1 になった AND ノードは、その作り方の面積と葉を再帰的に加える。
    fn ref_leaves(&self, refs: &mut [u32], leaves: &[u32]) -> f32 {
        let mut a = 0.0;
        for &l in leaves {
            let l = l as usize;
            if !matches!(self.g.nodes[l], Node::And(..)) {
                continue;
            }
            refs[l] += 1;
            if refs[l] == 1 {
                a += match (&self.best[l], self.wide[l]) {
                    (Some(c), None) => 1.0 + self.ref_leaves(refs, &c.leaves),
                    _ => {
                        let sub: Vec<u32> = self.leaves(l).into_iter().map(|x| x.0).collect();
                        self.choice_cost(l, self.wide[l]) + self.ref_leaves(refs, &sub)
                    }
                };
            }
        }
        a
    }

    /// [`Self::ref_leaves`] の逆。
    fn deref_leaves(&self, refs: &mut [u32], leaves: &[u32]) -> f32 {
        let mut a = 0.0;
        for &l in leaves {
            let l = l as usize;
            if !matches!(self.g.nodes[l], Node::And(..)) {
                continue;
            }
            refs[l] -= 1;
            if refs[l] == 0 {
                a += match (&self.best[l], self.wide[l]) {
                    (Some(c), None) => 1.0 + self.deref_leaves(refs, &c.leaves),
                    _ => {
                        let sub: Vec<u32> = self.leaves(l).into_iter().map(|x| x.0).collect();
                        self.choice_cost(l, self.wide[l]) + self.deref_leaves(refs, &sub)
                    }
                };
            }
        }
        a
    }

    /// 複数の LUT が使う LUT を消す。exact area はノードごとに選び直すので、葉 n を k 個の根が使っているとき、
    /// 1 つの根だけ n を使わないカットに替えても n は残り、得にならない（局所解）。
    /// ここでは n を使う根をまとめて n を使わないカットに替え、全体の LUT が減るときだけ残す。
    fn eliminate(&mut self, req: &[u32]) {
        const MAX_USERS: usize = 4;
        let n = self.g.nodes.len();
        let mut refs = vec![0u32; n];
        let mut po = vec![false; n];
        for l in self.pos {
            refs[aig::lit_node(*l) as usize] += 1;
            po[aig::lit_node(*l) as usize] = true;
        }
        for i in (0..n).rev() {
            if refs[i] > 0 && matches!(self.g.nodes[i], Node::And(..)) {
                for (l, _) in self.leaves(i) {
                    refs[l as usize] += 1;
                }
            }
        }
        // MUX2_LUT の木は触らない（木の根と、木の中の LUT）
        let mut fixed = vec![false; n];
        for i in 0..n {
            if let Some(level) = self.wide[i] {
                fixed[i] = true;
                let mut stack = vec![((i as u32) << 1, level)];
                while let Some((lit, lv)) = stack.pop() {
                    let k = aig::lit_node(lit) as usize;
                    fixed[k] = true;
                    if lv > 0 && let Some(m) = self.mux[k] {
                        stack.push((m.f, lv - 1));
                        stack.push((m.t, lv - 1));
                    }
                }
            }
        }
        // 葉 → それを使う根（あとで変わるので使うときに確かめる）
        let mut users: Vec<Vec<u32>> = vec![Vec::new(); n];
        for i in 0..n {
            if refs[i] > 0 && self.best[i].is_some() && !fixed[i] && matches!(self.g.nodes[i], Node::And(..)) {
                for (l, _) in self.leaves(i) {
                    users[l as usize].push(i as u32);
                }
            }
        }
        for cand in (0..n).rev() {
            if refs[cand] < 2 || po[cand] || fixed[cand] || !matches!(self.g.nodes[cand], Node::And(..)) {
                continue;
            }
            let us: Vec<u32> = users[cand]
                .iter()
                .copied()
                .filter(|&r| refs[r as usize] > 0 && self.best[r as usize].as_ref().is_some_and(|c| c.leaves.contains(&(cand as u32))))
                .collect();
            if us.len() != refs[cand] as usize || us.len() > MAX_USERS {
                continue;
            }
            let mut delta = 0.0f32;
            let mut undo: Vec<(usize, Cut, u32)> = Vec::new();
            let mut ok = true;
            for &r in &us {
                let r = r as usize;
                let old = self.best[r].clone().unwrap();
                delta -= self.deref_leaves(&mut refs, &old.leaves);
                let mut pick: Option<(f32, u32, usize)> = None;
                for (idx, c) in self.cuts[r].iter().enumerate() {
                    if c.leaves.contains(&(cand as u32)) || c.leaves.contains(&(r as u32)) {
                        continue;
                    }
                    let depth = c.leaves.iter().map(|&l| self.leaf_depth(l) + D_LUT).max().unwrap_or(0);
                    if depth > req[r] {
                        continue;
                    }
                    let a = self.ref_leaves(&mut refs, &c.leaves);
                    self.deref_leaves(&mut refs, &c.leaves);
                    if pick.is_none_or(|(ba, bd, _)| (a, depth) < (ba, bd)) {
                        pick = Some((a, depth, idx));
                    }
                }
                let Some((_, depth, idx)) = pick else {
                    self.ref_leaves(&mut refs, &old.leaves);
                    ok = false;
                    break;
                };
                let c = self.cuts[r][idx].clone();
                delta += self.ref_leaves(&mut refs, &c.leaves);
                undo.push((r, old, self.depth[r]));
                self.best[r] = Some(c);
                self.depth[r] = depth;
            }
            if ok && delta < -0.5 {
                for (r, _, _) in &undo {
                    for (l, _) in self.leaves(*r) {
                        users[l as usize].push(*r as u32);
                    }
                }
                continue;
            }
            for (r, old, depth) in undo.into_iter().rev() {
                let cur = self.best[r].clone().unwrap();
                self.deref_leaves(&mut refs, &cur.leaves);
                self.ref_leaves(&mut refs, &old.leaves);
                self.best[r] = Some(old);
                self.depth[r] = depth;
            }
        }
    }

    /// 厳密な面積での選び直し（exact area）。必要時刻を守る作り方のうち、それを選んだときに新しく要る LUT の数
    /// （そのノードだけが使う部分 = MFFC の大きさ）が最小のものを選ぶ。
    ///
    /// MUX2_LUT の木の中の LUT（木の葉の段のノード）は木を作るノードのカットをそのまま使うので、そのノードの作り方は変えない。
    fn exact_area(&mut self, req: &[u32]) {
        let n = self.g.nodes.len();
        // MUX2_LUT の木の中の LUT になっているノード
        let mut pinned = vec![false; n];
        for i in 0..n {
            if let Some(level) = self.wide[i] {
                let mut stack = vec![((i as u32) << 1, level)];
                while let Some((lit, lv)) = stack.pop() {
                    let k = aig::lit_node(lit) as usize;
                    if lv == 0 {
                        pinned[k] = true;
                    } else if let Some(m) = self.mux[k] {
                        stack.push((m.f, lv - 1));
                        stack.push((m.t, lv - 1));
                    }
                }
            }
        }
        // 今の被覆での参照の数
        let mut refs = vec![0u32; n];
        for l in self.pos {
            refs[aig::lit_node(*l) as usize] += 1;
        }
        for i in (0..n).rev() {
            if refs[i] > 0 && matches!(self.g.nodes[i], Node::And(..)) {
                for (l, _) in self.leaves(i) {
                    refs[l as usize] += 1;
                }
            }
        }
        for o in 0..self.timing.order.len() {
            let i = match self.timing.order[o] {
                Item::Node(i) => i as usize,
                Item::Gate(k) => {
                    self.eval_gate(k as usize);
                    continue;
                }
            };
            if !matches!(self.g.nodes[i], Node::And(..)) || self.best[i].is_none() {
                continue;
            }
            let cur: Vec<(u32, u32)> = self.leaves(i);
            if pinned[i] {
                self.depth[i] = cur.iter().map(|&(l, d)| self.leaf_depth(l) + d).max().unwrap_or(0);
                continue;
            }
            let in_use = refs[i] > 0;
            let cur_l: Vec<u32> = cur.iter().map(|x| x.0).collect();
            if in_use {
                self.deref_leaves(&mut refs, &cur_l);
            }
            // (面積, 深さ, 作り方)
            let mut best: Option<(f32, u32, Option<usize>, usize)> = None;
            let mut ls: Vec<u32> = Vec::new();
            let mut consider = |this: &Self, refs: &mut Vec<u32>, leaves: &[(u32, u32)], cost: f32, wide: Option<usize>, idx: usize| {
                let depth = leaves.iter().map(|&(l, d)| this.leaf_depth(l) + d).max().unwrap_or(0);
                if depth + this.pass(i, wide.is_some()) > req[i] {
                    return;
                }
                ls.clear();
                ls.extend(leaves.iter().map(|x| x.0));
                let a = cost + this.ref_leaves(refs, &ls);
                this.deref_leaves(refs, &ls);
                if best.is_none_or(|(ba, bd, ..)| (a, depth) < (ba, bd)) {
                    best = Some((a, depth, wide, idx));
                }
            };
            for (idx, c) in self.cuts[i].iter().enumerate() {
                let l = c.leaves.v.map(|l| (l, D_LUT));
                consider(self, &mut refs, &l[..c.leaves.len()], 1.0, None, idx);
            }
            for level in 1..=4 {
                let Some((leaves, _)) = self.tree((i as u32) << 1, level) else { break };
                consider(self, &mut refs, &leaves, self.choice_cost(i, Some(level)), Some(level), 0);
            }
            if let Some((_, depth, wide, idx)) = best {
                if wide.is_none() {
                    self.best[i] = Some(self.cuts[i][idx].clone());
                }
                self.wide[i] = wide;
                self.depth[i] = depth;
            } else {
                self.depth[i] = cur.iter().map(|&(l, d)| self.leaf_depth(l) + d).max().unwrap_or(0);
            }
            if in_use {
                let new_l: Vec<u32> = self.leaves(i).into_iter().map(|x| x.0).collect();
                self.ref_leaves(&mut refs, &new_l);
            }
        }
    }

    /// ノードのカット集合に自明カット（そのノード自身を葉とする）を加えたもの。
    fn with_trivial(&self, n: u32) -> Vec<Cut> {
        let mut v = Vec::with_capacity(self.cuts[n as usize].len() + 1);
        v.push(Cut { leaves: Leaves { v: [n, 0, 0, 0], n: 1 }, tt: VAR_TT[0], depth: 0, area_flow: 0.0 });
        if matches!(self.g.nodes[n as usize], Node::And(..)) {
            v.extend(self.cuts[n as usize].iter().cloned());
        }
        v
    }

    /// Gate の出力の到着時刻を、今の深さから計算する。
    fn eval_gate(&mut self, k: usize) {
        let gt = &self.timing.gates[k];
        let at = gt.ins.iter().fold(gt.base, |m, &(i, d)| {
            m.max(d + match i {
                GateIn::Node(n) => self.depth[n as usize],
                GateIn::Gate(s) => self.gate_at[s as usize],
            })
        });
        self.gate_at[k] = at;
        if let Some((n, extra)) = gt.pi {
            self.depth[n as usize] = at + extra;
        }
    }

    /// FF の D に入るノードを MUX2_LUT で作るときに通る、素通しの LUT の遅延。
    fn pass(&self, i: usize, wide: bool) -> u32 {
        if wide && self.to_ff[i] { D_LUT } else { 0 }
    }

    /// クロックごとの、いちばん遅い終点の到着時刻。
    fn targets(&self) -> Vec<u32> {
        let mut t = vec![0; self.timing.clocks];
        for &(n, c, d) in &self.timing.ends {
            let n = n as usize;
            t[c] = t[c].max(self.depth[n] + self.pass(n, self.wide[n].is_some()) + d);
        }
        t
    }

    /// 現在の被覆での必要時刻（どの終点も、クロックごとの `target` に間に合う）。
    /// FF の D に入るノードを MUX2_LUT で作るなら、素通しの LUT の分も含めてこの時刻に間に合わせる（[`Self::pass`]）。
    fn required(&self, target: &[u32]) -> Vec<u32> {
        let n = self.g.nodes.len();
        let sub = |r: u32, d: u32| if r == u32::MAX { r } else { r.saturating_sub(d) };
        let mut req = vec![u32::MAX; n];
        let mut gate_req = vec![u32::MAX; self.timing.gates.len()];
        for &(i, c, d) in &self.timing.ends {
            let r = &mut req[i as usize];
            *r = (*r).min(sub(target[c], d));
        }
        let mut used = vec![false; n];
        for l in self.pos {
            used[aig::lit_node(*l) as usize] = true;
        }
        for &it in self.timing.order.iter().rev() {
            let i = match it {
                Item::Node(i) => i as usize,
                Item::Gate(k) => {
                    let gt = &self.timing.gates[k as usize];
                    let mut r = gate_req[k as usize];
                    if let Some((n, extra)) = gt.pi {
                        r = r.min(sub(req[n as usize], extra));
                    }
                    for &(i, d) in &gt.ins {
                        let q = match i {
                            GateIn::Node(n) => &mut req[n as usize],
                            GateIn::Gate(s) => &mut gate_req[s as usize],
                        };
                        *q = (*q).min(sub(r, d));
                    }
                    continue;
                }
            };
            if !used[i] {
                continue;
            }
            if self.best[i].is_some() {
                let at = sub(req[i], self.pass(i, self.wide[i].is_some()));
                for (leaf, d) in self.leaves(i) {
                    let r = sub(at, d);
                    let lr = &mut req[leaf as usize];
                    *lr = (*lr).min(r);
                    used[leaf as usize] = true;
                }
                // MUX2_LUT の木の中の LUT にも必要時刻を付ける（付けないと、選び直しで深いカットに変わる）
                if let Some(level) = self.wide[i] {
                    let mut stack = vec![((i as u32) << 1, level, at)];
                    while let Some((lit, lv, r)) = stack.pop() {
                        let k = aig::lit_node(lit) as usize;
                        req[k] = req[k].min(r);
                        if lv > 0 && let Some(m) = self.mux[k] {
                            stack.push((m.f, lv - 1, sub(r, D_MUX_DATA)));
                            stack.push((m.t, lv - 1, sub(r, D_MUX_DATA)));
                        }
                    }
                }
            }
        }
        req
    }
}

fn mask(k: usize) -> u16 {
    if k >= 4 { 0xFFFF } else { ((1u32 << (1 << k)) - 1) as u16 }
}

/// `from` の葉で表された真理値表（下位 2^葉 ビット）を、上位集合 `to` の葉での真理値表に直す。
fn expand(tt: u16, from: &[u32], to: &[u32]) -> u16 {
    let tt = (from.len()..K).fold(tt & mask(from.len()), |t, j| t | t << (1 << j));
    crate::rewrite::expand(tt, from, to)
}

struct Emitter<'a> {
    d: &'a mut Design,
    g: &'a Aig,
    mapping: &'a Mapping,
    pos: HashMap<u32, Net>,
    neg: HashMap<u32, Net>,
    /// 外部出力が反転でしか使わない AND ノード。LUT は反転した形だけ作り、葉として使う LUT は真理値表で反転を吸収する
    /// （両方の形を作ると同じ LUT が 2 つになる）。
    neg_only: HashSet<u32>,
}

impl Emitter<'_> {
    fn lit_net(&mut self, l: Lit) -> Net {
        let n = aig::lit_node(l);
        let c = aig::lit_compl(l);
        match self.g.nodes[n as usize] {
            Node::Const0 => Net::from_bool(c),
            Node::Pi(i) => {
                let net = self.g.pis[i as usize];
                if !c {
                    return net;
                }
                if let Some(x) = self.neg.get(&n) {
                    return *x;
                }
                let x = add_lut(self.d, 0b01, &[net]);
                self.neg.insert(n, x);
                x
            }
            Node::And(..) => self.build(n, c),
        }
    }

    /// ノードの出力（`neg` なら反転した形）の LUT。葉は先に作る（反復版）。
    fn build(&mut self, root: u32, neg: bool) -> Net {
        let mut stack = vec![(root, neg, false)];
        while let Some((n, ng, ready)) = stack.pop() {
            if (if ng { &self.neg } else { &self.pos }).contains_key(&n) {
                continue;
            }
            if ready {
                let x = self.node_lut(n, ng);
                (if ng { &mut self.neg } else { &mut self.pos }).insert(n, x);
                continue;
            }
            stack.push((n, ng, true));
            let mut leaves = Vec::new();
            self.tree_leaves(n << 1, self.mapping.wide[n as usize].unwrap_or(0), &mut leaves);
            for (l, sel) in leaves {
                if matches!(self.g.nodes[l as usize], Node::And(..)) {
                    let lneg = !sel && self.neg_only.contains(&l);
                    if !(if lneg { &self.neg } else { &self.pos }).contains_key(&l) {
                        stack.push((l, lneg, false));
                    }
                }
            }
        }
        if neg { self.neg[&root] } else { self.pos[&root] }
    }

    fn leaf_net(&mut self, l: u32) -> Net {
        match self.g.nodes[l as usize] {
            Node::Const0 => Net::Zero,
            Node::Pi(i) => self.g.pis[i as usize],
            Node::And(..) => self.build(l, false),
        }
    }

    /// 木の葉（, MUX2_LUT の選択か）。
    fn tree_leaves(&self, lit: Lit, level: usize, out: &mut Vec<(u32, bool)>) {
        let n = aig::lit_node(lit);
        if level == 0 {
            match &self.mapping.best[n as usize] {
                Some(c) => out.extend(c.leaves.iter().map(|&l| (l, false))),
                None => out.push((n, false)),
            }
            return;
        }
        let m = self.mapping.mux[n as usize].unwrap();
        self.tree_leaves(m.f, level - 1, out);
        self.tree_leaves(m.t, level - 1, out);
        out.push((m.sel, true));
    }

    /// `lit` を専用の LUT（level = 0）または MUX2_LUT の木で作る。
    fn tree_net(&mut self, lit: Lit, level: usize) -> Net {
        let n = aig::lit_node(lit);
        let c = aig::lit_compl(lit);
        if level == 0 {
            return match self.g.nodes[n as usize] {
                Node::And(..) => self.cut_lut(n, c),
                Node::Const0 => add_lut(self.d, if c { 0b11 } else { 0b00 }, &[Net::Zero]),
                Node::Pi(i) => add_lut(self.d, if c { 0b01 } else { 0b10 }, &[self.g.pis[i as usize]]),
            };
        }
        // ノード = NOT(sel ? t : f) なので、正論理なら下を反転する
        let m = self.mapping.mux[n as usize].unwrap();
        let inv = if c { 0 } else { 1 };
        let i0 = self.tree_net(m.f ^ inv, level - 1);
        let i1 = self.tree_net(m.t ^ inv, level - 1);
        let s = self.leaf_net(m.sel);
        let prim = format!("MUX2_LUT{}", level + 4);
        crate::prim::add1(self.d, &prim, BTreeMap::new(), vec![("I0", i0), ("I1", i1), ("S0", s)], "O")
    }

    fn node_lut(&mut self, n: u32, invert: bool) -> Net {
        self.tree_net(n << 1 | invert as u32, self.mapping.wide[n as usize].unwrap_or(0))
    }

    fn cut_lut(&mut self, n: u32, invert: bool) -> Net {
        let cut = self.mapping.best[n as usize].clone().unwrap();
        let k = cut.leaves.len();
        let mut tt = cut.tt as u64 & ((1u64 << (1 << k)) - 1);
        let mut ins: Vec<Net> = Vec::with_capacity(k);
        for (i, &l) in cut.leaves.iter().enumerate() {
            if matches!(self.g.nodes[l as usize], Node::And(..)) && self.neg_only.contains(&l) {
                // 葉を反転した形で受ける: 変数 i を反転した真理値表
                ins.push(self.build(l, true));
                tt = (0..1u64 << k).filter(|m| tt >> (m ^ (1 << i)) & 1 == 1).fold(0, |a, m| a | 1 << m);
            } else {
                ins.push(self.leaf_net(l));
            }
        }
        if invert {
            tt ^= (1u64 << (1 << k)) - 1;
        }
        add_lut(self.d, tt, &ins)
    }
}

/// Gowin の LUTk（k = 入力数）を作る。INIT は 2^k ビット。
fn add_lut(d: &mut Design, tt: u64, ins: &[Net]) -> Net {
    let k = ins.len();
    let mut params = BTreeMap::new();
    params.insert("INIT".to_string(), Param::Bits((0..(1usize << k)).map(|i| (tt >> i) & 1 == 1).collect()));
    let names = ["I0", "I1", "I2", "I3"];
    let inputs = ins.iter().enumerate().map(|(i, n)| (names[i].to_string(), Value::from(*n))).collect();
    d.add_value(CellKind::Target { prim: format!("LUT{k}"), params, inputs, outputs: vec![("F".into(), 1)] }).bit(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `set_false_path -from` の FF から出る経路は、見積もりの最長に入らない
    #[test]
    fn false_path_from_is_not_timed() {
        let mut d = Design::new("t");
        let clk = d.add_input("clk", 1);
        let a = d.add_input("a", 16);
        let dff = |d: &mut Design, x: Net| {
            let inputs = vec![("D".to_string(), Value::from(x)), ("CLK".into(), clk.clone())];
            d.add_value(CellKind::Target { prim: "DFF".into(), params: BTreeMap::new(), inputs, outputs: vec![("Q".into(), 1)] }).bit(0)
        };
        // 16 ビットの FF f の XOR（LUT 2 段）を g に、入力の a[0] & a[1]（LUT 1 段）を h に
        let f: Vec<Net> = (0..16).map(|i| dff(&mut d, a.bit(i))).collect();
        d.names.insert("f".into(), Value::new(f.clone()));
        let x = d.add_value(CellKind::ReduceXor(Value::new(f))).bit(0);
        let g = dff(&mut d, x);
        let y = d.add_value(CellKind::And(Value::from(a.bit(0)), Value::from(a.bit(1)))).bit(0);
        let h = dff(&mut d, y);
        d.add_output("g", Value::from(g));
        d.add_output("h", Value::from(h));
        let worst = |false_from: Vec<(String, Option<usize>)>| {
            let mut opts = SynthOptions { false_path_from: false_from, ..Default::default() };
            opts.clock_periods.insert("clk".into(), 10_000);
            let p = prepare(&d, &opts, false).expect("LUT にする論理がある");
            p.map(&d, &opts, &QUICK).est.worst
        };
        let (all, cut) = (worst(Vec::new()), worst(vec![("f".into(), None)]));
        assert!(cut < all, "見ない FF からの経路が最長に入っている: {cut} / {all}");
        assert!(cut > 0, "入力からの経路まで見なくなった");
    }
}
