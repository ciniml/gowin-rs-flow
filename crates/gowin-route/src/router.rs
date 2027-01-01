//! PathFinder（混雑の交渉による配線）。
//!
//! 各ネットを A* で配線し、ノードの使用数が容量（1）を超えたら、超えたノードの費用（現在の混雑 × 係数 + 履歴）を
//! 上げて、混雑したネットだけを引き剥がして配線し直す。これを混雑がなくなるまで繰り返す。

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

use anyhow::{Result, bail};
use gowin_chipdb::arch::{Arch, NodeId, PipId, PipKind};

/// 配線するネット。
#[derive(Clone, Debug)]
pub struct RouteNet {
    pub name: String,
    /// 出発点（定数ネットでは全タイルの VCC/VSS）。
    pub sources: Vec<NodeId>,
    pub sinks: Vec<NodeId>,
    /// クロックのネット（FF の CLK につながる）。グローバル網（SPINE）を使えるのはクロックだけ。
    pub is_clock: bool,
    /// このネットに使わせない PIP（IO ロジックの FCLK を、決めた HCLK 以外から取らないようにするなど）。
    pub forbid: Vec<PipId>,
    /// 長配線（LW）に載せるネットの、入口と固定の PIP（[`crate::lw`]）。
    pub lw: Option<LwPlan>,
}

/// LW に載せるネットの配線の決め方: 出発点から入口の CLK2 まで一般配線で行き、中心とスパインの PIP（`fixed`）を足し、
/// 終点へはスパインから区間・LB を通って逆向きに探す。
#[derive(Clone, Debug)]
pub struct LwPlan {
    pub entry: NodeId,
    pub fixed: Vec<PipId>,
}

#[derive(Clone, Debug, Default)]
pub struct NetRoute {
    /// 実際に使った出発点。
    pub used_sources: Vec<NodeId>,
    /// 使った PIP（親が先に来る順）。
    pub pips: Vec<PipId>,
}

/// 並行して行う配線の競争。探索の量（取り出したノードの数）が、いちばん少なく済んだものの [`RACE_FACTOR`] 倍を超えたら打ち切る。
///
/// 時間でなく量で決めるので、実行の順番や計算機の混み具合によらず、残るシードは毎回同じ: 途中で打ち切ったものは、
/// そのときの最少（最後の最少以上）の倍率を超えているので、最後まで配線しても [`Runner::lost`] になる。
#[derive(Debug)]
pub struct Race {
    /// 配線し終えたものの、探索の量の最少。
    best: AtomicU64,
}

/// [`Race`] に加わる 1 つの配線。
#[derive(Debug)]
pub struct Runner {
    race: Arc<Race>,
    pops: AtomicU64,
}

/// 打ち切る倍率。
const RACE_FACTOR: f64 = 1.5;
/// この量までは打ち切らない（1 秒ほどで終わる配線は、打ち切っても速くならない）。
const RACE_MIN: u64 = 6_000_000;

impl Race {
    #[allow(clippy::new_without_default)]
    pub fn new() -> Arc<Race> {
        Arc::new(Race { best: AtomicU64::new(u64::MAX) })
    }

    pub fn enter(self: &Arc<Race>) -> Arc<Runner> {
        Arc::new(Runner { race: self.clone(), pops: AtomicU64::new(0) })
    }

    fn limit(&self) -> u64 {
        match self.best.load(Relaxed) {
            u64::MAX => u64::MAX,
            b => ((b as f64 * RACE_FACTOR) as u64).max(RACE_MIN),
        }
    }
}

impl Runner {
    /// これまでの探索の量を記録し、打ち切るべきかを返す。
    fn over(&self, pops: u64) -> bool {
        self.pops.store(pops, Relaxed);
        self.lost()
    }

    /// 配線し終えた。
    fn finish(&self, pops: u64) {
        self.pops.store(pops, Relaxed);
        self.race.best.fetch_min(pops, Relaxed);
    }

    /// 探索の量。
    pub fn pops(&self) -> u64 {
        self.pops.load(Relaxed)
    }

    /// 打ち切りの対象か（ほかの配線がすべて終わってから見れば、結果は実行の順番によらない）。
    pub fn lost(&self) -> bool {
        self.pops() > self.race.limit()
    }
}

/// ほかのシードより探索が大きく膨らんだので打ち切った。
#[derive(Debug)]
pub struct Outrun;

impl std::fmt::Display for Outrun {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "配線の混雑の解消に、ほかのシードの {RACE_FACTOR} 倍を超える探索が要る")
    }
}

impl std::error::Error for Outrun {}

/// 混雑が解消せず、配線しきれなかった（配置をやり直せば通ることがある）。
#[derive(Debug)]
pub struct Congested {
    pub iters: usize,
    pub over: usize,
}

impl std::fmt::Display for Congested {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "配線の混雑が解消しなかった（{} 回の反復のあと、取り合っているノードが {} 個）", self.iters, self.over)
    }
}

impl std::error::Error for Congested {}

/// 混雑がほとんど減らなくなったか: この回数の反復で 1 割も減っていない（残りがわずかなら、そのまま続ける）。
const STALL_ITERS: usize = 4;
/// 混雑がこれより少なければ、一時的に減らなくなっても解けることが多いので、長く待つ。
const STALL_FEW: usize = 2000;
const STALL_FEW_ITERS: usize = 12;
const STALL_MIN: usize = 200;

fn stalled(history: &[usize]) -> bool {
    let Some(&over) = history.last() else { return false };
    let n = history.len();
    let iters = if over > STALL_FEW { STALL_ITERS } else { STALL_FEW_ITERS };
    n > 2 * iters && over > STALL_MIN && over * 10 > history[n - 1 - iters] * 9
}

#[derive(Clone, Debug)]
pub struct RouterOptions {
    pub max_iters: usize,
    /// 1 回目の混雑の係数と、反復ごとの倍率。
    pub pres_fac: f32,
    pub pres_mult: f32,
    pub hist_fac: f32,
    /// 混雑の係数の上限。上げ続けると、1 か所を避けるために全体を探すようになる（1 本で十数万ノード）。上限があれば残りわずかの
    /// 反復はごく軽いので、`max_iters` を多くして、履歴（`hist_fac`）で解く。
    pub pres_max: f32,
    /// 配線し直したネットがこの割合（1/1000）になるごとに、重要度を計算し直す。
    pub crit_every: usize,
    /// A* の見積もり（タイル 1 個あたりの費用）。
    pub astar_fac: f32,
    /// 遅延を重視する度合いの上限（重要度 1 の終点の重み）。
    pub max_crit: f32,
    /// 重要なネットを、混雑していなくても配線し直す回数（2 回目の反復から）。
    pub refine_iters: usize,
    /// 反復ごとの経過を表示しない（いくつかの配置を並行して配線するとき）。
    pub quiet: bool,
    /// シードを変えて並行して配線しているときの、打ち切りの判断に使う記録。
    pub runner: Option<Arc<Runner>>,
}

/// ノードから出る PIP（探索でこの順に読むので、要るものを並べておく）。
#[derive(Clone, Copy)]
struct Edge {
    to: NodeId,
    pip: PipId,
    /// 遅延（DELAY_UNIT 単位）。
    delay: f32,
    /// 使える相手（[`usable`]）。
    usable: u8,
}

/// 配線の探索に使う、デバイスだけで決まる表。作るのに時間がかかるので、シードを変えた配線で共有する。
pub struct RouteModel {
    start: Vec<u32>,
    edges: Vec<Edge>,
    /// PIP の遅延（DELAY_UNIT 単位）。
    delay: Vec<f32>,
    /// PIP を使える相手（[`usable`]）。
    usable: Vec<u8>,
}

impl RouteModel {
    /// `pip_delay`: PIP の遅延（ps。負荷 1 本分のファンアウト遅延を含む）。なければどの PIP も 1 とする。
    pub fn new(arch: &Arch, pip_delay: Option<&[f32]>) -> Self {
        let delay: Vec<f32> = match pip_delay {
            Some(d) => d.iter().map(|x| x / DELAY_UNIT).collect(),
            None => vec![1.0; arch.pips.len()],
        };
        let usable = arch.par_pips(|p| pip_usable(arch, p));
        let mut start = vec![0];
        let mut edges = Vec::with_capacity(arch.pips.len());
        for n in 0..arch.num_nodes() as NodeId {
            for &p in arch.downhill(n) {
                let usable = usable[p as usize];
                if usable != 0 {
                    edges.push(Edge { to: arch.pips[p as usize].to, pip: p, delay: delay[p as usize], usable });
                }
            }
            start.push(edges.len() as u32);
        }
        let ends: Vec<bool> = start.windows(2).map(|w| w[0] == w[1]).collect();
        for e in &mut edges {
            if ends[e.to as usize] {
                e.usable |= usable::DEAD_END;
            }
        }
        let last: Vec<bool> = start
            .windows(2)
            .map(|w| w[0] != w[1] && edges[w[0] as usize..w[1] as usize].iter().all(|e| e.usable & usable::DEAD_END != 0))
            .collect();
        for e in &mut edges {
            if last[e.to as usize] {
                e.usable |= usable::LAST;
            }
        }
        RouteModel { start, edges, delay, usable }
    }
}

/// 探索のときのノードの情報。1 つのノードを見るときにまとめて読む。
#[derive(Clone, Copy)]
struct NodeState {
    cost: f32,
    prev: PipId,
    /// `cost`・`prev` がどの探索のものか。
    stamp: u32,
    /// 他のネットが通ってはいけないノード（各ネットの出発点・終点）。値 = ネット番号 + 1。
    owner: u32,
    hist: f32,
    occ: u16,
    x: u16,
    y: u16,
    /// グローバルクロック網のワイヤ（[`is_global_wire`]）。
    global: bool,
    /// グローバル網の線の入口（GW5A の `PCLK<n>A`）。
    entry: bool,
}

/// グローバル網の線の入口（`PCLK<n>A`）に、木の外から入る費用。線は 8 本しかなく、クロックが 2 本目の線に入ると
/// ほかのクロックが一般配線になる（SLogic32U3 で pclk が PCLK3 と PCLK5 を使い、ref_clk が一般配線で 4.8 ns 遅れた）。
/// 混雑の履歴の費用よりずっと大きくし、いまの線の空いた幹を使わせる
const GLOBAL_ENTRY: f32 = 1000.0;

/// 他のネットが使っているグローバル網のノードに入る費用の倍率。クロックのネットは終点が多く、1 本の幹を取り合うと
/// 枝の全部が重なる（SLogic32U3 で pclk と uclk が SPINE4 の 271 ノードで重なり、丸ごと引き直すたびに同じ幹を選んだ）。
/// 最初の終点までの探索で空いた幹を選ぶように、はじめから重くする
const GLOBAL_SHARE: f32 = 100.0;

/// 終点がこれ以下のクロックのネットは、グローバル網の取り合いが続けば、CLK まで一般配線でも行けるようにする。
/// 左右の半分の幹は 8 本（PCLK0〜7。上下の SPINE で共有）しかなく、GW5AT-60B の SLogic32U3 では小さなクロック
/// （PLL の入力だけ、FF 数十個）までグローバル網に載せると足りなくなった（ベンダーはそうしたクロックを LW に載せる）
const SMALL_CLOCK_SINKS: usize = 64;

/// 費用 1 に相当する遅延（ps）。PIP 1 本の平均的な遅延。
/// L2HCLK の入口の PIP（[`usable::L2H`]）に入る費用（ノードの数で）。
const L2HCLK_COST: f32 = 40.0;
fn extra_cost(u: u8) -> f32 {
    if u & usable::L2H != 0 { L2HCLK_COST } else { 0.0 }
}
const DELAY_UNIT: f32 = 400.0;

impl Default for RouterOptions {
    fn default() -> Self {
        RouterOptions { max_iters: 200, pres_fac: 0.5, pres_mult: 1.3, hist_fac: 1.0, pres_max: 8.0, crit_every: 20, astar_fac: 0.6, max_crit: 0.98, refine_iters: 3, quiet: false, runner: None }
    }
}

/// グローバル網の中心（SPINE）に触れる PIP。nextpnr と同じく、クロック以外のネットには使わせない。
pub fn is_global_pip(arch: &Arch, p: PipId) -> bool {
    let p = &arch.pips[p as usize];
    let g = |s: &str| s.strip_prefix("SPINE").is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()));
    g(arch.strs.name(p.src)) || g(arch.strs.name(p.dest))
}

/// この PIP を配線に使ってよいか（LW の網の PIP は [`lw_pip`] で LW のネットだけに使わせる）。
/// HCLK のうち、バンクをまたぐもの（HCLK_BANK_OUT・HCLK_TO_IHCLK）はビットストリームが未対応なので使わない。
/// ただし HCLK_TO_IHCLK が別の HCLK の HCLK_FROM_IHCLK と同じノードなら使う（GW5AT-60B の HCLK の間の橋。本ツールの補助データ）
pub fn pip_allowed(arch: &Arch, p: PipId) -> bool {
    let pp = &arch.pips[p as usize];
    let d = arch.strs.name(pp.dest);
    let bridge = || arch.downhill(pp.to).iter().any(|&q| arch.strs.name(arch.pips[q as usize].src).starts_with("HCLK_FROM_IHCLK"));
    if pp.kind == PipKind::Hclk && (d.starts_with("HCLK_BANK_OUT") || (d.starts_with("HCLK_TO_IHCLK") && !bridge())) {
        return false;
    }
    lw_pip(arch, p) != LwPip::Never
}

/// 長配線（LW）の網の PIP の種類。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LwPip {
    /// LW の網と関係ない。
    No,
    /// LW のネットだけが使う（中心のコード → トラック、トラック → スパイン、タップ → 区間の上の端、区間 → LBO、LB → 先）。
    Only,
    /// 使わない（区間の下の端・区間どうし・タップの局所の入口・54 行のスパインなど。切り離しや向きが分かっていない）。
    Never,
    /// LW のネットの計画（[`crate::lw`]）で決めたときだけ使う（GW5AT-60B の中心でトラックを選ぶ PIP。探索で使うと、
    /// 入口のコードからほかのトラックにも入ってしまう）。
    Fixed,
}

/// LW の入口（CLK2 など）に入る PIP か（LW の網から入口に戻ると、網をもう一度通る）。
fn is_lw_entry(arch: &Arch, p: PipId) -> bool {
    let pp = &arch.pips[p as usize];
    let d = arch.strs.name(pp.dest);
    arch.lw
        .as_ref()
        .is_some_and(|l| l.entries.iter().zip(&l.entry_wires).any(|(e, w)| (e.0, e.1) == (pp.x as usize, pp.y as usize) && w == d))
}

/// GW5AT-60B の LW の網の PIP（[`lw_pip`] の続き）。網と関係なければ None。
fn lw_pip_g5(arch: &Arch, p: PipId, desc: &gowin_chipdb::lw::LwDesc, g: &gowin_chipdb::lw::Gw5aLw) -> Option<LwPip> {
    use gowin_chipdb::lw::Gw5aLw;
    let pp = &arch.pips[p as usize];
    let (s, d) = (arch.strs.name(pp.src), arch.strs.name(pp.dest));
    let only = |b: bool| Some(if b { LwPip::Only } else { LwPip::Never });
    if (pp.x as usize, pp.y as usize) == g.mux {
        // 入口のコード → トラック。コードからグローバルクロックの PCLK などへは使わない（これまでどおり、コードに出元はないものとする）
        if desc.entries.iter().any(|e| e.2 == s) {
            return Some(if Gw5aLw::track_of(d).is_some() { LwPip::Fixed } else { LwPip::Never });
        }
        if Gw5aLw::track_of(d).is_some() || Gw5aLw::track_of(s).is_some() {
            return Some(LwPip::Never);
        }
    }
    if s.starts_with("SPCLK") {
        let ok = match s {
            "SPCLK_0" => matches!(d, "LT00" | "LT20"),
            "SPCLK_1" => matches!(d, "LT10" | "LT30"),
            _ => false,
        };
        return only(ok && arch.lw_top_end.contains(&(pp.x, pp.y, pp.dest)));
    }
    if !(s.starts_with("LT") || s.starts_with("LB") || d.starts_with("LT") || d.starts_with("LB")) {
        return None;
    }
    if d.starts_with("LBO") {
        return only(s.starts_with("LT"));
    }
    only(s.starts_with("LB") && !s.starts_with("LBO") && !is_lw_entry(arch, p))
}

fn is_lw_center_code(s: &str) -> bool {
    s.strip_prefix("UNK").and_then(|n| n.parse::<u32>().ok()).is_some_and(|n| (154..=169).contains(&n))
}

pub fn lw_pip(arch: &Arch, p: PipId) -> LwPip {
    if let Some(desc) = arch.lw.as_ref()
        && let Some(g) = desc.g5.as_ref()
    {
        return lw_pip_g5(arch, p, desc, g).unwrap_or(LwPip::No);
    }
    let pp = &arch.pips[p as usize];
    let (s, d) = (arch.strs.name(pp.src), arch.strs.name(pp.dest));
    let lw = |w: &str| w.starts_with("LT") || w.starts_with("LB") || w.starts_with("SS") || w.starts_with("LW");
    let spine_dest = |w: &str| {
        w.starts_with("LWSPINE") || w.strip_prefix("UNK").and_then(|n| n.parse::<u32>().ok()).is_some_and(|n| (1049..=1120).contains(&n))
    };
    if !(lw(s) || lw(d) || (spine_dest(d) && (s.starts_with("LWT") || s.starts_with("LWB")))) {
        return LwPip::No;
    }
    let Some(desc) = arch.lw.as_ref() else { return LwPip::Never };
    let only = if d.starts_with("LWT") || d.starts_with("LWB") {
        is_lw_center_code(s)
    } else if s.starts_with("LWT") || s.starts_with("LWB") {
        desc.spines.iter().any(|sp| (sp.x, sp.y) == (pp.x as usize, pp.y as usize) && sp.dest == d && sp.src == s)
    } else if d.starts_with("LT") {
        // タップ → 区間の上の端
        let low = matches!(d, "LT00" | "LT02");
        (s == if low { "SS00" } else { "SS40" }) && arch.lw_top_end.contains(&(pp.x, pp.y, pp.dest))
    } else if d.starts_with("LBO") {
        s.starts_with("LT")
    } else {
        s.starts_with("LB") && !s.starts_with("LBO") && !is_lw_entry(arch, p)
    };
    if only { LwPip::Only } else { LwPip::Never }
}

/// `GB00` のような「接頭辞 + 数字」の名前か。
fn is_num(name: &str, prefix: &str) -> bool {
    name.strip_prefix(prefix).is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

/// グローバルクロック網のワイヤ（SPINE → GT → GBO → GB）。
fn is_global_wire(name: &str) -> bool {
    ["SPINE", "GT", "GBO", "GB"].iter().any(|p| is_num(name, p))
}

fn is_clk_pin(name: &str) -> bool {
    ["CLK0", "CLK1", "CLK2"].contains(&name)
}

/// HCLK を通って届く終点（IO ロジックの FCLK、CLKDIV の HCLKIN）。
fn is_hclk_sink(name: &str) -> bool {
    // HCLK_BUF_BO は CLKDIV2 の HCLKIN（GW5AT-60B）
    name == "FCLKA" || name == "FCLKB" || (name.starts_with("CLKDIV") && name.ends_with("_HCLKIN")) || name.starts_with("HCLK_BUF_BO")
}

/// PIP を使える相手（ビットの組）。
mod usable {
    /// クロック以外のネット。
    pub const DATA: u8 = 1;
    /// クロックのネットの、CLK の終点まで（専用網だけで CLK に入る）。
    pub const CLOCK: u8 = 2;
    /// 専用網で届かなかったクロックの終点まで。
    pub const ANY: u8 = 4;
    /// 長配線（LW）に載せたネットの、スパインから終点まで（LW の網と、X0 などから先）。
    pub const LW: u8 = 8;
    /// ロジック（LUT・FF の出力）で作ったクロックの、一般配線から HCLK の入口の LSR2 へ（L2HCLK の 4 本目。
    /// ベンダーは X07 → LSR2 で入る）。PLL などのクロックは使わない（GB から CLK0〜2 で入る）。
    pub const FABCLK: u8 = 16;
    /// 相手ではなく印: ロジックから HCLK への入口（L2HCLK。CLK0〜2・LSR2）。専用の経路（GCLK のピンから・HCLK の間の
    /// 橋）があればそちらを使うように重くする（ベンダーと同じ。入口はグローバル網を通るので遅く、ずれも大きい）
    pub const L2H: u8 = 32;
    /// 相手ではなく印: 行き先から出る PIP がない（LUT の入力ピンなど）。終点でなければ入っても無駄。
    pub const DEAD_END: u8 = 128;
    /// 同じく、行き先から出る PIP の先が行き止まりだけ。そのどれかが終点でなければ入っても無駄。
    pub const LAST: u8 = 64;
}

fn pip_usable(arch: &Arch, p: PipId) -> u8 {
    if !pip_allowed(arch, p) {
        return 0;
    }
    match lw_pip(arch, p) {
        LwPip::Only => return usable::LW,
        LwPip::Fixed => return 0,
        _ => {}
    }
    // HCLK（IO ロジックの FCLK、CLKDIV の入出力）はクロックのネットだけ
    if arch.pips[p as usize].kind == PipKind::Hclk {
        return usable::CLOCK | usable::ANY;
    }
    let pp = &arch.pips[p as usize];
    let (s, d) = (arch.strs.name(pp.src), arch.strs.name(pp.dest));
    let mut u = usable::ANY;
    if !is_global_pip(arch, p) {
        u |= usable::DATA;
    }
    // グローバル網からは網の中か CLK へだけ、CLK へは GB からだけ。DCS は使わない。
    // 専用ピン以外のクロックは、一般配線からゲート（SPINE につながる、端のタイルの CLK など）を通って網に入る
    let dcs = s == "CLKOUT" || d == "CLKOUT";
    let gate = !is_global_wire(d) && arch.downhill(pp.to).iter().any(|&q| arch.pips[q as usize].kind == PipKind::Clock);
    // HCLK の入口（ロジックから HCLK へのワイヤ。CLK0〜2・LSR2 と同じノード）も、CLK と同じく GB からだけ
    // （PLL の一般配線向けの出力から一般配線を通って LSR2 に入ると、810 MHz の FCLK が一般配線を走る）
    let hclk_entry = arch.downhill(pp.to).iter().any(|&q| arch.pips[q as usize].kind == PipKind::Hclk);
    let ok = if gate {
        !is_global_wire(s)
    } else if is_clk_pin(d) || hclk_entry {
        is_num(s, "GB")
    } else {
        !is_global_wire(s) || is_global_wire(d)
    };
    if ok && !dcs {
        u |= usable::CLOCK;
    } else if hclk_entry && d == "LSR2" && !is_global_wire(s) {
        u |= usable::FABCLK;
    }
    if hclk_entry {
        u |= usable::L2H;
    }
    // LW の終点の手前（LB → X05 → LSR0 など）
    if s.len() == 3 && s.starts_with("X0") && u & usable::DATA != 0 && !is_lw_entry(arch, p) {
        u |= usable::LW;
    }
    u
}

#[derive(Copy, Clone, PartialEq)]
struct Item {
    f: f32,
    g: f32,
    node: NodeId,
}
impl Eq for Item {}
impl Ord for Item {
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal)
    }
}
impl PartialOrd for Item {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

struct State<'a> {
    arch: &'a Arch,
    opts: RouterOptions,
    model: &'a RouteModel,
    nodes: Vec<NodeState>,
    pres: f32,
    cur: u32,
    /// ノードごとの、最後に入った木の番号と、木の根からの遅延。番号が `trees`（いま配線しているネットの木）のものだけ有効。
    tree_of: Vec<(u32, f32)>,
    /// LW に載せたネットの木のうち、LW の網から先のノード（[`Self::trees`] と同じ値なら、いまの木）。LW の終点の逆向きの探索は
    /// ここで止める（入口までの一般の配線のノードから終点に行くと、LW を通らない）。
    lw_of: Vec<u32>,
    /// 定数のネットの出発点なら、そのネットの木の番号。
    source_of: Vec<u32>,
    /// いま探している終点の 1 つ手前のノードなら、その探索の番号。
    before: Vec<u32>,
    trees: u32,
    /// A* で取り出したノードの数（調べもの用）。
    pops: u64,
    /// ネット → 使わせない PIP。
    forbid: HashMap<u32, HashSet<PipId>>,
}

const NONE: PipId = u32::MAX;

impl State<'_> {
    fn pos(&self, n: NodeId) -> (i32, i32) {
        let s = &self.nodes[n as usize];
        (s.x as i32, s.y as i32)
    }

    /// 木 `tree` から `sink` までの最安経路（PIP の列。木の側から順に）。
    /// `within` があれば、終点からその距離（タイル）以内の木のノードだけから出発する（ほかの木のノードにも入らない）。
    fn astar(&mut self, net: u32, mode: u8, tree: &[(NodeId, f32)], sink: NodeId, crit: f32, within: Option<i32>) -> Option<Vec<PipId>> {
        self.cur += 1;
        let cur = self.cur;
        let (tx, ty) = self.pos(sink);
        let mut heap = BinaryHeap::new();
        // 遅延を重視するほど、見積もりは速い長距離配線（8 タイルで約 0.65 ns）に合わせて小さくする
        let afac = self.opts.astar_fac * (1.0 - crit) + 0.2 * crit;
        for &p in self.arch.uphill(sink) {
            self.before[self.arch.pips[p as usize].from as usize] = cur;
        }
        let forbid = self.forbid.get(&net);
        for &(n, up) in tree {
            let g = crit * up;
            let (x, y) = self.pos(n);
            let s = &mut self.nodes[n as usize];
            (s.stamp, s.cost, s.prev) = (cur, g, NONE);
            let dist = (x - tx).abs() + (y - ty).abs();
            if within.is_none_or(|w| dist <= w) {
                heap.push(Item { f: g + afac * dist as f32, g, node: n });
            }
        }
        while let Some(Item { g, node, .. }) = heap.pop() {
            self.pops += 1;
            if node == sink {
                let mut path = Vec::new();
                let mut n = sink;
                while self.nodes[n as usize].prev != NONE {
                    let p = self.nodes[n as usize].prev;
                    path.push(p);
                    n = self.arch.pips[p as usize].from;
                }
                path.reverse();
                return Some(path);
            }
            if g > self.nodes[node as usize].cost {
                continue;
            }
            let m = self.model;
            for e in &m.edges[m.start[node as usize] as usize..m.start[node as usize + 1] as usize] {
                if e.usable & mode == 0
                    || (e.usable & usable::DEAD_END != 0 && e.to != sink)
                    || (e.usable & usable::LAST != 0 && self.before[e.to as usize] != cur && e.to != sink)
                    || forbid.is_some_and(|f| f.contains(&e.pip))
                {
                    continue;
                }
                let s = &mut self.nodes[e.to as usize];
                if s.owner != 0 && s.owner != net + 1 {
                    continue;
                }
                // 木のノード（出発点）には入らない。入ると、そのノードに 2 つ目の入り口の PIP ができる
                // （遅延を重視するとき、木の遅いノードへ別の道から速く届くことがある）
                if s.stamp == cur && s.prev == NONE {
                    continue;
                }
                let share = if s.global && s.occ > 0 { GLOBAL_SHARE } else { 1.0 };
                let node_cost = (1.0 + s.hist) * (1.0 + share * self.pres * s.occ as f32) + if s.entry { GLOBAL_ENTRY } else { 0.0 };
                let ng = g + crit * e.delay + (1.0 - crit) * node_cost + extra_cost(e.usable);
                if s.stamp == cur && s.cost <= ng {
                    continue;
                }
                (s.stamp, s.cost, s.prev) = (cur, ng, e.pip);
                let h = afac * ((s.x as i32 - tx).abs() + (s.y as i32 - ty).abs()) as f32;
                heap.push(Item { f: ng + h, g: ng, node: e.to });
            }
        }
        None
    }
}

impl State<'_> {
    /// 遅延を見ないネット（クロック・定数）の、いまの木か出発点（`tree_of`・`source_of`）から `sink` までの最安経路。終点から逆向きに探す。
    ///
    /// 定数の出発点は全タイルに、クロックの木は全体に広がっているので、前から探すと終点ごとに何千ものノードを並べることになる。
    /// 終点の手前は数本しかなく、逆向きならすぐ見つかる。
    fn backward(&mut self, net: u32, mode: u8, sink: NodeId) -> Option<Vec<PipId>> {
        self.cur += 1;
        let cur = self.cur;
        let forbid = self.forbid.get(&net);
        let s = &mut self.nodes[sink as usize];
        (s.stamp, s.cost, s.prev) = (cur, 0.0, NONE);
        let mut heap = BinaryHeap::from([Item { f: 0.0, g: 0.0, node: sink }]);
        let lw = mode == usable::LW;
        while let Some(Item { g, node, .. }) = heap.pop() {
            self.pops += 1;
            if self.reached(node) && (!lw || self.lw_of[node as usize] == self.trees) {
                let mut path = Vec::new();
                let mut n = node;
                while self.nodes[n as usize].prev != NONE {
                    let p = self.nodes[n as usize].prev;
                    path.push(p);
                    n = self.arch.pips[p as usize].to;
                }
                return Some(path);
            }
            if g > self.nodes[node as usize].cost {
                continue;
            }
            for &p in self.arch.uphill(node) {
                if self.model.usable[p as usize] & mode == 0 || forbid.is_some_and(|f| f.contains(&p)) {
                    continue;
                }
                let from = self.arch.pips[p as usize].from;
                let free = self.reached(from) && (!lw || self.lw_of[from as usize] == self.trees);
                let s = &mut self.nodes[from as usize];
                if s.owner != 0 && s.owner != net + 1 {
                    continue;
                }
                // もう使っているノードに入る費用はかからない
                let ng = g
                    + if free {
                        0.0
                    } else {
                        (1.0 + s.hist) * (1.0 + if s.global { GLOBAL_SHARE } else { 1.0 } * self.pres * s.occ as f32)
                            + if s.entry { GLOBAL_ENTRY } else { 0.0 }
                    }
                    + extra_cost(self.model.usable[p as usize]);
                if s.stamp == cur && s.cost <= ng {
                    continue;
                }
                (s.stamp, s.cost, s.prev) = (cur, ng, p);
                heap.push(Item { f: ng, g: ng, node: from });
            }
        }
        None
    }

    /// 経路（親が先）をいまの木に足す。
    fn grow(&mut self, tree: &mut Vec<(NodeId, f32)>, r: &mut NetRoute, path: &[PipId]) {
        for &p in path {
            let pp = &self.arch.pips[p as usize];
            let d = self.tree_of[pp.from as usize].1 + self.model.delay[p as usize];
            if !self.in_tree(pp.to) {
                tree.push((pp.to, d));
            }
            self.tree_of[pp.to as usize] = (self.trees, d);
            r.pips.push(p);
        }
    }

    /// いま配線しているネットの木のノードか。
    fn in_tree(&self, n: NodeId) -> bool {
        self.tree_of[n as usize].0 == self.trees
    }

    /// 木のノードか、定数の出発点か。
    fn reached(&self, n: NodeId) -> bool {
        self.in_tree(n) || self.source_of[n as usize] == self.trees
    }

    /// 配線し直すネットの、混雑していない部分を残す。残した木のノード（出発点を除く）と PIP（親が先）を返す。
    /// 混んでいるノードから先と、どの終点にもつながらなくなった枝は捨てる。
    fn keep_clean(&self, source: NodeId, sinks: &[NodeId], pips: &[PipId]) -> Vec<PipId> {
        let mut kept: HashSet<NodeId> = HashSet::from([source]);
        let mut live: Vec<PipId> = Vec::new();
        for &p in pips {
            let pp = &self.arch.pips[p as usize];
            if kept.contains(&pp.from) && self.nodes[pp.to as usize].occ <= 1 {
                kept.insert(pp.to);
                live.push(p);
            }
        }
        let mut need: HashSet<NodeId> = sinks.iter().copied().filter(|n| kept.contains(n)).collect();
        let mut out: Vec<PipId> = Vec::new();
        for &p in live.iter().rev() {
            let pp = &self.arch.pips[p as usize];
            if need.contains(&pp.to) {
                need.insert(pp.from);
                out.push(p);
            }
        }
        out.reverse();
        out
    }
}

/// GW5AT-60B の LW のネットで、一般配線で行く終点の、出発点からの距離（タイル）の上限。
const LW_NEAR_SOURCE: i32 = 16;
/// 終点から離れた木のノードを探索の出発点から外すのは、木がこの大きさを超えてから。
const NEAR_MIN_TREE: usize = 64;
/// 終点にいちばん近い木のノードまでの距離より、これだけ遠いものまでを出発点にする（タイル）。
const NEAR_MARGIN: i32 = 6;
/// 混雑の解消で、混んでいない枝を残すネットの終点の数の下限。
const KEEP_MIN_SINKS: usize = 32;

/// 終点の重要度（0〜1）。ネット → 終点ノード → 重要度。
pub type Crits = Vec<HashMap<NodeId, f32>>;

pub fn route(arch: &Arch, nets: &[RouteNet], opts: &RouterOptions) -> Result<Vec<NetRoute>> {
    route_timing(arch, nets, opts, &RouteModel::new(arch, None), &mut |_| Vec::new())
}

/// タイミング駆動の配線。`crits` は配線結果から終点の重要度を計算する（空なら遅延を考えない）。
pub fn route_timing(
    arch: &Arch,
    nets: &[RouteNet],
    opts: &RouterOptions,
    model: &RouteModel,
    crits: &mut dyn FnMut(&[NetRoute]) -> Crits,
) -> Result<Vec<NetRoute>> {
    let mut st = State {
        arch,
        opts: opts.clone(),
        model,
        nodes: arch
            .node_root
            .iter()
            .map(|&(x, y, w)| {
                let w = arch.strs.name(w);
                let pclk = w.strip_prefix("PCLK").is_some_and(|r| r.trim_end_matches('A').parse::<u8>().is_ok());
                // 幹の入口（左右の半分の PCLK0〜7。上下の SPINE で共有）も
                let global = is_global_wire(w) || pclk;
                let entry = pclk && w.ends_with('A');
                NodeState { cost: 0.0, prev: NONE, stamp: 0, owner: 0, hist: 0.0, occ: 0, x, y, global, entry }
            })
            .collect(),
        pres: opts.pres_fac,
        cur: 0,
        tree_of: vec![(0, 0.0); arch.num_nodes()],
        lw_of: vec![0; arch.num_nodes()],
        source_of: vec![0; arch.num_nodes()],
        before: vec![0; arch.num_nodes()],
        trees: 0,
        pops: 0,
        forbid: nets
            .iter()
            .enumerate()
            .filter(|(_, n)| !n.forbid.is_empty())
            .map(|(i, n)| (i as u32, n.forbid.iter().copied().collect()))
            .collect(),
    };
    // LW の入口のノードは中心のタイルのワイヤにつながっていて、ノードの位置が中心になる。A* の見積もりが入口でなく中心を
    // 目指して広く探してしまうので、入口のタイルに置き直す
    if let Some(lw) = &arch.lw {
        for (e, &(x, y, _)) in lw.entries.iter().enumerate() {
            if let Some(n) = arch.node(x, y, &lw.entry_wires[e]) {
                let s = &mut st.nodes[n as usize];
                (s.x, s.y) = (x as u16, y as u16);
            }
        }
    }
    // 出発点と終点は、そのネット以外が通れないようにする
    for (i, n) in nets.iter().enumerate() {
        let single_source = n.sources.len() == 1;
        for &s in n.sinks.iter().chain(n.sources.iter().filter(|_| single_source)) {
            let o = &mut st.nodes[s as usize].owner;
            if *o != 0 && *o != i as u32 + 1 {
                bail!("ノード {} を複数のネットが使う（{} と {}）", arch.node_name(s), nets[*o as usize - 1].name, n.name);
            }
            *o = i as u32 + 1;
        }
        // LW の入口（中心のコードとつながったノード）も。ファブリックからグローバル網に入るクロックも同じ入口とコードを通るので、
        // 取り合うと毎回配線し直しになる
        if let Some(lw) = &n.lw {
            let o = &mut st.nodes[lw.entry as usize].owner;
            if *o != 0 && *o != i as u32 + 1 {
                bail!("LW の入口 {} を複数のネットが使う", arch.node_name(lw.entry));
            }
            *o = i as u32 + 1;
        }
    }

    // ファンアウトの大きいネットから
    let mut order: Vec<usize> = (0..nets.len()).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(nets[i].sinks.len()));

    let mut routes: Vec<NetRoute> = vec![NetRoute::default(); nets.len()];
    let mut warned: HashSet<NodeId> = HashSet::new();
    let mut nodes_of: Vec<Vec<NodeId>> = vec![Vec::new(); nets.len()];
    // グローバル網を取り合った小さなクロック（一般配線でも CLK に行ってよい）
    let mut relaxed = vec![false; nets.len()];
    // 最初は、配置から見積もった遅延による重要度
    let mut crit: Crits = crits(&routes);
    let stats = std::env::var_os("GOWIN_ROUTE_STATS").is_some();
    let mut history = Vec::new();
    let mut pops = 0;
    let mut moved = 0;
    for iter in 0..opts.max_iters {
        let ti = std::time::Instant::now();
        st.pops = 0;
        let mut rerouted = 0;
        // 2 回目から何回かは、実際の配線遅延による重要度で、重要なネットもすべて配線し直す
        let refine = iter >= 1 && iter <= opts.refine_iters && !crit.is_empty();
        for &i in &order {
            let net = &nets[i];
            let has_crit = |i: usize| crit.get(i).is_some_and(|m: &HashMap<NodeId, f32>| m.values().any(|&c| c > 0.5));
            if iter > 0 && !(refine && has_crit(i)) && !nodes_of[i].iter().any(|&n| st.nodes[n as usize].occ > 1) {
                continue;
            }
            rerouted += 1;
            if opts.runner.as_ref().is_some_and(|r| r.over(pops + st.pops)) {
                return Err(Outrun.into());
            }
            // そのあとは混雑の解消だけなので、大きなネットは混んでいる枝だけ配線し直す
            let keep = if iter > opts.refine_iters.max(1)
                && net.sources.len() == 1
                && !net.is_clock
                && net.lw.is_none()
                && net.sinks.len() >= KEEP_MIN_SINKS
            {
                st.keep_clean(net.sources[0], &net.sinks, &routes[i].pips)
            } else {
                Vec::new()
            };
            for &n in &nodes_of[i] {
                st.nodes[n as usize].occ -= 1;
            }
            // 木のノードと、そこまでの遅延
            st.trees += 1;
            let mut tree: Vec<(NodeId, f32)> = Vec::new();
            if let [source] = net.sources[..] {
                tree.push((source, 0.0));
                st.tree_of[source as usize] = (st.trees, 0.0);
            } else {
                for &n in &net.sources {
                    st.source_of[n as usize] = st.trees;
                }
            }
            let mut r = NetRoute::default();
            if net.sources.len() == 1 {
                r.used_sources.push(net.sources[0]);
            }
            // 出発点に近い終点から
            let mut sinks: Vec<NodeId> = net.sinks.clone();
            sinks.sort();
            sinks.dedup();
            if let Some(&s0) = net.sources.first() {
                let (sx, sy) = st.pos(s0);
                sinks.sort_by_key(|&s| {
                    let (x, y) = st.pos(s);
                    (x - sx).abs() + (y - sy).abs()
                });
            }
            let crit_of = |s: NodeId| crit.get(i).and_then(|m| m.get(&s)).copied().unwrap_or(0.0).min(opts.max_crit);
            sinks.sort_by(|&a, &b| crit_of(b).partial_cmp(&crit_of(a)).unwrap());
            for p in keep {
                let pp = &arch.pips[p as usize];
                let d = st.tree_of[pp.from as usize].1 + model.delay[p as usize];
                st.tree_of[pp.to as usize] = (st.trees, d);
                tree.push((pp.to, d));
                r.pips.push(p);
            }
            // LW に載せるネット: 入口の CLK2 まで一般配線で行き、中心とスパインの PIP を足す
            if let Some(lw) = &net.lw
                && net.sources.len() == 1
                && !st.in_tree(lw.entry)
            {
                let c = sinks.iter().map(|&s| crit_of(s)).fold(0.0, f32::max);
                if let Some(path) = st.astar(i as u32, usable::DATA, &tree, lw.entry, c, None) {
                    st.grow(&mut tree, &mut r, &path);
                    let fixed: Vec<PipId> = lw.fixed.iter().copied().filter(|&p| !st.in_tree(arch.pips[p as usize].to)).collect();
                    st.grow(&mut tree, &mut r, &fixed);
                    st.lw_of[lw.entry as usize] = st.trees;
                    for &p in &lw.fixed {
                        st.lw_of[arch.pips[p as usize].to as usize] = st.trees;
                    }
                }
            }
            let on_lw = net.lw.as_ref().is_some_and(|lw| st.in_tree(lw.entry));
            // ロジックで作ったクロック: 出発点が論理タイルの LUT・FF の出力
            let fabric_clk = net.is_clock
                && net.sources.len() == 1
                && {
                    let (x, y, w) = arch.node_root[net.sources[0] as usize];
                    let w = arch.strs.name(w).as_bytes();
                    arch.tile_class[y as usize][x as usize] == gowin_chipdb::arch::TileClass::Logic
                        && w.len() == 2
                        && matches!(w[0], b'F' | b'Q')
                        && w[1].is_ascii_digit()
                };
            for &sink in &sinks {
                let c = if net.is_clock || net.sources.len() != 1 { 0.0 } else { crit_of(sink) };
                if st.in_tree(sink) {
                    continue;
                }
                // クロックのネットでも、CLK でない終点へは一般配線だけで行く
                // CLK の終点: GB から CLK0〜2 に入るノード（FF の CLK と、PLL の CLKIN・CLKFB）
                let clk_sink = net.is_clock
                    && (is_clk_pin(arch.strs.name(arch.node_root[sink as usize].2))
                        || is_hclk_sink(arch.strs.name(arch.node_root[sink as usize].2))
                        || arch.uphill(sink).iter().any(|&q| {
                            let d = arch.strs.name(arch.pips[q as usize].dest);
                            is_clk_pin(d) || is_hclk_sink(d)
                        }));
                let mode = match clk_sink {
                    true if fabric_clk => usable::CLOCK | usable::FABCLK,
                    true if relaxed[i] => usable::CLOCK | usable::DATA,
                    true => usable::CLOCK,
                    false => usable::DATA,
                };
                // 定数の終点と、専用網で行くクロックの終点は逆向きに探す（見つからなければ、下で前から探す）
                // LW の終点は、スパインから区間・LB を通って逆向きに探す（見つからなければ、下で一般配線で探す）
                // GW5AT-60B: 出発点に近い終点は LW を通さない（入口・中心を回ると 2 ns ほどかかる）
                let near_src = arch.lw.as_ref().is_some_and(|l| l.g5.is_some()) && {
                    let ((sx, sy), (tx, ty)) = (st.pos(net.sources[0]), st.pos(sink));
                    (sx - tx).abs() + (sy - ty).abs() <= LW_NEAR_SOURCE
                };
                let back = if on_lw && !near_src {
                    let b = st.backward(i as u32, usable::LW, sink);
                    for &p in b.iter().flatten() {
                        st.lw_of[arch.pips[p as usize].to as usize] = st.trees;
                    }
                    if b.is_none() && stats {
                        eprintln!("  LW のネット {} の終点 {} は一般配線で行く", net.name, arch.node_name(sink));
                    }
                    b
                } else {
                    // 定数のネットは、CLK にもつながってクロックの扱いになっていても、CLK でない終点まで逆向きに探す
                    // （前から探すと、終点ごとに全タイルの出発点を並べ直す。USB3 で GND の 3,860 個の終点に毎回 0.86 秒かかった）
                    // クロックの最初の終点（木が出発点だけ）は前から探す。逆向きでは出発点に届くまでチップ全体に広がる
                    // （USB3 の osc・pclk で、最初の終点だけで 30〜70 万ノード）
                    let first = (clk_sink && tree.len() == 1 && net.sources.len() == 1)
                        .then(|| st.astar(i as u32, mode, &tree, sink, 0.0, None))
                        .flatten();
                    first.or_else(|| (clk_sink || net.sources.len() != 1).then(|| st.backward(i as u32, mode, sink)).flatten())
                };
                let mut path = back;
                if path.is_none() {
                    // 定数ネットは毎回すべての VCC/VSS からも探す
                    let many: Vec<(NodeId, f32)> = match net.sources[..] {
                        [_] => Vec::new(),
                        _ => net.sources.iter().map(|&n| (n, 0.0)).chain(tree.iter().copied()).collect(),
                    };
                    let all: &[(NodeId, f32)] = if many.is_empty() { &tree } else { &many };
                    let local: Vec<(NodeId, f32)>;
                    let start = if net.is_clock && !clk_sink {
                        let global = |n: NodeId| is_global_wire(arch.strs.name(arch.node_root[n as usize].2));
                        local = all.iter().copied().filter(|x| !global(x.0)).collect();
                        &local
                    } else {
                        all
                    };
                    if start.len() > NEAR_MIN_TREE && !net.is_clock && c <= 0.5 {
                        // 大きな木は、終点の近くだけを出発点にする
                        let (sx, sy) = st.pos(sink);
                        let near = start.iter().map(|&(n, _)| {
                            let (x, y) = st.pos(n);
                            (x - sx).abs() + (y - sy).abs()
                        });
                        let lim = near.min().unwrap_or(0) + NEAR_MARGIN;
                        path = st.astar(i as u32, mode, start, sink, c, Some(lim));
                    }
                    if path.is_none() {
                        path = st.astar(i as u32, mode, start, sink, c, None);
                    }
                    // クロックのネットの CLK でない終点（IO の出力など）に一般配線だけで届かなければ、グローバル網から出る
                    if path.is_none() && net.is_clock && !clk_sink {
                        path = st.astar(i as u32, usable::ANY, all, sink, c, None);
                    }
                    if path.is_none() && clk_sink {
                        if warned.insert(sink) {
                            eprintln!("警告: クロック {} の終点 {} にはグローバル網で届かない。一般配線を使う", net.name, arch.node_name(sink));
                        }
                        path = st.astar(i as u32, usable::ANY, start, sink, c, None);
                    }
                }
                let Some(path) = path else {
                    bail!("ネット {} の終点 {} に届かない", net.name, arch.node_name(sink));
                };
                let first = path.first().map(|&p| arch.pips[p as usize].from).unwrap_or(sink);
                if !st.in_tree(first) {
                    st.tree_of[first as usize] = (st.trees, 0.0);
                    tree.push((first, 0.0));
                    r.used_sources.push(first);
                }
                debug_assert!(path.iter().all(|&p| !st.in_tree(arch.pips[p as usize].to)), "ネット {} のノードに入る PIP が 2 つになる", net.name);
                st.grow(&mut tree, &mut r, &path);
            }
            for &(n, _) in &tree {
                st.nodes[n as usize].occ += 1;
            }
            nodes_of[i] = tree.into_iter().map(|x| x.0).collect();
            routes[i] = r;
        }
        let over: usize = st.nodes.iter().filter(|s| s.occ > 1).count();
        for (i, net) in nets.iter().enumerate() {
            if net.is_clock
                && !relaxed[i]
                && net.sinks.len() <= SMALL_CLOCK_SINKS
                && nodes_of[i].iter().any(|&n| st.nodes[n as usize].global && st.nodes[n as usize].occ > 1)
            {
                relaxed[i] = true;
                if !st.opts.quiet {
                    eprintln!("配線: クロック {} はグローバル網を取り合うので、一般配線でも CLK に行けるようにする", net.name);
                }
            }
        }
        if !st.opts.quiet {
            eprintln!("配線 {iter}: 配線し直し {rerouted}、混雑ノード {over}（探索 {}）", st.pops);
        }
        history.push(over);
        pops += st.pops;
        let give_up = stalled(&history);
        // 調べもの用: あきらめるとき、取り合っているノードとネットを出す（GOWIN_ROUTE_DUMP=1）
        if (give_up || iter + 1 == opts.max_iters) && std::env::var_os("GOWIN_ROUTE_DUMP").is_some() {
            let mut v: Vec<String> = (0..st.nodes.len()).filter(|&k| st.nodes[k].occ > 1).map(|k| format!("{}（{}）", arch.node_name(k as NodeId), st.nodes[k].occ)).collect();
            v.sort();
            eprintln!("取り合っているノード: {}", v.join(" "));
            let mut cnt: std::collections::BTreeMap<&str, usize> = Default::default();
            for (i, ns) in nodes_of.iter().enumerate() {
                let k = ns.iter().filter(|&&n| st.nodes[n as usize].occ > 1).count();
                if k > 0 {
                    *cnt.entry(nets[i].name.as_str()).or_default() += k;
                }
            }
            eprintln!("取り合うネット: {cnt:?}");
        }
        if give_up {
            return Err(Congested { iters: iter + 1, over }.into());
        }
        let timing = !crit.is_empty();
        if over == 0 && !(timing && iter < opts.refine_iters) {
            if let Some(r) = &opts.runner {
                r.finish(pops);
            }
            return Ok(routes);
        }
        let tc = std::time::Instant::now();
        // 配線し直すネットがわずかなら、重要度はほとんど変わらない（計算は、わずかなネットの配線し直しより重い）
        moved += rerouted;
        if timing && (iter <= opts.refine_iters || moved * 1000 >= nets.len() * opts.crit_every) {
            crit = crits(&routes);
            moved = 0;
        }
        if stats {
            eprintln!(
                "  配線 {iter}: 探索 {:.2} 秒（取り出し {}）、重要度 {:.2} 秒",
                tc.duration_since(ti).as_secs_f64(),
                st.pops,
                tc.elapsed().as_secs_f64()
            );
        }
        for s in &mut st.nodes {
            if s.occ > 1 {
                s.hist += opts.hist_fac * (s.occ - 1) as f32;
            }
        }
        st.pres = (st.pres * opts.pres_mult).min(opts.pres_max);
    }
    Err(Congested { iters: opts.max_iters, over: history.last().copied().unwrap_or(0) }.into())
}

#[cfg(test)]
mod stall_tests {
    use super::stalled;

    #[test]
    fn stalls_only_when_congestion_stops_falling() {
        // 減り続けているあいだと、反復が少ないうちは続ける
        assert!(!stalled(&[15515, 11475, 8208, 5789, 3496, 2101, 1174, 684, 434, 247]));
        assert!(!stalled(&[9000, 9000, 9000, 9000, 9000]));
        // 残りがわずかなら、減らなくても続ける
        assert!(!stalled(&[900, 500, 100, 50, 30, 30, 30, 30, 30, 30]));
        assert!(stalled(&[25761, 22933, 19753, 17064, 14488, 12508, 11529, 11398, 11313, 11734, 11700]));
        // 残りが少ないときは、しばらく減らなくても続ける（20K の SoC のシード 5: 300 個前後で足踏みしてから解けた）
        let slow = [18609, 14232, 7801, 4302, 2155, 1001, 533, 454, 420, 371, 340, 304, 300, 288, 290, 304];
        assert!(!stalled(&slow));
        assert!(stalled(&[&slow[..], &[300; 12]].concat()));
    }
}

#[cfg(test)]
mod race_tests {
    use super::Race;

    #[test]
    fn same_runners_survive_in_any_order() {
        let work = [10_000_000u64, 14_000_000, 16_000_000, 40_000_000];
        for order in [[0, 1, 2, 3], [3, 2, 1, 0], [2, 0, 3, 1]] {
            let race = Race::new();
            let runners: Vec<_> = work.iter().map(|_| race.enter()).collect();
            for i in order {
                // 途中で打ち切られなければ、最後まで配線する
                if !runners[i].over(work[i]) {
                    runners[i].finish(work[i]);
                }
            }
            assert_eq!(runners.iter().map(|r| r.lost()).collect::<Vec<_>>(), [false, false, true, true]);
        }
        // 1 つも終わっていなければ打ち切らない。小さい配線は倍率を超えても打ち切らない
        let race = Race::new();
        let (a, b) = (race.enter(), race.enter());
        assert!(!a.over(u64::MAX - 1));
        b.finish(1_000_000);
        assert!(!a.over(5_000_000));
    }
}
