//! タイミンググラフと解析。
//!
//! ノードはセルのピン。辺はセル内の組み合わせ遅延と、ネットの配線遅延。クロックの領域は (CLK につながるネット, 端) で区別する。

use std::collections::HashMap;

use crate::delay::{CellTiming, Delay, DelayModel, Edge};

pub type PinId = usize;

#[derive(Clone, Debug)]
pub struct CellIn {
    pub name: String,
    pub typ: String,
    /// (ポート名, 出力か, ネット)
    pub ports: Vec<(String, bool, usize)>,
    /// この FF から出る経路を見ない（SDC の `set_false_path -from`）。
    pub no_launch: bool,
    /// この FF から出る経路・この FF で受ける経路の `set_multicycle_path`。
    pub mc_from: Option<Multi>,
    pub mc_to: Option<Multi>,
}

/// セルの属性: SDC の `set_false_path -from` の対象の FF（[`CellIn::no_launch`]）。
pub const FALSE_PATH_FROM: &str = "FALSE_PATH_FROM";
/// セルの属性: `set_multicycle_path -from`・`-to` の対象の FF（値は [`Multi::to_attr`]）。
pub const MULTICYCLE_FROM: &str = "MULTICYCLE_FROM";
pub const MULTICYCLE_TO: &str = "MULTICYCLE_TO";

/// `set_multicycle_path` の倍率。セットアップは端を (setup − 1) 周期あと、ホールドは (setup − 1 − hold) 周期あとの端で
/// 検査する（SDC の決まり。`-setup N` だけならホールドも N − 1 周期ずれるので、普通は `-hold N−1` と組にする）。
/// 周期は受け側のクロックのもの（`-start` なら送り側）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Multi {
    pub setup: i64,
    pub hold: i64,
    pub start: bool,
}

impl Default for Multi {
    fn default() -> Self {
        Multi { setup: 1, hold: 0, start: false }
    }
}

impl Multi {
    /// 周期 `t` のときの、セットアップとホールドの端のずれ（ps）。
    pub fn shifts(&self, t: i64) -> (i64, i64) {
        ((self.setup - 1) * t, (self.setup - 1 - self.hold) * t)
    }

    pub fn to_attr(&self) -> String {
        format!("{},{},{}", self.setup, self.hold, self.start as u8)
    }

    pub fn from_attr(s: &str) -> Option<Multi> {
        let mut it = s.split(',').map(|x| x.trim().parse::<i64>().ok());
        Some(Multi { setup: it.next()??, hold: it.next()??, start: it.next()?? != 0 })
    }
}

#[derive(Clone, Debug)]
pub struct Pin {
    pub cell: usize,
    pub port: String,
    pub out: bool,
    pub net: usize,
}

#[derive(Clone, Debug)]
struct Launch {
    q: PinId,
    clk: PinId,
    domain: usize,
    delay: Delay,
    mc: Option<Multi>,
}

#[derive(Clone, Debug)]
struct Capture {
    pin: PinId,
    clk: PinId,
    domain: usize,
    setup: i64,
    hold: i64,
    mc: Option<Multi>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Domain {
    pub net: usize,
    pub edge: Edge,
}

pub struct TimingGraph {
    pub cell_names: Vec<String>,
    pub cell_types: Vec<String>,
    pub pins: Vec<Pin>,
    pub pin_index: HashMap<(usize, String), PinId>,
    /// ネット → ドライバのピン。
    pub driver: Vec<Option<PinId>>,
    /// ネット → シンクのピン。
    pub sinks: Vec<Vec<PinId>>,
    /// 組み合わせ遅延の辺（入力ピンごと）。
    comb: Vec<Vec<(PinId, Delay)>>,
    launches: Vec<Launch>,
    captures: Vec<Capture>,
    pub domains: Vec<Domain>,
    topo: Vec<PinId>,
    /// 組み合わせループに含まれるなどで順序の決まらなかったピンの数。
    pub loop_pins: usize,
    /// [`Analysis::top_paths`] に入れる経路の数（0 なら作らない）。
    pub report_paths: usize,
}

#[derive(Clone, Copy, Debug)]
struct Arr {
    max: i64,
    min: i64,
    prev: Option<PinId>,
    /// 最も遅い経路の送り側の FF の、セットアップの倍率（`set_multicycle_path -from`。ないなら 1）。
    n: i64,
}

/// クロックごとの結果。
#[derive(Clone, Debug)]
pub struct ClockReport {
    pub net: usize,
    /// 必要な周期（ps）。逆の端どうしの経路は 2 倍してある。
    pub min_period: i64,
    pub fmax_mhz: f64,
    /// 制約の周期（ps）。
    pub period: Option<i64>,
    pub path: Path,
    /// ホールドの余裕の最小（ps）。
    pub hold_slack: i64,
    pub endpoints: usize,
    /// 制約があれば、余裕が負の終点の数と、その余裕の和（ps、負。終点ごとに最悪の経路）。
    pub failing: usize,
    pub tns: i64,
}

#[derive(Clone, Debug)]
pub struct Path {
    pub from: Domain,
    pub to: Domain,
    /// 起点・終点を含むピンの列と、各ピンへの到着時刻（起点のクロックの遅延を含む）。
    pub pins: Vec<(PinId, i64)>,
    pub launch_latency: i64,
    pub capture_latency: i64,
    pub setup: i64,
}

#[derive(Clone, Debug)]
pub struct CrossReport {
    pub from: Domain,
    pub to: Domain,
    pub max_delay: i64,
    pub endpoints: usize,
    /// 関係のあるクロックどうしなら、その検査の結果。
    pub check: Option<CrossCheck>,
}

/// 関係のあるクロック（同じ源から作ったもの）の領域の組の、端の関係（ps）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rel {
    /// 送り側の端から、受け側の次の端までの最小（セットアップの検査の間隔）。
    pub setup: i64,
    /// 送り側の端から、受け側のそれ以前の端までの最大（0 以下。ホールドの検査の間隔）。
    pub hold: i64,
    /// 源からのクロックの遅延の差（送り側 − 受け側。PLL の出力と、1 入力の LUT で作ったクロックの分）。
    pub shift: i64,
}

/// クロックをまたぐ経路の検査の結果。
#[derive(Clone, Debug)]
pub struct CrossCheck {
    pub rel: Rel,
    /// セットアップの余裕の最小（ps）。
    pub slack: i64,
    pub hold_slack: i64,
    /// 余裕が負の終点の数と、その余裕の和（ps、負）。
    pub failing: usize,
    pub tns: i64,
    /// いちばん余裕の小さい経路。
    pub path: Path,
}

/// 終点ごとの到着時刻（検証用）。
#[derive(Clone, Debug)]
pub struct Endpoint {
    pub pin: PinId,
    pub from: Domain,
    pub to: Domain,
    pub arrival: i64,
}

pub struct Analysis {
    pub clocks: Vec<ClockReport>,
    pub cross: Vec<CrossReport>,
    pub endpoints: Vec<Endpoint>,
    /// ピンごとの重要度（0〜1）。同じクロックの経路で、最悪の経路上なら 1。
    pub crit: Vec<f32>,
    /// 複数の IO ロジックのリセットに届くネットの到着（[`crate::pnr::PnrTiming::analyze`] が埋める）。
    pub iologic: Vec<crate::pnr::IologicSpread>,
    /// 同じクロックの経路のうち、余裕の小さいものから [`TimingGraph::report_paths`] 本（終点のセルは別々）と、その余裕（ps）。
    /// 制約のないクロックの余裕は −（必要な周期）。逆の端どうしの経路は必要な周期を 2 倍して比べる
    pub top_paths: Vec<(Path, i64)>,
}

impl TimingGraph {
    pub fn build(cells: &[CellIn], num_nets: usize, dm: &DelayModel) -> TimingGraph {
        let mut g = TimingGraph {
            cell_names: cells.iter().map(|c| c.name.clone()).collect(),
            cell_types: cells.iter().map(|c| c.typ.clone()).collect(),
            pins: Vec::new(),
            pin_index: HashMap::new(),
            driver: vec![None; num_nets],
            sinks: vec![Vec::new(); num_nets],
            comb: Vec::new(),
            launches: Vec::new(),
            captures: Vec::new(),
            domains: Vec::new(),
            topo: Vec::new(),
            loop_pins: 0,
            report_paths: 0,
        };
        for (ci, c) in cells.iter().enumerate() {
            for (port, out, net) in &c.ports {
                let p = g.pins.len();
                g.pins.push(Pin { cell: ci, port: port.clone(), out: *out, net: *net });
                g.pin_index.insert((ci, port.clone()), p);
                if *out {
                    g.driver[*net] = Some(p);
                } else {
                    g.sinks[*net].push(p);
                }
            }
        }
        g.comb = vec![Vec::new(); g.pins.len()];
        let empty = CellTiming::default();
        for (ci, c) in cells.iter().enumerate() {
            let owned = dm.cell_timing(&c.typ);
            let t: &CellTiming = owned.as_deref().unwrap_or(&empty);
            let pin = |g: &TimingGraph, p: &str| g.pin_index.get(&(ci, p.to_string())).copied();
            for (a, b, d) in &t.comb {
                if let (Some(a), Some(b)) = (pin(&g, a), pin(&g, b)) {
                    g.comb[a].push((b, *d));
                }
            }
            for (q, clk, edge, d) in &t.clk_to_q {
                if c.no_launch {
                    break;
                }
                if let (Some(q), Some(clk)) = (pin(&g, q), pin(&g, clk)) {
                    let domain = g.domain(clk, *edge);
                    g.launches.push(Launch { q, clk, domain, delay: *d, mc: c.mc_from });
                }
            }
            for (p, clk, edge, setup, hold) in &t.setup_hold {
                if let (Some(pin), Some(clk)) = (pin(&g, p), pin(&g, clk)) {
                    let domain = g.domain(clk, *edge);
                    g.captures.push(Capture { pin, clk, domain, setup: *setup, hold: *hold, mc: c.mc_to });
                }
            }
        }
        g.sort();
        g
    }

    fn domain(&mut self, clk: PinId, edge: Edge) -> usize {
        let d = Domain { net: self.pins[clk].net, edge };
        self.domains.iter().position(|x| *x == d).unwrap_or_else(|| {
            self.domains.push(d);
            self.domains.len() - 1
        })
    }

    /// セル内の組み合わせ遅延（入力 `a` → 出力 `b`）。
    pub fn comb_delay(&self, a: PinId, b: PinId) -> Option<Delay> {
        self.comb[a].iter().find(|x| x.0 == b).map(|x| x.1)
    }

    /// ピンの次のピン（出力なら配線先、入力ならセル内の組み合わせ経路の先）。
    fn succ(&self, p: PinId) -> Vec<PinId> {
        if self.pins[p].out { self.sinks[self.pins[p].net].clone() } else { self.comb[p].iter().map(|a| a.0).collect() }
    }

    fn sort(&mut self) {
        let n = self.pins.len();
        let mut indeg = vec![0usize; n];
        for p in 0..n {
            for s in self.succ(p) {
                indeg[s] += 1;
            }
        }
        let mut q: Vec<PinId> = (0..n).filter(|&p| indeg[p] == 0).collect();
        let mut i = 0;
        while i < q.len() {
            let p = q[i];
            i += 1;
            for s in self.succ(p) {
                indeg[s] -= 1;
                if indeg[s] == 0 {
                    q.push(s);
                }
            }
        }
        self.loop_pins = n - q.len();
        self.topo = q;
    }

    /// 各ネットのドライバでの到着時刻（領域を区別しない最大。到着のないネットは 0）。
    pub fn net_arrivals(&self, route: &[Delay]) -> Vec<i64> {
        let mut arr = vec![0i64; self.pins.len()];
        for l in &self.launches {
            arr[l.q] = arr[l.q].max(l.delay.max);
        }
        for &p in &self.topo {
            if self.pins[p].out {
                for &s in &self.sinks[self.pins[p].net] {
                    arr[s] = arr[s].max(arr[p] + route[s].max);
                }
            } else {
                for &(s, dl) in &self.comb[p] {
                    arr[s] = arr[s].max(arr[p] + dl.max);
                }
            }
        }
        self.driver.iter().map(|d| d.map_or(0, |p| arr[p])).collect()
    }

    /// `route[pin]` = そのシンクまでの配線遅延、`period(net)` = クロックの制約（ps）。
    /// `rel(送り側, 受け側)` = 関係のあるクロックの領域の組の端の関係（別のネットの組だけ聞く。None なら検査しない）。
    /// `mc`: クロックの組の `set_multicycle_path`（FF ごとのものは [`CellIn::mc_from`]・[`CellIn::mc_to`]）。
    pub fn analyze(
        &self,
        route: &[Delay],
        period: &dyn Fn(usize) -> Option<i64>,
        rel: &dyn Fn(Domain, Domain) -> Option<Rel>,
        mc: &dyn Fn(Domain, Domain) -> Option<Multi>,
    ) -> Analysis {
        let nd = self.domains.len();
        let mut relm: Vec<Option<Rel>> = vec![None; nd * nd];
        let mut mcm: Vec<Option<Multi>> = vec![None; nd * nd];
        for l in 0..nd {
            for c in 0..nd {
                if self.domains[l].net != self.domains[c].net {
                    relm[l * nd + c] = rel(self.domains[l], self.domains[c]);
                }
                mcm[l * nd + c] = mc(self.domains[l], self.domains[c]);
            }
        }
        // 倍率のずれ（ps）。周期が分からなければずらさない
        let shifts = |m: Option<Multi>, l: usize, c: usize| -> (i64, i64) {
            let Some(m) = m else { return (0, 0) };
            let d = if m.start { self.domains[l] } else { self.domains[c] };
            period(d.net).map_or((0, 0), |t| m.shifts(t))
        };
        let np = self.pins.len();
        let at = |p: PinId, d: usize| p * nd + d;
        let mut arr: Vec<Option<Arr>> = vec![None; np * nd];
        let mut launch_of: HashMap<(PinId, usize), i64> = HashMap::new();
        fn relax(slot: &mut Option<Arr>, max: i64, min: i64, prev: Option<PinId>, n: i64) {
            match slot {
                None => *slot = Some(Arr { max, min, prev, n }),
                Some(a) => {
                    if max > a.max {
                        a.max = max;
                        a.prev = prev;
                        a.n = n;
                    }
                    a.min = a.min.min(min);
                }
            }
        }
        for l in &self.launches {
            let lat = route[l.clk].max;
            launch_of.insert((l.q, l.domain), lat);
            // FF から出る経路の倍率は、送り出しを早めて表す（受け側の周期は分からないので、送り側の周期で）
            let (ss, sh) = shifts(l.mc, l.domain, l.domain);
            relax(&mut arr[at(l.q, l.domain)], lat + l.delay.max - ss, lat + l.delay.min - sh, None, l.mc.map_or(1, |m| m.setup));
        }
        for &p in &self.topo {
            for d in 0..nd {
                let Some(a) = arr[at(p, d)] else { continue };
                if self.pins[p].out {
                    for &s in &self.sinks[self.pins[p].net] {
                        relax(&mut arr[at(s, d)], a.max + route[s].max, a.min + route[s].min, Some(p), a.n);
                    }
                } else {
                    for &(s, dl) in &self.comb[p] {
                        relax(&mut arr[at(s, d)], a.max + dl.max, a.min + dl.min, Some(p), a.n);
                    }
                }
            }
        }

        // 領域の組ごとに最悪の終点
        let mut worst: HashMap<(usize, usize), (i64, usize, i64, usize)> = HashMap::new(); // (遅延, capture, hold, 終点数)
        let mut endpoints = Vec::new();
        let mut cand: Vec<(i64, usize, usize)> = Vec::new(); // (余裕, capture, 送り側の領域)
        // 制約のあるクロックがあれば、遅い経路には制約のないクロックの経路を入れない（余裕が「0 − 遅延」になり、
        // 制約のある経路より上に並んで隠してしまう）
        let any_period = self.domains.iter().any(|d| period(d.net).is_some());
        let mut ep_slack: HashMap<(usize, PinId), i64> = HashMap::new(); // (クロック, 終点) → 最悪の余裕
        // クロックをまたぐ検査: (送り側, 受け側) → (最小の余裕, capture, ホールドの余裕の最小)、(送り側, 受け側, 終点) → 最悪の余裕
        let mut xworst: HashMap<(usize, usize), (i64, usize, i64)> = HashMap::new();
        let mut xep: HashMap<(usize, usize, PinId), i64> = HashMap::new();
        for (ci, c) in self.captures.iter().enumerate() {
            let lat = route[c.clk].max;
            for d in 0..nd {
                let Some(a) = arr[at(c.pin, d)] else { continue };
                endpoints.push(Endpoint { pin: c.pin, from: self.domains[d], to: self.domains[c.domain], arrival: a.max });
                let cm = c.mc.or(mcm[d * nd + c.domain]);
                let (ss, sh) = shifts(cm, d, c.domain);
                let need = a.max + c.setup - lat - ss;
                // 最小周期（最大周波数）は、倍率の周期の分を足し戻して倍率の和で割る（周期が t なら、ずれは (倍率 − 1) × t）
                let mult = cm.map_or(1, |m| m.setup) + a.n - 1;
                let need_p = match period(self.domains[d].net) {
                    Some(t) if mult > 1 && self.domains[d].net == self.domains[c.domain].net => (need + (mult - 1) * t + mult - 1) / mult,
                    _ => need,
                };
                let hold = a.min - (c.hold + lat) - sh;
                let (dl, dc) = (self.domains[d], self.domains[c.domain]);
                if let Some(r) = relm[d * nd + c.domain] {
                    let slack = r.setup - (need + r.shift);
                    let hold = a.min + r.shift - c.hold - lat - r.hold - sh;
                    let e = xworst.entry((d, c.domain)).or_insert((i64::MAX, ci, i64::MAX));
                    if slack < e.0 {
                        e.0 = slack;
                        e.1 = ci;
                    }
                    e.2 = e.2.min(hold);
                    let e = xep.entry((d, c.domain, c.pin)).or_insert(i64::MAX);
                    *e = (*e).min(slack);
                    if self.report_paths > 0 {
                        cand.push((slack, ci, d));
                    }
                }
                if dl.net == dc.net
                    && let Some(p) = period(dl.net)
                {
                    let eff = if dl.edge == dc.edge { need } else { need * 2 };
                    let e = ep_slack.entry((dl.net, c.pin)).or_insert(i64::MAX);
                    *e = (*e).min(p - eff);
                }
                if self.report_paths > 0 && dl.net == dc.net && (!any_period || period(dl.net).is_some()) {
                    let eff = if dl.edge == dc.edge { need } else { need * 2 };
                    cand.push((period(dl.net).unwrap_or(0) - eff, ci, d));
                }
                let e = worst.entry((d, c.domain)).or_insert((i64::MIN, ci, i64::MAX, 0));
                if need_p > e.0 {
                    e.0 = need_p;
                    e.1 = ci;
                }
                e.2 = e.2.min(hold);
                e.3 += 1;
            }
        }

        let trace = |launch: usize, cap: &Capture| -> Path {
            let mut pins = Vec::new();
            let mut p = Some(cap.pin);
            while let Some(q) = p {
                let a = arr[at(q, launch)].unwrap();
                pins.push((q, a.max));
                p = a.prev;
            }
            pins.reverse();
            Path {
                from: self.domains[launch],
                to: self.domains[cap.domain],
                launch_latency: launch_of.get(&(pins[0].0, launch)).copied().unwrap_or(0),
                capture_latency: route[cap.clk].max,
                setup: cap.setup,
                pins,
            }
        };
        let mut keys: Vec<(usize, usize)> = worst.keys().copied().collect();
        keys.sort();
        let mut clocks: Vec<ClockReport> = Vec::new();
        let mut cross = Vec::new();
        for (l, c) in keys {
            let (need, ci, hold, n) = worst[&(l, c)];
            let (dl, dc) = (self.domains[l], self.domains[c]);
            if dl.net != dc.net {
                let check = relm[l * nd + c].zip(xworst.get(&(l, c))).map(|(rel, &(slack, ci, hold_slack))| {
                    let fails = xep.iter().filter(|(k, v)| k.0 == l && k.1 == c && **v < 0).map(|(_, v)| *v);
                    let (failing, tns) = fails.fold((0, 0), |(n, s), v| (n + 1, s + v));
                    CrossCheck { rel, slack, hold_slack, failing, tns, path: trace(l, &self.captures[ci]) }
                });
                cross.push(CrossReport { from: dl, to: dc, max_delay: need, endpoints: n, check });
                continue;
            }
            let min_period = if dl.edge == dc.edge { need } else { need * 2 };
            // 逆の端で受ける経路のホールドには半周期の余裕があるので数えない
            let hold = if dl.edge == dc.edge { hold } else { i64::MAX };
            let r = ClockReport {
                net: dl.net,
                min_period,
                fmax_mhz: 1e6 / min_period.max(1) as f64,
                period: period(dl.net),
                path: trace(l, &self.captures[ci]),
                hold_slack: hold,
                endpoints: n,
                failing: 0,
                tns: 0,
            };
            match clocks.iter_mut().find(|x| x.net == dl.net) {
                None => clocks.push(r),
                Some(x) => {
                    let (h, n) = (x.hold_slack.min(hold), x.endpoints + n);
                    if min_period > x.min_period {
                        *x = r;
                    }
                    x.hold_slack = h;
                    x.endpoints = n;
                }
            }
        }

        for (&(net, _), &sl) in &ep_slack {
            if sl < 0
                && let Some(x) = clocks.iter_mut().find(|x| x.net == net)
            {
                x.failing += 1;
                x.tns += sl;
            }
        }

        // 重要度（後ろ向きに、終点までの残りの遅延の最大を求める）
        let mut req: Vec<i64> = vec![i64::MIN; np * nd]; // 残り + セットアップ − 受け側のクロック遅延
        for c in &self.captures {
            let v = c.setup - route[c.clk].max;
            let r = &mut req[at(c.pin, c.domain)];
            *r = (*r).max(v);
        }
        for &p in self.topo.iter().rev() {
            for d in 0..nd {
                let mut best = req[at(p, d)];
                if self.pins[p].out {
                    for &s in &self.sinks[self.pins[p].net] {
                        if req[at(s, d)] != i64::MIN {
                            best = best.max(req[at(s, d)] + route[s].max);
                        }
                    }
                } else {
                    for &(s, dl) in &self.comb[p] {
                        if req[at(s, d)] != i64::MIN {
                            best = best.max(req[at(s, d)] + dl.max);
                        }
                    }
                }
                req[at(p, d)] = best;
            }
        }
        let mut crit = vec![0f32; np];
        for (p, cr) in crit.iter_mut().enumerate() {
            for l in 0..nd {
                let Some(a) = arr[at(p, l)] else { continue };
                for c in 0..nd {
                    let r = req[at(p, c)];
                    let (dl, dc) = (self.domains[l], self.domains[c]);
                    if r == i64::MIN {
                        continue;
                    }
                    if dl.net != dc.net {
                        // 関係のあるクロックをまたぐ経路: 端の間隔に対する必要な間隔の割合
                        if let Some(x) = relm[l * nd + c] {
                            let need = a.max + r + x.shift;
                            *cr = cr.max((need as f32 / x.setup.max(1) as f32).clamp(0.0, 1.0));
                        }
                        continue;
                    }
                    let need = (a.max + r) * if dl.edge == dc.edge { 1 } else { 2 };
                    let w = clocks.iter().find(|x| x.net == dl.net).map_or(1, |x| x.min_period).max(1);
                    *cr = cr.max((need as f32 / w as f32).clamp(0.0, 1.0));
                }
            }
        }
        cand.sort();
        let mut top_paths = Vec::new();
        let mut seen = std::collections::HashSet::new();
        for (slack, ci, d) in cand {
            if top_paths.len() >= self.report_paths {
                break;
            }
            let c = &self.captures[ci];
            if seen.insert(self.pins[c.pin].cell) {
                top_paths.push((trace(d, c), slack));
            }
        }
        Analysis { clocks, cross, endpoints, crit, iologic: Vec::new(), top_paths }
    }
}
