//! 配置のためのタイミング（配置前の遅延の見積もり）。

use std::collections::BinaryHeap;

use gowin_chipdb::arch::{Arch, NodeId, TileClass};
use gowin_sta::delay::DelayModel;
use gowin_sta::graph::{CellIn, TimingGraph};

use crate::design::{CellId, Design, Dir};

/// タイミンググラフを作る。グラフのセル番号 → 設計のセル番号の表も返す。
pub fn build_graph(d: &Design, dm: &DelayModel) -> (TimingGraph, Vec<CellId>) {
    let mut cells = Vec::new();
    let mut ids = Vec::new();
    for (i, c) in d.cells.iter().enumerate() {
        if c.dead || c.typ == "GOWIN_VCC" || c.typ == "GOWIN_GND" {
            continue;
        }
        // パラメータになければ属性（前置加算器の PADD など）
        let param = |k: &str| match c.params.get(k).or_else(|| c.attrs.get(k))? {
            serde_json::Value::String(s) => Some(s.clone()),
            serde_json::Value::Number(n) => Some(format!("{:b}", n.as_i64().unwrap_or(0))),
            _ => None,
        };
        let typ = gowin_sta::delay::cell_timing_type(dm, &c.typ, &param);
        cells.push(CellIn {
            name: c.name.clone(),
            typ,
            ports: c.ports.iter().filter_map(|p| Some((gowin_sta::delay::timing_port(&c.typ, &p.name), p.dir == Dir::Out, p.net?))).collect(),
            no_launch: c.attrs.contains_key(gowin_sta::graph::FALSE_PATH_FROM),
            mc_from: c.attrs.get(gowin_sta::graph::MULTICYCLE_FROM).and_then(|v| v.as_str()).and_then(gowin_sta::graph::Multi::from_attr),
            mc_to: c.attrs.get(gowin_sta::graph::MULTICYCLE_TO).and_then(|v| v.as_str()).and_then(gowin_sta::graph::Multi::from_attr),
            path_from: c.attrs.get(gowin_sta::graph::PATH_FROM).and_then(|v| v.as_str()).map(gowin_sta::graph::parse_path_from).unwrap_or_default(),
            path_to: c.attrs.get(gowin_sta::graph::PATH_TO).and_then(|v| v.as_str()).map(gowin_sta::graph::parse_path_to).unwrap_or_default(),
        });
        ids.push(i);
    }
    (TimingGraph::build(&cells, d.nets.len(), dm), ids)
}

/// タイルの差 (|dx|, |dy|) → 配線遅延の見積もり（ps）。
pub struct DelayTable {
    pub(crate) cols: usize,
    pub(crate) t: Vec<f32>,
}

impl DelayTable {
    /// 中央付近の論理タイルの LUT の出力から、混雑のない最短遅延の経路を全タイルへ求めて表にする。
    /// `pip_delay`: PIP の遅延（`gowin_sta::route_delay::pip_delays`）。
    pub fn build(arch: &Arch, pip_delay: &[f32]) -> DelayTable {
        let (cols, rows) = (arch.cols, arch.rows);
        let logic = |x: usize, y: usize| arch.tile_class[y][x] == TileClass::Logic && arch.bel(x, y, "LUT0").is_some();
        let (cx, cy) = (cols / 2, rows / 2);
        let mut srcs: Vec<(usize, usize)> = (0..rows).flat_map(|y| (0..cols).map(move |x| (x, y))).filter(|&(x, y)| logic(x, y)).collect();
        let pick = |tx: usize, ty: usize, v: &Vec<(usize, usize)>| v.iter().copied().min_by_key(|&(x, y)| x.abs_diff(tx) + y.abs_diff(ty));
        srcs = [(cx, cy), (2, 2), (cols - 3, rows - 3)].iter().filter_map(|&(x, y)| pick(x, y, &srcs)).collect();

        let mut sum = vec![0f64; cols * rows];
        let mut cnt = vec![0u32; cols * rows];
        let dists: Vec<_> = std::thread::scope(|s| {
            let hs: Vec<_> = srcs
                .iter()
                .filter_map(|&(x, y)| Some(((x, y), arch.bel(x, y, "LUT0")?.pin("F")?)))
                .map(|(at, src)| (at, s.spawn(move || dijkstra(arch, pip_delay, src))))
                .collect();
            hs.into_iter().map(|(at, h)| (at, h.join().expect("遅延の表の計算が止まった"))).collect()
        });
        for ((sx, sy), dist) in dists {
            for y in 0..rows {
                for x in 0..cols {
                    if !logic(x, y) {
                        continue;
                    }
                    // LUT の入力の平均
                    let mut s = 0f64;
                    let mut n = 0;
                    for z in 0..8 {
                        for i in 0..4 {
                            if let Some(node) = arch.node(x, y, &format!("{}{z}", ["A", "B", "C", "D"][i])) {
                                let v = dist[node as usize];
                                if v != u32::MAX {
                                    s += v as f64;
                                    n += 1;
                                }
                            }
                        }
                    }
                    if n > 0 {
                        let k = y.abs_diff(sy) * cols + x.abs_diff(sx);
                        sum[k] += s / n as f64;
                        cnt[k] += 1;
                    }
                }
            }
        }
        // 求まらなかった所は近い値で埋める
        let mut t = vec![0f32; cols * rows];
        for y in 0..rows {
            for x in 0..cols {
                let k = y * cols + x;
                t[k] = if cnt[k] > 0 {
                    (sum[k] / cnt[k] as f64) as f32
                } else {
                    let a = if x > 0 { t[k - 1] } else { 0.0 };
                    let b = if y > 0 { t[k - cols] } else { 0.0 };
                    a.max(b)
                };
            }
        }
        DelayTable { cols, t }
    }

    pub fn get(&self, a: (u32, u32), b: (u32, u32)) -> f32 {
        self.t[a.1.abs_diff(b.1) as usize * self.cols + a.0.abs_diff(b.0) as usize]
    }
}

fn dijkstra(arch: &Arch, pd: &[f32], src: NodeId) -> Vec<u32> {
    // 配線器と同じく、長配線とグローバル網は使わない
    let skip: Vec<bool> = arch.strs.names.iter().map(|w| w.starts_with("LT") || w.starts_with("LB") || w.starts_with("SPINE")).collect();
    let mut dist = vec![u32::MAX; arch.num_nodes()];
    dist[src as usize] = 0;
    let mut h = BinaryHeap::new();
    h.push((std::cmp::Reverse(0u32), src));
    while let Some((std::cmp::Reverse(d), n)) = h.pop() {
        if d > dist[n as usize] {
            continue;
        }
        for &p in arch.downhill(n) {
            let pp = &arch.pips[p as usize];
            if skip[pp.src as usize] || skip[pp.dest as usize] {
                continue;
            }
            let nd = d + pd[p as usize] as u32;
            if nd < dist[pp.to as usize] {
                dist[pp.to as usize] = nd;
                h.push((std::cmp::Reverse(nd), pp.to));
            }
        }
    }
    dist
}
