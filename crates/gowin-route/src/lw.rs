//! 長配線（LW。[`gowin_chipdb::lw`]）に載せるネットを選び、入口とトラックを割り当てる。
//!
//! 公式ツールは、ファンアウトの大きい制御のネット（リセットなど）を 8 本まで LW に載せる。ここでは、複数の IO ロジックの
//! リセットに届くネットを載せる（シリアライザのリセットの届く時刻がそろわないと、IO ごとに動き出す拍がずれる）。
//! 入口は出発点にいちばん近いもの、トラックは中心でその入口のコードを選べる空いているもの。

use std::collections::HashSet;

use gowin_chipdb::arch::{Arch, NodeId, PipId};

use crate::router::{LwPlan, RouteNet};

/// LW に載せる、IO ロジックのリセットの終点の数の下限。
const MIN_IOL_RESETS: usize = 2;

/// GW5AT-60B で LW に載せるネットの、ファンアウトの下限。
const G5_MIN_FANOUT: usize = 64;
/// GW5AT-60B: LW を使うと速くなる距離の差（タイル）。一般配線を 1 タイル 50 ps、LW の中心と区間を合わせて 1.1 ns とみると、
/// いちばん遠い終点までの距離が入口までの距離より 22 タイル以上長ければ LW の方が速い。
const G5_GAIN: i32 = 22;

pub fn plan(arch: &Arch, nets: &mut [RouteNet], iol_reset: &HashSet<NodeId>) {
    let Some(lw) = arch.lw.as_ref() else { return };
    if std::env::var_os("GOWIN_NO_LW").is_some() {
        return;
    }
    if lw.g5.is_some() {
        plan_g5(arch, lw, nets);
        return;
    }
    // 複数の IO ロジックのリセットに届くネット
    let mut cand: Vec<(usize, usize)> = nets
        .iter()
        .enumerate()
        .filter(|(_, n)| !n.is_clock && n.sources.len() == 1)
        .map(|(i, n)| (i, n.sinks.iter().filter(|s| iol_reset.contains(s)).count()))
        .filter(|&(_, k)| k >= MIN_IOL_RESETS)
        .collect();
    cand.sort_by_key(|&(i, k)| (std::cmp::Reverse(k), std::cmp::Reverse(nets[i].sinks.len()), i));
    let mut used_track = [false; 8];
    let mut used_entry: HashSet<usize> = HashSet::new();
    let pos = |n: NodeId| {
        let (x, y, _) = arch.node_root[n as usize];
        (x as i32, y as i32)
    };
    for (i, _) in cand {
        let net = &nets[i];
        let (sx, sy) = pos(net.sources[0]);
        // 入口を近い順に、選べる空いたトラックがあるもの
        let mut entries: Vec<usize> = (0..lw.entries.len()).filter(|e| !used_entry.contains(e)).collect();
        entries.sort_by_key(|&e| {
            let (x, y, _) = &lw.entries[e];
            ((*x as i32 - sx).abs() + (*y as i32 - sy).abs(), e)
        });
        let mut chosen = None;
        'search: for e in entries {
            let (ex, ey, code) = &lw.entries[e];
            let Some(entry) = arch.node(*ex, *ey, &lw.entry_wires[e]) else { continue };
            for k in (0..8).filter(|&k| !used_track[k]) {
                if let Some(fixed) = fixed_pips(arch, lw, k, code, &net.sinks) {
                    chosen = Some((e, k, LwPlan { entry, fixed }));
                    break 'search;
                }
            }
        }
        let Some((e, k, p)) = chosen else { continue };
        if std::env::var_os("GOWIN_ROUTE_STATS").is_some() {
            eprintln!("LW: ネット {} をトラック {k}（入口 X{}Y{}）に載せる", net.name, lw.entries[e].0, lw.entries[e].1);
        }
        used_track[k] = true;
        used_entry.insert(e);
        nets[i].lw = Some(p);
    }
}

/// GW5AT-60B: ファンアウトが大きく、遠い終点のあるネットを、LW の方が速くなるものだけ載せる（公式ツールは USB3 の設計で
/// リセットや FIFO の制御のネットを 6 本載せる）。中心ではどのトラックもどの入口のコードも選べるので、ファンアウトの大きい
/// ネットから順に、空いている入口のうち出発点にいちばん近いものと、空いているトラックを割り当てる（得が [`G5_GAIN`] 以下なら
/// 載せない）。出発点の近くの終点は一般配線で行く（[`crate::router`] の LW_NEAR_SOURCE）。
fn plan_g5(arch: &Arch, lw: &gowin_chipdb::lw::LwDesc, nets: &mut [RouteNet]) {
    let Some(g) = &lw.g5 else { return };
    let pos = |n: NodeId| {
        let (x, y, _) = arch.node_root[n as usize];
        (x as i32, y as i32)
    };
    let dist = |a: (i32, i32), b: (i32, i32)| (a.0 - b.0).abs() + (a.1 - b.1).abs();
    // (ネット, 出発点, いちばん遠い終点までの距離)
    let mut cand: Vec<(usize, (i32, i32), i32)> = nets
        .iter()
        .enumerate()
        .filter(|(_, n)| !n.is_clock && n.sources.len() == 1 && n.sinks.len() >= G5_MIN_FANOUT)
        .map(|(i, n)| {
            let s = pos(n.sources[0]);
            (i, s, n.sinks.iter().map(|&t| dist(s, pos(t))).max().unwrap_or(0))
        })
        .collect();
    let entry_pos = |e: usize| (lw.entries[e].0 as i32, lw.entries[e].1 as i32);
    // ファンアウトの大きいネットから（一般配線では大きいほど遅い）
    cand.sort_by_key(|&(i, _, _)| (std::cmp::Reverse(nets[i].sinks.len()), i));
    let mut free: Vec<usize> = (0..lw.entries.len()).collect();
    let mut k = 0;
    for (i, s, far) in cand {
        if k == 8 {
            break;
        }
        // 空いている入口のうち出発点にいちばん近いもの
        let Some(&e) = free.iter().min_by_key(|&&e| (dist(s, entry_pos(e)), e)) else { break };
        let gain = far - dist(s, entry_pos(e));
        if gain <= G5_GAIN {
            continue;
        }
        let (ex, ey, code) = &lw.entries[e];
        let find = |w: &str| arch.strs.get(w);
        let (Some(entry), Some(fixed)) = (
            arch.node(*ex, *ey, &lw.entry_wires[e]),
            find(code).zip(find(&gowin_chipdb::lw::Gw5aLw::track_wire(k))).and_then(|(c, t)| arch.find_pip(g.mux.0 as u16, g.mux.1 as u16, c, t)),
        ) else {
            continue;
        };
        if std::env::var_os("GOWIN_ROUTE_STATS").is_some() {
            eprintln!("LW: ネット {} をトラック {k}（入口 X{ex}Y{ey}、得 {gain} タイル）に載せる", nets[i].name);
        }
        free.retain(|&x| x != e);
        nets[i].lw = Some(LwPlan { entry, fixed: vec![fixed] });
        k += 1;
    }
}

/// トラック k で入口のコード `code` から終点の届く区間までの、中心とスパインの PIP。中心でコードを選べなければ `None`。
fn fixed_pips(arch: &Arch, lw: &gowin_chipdb::lw::LwDesc, k: usize, code: &str, sinks: &[NodeId]) -> Option<Vec<PipId>> {
    let find = |x: usize, y: usize, src: &str, dest: &str| arch.find_pip(x as u16, y as u16, arch.strs.get(src)?, arch.strs.get(dest)?);
    // 終点の届く区間の、スパイン（行・左右）
    let mut need: Vec<&gowin_chipdb::lw::Spine> = Vec::new();
    for &s in sinks {
        let (x, y, _) = arch.node_root[s as usize];
        let (x, y) = (x as usize, y as usize);
        let Some(seg) = arch.lw_segments.iter().find(|g| g.idx == k && g.min_x <= x && x <= g.max_x && g.min_y <= y && y <= g.max_y)
        else {
            continue;
        };
        if let Some(sp) = lw.spines.iter().find(|sp| sp.track == k && sp.row == seg.top_row && sp.left == (seg.x <= lw.split_x))
            && !need.iter().any(|n| std::ptr::eq(*n, sp))
        {
            need.push(sp);
        }
    }
    if need.is_empty() {
        return None;
    }
    let mut pips = Vec::new();
    let mut centers: Vec<(usize, usize, String)> = Vec::new();
    // 中心の PIP を先に（親が先）
    for sp in &need {
        let (cx, cy) = lw.spine_center(sp);
        if !centers.iter().any(|c| c.2 == sp.src) {
            pips.push(find(cx, cy, code, &sp.src)?);
            centers.push((cx, cy, sp.src.clone()));
        }
    }
    for sp in &need {
        pips.push(find(sp.x, sp.y, &sp.src, &sp.dest)?);
    }
    Some(pips)
}
