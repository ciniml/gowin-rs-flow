//! LUT の入力ピンの割り当て。
//!
//! LUT の入力は I3 が最も速く（GW1N-9C の C6/I5 で 0.63 ns）、I2、I0・I1 の順に遅い（0.82、1.03、1.10 ns）。
//! 到着の遅い信号ほど速いピンにつなぎ替え、真理値表を並べ替える。すべて LUT4 にする（使わない入力は真理値表に影響しない）。

use std::collections::HashMap;

use gowin_sta::delay::{Delay, DelayModel};
use gowin_sta::graph::TimingGraph;
use serde_json::json;

use crate::design::{Design, Dir, NetId};
use crate::timing::{DelayTable, build_graph};

/// 速い順のピン。
const FAST: [usize; 4] = [3, 2, 0, 1];
/// 配線 1 本の仮の遅延（ps）。
const WIRE: i64 = 450;

fn init_of(v: &serde_json::Value, k: usize) -> Option<u16> {
    let n = match v {
        serde_json::Value::String(s) => u64::from_str_radix(s, 2).ok()?,
        v => v.as_u64()?,
    };
    Some((n & ((1u64 << (1 << k)) - 1)) as u16)
}

/// `placed` が None（配置の前）なら仮の配線遅延で、あれば配置した位置の間の遅延で到着時刻を求めて決める。
pub fn assign(d: &mut Design, dm: &DelayModel, placed: Option<&DelayTable>) {
    // 到着時刻を求め、ピンを入れ替える。入れ替えで到着時刻が変わるので数回くり返す
    for _ in 0..3 {
        let (g, ids) = build_graph(d, dm);
        let route = wires(d, &g, &ids, placed);
        // LUT の入力 (セル, ネット) ごとの到着時刻
        let drv = g.net_arrivals(&route);
        let mut arrival: HashMap<(usize, NetId), i64> = HashMap::new();
        for (p, w) in g.pins.iter().zip(&route) {
            if !p.out && g.cell_types[p.cell].starts_with("LUT") {
                arrival.insert((ids[p.cell], p.net), drv[p.net] + w.max);
            }
        }
        for c in 0..d.cells.len() {
            let Some(k) = d.cells[c].typ.strip_prefix("LUT").and_then(|s| s.parse::<usize>().ok()) else { continue };
            if d.cells[c].dead || k > 4 || crate::pack::is_ssram_lut(&d.cells[c]) {
                continue;
            }
            let Some(init) = d.cells[c].params.get("INIT").and_then(|v| init_of(v, k)) else { continue };
            let mut ins: Vec<(usize, NetId)> = (0..k).filter_map(|i| Some((i, d.cells[c].port(&format!("I{i}"))?))).collect();
            let arr = |n: NetId| if n == d.vcc || n == d.gnd { i64::MIN } else { arrival.get(&(c, n)).copied().unwrap_or(0) };
            ins.sort_by_key(|&(i, n)| (std::cmp::Reverse(arr(n)), i));
            // 新しいピン → 古いピン
            let pins: Vec<(usize, usize, NetId)> = ins.iter().zip(FAST).map(|(&(old, n), new)| (new, old, n)).collect();
            let mut out = 0u16;
            for a in 0..16usize {
                // つながっていない古い入力は 1（未使用の LUT 入力の値）とみなす
                let mut o = (1usize << k) - 1;
                for &(new, old, _) in &pins {
                    if a >> new & 1 == 0 {
                        o &= !(1 << old);
                    }
                }
                out |= (init >> o & 1) << a;
            }
            let cell = &mut d.cells[c];
            cell.ports.retain(|p| !(p.name.starts_with('I') && p.dir == Dir::In));
            cell.typ = "LUT4".into();
            cell.params.insert("INIT".into(), json!(format!("{out:016b}")));
            for (new, _, n) in pins {
                d.connect(c, &format!("I{new}"), Dir::In, n);
            }
        }
    }
}

/// 配線の遅延の見積もり（キャリーと LUT → FF は 0）。
fn wires(d: &Design, g: &TimingGraph, ids: &[usize], placed: Option<&DelayTable>) -> Vec<Delay> {
    let at = |p: usize| d.cells[ids[g.pins[p].cell]].bel.as_ref().map(|&(x, y, _)| (x as u32, y as u32));
    g.pins
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let mux_data = g.cell_types[p.cell].starts_with("MUX2_LUT") && p.port != "S0";
            if mux_data || p.out || p.port == "CIN" || p.port == "D" || p.port == "CLK" {
                return Delay::default();
            }
            let t = placed.and_then(|t| Some(t.get(at(g.driver[p.net]?)?, at(i)?) as i64)).unwrap_or(WIRE);
            Delay { min: t, max: t }
        })
        .collect()
}
