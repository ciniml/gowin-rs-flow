//! 配線済みネットの遅延。

use std::collections::HashMap;

use gowin_chipdb::arch::{Arch, NodeId, PipId};

use crate::delay::{Delay, DelayModel};

/// 配線の木の各ノードまでの遅延。ドライバのノードからの和で、`pips` は木になっていること。
pub fn tree_delays(arch: &Arch, dm: &DelayModel, source: NodeId, pips: &[PipId]) -> HashMap<NodeId, Delay> {
    tree_delays_from(arch, dm, &[source], pips)
}

/// 出発点が複数ある木（象限ごとの DCS の出力のスパインから出るクロックなど）の [`tree_delays`]。
pub fn tree_delays_from(arch: &Arch, dm: &DelayModel, sources: &[NodeId], pips: &[PipId]) -> HashMap<NodeId, Delay> {
    // ノードから出る PIP の負荷の合計
    let mut load: HashMap<NodeId, Delay> = HashMap::new();
    let mut up: HashMap<NodeId, PipId> = HashMap::new();
    for &p in pips {
        let pp = &arch.pips[p as usize];
        let l = load.entry(pp.from).or_default();
        *l = *l + dm.pip_load(arch, p);
        up.insert(pp.to, p);
    }
    let mut res: HashMap<NodeId, Delay> = HashMap::new();
    for &source in sources {
        res.insert(source, Delay::default());
    }
    for &p in pips {
        // 遅延が決まっているノードまでさかのぼってから下る
        let mut stack = Vec::new();
        let mut n = arch.pips[p as usize].to;
        while !res.contains_key(&n) {
            let Some(&q) = up.get(&n) else { break };
            stack.push(q);
            n = arch.pips[q as usize].from;
            if stack.len() > pips.len() {
                break; // 閉路（正しい配線では起きない）
            }
        }
        let Some(&base) = res.get(&n) else { continue };
        let mut d = base;
        for q in stack.into_iter().rev() {
            let qq = &arch.pips[q as usize];
            d = d + dm.pip_base(arch, q) + dm.fanout_delay(arch, q, load[&qq.from]);
            res.insert(qq.to, d);
        }
    }
    res
}

/// PIP ごとの遅延（ps、負荷 1 本分のファンアウト遅延を含む）。配線器の費用に使う。
pub fn pip_delays(arch: &Arch, dm: &DelayModel) -> Vec<f32> {
    arch.par_pips(|p| (dm.pip_base(arch, p).max + dm.fanout_delay(arch, p, dm.pip_load(arch, p)).max) as f32)
}
