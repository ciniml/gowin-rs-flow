//! 配置の領域の制約（.cst の `GROUP`・`GRP_LOC`）で、どのセルをどの領域に置くかを決める。
//!
//! 合成で論理のセルの名前は `$c123` になり、インスタンスの階層は残らない。そこで次の順にセルの名前を決める:
//! 1. セルの名前が `$` で始まらなければそれ（プリミティブの `u_trace_tx.u_fifo.mem$sdp0$c233` など）
//! 2. 出力のネットの名前（FF の Q は信号の名前 `u_trace_tx.u_fifo.wptr[3]` になる）
//!
//! 名前で決まらないセル（名前のないネットだけを駆動する LUT・ALU）は、行き先のセルが全部同じ領域なら、その領域に入れる
//! （レジスタの手前の組み合わせ回路が、そのレジスタの領域に入る）。公式ツールはインスタンスの名前を使うので、境界の
//! セルの扱いは少し違う。

use crate::cst::Region;
use crate::design::{Design, Dir};

pub const NONE: u16 = u16::MAX;

/// セル → 領域の番号（[`NONE`] なら制約なし）。
pub fn cell_regions(d: &Design, regions: &[Region]) -> Vec<u16> {
    let mut reg = vec![NONE; d.cells.len()];
    if regions.is_empty() {
        return reg;
    }
    let find = |name: &str| regions.iter().position(|r| r.matches(name)).map_or(NONE, |i| i as u16);
    let mut named = vec![false; d.cells.len()];
    for (i, c) in d.cells.iter().enumerate() {
        if c.dead {
            continue;
        }
        if !c.name.starts_with('$') {
            named[i] = true;
            reg[i] = find(&c.name);
            if reg[i] != NONE {
                continue;
            }
        }
        for p in c.ports.iter().filter(|p| p.dir == Dir::Out) {
            let Some(n) = p.net else { continue };
            let nm = &d.nets[n].name;
            if nm.starts_with('$') {
                continue;
            }
            named[i] = true;
            let r = find(nm);
            if r != NONE {
                reg[i] = r;
                break;
            }
        }
    }
    // ネット → 行き先のセル
    let mut sinks: Vec<Vec<usize>> = vec![Vec::new(); d.nets.len()];
    for (i, c) in d.cells.iter().enumerate() {
        if c.dead {
            continue;
        }
        for p in c.ports.iter().filter(|p| p.dir == Dir::In) {
            if let Some(n) = p.net {
                sinks[n].push(i);
            }
        }
    }
    // 名前で決まらないセルを、行き先から決める（決まらなくなるまで）
    loop {
        let mut changed = false;
        for (i, c) in d.cells.iter().enumerate() {
            if c.dead || named[i] || reg[i] != NONE {
                continue;
            }
            // 行き先がすべて同じ領域のときだけ（行き先のないセルは決めない）
            let mut r = NONE;
            let mut bad = false;
            for p in c.ports.iter().filter(|p| p.dir == Dir::Out) {
                let Some(n) = p.net else { continue };
                for &s in &sinks[n] {
                    if reg[s] == NONE || (r != NONE && reg[s] != r) {
                        bad = true;
                        break;
                    }
                    r = reg[s];
                }
                if bad {
                    break;
                }
            }
            if !bad && r != NONE {
                reg[i] = r;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    reg
}
