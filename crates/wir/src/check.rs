//! IR の整合性検査: 幅の一致、参照先の存在、組合せループ。

use thiserror::Error;

use crate::{CellId, CellKind, Design, Net, Param};

#[derive(Debug, Error)]
pub enum CheckError {
    #[error("セル c{0} ({1}): {2}")]
    Cell(u32, String, String),
    #[error("組合せループ: {0}")]
    CombLoop(String),
}

pub fn check(design: &Design) -> Result<(), Vec<CheckError>> {
    let mut errs = Vec::new();
    let n = design.cells.len();
    for (i, c) in design.cells.iter().enumerate() {
        let name = c.name.clone().unwrap_or_default();
        let mut bad = |msg: String| errs.push(CheckError::Cell(i as u32, name.clone(), msg));
        let mut refs_ok = true;
        c.kind.for_each_input(|x| {
            if let Net::Cell(d, b) = x
                && (d.index() >= n || b as usize >= design.cells[d.index()].output_width(design))
            {
                refs_ok = false;
            }
        });
        if !refs_ok {
            bad("存在しないセル出力を参照している".into());
        }
        match &c.kind {
            CellKind::And(a, b)
            | CellKind::Or(a, b)
            | CellKind::Xor(a, b)
            | CellKind::Add(a, b)
            | CellKind::Sub(a, b)
            | CellKind::Mul(a, b)
            | CellKind::Eq(a, b)
            | CellKind::Lt { a, b, .. }
                if a.width() != b.width() =>
            {
                bad(format!("入力の幅が違う: {} と {}", a.width(), b.width()))
            }
            CellKind::Mux { f, t, .. } if f.width() != t.width() => {
                bad(format!("Mux の入力の幅が違う: {} と {}", f.width(), t.width()))
            }
            CellKind::Lut { table, inputs } if inputs.len() > 6 || (inputs.len() < 6 && *table >> (1u64 << inputs.len()) != 0) => {
                bad("LUT の真理値表が入力数に合わない".into())
            }
            CellKind::Dff(ff) => {
                if let Some(r) = &ff.reset
                    && r.value.len() != ff.d.width()
                {
                    bad("リセット値の幅が違う".into());
                }
            }
            _ => {}
        }
    }
    if errs.is_empty()
        && let Some(cycle) = find_comb_loop(design)
    {
        let s: Vec<String> = cycle
            .iter()
            .map(|c| {
                let cell = design.cell(*c);
                format!("c{}{}", c.0, cell.name.as_ref().map(|x| format!("({x})")).unwrap_or_default())
            })
            .collect();
        errs.push(CheckError::CombLoop(s.join(" -> ")));
    }
    if errs.is_empty() { Ok(()) } else { Err(errs) }
}

/// 組合せセルだけをたどってループを探す（反復 DFS）。
pub fn find_comb_loop(design: &Design) -> Option<Vec<CellId>> {
    let n = design.cells.len();
    // 0: 未訪問, 1: 訪問中, 2: 完了
    let mut state = vec![0u8; n];
    let mut parent = vec![u32::MAX; n];
    let inputs_of = |i: usize| {
        let mut v = Vec::new();
        let kind = &design.cells[i].kind;
        if let CellKind::Target { prim, params, inputs, .. } = kind
            && prim.starts_with("MULT")
            && !kind.is_sequential_or_source()
        {
            // DSP: 入力のレジスタ（AREG・CREG など）を使うポートは組合せの経路でない
            for (port, val) in inputs {
                let reg = format!("{port}REG");
                let set = match params.get(&reg) {
                    Some(Param::Bits(b)) => b.iter().any(|x| *x),
                    Some(Param::Int(x)) => *x != 0,
                    _ => false,
                };
                if !set {
                    for x in val.iter() {
                        if let Net::Cell(c, _) = x {
                            v.push(c.index());
                        }
                    }
                }
            }
            v.sort_unstable();
            v.dedup();
        } else if !kind.is_sequential_or_source() {
            kind.for_each_input(|x| {
                if let Net::Cell(c, _) = x {
                    v.push(c.index());
                }
            });
            v.sort_unstable();
            v.dedup();
        }
        v
    };
    for root in 0..n {
        if state[root] != 0 {
            continue;
        }
        let mut stack: Vec<(usize, Vec<usize>, usize)> = vec![(root, inputs_of(root), 0)];
        state[root] = 1;
        while let Some((node, ins, pos)) = stack.last_mut() {
            if *pos < ins.len() {
                let next = ins[*pos];
                *pos += 1;
                if design.cells[next].kind.is_sequential_or_source() {
                    continue;
                }
                match state[next] {
                    0 => {
                        state[next] = 1;
                        parent[next] = *node as u32;
                        let ni = inputs_of(next);
                        stack.push((next, ni, 0));
                    }
                    1 => {
                        let mut cyc = vec![CellId(next as u32)];
                        let mut cur = *node;
                        while cur != next && cur != u32::MAX as usize {
                            cyc.push(CellId(cur as u32));
                            cur = parent[cur] as usize;
                        }
                        cyc.reverse();
                        return Some(cyc);
                    }
                    _ => {}
                }
            } else {
                state[*node] = 2;
                stack.pop();
            }
        }
    }
    None
}
