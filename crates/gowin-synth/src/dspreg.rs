//! DSP の乗算器（MULT9X9・MULT18X18）の前後の FF を、乗算器の中のレジスタ（AREG・BREG・PIPE_REG・OUT_REG）に取り込む。
//! 36 ビットの乗算器（MULTALU36X18・MULT36X36、[`crate::mul`]）も AREG・BREG と OUT_REG（MULT36X36 は OUT0_REG・OUT1_REG の
//! 両方）に取り込む（MULTALU36X18 は PIPE_REG も）。
//! 合成で作った積和（MULTALU18X18・MULTADDALU18X18、[`crate::muladd`]）も同じく、OUT_REG と入力のレジスタ（AREG・BREG・CREG、
//! A0REG・B0REG・A1REG・B1REG・CREG）に取り込む（PIPE_REG は積だけの段なので使わない）。累算のものはすでに OUT_REG を使って
//! いるので、その制御（CLK・CE・RESET）に合う入力の FF だけを取り込む。
//!
//! 乗算器のレジスタは CLK・CE・RESET を共有し、RESET は CE より優先で 0 にする（同期・非同期は `MULT_RESET_MODE`）。
//! 電源投入時（GSR）も 0（Gowin の `prim_sim.v` の MULT18X18 のモデル）。なので取り込めるのは次の FF だけ:
//! - 立ち上がりエッジ。リセット値が 0（リセットなしも可）。初期値が 0 か不定
//! - 1 つの乗算器に取り込む FF は、クロック・CE・リセット（ネット・極性・同期／非同期）がすべて同じ
//!
//! **出力**: DOUT のどのビットも、使い道が上の条件の FF の D だけなら OUT_REG にして、FF の Q を DOUT に付け替える。
//! もう一段 FF が続けば PIPE_REG も使う（どちらも乗算の後ろの 1 段の遅れで、同じ制御を持つので順番は関係ない）。
//! **入力**: A（B）のビットがすべて定数 0 か上の条件の FF の Q なら AREG（BREG）にして、A（B）を FF の D に付け替える。
//! FF に他の使い道があれば FF はそのまま残る（乗算器の中に写しを持つ）。定数 1 のビットがあれば取り込まない
//! （リセット中に 0 になってしまう）。ASIGN・BSIGN は定数なので ASIGN_REG・BSIGN_REG は使わない。

use std::collections::HashMap;

use wir::{CellId, CellKind, Design, FlipFlop, Net, Param, Value};

/// FF の制御（クロック・CE・リセット（ネット・正論理か・非同期か））。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) struct Ctl {
    pub clk: Net,
    pub ce: Option<Net>,
    pub reset: Option<(Net, bool, bool)>,
}

/// FF のビット j が乗算器に取り込めるなら、その制御。
pub(crate) fn ff_ctl(ff: &FlipFlop, j: usize) -> Option<Ctl> {
    if !ff.posedge {
        return None;
    }
    if ff.init.as_ref().is_some_and(|v| v[j]) {
        return None;
    }
    let reset = match &ff.reset {
        None => None,
        Some(r) if r.value[j] => return None,
        Some(r) => Some((r.net, r.active_high, r.asynchronous)),
    };
    Some(Ctl { clk: ff.clk, ce: ff.ce, reset })
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Use {
    /// FF の D のビット
    FfD(CellId, usize),
    Other,
}

fn uses(d: &Design) -> HashMap<Net, Vec<Use>> {
    let mut m: HashMap<Net, Vec<Use>> = HashMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        let id = CellId(i as u32);
        match &c.kind {
            CellKind::Dff(ff) => {
                for (j, n) in ff.d.iter().enumerate() {
                    m.entry(*n).or_default().push(Use::FfD(id, j));
                }
                let mut o = vec![ff.clk];
                o.extend(ff.ce);
                o.extend(ff.reset.as_ref().map(|r| r.net));
                for n in o {
                    m.entry(n).or_default().push(Use::Other);
                }
            }
            k => k.for_each_input(|n| m.entry(n).or_default().push(Use::Other)),
        }
    }
    for v in d.outputs.values() {
        for n in v.iter() {
            m.entry(*n).or_default().push(Use::Other);
        }
    }
    m
}

fn is_mult(k: &CellKind) -> bool {
    matches!(k, CellKind::Target { prim, .. } if matches!(prim.as_str(), "MULT9X9" | "MULT18X18" | "MULTALU36X18" | "MULT36X36"))
}

fn prim_of(k: &CellKind) -> &str {
    match k {
        CellKind::Target { prim, .. } => prim,
        _ => "",
    }
}

/// 合成で作った積和（[`crate::muladd`]。利用者が置いたものは触らない）。
fn is_alu(c: &wir::Cell) -> bool {
    matches!(&c.kind, CellKind::Target { prim, .. } if prim == "MULTALU18X18" || prim == "MULTADDALU18X18")
        && c.name.as_deref().is_some_and(|n| n.starts_with("$muladd"))
}

fn param_set(k: &CellKind, name: &str) -> bool {
    matches!(k, CellKind::Target { params, .. } if matches!(params.get(name), Some(Param::Bits(b)) if b.iter().any(|x| *x)))
}

/// すでにレジスタを使う DSP の制御（CLK・CE・RESET の入力から。負論理のリセットは Not を外す）。
fn dsp_ctl(d: &Design, k: &CellKind) -> Ctl {
    let CellKind::Target { params, .. } = k else { unreachable!() };
    let asynchronous = matches!(params.get("MULT_RESET_MODE"), Some(Param::Str(s)) if s == "ASYNC");
    let ce = input(k, "CE").bit(0);
    let r = input(k, "RESET").bit(0);
    let reset = match r {
        Net::Zero => None,
        Net::Cell(c, 0) => match &d.cells[c.index()].kind {
            CellKind::Not(v) if v.width() == 1 => Some((v.bit(0), false, asynchronous)),
            _ => Some((r, true, asynchronous)),
        },
        _ => Some((r, true, asynchronous)),
    };
    Ctl { clk: input(k, "CLK").bit(0), ce: (ce != Net::One).then_some(ce), reset }
}

fn set_param(k: &mut CellKind, name: &str) {
    if let CellKind::Target { params, .. } = k {
        params.insert(name.into(), Param::Bits(vec![true]));
    }
}

fn input<'a>(k: &'a CellKind, name: &str) -> &'a Value {
    let CellKind::Target { inputs, .. } = k else { unreachable!() };
    &inputs.iter().find(|(n, _)| n == name).expect("乗算器の入力").1
}

fn set_input(k: &mut CellKind, name: &str, v: Value) {
    let CellKind::Target { inputs, .. } = k else { unreachable!() };
    inputs.iter_mut().find(|(n, _)| n == name).expect("乗算器の入力").1 = v;
}

pub fn absorb_dsp_regs(d: &mut Design) {
    let mults: Vec<usize> = (0..d.cells.len()).filter(|&i| is_mult(&d.cells[i].kind) || is_alu(&d.cells[i])).collect();
    for m in mults {
        let id = CellId(m as u32);
        let alu = is_alu(&d.cells[m]);
        // 累算の積和は出力のレジスタをすでに使っている
        let mut ctl: Option<Ctl> = param_set(&d.cells[m].kind, "OUT_REG").then(|| dsp_ctl(d, &d.cells[m].kind));
        // 出力: OUT_REG、続けて PIPE_REG（積和の PIPE_REG は積だけの段なので使わない）
        let prim = prim_of(&d.cells[m].kind).to_string();
        // MULT36X36 の出力のレジスタは OUT0_REG（下位）・OUT1_REG（上位）の両方をそろえて使う（Gowin EDA と同じ）。PIPE_REG は
        // 使わない
        let regs: &[&str] = if prim == "MULT36X36" {
            &["OUT_REG"]
        } else if !alu {
            &["OUT_REG", "PIPE_REG"]
        } else if ctl.is_none() {
            &["OUT_REG"]
        } else {
            &[]
        };
        for &reg in regs {
            let u = uses(d);
            let w = d.cells[m].output_width(d);
            let mut repl: HashMap<Net, Net> = HashMap::new();
            let mut ok = true;
            let mut any = false;
            // 途中で取り込めないと分かることがあるので、制御はすべてのビットを確かめてから ctl に入れる
            let mut c0 = ctl;
            'bits: for i in 0..w {
                let q = Net::Cell(id, i as u32);
                for x in u.get(&q).map(|v| v.as_slice()).unwrap_or(&[]) {
                    let Use::FfD(f, j) = *x else {
                        ok = false;
                        break 'bits;
                    };
                    let CellKind::Dff(ff) = &d.cells[f.index()].kind else { unreachable!() };
                    let Some(c) = ff_ctl(ff, j) else {
                        ok = false;
                        break 'bits;
                    };
                    if c0.is_some_and(|k| k != c) {
                        ok = false;
                        break 'bits;
                    }
                    c0 = Some(c);
                    repl.insert(Net::Cell(f, j as u32), q);
                    any = true;
                }
            }
            if !ok || !any {
                break;
            }
            ctl = c0;
            if prim == "MULT36X36" {
                set_param(&mut d.cells[m].kind, "OUT0_REG");
                set_param(&mut d.cells[m].kind, "OUT1_REG");
            } else {
                set_param(&mut d.cells[m].kind, reg);
            }
            d.map_all_nets(|n| *repl.get(&n).unwrap_or(&n));
        }
        // 入力: AREG・BREG。前置加算器（PADD9・PADD18）の出力を A に受ける乗算器は取り込まない（B の値は C の入口から入る）
        let from_padd = !alu
            && matches!(input(&d.cells[m].kind, "A").bit(0), Net::Cell(c, 0)
                if matches!(&d.cells[c.index()].kind, CellKind::Target { prim, .. } if prim.starts_with("PADD")));
        let ports: &[(&str, &str)] = match &d.cells[m].kind {
            _ if from_padd => &[],
            CellKind::Target { prim, .. } if prim == "MULTALU18X18" => &[("A", "AREG"), ("B", "BREG"), ("C", "CREG")],
            CellKind::Target { prim, .. } if prim == "MULTADDALU18X18" => {
                &[("A0", "A0REG"), ("B0", "B0REG"), ("A1", "A1REG"), ("B1", "B1REG"), ("C", "CREG")]
            }
            _ => &[("A", "AREG"), ("B", "BREG")],
        };
        for &(port, reg) in ports {
            let v = input(&d.cells[m].kind, port).clone();
            let mut nv = Vec::with_capacity(v.width());
            let mut c0 = ctl;
            let mut any = false;
            for n in v.iter() {
                match *n {
                    Net::Zero => nv.push(Net::Zero),
                    Net::Cell(f, j) => {
                        let CellKind::Dff(ff) = &d.cells[f.index()].kind else { break };
                        let Some(c) = ff_ctl(ff, j as usize) else { break };
                        if c0.is_some_and(|k| k != c) {
                            break;
                        }
                        c0 = Some(c);
                        nv.push(ff.d.bit(j as usize));
                        any = true;
                    }
                    _ => break,
                }
            }
            if nv.len() != v.width() || !any {
                continue;
            }
            ctl = c0;
            set_input(&mut d.cells[m].kind, port, Value(nv));
            set_param(&mut d.cells[m].kind, reg);
        }
        let Some(c) = ctl else { continue };
        let rst = match c.reset {
            None => Net::Zero,
            Some((n, true, _)) => n,
            Some((n, false, _)) => d.add_value(CellKind::Not(n.into())).bit(0),
        };
        let asynchronous = c.reset.is_some_and(|r| r.2);
        let k = &mut d.cells[m].kind;
        set_input(k, "CLK", c.clk.into());
        set_input(k, "CE", c.ce.unwrap_or(Net::One).into());
        set_input(k, "RESET", rst.into());
        if let CellKind::Target { params, .. } = k {
            params.insert("MULT_RESET_MODE".into(), Param::Str(if asynchronous { "ASYNC" } else { "SYNC" }.into()));
        }
        assert!(alu || ["AREG", "BREG", "OUT_REG", "OUT0_REG"].iter().any(|r| param_set(k, r)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 出力の一部だけが FF に入る乗算器: 出力のレジスタは使わず、その FF の制御（CE）も残さない。
    /// 入力の FF の制御がそれと違っていても、入力のレジスタには取り込む。
    #[test]
    fn failed_output_leaves_no_control() {
        for in_reg in [false, true] {
            let mut d = Design::new("t");
            let mut src = |w: usize| {
                let id = d.add(CellKind::Target {
                    prim: "SRC".into(),
                    params: Default::default(),
                    inputs: vec![],
                    outputs: [("O".to_string(), w)].into_iter().collect(),
                });
                move |k: usize| Net::Cell(id, k as u32)
            };
            let (clk, ce_out, ce_in, a) = (src(1)(0), src(1)(0), src(1)(0), src(9));
            let ff = |v: Value, ce: Net| CellKind::Dff(FlipFlop { clk, posedge: true, d: v, ce: Some(ce), reset: None, init: None });
            let mut av = Value((0..9).map(a).collect());
            if in_reg {
                av = d.add_value(ff(av, ce_in));
            }
            let z = |p: &str, w: usize| (p.to_string(), Value(vec![Net::Zero; w]));
            let m = d.add(CellKind::Target {
                prim: "MULT9X9".into(),
                params: Default::default(),
                inputs: vec![("A".into(), av), ("B".into(), Value((0..9).map(a).collect())), z("CE", 1), z("CLK", 1), z("RESET", 1)],
                outputs: [("DOUT".to_string(), 18)].into_iter().collect(),
            });
            let q = d.add_value(ff(Net::Cell(m, 0).into(), ce_out));
            d.outputs.insert(0, q);
            d.outputs.insert(1, Net::Cell(m, 1).into());
            absorb_dsp_regs(&mut d);
            let k = &d.cells[m.index()].kind;
            assert!(!param_set(k, "OUT_REG"));
            assert_eq!(param_set(k, "AREG"), in_reg);
            assert_eq!(input(k, "CE").bit(0), if in_reg { ce_in } else { Net::Zero });
        }
    }
}
