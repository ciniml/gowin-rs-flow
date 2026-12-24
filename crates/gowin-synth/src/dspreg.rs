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

/// GW5A 系: 合成で作った乗算器（[`crate::mul`] の MULT12X12・MULTALU27X18）の前後の FF を、乗算器の中のレジスタに取り込む。
/// 出力の側は OREG、続けて PREG（積の段。MULTALU27X18 の ALU は 0 を足すだけなので、どちらも 1 段の遅れ）、入力の側は
/// AREG・BREG。取り込める FF の条件は GW1N と同じ（[`ff_ctl`]。Gowin の prim_sim.v の GW5A のモデルも、RESET が CE より
/// 優先で 0、GSR で 0）。1 つの乗算器の段はすべて同じ制御にし、CLK0・CE0・RESET0 の線を使う。
/// 1 つのタイルの 2 個の MULT12X12 は CLK・CE・RESET を共有するので、MULT12X12 の制御を変えるとタイルが増えることがある。
/// `tiles`（DSP のタイルの数）を超えるなら、その MULT12X12 には取り込まない。
/// 積和（[`crate::muladd`] の `$muladd`）は、出力の側は OREG だけ（PREG は積だけを遅らせ C を遅らせない）で、累算のものは
/// OREG をすでに使っているので取り込まない（入力の FF は、その制御に合うものだけ）。入力の側は C も C_IREG に取り込む。
/// 前置加算器の D は DREG に取り込む。MULTADDALU12X12（積 2 つの積和）の入力は A0REG・B0REG・A1REG・B1REG に取り込む。
pub fn absorb_dsp5a_regs(d: &mut Design, tiles: usize) {
    let cells: Vec<usize> = (0..d.cells.len())
        .filter(|&i| {
            matches!(&d.cells[i].kind, CellKind::Target { prim, .. } if ["MULT12X12", "MULTALU27X18", "MULTADDALU12X12", "MULT27X36"].contains(&prim.as_str()))
                && d.cells[i].name.as_deref().is_some_and(|n| n.starts_with("$mul"))
        })
        .collect();
    // 負論理のリセットの反転（同じリセットの乗算器が同じネットを使い、組になれるように）
    let mut inv: HashMap<Net, Net> = HashMap::new();
    for m in cells {
        let id = CellId(m as u32);
        let small = prim_of(&d.cells[m].kind) == "MULT12X12";
        let muladd = d.cells[m].name.as_deref().is_some_and(|n| n.starts_with("$muladd"));
        let have = muladd.then(|| dsp5a_ctl(d, &d.cells[m].kind)).flatten();
        let outs: &[&str] = if have.is_some() {
            &[]
        } else if muladd {
            &["OREG"]
        } else {
            &["OREG", "PREG"]
        };
        let ins: &[(&str, &str)] = if prim_of(&d.cells[m].kind) == "MULTADDALU12X12" {
            &[("A0", "A0REG"), ("B0", "B0REG"), ("A1", "A1REG"), ("B1", "B1REG")]
        } else if muladd {
            &[("A", "AREG"), ("B", "BREG"), ("D", "DREG"), ("C", "C_IREG")]
        } else if small {
            &[("A", "AREG"), ("B", "BREG")]
        } else {
            &[("A", "AREG"), ("B", "BREG"), ("D", "DREG")]
        };
        // 最初に取り込める段の制御（下の順に試すのと同じ）
        let first = have.or_else(|| {
            (!outs.is_empty()).then(|| out_stage(d, id, None).map(|x| x.0)).flatten().or_else(|| {
                ins.iter().find_map(|(p, _)| in_stage(d, &d.cells[m].kind, p, None).map(|x| x.0))
            })
        });
        let Some(c) = first else { continue };
        let lines = ctl_lines(d, &mut inv, c);
        if small {
            let old = d.cells[m].kind.clone();
            set_lines(&mut d.cells[m].kind, lines, c);
            let over = dsp5a_tiles_used(d) > tiles;
            d.cells[m].kind = old;
            if over {
                continue;
            }
        }
        let mut used = have.is_some();
        for &reg in outs {
            let Some((_, repl)) = out_stage(d, id, Some(c)) else { break };
            set_stage(&mut d.cells[m].kind, reg);
            d.map_all_nets(|n| *repl.get(&n).unwrap_or(&n));
            used = true;
        }
        for &(port, reg) in ins {
            let Some((_, v)) = in_stage(d, &d.cells[m].kind, port, Some(c)) else { continue };
            set_input(&mut d.cells[m].kind, port, v);
            set_stage(&mut d.cells[m].kind, reg);
            used = true;
        }
        if !used {
            continue;
        }
        if have.is_none() {
            set_lines(&mut d.cells[m].kind, lines, c);
        }
    }
}

/// 累算の積和がすでに使っている制御（OREG を使っていれば、CLK0・CE0・RESET0 の線から。負論理のリセットは Not を外す）。
fn dsp5a_ctl(d: &Design, k: &CellKind) -> Option<Ctl> {
    let CellKind::Target { params, .. } = k else { return None };
    if !matches!(params.get("OREG_CLK"), Some(Param::Str(s)) if s != "BYPASS") {
        return None;
    }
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
    Some(Ctl { clk: input(k, "CLK").bit(0), ce: (ce != Net::One).then_some(ce), reset })
}

/// 出力の段: DOUT のどのビットも、使い道が制御 `c`（None ならどれでも、ただしすべて同じ）の FF の D だけなら、その制御と、
/// FF の Q を DOUT に付け替える表。
fn out_stage(d: &Design, id: CellId, c: Option<Ctl>) -> Option<(Ctl, HashMap<Net, Net>)> {
    let u = uses(d);
    let w = d.cells[id.index()].output_width(d);
    let mut repl = HashMap::new();
    let mut c0 = c;
    for i in 0..w {
        let q = Net::Cell(id, i as u32);
        for x in u.get(&q).map(|v| v.as_slice()).unwrap_or(&[]) {
            let Use::FfD(f, j) = *x else { return None };
            let CellKind::Dff(ff) = &d.cells[f.index()].kind else { unreachable!() };
            let k = ff_ctl(ff, j)?;
            if c0.is_some_and(|c| c != k) {
                return None;
            }
            c0 = Some(k);
            repl.insert(Net::Cell(f, j as u32), q);
        }
    }
    if repl.is_empty() { None } else { Some((c0?, repl)) }
}

/// 入力の段: ポートのビットがすべて定数 0 か制御 `c` の FF の Q なら、その制御と、FF の D に付け替えた入力。
fn in_stage(d: &Design, k: &CellKind, port: &str, c: Option<Ctl>) -> Option<(Ctl, Value)> {
    let v = input(k, port);
    let mut nv = Vec::with_capacity(v.width());
    let mut c0 = c;
    let mut any = false;
    for n in v.iter() {
        match *n {
            Net::Zero => nv.push(Net::Zero),
            Net::Cell(f, j) => {
                let CellKind::Dff(ff) = &d.cells[f.index()].kind else { return None };
                let k = ff_ctl(ff, j as usize)?;
                if c0.is_some_and(|c| c != k) {
                    return None;
                }
                c0 = Some(k);
                nv.push(ff.d.bit(j as usize));
                any = true;
            }
            _ => return None,
        }
    }
    if any { Some((c0?, Value(nv))) } else { None }
}

/// 制御を乗算器の CLK0・CE0・RESET0 の線にしたもの（CE がなければ 1、負論理のリセットは反転して）。
fn ctl_lines(d: &mut Design, inv: &mut HashMap<Net, Net>, c: Ctl) -> [Net; 3] {
    let rst = match c.reset {
        None => Net::Zero,
        Some((n, true, _)) => n,
        Some((n, false, _)) => *inv.entry(n).or_insert_with(|| d.add_value(CellKind::Not(n.into())).bit(0)),
    };
    [c.clk, c.ce.unwrap_or(Net::One), rst]
}

fn set_lines(k: &mut CellKind, l: [Net; 3], c: Ctl) {
    set_input(k, "CLK", Value(vec![l[0], Net::Zero]));
    set_input(k, "CE", Value(vec![l[1], Net::Zero]));
    set_input(k, "RESET", Value(vec![l[2], Net::Zero]));
    if let CellKind::Target { params, .. } = k {
        let a = c.reset.is_some_and(|r| r.2);
        params.insert("MULT_RESET_MODE".into(), Param::Str(if a { "ASYNC" } else { "SYNC" }.into()));
    }
}

/// GW5A の段のレジスタを CLK0・CE0・RESET0 で使う。
fn set_stage(k: &mut CellKind, reg: &str) {
    if let CellKind::Target { params, .. } = k {
        for (s, v) in [("CLK", "CLK0"), ("CE", "CE0"), ("RESET", "RESET0")] {
            params.insert(format!("{reg}_{s}"), Param::Str(v.into()));
        }
    }
}

/// GW5A の DSP のタイルの使用数: MULTALU27X18 などは 1 個で 1 タイル、MULT12X12 は CLK・CE・RESET が同じものが 2 個で 1 タイル
/// （配置の `gowin-place` の dsp5a.rs と同じ）。
pub(crate) fn dsp5a_tiles_used(d: &Design) -> usize {
    let mut full = 0usize;
    let mut groups: HashMap<Vec<Net>, usize> = HashMap::new();
    for c in &d.cells {
        if let CellKind::Target { prim, inputs, .. } = &c.kind {
            match prim.as_str() {
                "MULT12X12" => {
                    let key: Vec<Net> =
                        inputs.iter().filter(|(p, _)| matches!(p.as_str(), "CLK" | "CE" | "RESET")).flat_map(|(_, v)| v.0.clone()).collect();
                    *groups.entry(key).or_default() += 1;
                }
                "MULTALU27X18" | "MULTADDALU12X12" => full += 1,
                // 続いた 2 タイル
                "MULT27X36" => full += 2,
                _ => {}
            }
        }
    }
    full + groups.values().map(|n| n.div_ceil(2)).sum::<usize>()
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

    /// GW5A: クロックの違う FF を受ける 2 個の MULT12X12 は、タイルが 1 つしかなければどちらも取り込まない（片方だけでも
    /// 制御が分かれて 2 タイルになる）。タイルが 2 つなら両方が取り込む。
    #[test]
    fn dsp5a_tile_limit() {
        for tiles in [1, 2] {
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
            let (clk0, clk1, a) = (src(1)(0), src(1)(0), src(12));
            let mut ms = Vec::new();
            for (i, clk) in [clk0, clk1].into_iter().enumerate() {
                let q = d.add_value(CellKind::Dff(FlipFlop {
                    clk,
                    posedge: true,
                    d: Value((0..12).map(a).collect()),
                    ce: None,
                    reset: None,
                    init: None,
                }));
                let z = |p: &str| (p.to_string(), Value(vec![Net::Zero; 2]));
                let m = d.add_named(
                    CellKind::Target {
                        prim: "MULT12X12".into(),
                        params: Default::default(),
                        inputs: vec![("A".into(), q.clone()), ("B".into(), q), z("CLK"), z("CE"), z("RESET")],
                        outputs: [("DOUT".to_string(), 24)].into_iter().collect(),
                    },
                    format!("$mul{i}$mult12x12"),
                );
                d.outputs.insert(i, Net::Cell(m, 0).into());
                ms.push(m);
            }
            absorb_dsp5a_regs(&mut d, tiles);
            let reg = |m: CellId| matches!(&d.cells[m.index()].kind, CellKind::Target { params, .. } if params.contains_key("AREG_CLK"));
            assert_eq!((reg(ms[0]), reg(ms[1])), (tiles == 2, tiles == 2));
            assert!(dsp5a_tiles_used(&d) <= tiles);
        }
    }
}
