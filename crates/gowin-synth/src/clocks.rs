//! SDC のクロックの周期を、合成中の設計のクロックのネットに対応づける。
//!
//! 周期は制約のあるポートから、IBUF・BUFG と、rPLL・PLLA・CLKDIV の分周比をたどって決める（内蔵発振器 OSCA は制約がなくても決まる）（STA の `PnrTiming::period` と同じ考え方）。
//! たどれないもの（論理で作ったクロックなど）は制約なしとする。

use std::collections::HashMap;

use wir::{CellKind, Design, Net, Param, PortDir};

/// ネット `n` のクロックの周期（ps）。`clocks` = ポート名 → 周期（ps）。
pub fn period(d: &Design, clocks: &HashMap<String, i64>, n: Net) -> Option<f64> {
    walk(d, clocks, n, 0)
}

fn walk(d: &Design, clocks: &HashMap<String, i64>, n: Net, depth: usize) -> Option<f64> {
    let Net::Cell(c, bit) = n else { return None };
    if depth > 16 {
        return None;
    }
    if let Some(p) = d.ports.iter().find(|p| p.dir != PortDir::Output && p.cell == Some(c)) {
        return (p.width == 1).then(|| clocks.get(&p.name).map(|&x| x as f64))?;
    }
    if let Some(&p) = d.names.iter().find_map(|(name, v)| (v.width() == 1 && v.bit(0) == n).then(|| clocks.get(name))?) {
        return Some(p as f64);
    }
    let CellKind::Target { prim, params, inputs, outputs } = &d.cell(c).kind else { return None };
    let input = |port: &str| {
        let (_, v) = inputs.iter().find(|(p, _)| p == port)?;
        walk(d, clocks, v.bit(0), depth + 1)
    };
    let mut at = 0;
    let port = outputs.iter().find_map(|(p, w)| {
        at += *w as u32;
        (bit < at).then_some(p.as_str())
    })?;
    match prim.as_str() {
        "IBUF" | "BUFG" => input("I"),
        // GW5A 系の内蔵発振器。OSCOUT = 210 MHz / FREQ_DIV
        "OSCA" => Some(1e6 / 210.0 * num(params, "FREQ_DIV", 100.0)?),
        "CLKDIV" => Some(input("HCLKIN")? * num(params, "DIV_MODE", 2.0)?),
        "CLKDIV2" => Some(input("HCLKIN")? * 2.0),
        "rPLL" => {
            // 分周比を動かす使い方やバイパスは扱わない
            let on = |k: &str| matches!(params.get(k), Some(Param::Str(s)) if s.trim().eq_ignore_ascii_case("true"));
            if ["DYN_FBDIV_SEL", "DYN_IDIV_SEL", "CLKOUT_BYPASS", "CLKOUTP_BYPASS", "CLKOUTD_BYPASS"].iter().any(|k| on(k)) {
                return None;
            }
            let main = input("CLKIN")? * (1.0 + num(params, "IDIV_SEL", 0.0)?) / (1.0 + num(params, "FBDIV_SEL", 0.0)?);
            match port {
                "CLKOUT" | "CLKOUTP" => Some(main),
                "CLKOUTD" => Some(main * num(params, "DYN_SDIV_SEL", 2.0)?),
                "CLKOUTD3" => Some(main * 3.0),
                _ => None,
            }
        }
        "PLLA" => {
            // GW5A 系。CLKOUTi = CLKIN / IDIV × FBDIV × (MDIV + MDIV_FRAC/8) / ODIVi（STA の plla_ratios と同じ）。
            // 出力どうしをつなぐ使い方（CLKi_IN_SEL）は扱わない
            let i: u32 = port.strip_prefix("CLKOUT")?.parse().ok()?;
            if num(params, &format!("CLK{i}_IN_SEL"), 0.0)? != 0.0 {
                return None;
            }
            let clkin = input("CLKIN")?;
            if num(params, &format!("CLK{i}_OUT_SEL"), 0.0)? == 1.0 {
                return Some(clkin);
            }
            let m = num(params, "MDIV_SEL", 8.0)? + num(params, "MDIV_FRAC_SEL", 0.0)? / 8.0;
            let mut o = num(params, &format!("ODIV{i}_SEL"), 8.0)?;
            if i == 0 {
                o += num(params, "ODIV0_FRAC_SEL", 0.0)? / 8.0;
            }
            Some(clkin * num(params, "IDIV_SEL", 1.0)? * o / (num(params, "FBDIV_SEL", 1.0)? * m))
        }
        _ => None,
    }
}

/// 数値のパラメータ（なければ `default`、読めなければ None）。
fn num(params: &std::collections::BTreeMap<String, Param>, k: &str, default: f64) -> Option<f64> {
    match params.get(k) {
        None => Some(default),
        Some(Param::Int(i)) => Some(*i as f64),
        Some(Param::Str(s)) => s.trim().parse().ok(),
        Some(Param::Bits(b)) => Some(b.iter().rev().fold(0.0, |a, &x| a * 2.0 + x as u8 as f64)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use wir::Value;

    #[test]
    fn pll_and_div() {
        let mut d = Design::new("t");
        let mut cell = |prim: &str, params: &[(&str, Param)], input: &str, from: Net, outs: &[&str]| {
            let id = d.add(CellKind::Target {
                prim: prim.into(),
                params: params.iter().map(|(k, v)| (k.to_string(), v.clone())).collect(),
                inputs: vec![(input.into(), Value::from(from))],
                outputs: outs.iter().map(|p| (p.to_string(), 1)).collect(),
            });
            move |k: u32| Net::Cell(id, k)
        };
        let osc = cell("OSC", &[], "X", Net::Zero, &["O"])(0);
        let ib = cell("IBUF", &[], "I", osc, &["O"])(0);
        let pll = cell("rPLL", &[("IDIV_SEL", Param::Int(1)), ("FBDIV_SEL", Param::Int(4))], "CLKIN", ib, &["CLKOUT", "CLKOUTD"]);
        let div = cell("CLKDIV", &[("DIV_MODE", Param::Str("5".into()))], "HCLKIN", pll(0), &["CLKOUT"])(0);
        let gated = cell("LUT1", &[], "I0", ib, &["F"])(0);
        d.names.insert("osc".into(), Value::from(osc));
        let c = HashMap::from([("osc".to_string(), 37037i64)]);
        let p = |n| period(&d, &c, n).map(|x| x.round() as i64);
        assert_eq!(p(ib), Some(37037));
        assert_eq!(p(pll(0)), Some(14815));
        assert_eq!(p(pll(1)), Some(29630));
        assert_eq!(p(div), Some(74074));
        assert_eq!(p(gated), None);
    }

    #[test]
    fn osca() {
        // 制約がなくても 210 MHz / FREQ_DIV
        let mut d = Design::new("t");
        let id = d.add(CellKind::Target {
            prim: "OSCA".into(),
            params: [("FREQ_DIV".to_string(), Param::Int(10))].into(),
            inputs: vec![("OSCEN".into(), Value::from(Net::One))],
            outputs: vec![("OSCOUT".into(), 1)],
        });
        assert_eq!(period(&d, &HashMap::new(), Net::Cell(id, 0)).map(|x| x.round() as i64), Some(47619));
    }
}
