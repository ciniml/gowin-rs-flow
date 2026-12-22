//! DSP（GW1N / GW2A 系）の乗算器 MULT9X9・MULT18X18 のヒューズ。Apicula の `gowin_pack.py` の
//! `get_MULT9X9_fuses`・`get_MULT18X18_fuses`・`set_mult9x9_attrvals`・`common_dsp_handler` を移植したもの。
//! セルは nextpnr のパッキング後の形（BEL は `MULT9X9<mac><idx>`・`MULT18X18<mac><idx>`、属性 `CE`・`CLK`・`RESET` は
//! DSP のマクロの共有の入力の番号、`NET_ASEL`・`NET_BSEL` は SEL の接続先）。前置加算器の場所取りの `DUMMY_CELL` はヒューズを持たない。

use std::collections::HashSet;

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::ChipDb;

use crate::netlist::PlacedCell;

/// DSP は横に 9 タイルを占める。
pub fn tiles(x: usize, y: usize) -> impl Iterator<Item = (usize, usize)> {
    (0..9).map(move |o| (x + o, y))
}

pub fn is_dsp(typ: &str) -> bool {
    matches!(typ, "MULT9X9" | "MULT18X18" | "MULTALU18X18" | "MULTADDALU18X18" | "MULTALU36X18" | "MULT36X36")
}

fn bin(c: &PlacedCell, name: &str) -> Result<i64> {
    match c.params.get(name) {
        Some(v) => i64::from_str_radix(v, 2).map_err(|_| anyhow!("{name} が 2 進数でない: {v}")),
        None => Ok(0),
    }
}

fn attr_bin(c: &PlacedCell, name: &str) -> Result<i64> {
    match c.attrs.get(name) {
        Some(v) => i64::from_str_radix(v, 2).map_err(|_| anyhow!("{name} が 2 進数でない: {v}")),
        None => Ok(0),
    }
}

/// `(マクロの番号, ブロックの番号)`。BEL の名前の末尾 2 文字。
fn indices(c: &PlacedCell) -> Result<(usize, usize)> {
    let b = c.idx.as_bytes();
    if b.len() < 2 {
        bail!("{}: DSP の BEL の番号が短い: {}", c.name, c.idx);
    }
    let d = |x: u8| (x as char).to_digit(10).map(|v| v as usize).ok_or_else(|| anyhow!("{}: BEL の番号が数でない", c.name));
    Ok((d(b[b.len() - 2])?, d(b[b.len() - 1])?))
}

/// 属性の組と、ヒューズの表の名前（`DSP<mac>`）。MULT36X36 は 2 つのマクロ（`DSP0`・`DSP1`）。
pub fn attrvals(db: &ChipDb, c: &PlacedCell) -> Result<Vec<(HashSet<i64>, String)>> {
    let conv = |names: &[(String, String)]| -> Result<HashSet<i64>> {
        let mut av = HashSet::new();
        for (a, v) in names {
            db.add_attr_val("DSP", "dsp", a, v, &mut av)?;
        }
        Ok(av)
    };
    let mut names: Vec<(String, String)> = Vec::new();
    if c.typ == "MULT36X36" {
        let mut res = Vec::new();
        for mac in 0..2 {
            names.clear();
            mult36x36(c, mac, &mut names)?;
            res.push((conv(&names)?, format!("DSP{mac}")));
        }
        return Ok(res);
    }
    // MULTALU18X18・MULTADDALU18X18・MULTALU36X18 の BEL は `<名前><mac>`（マクロ全体）。表は `DSP<mac>`（`dsp_mod_bel_idx`）
    if matches!(c.typ.as_str(), "MULTALU18X18" | "MULTADDALU18X18" | "MULTALU36X18") {
        let mac = c.idx.chars().last().and_then(|ch| ch.to_digit(10)).ok_or_else(|| anyhow!("{}: DSP の BEL の番号がない: {}", c.name, c.idx))?;
        match c.typ.as_str() {
            "MULTALU18X18" => multalu18x18(c, &mut names)?,
            "MULTADDALU18X18" => multaddalu18x18(c, &mut names)?,
            _ => {
                let mode = bin(c, "MULTALU36X18_MODE")?;
                let accload = c.attrs.get("NET_ACCLOAD").cloned().unwrap_or_default();
                multalu36x18(c, mode, &accload, bin(c, "OUT_REG")?, false, &mut names)?;
            }
        }
        return Ok(vec![(conv(&names)?, format!("DSP{mac}"))]);
    }
    let (mac, idx) = indices(c)?;
    let padd = c.attrs.contains_key("PADD");
    match c.typ.as_str() {
        "MULT9X9" => {
            names.push(("M9MODE_EN".into(), "ENABLE".into()));
            mult9x9(c, idx, &mut names)?;
            if padd {
                padd9(idx, &mut names);
            }
        }
        "MULT18X18" => {
            for i in [idx * 2, idx * 2 + 1] {
                mult9x9(c, i, &mut names)?;
                if padd {
                    padd9(i, &mut names);
                }
            }
        }
        t => bail!("未対応の DSP {t}"),
    }
    Ok(vec![(conv(&names)?, format!("DSP{mac}"))])
}

/// `get_MULT36X36_fuses`: マクロ 0 は MULTALU36X18 のモード 1（ACCLOAD = 0、鎖へ出す）、マクロ 1 はモード 2（A*B + CASI）。
/// どちらも MATCH（2 つのマクロの間で A・B を渡す）を立てる。OUT0_REG・OUT1_REG は下位・上位 36 ビットの出力のレジスタ。
fn mult36x36(c: &PlacedCell, mac: usize, out: &mut Vec<(String, String)>) -> Result<()> {
    let mut v = Vec::new();
    let mut a = |x: &str, y: &str| out.push((x.to_string(), y.to_string()));
    if mac == 0 {
        a("OR2CASCADE_EN", "ENABLE");
    } else {
        a("CSGIN_EXT", "ENABLE");
        a("CSIGN_PRE", "ENABLE");
        a("OPCD_4", "1");
    }
    for n in ["IRNS_IRMATCHH_9", "IRNS_IRMATCHL_8", "IRBY_IRMATCHH_9", "IRBY_IRMATCHL_8", "MATCH_SHFEN"] {
        a(n, "ENABLE");
    }
    let oreg = bin(c, if mac == 0 { "OUT0_REG" } else { "OUT1_REG" })?;
    multalu36x18(c, if mac == 0 { 1 } else { 2 }, "GND", oreg, mac == 0, &mut v)?;
    for (k, x) in v {
        // C を使わないので C のレジスタの迂回（CIR_BYP）も立てない（Gowin EDA と同じ。Apicula は立てる）
        let skip = matches!(k.as_str(), "IRASHFEN_0" | "RCISEL_1" | "RCISEL_3" | "CIR_BYPL_0" | "CIR_BYPH_1") || (mac == 1 && k == "OPCD_5");
        if !skip {
            out.push((k, x));
        }
    }
    Ok(())
}

/// `set_multalu36x18_attrvals`。モード 0（A*B ± C）、1（ACC + A*B）、2（A*B + CASI）。`m36_lo`: MULT36X36 のマクロ 0
/// （出力のレジスタは下位 18 ビットの OREG0 L だけ。残りは常に迂回）。
fn multalu36x18(c: &PlacedCell, mode: i64, accload: &str, oreg: i64, m36_lo: bool, out: &mut Vec<(String, String)>) -> Result<()> {
    if !(0..=2).contains(&mode) {
        bail!("{}: MULTALU36X18_MODE が 0〜2 でない: {mode}", c.name);
    }
    let (ce, clk, rst) = ce_clk_rst(c)?;
    let mut a = |x: String, y: &str| out.push((x, y.to_string()));
    a("RCISEL_1".into(), "1");
    a("RCISEL_3".into(), "1");
    for n in ["OR2CIB_EN0L_0", "OR2CIB_EN0H_1", "OR2CIB_EN1L_2", "OR2CIB_EN1H_3"] {
        a(n.into(), "ENABLE");
    }
    a("ALU_EN".into(), "ENABLE");
    for i in [5, 6] {
        for k in ["CINBY", "CINNS", "CPRBY", "CPRNS"] {
            a(format!("{k}_{i}"), "ENABLE");
        }
    }
    if c.attrs.contains_key("USE_CASCADE_IN") {
        a("CSGIN_EXT".into(), "ENABLE");
        a("CSIGN_PRE".into(), "ENABLE");
    }
    if c.attrs.contains_key("USE_CASCADE_OUT") {
        a("OR2CASCADE_EN".into(), "ENABLE");
    }
    a("OPCD_0".into(), "1");
    a("OPCD_9".into(), "1");
    match mode {
        0 => {
            a("OPCD_4".into(), "1");
            a("OPCD_5".into(), "1");
            if bin(c, "C_ADD_SUB")? == 1 {
                a("OPCD_8".into(), "1");
            }
        }
        2 => a("OPCD_5".into(), "1"),
        _ => match accload {
            "VCC" => {
                a("OPCD_4".into(), "1");
                a("OPCD_6".into(), "1");
                a("OR2CASCADE_EN".into(), "ENABLE");
            }
            "GND" => {}
            _ => {
                a("OPCDDYN_4".into(), "ENABLE");
                a("OPCDDYN_6".into(), "ENABLE");
                a("OR2CASCADE_EN".into(), "ENABLE");
            }
        },
    }
    let sync = c.params.get("MULT_RESET_MODE").is_none_or(|v| v == "SYNC");
    for (r, off) in [("A", 0), ("B", 2)] {
        if bin(c, &format!("{r}REG"))? == 0 {
            for k in 0..2 {
                for (i, h) in LH {
                    a(format!("IRBY_IREG{k}{r}{h}_{}", 4 * k + off + i), "ENABLE");
                    a(format!("IRNS_IREG{k}{r}{h}_{}", 4 * k + off + i), "ENABLE");
                }
            }
        } else {
            for k in 0..2 {
                for h in ["L", "H"] {
                    a(format!("CE{h}MUX_REGM{r}{k}"), &ce);
                    a(format!("CLK{h}MUX_REGM{r}{k}"), &clk);
                    a(format!("RST{h}MUX_REGM{r}{k}"), &rst);
                    if sync {
                        a(format!("RSTGEN{h}MUX_REGM{r}{k}"), "SYNC");
                    }
                }
            }
        }
    }
    if bin(c, "CREG")? == 0 {
        for (i, h) in LH {
            a(format!("CIR_BYP{h}_{i}"), "1");
        }
    } else {
        for h in ["L", "H"] {
            a(format!("CE{h}MUX_CREG"), &ce);
            a(format!("CLK{h}MUX_CREG"), &clk);
            a(format!("RST{h}MUX_CREG"), &rst);
            if sync {
                a(format!("RSTGEN{h}MUX_REGC0"), "SYNC");
            }
        }
    }
    for (s, k0) in [("ASIGN", 0), ("BSIGN", 1)] {
        if bin(c, &format!("{s}_REG"))? == 0 {
            for k in 0..2 {
                a(format!("CINNS_{}", k0 + 3 * k), "ENABLE");
                a(format!("CINBY_{}", k0 + 3 * k), "ENABLE");
            }
        } else {
            for k in 0..2 {
                a(format!("CEMUX_{s}{k}1"), &ce);
                a(format!("CLKMUX_{s}{k}1"), &clk);
                a(format!("RSTMUX_{s}{k}1"), &rst);
                if sync {
                    a(format!("RSTGENMUX_{s}{k}1"), "SYNC");
                }
            }
        }
    }
    if bin(c, "PIPE_REG")? == 0 {
        for k in 0..2 {
            for j in [0, 1] {
                a(format!("CPRNS_{}", j + 3 * k), "ENABLE");
                a(format!("CPRBY_{}", j + 3 * k), "ENABLE");
            }
            for (i, h) in LH {
                a(format!("PPREG{k}_NS{h}_{}", 2 * k + i), "ENABLE");
                a(format!("PPREG{k}_BYP{h}_{}", 2 * k + i), "ENABLE");
            }
        }
    } else {
        for k in 0..2 {
            for i in ["A", "B"] {
                a(format!("CEMUX_{i}SIGN{k}2"), &ce);
                a(format!("CLKMUX_{i}SIGN{k}2"), &clk);
                a(format!("RSTMUX_{i}SIGN{k}2"), &rst);
            }
            for h in ["L", "H"] {
                a(format!("CE{h}MUX_REGP{k}"), &ce);
                a(format!("CLK{h}MUX_REGP{k}"), &clk);
                a(format!("RST{h}MUX_REGP{k}"), &rst);
            }
            if sync {
                a(format!("RSTGENMUX_ASIGN{k}2"), "SYNC");
                a(format!("RSTGENMUX_BSIGN{k}2"), "SYNC");
                a(format!("RSTGENLMUX_REGP{k}"), "SYNC");
                a(format!("RSTGENHMUX_REGP{k}"), "SYNC");
            }
        }
    }
    if m36_lo {
        for n in ["OREG0_NSH_1", "OREG0_BYPH_1", "OREG1_NSL_2", "OREG1_BYPL_2", "OREG1_NSH_3", "OREG1_BYPH_3"] {
            a(n.into(), "ENABLE");
        }
        if oreg == 0 {
            a("OREG0_NSL_0".into(), "ENABLE");
            a("OREG0_BYPL_0".into(), "ENABLE");
        } else {
            a("CELMUX_OREG0".into(), &ce);
            a("CLKLMUX_OREG0".into(), &clk);
            a("RSTLMUX_OREG0".into(), &rst);
            if sync {
                a("RSTGENLMUX_OREG0".into(), "SYNC");
            }
        }
    } else if oreg == 0 {
        for k in 0..2 {
            a(format!("OREG{k}_NSL_{}", 2 * k), "ENABLE");
            a(format!("OREG{k}_BYPL_{}", 2 * k), "ENABLE");
            a(format!("OREG{k}_NSH_{}", 2 * k + 1), "ENABLE");
            a(format!("OREG{k}_BYPH_{}", 2 * k + 1), "ENABLE");
        }
    } else {
        for k in 0..2 {
            for h in ["L", "H"] {
                a(format!("CE{h}MUX_OREG{k}"), &ce);
                a(format!("CLK{h}MUX_OREG{k}"), &clk);
                a(format!("RST{h}MUX_OREG{k}"), &rst);
            }
        }
        if sync {
            for h in ["L", "H"] {
                a(format!("RSTGEN{h}MUX_OREG0"), "SYNC");
                a(format!("RSTGEN{h}MUX_OREG1"), "SYNC");
            }
        }
    }
    // MULT36X36 は ACCLOAD のレジスタを使わない（Apicula は 0 にする）
    if c.typ == "MULT36X36" {
        a("CINNS_2".into(), "ENABLE");
        a("CINBY_2".into(), "ENABLE");
        a("CPRNS_2".into(), "ENABLE");
        a("CPRBY_2".into(), "ENABLE");
        return Ok(());
    }
    accload_regs(c, &ce, &clk, &rst, sync, &mut a)?;
    Ok(())
}

/// `set_mult9x9_attrvals`。`idx` はマクロの中の 9x9 のブロックの番号（0〜3）。
fn mult9x9(c: &PlacedCell, idx: usize, out: &mut Vec<(String, String)>) -> Result<()> {
    // Apicula の名前は is_even だが、値は idx の最下位ビット（奇数のとき H）
    let odd = idx & 1 == 1;
    let p = idx / 2;
    let hl = if odd { "H" } else { "L" };
    let mut a = |x: String, y: &str| out.push((x, y.to_string()));

    let ce = attr_bin(c, "CE")?;
    let clk = attr_bin(c, "CLK")?;
    let rst = attr_bin(c, "RESET")?;
    let ce_val = if ce != 0 { format!("CEIN{ce}") } else { "UNKNOWN".into() };
    let clk_val = if clk != 0 { format!("CLKIN{clk}") } else { "UNKNOWN".into() };
    let rst_val = if rst != 0 { format!("RSTIN{rst}") } else { "UNKNOWN".into() };

    a(format!("IRASHFEN_{p}"), "1");
    a(format!("IRBSHFEN_{p}"), "1");
    if p != 0 {
        a("MATCH_SHFEN".into(), "ENABLE");
    }
    a(format!("OR2CIB_EN{p}{hl}_{idx}"), "ENABLE");

    let sel = |n: &str| c.attrs.get(n).cloned().unwrap_or_default();
    match sel("NET_ASEL").as_str() {
        "GND" | "" => {}
        "VCC" => a(format!("AIRMUX1_{p}"), "ENABLE"),
        _ => a(format!("AIRMUX1_SEL_{p}"), "ENABLE"),
    }
    match sel("NET_BSEL").as_str() {
        "GND" | "" => {}
        "VCC" => a(format!("BIRMUX1_{}", p * 2), "ENABLE"),
        _ => {
            a(format!("BIRMUX0_{}", p * 2), "ENABLE");
            a(format!("BIRMUX0_{}", p * 2 + 1), "ENABLE");
            a(format!("BIRMUX1_{}", p * 2), "ENABLE");
            a(format!("BIRMUX1_{}", p * 2 + 1), "ENABLE");
        }
    }

    let sync = c.params.get("MULT_RESET_MODE").is_none_or(|v| v == "SYNC");
    // レジスタの CE・CLK・RESET の選択（`<kind>{H|L}MUX_<reg>`）
    let regs = |a: &mut dyn FnMut(String, &str), reg: &str, gen_name: &str| {
        a(format!("CE{hl}MUX_{reg}"), &ce_val);
        a(format!("CLK{hl}MUX_{reg}"), &clk_val);
        a(format!("RST{hl}MUX_{reg}"), &rst_val);
        if sync {
            a(format!("RSTGEN{hl}MUX_{gen_name}"), "SYNC");
        }
    };
    for r in ['A', 'B'] {
        if bin(c, &format!("{r}REG"))? != 0 {
            let reg = format!("REGM{r}{p}");
            regs(&mut a, &reg, &reg);
        } else {
            let off = if r == 'A' { 0 } else { 2 } + usize::from(odd);
            a(format!("IRBY_IREG{p}{r}{hl}_{}", p * 4 + off), "ENABLE");
            a(format!("IRNS_IREG{p}{r}{hl}_{}", p * 4 + off), "ENABLE");
        }
        if bin(c, &format!("{r}SIGN_REG"))? == 0 {
            let si = p * 3 + if r == 'A' { 0 } else { 1 };
            a(format!("CINBY_{si}"), "ENABLE");
            a(format!("CINNS_{si}"), "ENABLE");
        } else {
            a(format!("CEMUX_{r}SIGN{p}1"), &ce_val);
            a(format!("CLKMUX_{r}SIGN{p}1"), &clk_val);
            a(format!("RSTMUX_{r}SIGN{p}1"), &rst_val);
            if sync {
                a(format!("RSTGENMUX_{r}SIGN{p}1"), "SYNC");
            }
        }
    }

    if bin(c, "PIPE_REG")? != 0 {
        for s in ["ASIGN", "BSIGN"] {
            a(format!("CEMUX_{s}{p}2"), &ce_val);
            a(format!("CLKMUX_{s}{p}2"), &clk_val);
            a(format!("RSTMUX_{s}{p}2"), &rst_val);
        }
        a(format!("CE{hl}MUX_REGP{p}"), &ce_val);
        a(format!("CLK{hl}MUX_REGP{p}"), &clk_val);
        a(format!("RST{hl}MUX_REGP{p}"), &rst_val);
        if sync {
            a(format!("RSTGENMUX_ASIGN{p}2"), "SYNC");
            a(format!("RSTGENMUX_BSIGN{p}2"), "SYNC");
            a(format!("RSTGEN{hl}MUX_REGP{p}"), "SYNC");
        }
    } else {
        a(format!("CPRNS_{}", p * 3), "ENABLE");
        a(format!("CPRBY_{}", p * 3), "ENABLE");
        a(format!("CPRNS_{}", p * 3 + 1), "ENABLE");
        a(format!("CPRBY_{}", p * 3 + 1), "ENABLE");
        a(format!("PPREG{p}_NS{hl}_{idx}"), "ENABLE");
        a(format!("PPREG{p}_BYP{hl}_{idx}"), "ENABLE");
    }

    if bin(c, "OUT_REG")? != 0 {
        let reg = format!("OREG{p}");
        regs(&mut a, &reg, &reg);
    } else {
        a(format!("OREG{p}_BYP{hl}_{idx}"), "ENABLE");
        a(format!("OREG{p}_NS{hl}_{idx}"), "ENABLE");
    }

    if bin(c, "SOA_REG")? != 0 {
        regs(&mut a, "REGSD", "REGSD");
    } else if odd {
        a("IRBY_IRMATCHH_9".into(), "ENABLE");
        a("IRNS_IRMATCHH_9".into(), "ENABLE");
    } else {
        a("IRBY_IRMATCHL_8".into(), "ENABLE");
        a("IRNS_IRMATCHL_8".into(), "ENABLE");
    }
    Ok(())
}

/// 前置加算器の出力を乗算器の A にするときに、乗算器の設定に足すもの（9x9 のブロック `idx` ごと）。
/// `set_padd9_attrvals` のうち前置加算器の部分（レジスタなし、BSEL_MODE = 0、鎖なし）。MATCH は立てない。
/// Gowin EDA で PADD9 → MULT9X9・PADD18 → MULT18X18 を置いたビットストリームと、乗算器だけのものとの差に一致する。
fn padd9(idx: usize, out: &mut Vec<(String, String)>) {
    let p = idx / 2;
    let odd = idx & 1;
    let hl = if odd == 1 { "H" } else { "L" };
    let mut a = |x: String, y: &str| out.push((x, y.to_string()));
    a(format!("CINBY_{}", p + 7), "ENABLE");
    a(format!("CINNS_{}", p + 7), "ENABLE");
    if p == 1 {
        a("CIR_BYPH_1".into(), "1");
        a("RCISEL_3".into(), "1");
    } else {
        a("CIR_BYPL_0".into(), "1");
        a("RCISEL_1".into(), "1");
    }
    a(format!("PRAD_MUXA0EN_{p}"), "ENABLE");
    for (r, b) in [('A', 0), ('B', 2)] {
        a(format!("IRNS_PRAD{p}{r}{hl}_{}", p * 4 + b + odd), "ENABLE");
        a(format!("IRBY_PRAD{p}{r}{hl}_{}", p * 4 + b + odd), "ENABLE");
    }
    a(format!("PRAD_MUXB_{}", p * 2), "ENABLE");
    a(format!("AIRMUX0_{p}"), "ENABLE");
    a(format!("BIRMUX0_{}", p * 2), "ENABLE");
}

/// `get_dsp_ce_clk_reset`: レジスタの CE・CLK・RESET に使う共有の入力の名前。
fn ce_clk_rst(c: &PlacedCell) -> Result<(String, String, String)> {
    let f = |n: &str, p: &str| -> Result<String> {
        let v = attr_bin(c, n)?;
        Ok(if v != 0 { format!("{p}{v}") } else { "UNKNOWN".into() })
    };
    Ok((f("CE", "CEIN")?, f("CLK", "CLKIN")?, f("RESET", "RSTIN")?))
}

const LH: [(usize, &str); 2] = [(0, "L"), (1, "H")];
const ABLH: [(&str, &str); 4] = [("A", "L"), ("A", "H"), ("B", "L"), ("B", "H")];

/// `set_multalu18x18_attrvals`。MULTALU18X18_MODE は 0（A*B ± C）、1（ACC ± A*B）、2（A*B ± D）。
fn multalu18x18(c: &PlacedCell, out: &mut Vec<(String, String)>) -> Result<()> {
    let (ce, clk, rst) = ce_clk_rst(c)?;
    let mut a = |x: String, y: &str| out.push((x, y.to_string()));
    let mode = bin(c, "MULTALU18X18_MODE")?;
    if !(0..=2).contains(&mode) {
        bail!("{}: MULTALU18X18_MODE が 0〜2 でない: {mode}", c.name);
    }
    let m = usize::from(mode != 2);
    let accload = c.attrs.get("NET_ACCLOAD").cloned().unwrap_or_default();
    // RCISEL（C・D の入口の選択とみている）と C の処理（CREG）は C を使うモード 0（RCISEL_3 は D を使うモード 2 も）だけ。
    // Apicula はモード 1 でも立てるが、Gowin EDA は立てず、立てるとモード 1 の結果に前のマクロの出力が足された（実機）
    if mode != 1 {
        a("RCISEL_3".into(), "1");
    }
    if mode == 0 {
        a("RCISEL_1".into(), "1");
    }
    for n in ["OR2CIB_EN0L_0", "OR2CIB_EN0H_1", "OR2CIB_EN1L_2", "OR2CIB_EN1H_3"] {
        a(n.into(), "ENABLE");
    }
    if bin(c, "B_ADD_SUB")? == 1 {
        a("OPCD_7".into(), "1");
    }
    a("ALU_EN".into(), "ENABLE");
    a("OPCD_5".into(), "1");
    a("OPCD_9".into(), "1");
    for i in [5, 6] {
        for k in ["CINBY", "CINNS", "CPRBY", "CPRNS"] {
            a(format!("{k}_{i}"), "ENABLE");
        }
    }
    if c.attrs.contains_key("USE_CASCADE_IN") {
        a("CSGIN_EXT".into(), "ENABLE");
        a("CSIGN_PRE".into(), "ENABLE");
    }
    if c.attrs.contains_key("USE_CASCADE_OUT") {
        a("OR2CASCADE_EN".into(), "ENABLE");
    }
    if m == 1 {
        a("OPCD_2".into(), "1");
        match accload.as_str() {
            "VCC" => a("OR2CASCADE_EN".into(), "ENABLE"),
            "GND" => {
                a("OPCD_0".into(), "1");
                a("OPCD_1".into(), "1");
            }
            _ => {
                for n in ["OPCDDYN_0", "OPCDDYN_1", "OR2CASCADE_EN", "OPCDDYN_INV_0", "OPCDDYN_INV_1"] {
                    a(n.into(), "ENABLE");
                }
            }
        }
        if mode == 0 {
            a("OPCD_4".into(), "1");
            if bin(c, "C_ADD_SUB")? == 1 {
                a("OPCD_8".into(), "1");
            }
        }
    } else {
        a("OPCD_0".into(), "1");
        a("OPCD_3".into(), "1");
    }

    let sync = c.params.get("MULT_RESET_MODE").is_none_or(|v| v == "SYNC");
    for (r, off) in [("A", 0), ("B", 2)] {
        if bin(c, &format!("{r}REG"))? == 0 {
            for (i, h) in LH {
                a(format!("IRBY_IREG{m}{r}{h}_{}", 4 * m + off + i), "ENABLE");
                a(format!("IRNS_IREG{m}{r}{h}_{}", 4 * m + off + i), "ENABLE");
            }
        } else {
            for h in ["L", "H"] {
                a(format!("CE{h}MUX_REGM{r}{m}"), &ce);
                a(format!("CLK{h}MUX_REGM{r}{m}"), &clk);
                a(format!("RST{h}MUX_REGM{r}{m}"), &rst);
            }
            if sync {
                for h in ["L", "H"] {
                    a(format!("RSTGEN{h}MUX_REGM{r}{m}"), "SYNC");
                }
            }
        }
    }
    if mode != 0 {
    } else if bin(c, "CREG")? == 0 {
        for (i, h) in LH {
            a(format!("CIR_BYP{h}_{i}"), "1");
        }
    } else {
        for h in ["L", "H"] {
            a(format!("CE{h}MUX_CREG"), &ce);
            a(format!("CLK{h}MUX_CREG"), &clk);
            a(format!("RST{h}MUX_CREG"), &rst);
        }
        if sync {
            for h in ["L", "H"] {
                a(format!("RSTGEN{h}MUX_REGC0"), "SYNC");
            }
        }
    }
    // D を使うのはモード 2 だけ。Apicula はモードに関係なく DREG = 0 で IREG1 のバイパスを立てるが、モード 0・1 では IREG1 は
    // A・B の入力のレジスタ（AREG・BREG）なので、AREG = 1 でもレジスタが効かなくなる（実機で確かめた。Gowin EDA もモード 0 では
    // これらを立てない）。ここだけ gowin_pack と違う
    if mode != 2 {
    } else if bin(c, "DREG")? == 0 {
        a("CIR_BYPH_1".into(), "1");
        for (ii, (i, h)) in ABLH.iter().enumerate() {
            a(format!("IRBY_IREG1{i}{h}_{}", 4 + ii), "ENABLE");
            a(format!("IRNS_IREG1{i}{h}_{}", 4 + ii), "ENABLE");
        }
    } else {
        a("CEHMUX_CREG".into(), &ce);
        a("CLKHMUX_CREG".into(), &clk);
        a("RSTHMUX_CREG".into(), &rst);
        for (i, h) in ABLH {
            a(format!("CE{h}MUX_REGM{i}1"), &ce);
            a(format!("CLK{h}MUX_REGM{i}1"), &clk);
            a(format!("RST{h}MUX_REGM{i}1"), &rst);
        }
        if sync {
            a("RSTGENHMUX_REGC0".into(), "SYNC");
            for (i, h) in ABLH {
                a(format!("RSTGEN{h}MUX_REGM{i}1"), "SYNC");
            }
        }
    }
    for (s, k) in [("ASIGN", 0), ("BSIGN", 1)] {
        if bin(c, &format!("{s}_REG"))? == 0 {
            a(format!("CINNS_{}", k + 3 * m), "ENABLE");
            a(format!("CINBY_{}", k + 3 * m), "ENABLE");
        } else {
            a(format!("CEMUX_{s}{m}1"), &ce);
            a(format!("CLKMUX_{s}{m}1"), &clk);
            a(format!("RSTMUX_{s}{m}1"), &rst);
            if sync {
                a(format!("RSTGENMUX_{s}{m}1"), "SYNC");
            }
        }
    }
    let pipe = bin(c, "PIPE_REG")?;
    if m == 0 {
        if bin(c, "DSIGN_REG")? == 0 {
            a("CINNS_4".into(), "ENABLE");
            a("CINBY_4".into(), "ENABLE");
        } else {
            a("CEMUX_BSIGN11".into(), &ce);
            a("CLKMUX_BSIGN11".into(), &clk);
            a("RSTMUX_BSIGN11".into(), &rst);
            if sync {
                a("RSTGENMUX_BSIGN11".into(), "SYNC");
            }
        }
        if pipe == 0 {
            a("CPRNS_4".into(), "ENABLE");
            a("CPRBY_4".into(), "ENABLE");
        } else {
            a("CLK_BSIGN12".into(), &clk);
            a("RST_BSIGN12".into(), &rst);
            if sync {
                a("RSTGENMUX_BSIGN12".into(), "SYNC");
            }
        }
    }
    if pipe == 0 {
        for k in [0, 1] {
            a(format!("CPRNS_{}", k + 3 * m), "ENABLE");
            a(format!("CPRBY_{}", k + 3 * m), "ENABLE");
        }
        for (i, h) in LH {
            a(format!("PPREG{m}_NS{h}_{}", 2 * m + i), "ENABLE");
            a(format!("PPREG{m}_BYP{h}_{}", 2 * m + i), "ENABLE");
        }
    } else {
        // Apicula は 1 - mode_01 を使う（ここだけ）
        let n = 1 - m;
        for i in ["A", "B"] {
            a(format!("CEMUX_{i}SIGN{n}2"), &ce);
            a(format!("CLKMUX_{i}SIGN{n}2"), &clk);
            a(format!("RSTMUX_{i}SIGN{n}2"), &rst);
        }
        for h in ["L", "H"] {
            a(format!("CE{h}MUX_REGP{n}"), &ce);
            a(format!("CLK{h}MUX_REGP{n}"), &clk);
            a(format!("RST{h}MUX_REGP{n}"), &rst);
        }
        if sync {
            a(format!("RSTGENMUX_ASIGN{n}2"), "SYNC");
            a(format!("RSTGENMUX_BSIGN{n}2"), "SYNC");
            a(format!("RSTGENLMUX_REGP{n}"), "SYNC");
            a(format!("RSTGENHMUX_REGP{n}"), "SYNC");
        }
    }
    out_reg(c, &ce, &clk, &rst, sync, &mut a)?;
    accload_regs(c, &ce, &clk, &rst, sync, &mut a)?;
    Ok(())
}

fn out_reg(c: &PlacedCell, ce: &str, clk: &str, rst: &str, sync: bool, a: &mut dyn FnMut(String, &str)) -> Result<()> {
    if bin(c, "OUT_REG")? == 0 {
        for i in 0..2 {
            a(format!("OREG{i}_NSL_{}", 2 * i), "ENABLE");
            a(format!("OREG{i}_BYPL_{}", 2 * i), "ENABLE");
            a(format!("OREG{i}_NSH_{}", 2 * i + 1), "ENABLE");
            a(format!("OREG{i}_BYPH_{}", 2 * i + 1), "ENABLE");
        }
    } else {
        for i in 0..2 {
            for h in ["L", "H"] {
                a(format!("CE{h}MUX_OREG{i}"), ce);
                a(format!("CLK{h}MUX_OREG{i}"), clk);
                a(format!("RST{h}MUX_OREG{i}"), rst);
            }
        }
        if sync {
            for h in ["L", "H"] {
                a(format!("RSTGEN{h}MUX_OREG0"), "SYNC");
                a(format!("RSTGEN{h}MUX_OREG1"), "SYNC");
            }
        }
    }
    Ok(())
}

fn accload_regs(c: &PlacedCell, ce: &str, clk: &str, rst: &str, sync: bool, a: &mut dyn FnMut(String, &str)) -> Result<()> {
    for (k, cin) in [(0, "CIN"), (1, "CPR")] {
        if bin(c, &format!("ACCLOAD_REG{k}"))? == 0 {
            a(format!("{cin}NS_2"), "ENABLE");
            a(format!("{cin}BY_2"), "ENABLE");
        } else {
            let r = format!("ALUSEL{}", k + 1);
            a(format!("CEMUX_{r}"), ce);
            a(format!("CLKMUX_{r}"), clk);
            a(format!("RSTMUX_{r}"), rst);
            if sync {
                a(format!("RSTGENMUX_{r}"), "SYNC");
            }
        }
    }
    Ok(())
}

/// `set_multaddalu18x18_attrvals`。MULTADDALU18X18_MODE は 0（A0*B0 ± A1*B1 ± C）、1（ACC ± A0*B0 ± A1*B1）、
/// 2（A0*B0 ± A1*B1）。
fn multaddalu18x18(c: &PlacedCell, out: &mut Vec<(String, String)>) -> Result<()> {
    let (ce, clk, rst) = ce_clk_rst(c)?;
    let mut a = |x: String, y: &str| out.push((x, y.to_string()));
    let mode = bin(c, "MULTADDALU18X18_MODE")?;
    if !(0..=2).contains(&mode) {
        bail!("{}: MULTADDALU18X18_MODE が 0〜2 でない: {mode}", c.name);
    }
    let accload = c.attrs.get("NET_ACCLOAD").cloned().unwrap_or_default();
    if mode == 0 {
        a("RCISEL_1".into(), "1");
        a("RCISEL_3".into(), "1");
    }
    for n in ["OR2CIB_EN0L_0", "OR2CIB_EN0H_1", "OR2CIB_EN1L_2", "OR2CIB_EN1H_3"] {
        a(n.into(), "ENABLE");
    }
    if bin(c, "B_ADD_SUB")? == 1 {
        a("OPCD_7".into(), "1");
    }
    if c.attrs.contains_key("USE_CASCADE_IN") {
        a("CSGIN_EXT".into(), "ENABLE");
        a("CSIGN_PRE".into(), "ENABLE");
    }
    if c.attrs.contains_key("USE_CASCADE_OUT") {
        a("OR2CASCADE_EN".into(), "ENABLE");
    }
    a("ALU_EN".into(), "ENABLE");
    for n in ["OPCD_0", "OPCD_2", "OPCD_9"] {
        a(n.into(), "1");
    }
    for i in [5, 6] {
        for k in ["CINBY", "CINNS", "CPRBY", "CPRNS"] {
            a(format!("{k}_{i}"), "ENABLE");
        }
    }
    match mode {
        0 => {
            a("OPCD_4".into(), "1");
            a("OPCD_5".into(), "1");
            if bin(c, "C_ADD_SUB")? == 1 {
                a("OPCD_8".into(), "1");
            }
        }
        2 => a("OPCD_5".into(), "1"),
        _ => match accload.as_str() {
            "VCC" => {
                a("OPCD_4".into(), "1");
                a("OPCD_6".into(), "1");
                a("OR2CASCADE_EN".into(), "ENABLE");
            }
            "GND" => {}
            _ => {
                a("OPCDDYN_4".into(), "ENABLE");
                a("OPCDDYN_6".into(), "ENABLE");
                a("OR2CASCADE_EN".into(), "ENABLE");
            }
        },
    }
    let sel = |n: &str| c.attrs.get(n).cloned().unwrap_or_default();
    for k in 0..2 {
        match sel(&format!("NET_ASEL{k}")).as_str() {
            "GND" | "" => {}
            "VCC" => a(format!("AIRMUX1_{k}"), "ENABLE"),
            _ => a(format!("AIRMUX1_SEL_{k}"), "ENABLE"),
        }
    }
    match sel("NET_BSEL0").as_str() {
        "GND" | "" => {}
        "VCC" => a("BIRMUX1_0".into(), "ENABLE"),
        _ => {
            for n in ["BIRMUX0_0", "BIRMUX0_1", "BIRMUX1_0", "BIRMUX1_1"] {
                a(n.into(), "ENABLE");
            }
        }
    }
    match sel("NET_BSEL1").as_str() {
        "GND" | "" => {}
        "VCC" => a("BIRMUX1_2".into(), "ENABLE"),
        _ => {
            a("BIRMUX1_2".into(), "ENABLE");
            a("BIRMUX1_3".into(), "ENABLE");
        }
    }
    a("MATCH_SHFEN".into(), "ENABLE");
    for n in ["IRASHFEN_0", "IRASHFEN_1", "IRBSHFEN_0", "IRBSHFEN_1"] {
        a(n.into(), "1");
    }

    let sync = c.params.get("MULT_RESET_MODE").is_none_or(|v| v == "SYNC");
    for k in 0..2usize {
        for (r, off) in [("A", 0), ("B", 2)] {
            if bin(c, &format!("{r}{k}REG"))? == 0 {
                for (i, h) in LH {
                    a(format!("IRBY_IREG{k}{r}{h}_{}", 4 * k + off + i), "ENABLE");
                    a(format!("IRNS_IREG{k}{r}{h}_{}", 4 * k + off + i), "ENABLE");
                }
            } else {
                for h in ["L", "H"] {
                    a(format!("CE{h}MUX_REGM{r}{k}"), &ce);
                    a(format!("CLK{h}MUX_REGM{r}{k}"), &clk);
                    a(format!("RST{h}MUX_REGM{r}{k}"), &rst);
                }
                if sync {
                    for h in ["L", "H"] {
                        a(format!("RSTGEN{h}MUX_REGM{r}{k}"), "SYNC");
                    }
                }
            }
        }
        for (s, j) in [("ASIGN", 0), ("BSIGN", 1)] {
            if bin(c, &format!("{s}{k}_REG"))? == 0 {
                a(format!("CINNS_{}", j + 3 * k), "ENABLE");
                a(format!("CINBY_{}", j + 3 * k), "ENABLE");
            } else {
                a(format!("CEMUX_{s}{k}1"), &ce);
                a(format!("CLKMUX_{s}{k}1"), &clk);
                a(format!("RSTMUX_{s}{k}1"), &rst);
                if sync {
                    a(format!("RSTGENMUX_{s}{k}1"), "SYNC");
                }
            }
        }
        if bin(c, &format!("PIPE{k}_REG"))? == 0 {
            for j in [0, 1] {
                a(format!("CPRNS_{}", j + 3 * k), "ENABLE");
                a(format!("CPRBY_{}", j + 3 * k), "ENABLE");
            }
            for (i, h) in LH {
                a(format!("PPREG{k}_NS{h}_{}", 2 * k + i), "ENABLE");
                a(format!("PPREG{k}_BYP{h}_{}", 2 * k + i), "ENABLE");
            }
        } else {
            for i in ["A", "B"] {
                a(format!("CEMUX_{i}SIGN{k}2"), &ce);
                a(format!("CLKMUX_{i}SIGN{k}2"), &clk);
                a(format!("RSTMUX_{i}SIGN{k}2"), &rst);
            }
            for h in ["L", "H"] {
                a(format!("CE{h}MUX_REGP{k}"), &ce);
                a(format!("CLK{h}MUX_REGP{k}"), &clk);
                a(format!("RST{h}MUX_REGP{k}"), &rst);
            }
            if sync {
                a(format!("RSTGENMUX_ASIGN{k}2"), "SYNC");
                a(format!("RSTGENMUX_BSIGN{k}2"), "SYNC");
                a(format!("RSTGENLMUX_REGP{k}"), "SYNC");
                a(format!("RSTGENHMUX_REGP{k}"), "SYNC");
            }
        }
    }
    accload_regs(c, &ce, &clk, &rst, sync, &mut a)?;
    if mode == 0 {
        if bin(c, "CREG")? == 0 {
            for (i, h) in LH {
                a(format!("CIR_BYP{h}_{i}"), "1");
            }
        } else {
            for h in ["L", "H"] {
                a(format!("CE{h}MUX_CREG"), &ce);
                a(format!("CLK{h}MUX_CREG"), &clk);
                a(format!("RST{h}MUX_CREG"), &rst);
            }
            if sync {
                for h in ["L", "H"] {
                    a(format!("RSTGEN{h}MUX_REGC0"), "SYNC");
                }
            }
        }
    }
    if bin(c, "SOA_REG")? == 0 {
        for n in ["IRBY_IRMATCHH_9", "IRNS_IRMATCHH_9", "IRBY_IRMATCHL_8", "IRNS_IRMATCHL_8"] {
            a(n.into(), "ENABLE");
        }
    } else {
        for h in ["H", "L"] {
            a(format!("CE{h}MUX_REGSD"), &ce);
            a(format!("CLK{h}MUX_REGSD"), &clk);
            a(format!("RST{h}MUX_REGSD"), &rst);
        }
        if sync {
            a("RSTGENHMUX_REGSD".into(), "SYNC");
            a("RSTGENLMUX_REGSD".into(), "SYNC");
        }
    }
    out_reg(c, &ce, &clk, &rst, sync, &mut a)?;
    Ok(())
}
