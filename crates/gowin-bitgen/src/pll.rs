//! rPLL の属性からヒューズを決める（`gowin_pack.py` の `get_pll_attrvals`・`get_pll_pump`。定数は GW1N-9C と GW2A 系）。

use std::collections::{BTreeMap, HashSet};

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::ChipDb;

use crate::Series;

/// 属性の値。文字列は `pll_attrvals` で引き、数値はそのまま使う。
enum V<'a> {
    S(&'a str),
    N(i64),
}

/// (最大入力, 最大出力, 最小出力, 最大 VCO, 最小 VCO) [MHz]。
fn permitted(s: Series) -> (f64, f64, f64, f64, f64) {
    match s {
        Series::Gw1n => (400., 600., 3.125, 1200., 400.),
        Series::Gw2a => (500., 625., 3.90625, 1250., 500.),
        Series::Gw5a => (800., 1600., 6.25, 1600., 800.),
    }
}

/// (この周波数より上で使える, 抵抗値)。
fn freq_r(s: Series) -> &'static [(f64, f64); 8] {
    match s {
        Series::Gw1n => &GW1N_FREQ_R,
        Series::Gw2a => &GW2A_FREQ_R,
        Series::Gw5a => &GW5A_FREQ_R,
    }
}

const GW5A_FREQ_R: [(f64, f64); 8] = [
    (3.24, 72300.0),
    (4.79, 48900.0),
    (9.22, 25400.0),
    (17.09, 13700.0),
    (34.08, 6870.0),
    (68.05, 3440.0),
    (136.1, 1720.0),
    (270.95, 864.0),
];

const GW2A_FREQ_R: [(f64, f64); 8] = [
    (2.4, 69410.0),
    (3.53, 47150.0),
    (6.82, 24430.0),
    (12.93, 12880.0),
    (25.7, 6480.0),
    (51.4, 3240.0),
    (102.81, 1620.0),
    (187.13, 890.0),
];

const GW1N_FREQ_R: [(f64, f64); 8] = [
    (2.6, 65100.0),
    (3.87, 43800.0),
    (7.53, 22250.0),
    (14.35, 11800.0),
    (28.51, 5940.0),
    (57.01, 2970.0),
    (114.41, 1480.0),
    (206.34, 820.0),
];

fn coeffs(s: Series, fvco: f64) -> (f64, f64) {
    let k1 = match s {
        Series::Gw1n => {
            let k0 = (497.5 - (247506.25 - (2675.4 - fvco) * 78.46).sqrt()) / 39.23;
            4.8714 * k0 * k0 + 6.5257 * k0 + 142.67
        }
        Series::Gw2a => {
            let k0 = (-28.938 + (837.407844 - (385.07 - fvco) * 0.9892).sqrt()) / 0.4846;
            0.1942 * k0 * k0 - 13.173 * k0 + 518.86
        }
        Series::Gw5a => return (if fvco >= 1400.0 { 240.0 } else { 120.0 }, 4.725e-11),
    };
    (k1, 6.69244e-11)
}

/// (FLDCOUNT, ICPSEL, LPR の番号)。
fn pump(s: Series, fref: f64, fvco: f64) -> (i64, i64, Option<usize>) {
    let freq_r = freq_r(s);
    let mut fclkin_idx = ((fref - 1.0) / 30.0).floor() as i64;
    if (fclkin_idx == 13 && fref <= 395.0) || (fclkin_idx == 14 && fref <= 430.0) || (fclkin_idx == 15 && fref <= 465.0) || fclkin_idx == 16 {
        fclkin_idx -= 1;
    }
    let mut r_vals: Vec<(f64, usize)> =
        freq_r.iter().enumerate().filter(|(_, fr)| fr.0 < fref).map(|(i, fr)| (fr.1, freq_r.len() - 1 - i)).collect();
    r_vals.reverse();
    let (k1, c1) = coeffs(s, fvco);
    let kvco = 1000000.0 * k1;
    let ndiv = fvco / fref;
    let ic_of = |r: f64| (1.8769 / (r * r * kvco * c1)) * 4.0 * ndiv;
    let mut res = None;
    for (r1, r_idx) in r_vals {
        let ic = ic_of(r1);
        if ic <= 0.00028 {
            res = Some(((ic * 100000.0 + 0.5) as i64 * 10, Some(r_idx)));
            break;
        }
    }
    let (icp, r_idx) = res.unwrap_or_else(|| ((ic_of(200000.0) * 100000.0 + 0.5) as i64 * 10, None));
    ((fclkin_idx + 1) * 16, icp, r_idx)
}

/// 2 進数の文字列（Yosys の JSON の整数パラメータ）。
fn bin(s: &str) -> Result<i64> {
    i64::from_str_radix(s.trim(), 2).map_err(|_| anyhow!("2 進数でない: {s}"))
}

/// PLL の機能番号の集合。
pub fn attrvals(db: &ChipDb, series: Series, parms: &BTreeMap<String, String>) -> Result<HashSet<i64>> {
    let permitted = permitted(series);
    let mut av = HashSet::new();
    let mut set = |a: &str, v: V| -> Result<()> {
        match v {
            V::S(s) => db.add_attr_val("PLL", "pll", a, s, &mut av),
            V::N(n) => db.add_attr_num("PLL", "pll", a, n, &mut av),
        }
    };
    let get = |k: &str, d: &'static str| parms.get(k).map(String::as_str).unwrap_or(d);

    let fclkin: f64 = get("FCLKIN", "100.00").trim().parse().map_err(|_| anyhow!("FCLKIN が数でない"))?;
    if !(3.0..=permitted.0).contains(&fclkin) {
        bail!("FCLKIN {fclkin} MHz が 3〜{} MHz の外", permitted.0);
    }
    let fbdiv = 1 + bin(get("FBDIV_SEL", "0"))?;
    set("FDIV", V::N(fbdiv))?;
    let idiv = 1 + bin(get("IDIV_SEL", "0"))?;
    set("IDIV", V::N(idiv))?;
    let odiv = bin(get("ODIV_SEL", "1000"))?;
    set("ODIV", V::N(odiv))?;

    let t = |k: &str| get(k, "FALSE").eq_ignore_ascii_case("TRUE");
    let (dyn_i, dyn_f, dyn_o) = (t("DYN_IDIV_SEL"), t("DYN_FBDIV_SEL"), t("DYN_ODIV_SEL"));
    if dyn_i {
        set("IDIVSEL", V::S("DYN"))?;
    }
    if dyn_f {
        set("FDIVSEL", V::S("DYN"))?;
    }
    if dyn_o {
        set("ODIVSEL", V::S("DYN"))?;
    }
    let (fb, id, od) = (fbdiv as f64, idiv as f64, odiv as f64);
    if !(dyn_i || dyn_f || dyn_o) {
        check_static(series, fclkin, fb, id, od)?;
    }

    let fref = fclkin / id;
    let fvco = (od * fb * fclkin) / id;
    let (fclkin_idx, icp, r_idx) = pump(series, fref, fvco);
    set("ICPSEL", V::N(icp))?;
    if let Some(r) = r_idx {
        set("LPR", V::S(&format!("R{r}")))?;
    }
    set("FLDCOUNT", V::N(fclkin_idx))?;

    if t("DYN_DA_EN") {
        set("DPSEL", V::S("DYN"))?;
        set("DUTY", V::N(0))?;
        set("PHASE", V::N(0))?;
        set("PASEL", V::S("DISABLE"))?;
        set("OPDLY", V::N(bin(get("CLKOUT_DLY_STEP", "0"))? * 50))?;
        set("OSDLY", V::N(bin(get("CLKOUTP_DLY_STEP", "0"))? * 50))?;
    } else {
        set("OSDLY", V::S("DISABLE"))?;
        set("OPDLY", V::S("DISABLE"))?;
        let phase = bin(get("PSDA_SEL", "0"))?;
        set("PHASE", V::N(phase))?;
        set("PASEL", V::N(0))?;
        let duty = bin(get("DUTYDA_SEL", "1000"))?;
        let duty = if phase + duty < 16 { phase + duty } else { phase + duty - 16 };
        set("DUTY", V::N(duty))?;
    }

    set("SDIV", V::N(bin(get("DYN_SDIV_SEL", "10"))?))?;
    if get("CLKOUTD_SRC", "CLKOUT") == "CLKOUTP" {
        set("CLKOUTDIVSEL", V::S("CLKOUTPS"))?;
    }
    if get("CLKOUTD3_SRC", "CLKOUT") == "CLKOUTP" {
        set("CLKOUTDIV3SEL", V::S("CLKOUTPS"))?;
    }
    if t("CLKOUT_BYPASS") {
        set("BYPCK", V::S("BYPASS"))?;
    }
    if t("CLKOUTP_BYPASS") {
        set("BYPCKPS", V::S("BYPASS"))?;
    }
    if t("CLKOUTD_BYPASS") {
        set("BYPCKDIV", V::S("BYPASS"))?;
    }
    set("INSEL", V::S(get("INSEL", "CLKIN1")))?;
    // 静的な出力分周 32 では SFTDLY を立てる（GW1N-2 以外）
    if !dyn_o && odiv == 32 {
        set("SFTDLY", V::N(1))?;
    }
    for (a, v) in [
        ("FBSEL", V::S("CLKFB3")),
        ("PLOCK", V::S("ENABLE")),
        ("FLOCK", V::S("ENABLE")),
        ("FLTOP", V::S("ENABLE")),
        ("GMCMODE", V::N(15)),
        ("GMCGAIN", V::N(0)),
        ("CLKOUTDIV3", V::S("ENABLE")),
        ("CLKOUTDIV", V::S("ENABLE")),
        ("CLKOUTPS", V::S("ENABLE")),
        ("PDN", V::S("ENABLE")),
        ("IRSTEN", V::S("DISABLE")),
        ("SRSTEN", V::S("DISABLE")),
        ("PWDEN", V::S("ENABLE")),
        ("RSTEN", V::S("ENABLE")),
        ("VCOBIAS_EN_D", V::S("ENABLE")),
        ("VCOBIAS_EN_U", V::S("ENABLE")),
    ] {
        set(a, v)?;
    }
    Ok(av)
}

/// GW5A 系の PLLA の機能番号の集合（`GW5A.get_pll_attrvals`。パラメータは `A_` を付けずに引く）。
pub fn attrvals_plla(db: &ChipDb, parms: &BTreeMap<String, String>) -> Result<HashSet<i64>> {
    let permitted = permitted(Series::Gw5a);
    let mut av = HashSet::new();
    let mut set = |a: &str, v: V| -> Result<()> {
        match v {
            V::S(s) => db.add_attr_val("PLL", "pll", a, s, &mut av),
            V::N(n) => db.add_attr_num("PLL", "pll", a, n, &mut av),
        }
    };
    let get = |k: &str, d: &'static str| parms.get(k).map(String::as_str).unwrap_or(d);
    let num = |k: &str, d: i64| -> Result<i64> { parms.get(k).map(|v| bin(v)).unwrap_or(Ok(d)) };

    let fclkin: f64 = get("FCLKIN", "100.00").trim().parse().map_err(|_| anyhow!("FCLKIN が数でない"))?;
    if !(3.0..=permitted.0).contains(&fclkin) {
        bail!("FCLKIN {fclkin} MHz が 3〜{} MHz の外", permitted.0);
    }
    set("A_CLKOUT0_EN", V::S(get("CLKOUT0_EN", "TRUE")))?;
    for i in 1..7 {
        set(&format!("A_CLKOUT{i}_EN"), V::S(get(&format!("CLKOUT{i}_EN"), "FALSE")))?;
    }
    for i in 0..7 {
        set(&format!("A_DYN_PE{i}_SEL"), V::S(get(&format!("DYN_PE{i}_SEL"), "FALSE")))?;
    }
    for i in 0..7 {
        set(&format!("A_DE{i}_EN"), V::S(get(&format!("DE{i}_EN"), "FALSE")))?;
    }
    if get("CLKFB_SEL", "INTERNAL") == "INTERNAL" {
        set("A_CLKFB_SEL", V::S("CLKFB2"))?;
    }
    let fbdiv = num("FBDIV_SEL", 1)?;
    set("A_FBDIV_SEL", V::N(fbdiv))?;
    let idiv = num("IDIV_SEL", 1)?;
    set("A_IDIV_SEL", V::N(idiv))?;
    set("A_ODIV0_SEL", V::N(num("ODIV0_SEL", 8)?))?;
    set("A_ODIV0_FRAC_SEL", V::N(num("ODIV0_FRAC_SEL", 0)?))?;
    // 使わない出力（CLKOUTn_EN = FALSE）の分周器は、公式ツールでは何も書かない
    for i in 1..7 {
        if get(&format!("CLKOUT{i}_EN"), "TRUE") != "FALSE" {
            set(&format!("A_ODIV{i}_SEL"), V::N(num(&format!("ODIV{i}_SEL"), 8)?))?;
        }
    }
    let mdiv = num("MDIV_SEL", 8)?;
    set("A_MDIV_SEL", V::N(mdiv))?;
    set("A_MDIV_FRAC_SEL", V::N(num("MDIV_FRAC_SEL", 0)?))?;
    for i in 0..4 {
        set(&format!("A_CLKOUT{i}_DT_DIR"), V::N(num(&format!("CLKOUT{i}_DT_DIR"), 1)?))?;
    }
    for i in 0..4 {
        set(&format!("A_CLKOUT{i}_DT_STEP"), V::N(num(&format!("CLKOUT{i}_DT_STEP"), 0)?))?;
    }
    // A_BYPASS は CLKIN を選ぶ。なければ VCO か分周器（表の行はない）
    for i in 0..7 {
        let v = num(&format!("CLK{i}_IN_SEL"), 0)?;
        let src = if i == 4 {
            match v {
                0b10 => Some("A_BYPASS"),
                0b01 => Some("CASCADE"),
                _ => None,
            }
        } else if v == 1 {
            Some("A_BYPASS")
        } else {
            None
        };
        if let Some(s) = src {
            set(&format!("A_CLK{i}_IN_SEL"), V::S(s))?;
        }
    }
    for i in 0..7 {
        if num(&format!("CLK{i}_OUT_SEL"), 0)? == 1 {
            set(&format!("A_CLK{i}_OUT_SEL"), V::S("A_BYPASS"))?;
        }
    }
    for i in 0..7 {
        set(&format!("A_CLKOUT{i}_PE_COARSE"), V::N(num(&format!("CLKOUT{i}_PE_COARSE"), 0)?))?;
    }
    for i in 0..7 {
        set(&format!("A_CLKOUT{i}_PE_FINE"), V::N(num(&format!("CLKOUT{i}_PE_FINE"), 0)?))?;
    }
    // 動的な位相の調整（PSSEL・PSDIR・PSPULSE）を使うか: DYN_DPA_EN（公式ツール 1.9.12、GW5AT-60B で確かめた）
    let dpa = if get("DYN_DPA_EN", "FALSE").eq_ignore_ascii_case("TRUE") { "TRUE" } else { "FALSE" };
    set("A_DYN_DPA_EN", V::S(dpa))?;
    // ほかは静的な設定だけ
    for (a, v) in [("A_DYN_ICP_SEL", "FALSE"), ("A_DYN_LPF_SEL", "FALSE"), ("A_LPF_CAP_SEL", "0"), ("A_SSC_EN", "0")] {
        set(a, V::S(v))?;
    }
    // 内部の帰還だけ
    let fref = fclkin / idiv as f64;
    let fvco = fref * fbdiv as f64 * mdiv as f64;
    let (fclkin_idx, icp, r_idx) = pump(Series::Gw5a, fref, fvco);
    // KVCO（VCO の利得）は公式ツールでは VCO の周波数で決まる: 810〜1188 MHz で 2、1404〜1593 MHz で 3
    // （FCLKIN 27・50 MHz、GW5A-25A で確かめた）。gowin_pack は基準周波数の番号 / 16 にしている（27 MHz で 1）
    // FLDCOUNT は VCO の周波数によらない（gowin_pack は 1400 MHz を超えると 1 足すが、公式ツールは足さない）
    set("KVCO", V::N(if fvco > 1400.0 { 3 } else { 2 }))?;
    set("A_ICP_SEL", V::N(icp))?;
    if let Some(r) = r_idx {
        set("A_LPF_RES_SEL", V::S(&format!("R{r}")))?;
    }
    set("FLDCOUNT", V::N(fclkin_idx))?;
    // ピンからの専用の入力（パッキングで決めた IO の位置名）なら、その入力の番号
    let clkin_sel = match parms.get("GOWIN_CLKIN_IO") {
        Some(io) => db.dev.plla_pin_input(io).ok_or_else(|| anyhow!("{io} は PLLA の専用の入力でない"))?.clkin_sel,
        None => 0,
    };
    set("A_CLKIN_SEL", V::S(&format!("CLKIN{clkin_sel}")))?;
    set("A_RESET_I_EN", V::S(get("RESET_I_EN", "FALSE")))?;
    set("A_RESET_O_EN", V::S(get("RESET_O_EN", "FALSE")))?;
    for (a, v) in [
        ("A_RESET_EN", V::S("TRUE")),
        ("PWDEN", V::S("ENABLE")),
        ("PDN", V::S("ENABLE")),
        ("PLOCK", V::S("ENABLE")),
        ("FLOCK", V::S("ENABLE")),
        ("FLTOP", V::S("ENABLE")),
        ("A_GMC_SEL", V::N(15)),
        ("A_VR_EN", V::S("DISABLE")),
        ("A_SSC_EN", V::S("FALSE")),
        ("A_CLKFBOUT_PE_COARSE", V::N(0)),
        ("A_CLKFBOUT_PE_FINE", V::N(0)),
    ] {
        set(a, v)?;
    }
    Ok(av)
}

/// 静的な分周比で、CLKOUT・PFD・VCO が範囲内か。
pub fn check_static(series: Series, fclkin: f64, fbdiv: f64, idiv: f64, odiv: f64) -> Result<()> {
    let (max_in, max_out, min_out, max_vco, min_vco) = permitted(series);
    let clkout = fclkin * fbdiv / idiv;
    if clkout <= min_out || clkout > max_out {
        bail!("CLKOUT = FCLKIN*(FBDIV_SEL+1)/(IDIV_SEL+1) = {clkout} MHz が {min_out}〜{max_out} MHz の外");
    }
    let pfd = fclkin / idiv;
    if !(3.0..=max_in).contains(&pfd) {
        bail!("PFD = FCLKIN/(IDIV_SEL+1) = {pfd} MHz が 3〜{max_in} MHz の外");
    }
    let fvco = odiv * fclkin * fbdiv / idiv;
    if fvco < min_vco || fvco > max_vco {
        bail!("VCO = FCLKIN*(FBDIV_SEL+1)*ODIV_SEL/(IDIV_SEL+1) = {fvco} MHz が {min_vco}〜{max_vco} MHz の外");
    }
    Ok(())
}

/// PLL が使うタイル（GW1N-9C・GW2A: 中央より右なら左へ、左なら右へ 4 タイル）。
pub fn tiles(x: usize, y: usize) -> Vec<(usize, usize)> {
    (0..4).map(|o| if x > 27 { (x - o, y) } else { (x + o, y) }).collect()
}
