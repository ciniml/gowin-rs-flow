//! IO ロジック（OSER4/8/10、ODDR、IDES4/8/10、IDDR など）と CLKDIV。
//!
//! gowin_pack の `common_iologic_handler`・`get_out_iologic_attrs`・`get_in_iologic_attrs`・`get_CLKDIV_fuses` の
//! GW1N 系の部分を移植したもの。IO ロジックのヒューズは IO と同じタイルの `IOLOGIC{A,B}` の表にある。
//! 2 サイトを使う OSER10 などは、B 側に `IOLOGIC_DUMMY`（`MAIN_CELL` が本体）を置く。

use std::collections::HashSet;

use anyhow::{Result, anyhow, bail};
use crate::Series;
use gowin_chipdb::ChipDb;

use crate::netlist::PlacedCell;

/// IO ロジックのセル種別か。
pub fn is_iologic(t: &str) -> bool {
    is_io_ff(t) || matches!(
        t,
        "IOLOGIC_DUMMY"
            | "IOLOGICO_EMPTY"
            | "ODDR"
            | "ODDRC"
            | "OSER4"
            | "OSER8"
            | "OSER10"
            | "OVIDEO"
            | "IDDR"
            | "IDDRC"
            | "IDES4"
            | "IDES8"
            | "IDES10"
            | "IVIDEO"
    )
}

/// GSREN の既定が FALSE の種別（`Device._gsren_default_false`）。
const GSREN_DEFAULT_FALSE: &[&str] = &["OSER4", "OSER8", "OSER10", "OSER16", "OVIDEO", "IDES4", "IDES8", "IDES10", "IDES16", "IVIDEO"];

/// GSREN・LSREN: セル自身の値、なければ本体の値、なければ種別の既定値（`iologic_sr_param`）。
fn sr_param(c: &PlacedCell, main: &PlacedCell, name: &str) -> String {
    if let Some(v) = c.params.get(name) {
        return v.clone();
    }
    let default = if name == "GSREN" && GSREN_DEFAULT_FALSE.contains(&main.typ.as_str()) { "FALSE" } else { "TRUE" };
    main.params.get(name).cloned().unwrap_or_else(|| default.into())
}

/// 本体の `IOLOGIC_FCLK`（FCLK を駆動する HCLK の出力）→ クロックの背骨の名前（`set_iologic_bel_fclk`）。
fn fclk(main: &PlacedCell) -> &'static str {
    match main.attrs.get("IOLOGIC_FCLK").map(|s| s.as_str()) {
        Some("HCLK_OUT0") => "SPINE10",
        Some("HCLK_OUT1") => "SPINE11",
        Some("HCLK_OUT2") => "SPINE12",
        Some("HCLK_OUT3") => "SPINE13",
        _ => "UNKNOWN",
    }
}

/// IO の中の FF の種別の前に付く名前（出力 `OREG_DFFRE`、入力 `IREG_DFFE` など）。
const OREG: &str = "OREG_";
const IREG: &str = "IREG_";

/// IO の中の FF か。
pub fn is_io_ff(t: &str) -> bool {
    t.starts_with(OREG) || t.starts_with(IREG)
}

/// IO の中の FF 1 個の属性。公式ツールが FF の 20 種類について立てるヒューズに合わせた（gowin_pack は対応していない）。
/// 戻り値の 2 つめは、セット／リセットを使うか。`gw5` は GW5A 系（公式ツールは、非同期でない FF ならセット／リセットが
/// なくても SRMODE=LSR_OVER_CE を立てる。GW5A-25A の 20 種類 × A・B で確かめた）。
fn io_ff_attrs(c: &PlacedCell, gw5: bool) -> Result<(Vec<(&'static str, &'static str)>, bool)> {
    let (out, ff) = match c.typ.strip_prefix(OREG) {
        Some(ff) => (true, ff),
        None => (false, c.typ.strip_prefix(IREG).ok_or_else(|| anyhow!("IO の中の FF でない: {}", c.typ))?),
    };
    let kind = ff.strip_prefix("DFF").ok_or_else(|| anyhow!("IO に入れられない FF: {ff}"))?;
    let (neg, kind) = kind.strip_prefix('N').map_or((false, kind), |k| (true, k));
    let sr = kind.strip_suffix('E').unwrap_or(kind);
    if !matches!(sr, "" | "S" | "R" | "P" | "C") {
        bail!("IO に入れられない FF: {ff}");
    }
    let used = |p: &str| c.ports.contains(p);
    let lsr = ["SET", "RESET", "PRESET", "CLEAR"].into_iter().any(used);
    let mut av = Vec::new();
    if out {
        av.extend([("OUTMODE", "OREG"), ("CLKOMUX", "ENABLE"), ("OREG_OUTREGMODE", "FF")]);
        if neg {
            av.push(("CLKOMUX_CLK", "INV"));
        }
        if !used("CE") {
            av.push(("CEOMUX_1", "1"));
        }
        if !lsr {
            av.push(("LSROMUX_0", "0"));
        }
        if matches!(sr, "S" | "P") {
            av.push(("OREG_REGSET", "SET"));
        }
        // トライステートの制御（OEN）の反転（TSMUX_TS=INV）は IOB の TRIMUX_PADDT=INV と同じヒューズで、IOB の側で立てる
    } else {
        av.extend([("CLKIMUX", "ENABLE"), ("IREG_INREGMODE", "FF")]);
        if neg {
            av.push(("CLKIMUX_1", "0"));
        }
        if !used("CE") {
            av.push(("CEIMUX_1", "1"));
        }
        if !lsr {
            av.push(("LSRIMUX_0", "0"));
        }
        if matches!(sr, "S" | "P") {
            av.push(("IREG_REGSET", "SET"));
        }
    }
    if matches!(sr, "S" | "R") || (gw5 && sr.is_empty()) {
        av.push(("SRMODE", "LSR_OVER_CE"));
    }
    // 反転の LUT を吸収した CE・セット／リセット（入力と出力の FF で共有の設定）
    if c.params.contains_key("CE_INV") && used("CE") {
        av.push(("CEIOMUX_CE", "INV"));
    }
    if ["SET", "RESET", "PRESET", "CLEAR"].into_iter().any(|p| used(p) && c.params.contains_key(&format!("{p}_INV"))) {
        av.push(("LSRMUX_LSR", "INV"));
    }
    Ok((av, lsr))
}

/// IO の中の FF の属性値。同じサイトに入力と出力の FF があれば、まとめて 1 回で引く（使わない側のセット／リセットを
/// 切る行が、もう片方の設定と打ち消し合うため）。入力の FF は、同じサイトに出力の FF があれば None（そちらで引く）。
pub fn io_ff_attrvals(db: &ChipDb, c: &PlacedCell, cells: &[PlacedCell], gw5: bool) -> Result<Option<HashSet<i64>>> {
    let s = site(&c.idx);
    let partner = cells.iter().find(|x| x.x == c.x && x.y == c.y && site(&x.idx) == s && x.name != c.name && is_io_ff(&x.typ));
    if c.typ.starts_with(IREG) && partner.is_some() {
        return Ok(None);
    }
    let (mut av, lsr_o) = io_ff_attrs(c, gw5)?;
    let mut lsr_i = false;
    if let Some(p) = partner {
        let (pv, l) = io_ff_attrs(p, gw5)?;
        lsr_i = l;
        av.extend(pv);
    } else if c.typ.starts_with(IREG) {
        lsr_i = lsr_o;
    }
    let lsr_o = lsr_o && c.typ.starts_with(OREG);
    // 使わない側のセット／リセットは切る（切らないと、反対側を使う行が立つ）
    if !lsr_i && !av.contains(&("LSRIMUX_0", "0")) {
        av.push(("LSRIMUX_0", "0"));
    }
    if !lsr_o && !av.contains(&("LSROMUX_0", "0")) {
        av.push(("LSROMUX_0", "0"));
    }
    // 出力の FF がなければ出力のクロックも切る（GW1N-9C の B で、切らないと立つ行がある。公式ツールは立てない）
    if !av.contains(&("OUTMODE", "OREG")) {
        av.push(("CLKOMUX_1", "1"));
    }
    av.retain(|a| !(lsr_i && *a == ("LSRIMUX_0", "0") || lsr_o && *a == ("LSROMUX_0", "0")));
    let mut set = HashSet::new();
    for (a, v) in av {
        db.add_attr_val("IOLOGIC", "iologic", a, v, &mut set)?;
    }
    Ok(Some(set))
}

/// IO ロジックのセル 1 個の属性値（`IOLOGIC` の表の番号）。`main` は本体（IOLOGIC_DUMMY 以外は `c` 自身）。
pub fn attrvals(db: &ChipDb, c: &PlacedCell, main: &PlacedCell) -> Result<HashSet<i64>> {
    let iodelay = c.attrs.get("IODELAY").map(|s| s.trim().to_string());
    if iodelay.as_deref().is_some_and(|v| v != "IN" && v != "OUT") {
        bail!("IODELAY={} は不正", iodelay.as_deref().unwrap_or(""));
    }
    let t = c.typ.as_str();
    // ODDR・IDDR は FCLK を使わない（gowin_pack は `set_iologic_bel_fclk` を呼ばない）
    let fclk = if matches!(t, "ODDR" | "ODDRC" | "IDDR" | "IDDRC") { "UNKNOWN" } else { fclk(main) };
    let is_out = match t {
        "IOLOGIC_DUMMY" => main.params.contains_key("OUTMODE"),
        _ => c.params.contains_key("OUTMODE"),
    };
    let mut av: Vec<(&str, String)> = Vec::new();
    let mut push = |a: &'static str, v: &str| av.push((a, v.to_string()));

    // common_iologic_handler
    // 数のパラメータは 2 進の文字列で来る
    let txclk_zero = c.params.get("TXCLK_POL").is_none_or(|v| v.chars().all(|ch| ch == '0'));
    push("TSHX", if txclk_zero { "SIG" } else { "INV" });
    if c.params.get("HWL").is_some_and(|v| v == "TRUE") {
        push("UPDATE", "SAME");
    }
    push("GSR", if sr_param(c, main, "GSREN") == "TRUE" { "ENGSR" } else { "DISGSR" });

    let get = |k: &str| c.params.get(k).cloned().ok_or_else(|| anyhow!("{k} がない"));
    if t == "IOLOGICO_EMPTY" {
        // 中身のない IO ロジック（出力の IODELAY だけ。`get_IOLOGICO_EMPTY_fuses`）: 共通の属性と遅延だけ
    } else if is_out {
        // get_out_iologic_attrs
        if let Some(v) = c.params.get("UPDATE") {
            push("UPDATE", v);
        }
        let mode = get("OUTMODE")?;
        let lsr_off = sr_param(c, main, "LSREN") == "FALSE";
        if lsr_off && matches!(mode.as_str(), "ODDRX2" | "DDRENABLE" | "DDRENABLE16") {
            push("LSROMUX_0", "0");
        } else if mode != "ODDRX1" || t == "ODDRC" {
            push("LSROMUX_0", "1");
        } else {
            push("LSROMUX_0", "0");
        }
        if mode == "DDRENABLE" || mode == "DDRENABLE16" {
            push("OUTMODE", "DDRENABLE");
            push("ISI", "ENABLE");
        } else {
            push("OUTMODE", &mode);
        }
        push("LSRIMUX_0", "0");
        push("CLKOMUX", "ENABLE");
        if mode != "ODDRX1" {
            push("CLKODDRMUX_WRCLK", "ECLK0");
        }
        push(
            "CLKODDRMUX_ECLK",
            match fclk {
                "SPINE12" | "SPINE13" => "ECLK1",
                "SPINE10" | "SPINE11" => "ECLK0",
                _ => "UNKNOWN",
            },
        );
    } else {
        // get_in_iologic_attrs
        let mode = get("INMODE")?;
        if t != "IDDR" && t != "IDDRC" {
            push("CLKIMUX_1", "1");
            push("LSRIMUX_0", if sr_param(c, main, "LSREN") == "TRUE" { "1" } else { "0" });
            if mode == "DDRENABLE16" {
                push("INMODE", "DDRENABLE");
                push("ISI", "ENABLE");
            } else if mode == "DDRENABLE" {
                push("ISI", "ENABLE");
            } else {
                push("INMODE", &mode);
            }
        } else if t == "IDDR" {
            push("LSRIMUX_0", "0");
            push("INMODE", &mode);
        } else {
            push("LSRIMUX_0", "UNKNOWN");
            push("LSRMUX_LSR", "SIG");
            push("INMODE", &mode);
        }
        push("LSROMUX_0", "0");
        push("CLKIMUX", "ENABLE");
        push("CLKOMUX_1", "1");
        match fclk {
            "SPINE12" | "SPINE13" => push("CLKIDDRMUX_ECLK", "ECLK1"),
            "SPINE10" | "SPINE11" => push("CLKIDDRMUX_ECLK", "ECLK0"),
            _ => {}
        }
    }

    // IODELAY（gowin_pack の handle_iodelay）。動的な制御（SDTAP・VALUE・SETN）はピンをつなぐだけ
    if let Some(dir) = &iodelay {
        let del = if dir == "OUT" { "OUTDEL" } else { "INDEL" };
        for a in [del, "CLKOMUX", "IMARG", "INDEL_0", "INDEL_1"] {
            av.push((a, "ENABLE".into()));
        }
        // C_STATIC_DLY（0〜127）。2 進の文字列か 10 進の数で来る
        let dly = match c.params.get("C_STATIC_DLY").map(|s| s.trim()) {
            None => 0,
            Some(v) if v.len() > 3 && v.chars().all(|ch| ch == '0' || ch == '1') => u32::from_str_radix(v, 2)?,
            Some(v) => v.parse::<u32>().map_err(|_| anyhow!("C_STATIC_DLY {v} が不正"))?,
        };
        if dly > 127 {
            bail!("C_STATIC_DLY {dly} は 0〜127");
        }
        for i in 0..7 {
            if dly >> i & 1 == 1 {
                av.push((["DELAY_DEL0", "DELAY_DEL1", "DELAY_DEL2", "DELAY_DEL3", "DELAY_DEL4", "DELAY_DEL5", "DELAY_DEL6"][i], "1".into()));
            }
        }
    }

    // 中身のない IO ロジックの出力の IODELAY: 公式ツール（1.9.12、GW1N-9C）は CLKOMUX を立てず、LSRIMUX_0・LSROMUX_0 を 0 に
    // する（gowin_pack が入力の単独の IODELAY にしている補正と同じ。gowin_pack は出力ではしない）
    if t == "IOLOGICO_EMPTY" {
        av.retain(|(a, _)| *a != "CLKOMUX");
        av.push(("LSRIMUX_0", "0".into()));
        av.push(("LSROMUX_0", "0".into()));
    }

    let mut set = HashSet::new();
    for (a, v) in av {
        db.add_attr_val("IOLOGIC", "iologic", a, &v, &mut set)?;
    }
    Ok(set)
}

/// GW5A-25A の IO ロジック（`GW5A_25A.common_iologic_handler`・`get_out_iologic_attrs`・`get_in_iologic_attrs`）。
/// `None` はヒューズなし（OSER8 の B 側の `IOLOGIC_DUMMY`）。
pub fn attrvals_gw5a(db: &ChipDb, c: &PlacedCell, main: &PlacedCell) -> Result<Option<HashSet<i64>>> {
    let iodelay = c.attrs.get("IODELAY").map(|s| s.trim().to_string());
    if iodelay.as_deref().is_some_and(|v| v != "IN" && v != "OUT") {
        bail!("IODELAY={} は不正", iodelay.as_deref().unwrap_or(""));
    }
    let t = c.typ.as_str();
    // OSER8 の B 側は公式ツールでも使わない（`GW5A_25A.get_IOLOGIC_DUMMY_fuses`）
    if t == "IOLOGIC_DUMMY" && main.params.get("OUTMODE").is_some_and(|m| m == "ODDRX4") {
        return Ok(None);
    }
    // ODDR・IDDR は本体の FCLK・モードを見ない（`set_iologic_bel_fclk` を呼ばない）
    let plain = matches!(t, "ODDR" | "ODDRC" | "IDDR" | "IDDRC");
    let fclk = if plain { "UNKNOWN" } else { fclk(main) };
    let main_out = if plain { None } else { main.params.get("OUTMODE").map(String::as_str) };
    let main_in = if plain { None } else { main.params.get("INMODE").map(String::as_str) };
    let is_out = match t {
        "IOLOGIC_DUMMY" => main_out.is_some(),
        _ => c.params.contains_key("OUTMODE"),
    };
    let lsr = if main.reset_gnd { "0" } else { "1" };
    let mut av: Vec<(&str, String)> = Vec::new();
    let mut push = |a: &'static str, v: &str| av.push((a, v.to_string()));

    // common_iologic_handler
    let txclk = match c.params.get("TXCLK_POL") {
        Some(v) => i64::from_str_radix(v.trim(), 2).map_err(|_| anyhow!("TXCLK_POL が 2 進数でない: {v}"))?,
        None => 0,
    };
    push("TXCLK_POL", &txclk.to_string());
    if let Some(v) = c.params.get("HWL").filter(|v| *v != "FALSE") {
        push("HWL", v);
    }
    push("GSR", "ENGSR");

    let get = |k: &str| c.params.get(k).cloned().ok_or_else(|| anyhow!("{k} がない"));
    // FCLKSEL の組（HCLK の番号、3 か 4 のどちらを使うか）
    let fclksel = |spine: &str| -> Option<(&'static str, &'static str, &'static str, &'static str)> {
        match spine {
            "SPINE10" => Some(("HCLK0", "HCLK0_", "FCLKSEL3", "HCLK0")),
            "SPINE11" => Some(("HCLK1", "HCLK1_", "FCLKSEL4", "HCLK1")),
            "SPINE12" => Some(("HCLK2", "HCLK2_", "FCLKSEL3", "HCLK2")),
            "SPINE13" => Some(("HCLK3", "HCLK3_", "FCLKSEL4", "HCLK3")),
            _ => None,
        }
    };
    if is_out {
        if fclk != "UNKNOWN" {
            push("WRFCLKSEL", "UNK102");
        }
        if let Some((h, h_, sel, hv)) = fclksel(fclk) {
            push("FCLKSEL0", h);
            push("FCLKSEL1", h);
            push("FCLKSEL2", h_);
            push(sel, hv);
        }
        let mode = get("OUTMODE")?;
        push("LSRIMUX_0", "0");
        match mode.as_str() {
            "ODDRX1" | "ODDRX2" | "ODDRX4" => {
                push("CLKOMUX", "ENABLE");
                push("OCLKCE", "CE");
                push("LSROMUX_0", lsr);
                push("OUTMODE", &mode);
            }
            "ODDRX5" => {
                push("HWL", "TRUE");
                push("CLKOMUX", "ENABLE");
                push("CLKOMUX_CLK", "SIG");
                push("LSROMUX_0", lsr);
                push("OCLKCE", "CE");
                push("OUTMODE", &mode);
            }
            "DDRENABLE" if main_out == Some("VIDEOTX") => {
                push("OUTMODE", "LVDSOUT");
                push("CLKOMUX", "ENABLE");
                push("OCLKCE", "CE");
                push("LSROMUX_0", "0");
            }
            "DDRENABLE" => {
                push("OUTMODE", "UNKNOWN");
                push("CLKOMUX", "ENABLE");
                push("CLKOMUX_CLK", "SIG");
                push("LSROMUX_0", lsr);
                push("OUTCLK", "ENABLE");
                push("OCLKCE", "CE");
            }
            "VIDEOTX" => {
                push("OUTMODE", "LVDSOUT");
                push("CLKOMUX", "ENABLE");
                push("LSROMUX_0", "0");
                push("OCLKCE", "CE");
            }
            // 中身のない IO ロジック（出力の IODELAY だけ）: 公式ツール（GW5AT-60B）は LSR を切るだけ
            "EMPTY" => push("LSROMUX_0", "0"),
            _ => {}
        }
    } else if main_in != Some("DDRENABLE") {
        if let Some((h, h_, sel, hv)) = fclksel(fclk) {
            push("FCLKSEL5", h);
            push("FCLKSEL6", h);
            push("FCLKSEL7", h_);
            push(sel, hv);
        }
        push("LSRMUX_LSR", "SIG");
        let mode = get("INMODE")?;
        // DDRENABLE の側（B）は LSR を使わない
        push("LSRIMUX_0", if mode == "DDRENABLE" { "0" } else { lsr });
        push("LSROMUX_0", "0");
        match mode.as_str() {
            "IDDRX1" | "IDDRX2" | "IDDRX4" | "IDDRX5" => {
                push("INMODE", &mode);
                push("CLKIMUX", "ENABLE");
            }
            "VIDEORX" => {
                push("INMODE", "LVDSIN");
                push("CLKIMUX", "ENABLE");
            }
            _ => push("INMODE", &mode),
        }
    }
    let mut set = HashSet::new();
    for (a, v) in av {
        db.add_attr_val("IOLOGIC", "iologic", a, &v, &mut set)?;
    }
    if let Some(dir) = &iodelay {
        gw5a_iodelay(db, c, dir == "OUT", t == "IOLOGICO_EMPTY", &mut set)?;
    }
    Ok(Some(set))
}

/// GW5A 系の IO ロジックの中の IODELAY の属性値。GW5AT-60B の公式ツール（1.9.12）のビットストリームから決めた
/// （Apicula には名前のない属性 `IOLOGIC_UNKNOWN*` しかない）。
/// - 共通: UNKNOWN123=0・UNKNOWN126=112
/// - 入力の遅延: INDEL・UNKNOWN91=98。出力の遅延: OUTDEL・UNKNOWN91=78・UNKNOWN136=119、OSER などを通さない
///   （`IOLOGICO_EMPTY`）ときは UNKNOWN122=78 も
/// - 静的な遅延 C_STATIC_DLY（0〜255）: UNKNOWN118 = 1 なら '1'、2 以上なら 1000 + 値
/// - 動的な遅延（DYN_DLY_EN="TRUE"。DLYSTEP[7:0] で遅延を決める）: UNKNOWN77・UNKNOWN78=85・UNKNOWN135・UNKNOWN105
fn gw5a_iodelay(db: &ChipDb, c: &PlacedCell, out: bool, empty: bool, set: &mut HashSet<i64>) -> Result<()> {
    if db.dev.family != "GW5AT-60B" {
        bail!("{}: {} の IODELAY は未対応（GW5A 系は GW5AT-60B だけ確かめた）", c.name, db.dev.family);
    }
    let ids = "iologic";
    db.add_attr_val("IOLOGIC", ids, "IOLOGIC_UNKNOWN123", "0", set)?;
    db.add_attr_num("IOLOGIC", ids, "IOLOGIC_UNKNOWN126", 112, set)?;
    if out {
        db.add_attr_val("IOLOGIC", ids, "OUTDEL", "ENABLE", set)?;
        db.add_attr_num("IOLOGIC", ids, "IOLOGIC_UNKNOWN91", 78, set)?;
        db.add_attr_num("IOLOGIC", ids, "IOLOGIC_UNKNOWN136", 119, set)?;
        if empty {
            db.add_attr_num("IOLOGIC", ids, "IOLOGIC_UNKNOWN122", 78, set)?;
        }
    } else {
        db.add_attr_val("IOLOGIC", ids, "INDEL", "ENABLE", set)?;
        db.add_attr_num("IOLOGIC", ids, "IOLOGIC_UNKNOWN91", 98, set)?;
    }
    let dly = match c.params.get("C_STATIC_DLY").map(|s| s.trim()) {
        None => 0,
        Some(v) if v.len() > 3 && v.chars().all(|ch| ch == '0' || ch == '1') => u32::from_str_radix(v, 2)?,
        Some(v) => v.parse::<u32>().map_err(|_| anyhow!("C_STATIC_DLY {v} が不正"))?,
    };
    match dly {
        0 => {}
        1 => db.add_attr_val("IOLOGIC", ids, "IOLOGIC_UNKNOWN118", "1", set)?,
        2..=255 => db.add_attr_num("IOLOGIC", ids, "IOLOGIC_UNKNOWN118", 1000 + dly as i64, set)?,
        _ => bail!("C_STATIC_DLY {dly} は 0〜255"),
    }
    if c.params.get("DYN_DLY_EN").is_some_and(|v| v.trim().trim_matches('"') == "TRUE") {
        db.add_attr_val("IOLOGIC", ids, "IOLOGIC_UNKNOWN77", "ENABLE", set)?;
        db.add_attr_num("IOLOGIC", ids, "IOLOGIC_UNKNOWN78", 85, set)?;
        db.add_attr_val("IOLOGIC", ids, "IOLOGIC_UNKNOWN135", "TRUE", set)?;
        db.add_attr_val("IOLOGIC", ids, "IOLOGIC_UNKNOWN105", "ENABLE", set)?;
    }
    Ok(())
}

/// IO ロジックの BEL の添字（`AO`・`BI` など）から A/B を取り出す。
pub fn site(idx: &str) -> &str {
    idx.strip_suffix(['I', 'O']).unwrap_or(idx)
}

/// CLKDIV の分周比（GW1N-9C は 8 もある）。
fn clkdiv_modes(series: Series) -> &'static [&'static str] {
    match series {
        Series::Gw1n => &["2", "3.5", "4", "5", "8"],
        Series::Gw2a => &["2", "3.5", "4", "5"],
        Series::Gw5a => &["1", "2", "3", "3.5", "4", "5", "6", "7", "8"],
    }
}

/// CLKDIV の属性値（`HCLK` の表の番号）。BEL の添字は `_HCLK{h}_SECT{s}`。
/// GW5A-25A は BEL が `CLKDIV_{h}` で、区画の選択はない（`GW5A_25A.get_CLKDIV_fuses`）。
pub fn clkdiv_attrvals(db: &ChipDb, series: Series, c: &PlacedCell) -> Result<HashSet<i64>> {
    let (h, s) = if series == Series::Gw5a {
        let h = c.idx.chars().last().and_then(|ch| ch.to_digit(10)).ok_or_else(|| anyhow!("CLKDIV の BEL 名が不正: {}", c.idx))?;
        (h as usize, 0)
    } else {
        hclk_section(&c.idx)?
    };
    let modes = clkdiv_modes(series);
    let mode = c.params.get("DIV_MODE").cloned().unwrap_or_else(|| "2".into());
    let mode = if modes.contains(&mode.as_str()) {
        mode
    } else {
        // 2 進の文字列で来たとき（Yosys は 0/1 だけの文字列の末尾に空白を付ける。gowin_pack は先頭の 2 進の部分を読む）
        let digits: String = mode.chars().take_while(|ch| *ch == '0' || *ch == '1').collect();
        let n = i64::from_str_radix(&digits, 2).map_err(|_| anyhow!("DIV_MODE {mode} が不正"))?.to_string();
        if !modes.contains(&n.as_str()) {
            bail!("DIV_MODE {n} はこのデバイスにない");
        }
        n
    };
    let mut av = HashSet::new();
    db.add_attr_val("HCLK", "hclk", &format!("HCLKDIV{h}_DIV"), &mode, &mut av)?;
    if s == 1 {
        db.add_attr_val("HCLK", "hclk", &format!("HCLKDCS{h}_SEL"), &format!("HCLKBK{s}{h}"), &mut av)?;
    }
    Ok(av)
}

/// `_HCLK{h}_SECT{s}` → (h, s)。
pub fn hclk_section(idx: &str) -> Result<(usize, usize)> {
    let r = idx.strip_prefix("_HCLK").and_then(|r| r.split_once("_SECT")).ok_or_else(|| anyhow!("HCLK の BEL 名が不正: {idx}"))?;
    match (r.0.parse::<usize>(), r.1.parse::<usize>()) {
        (Ok(h), Ok(s)) if h < 2 && s < 2 => Ok((h, s)),
        _ => bail!("HCLK の BEL 名が不正: {idx}"),
    }
}
