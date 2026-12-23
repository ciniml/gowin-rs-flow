//! DSP（GW5A-25A）の MULT12X12・MULTADDALU12X12・MULTALU27X18 のヒューズ。Apicula の `gowin_pack.py` の
//! `GW5A_25A.set_mult12x12_attrvals`・`set_multaddalu12x12_attrvals`・`set_multalu27x18_attrvals`・`common_dsp_handler`
//! を移植したもの。属性は表 `5A_DSP`（`dsp_5a_attrids`）で、DSP の 3 タイルのそれぞれに同じ組を当てる。

use std::collections::HashSet;

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::ChipDb;

use crate::netlist::PlacedCell;

pub fn is_dsp5(typ: &str) -> bool {
    matches!(typ, "MULT12X12" | "MULTADDALU12X12" | "MULTALU27X18")
}

/// 属性の値。gowin_pack と同じく、文字列は `dsp_5a_attrvals` の名前、数はそのまま。
enum V {
    S(String),
    N(i64),
}

struct Av<'a> {
    db: &'a ChipDb,
    c: &'a PlacedCell,
    av: HashSet<i64>,
}

impl Av<'_> {
    fn add(&mut self, attr: &str, v: V) -> Result<()> {
        let a = self.db.ids.attr("dsp_5a", attr)?;
        let v = match v {
            V::S(s) => match self.db.ids.val("dsp_5a", &s) {
                Ok(n) => n,
                // 2 進数の数値のパラメータ（gowin_pack は名前として引いて失敗する）
                Err(e) => i64::from_str_radix(&s, 2).map_err(|_| e)?,
            },
            V::N(n) => n,
        };
        let t = self.db.dev.logicinfo.get("5A_DSP").ok_or_else(|| anyhow!("logicinfo に表 5A_DSP がない"))?;
        if let Some(&code) = t.get(&(a, v))
            && code != 0
        {
            self.av.insert(code);
        }
        Ok(())
    }

    fn s(&mut self, attr: &str, v: &str) -> Result<()> {
        self.add(attr, V::S(v.to_string()))
    }

    /// パラメータ `parm`（なければ `default`）を属性 `attr` に。
    fn parm(&mut self, attr: &str, parm: &str, default: &str) -> Result<()> {
        let v = self.c.params.get(parm).map(String::as_str).unwrap_or(default).to_string();
        self.add(attr, V::S(v))
    }

    /// 数の既定値を持つパラメータ（`('ADD_SUB_0', 0)` など）。
    fn parm_num(&mut self, attr: &str, default: i64) -> Result<()> {
        match self.c.params.get(attr) {
            Some(v) => self.add(attr, V::S(v.clone())),
            None => self.add(attr, V::N(default)),
        }
    }

    fn has_attr(&self, a: &str) -> bool {
        self.c.attrs.contains_key(a)
    }

    /// `PRE_LOAD` を 48 ビットにして `PRELOAD_BIT_<n>` に。
    fn preload(&mut self) -> Result<()> {
        let v = self.c.params.get("PRE_LOAD").cloned().unwrap_or_else(|| "0".into());
        let v = if v.len() > 58 { v[v.len() - 48..].to_string() } else { format!("{v:0>48}") };
        for (i, ch) in v.chars().rev().enumerate() {
            self.add(&format!("PRELOAD_BIT_{i}"), V::S(ch.to_string()))?;
        }
        Ok(())
    }

    /// 出力・累算の選択のレジスタ（MULTADDALU12X12 と MULTALU27X18 に共通）。
    fn common_alu(&mut self) -> Result<()> {
        for (a, d) in [("OREG_CLK", "BYPASS"), ("OREG_CE", "CE0"), ("OREG_RESET", "RESET0")] {
            self.parm(&format!("{}0{}", &a[..1], &a[1..]), a, d)?;
            self.parm(&format!("{}1{}", &a[..1], &a[1..]), a, d)?;
        }
        let dyn_casi = self.c.params.get("DYN_CASI_SEL").cloned().unwrap_or_else(|| "FALSE".into());
        self.add("DYN_CASI_SEL", V::S(dyn_casi.clone()))?;
        if dyn_casi == "TRUE" {
            self.s("CASISEL_PAD", "INV")?;
        }
        Ok(())
    }

    fn accsel(&mut self) -> Result<()> {
        for (a, d) in [
            ("ACCSEL_IREG_CLK", "BYPASS"),
            ("ACCSEL_IREG_CE", "CE0"),
            ("ACCSEL_IREG_RESET", "RESET0"),
            ("ACCSEL_PREG_CLK", "BYPASS"),
            ("ACCSEL_PREG_CE", "CE0"),
            ("ACCSEL_PREG_RESET", "RESET0"),
        ] {
            self.parm(&format!("ACCSEL_0{}", &a[6..]), a, d)?;
            self.parm(&format!("ACCSEL_1{}", &a[6..]), a, d)?;
        }
        Ok(())
    }

    fn defaults(&mut self, list: &[(String, D)]) -> Result<()> {
        for (a, d) in list {
            match d {
                D::S(s) => self.parm(a, a, s)?,
                D::N(n) => self.parm_num(a, *n)?,
            }
        }
        Ok(())
    }
}

enum D {
    S(&'static str),
    N(i64),
}

const REG3: [&str; 3] = ["CLK", "CE", "RESET"];
const REG3_DEF: [&str; 3] = ["BYPASS", "CE0", "RESET0"];

/// `GW5A_25A.multaddalu12x12_defaults` / `multalu27x18_defaults` のレジスタの部分。
fn reg_defaults(regs: &[&str]) -> Vec<(String, D)> {
    let mut v = Vec::new();
    for r in regs {
        for (k, d) in REG3.iter().zip(REG3_DEF) {
            v.push((format!("{r}_{k}"), D::S(d)));
        }
    }
    v
}

fn multaddalu12x12_defaults() -> Vec<(String, D)> {
    let mut v = reg_defaults(&[
        "A0REG", "B0REG", "A1REG", "B1REG", "ADDSUB0_IREG", "ADDSUB0_PREG", "ADDSUB1_IREG", "ADDSUB1_PREG", "CASISEL_IREG",
        "CASISEL_PREG",
    ]);
    v.extend([
        ("MULT_RESET_MODE".into(), D::S("SYNC")),
        ("ADD_SUB_0".into(), D::N(0)),
        ("DYN_ADD_SUB_0".into(), D::S("FALSE")),
        ("FB_PREG_EN".into(), D::S("FALSE")),
        ("ADD_SUB_1".into(), D::N(0)),
        ("DYN_ADD_SUB_1".into(), D::S("FALSE")),
        ("CASI_SEL".into(), D::N(0)),
        ("ACC_SEL".into(), D::N(0)),
        ("DYN_ACC_SEL".into(), D::S("FALSE")),
    ]);
    v
}

fn multalu27x18_defaults() -> Vec<(String, D)> {
    let mut v = reg_defaults(&[
        "C_IREG", "C_PREG", "PADDSUB_IREG", "PSEL_IREG", "CSEL_IREG", "CSEL_PREG", "ADDSUB0_IREG", "ADDSUB0_PREG", "ADDSUB1_IREG",
        "ADDSUB1_PREG", "CASISEL_IREG", "CASISEL_PREG",
    ]);
    for (a, d) in [
        ("MULT_RESET_MODE", D::S("SYNC")),
        ("ADD_SUB_0", D::N(0)),
        ("DYN_ADD_SUB_0", D::S("FALSE")),
        ("FB_PREG_EN", D::S("FALSE")),
        ("ADD_SUB_1", D::N(0)),
        ("DYN_ADD_SUB_1", D::S("FALSE")),
        ("ACC_SEL", D::N(0)),
        ("DYN_ACC_SEL", D::S("FALSE")),
        ("SOA_PREG_EN", D::S("FALSE")),
        ("A_SEL", D::N(0)),
        ("DYN_A_SEL", D::S("FALSE")),
        ("P_SEL", D::N(0)),
        ("DYN_P_SEL", D::S("FALSE")),
        ("P_ADDSUB", D::N(0)),
        ("DYN_P_ADDSUB", D::S("FALSE")),
        ("ADD_SUB_0", D::N(0)),
        ("DYN_ADD_SUB_0", D::S("FALSE")),
        ("ADD_SUB_1", D::N(0)),
        ("DYN_ADD_SUB_1", D::S("FALSE")),
        ("ACC_SEL", D::N(0)),
        ("DYN_ACC_SEL", D::S("FALSE")),
        ("C_SEL", D::N(0)),
        ("DYN_C_SEL", D::S("FALSE")),
        ("MULT12X12_EN", D::S("FALSE")),
    ] {
        v.push((a.into(), d));
    }
    v
}

/// セルの属性の組と、それを当てるタイル（DSP の 3 タイル）。
pub fn fuses(db: &ChipDb, c: &PlacedCell) -> Result<Vec<(usize, usize, HashSet<gowin_chipdb::Coord>)>> {
    let b = c.idx.as_bytes();
    if b.len() < 2 || !b[b.len() - 1].is_ascii_digit() {
        bail!("{}: DSP の BEL の番号が不正: {}", c.name, c.idx);
    }
    let idx = (b[b.len() - 1] - b'0') as usize;
    let mut a = Av { db, c, av: HashSet::new() };
    a.s("UNK_192", "UNK_23")?;
    a.s("CE0_MUX", "CE0_IN")?;
    a.s("CE1_MUX", "CE1_IN")?;
    match c.typ.as_str() {
        "MULT12X12" => {
            if idx != 0 {
                a.s("MULT12_1_EN", "TRUE")?;
            } else {
                a.s("MULT12X12_EN", "TRUE")?;
                a.s("ALU_OP0_MUX", "MULT0")?;
            }
            for (k, d) in REG3.iter().zip(REG3_DEF) {
                for p in ["AREG", "BREG", "PREG", "OREG"] {
                    let parm = format!("{p}_{k}");
                    a.parm(&format!("{}{idx}{}", &parm[..1], &parm[1..]), &parm, d)?;
                }
            }
            a.parm("MULT_RESET_MODE", "MULT_RESET_MODE", "SYNC")?;
        }
        "MULTADDALU12X12" => {
            a.s("MULT12_1_EN", "TRUE")?;
            a.s("MULT12X12_EN", "TRUE")?;
            a.s("ALU_OP0_MUX", "MULT0")?;
            a.s("ALU", "ENABLE")?;
            a.s("UNK_CLK_191", "CLK0")?;
            if a.has_attr("USE_CASCADE_OUT") {
                a.s("CASO", "ENABLE")?;
            }
            a.common_alu()?;
            for (r, d) in [
                ("PREG0_CLK", "BYPASS"),
                ("PREG0_CE", "CE0"),
                ("PREG0_RESET", "RESET0"),
                ("PREG1_CLK", "BYPASS"),
                ("PREG1_CE", "CE0"),
                ("PREG1_RESET", "RESET0"),
            ] {
                a.parm(&format!("P{}REG{}", &r[4..5], &r[5..]), r, d)?;
            }
            a.accsel()?;
            a.preload()?;
            a.defaults(&multaddalu12x12_defaults())?;
        }
        "MULTALU27X18" => {
            a.s("ALU_OP0_MUX", "MULT0")?;
            a.s("ALU", "ENABLE")?;
            a.s("UNK_CLK_191", "CLK0")?;
            if a.has_attr("MULT27X36_MAIN") {
                a.s("MULT27X36", "ENABLE")?;
            } else if a.has_attr("MULT27X36_AUX") {
                a.add("CASI_SEL", V::N(1))?;
            } else {
                let v = match c.params.get("CASI_SEL") {
                    Some(v) => i64::from_str_radix(v, 2).map_err(|_| anyhow!("CASI_SEL が 2 進数でない: {v}"))?,
                    None => 0,
                };
                a.add("CASI_SEL", V::N(v))?;
            }
            if a.has_attr("USE_CASCADE_OUT") {
                a.s("CASO", "ENABLE")?;
            }
            a.common_alu()?;
            for (k, d) in REG3.iter().zip(REG3_DEF) {
                for p in ["AREG", "BREG"] {
                    let parm = format!("{p}_{k}");
                    a.parm(&format!("{}{idx}{}", &parm[..1], &parm[1..]), &parm, d)?;
                }
            }
            for (k, d) in REG3.iter().zip(REG3_DEF) {
                let parm = format!("DREG_{k}");
                a.parm(&format!("A1REG_{k}"), &parm, d)?;
                a.parm(&format!("B1REG_{k}"), &parm, d)?;
            }
            for (k, d) in REG3.iter().zip(REG3_DEF) {
                a.parm(&format!("P0REG_{k}"), &format!("PREG_{k}"), d)?;
            }
            a.accsel()?;
            a.preload()?;
            a.defaults(&multalu27x18_defaults())?;
        }
        t => bail!("GW5A の DSP ではない: {t}"),
    }
    let mut out = Vec::new();
    for x in c.x..c.x + 3 {
        let ttyp = db.dev.ttyp(x, c.y);
        if db.dev.shortval.get(&ttyp).is_some_and(|m| m.contains_key("5A_DSP")) {
            out.push((x, c.y, db.shortval_fuses(ttyp, &a.av, "5A_DSP")?));
        }
    }
    Ok(out)
}
