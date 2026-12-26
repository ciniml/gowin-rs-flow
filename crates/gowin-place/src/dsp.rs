//! DSP の乗算器（MULT9X9・MULT18X18）のパッキングと配置。nextpnr の `pack_dsp.cc`（MULT9X9・MULT18X18 の場合）と
//! `adjust_dsp_pin_mapping` に合わせる。
//!
//! - 演算子の鎖（SIA・SIB → SOA・SOB）は使わないので外す
//! - レジスタ（AREG・BREG・PIPE_REG・OUT_REG など）を使わないセルは CE・CLK・RESET を外す（何がつながっていても動作に関係しない）。
//!   使うセルは CE・CLK・RESET を DSP の共有の入力に割り当てる: CE・CLK はマクロ（DSP の半分）ごとに CE0〜3・CLK0〜3、
//!   RESET は DSP ごとに RESET0〜3（マクロ 1 の RESETi はマクロ 0 と同じワイヤ）。割り当てた番号を属性 `CE`・`CLK`・`RESET`
//!   に書き（gowin_pack が読む。0 番はヒューズなし）、ポートの名前を `CE<番号>` などに変える。定数のネット（CE = 1、
//!   RESET = 0）も nextpnr と同じく 1 つのネットとして割り当てて配線する
//! - ASEL・BSEL のつながり先を属性 `NET_ASEL`・`NET_BSEL`（`GND`・`VCC`・`NET`）に書く（gowin_pack が読む）
//! - 最初の配置: DSP のタイル（9 タイル幅）の左端の BEL に、MULT18X18 を先に、MULT9X9 を残りの枠に順に置く。そのあと
//!   焼きなまし（[`crate::place`]）で、サイトの中身を丸ごと別のサイトと入れ替えて動かす（[`DspPlan`]）。
//!   MULT18X18`<mac><i>` は MULT9X9`<mac><2i>`・`<mac><2i+1>` と同じ乗算器を使う。1 つのマクロに 9 ビットと 18 ビットを混ぜず、
//!   隣り合う 9x9 は ASIGN・BSIGN・ASEL・BSEL・CE・CLK・RESET を共有する（nextpnr の `dsp_valid`）。マクロの CE・CLK、
//!   DSP の RESET の異なるネットはそれぞれ 4 つまで

use anyhow::{Result, bail};
use gowin_chipdb::Device;
use serde_json::json;

use crate::design::{CellId, Design, Dir, NetId};

pub fn is_dsp(typ: &str) -> bool {
    matches!(typ, "MULT9X9" | "MULT18X18") || is_alu_dsp(typ)
}

/// マクロ（DSP の半分）を丸ごと使う MULTALU18X18・MULTADDALU18X18・MULTALU36X18 と、DSP を丸ごと使う MULT36X36。
/// ポートは `A[3]` の形で読み、ここで BEL のピンの名前にする。
pub fn is_alu_dsp(typ: &str) -> bool {
    matches!(typ, "MULTALU18X18" | "MULTADDALU18X18" | "MULTALU36X18" | "MULT36X36")
}

fn param_int(d: &Design, c: CellId, k: &str) -> i64 {
    match d.cells[c].params.get(k) {
        Some(serde_json::Value::String(v)) => i64::from_str_radix(v, 2).unwrap_or(0),
        Some(serde_json::Value::Number(n)) => n.as_i64().unwrap_or(0),
        _ => 0,
    }
}

/// MULTALU18X18・MULTADDALU18X18 のポートを nextpnr の `pack_dsp` と同じ名前にする（BEL のピン名）。
/// ポートは `A[3]` の形で来る（design.rs）。使わない入力は外す。演算子の鎖（CASI・SIA など）は対応しない。
fn rename_alu(d: &mut Design, c: CellId) -> Result<()> {
    let (gnd, vcc) = (d.gnd, d.vcc);
    let typ = d.cells[c].typ.clone();
    let name = d.cells[c].name.clone();
    let alu = typ == "MULTALU18X18";
    let mode = param_int(d, c, if alu { "MULTALU18X18_MODE" } else { "MULTADDALU18X18_MODE" });
    if !(0..=2).contains(&mode) {
        bail!("{name}: {typ}_MODE が 0〜2 でない: {mode}");
    }
    // 鎖のポートは定数 0 か、つながっていないもの（CASI は鎖でつないだもの（USE_CASCADE_IN）も）
    let cas_in = d.cells[c].attrs.contains_key("USE_CASCADE_IN");
    let cas_out = d.cells[c].attrs.contains_key("USE_CASCADE_OUT");
    for p in d.cells[c].ports.iter() {
        let base = p.name.split('[').next().unwrap_or("");
        if matches!(base, "CASI" | "CASO" | "SIA" | "SIB" | "SOA" | "SOB")
            && p.net.is_some_and(|n| n != gnd)
            && p.dir == Dir::In
            && !(base == "CASI" && cas_in)
        {
            bail!("{name}: 演算子の鎖（{}）は対応していない", p.name);
        }
    }
    let net_type = |n: Option<NetId>| match n {
        Some(n) if n == gnd => "GND",
        Some(n) if n == vcc => "VCC",
        Some(_) => "NET",
        None => "",
    };
    let mut ports = std::mem::take(&mut d.cells[c].ports);
    let mut keep = Vec::new();
    let accload = ports.iter().find(|p| p.name == "ACCLOAD").and_then(|p| p.net);
    let bsign = ports.iter().find(|p| p.name == "BSIGN").and_then(|p| p.net);
    for mut p in ports.drain(..) {
        let (base, idx) = match p.name.split_once('[') {
            Some((b, i)) => (b.to_string(), i.trim_end_matches(']').parse::<usize>().ok()),
            None => (p.name.clone(), None),
        };
        let new = match (alu, base.as_str(), idx) {
            // 鎖でつないだ CASO・CASI は残す（専用の配線で、配線はしない。タイミング解析が経路として見る）
            (_, "CASI", Some(i)) if cas_in => Some(format!("CASI[{i}]")),
            (_, "CASO", Some(i)) if cas_out => Some(format!("CASO[{i}]")),
            (_, "CASI" | "CASO" | "SIA" | "SIB" | "SOA" | "SOB", _) => None,
            (_, "CE" | "CLK" | "RESET", _) => Some(base.clone()),
            (_, "DOUT", Some(i)) => Some(format!("DOUT{i}")),
            // MULTALU18X18
            (true, "A" | "B", Some(i)) => Some(format!("{base}{i}{}", if mode == 2 { 0 } else { 1 })),
            (true, "C", Some(i)) => (mode == 0).then(|| format!("C{i}")),
            (true, "D", Some(i)) => (mode == 2).then(|| format!("D{i}")),
            (true, "ASIGN" | "BSIGN", None) => Some(format!("{base}{}", if mode == 2 { 0 } else { 1 })),
            // モード 2 の DSIGN は BSIGN0 と同じワイヤ（nextpnr の注釈）。同じネットでなければ配線できない
            (true, "DSIGN", None) => {
                if mode == 2 && p.net.is_some() && p.net != bsign {
                    bail!("{name}: MULTALU18X18 のモード 2 では DSIGN と BSIGN を同じ信号にする（同じワイヤ）");
                }
                None
            }
            (true, "ACCLOAD", None) => None, // 下で ACCLOAD0・ACCLOAD1 にする
            // MULTADDALU18X18
            (false, "A0" | "B0" | "A1" | "B1", Some(i)) => Some(format!("{}{i}{}", &base[..1], &base[1..])),
            (false, "C", Some(i)) => (mode == 0).then(|| format!("C{i}")),
            (false, "ASIGN" | "BSIGN" | "ASEL" | "BSEL", Some(i)) => Some(format!("{base}{i}")),
            (false, "ACCLOAD", None) => None,
            _ => bail!("{name}: {typ} の知らないポート {}", p.name),
        };
        if let Some(n) = new {
            p.name = n;
            keep.push(p);
        }
    }
    d.cells[c].ports = keep;
    if alu {
        if mode != 2 {
            d.connect(c, "ASIGN0", Dir::In, gnd);
            d.connect(c, "BSIGN0", Dir::In, gnd);
        } else {
            d.connect(c, "ASIGN1", Dir::In, gnd);
        }
        // ACCLOAD は ACCLOAD0・ACCLOAD1 の両方（nextpnr の cell_bel_pins）
        let n = accload.unwrap_or(gnd);
        d.cells[c].attrs.insert("NET_ACCLOAD".into(), json!(net_type(accload)));
        d.connect(c, "ACCLOAD0", Dir::In, n);
        d.connect(c, "ACCLOAD1", Dir::In, n);
    } else {
        for k in ["ASEL0", "ASEL1", "BSEL0", "BSEL1"] {
            let v = net_type(d.cells[c].port(k));
            d.cells[c].attrs.insert(format!("NET_{k}"), json!(v));
        }
        d.cells[c].attrs.insert("NET_ACCLOAD".into(), json!(net_type(accload)));
        if mode == 1
            && let Some(n) = accload
            && n != gnd
            && n != vcc
        {
            d.connect(c, "ALUSEL4", Dir::In, n);
            d.connect(c, "ALUSEL6", Dir::In, n);
        }
    }
    Ok(())
}

/// MULTALU36X18・MULT36X36 のポートを nextpnr の `pack_dsp` と同じ名前にする。
/// - MULTALU36X18: A（18 ビット）は両方の乗算器（`A<i>0`・`A<i>1`）、B は `B<i>`（36 ビット）、C はモード 0 だけ。
///   ASIGN は ASIGN0・ASIGN1、BSIGN は BSIGN1（BSIGN0 = 0）。モード 1 で ACCLOAD が信号なら ALUSEL4・ALUSEL6
/// - MULT36X36: A・B の各ビットは `<名前><i>0`・`<名前><i>1` の 2 本、ASIGN・BSIGN も 2 本。下位の乗算器の符号（ZERO_ASIGN0
///   など）は 0。CE・CLK・RESET は配置で `CE<番号>0`・`CE<番号>1` の両方につなぐ
fn rename36(d: &mut Design, c: CellId) -> Result<()> {
    let (gnd, vcc) = (d.gnd, d.vcc);
    let typ = d.cells[c].typ.clone();
    let name = d.cells[c].name.clone();
    let m36 = typ == "MULT36X36";
    let mode = if m36 { 0 } else { param_int(d, c, "MULTALU36X18_MODE") };
    if !(0..=2).contains(&mode) {
        bail!("{name}: MULTALU36X18_MODE が 0〜2 でない: {mode}");
    }
    let cas_in = d.cells[c].attrs.contains_key("USE_CASCADE_IN");
    let net_type = |n: Option<NetId>| match n {
        Some(n) if n == gnd => "GND",
        Some(n) if n == vcc => "VCC",
        Some(_) => "NET",
        None => "",
    };
    let mut ports = std::mem::take(&mut d.cells[c].ports);
    let accload = ports.iter().find(|p| p.name == "ACCLOAD").and_then(|p| p.net);
    let mut keep = Vec::new();
    for p in ports.drain(..) {
        let (base, idx) = match p.name.split_once('[') {
            Some((b, i)) => (b.to_string(), i.trim_end_matches(']').parse::<usize>().ok()),
            None => (p.name.clone(), None),
        };
        let names: Vec<String> = match (base.as_str(), idx) {
            ("CASI", _) if p.net.is_some_and(|n| n != gnd) && p.dir == Dir::In && !cas_in => {
                bail!("{name}: 演算子の鎖（{}）は対応していない", p.name)
            }
            ("CASI" | "CASO", _) => vec![],
            ("CE" | "CLK" | "RESET", None) => vec![base.clone()],
            ("DOUT", Some(i)) => vec![format!("DOUT{i}")],
            ("A", Some(i)) if !m36 => vec![format!("A{i}0"), format!("A{i}1")],
            ("B", Some(i)) if !m36 => vec![format!("B{i}")],
            ("A" | "B", Some(i)) => vec![format!("{base}{i}0"), format!("{base}{i}1")],
            ("C", Some(i)) if !m36 => if mode == 0 { vec![format!("C{i}")] } else { vec![] },
            ("ASIGN", None) => vec!["ASIGN0".into(), "ASIGN1".into()],
            ("BSIGN", None) if !m36 => vec!["BSIGN1".into()],
            ("BSIGN", None) => vec!["BSIGN0".into(), "BSIGN1".into()],
            ("ACCLOAD", None) if !m36 => vec![],
            _ => bail!("{name}: {typ} の知らないポート {}", p.name),
        };
        for n in names {
            let mut q = p.clone();
            q.name = n;
            keep.push(q);
        }
    }
    d.cells[c].ports = keep;
    if m36 {
        for z in ["ZERO_ASIGN0", "ZERO_BSIGN0", "ZERO_BSIGN1", "ZERO_ASIGN1"] {
            d.connect(c, z, Dir::In, gnd);
        }
    } else {
        d.connect(c, "BSIGN0", Dir::In, gnd);
        d.cells[c].attrs.insert("NET_ACCLOAD".into(), json!(net_type(accload)));
        if mode == 1
            && let Some(n) = accload
            && n != gnd
            && n != vcc
        {
            d.connect(c, "ALUSEL4", Dir::In, n);
            d.connect(c, "ALUSEL6", Dir::In, n);
        }
    }
    Ok(())
}

/// 演算子の鎖（CASO → CASI）のつながりを探し、属性 `USE_CASCADE_OUT`・`USE_CASCADE_IN` を書く（gowin_pack と同じ）。
/// 前のセル → 後ろのセル。CASI は 55 ビットすべてが 1 つのセルの CASO の同じビットでなければならない。
fn find_chains(d: &mut Design, cells: &[CellId]) -> Result<std::collections::HashMap<CellId, CellId>> {
    let gnd = d.gnd;
    let mut caso: std::collections::HashMap<NetId, (CellId, String)> = std::collections::HashMap::new();
    for &c in cells {
        for p in &d.cells[c].ports {
            if p.dir == Dir::Out && p.name.starts_with("CASO[") && let Some(n) = p.net {
                caso.insert(n, (c, p.name[4..].to_string()));
            }
        }
    }
    let mut links = std::collections::HashMap::new();
    for &c in cells {
        let mut from: Option<CellId> = None;
        for p in &d.cells[c].ports {
            if p.dir != Dir::In || !p.name.starts_with("CASI[") {
                continue;
            }
            let Some(n) = p.net.filter(|n| *n != gnd) else { continue };
            match caso.get(&n) {
                Some((src, bit)) if *bit == p.name[4..] && from.is_none_or(|f| f == *src) => from = Some(*src),
                _ => bail!("{}: CASI は別の DSP の CASO の同じビットにつなぐ（{}）", d.cells[c].name, p.name),
            }
        }
        if let Some(f) = from {
            if !is_alu_dsp(&d.cells[f].typ) || !is_alu_dsp(&d.cells[c].typ) {
                bail!("{}: 鎖は MULTALU18X18・MULTADDALU18X18 どうしだけ", d.cells[c].name);
            }
            if links.insert(f, c).is_some() {
                bail!("{}: CASO を 2 つの DSP につないでいる", d.cells[f].name);
            }
            d.cells[f].attrs.insert("USE_CASCADE_OUT".into(), json!("1"));
            d.cells[c].attrs.insert("USE_CASCADE_IN".into(), json!("1"));
        }
    }
    Ok(links)
}

/// 前置加算器（PADD9・PADD18）を、その出力を A に受ける乗算器（MULT9X9・MULT18X18）と 1 つのセルにする。
/// 乗算器のポート: A・B ← 前置加算器の A・B、C ← 乗算器の B、ADDSUB ← ADD_SUB（定数）。属性 `PADD` を書き、
/// 配置で `PADD9<mac><idx>`・`PADD18<mac><idx>` の BEL に置く（ビットストリームは乗算器の設定に前置加算器の設定を足す）。
/// 前置加算器の出力は乗算器の A だけにつなぐ。レジスタ（AREG・BREG・SOREG）と鎖（SI・SBI・ASEL）は使わない。
fn merge_padd(d: &mut Design) -> Result<()> {
    let (gnd, vcc) = (d.gnd, d.vcc);
    let padds: Vec<CellId> = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && matches!(d.cells[c].typ.as_str(), "PADD9" | "PADD18")).collect();
    if padds.is_empty() {
        return Ok(());
    }
    let (_, users) = d.net_users();
    for p in padds {
        let name = d.cells[p].name.clone();
        let (k, mt) = if d.cells[p].typ == "PADD9" { (9, "MULT9X9") } else { (18, "MULT18X18") };
        for r in ["AREG", "BREG", "SOREG"] {
            if param_int(d, p, r) != 0 {
                bail!("{name}: 前置加算器の {r} は対応していない");
            }
        }
        if d.cells[p].port("ASEL").is_some_and(|n| n != gnd) {
            bail!("{name}: 前置加算器の ASEL（鎖）は対応していない");
        }
        let mut mult: Option<CellId> = None;
        for i in 0..k {
            let Some(n) = d.cells[p].port(&format!("DOUT{i}")) else { bail!("{name}: DOUT{i} がつながっていない") };
            let u = &users[n];
            let ok = d.nets[n].top_port.is_none()
                && u.len() == 1
                && d.cells[u[0].0].typ == mt
                && u[0].1 == format!("A{i}")
                && mult.is_none_or(|m| m == u[0].0);
            if !ok {
                bail!("{name}: 前置加算器の出力は {mt} の A にだけつなぐ");
            }
            mult = Some(u[0].0);
        }
        let m = mult.unwrap();
        let sub = param_int(d, p, "ADD_SUB") != 0;
        let get = |d: &Design, c: CellId, s: &str| d.cells[c].port(s).unwrap_or(gnd);
        let pa: Vec<NetId> = (0..k).map(|i| get(d, p, &format!("A{i}"))).collect();
        let pb: Vec<NetId> = (0..k).map(|i| get(d, p, &format!("B{i}"))).collect();
        let mb: Vec<NetId> = (0..k).map(|i| get(d, m, &format!("B{i}"))).collect();
        for i in 0..k {
            d.connect(m, &format!("A{i}"), Dir::In, pa[i]);
            d.connect(m, &format!("B{i}"), Dir::In, pb[i]);
            d.connect(m, &format!("C{i}"), Dir::In, mb[i]);
        }
        d.connect(m, "ADDSUB", Dir::In, if sub { vcc } else { gnd });
        d.cells[m].attrs.insert("PADD".into(), json!("1"));
        d.cells[p].dead = true;
        d.cells[p].ports.clear();
    }
    Ok(())
}

/// 配置で DSP のサイトの中身を入れ替えるための情報（[`crate::place`]）。サイトの中身（2 つのマクロ）を丸ごと別のサイトへ
/// 動かしても、マクロの中の制約（9・18 ビットを混ぜない、CE・CLK・RESET の数）は変わらない。変わりうるのは隣のマクロとの
/// 演算子の鎖の向き（`cas`）だけなので、入れ替えのたびに確かめる。サイトをまたぐ鎖を含むサイトは動かさない（`locked`）。
#[derive(Clone, Debug, Default)]
pub struct DspPlan {
    /// DSP のサイト（左端のタイル）。同じ行で左から順。
    pub sites: Vec<(usize, usize)>,
    /// (セル, 最初に置いたサイトの番号)。
    pub cells: Vec<(CellId, usize)>,
    /// マクロ（サイト × 2）ごとの (鎖へ出す, 鎖から足す)。
    pub cas: Vec<(bool, bool)>,
    pub locked: Vec<bool>,
    /// サイトの種類（0: DSP、1: BSRAM）。空なら全部 DSP。入れ替えは同じ種類のサイトの間だけ。
    pub kind: Vec<u8>,
}

impl DspPlan {
    pub fn kind_of(&self, s: usize) -> u8 {
        self.kind.get(s).copied().unwrap_or(0)
    }

    /// BSRAM のサイトを足す（BSRAM も焼きなましでサイトの中身を入れ替える。種類 1）。
    pub fn add_bsram(&mut self, b: crate::bsram::BsramPlan) {
        let off = self.sites.len();
        self.kind.resize(off, 0);
        for (i, s) in b.sites.into_iter().enumerate() {
            self.sites.push(s);
            self.kind.push(1);
            self.cas.extend([(false, false), (false, false)]);
            self.locked.push(b.locked[i]);
        }
        self.cells.extend(b.cells.into_iter().map(|(c, s)| (c, off + s)));
    }

    /// マクロ li の鎖でつながる次のマクロ（同じ行）。
    pub fn next_macro(&self, li: usize) -> Option<usize> {
        if li % 2 == 0 {
            Some(li + 1)
        } else {
            let s = li / 2;
            (s + 1 < self.sites.len() && self.sites[s + 1].1 == self.sites[s].1).then_some(li + 1)
        }
    }
}

pub fn pack(d: &mut Design, dev: &Device) -> Result<DspPlan> {
    if crate::dsp5a::has_dsp5a(dev) {
        return crate::dsp5a::pack(d, dev);
    }
    merge_padd(d)?;
    let cells: Vec<CellId> = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && is_dsp(&d.cells[c].typ)).collect();
    if cells.is_empty() {
        return Ok(DspPlan::default());
    }
    let (gnd, vcc) = (d.gnd, d.vcc);
    let chain_next = find_chains(d, &cells)?;
    for &c in &cells {
        match d.cells[c].typ.as_str() {
            "MULTALU36X18" | "MULT36X36" => rename36(d, c)?,
            t if is_alu_dsp(t) => rename_alu(d, c)?,
            _ => {}
        }
    }
    // レジスタを使うか（*REG・*_REG・ACCLOAD_REG0 などのどれかが 1）
    let regs = |d: &Design, c: CellId| {
        d.cells[c].params.iter().any(|(k, v)| {
            (k.ends_with("REG") || k.contains("_REG"))
                && match v {
                    serde_json::Value::String(v) => v.chars().any(|ch| ch == '1'),
                    serde_json::Value::Number(n) => n.as_i64() != Some(0),
                    _ => false,
                }
        })
    };
    // レジスタを使うセルの (CE, CLK, RESET)
    let mut ctl3: Vec<Option<[NetId; 3]>> = vec![None; d.cells.len()];
    for &c in &cells {
        if regs(d, c) {
            let get = |p: &str| d.cells[c].port(p).unwrap_or(gnd);
            ctl3[c] = Some([get("CE"), get("CLK"), get("RESET")]);
        }
        // レジスタを使わないセルの CE・CLK・RESET は動作に関係しない（利用者が置いたセルではつながっていることがある）ので外す
        d.cells[c].ports.retain(|p| {
            !(matches!(p.name.as_str(), "CE" | "CLK" | "RESET") || ["SIA", "SIB", "SOA", "SOB"].iter().any(|s| p.name.starts_with(s)))
        });
        for p in ["ASEL", "BSEL"] {
            if is_alu_dsp(&d.cells[c].typ) {
                break;
            }
            let v = match d.cells[c].port(p) {
                Some(n) if n == gnd => "GND",
                Some(n) if n == vcc => "VCC",
                Some(_) => "NET",
                None => "",
            };
            d.cells[c].attrs.insert(format!("NET_{p}"), json!(v));
        }
    }

    // DSP のタイル
    let mut sites: Vec<(usize, usize)> = Vec::new();
    for y in 0..dev.rows() {
        for x in 0..dev.cols() {
            let t = dev.ttyp(x, y);
            if dev.tile_types.get("D").is_some_and(|v| v.contains(&t)) && dev.tile(x, y).bels.contains_key("MULT18X1800") {
                sites.push((x, y));
            }
        }
    }

    // マクロ（サイト, mac）ごとの状態。nextpnr の dsp_valid と同じ制約:
    // - 1 つのマクロに 9 ビットと 18 ビットの乗算器を混ぜない
    // - 隣り合う 9x9（2i と 2i+1）は ASIGN・BSIGN・ASEL・BSEL・CE・CLK・RESET が同じネット（配線を共有する）
    // - マクロの CE・CLK、DSP の RESET の異なるネットはそれぞれ 4 つまで
    type Key = ([Option<NetId>; 4], Option<[NetId; 3]>);
    #[derive(Clone, Default)]
    struct Mac {
        big: Option<bool>,
        slot: [Option<Key>; 4],
        ce: Vec<NetId>,
        clk: Vec<NetId>,
    }
    let mut macs = vec![[Mac::default(), Mac::default()]; sites.len()];
    let mut resets: Vec<Vec<NetId>> = vec![Vec::new(); sites.len()];
    let ctl = |d: &Design, c: CellId| ["ASIGN", "BSIGN", "ASEL", "BSEL"].map(|p| d.cells[c].port(p));
    // ネットを番号の表に足せるか（足したときの番号）
    let fits = |v: &Vec<NetId>, n: NetId| v.iter().position(|&x| x == n).or((v.len() < 4).then_some(v.len()));
    // 演算子の鎖（CASO → CASI）は、サイトの順（同じ行で左から）にマクロ 0 → マクロ 1 → 次のサイトのマクロ 0 とつながっている。
    // 累算で ACCLOAD が定数 0 でない MULTALU18X18（モード 0・1）・MULTADDALU18X18（モード 1）は鎖への出力（OR2CASCADE_EN）を
    // 有効にするので、すぐ後ろのマクロの CASI にその出力が入る。CASI を足すモード（MULTALU18X18 のモード 1・2、
    // MULTADDALU18X18 のモード 2）のセルをその後ろに置かない（実機で、足されてしまうのを確かめた。Gowin EDA の属性にも
    // CASI を 0 にする設定は見当たらない）。(出す, 足す)
    let cas_role = |d: &Design, c: CellId| -> (bool, bool) {
        let t = d.cells[c].typ.as_str();
        let acc = d.cells[c].attrs.get("NET_ACCLOAD").and_then(|v| v.as_str()).is_some_and(|v| v == "VCC" || v == "NET");
        match t {
            "MULTALU18X18" => {
                let m = param_int(d, c, "MULTALU18X18_MODE");
                (m != 2 && acc, m != 0)
            }
            "MULTADDALU18X18" => {
                let m = param_int(d, c, "MULTADDALU18X18_MODE");
                (m == 1 && acc, m == 2)
            }
            // MULTALU36X18 はモード 1・2 が CASI を足しうるとみる。MULT36X36 のマクロ 0 はモード 1（ACCLOAD = 0）で、前の
            // マクロの出力を足すかどうか確かめていないので、足すものとして扱う
            "MULTALU36X18" => {
                let m = param_int(d, c, "MULTALU36X18_MODE");
                (m == 1 && acc, m != 0)
            }
            "MULT36X36" => (false, true),
            _ => (false, false),
        }
    };
    let mut cas: Vec<(bool, bool)> = vec![(false, false); sites.len() * 2];
    // 鎖でつながる前のマクロ（同じ行の左隣のサイトのマクロ 1）
    let prev = |li: usize| -> Option<usize> {
        if li % 2 == 1 {
            Some(li - 1)
        } else if li >= 2 && sites[li / 2 - 1].1 == sites[li / 2].1 {
            Some(li - 1)
        } else {
            None
        }
    };
    let next = |li: usize| -> Option<usize> { (li + 1 < sites.len() * 2).then_some(li + 1).filter(|&n| prev(n) == Some(li)) };
    let mut out = Vec::new();
    // MULT36X36 を先に、左から両方のマクロが空いたサイトに置く（残りのマクロが続くので、合成でマクロの数だけ数えればよい。
    // `gowin-synth` の mul.rs の Budget）
    let m36: Vec<CellId> = cells.iter().copied().filter(|&c| d.cells[c].typ == "MULT36X36").collect();
    for c in m36 {
        // 2 つのマクロとも空いたサイト。CE・CLK・RESET は 0 番（両方のマクロの CE<i>0・CE<i>1 につなぐ）
        let key: Key = (ctl(d, c), ctl3[c]);
        let free = |m: &Mac| m.big.is_none() && m.slot.iter().all(|s| s.is_none());
        let Some(s) = (0..sites.len()).find(|&s| {
            free(&macs[s][0]) && free(&macs[s][1]) && resets[s].is_empty() && !prev(2 * s).is_some_and(|p| cas[p].0)
        }) else {
            bail!("DSP が足りない（{} の置き場所がない）", d.cells[c].name);
        };
        for mac in 0..2 {
            let m = &mut macs[s][mac];
            m.big = Some(true);
            m.slot = [Some(key); 4];
            if let Some([ce, clk, _]) = ctl3[c] {
                m.ce.push(ce);
                m.clk.push(clk);
            }
        }
        cas[2 * s] = (false, true);
        cas[2 * s + 1] = (false, false);
        if let Some(nets) = ctl3[c] {
            resets[s].push(nets[2]);
            for (p, n) in ["CE", "CLK", "RESET"].iter().zip(nets) {
                d.connect(c, &format!("{p}00"), Dir::In, n);
                d.connect(c, &format!("{p}01"), Dir::In, n);
                d.cells[c].attrs.insert(p.to_string(), json!(format!("{:032b}", 0)));
            }
        }
        let (x, y) = sites[s];
        d.cells[c].bel = Some((x, y, "MULT36X36".into()));
        out.push((c, x, y));
    }
    // 鎖（CASO → CASI）でつないだセルは、続いたマクロに先頭から順に置く。鎖の中は専用の配線で、配線はしない
    let in_chain: std::collections::HashSet<CellId> = chain_next.iter().flat_map(|(a, b)| [*a, *b]).collect();
    let has_prev: std::collections::HashSet<CellId> = chain_next.values().copied().collect();
    let mut heads: Vec<CellId> = chain_next.keys().copied().filter(|c| !has_prev.contains(c)).collect();
    heads.sort();
    for head in heads {
        let mut members = vec![head];
        while let Some(&n) = chain_next.get(members.last().unwrap()) {
            members.push(n);
        }
        let k = members.len();
        let mut done = None;
        for start in 0..(sites.len() * 2).saturating_sub(k - 1) {
            if (1..k).any(|j| prev(start + j) != Some(start + j - 1)) {
                continue;
            }
            if cas_role(d, head).1 && prev(start).is_some_and(|p| cas[p].0) {
                continue;
            }
            if cas_role(d, members[k - 1]).0 && next(start + k - 1).is_some_and(|n| cas[n].1) {
                continue;
            }
            let save = (macs.clone(), resets.clone());
            let mut res = Vec::new();
            for (j, &c) in members.iter().enumerate() {
                let (s, mac) = ((start + j) / 2, (start + j) % 2);
                let m = &mut macs[s][mac];
                if m.big.is_some() || m.slot.iter().any(|x| x.is_some()) {
                    break;
                }
                let key: Key = (ctl(d, c), ctl3[c]);
                let idx = match key.1 {
                    None => None,
                    Some([ce, clk, r]) => match (fits(&m.ce, ce), fits(&m.clk, clk), fits(&resets[s], r)) {
                        (Some(a), Some(b), Some(x)) => {
                            if a == m.ce.len() {
                                m.ce.push(ce);
                            }
                            if b == m.clk.len() {
                                m.clk.push(clk);
                            }
                            if x == resets[s].len() {
                                resets[s].push(r);
                            }
                            Some([a, b, x])
                        }
                        _ => break,
                    },
                };
                m.big = Some(true);
                m.slot = [Some(key); 4];
                res.push((c, s, format!("{}{mac}", d.cells[c].typ), idx));
            }
            if res.len() != k {
                (macs, resets) = save;
                continue;
            }
            for (j, &c) in members.iter().enumerate() {
                cas[start + j] = cas_role(d, c);
            }
            done = Some(res);
            break;
        }
        let Some(res) = done else {
            bail!("DSP の鎖（{} 個）を置く続いたマクロがない（{}）", k, d.cells[head].name);
        };
        for (c, s, bel, idx) in res {
            if let (Some(idx), Some(nets)) = (idx, ctl3[c]) {
                for ((p, i), n) in ["CE", "CLK", "RESET"].iter().zip(idx).zip(nets) {
                    d.connect(c, &format!("{p}{i}"), Dir::In, n);
                    d.cells[c].attrs.insert(p.to_string(), json!(format!("{i:032b}")));
                }
            }
            let (x, y) = sites[s];
            d.cells[c].bel = Some((x, y, bel));
            out.push((c, x, y));
        }
    }
    let mut order: Vec<CellId> = cells.iter().copied().filter(|&c| !in_chain.contains(&c) && d.cells[c].typ != "MULT36X36").collect();
    // DSP を丸ごと使う MULT36X36、マクロを丸ごと使うもの、MULT18X18 の順
    order.sort_by_key(|&c| (d.cells[c].typ != "MULT36X36", !is_alu_dsp(&d.cells[c].typ), d.cells[c].typ != "MULT18X18", c));
    for c in order {
        let whole = is_alu_dsp(&d.cells[c].typ);
        let big = d.cells[c].typ == "MULT18X18" || whole;
        let key: Key = (ctl(d, c), ctl3[c]);
        let mut found = None;
        'outer: for (s, ms) in macs.iter_mut().enumerate() {
            let rst = &mut resets[s];
            for (mac, m) in ms.iter_mut().enumerate() {
                if m.big.is_some_and(|b| b != big) {
                    continue;
                }
                let idx = match key.1 {
                    None => None,
                    Some([ce, clk, r]) => match (fits(&m.ce, ce), fits(&m.clk, clk), fits(rst, r)) {
                        (Some(a), Some(b), Some(c)) => Some([a, b, c]),
                        _ => continue,
                    },
                };
                let take = |m: &mut Mac, rst: &mut Vec<NetId>| {
                    if let (Some([a, b, r]), Some([ce, clk, rn])) = (idx, key.1) {
                        if a == m.ce.len() {
                            m.ce.push(ce);
                        }
                        if b == m.clk.len() {
                            m.clk.push(clk);
                        }
                        if r == rst.len() {
                            rst.push(rn);
                        }
                    }
                };
                if whole {
                    let li = s * 2 + mac;
                    let (prod, cons) = cas_role(d, c);
                    let bad = (cons && prev(li).is_some_and(|p| cas[p].0)) || (prod && next(li).is_some_and(|n| cas[n].1));
                    if !bad && m.big.is_none() && m.slot.iter().all(|s| s.is_none()) {
                        cas[li] = (prod, cons);
                        m.big = Some(true);
                        m.slot = [Some(key); 4];
                        take(m, rst);
                        found = Some((s, format!("{}{mac}", d.cells[c].typ), idx));
                        break 'outer;
                    }
                } else if big {
                    for i in 0..2 {
                        if m.slot[2 * i].is_none() && m.slot[2 * i + 1].is_none() {
                            m.big = Some(true);
                            m.slot[2 * i] = Some(key);
                            m.slot[2 * i + 1] = Some(key);
                            take(m, rst);
                            let k = if d.cells[c].attrs.contains_key("PADD") { "PADD18" } else { "MULT18X18" };
                            found = Some((s, format!("{k}{mac}{i}"), idx));
                            break 'outer;
                        }
                    }
                } else {
                    for i in 0..4 {
                        let pair = m.slot[i ^ 1];
                        if m.slot[i].is_none() && pair.is_none_or(|k| k == key) {
                            m.big = Some(false);
                            m.slot[i] = Some(key);
                            take(m, rst);
                            let k = if d.cells[c].attrs.contains_key("PADD") { "PADD9" } else { "MULT9X9" };
                            found = Some((s, format!("{k}{mac}{i}"), idx));
                            break 'outer;
                        }
                    }
                }
            }
        }
        let Some((s, bel, idx)) = found else {
            bail!("DSP の乗算器が足りない（{} の置き場所がない）", d.cells[c].name);
        };
        if let (Some(idx), Some(nets)) = (idx, ctl3[c]) {
            for ((p, i), n) in ["CE", "CLK", "RESET"].iter().zip(idx).zip(nets) {
                d.connect(c, &format!("{p}{i}"), Dir::In, n);
                d.cells[c].attrs.insert(p.to_string(), json!(format!("{i:032b}")));
            }
        }
        let (x, y) = sites[s];
        d.cells[c].bel = Some((x, y, bel));
        out.push((c, x, y));
    }
    let site_of = |x: usize, y: usize| sites.iter().position(|&s| s == (x, y)).unwrap();
    let mut locked = vec![false; sites.len()];
    for (a, b) in &chain_next {
        let site = |c: CellId| d.cells[c].bel.as_ref().map(|(x, y, _)| site_of(*x, *y)).unwrap();
        let (sa, sb) = (site(*a), site(*b));
        if sa != sb {
            locked[sa] = true;
            locked[sb] = true;
        }
    }
    let cells = out.iter().map(|&(c, x, y)| (c, site_of(x, y))).collect();
    Ok(DspPlan { sites: sites.clone(), cells, cas, locked, kind: Vec::new() })
}
