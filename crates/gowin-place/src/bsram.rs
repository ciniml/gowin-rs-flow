//! BSRAM のパッキング。nextpnr の `himbaechel/uarch/gowin/pack_bsram.cc`（pack_SP・pack_SDPB・pack_DPB・pack_ROM と
//! bsram_fix_outreg・bsram_fix_blksel）を移植したもの。チップごとの手当ては Apicula の `chip_flags` で切り替える
//! （GW1N-9C は HAS_SP32・NEED_BSRAM_OUTREG_FIX・NEED_BSRAM_DP_CE_FIX・NEED_BLKSEL_FIX）。
//!
//! 入力のセルは Gowin のプリミティブ（`SP`・`SPX9`・`SDPB`・`SDPX9B`・`DPB`・`DPX9B`・`pROM`・`pROMX9`）で、
//! 複数ビットのポートは `AD0`、`DO17` のように番号を付けた名前になっている（[`Design::from_json`]）。
//! 出力は nextpnr のパッキング後と同じ形（種別 `SP`・`SDP`・`DP`・`ROM`、属性 `BSRAM_SUBTYPE`、
//! データのポートは 36 ビットのバスの位置に付け替えたもの）。

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::Device;
use serde_json::{Value, json};

use crate::design::{CellId, Design, Dir, NetId};

pub fn is_bsram_prim(typ: &str) -> bool {
    matches!(typ, "SP" | "SPX9" | "SDPB" | "SDPX9B" | "DPB" | "DPX9B" | "pROM" | "pROMX9")
}

/// パラメータの整数値（JSON の数、または 2 進の文字列）。
fn param_int(d: &Design, c: CellId, name: &str) -> Result<Option<i64>> {
    match d.cells[c].params.get(name) {
        None => Ok(None),
        Some(Value::Number(n)) => Ok(n.as_i64()),
        Some(Value::String(s)) => {
            let s = s.trim_end();
            i64::from_str_radix(s, 2).map(Some).map_err(|_| anyhow!("{} の {name} が 2 進数でない: {s}", d.cells[c].name))
        }
        Some(v) => bail!("{} の {name} の形式が不明: {v}", d.cells[c].name),
    }
}

fn int_or(d: &Design, c: CellId, name: &str, default: i64) -> Result<i64> {
    Ok(param_int(d, c, name)?.unwrap_or(default))
}

fn set_int(d: &mut Design, c: CellId, name: &str, v: i64) {
    d.cells[c].params.insert(name.into(), json!(v));
}

fn port_dir(d: &Design, c: CellId, name: &str) -> Option<Dir> {
    d.cells[c].ports.iter().find(|p| p.name == name).map(|p| p.dir)
}

fn disconnect(d: &mut Design, c: CellId, name: &str) {
    d.cells[c].ports.retain(|p| p.name != name);
}

/// `from` のポートを `to` に付け替える（`from` はなくなる）。
fn rename(d: &mut Design, c: CellId, from: &str, to: &str) {
    if let Some(p) = d.cells[c].ports.iter_mut().find(|p| p.name == from) {
        p.name = to.to_string();
    }
}

/// `from` と同じネットを `to` にもつなぐ。
fn copy_port(d: &mut Design, c: CellId, from: &str, to: &str) {
    if let Some(n) = d.cells[c].port(from) {
        let dir = port_dir(d, c, from).unwrap_or(Dir::In);
        d.connect(c, to, dir, n);
    }
}

/// データのバスを 36 ビットの位置に付け替える（`bsram_rename_ports`）。8 ビット単位の幅（16、32）では
/// 9 ビットごとのパリティの位置を飛ばす。`offset` は 18（ポート B の側）か 0。
fn rename_data(d: &mut Design, c: CellId, bit_width: i64, from: &str, to: &str, offset: usize) {
    let num = if matches!(bit_width, 9 | 18 | 36) { 36 } else { 32 };
    let mut moves = Vec::new();
    let mut j = offset;
    for i in 0..num {
        if i != 0 && i % 8 == 0 && matches!(bit_width, 16 | 32) {
            j += 1;
        }
        let dst = if offset != 0 { j % 36 } else { j };
        moves.push((format!("{from}{i}"), format!("{to}{dst}")));
        j += 1;
    }
    // 名前が重なるので、一度すべて外してからつなぎ直す
    let mut taken = Vec::new();
    for (f, t) in &moves {
        if let Some(pos) = d.cells[c].ports.iter().position(|p| &p.name == f) {
            let mut p = d.cells[c].ports.remove(pos);
            p.name = t.clone();
            taken.push(p);
        }
    }
    d.cells[c].ports.extend(taken);
}

/// nextpnr の `create_aux_name` と同じ名前（番号 0 は付けない）。
fn aux_name(main: &str, idx: i64, suffix: &str) -> String {
    if idx == 0 { format!("{main}{suffix}") } else { format!("{main}{suffix}{idx}") }
}

fn is_const(d: &Design, n: NetId) -> bool {
    n == d.vcc || n == d.gnd
}

struct Ctx<'a> {
    flags: &'a [String],
    users: Vec<Vec<(CellId, String)>>,
}

impl Ctx<'_> {
    fn has(&self, f: &str) -> bool {
        self.flags.iter().any(|x| x == f)
    }
}

/// 一部のチップは 32/36 ビット以外の幅で BSRAM の出力レジスタ（READ_MODE = 1）が使えないので、
/// 外に FF を置き、BSRAM はバイパス（READ_MODE = 0）で使う（`bsram_fix_outreg`）。
#[allow(clippy::too_many_arguments)]
fn fix_outreg(
    d: &mut Design,
    cx: &Ctx,
    c: CellId,
    bit_width: i64,
    ce_pin: &str,
    oce_pin: &str,
    clk_pin: &str,
    reset_pin: &str,
    do_pin: &str,
    read_mode: &str,
) -> Result<()> {
    if int_or(d, c, read_mode, 0)? == 0 {
        return Ok(());
    }
    let (Some(ce), Some(oce)) = (d.cells[c].port(ce_pin), d.cells[c].port(oce_pin)) else { return Ok(()) };
    if ce == d.gnd || oce == d.gnd {
        return Ok(());
    }
    set_int(d, c, read_mode, 0);
    d.connect(c, oce_pin, Dir::In, ce);
    let reset = d.cells[c].port(reset_pin);
    let sync = d.cells[c].params.get("RESET_MODE").and_then(|v| v.as_str()).is_none_or(|s| s.trim_end() == "SYNC");
    let (dff_type, reset_port) = if sync { ("DFFRE", "RESET") } else { ("DFFCE", "CLEAR") };
    let clk = d.cells[c].port(clk_pin);
    let name = d.cells[c].name.clone();
    for i in 0..bit_width {
        let pname = format!("{do_pin}{i}");
        let Some(q) = d.cells[c].port(&pname) else { continue };
        if cx.users[q].is_empty() {
            disconnect(d, c, &pname);
            continue;
        }
        let ff = d.add_cell(&aux_name(&name, i, "_cache_dff$"), dff_type);
        d.connect(ff, "CE", Dir::In, oce);
        d.connect(ff, reset_port, Dir::In, reset.unwrap_or(d.gnd));
        if let Some(clk) = clk {
            d.connect(ff, "CLK", Dir::In, clk);
        }
        d.connect(ff, "Q", Dir::Out, q);
        let dn = d.add_net(&format!("{}_D", aux_name(&name, i, "_cache_dff$")));
        d.connect(c, &pname, Dir::Out, dn);
        d.connect(ff, "D", Dir::In, dn);
    }
    Ok(())
}

/// BLKSEL を動的に使うと誤動作するチップでは、BLKSEL を定数にして、選択は CE を LUT で作る（`bsram_fix_blksel`）。
fn fix_blksel(d: &mut Design, c: CellId) -> Result<()> {
    let Some(ce) = d.cells[c].port("CE") else { return Ok(()) };
    if ce == d.gnd {
        return Ok(());
    }
    let sel = int_or(d, c, "BLK_SEL", 0)?;
    let dynamic: Vec<(String, NetId, bool)> = (0..3)
        .filter_map(|i| {
            let p = format!("BLKSEL{i}");
            let n = d.cells[c].port(&p)?;
            (!is_const(d, n)).then_some((p, n, (sel >> i) & 1 == 1))
        })
        .collect();
    if dynamic.is_empty() {
        return Ok(());
    }
    let name = d.cells[c].name.clone();
    let lut = d.add_cell(&aux_name(&name, 0, "_blksel_lut$"), "LUT4");
    let out = d.add_net(&aux_name(&name, 0, "_blksel_lut$"));
    d.connect(lut, "I3", Dir::In, ce);
    d.connect(lut, "F", Dir::Out, out);
    d.connect(c, "CE", Dir::In, out);
    // CE = 0 なら 0、CE = 1 ならデコーダの結果
    let mut init: u32 = 0x100;
    for (idx, (p, n, bit)) in dynamic.iter().enumerate() {
        d.connect(lut, &format!("I{idx}"), Dir::In, *n);
        if *bit {
            init <<= 1 << idx;
            d.connect(c, p, Dir::In, d.vcc);
        } else {
            d.connect(c, p, Dir::In, d.gnd);
        }
    }
    d.cells[lut].params.insert("INIT".into(), json!(format!("{:016b}", init & 0xffff)));
    Ok(())
}

fn subtype(d: &mut Design, c: CellId, x9: bool) {
    d.cells[c].attrs.insert("BSRAM_SUBTYPE".into(), json!(if x9 { "X9" } else { "" }));
}

fn pack_rom(d: &mut Design, c: CellId) -> Result<()> {
    let x9 = d.cells[c].typ == "pROMX9";
    // 32 ビットの 7（nextpnr の Property(7, 32)）
    d.cells[c].params.insert("BLK_SEL".into(), json!(format!("{:032b}", 7)));
    subtype(d, c, x9);
    let (vcc, gnd) = (d.vcc, d.gnd);
    for i in 0..3 {
        d.connect(c, &format!("BLKSEL{i}"), Dir::In, vcc);
        d.connect(c, &format!("BLKSELB{i}"), Dir::In, vcc);
    }
    d.connect(c, "WRE", Dir::In, gnd);
    d.connect(c, "WREB", Dir::In, gnd);
    let bw = int_or(d, c, "BIT_WIDTH", if x9 { 36 } else { 32 })?;
    set_int(d, c, "BIT_WIDTH", bw);
    if bw == 32 || bw == 36 {
        for (a, b) in [("CLK", "CLKB"), ("CE", "CEB"), ("OCE", "OCEB"), ("RESET", "RESETB")] {
            copy_port(d, c, a, b);
        }
        for i in 0..14 {
            rename(d, c, &format!("AD{i}"), &format!("ADA{i}"));
            copy_port(d, c, &format!("ADA{i}"), &format!("ADB{i}"));
        }
        rename_data(d, c, bw, "DO", "DO", 0);
    } else {
        for (a, b) in [("CLK", "CLKB"), ("OCE", "OCEB"), ("CE", "CEB"), ("RESET", "RESETB")] {
            rename(d, c, a, b);
        }
        d.connect(c, "CEA", Dir::In, gnd);
        for i in 0..14 {
            rename(d, c, &format!("AD{i}"), &format!("ADB{i}"));
        }
        rename_data(d, c, bw, "DO", "DO", 18);
    }
    d.cells[c].typ = "ROM".into();
    Ok(())
}

fn pack_sdpb(d: &mut Design, cx: &Ctx, c: CellId) -> Result<Option<CellId>> {
    let x9 = d.cells[c].typ == "SDPX9B";
    subtype(d, c, x9);
    let dbw = if x9 { 36 } else { 32 };
    for (p, v) in [("BIT_WIDTH_0", dbw), ("BIT_WIDTH_1", dbw), ("READ_MODE", 0)] {
        let x = int_or(d, c, p, v)?;
        set_int(d, c, p, x);
    }
    d.cells[c].params.entry("RESET_MODE").or_insert(json!("SYNC"));
    let mut aux = None;
    let bw0 = int_or(d, c, "BIT_WIDTH_0", dbw)?;
    if (bw0 == 32 || bw0 == 36) && cx.has("NEED_SDP_FIX") {
        if int_or(d, c, "BIT_WIDTH_1", dbw)? != bw0 {
            bail!("ポート A と B の幅が違う SDP を 2 個に分ける手当ては未対応");
        }
        aux = Some(divide_sdp(d, c)?);
    }
    let bw = int_or(d, c, "BIT_WIDTH_1", dbw)?;
    if bw < 16 && cx.has("NEED_BSRAM_OUTREG_FIX") {
        let reset = if port_dir(d, c, "RESETB").is_some() { "RESETB" } else { "RESET" };
        fix_outreg(d, cx, c, bw, "CEB", "OCE", "CLKB", reset, "DO", "READ_MODE")?;
    }
    copy_port(d, c, "OCE", "OCEB");
    if cx.has("NEED_BSRAM_RESET_FIX") {
        rename(d, c, "RESET", "RESETB");
    }
    d.connect(c, "WREA", Dir::In, d.vcc);
    if bw == 32 || bw == 36 {
        d.connect(c, "WREB", Dir::In, d.vcc);
        rename_data(d, c, bw, "DO", "DO", 0);
    } else {
        d.connect(c, "WREB", Dir::In, d.gnd);
        rename_data(d, c, bw, "DO", "DO", 18);
    }
    rename_data(d, c, bw, "DI", "DI", 0);
    d.cells[c].typ = "SDP".into();
    Ok(aux)
}

/// 別のセルのポートに同じネットをつなぐ（`copyPortTo`）。元のポートがなければ何もしない。
fn copy_to(d: &mut Design, c: CellId, from: &str, to_cell: CellId, to: &str) {
    if let Some(n) = d.cells[c].port(from) {
        let dir = port_dir(d, c, from).unwrap_or(Dir::In);
        d.connect(to_cell, to, dir, n);
    }
}

/// 別のセルのポートへ付け替える（`movePortTo`）。元のポートはなくなる。
fn move_to(d: &mut Design, c: CellId, from: &str, to_cell: CellId, to: &str) {
    copy_to(d, c, from, to_cell, to);
    disconnect(d, c, from);
}

/// 32/36 ビットの SDP が正しく動かないチップ（GW5A。chip_flags の NEED_SDP_FIX）では、16/18 ビットの SDP 2 個に分ける
/// （`divide_sdp`）。上位の半分を新しいセル `<名前>_AUX` に移し、アドレスの 4 ビット目で 2 つを分ける。新しいセルは
/// まだパッキングしていない元の形（SDPB・SDPX9B）なので、呼び出し側でパッキングする。
fn divide_sdp(d: &mut Design, c: CellId) -> Result<CellId> {
    let bw = int_or(d, c, "BIT_WIDTH_0", 32)?;
    let name = format!("{}_AUX", d.cells[c].name);
    let s = d.add_cell(&name, if bw == 32 { "SDPB" } else { "SDPX9B" });
    let nb = bw / 2;
    set_int(d, c, "BIT_WIDTH_0", nb);
    set_int(d, c, "BIT_WIDTH_1", nb);
    d.cells[s].params = d.cells[c].params.clone();
    d.cells[s].attrs.insert("AUX".into(), json!(1));
    for i in 0..3 {
        copy_to(d, c, &format!("BLKSELA{i}"), s, &format!("BLKSELA{i}"));
        copy_to(d, c, &format!("BLKSELB{i}"), s, &format!("BLKSELB{i}"));
    }
    // 合成の SDPB は RESET でなく RESETA・RESETB を持つことがある（なければ上位の半分の出力のリセットがつながらず、読むと 0）
    for p in ["CEA", "CEB", "CLKA", "CLKB", "OCE", "RESET", "RESETA", "RESETB"] {
        copy_to(d, c, p, s, p);
    }
    let (vcc, gnd) = (d.vcc, d.gnd);
    // ポート A: バイトイネーブルの上の 2 本は新しいセルへ
    move_to(d, c, "ADA2", s, "ADA0");
    move_to(d, c, "ADA3", s, "ADA1");
    for cell in [c, s] {
        d.connect(cell, "ADA2", Dir::In, gnd);
        d.connect(cell, "ADA3", Dir::In, gnd);
    }
    d.connect(c, "ADA4", Dir::In, gnd);
    d.connect(s, "ADA4", Dir::In, vcc);
    for i in 5..14 {
        copy_to(d, c, &format!("ADA{i}"), s, &format!("ADA{i}"));
    }
    // ポート B
    for i in 0..4 {
        d.connect(c, &format!("ADB{i}"), Dir::In, gnd);
        d.connect(s, &format!("ADB{i}"), Dir::In, gnd);
    }
    d.connect(c, "ADB4", Dir::In, gnd);
    d.connect(s, "ADB4", Dir::In, vcc);
    for i in 5..14 {
        copy_to(d, c, &format!("ADB{i}"), s, &format!("ADB{i}"));
    }
    for i in 0..nb {
        move_to(d, c, &format!("DI{}", nb + i), s, &format!("DI{i}"));
        move_to(d, c, &format!("DO{}", nb + i), s, &format!("DO{i}"));
    }
    Ok(s)
}

fn pack_dpb(d: &mut Design, cx: &Ctx, c: CellId) -> Result<()> {
    let x9 = d.cells[c].typ == "DPX9B";
    subtype(d, c, x9);
    let dbw = if x9 { 18 } else { 16 };
    for (p, v) in [("BIT_WIDTH_0", dbw), ("READ_MODE0", 0), ("READ_MODE1", 0), ("BIT_WIDTH_1", dbw)] {
        let x = int_or(d, c, p, v)?;
        set_int(d, c, p, x);
    }
    d.cells[c].params.entry("RESET_MODE").or_insert(json!("SYNC"));
    for (port, wp, rm, n) in [("A", "BIT_WIDTH_0", "READ_MODE0", 0), ("B", "BIT_WIDTH_1", "READ_MODE1", 1)] {
        let _ = n;
        let bw = int_or(d, c, wp, dbw)?;
        rename_data(d, c, bw, &format!("DI{port}"), &format!("DI{port}"), 0);
        if bw < 16 && cx.has("NEED_BSRAM_OUTREG_FIX") {
            fix_outreg(
                d,
                cx,
                c,
                bw,
                &format!("CE{port}"),
                &format!("OCE{port}"),
                &format!("CLK{port}"),
                &format!("RESET{port}"),
                &format!("DO{port}"),
                rm,
            )?;
        }
        rename_data(d, c, bw, &format!("DO{port}"), &format!("DO{port}"), 0);
        // バイパスでは OCE は CE に従う
        if cx.has("NEED_BSRAM_DP_CE_FIX") && bw <= 9 {
            disconnect(d, c, &format!("OCE{port}"));
            copy_port(d, c, &format!("CE{port}"), &format!("OCE{port}"));
        }
    }
    d.cells[c].typ = "DP".into();
    Ok(())
}

fn pack_sp(d: &mut Design, cx: &Ctx, c: CellId) -> Result<()> {
    let x9 = d.cells[c].typ == "SPX9";
    subtype(d, c, x9);
    let dbw = if x9 { 36 } else { 32 };
    for (p, v) in [("BIT_WIDTH", dbw), ("BLK_SEL", 0), ("READ_MODE", 0), ("WRITE_MODE", 0)] {
        let x = int_or(d, c, p, v)?;
        set_int(d, c, p, x);
    }
    d.cells[c].params.entry("RESET_MODE").or_insert(json!("SYNC"));
    let bw = int_or(d, c, "BIT_WIDTH", dbw)?;
    if cx.has("NEED_SP_FIX") {
        bail!("SP の WRE・CE の手当て（NEED_SP_FIX）は未対応");
    }
    if cx.has("NEED_BLKSEL_FIX") {
        fix_blksel(d, c)?;
    }
    if bw < 16 && cx.has("NEED_BSRAM_OUTREG_FIX") {
        fix_outreg(d, cx, c, bw, "CE", "OCE", "CLK", "RESET", "DO", "READ_MODE")?;
    }
    if (bw == 32 || bw == 36) && !cx.has("HAS_SP32") {
        bail!("32/36 ビットの SP を 2 個に分ける手当ては未対応");
    }
    let wide = bw == 32 || bw == 36;
    for i in 0..3 {
        if wide {
            copy_port(d, c, &format!("BLKSEL{i}"), &format!("BLKSELB{i}"));
        }
    }
    let gnd = d.gnd;
    if wide {
        // 32/36 ビットはポート A と B に分けるので、バイトイネーブル（AD0〜3）も分ける
        for i in 2..4 {
            rename(d, c, &format!("AD{i}"), &format!("ADB{}", i - 2));
            d.connect(c, &format!("AD{i}"), Dir::In, gnd);
            d.connect(c, &format!("ADB{i}"), Dir::In, gnd);
        }
        for i in 4..14 {
            copy_port(d, c, &format!("AD{i}"), &format!("ADB{i}"));
        }
        for (a, b) in [("CLK", "CLKB"), ("OCE", "OCEB"), ("CE", "CEB"), ("RESET", "RESETB"), ("WRE", "WREB")] {
            copy_port(d, c, a, b);
        }
        d.connect(c, "AD4", Dir::In, gnd);
        d.connect(c, "ADB4", Dir::In, d.vcc);
    }
    rename_data(d, c, bw, "DI", "DI", 0);
    rename_data(d, c, bw, "DO", "DO", 0);
    d.cells[c].typ = "SP".into();
    Ok(())
}

/// BSRAM を nextpnr のパッキング後の形にし、空いている BSRAM の BEL に順に置く。置いたセルを返す。
/// 配置の領域（.cst の GRP_LOC）に名前の合う BSRAM は、先にその領域の中の場所に置く。ほかの BSRAM は exclusive の
/// 領域の中に置かない（BSRAM は焼きなましで動かさないので、ここで決まる）。
/// BSRAM のサイトと最初の配置（配置で中身を入れ替える。[`crate::dsp::DspPlan::add_bsram`]）。
#[derive(Clone, Debug, Default)]
pub struct BsramPlan {
    pub sites: Vec<(usize, usize)>,
    /// (セル, サイトの番号)。
    pub cells: Vec<(CellId, usize)>,
    /// 動かさない（入れ替えない）サイト: 配置の領域を指定したセルのサイトと、exclusive の領域の中の空きのサイト。
    pub locked: Vec<bool>,
}

pub fn pack(d: &mut Design, dev: &Device, regions: &[crate::cst::Region]) -> Result<BsramPlan> {
    let cells: Vec<CellId> = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && is_bsram_prim(&d.cells[c].typ)).collect();
    if cells.is_empty() {
        return Ok(BsramPlan::default());
    }
    let (_, users) = d.net_users();
    let cx = Ctx { flags: &dev.chip_flags, users };
    let mut cells = cells;
    // 分けてできたセル（nextpnr と同じく、元のセルをすべて済ませてからパッキングする。それ以上は分かれない）
    let mut aux = Vec::new();
    for &c in &cells {
        let r = match d.cells[c].typ.as_str() {
            "pROM" | "pROMX9" => pack_rom(d, c),
            "SDPB" | "SDPX9B" => pack_sdpb(d, &cx, c).map(|a| aux.extend(a)),
            "DPB" | "DPX9B" => pack_dpb(d, &cx, c),
            _ => pack_sp(d, &cx, c),
        };
        r.map_err(|e| e.context(format!("BSRAM {}", d.cells[c].name)))?;
    }
    for &c in &aux {
        pack_sdpb(d, &cx, c).map_err(|e| e.context(format!("BSRAM {}", d.cells[c].name)))?;
    }
    cells.extend(aux);
    let mut sites = Vec::new();
    for x in 0..dev.cols() {
        for y in 0..dev.rows() {
            let t = dev.ttyp(x, y);
            if dev.tile_types.get("B").is_some_and(|v| v.contains(&t)) && dev.tile(x, y).bels.contains_key("BSRAM") {
                sites.push((x, y));
            }
        }
    }
    // 切り分け用: GOWIN_BSRAM_SKIP=n で先頭の n 個の場所を使わない（場所による違いを実機で調べるため）
    if let Some(n) = std::env::var("GOWIN_BSRAM_SKIP").ok().and_then(|s| s.parse::<usize>().ok()) {
        sites.drain(..n.min(sites.len()));
    }
    if cells.len() > sites.len() {
        bail!("BSRAM が足りない（{} 個使うが {} 個しかない）", cells.len(), sites.len());
    }
    let region_of = |c: CellId| regions.iter().position(|r| r.matches(&d.cells[c].name));
    let mut used = vec![false; sites.len()];
    let mut at: Vec<Option<usize>> = vec![None; cells.len()];
    // 領域の BSRAM を先に（領域の中で順に）
    for (k, &c) in cells.iter().enumerate() {
        let Some(r) = region_of(c) else { continue };
        let Some(s) = (0..sites.len()).find(|&s| !used[s] && regions[r].contains(sites[s].0, sites[s].1)) else {
            bail!("BSRAM {} を配置の領域 {} に置ける場所がない", d.cells[c].name, regions[r].name);
        };
        used[s] = true;
        at[k] = Some(s);
    }
    let in_excl = |(x, y): (usize, usize)| regions.iter().any(|r| r.exclusive && r.contains(x, y));
    for (k, _) in cells.iter().enumerate() {
        if at[k].is_some() {
            continue;
        }
        let s = (0..sites.len()).find(|&s| !used[s] && !in_excl(sites[s])).ok_or_else(|| anyhow::anyhow!("BSRAM が足りない（exclusive の領域の外に {} 個置けない）", cells.len()))?;
        used[s] = true;
        at[k] = Some(s);
    }
    let mut locked: Vec<bool> = sites.iter().map(|&s| in_excl(s)).collect();
    for (k, &c) in cells.iter().enumerate() {
        if region_of(c).is_some() {
            locked[at[k].unwrap()] = true;
        }
    }
    let mut out = Vec::new();
    for (k, &c) in cells.iter().enumerate() {
        let s = at[k].unwrap();
        let (x, y) = sites[s];
        d.cells[c].bel = Some((x, y, "BSRAM".into()));
        out.push((c, s));
    }
    Ok(BsramPlan { sites, cells: out, locked })
}
