//! BSRAM（ブロック RAM）のヒューズと初期値。Apicula の `gowin_pack.py` の `get_SP_fuses`・`get_SDP_fuses`・
//! `get_DP_fuses`・`get_ROM_fuses`・`get_bsram_init_map`（GW1N / GW2A 系）を移植したもの。
//! セルは nextpnr のパッキング後の形（種別 `SP`・`SDP`・`DP`・`ROM`、属性 `BSRAM_SUBTYPE`）。

use std::collections::HashSet;

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::ChipDb;

use crate::netlist::PlacedCell;

/// BSRAM は横に 3 タイルを占める。
pub fn tiles(x: usize, y: usize) -> [(usize, usize); 3] {
    [(x, y), (x + 1, y), (x + 2, y)]
}

pub fn is_bsram(typ: &str) -> bool {
    matches!(typ, "SP" | "SDP" | "DP" | "ROM")
}

fn is_x9(c: &PlacedCell) -> bool {
    c.attrs.get("BSRAM_SUBTYPE").is_some_and(|s| s == "X9")
}

/// 2 進の文字列のパラメータ（なければ `default`）。
fn bin(c: &PlacedCell, name: &str, default: i64) -> Result<i64> {
    match c.params.get(name) {
        Some(v) => i64::from_str_radix(v, 2).map_err(|_| anyhow!("{name} が 2 進数でない: {v}")),
        None => Ok(default),
    }
}

fn bitwidth(w: i64) -> Result<&'static str> {
    Ok(match w {
        1 => "1",
        2 => "2",
        4 => "4",
        8 | 9 => "9",
        16 | 18 => "16",
        32 | 36 => "X36",
        _ => bail!("BSRAM のビット幅 {w} は未対応"),
    })
}

struct Av<'a> {
    db: &'a ChipDb,
    av: HashSet<i64>,
}

impl Av<'_> {
    fn add(&mut self, attr: &str, val: &str) -> Result<()> {
        self.db.add_attr_val("BSRAM", "bsram", attr, val, &mut self.av)
    }
    /// バイトイネーブル（`<p>_BEHB`・`<p>_BELB`）を `ENABLE` / `DISABLE` にする。
    fn be(&mut self, p: &str, en: bool) -> Result<()> {
        let v = if en { "ENABLE" } else { "DISABLE" };
        self.add(&format!("{p}_BEHB"), v)?;
        self.add(&format!("{p}_BELB"), v)
    }
    /// `BLK_SEL` の 0 のビットの `CS<port>_<i>` を `SET` にする。
    fn blksel(&mut self, val: &str, ports: &[&str]) -> Result<()> {
        let b = val.as_bytes();
        for i in 0..3 {
            if b.len() > i && b[b.len() - 1 - i] == b'0' {
                for p in ports {
                    self.add(&format!("CS{p}_{i}"), "SET")?;
                }
            }
        }
        Ok(())
    }
}

/// セルの属性の組（`get_bsram_attrvals` と種別ごとの処理）。
pub fn attrvals(db: &ChipDb, c: &PlacedCell) -> Result<HashSet<i64>> {
    let mut a = Av { db, av: HashSet::new() };
    a.add("MODE", "ENABLE")?;
    // GW5A-25A の公式ツールは GSR=DISABLE の行を立てない（`GW5A_25A.get_bsram_attrvals`）
    if db.dev.family != "GW5A-25A" {
        a.add("GSR", "DISABLE")?;
    }
    if c.params.get("RESET_MODE").is_some_and(|v| v == "ASYNC") {
        a.add("OUTREG_ASYNC", "RESET")?;
    }
    let default_bw = if is_x9(c) { 36 } else { 32 };
    let k = |p: &str| c.const_ports.contains(p);
    let p = |n: &str| c.params.get(n).map(String::as_str);
    match c.typ.as_str() {
        "ROM" => {
            a.add("CEMUX_CEA", "INV")?;
            a.blksel(p("BLK_SEL").unwrap_or("111"), &["A", "B"])?;
            let w = bin(c, "BIT_WIDTH", default_bw)?;
            let bw = bitwidth(w)?;
            if w < 32 {
                a.add("ROMA_DATA_WIDTH", bw)?;
                a.add("ROMB_DATA_WIDTH", bw)?;
            } else {
                a.add("DBLWA", bw)?;
                a.add("DBLWB", bw)?;
            }
            if bin(c, "READ_MODE", 0)? == 1 {
                a.add("ROMA_REGMODE", "OUTREG")?;
                a.add("ROMB_REGMODE", "OUTREG")?;
            }
            a.be("ROMA", false)?;
            a.be("ROMB", false)?;
        }
        "SDP" => {
            a.blksel(p("BLK_SEL_0").unwrap_or("000"), &["A"])?;
            a.blksel(p("BLK_SEL_1").unwrap_or("000"), &["B"])?;
            let wb = bin(c, "BIT_WIDTH_1", default_bw)?;
            let w = bin(c, "BIT_WIDTH_0", default_bw)?;
            let bw = bitwidth(w)?;
            if w < 32 {
                a.add("SDPA_DATA_WIDTH", bw)?;
                if w == 16 || w == 18 {
                    let cbe = k("ADA0") && k("ADA1");
                    a.be("SDPA", cbe)?;
                    a.be("SDPB", cbe && matches!(wb, 16 | 18 | 32 | 36))?;
                } else {
                    a.be("SDPA", false)?;
                    a.be("SDPB", false)?;
                }
            } else {
                a.add("DBLWA", bw)?;
                let cbe = k("ADA0") && k("ADA1") && k("ADA2") && k("ADA3");
                a.be("SDPA", cbe)?;
                a.be("SDPB", cbe)?;
            }
            let bw = bitwidth(wb)?;
            if wb < 32 {
                a.add("SDPB_DATA_WIDTH", bw)?;
            } else {
                a.add("DBLWB", bw)?;
            }
            if bin(c, "READ_MODE", 0)? == 1 {
                a.add("SDPA_REGMODE", "OUTREG")?;
                a.add("SDPB_REGMODE", "OUTREG")?;
            }
        }
        "SP" => {
            a.blksel(p("BLK_SEL").unwrap_or("000"), &["A", "B"])?;
            let w = bin(c, "BIT_WIDTH", default_bw)?;
            let bw = bitwidth(w)?;
            if w < 32 {
                a.add("SPA_DATA_WIDTH", bw)?;
                a.add("SPB_DATA_WIDTH", bw)?;
                if w == 16 || w == 18 {
                    a.be("SPA", k("AD0") && k("AD1"))?;
                    a.be("SPB", false)?;
                } else {
                    a.be("SPA", false)?;
                    a.be("SPB", false)?;
                }
            } else {
                let cbe = k("AD0") && k("AD1") && k("AD2") && k("AD3");
                a.be("SPA", cbe)?;
                a.be("SPB", cbe)?;
            }
            if bin(c, "READ_MODE", 0)? == 1 {
                a.add("SPA_REGMODE", "OUTREG")?;
                a.add("SPB_REGMODE", "OUTREG")?;
            }
            match bin(c, "WRITE_MODE", 0)? {
                1 => {
                    a.add("SPA_MODE", "WT")?;
                    a.add("SPB_MODE", "WT")?;
                }
                2 => {
                    a.add("SPA_MODE", "RBW")?;
                    a.add("SPB_MODE", "RBW")?;
                }
                _ => {}
            }
        }
        "DP" => {
            a.blksel(p("BLK_SEL_0").unwrap_or("000"), &["A"])?;
            a.blksel(p("BLK_SEL_1").unwrap_or("000"), &["B"])?;
            for (port, wp, ad) in [("A", "BIT_WIDTH_0", "ADA"), ("B", "BIT_WIDTH_1", "ADB")] {
                let w = bin(c, wp, default_bw)?;
                if w >= 32 {
                    bail!("DP のポート {port} のビット幅 {w} は未対応");
                }
                a.add(&format!("DP{port}_DATA_WIDTH"), bitwidth(w)?)?;
                let cbe = (w == 16 || w == 18) && k(&format!("{ad}0")) && k(&format!("{ad}1"));
                a.be(&format!("DP{port}"), cbe)?;
            }
            for (port, n) in [("A", "0"), ("B", "1")] {
                if bin(c, &format!("READ_MODE{n}"), 0)? == 1 {
                    a.add(&format!("DP{port}_REGMODE"), "OUTREG")?;
                }
                match bin(c, &format!("WRITE_MODE{n}"), 0)? {
                    1 => a.add(&format!("DP{port}_MODE"), "WT")?,
                    2 => a.add(&format!("DP{port}_MODE"), "RBW")?,
                    _ => {}
                }
            }
        }
        t => bail!("BSRAM の種別 {t} は未対応"),
    }
    Ok(a.av)
}

pub fn has_init(c: &PlacedCell) -> bool {
    c.params.keys().any(|k| k.starts_with("INIT_RAM_"))
}

/// GW5A 系（`GW5A.get_bsram_init_map` と `bslib.write_gw5_bsram_init_map` の並べ替え）: 書き出す順の行。
/// 行はブロックごとに 256 本（ブロックは列が変わるたびに 1 つ進む）、各行は 72 × BSRAM の行数のビット。
/// `cells` は (x, y) の順。
pub fn init_map_gw5a(db: &ChipDb, cells: &[&PlacedCell]) -> Result<Vec<Vec<u8>>> {
    let dev = &db.dev;
    let w = 72 * dev.simplio_rows.len();
    let blocks = cells.windows(2).filter(|p| p[0].x != p[1].x).count() + usize::from(!cells.is_empty());
    let mut map = vec![vec![0u8; w]; 256 * blocks];
    let mut mo: Option<usize> = None;
    let mut last_x = None;
    for c in cells {
        if last_x != Some(c.x) {
            last_x = Some(c.x);
            mo = Some(mo.map_or(0, |m| m + 1));
        }
        let bi = dev
            .simplio_rows
            .iter()
            .position(|&r| r == c.y)
            .ok_or_else(|| anyhow!("BSRAM の行 {} が simplio_rows にない", c.y))?;
        let base = 256 * mo.unwrap();
        for_each_init_bit(db, c, |map_row, bit| {
            map[base + map_row][w - 72 * (bi + 1) + bit] = 1;
        })?;
    }
    Ok(map)
}

/// 初期値の 1 のビットごとに、(BSRAM の中の行, ビット位置) を渡す。
fn for_each_init_bit(db: &ChipDb, c: &PlacedCell, mut f: impl FnMut(usize, usize)) -> Result<()> {
    let li = db.dev.logicinfo.get("BSRAM_INIT").ok_or_else(|| anyhow!("logicinfo に BSRAM_INIT がない"))?;
    let mut rev = vec![None; li.len()];
    for (&(attr, _), &code) in li {
        if code >= 0 && (code as usize) < rev.len() {
            rev[code as usize] = Some(attr as usize - 1);
        }
    }
    let width = if is_x9(c) { 288 } else { 256 };
    let mut addr: i64 = -1;
    for row in 0..0x40 {
        let Some(data) = c.params.get(&format!("INIT_RAM_{row:02X}")) else {
            addr += 0x100;
            continue;
        };
        let data = data.as_bytes();
        let get = |ptr: usize| -> u8 { if ptr <= data.len() { data[data.len() - ptr] } else { b'0' } };
        let (mut bit_no, mut ptr) = (0usize, 1usize);
        while ptr <= width {
            let ch;
            if bit_no == 8 || bit_no == 17 {
                if width == 288 {
                    ch = get(ptr);
                    ptr += 1;
                } else {
                    ch = b'0';
                }
            } else {
                ch = get(ptr);
                ptr += 1;
                addr += 1;
            }
            if ch != b'0' {
                let line = bit_no * 4 + (addr >> 12) as usize;
                let bit = rev.get(line).copied().flatten().ok_or_else(|| anyhow!("BSRAM_INIT に {line} がない"))?;
                let quad = match addr & 0x30 {
                    0x30 => 0xc0,
                    0x20 => 0x40,
                    0x10 => 0x80,
                    _ => 0x00,
                };
                f(quad + ((addr >> 6) & 0x3f) as usize, bit);
            }
            bit_no = (bit_no + 1) % 18;
        }
    }
    Ok(())
}

/// 初期値の領域（行 = 256 × BSRAM の行数、列 = デバイスの幅）。`cells` は初期値を持つ BSRAM。
pub fn init_map(db: &ChipDb, cells: &[&PlacedCell]) -> Result<Vec<Vec<u8>>> {
    let dev = &db.dev;
    let mut map = vec![vec![0u8; dev.width()]; 256 * dev.simplio_rows.len()];
    for c in cells {
        let mut loc = vec![vec![0u8; 3 * 60]; 256];
        for_each_init_bit(db, c, |map_row, bit| loc[255 - map_row][bit] = 1)?;
        let bi = dev
            .simplio_rows
            .iter()
            .position(|&r| r == c.y)
            .ok_or_else(|| anyhow!("BSRAM の行 {} が simplio_rows にない", c.y))?;
        let (y0, x0) = (bi * 256, dev.col_offset[c.x]);
        for (r, row) in loc.iter().enumerate() {
            map[y0 + r][x0..x0 + row.len()].copy_from_slice(row);
        }
    }
    Ok(map)
}
