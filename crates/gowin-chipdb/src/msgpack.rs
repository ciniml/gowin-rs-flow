//! `<family>.msgpack.xz` を `Device` に読み込む。
//!
//! msgspec の符号化: dataclass はフィールド名をキーとするマップ、集合・タプルは配列、
//! タプルをキーとする辞書は配列キーのマップ、bytearray は bin。

use std::collections::{HashMap, HashSet};
use std::io::BufReader;
use std::path::Path;

use anyhow::{Context, Result, anyhow, bail};
use rmpv::Value;

use crate::{AloneTable, Bel, Coord, Device, FeatureTable, Clkdiv5a, Dcs, Jtag, PipTable, Plla, Tile};

pub fn load_device(path: &Path, family: &str) -> Result<Device> {
    let f = std::fs::File::open(path)?;
    let mut raw = Vec::new();
    lzma_rs::xz_decompress(&mut BufReader::new(f), &mut raw).map_err(|e| anyhow!("xz の展開に失敗: {e:?}"))?;
    let v = rmpv::decode::read_value(&mut raw.as_slice()).context("msgpack の解析に失敗")?;
    // 読み終わったら捨てずに残す（小さな値が大量にあり、片付けるだけで時間がかかる。1 回の起動で 1 度しか読まない）
    let v = std::mem::ManuallyDrop::new(v);
    let top = map(&v)?;

    let grid: Vec<Vec<u32>> = arr(get(top, "grid")?)?
        .iter()
        .map(|r| arr(r)?.iter().map(|x| Ok(int(x)? as u32)).collect::<Result<Vec<_>>>())
        .collect::<Result<_>>()?;

    let mut tiles = HashMap::new();
    for (k, t) in map(get(top, "tiles")?)? {
        tiles.insert(int(k)? as u32, tile(t).with_context(|| format!("tiles[{k}]"))?);
    }

    let mut pin_bank = HashMap::new();
    for (k, b) in map(get(top, "pin_bank")?)? {
        pin_bank.insert(str(k)?.to_string(), int(b)?);
    }

    let bytes_list = |key: &str| -> Result<Vec<Vec<u8>>> {
        arr(get(top, key)?)?
            .iter()
            .map(|b| match b {
                Value::Binary(x) => Ok(x.clone()),
                Value::Array(a) => a.iter().map(|y| Ok(int(y)? as u8)).collect(),
                _ => bail!("{key} の要素が bin でない"),
            })
            .collect()
    };
    let cmd_hdr = bytes_list("cmd_hdr")?;
    let cmd_ftr = bytes_list("cmd_ftr")?;

    let mut logicinfo = HashMap::new();
    for (name, t) in map(get(top, "logicinfo")?)? {
        let mut m = HashMap::new();
        for (k, code) in map(t)? {
            let k = arr(k)?;
            m.insert((int(&k[0])?, int(&k[1])?), int(code)?);
        }
        logicinfo.insert(str(name)?.to_string(), m);
    }

    let fuse_tables = |key: &str| -> Result<HashMap<u32, HashMap<String, FeatureTable>>> {
        let mut res = HashMap::new();
        for (ttyp, tabs) in map(get(top, key)?)? {
            let mut m = HashMap::new();
            for (name, t) in map(tabs)? {
                let mut rows = Vec::new();
                for (k, f) in map(t)? {
                    let k: Vec<i64> = arr(k)?.iter().map(int).collect::<Result<_>>()?;
                    rows.push((k, coords(f)?));
                }
                m.insert(str(name)?.to_string(), rows);
            }
            res.insert(int(ttyp)? as u32, m);
        }
        Ok(res)
    };
    let shortval = fuse_tables("shortval")?;
    let longval = fuse_tables("longval")?;
    let longfuses = fuse_tables("longfuses").unwrap_or_default();

    let mut const_fuses = HashMap::new();
    for (k, f) in map(get(top, "const")?)? {
        const_fuses.insert(int(k)? as u32, coords(f)?);
    }

    let mut hclk_pips = HashMap::new();
    for (k, p) in map(get(top, "hclk_pips")?)? {
        let k = arr(k)?;
        hclk_pips.insert((int(&k[0])? as u32, int(&k[1])? as u32), pips(p)?);
    }

    let io_cfg = map(get(top, "io_cfg")?)?.iter().map(|(k, _)| Ok(str(k)?.to_string())).collect::<Result<_>>()?;
    // 兼用ピンの機能（GCLKT_15・TDO・RDWR など）
    let mut io_cfg_fns = HashMap::new();
    for (k, v) in map(get(top, "io_cfg")?)? {
        let fns = match v {
            Value::Array(a) => a.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect(),
            Value::Map(m) => m.iter().filter_map(|(x, _)| x.as_str().map(|s| s.to_string())).collect(),
            _ => Vec::new(),
        };
        io_cfg_fns.insert(str(k)?.to_string(), fns);
    }

    let mut corner_tiles_io = HashMap::new();
    for (k, e) in map(get(top, "corner_tiles_io")?)? {
        let k = arr(k)?;
        corner_tiles_io.insert((int(&k[0])? as u32, int(&k[1])? as u32), str(e)?.to_string());
    }

    let mut nodes = Vec::new();
    for (name, hdr) in map(get(top, "nodes")?)? {
        let hdr = arr(hdr)?;
        let wires = arr(&hdr[1])?
            .iter()
            .map(|w| {
                let w = arr(w)?;
                Ok((int(&w[0])? as u32, int(&w[1])? as u32, str(&w[2])?.to_string()))
            })
            .collect::<Result<Vec<_>>>()?;
        nodes.push((str(name)?.to_string(), wires));
    }
    let mut tile_types = HashMap::new();
    for (k, v) in map(get(top, "tile_types")?)? {
        tile_types.insert(str(k)?.to_string(), arr(v)?.iter().map(|x| Ok(int(x)? as u32)).collect::<Result<Vec<_>>>()?);
    }
    let chip_flags = arr(get(top, "chip_flags")?)?.iter().map(|x| Ok(str(x)?.to_string())).collect::<Result<_>>()?;
    let mut wire_delay = HashMap::new();
    for (k, v) in map(get(top, "wire_delay")?)? {
        wire_delay.insert(str(k)?.to_string(), str(v)?.to_string());
    }
    let mut timing = HashMap::new();
    for (speed, groups) in map(get(top, "timing")?)? {
        let mut gm = HashMap::new();
        for (group, items) in map(groups)? {
            let Value::Map(items) = items else { continue };
            let mut im = HashMap::new();
            for (k, v) in items {
                let vals: Vec<f64> = match v {
                    Value::Array(a) => a.iter().filter_map(|x| x.as_f64()).collect(),
                    v => v.as_f64().into_iter().collect(),
                };
                im.insert(str(k)?.to_string(), vals);
            }
            gm.insert(str(group)?.to_string(), im);
        }
        timing.insert(str(speed)?.to_string(), gm);
    }
    let mut packages = HashMap::new();
    for (k, v) in map(get(top, "packages")?)? {
        let v = arr(v)?;
        packages.insert(str(k)?.to_string(), (str(&v[0])?.to_string(), str(&v[1])?.to_string(), str(&v[2])?.to_string()));
    }
    let mut pinout = HashMap::new();
    let mut pin_funcs = HashMap::new();
    for (variant, pkgs) in map(get(top, "pinout")?)? {
        let mut pm = HashMap::new();
        for (pkg, pins) in map(pkgs)? {
            let mut m = HashMap::new();
            for (pin, desc) in map(pins)? {
                let desc = arr(desc)?;
                m.insert(str(pin)?.to_string(), str(&desc[0])?.to_string());
                // 兼用の機能（`['SI', 'D2']` など）
                if let Some(Ok(fs)) = desc.get(1).map(arr) {
                    let fs: Vec<String> = fs.iter().filter_map(|f| str(f).ok().map(String::from)).collect();
                    if !fs.is_empty() {
                        pin_funcs.insert((str(variant)?.to_string(), str(pkg)?.to_string(), str(pin)?.to_string()), fs);
                    }
                }
            }
            pm.insert(str(pkg)?.to_string(), m);
        }
        pinout.insert(str(variant)?.to_string(), pm);
    }
    let mut segments = Vec::new();
    for (k, sv) in map(get(top, "segments")?)? {
        let k = arr(k)?;
        let sm = map(sv)?;
        let gi = |n: &str| -> Result<usize> { Ok(int(get(sm, n)?)? as usize) };
        segments.push(crate::Segment {
            x: int(&k[1])? as usize,
            idx: int(&k[2])? as usize,
            min_x: gi("min_x")?,
            min_y: gi("min_y")?,
            max_x: gi("max_x")?,
            max_y: gi("max_y")?,
            top_row: gi("top_row")?,
            bottom_row: gi("bottom_row")?,
            top_wire: str(get(sm, "top_wire")?)?.to_string(),
            bottom_wire: str(get(sm, "bottom_wire")?)?.to_string(),
        });
    }
    add_missing_segments(family, grid[0].len(), &mut segments);
    let mut gsr_wire = None;
    let mut jtag = None;
    let mut disabled_pll = Vec::new();
    let mut pll_slots = HashMap::new();
    let mut plla = Vec::new();
    let mut clkdiv5a = Vec::new();
    let mut dcs = Vec::new();
    let mut osc = None;
    for (k, f) in map(get(top, "extra_func")?)? {
        let k = arr(k)?;
        let Value::Map(fm) = f else { continue };
        if let Ok(Value::Map(d)) = get(fm, "disabled")
            && d.iter().any(|(n, _)| str(n).is_ok_and(|n| n == "PLL"))
        {
            disabled_pll.push((int(&k[0])? as u32, int(&k[1])? as u32));
        }
        if let Ok(Value::Map(cm)) = get(fm, "clkdiv")
            && let (Ok(h), Ok(Value::Map(bels))) = (get(cm, "hclk_idx"), get(cm, "bels"))
        {
            for (i, b) in bels {
                let Value::Map(b) = b else { continue };
                let mut pins = Vec::new();
                for dir in ["inputs", "outputs"] {
                    for (p, w) in map(get(b, dir)?)? {
                        pins.push((str(p)?.to_string(), str(w)?.to_string()));
                    }
                }
                pins.sort();
                clkdiv5a.push(Clkdiv5a { row: int(&k[0])? as u32, col: int(&k[1])? as u32, hclk: int(h)? as u8, idx: int(i)? as u8, pins });
            }
        }
        if let Ok(Value::Map(pm)) = get(fm, "pll")
            && let Ok(i) = get(pm, "slot_idx")
        {
            pll_slots.insert((int(&k[0])? as u32, int(&k[1])? as u32), int(i)? as u8);
            let ports = |name: &str| -> Result<Vec<(String, String)>> {
                let mut v = Vec::new();
                for (p, w) in map(get(pm, name)?)? {
                    v.push((str(p)?.to_string(), str(w)?.to_string()));
                }
                v.sort();
                Ok(v)
            };
            plla.push(Plla { row: int(&k[0])? as u32, col: int(&k[1])? as u32, inputs: ports("inputs")?, outputs: ports("outputs")?, aux: false });
        }
        if let Ok(Value::Map(dm)) = get(fm, "dcs") {
            for (i, b) in dm {
                let Value::Map(b) = b else { continue };
                let list = |k: &str| -> Result<Vec<String>> { arr(get(b, k)?)?.iter().map(|w| Ok(str(w)?.to_string())).collect() };
                dcs.push(Dcs {
                    row: int(&k[0])? as u32,
                    col: int(&k[1])? as u32,
                    idx: int(i)? as u8,
                    clkout: str(get(b, "clkout")?)?.to_string(),
                    clk: list("clk")?,
                    clksel: list("clksel")?,
                    selforce: str(get(b, "selforce")?)?.to_string(),
                });
            }
        }
        if let Ok(Value::Map(om)) = get(fm, "osc")
            && let Ok(t) = get(om, "type")
        {
            osc = Some((int(&k[0])? as u32, int(&k[1])? as u32, str(t)?.to_string()));
        }
        if let Ok(g) = get(fm, "gsr") {
            gsr_wire = Some(((int(&k[0])? as u32, int(&k[1])? as u32), str(get(map(g)?, "wire")?)?.to_string()));
        }
        if let Ok(j) = get(fm, "jtag") {
            let j = map(j)?;
            let (row, col) = (int(&k[0])? as u32, int(&k[1])? as u32);
            let ports = |name: &str| -> Result<Vec<(String, (u32, u32, String))>> {
                let mut v = Vec::new();
                for (p, w) in map(get(j, name)?)? {
                    let w = str(w)?;
                    if !w.starts_with("DUMMY") {
                        v.push((str(p)?.to_string(), (row, col, w.to_string())));
                    }
                }
                v.sort();
                Ok(v)
            };
            jtag = Some(Jtag { row, col, inputs: ports("inputs")?, outputs: ports("outputs")?, pads: Vec::new(), taps: Vec::new(), cfg: (row, col), pad_bits: Vec::new() });
        }
    }

    let mut io2hclk = HashMap::new();
    if let Ok(Value::Map(m)) = get(top, "io2hclk") {
        for (h, ios) in m {
            for rc in arr(ios)? {
                let rc = arr(rc)?;
                io2hclk.insert((int(&rc[0])? as u32, int(&rc[1])? as u32), int(h)? as u8);
            }
        }
    }

    let mut simplio_rows: Vec<usize> = match get(top, "simplio_rows") {
        Ok(v) => arr(v)?.iter().map(|x| Ok(int(x)? as usize)).collect::<Result<_>>()?,
        Err(_) => Vec::new(),
    };
    simplio_rows.sort();

    let mut dev = Device {
        family: family.to_string(),
        simplio_rows,
        grid,
        tiles,
        pin_bank,
        cmd_hdr,
        cmd_ftr,
        logicinfo,
        shortval,
        longval,
        longfuses,
        const_fuses,
        hclk_pips,
        io_cfg,
        io_cfg_fns,
        pll_slots,
        plla: {
            plla.sort_by_key(|p: &Plla| (p.row, p.col));
            plla
        },
        clkdiv5a: {
            clkdiv5a.sort_by_key(|c: &Clkdiv5a| (c.row, c.col, c.idx));
            clkdiv5a
        },
        clkdiv2_5a: Vec::new(),
        dcs: {
            dcs.sort_by_key(|c: &Dcs| (c.row, c.col, c.idx));
            dcs
        },
        osc,
        io2hclk,
        plla_names: HashMap::new(),
        corner_tiles_io,
        nodes,
        tile_types,
        chip_flags,
        wire_delay,
        timing,
        gsr_wire,
        jtag: jtag.or_else(|| builtin_jtag(family)),
        disabled_pll,
        segments,
        packages,
        pinout,
        pin_funcs,
        row_offset: Vec::new(),
        col_offset: Vec::new(),
        tile_origin: Vec::new(),
        bitmap_size: (0, 0),
        empty_cell_col: None,
        empty_cell_row: None,
        gtr: Vec::new(),
    };
    let mut ro = vec![0];
    for r in 0..dev.rows() {
        ro.push(ro[r] + dev.tile(0, r).height);
    }
    let mut co = vec![0];
    for c in 0..dev.cols() {
        co.push(co[c] + dev.tile(c, 0).width);
    }
    // 空き領域がなければ -1
    let nonneg = |k: &str| get(top, k).ok().and_then(|v| int(v).ok()).filter(|v| *v >= 0).map(|v| v as usize);
    let empty_col = nonneg("empty_cell_col");
    (dev.tile_origin, dev.bitmap_size) = tile_origins(&dev, &ro, &co, empty_col);
    dev.empty_cell_col = empty_col;
    dev.empty_cell_row = nonneg("empty_cell_row");
    dev.row_offset = ro;
    dev.col_offset = co;
    // GW5AT-60B: Apicula は DSP のタイルの種類（D5A）を空にしているが、タイルには DSP の BEL と portmap、
    // ヒューズの表（shortval の 5A_DSP）がある。MULT12X12 の BEL があるタイルの種類を D5A とする
    if family == "GW5AT-60B" && dev.tile_types.get("D5A").is_none_or(|v| v.is_empty()) {
        let mut d5a: Vec<u32> =
            dev.tiles.iter().filter(|(_, t)| t.bels.contains_key("MULT12X1200")).map(|(k, _)| *k).collect();
        d5a.sort();
        dev.tile_types.insert("D5A".to_string(), d5a);
    }
    // GW5AT-60B: Apicula の DB には HCLK と CLKDIV がない。本ツールの補助データ（data/gw5at60b_hclk.json）を足す
    if family == "GW5AT-60B" && dev.hclk_pips.is_empty() {
        crate::aux::merge_gw5at60b_hclk(&mut dev).context("GW5AT-60B の HCLK の補助データ")?;
    }
    if family == "GW5AT-60B" {
        crate::aux::add_gw5at60b_corner_iologic(&mut dev);
        crate::aux::merge_gw5at60b_pll(&mut dev).context("GW5AT-60B の PLL の補助データ")?;
    }
    if family == "GW5AT-60B" && dev.gtr.is_empty() {
        crate::aux::merge_gw5at60b_gtr(&mut dev).context("GW5AT-60B の SerDes の補助データ")?;
    }
    if family == "GW5AT-60B" && dev.jtag.is_none() {
        dev.jtag = Some(crate::aux::gw5at60b_jtag().context("GW5AT-60B の GW_JTAG の補助データ")?);
    }
    Ok(dev)
}

/// タイルごとの先頭のビット位置。すべてのタイルに幅と高さがあれば行・列の表どおり。幅・高さ 0 のタイルがあれば
/// Apicula の `GW5AT_60B.get_tilemap_func` と `tile_bitmap_holes` と同じ: 空き領域の列（empty_cell_col とその左）は幅 0・
/// 高さはその行の右端のタイル、それ以外の空きは 1 行目なら幅も高さも 0、ほかの行では幅は最下行のタイル・高さ 0。
fn tile_origins(dev: &Device, ro: &[usize], co: &[usize], empty_col: Option<usize>) -> (Vec<Vec<(usize, usize)>>, (usize, usize)) {
    let (rows, cols) = (dev.rows(), dev.cols());
    let holes = (0..rows).any(|y| (0..cols).any(|x| dev.tile(x, y).width == 0 || dev.tile(x, y).height == 0));
    if !holes {
        let org = (0..rows).map(|y| (0..cols).map(|x| (ro[y], co[x])).collect()).collect();
        return (org, (ro[rows], co[cols]));
    }
    let size = |x: usize, y: usize| -> (usize, usize) {
        let t = dev.tile(x, y);
        if t.width != 0 && t.height != 0 {
            (t.width, t.height)
        } else if empty_col.is_some_and(|e| x == e || x + 1 == e) {
            (0, dev.tile(cols - 1, y).height)
        } else if y == 0 {
            (0, 0)
        } else {
            (dev.tile(x, rows - 1).width, 0)
        }
    };
    let mut org = vec![vec![(0, 0); cols]; rows];
    let (mut y0, mut width) = (0, 0);
    for (y, row) in org.iter_mut().enumerate() {
        let (mut x0, mut h) = (0, 0);
        for (x, o) in row.iter_mut().enumerate() {
            *o = (y0, x0);
            let (w, hh) = size(x, y);
            x0 += w;
            h = hh;
        }
        width = width.max(x0);
        y0 += h;
    }
    (org, (y0, width))
}

fn tile(v: &Value) -> Result<Tile> {
    let m = map(v)?;
    let mut bels = HashMap::new();
    for (name, b) in map(get(m, "bels")?)? {
        bels.insert(str(name)?.to_string(), bel(b).with_context(|| format!("bel {name}"))?);
    }
    Ok(Tile {
        width: int(get(m, "width")?)? as usize,
        height: int(get(m, "height")?)? as usize,
        ttyp: int(get(m, "ttyp")?)? as u32,
        pips: pips(get(m, "pips")?)?,
        clock_pips: pips(get(m, "clock_pips")?)?,
        alonenode: alone(get(m, "alonenode")?)?,
        alonenode_6: alone(get(m, "alonenode_6")?)?,
        bels,
    })
}

fn bel(v: &Value) -> Result<Bel> {
    let m = map(v)?;
    let mut flags = HashMap::new();
    for (k, f) in map(get(m, "flags")?)? {
        flags.insert(int(k)?, coords(f)?);
    }
    let mut modes = HashMap::new();
    for (k, f) in map(get(m, "modes")?)? {
        let k = match k {
            Value::String(_) => str(k)?.to_string(),
            _ => int(k)?.to_string(),
        };
        modes.insert(k, coords(f)?);
    }
    let mut portmap = HashMap::new();
    for (k, p) in map(get(m, "portmap")?)? {
        let w = match p {
            Value::String(_) => str(p)?.to_string(),
            Value::Array(a) => match a.first() {
                Some(Value::String(_)) => str(&a[0])?.to_string(),
                Some(Value::Array(b)) if !b.is_empty() => str(&b[0])?.to_string(),
                _ => continue,
            },
            _ => continue,
        };
        portmap.insert(str(k)?.to_string(), w);
    }
    let flag = |k: &str| m.iter().find(|(n, _)| n.as_str() == Some(k)).and_then(|(_, v)| v.as_bool()).unwrap_or(false);
    // ヒューズを置くタイルのずれ（行, 列）。GW5A 系の IOB は A・B でヒューズのタイルが違う
    let fuse_cell_offset = match m.iter().find(|(n, _)| n.as_str() == Some("fuse_cell_offset")).map(|(_, v)| v) {
        Some(Value::Array(a)) if a.len() == 2 => Some((int(&a[0])?, int(&a[1])?)),
        _ => None,
    };
    Ok(Bel {
        flags,
        modes,
        portmap,
        is_diff: flag("is_diff"),
        is_true_lvds: flag("is_true_lvds"),
        is_diff_p: flag("is_diff_p"),
        fuse_cell_offset,
    })
}

fn pips(v: &Value) -> Result<PipTable> {
    let mut res = HashMap::new();
    for (dest, srcs) in map(v)? {
        let mut m = HashMap::new();
        for (src, f) in map(srcs)? {
            m.insert(str(src)?.to_string(), coords(f)?);
        }
        res.insert(str(dest)?.to_string(), m);
    }
    Ok(res)
}

fn alone(v: &Value) -> Result<AloneTable> {
    let mut res = HashMap::new();
    for (dest, lst) in map(v)? {
        let mut entries = Vec::new();
        for e in arr(lst)? {
            let e = arr(e)?;
            let srcs: HashSet<String> = arr(&e[0])?.iter().map(|s| Ok(str(s)?.to_string())).collect::<Result<_>>()?;
            entries.push((srcs, coords(&e[1])?));
        }
        res.insert(str(dest)?.to_string(), entries);
    }
    Ok(res)
}

fn map(v: &Value) -> Result<&[(Value, Value)]> {
    match v {
        Value::Map(m) => Ok(m),
        _ => bail!("マップでない: {}", short(v)),
    }
}

fn arr(v: &Value) -> Result<&[Value]> {
    match v {
        Value::Array(a) => Ok(a),
        _ => bail!("配列でない: {}", short(v)),
    }
}

fn get<'a>(m: &'a [(Value, Value)], key: &str) -> Result<&'a Value> {
    m.iter().find(|(k, _)| k.as_str() == Some(key)).map(|(_, v)| v).ok_or_else(|| anyhow!("キー {key} がない"))
}

fn int(v: &Value) -> Result<i64> {
    v.as_i64().ok_or_else(|| anyhow!("整数でない: {}", short(v)))
}

fn str(v: &Value) -> Result<&str> {
    v.as_str().ok_or_else(|| anyhow!("文字列でない: {}", short(v)))
}

fn coords(v: &Value) -> Result<Vec<Coord>> {
    arr(v)?
        .iter()
        .map(|c| {
            let c = arr(c)?;
            Ok((int(&c[0])? as u16, int(&c[1])? as u16))
        })
        .collect()
}

fn short(v: &Value) -> String {
    let s = v.to_string();
    if s.len() > 60 { format!("{}…", &s[..s.char_indices().nth(60).map_or(s.len(), |(i, _)| i)]) } else { s }
}

/// Apicula の DB に `GW_JTAG` がないデバイスの分（Gowin EDA の出力から調べた）。
/// ワイヤは Gowin EDA の DAT の `JtagIns`・`JtagOuts`（GW1NS-4 と同じ）、セルは R1C1。
fn builtin_jtag(family: &str) -> Option<Jtag> {
    if family != "GW1N-9C" {
        return None;
    }
    let s = |v: &[(&str, &str)]| v.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect();
    let w = |v: &[(&str, &str)]| v.iter().map(|(a, b)| (a.to_string(), (0, 0, b.to_string()))).collect();
    Some(Jtag {
        row: 0,
        col: 0,
        cfg: (0, 0),
        pad_bits: Vec::new(),
        taps: Vec::new(),
        inputs: w(&[("tdo_er1_i", "C1"), ("tdo_er2_i", "C2")]),
        outputs: w(&[
            ("enable_er1_o", "Q0"),
            ("enable_er2_o", "Q1"),
            ("run_test_idle_er1_o", "Q4"),
            ("run_test_idle_er2_o", "F0"),
            ("shift_dr_capture_dr_o", "Q7"),
            ("tck_o", "Q6"),
            ("tdi_o", "Q5"),
            ("test_logic_reset_o", "Q3"),
            ("update_dr_o", "Q2"),
        ]),
        pads: s(&[("TMS", "IOL11A"), ("TCK", "IOL11B"), ("TDI", "IOL12B"), ("TDO", "IOL13A")]),
    })
}

/// Apicula が消した分割長配線の区間を足す（GW2A-18 の下の帯、37〜54 行）。
///
/// Apicula の `create_segments` は、区間の両端の入口（ゲートのワイヤ）がわかっているものだけを残す。下の帯は、下の端（IO の行）の
/// 入口が IO ロジックの入力と同じワイヤなので消し、上の端（36 行の LT00・LT10）の入口は表にないので、IO の列の区間がすべて消える。
/// 公式ツールは、この区間を上の端から（`LT10 ← SS40 ← C6` など）駆動して、IO ロジックのリセットを配る（DDR3 の試験回路で確かめた）。
/// 区間の形は `create_segments` と同じ（4 列ごとに 1 本、番号は `tap_start[列 % 4]` と +4）。
fn add_missing_segments(family: &str, cols: usize, segments: &mut Vec<crate::Segment>) {
    if !matches!(family, "GW2A-18" | "GW2A-18C") {
        return;
    }
    let tap_start = [3usize, 2, 1, 0];
    let (min_y, max_y, top_row, bottom_row) = (37, 54, 36, 54);
    for x in 0..cols {
        let idx = tap_start[x % 4];
        let min_x = if x > 3 { x - 1 } else { 0 };
        let mut max_x = (x + 2).min(cols - 1);
        if cols - 1 - max_x == 1 {
            max_x = cols - 1;
        }
        for (i, top_wire, bottom_wire) in [(idx, "LT00", "LT02"), (idx + 4, "LT10", "LT13")] {
            if segments.iter().any(|s| s.x == x && s.idx == i && s.top_row == top_row) {
                continue;
            }
            segments.push(crate::Segment {
                x,
                idx: i,
                min_x,
                min_y,
                max_x,
                max_y,
                top_row,
                bottom_row,
                top_wire: top_wire.into(),
                bottom_wire: bottom_wire.into(),
            });
        }
    }
}
