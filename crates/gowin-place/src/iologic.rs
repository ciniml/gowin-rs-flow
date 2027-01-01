//! 差動 IO の組、IO ロジック（OSER・IDES・ODDR・IDDR）と CLKDIV のパッキング（nextpnr の `pack_io.cc`・
//! `pack_iologic.cc`・`place_constrained_hclk_cells` にならう）。
//!
//! - 差動 IO: 合成で P・N の OBUF・IBUF の組にしてある（パラメータ DIFF_TYPE・DIFF・DIFF_ID）。N 側のピンの指定がなければ
//!   P 側と同じタイルの B 側にする。
//! - IO ロジック: 出力側は Q をパッドの OBUF の I だけにつなぐ、入力側は D をパッドの IBUF の O だけからつなぐ。その IO の
//!   隣の IO ロジック（`IOLOGIC{A,B}{O,I}`）に置き、Q・D のつながりは外す（IO タイルの中の専用の配線）。
//!   OSER8・OSER10・IDES8・IDES10 はもう片方のサイトに IOLOGIC_DUMMY（PCLK・RESET を写す）を置く。
//! - CLKDIV: FCLK の行き先の IO ロジックがあれば、そのすべての IO タイルに FCLK を出せる HCLK のセクション 0 に置き、
//!   IO ロジックに `IOLOGIC_FCLK`（使う HCLK_OUT）を付ける。
//!   - GW1N-9C: HCLK_OUT1・HCLK_OUT3 の出どころが HCLK のセクション 1。FCLK はセクション 1 を通る。
//!   - GW2A: 1 つの辺の HCLK が 2 つのセクションを持ち、セクション 0 が辺の片側（HCLK_OUT0 など）、セクション 1 が
//!     もう片側（HCLK_OUT1 など）に出す。辺の両側の IO ロジックは、同じ HCLK の別の HCLK_OUT を使う。

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use anyhow::{Result, anyhow, bail};
use gowin_chipdb::Device;
use serde_json::{Value, json};

use crate::design::{CellId, Design, Dir, NetId};
use crate::pack::Fixed;

/// パラメータの文字列（数は 10 進の文字列にする）。
pub fn param_str(c: &crate::design::Cell, k: &str) -> Option<String> {
    match c.params.get(k)? {
        Value::String(s) => Some(s.trim_end().to_string()),
        v => Some(v.to_string()),
    }
}

/// 差動の N 側の IO を P 側と組にして置く。
pub fn pair_diff_io(d: &mut Design, fixed: &mut Vec<Fixed>) -> Result<()> {
    let mut by_id: BTreeMap<String, (Option<CellId>, Option<CellId>)> = BTreeMap::new();
    for c in 0..d.cells.len() {
        if d.cells[c].dead || !matches!(d.cells[c].typ.as_str(), "IBUF" | "OBUF" | "IOBUF") {
            continue;
        }
        let (Some(id), Some(pn)) = (param_str(&d.cells[c], "DIFF_ID"), param_str(&d.cells[c], "DIFF")) else { continue };
        let e = by_id.entry(id).or_default();
        if pn == "P" { e.0 = Some(c) } else { e.1 = Some(c) }
    }
    for (_, (p, n)) in by_id {
        let (Some(p), Some(n)) = (p, n) else { bail!("差動 IO の P・N の組がそろわない") };
        let Some((x, y, pb)) = d.cells[p].bel.clone() else { bail!("{} のピンが決まっていない", d.cells[p].name) };
        if pb != "IOBA" {
            bail!("差動の P 側 {} は IO タイルの A 側のピンに置く（X{x}Y{y}/{pb}）", d.cells[p].name);
        }
        match &d.cells[n].bel {
            None => {
                d.cells[n].bel = Some((x, y, "IOBB".into()));
                fixed.push(Fixed { cell: n, x, y });
            }
            Some((nx, ny, nb)) if (*nx, *ny, nb.as_str()) == (x, y, "IOBB") => {}
            Some((nx, ny, nb)) => bail!("差動の N 側 {} は P 側と同じ IO タイルの B 側に置く（X{nx}Y{ny}/{nb}）", d.cells[n].name),
        }
        // IO 規格などの指定が N 側になければ P 側のものを使う
        if !d.cells[n].attrs.keys().any(|k| k == "IO_TYPE") {
            let a: Vec<(String, Value)> = d.cells[p].attrs.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
            for (k, v) in a {
                d.cells[n].attrs.entry(k).or_insert(v);
            }
        }
        for c in [p, n] {
            d.cells[c].params.remove("DIFF_ID");
        }
    }
    Ok(())
}

/// 擬似差動の IO 規格（SSTL・HSTL の差動）。普通の OBUF・IOBUF などに付けると、公式ツールは同じタイルの B 側を N 側にする。
pub fn is_pseudo_diff(io_type: &str) -> bool {
    let t = io_type.trim();
    (t.starts_with("SSTL") || t.starts_with("HSTL")) && (t.ends_with('D') || t.contains("D_"))
}

/// 擬似差動の規格（SSTL15D など）を付けた、差動でない IO のバッファに、N 側のセル（ポートなし。同じタイルの IOBB）を作る。
/// P 側・N 側にパラメータ DIFF（P・N）と PSEUDO_DIFF を付ける。ビットストリームでは、N 側も P 側と同じ規格・駆動で、
/// 反転した値を出す（DDR3 の CK・DQS の SSTL15D で、公式ツールのヒューズと比べた）。
pub fn pseudo_diff_io(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>) -> Result<()> {
    for c in 0..d.cells.len() {
        if d.cells[c].dead || !matches!(d.cells[c].typ.as_str(), "IBUF" | "OBUF" | "TBUF" | "IOBUF") || d.cells[c].params.contains_key("DIFF_TYPE") {
            continue;
        }
        let Some(t) = d.cells[c].attrs.get("IO_TYPE").and_then(|v| v.as_str()).map(|s| s.to_string()) else { continue };
        if !is_pseudo_diff(&t) {
            continue;
        }
        let name = d.cells[c].name.clone();
        let Some((x, y, b)) = d.cells[c].bel.clone() else { bail!("{name} のピンが決まっていない") };
        if b != "IOBA" {
            bail!("{name}（{t}）は差動の P 側なので、IO タイルの A 側のピンに置く（X{x}Y{y}/{b}）");
        }
        if !dev.tile(x, y).bels.get("IOBB").is_some_and(|bel| bel.is_diff) {
            bail!("{name}（{t}）: X{x}Y{y} は差動のピンでない");
        }
        if d.cells.iter().any(|o| !o.dead && o.bel == Some((x, y, "IOBB".into()))) {
            bail!("{name}（{t}）の N 側（X{x}Y{y}/IOBB）が、ほかの IO に使われている");
        }
        let typ = d.cells[c].typ.clone();
        let n = d.add_cell(&format!("{name}_n$"), &typ);
        for (cell, pn) in [(c, "P"), (n, "N")] {
            d.cells[cell].params.insert("DIFF".into(), json!(pn));
            d.cells[cell].params.insert("PSEUDO_DIFF".into(), json!(1));
        }
        // IO 規格などの属性は P 側と同じ
        let a: Vec<(String, Value)> = d.cells[c].attrs.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
        for (k, v) in a {
            d.cells[n].attrs.entry(k).or_insert(v);
        }
        d.cells[n].bel = Some((x, y, "IOBB".into()));
        fixed.push(Fixed { cell: n, x, y });
    }
    Ok(())
}

/// IO のタイルのサイトに IO ロジックがあるか（GW5AT-60B の J16・L6・M17 の IO には、Apicula の DB でピンがない）。
fn has_iologic(dev: &Device, x: usize, y: usize, site: &str) -> bool {
    dev.tile(x, y).bels.get(&format!("IOLOGIC{site}")).is_some_and(|b| !b.portmap.is_empty())
}

fn is_out(t: &str) -> bool {
    matches!(t, "OSER4" | "OSER8" | "OSER10" | "ODDR" | "ODDRC")
}
fn is_in(t: &str) -> bool {
    matches!(t, "IDES4" | "IDES8" | "IDES10" | "IDDR" | "IDDRC")
}

fn remove_port(d: &mut Design, c: CellId, port: &str) {
    d.cells[c].ports.retain(|p| p.name != port);
}

/// GW5A 系の IODELAY（`dl`）の動的な遅延（DYN_DLY_EN・DLYSTEP[7:0]・SDTAP）の、IO ロジックのピンとネット。静的なら空。
/// 公式ツール（GW5AT-60B）と同じく、動的なら DLYSTEP の 8 本と SDTAP を全部つなぎ（つながっていないものは 0）、
/// 静的なら何もつながない。VALUE は ADAPT_EN="FALSE" では公式ツールも配線しない。
fn gw5a_iodelay_dyn(d: &Design, dev: &Device, dl: CellId) -> Result<Vec<(&'static str, usize)>> {
    let name = &d.cells[dl].name;
    let p = |k: &str| param_str(&d.cells[dl], k).map(|v| v.trim_matches('"').to_string());
    if p("ADAPT_EN").is_some_and(|v| v == "TRUE") {
        bail!("{name}: IODELAY の ADAPT_EN=\"TRUE\" は未対応");
    }
    if !p("DYN_DLY_EN").is_some_and(|v| v == "TRUE") {
        return Ok(Vec::new());
    }
    if dev.family != "GW5AT-60B" {
        bail!("{name}: {} の IODELAY の動的な遅延（DYN_DLY_EN）は未対応（GW5AT-60B だけ）", dev.family);
    }
    // DLYSTEP[i] は読み込みで DLYSTEP{i} の名前になっている（BEL のピンと同じ）
    let mut v: Vec<(&'static str, usize)> = gowin_chipdb::arch::DLYSTEP_PINS
        .iter()
        .enumerate()
        .map(|(i, pin)| (*pin, d.cells[dl].port(&format!("DLYSTEP{i}")).unwrap_or(d.gnd)))
        .collect();
    v.push(("SDTAP", d.cells[dl].port("SDTAP").unwrap_or(d.gnd)));
    Ok(v)
}

/// [`gw5a_iodelay_dyn`] のピンを IO ロジックのセル `c` につなぐ。
fn connect_dyn(d: &mut Design, c: CellId, pins: &[(&'static str, usize)]) {
    if !pins.is_empty() {
        d.cells[c].params.insert("DYN_DLY_EN".into(), json!("TRUE"));
    }
    for (pin, n) in pins {
        d.connect(c, pin, Dir::In, *n);
    }
}

/// 出力の IODELAY（DO がパッドの出力のバッファの I だけにつながるもの）を、IO ロジックの中の遅延にする（nextpnr の
/// pack_iodelay と同じ）。DI を出力の IO ロジック（ODDR など）が駆動していればそのセルの遅延にし、そうでなければ
/// 中身のない IO ロジック `IOLOGICO_EMPTY`（OUTMODE=EMPTY）を同じ IO に置いて、DI のネットをバッファの I へ直接つなぐ。
/// GW1N・GW2A の遅延は C_STATIC_DLY の固定の値だけ（SDTAP・VALUE・SETN は定数のときだけ）。GW5A 系は DLYSTEP の動的な遅延も。
fn output_iodelay(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>, used: &mut HashSet<(usize, usize, String)>) -> Result<()> {
    let (drv, users) = d.net_users();
    for c in 0..d.cells.len() {
        if d.cells[c].dead || d.cells[c].typ != "IODELAY" {
            continue;
        }
        let name = d.cells[c].name.clone();
        let Some(n_do) = d.cells[c].port("DO") else { continue };
        let ob = match users[n_do].as_slice() {
            [(u, p)] if p == "I" && matches!(d.cells[*u].typ.as_str(), "OBUF" | "TBUF" | "IOBUF") && d.nets[n_do].top_port.is_none() => *u,
            _ => continue,
        };
        let n_di = d.cells[c].port("DI").ok_or_else(|| anyhow!("{name} の DI がつながっていない"))?;
        if d.cells[c].port("DF").is_some_and(|f| !users[f].is_empty()) {
            bail!("{name} の DF は未対応");
        }
        let gw5a = dev.family.starts_with("GW5A");
        let dyn_pins = if gw5a { gw5a_iodelay_dyn(d, dev, c)? } else { Vec::new() };
        for p in ["SDTAP", "VALUE", "SETN"] {
            if !gw5a && d.cells[c].port(p).is_some_and(|n| n != d.gnd && n != d.vcc) {
                bail!("{name}: 出力の IODELAY の動的な遅延（{p}）は未対応");
            }
        }
        let dly = d.cells[c].params.get("C_STATIC_DLY").cloned().unwrap_or(json!(0));
        // DI を出力の IO ロジックが駆動していれば、その遅延にする
        if let Some((u, q)) = &drv[n_di]
            && is_out(&d.cells[*u].typ)
            && users[n_di].len() == 1
        {
            let (u, q) = (*u, q.clone());
            remove_port(d, u, &q);
            d.connect(u, &q, Dir::Out, n_do);
            d.cells[u].params.insert("C_STATIC_DLY".into(), dly);
            d.cells[u].attrs.insert("IODELAY".into(), json!("OUT"));
            connect_dyn(d, u, &dyn_pins);
            d.cells[c].ports.clear();
            d.cells[c].dead = true;
            continue;
        }
        let (x, y, ib) = d.cells[ob].bel.clone().ok_or_else(|| anyhow!("{} のピンが決まっていない", d.cells[ob].name))?;
        let site = ib.strip_prefix("IOB").ok_or_else(|| anyhow!("{} が IOB に置かれていない", d.cells[ob].name))?.to_string();
        if !has_iologic(dev, x, y, &site) {
            bail!("{name}: X{x}Y{y}/IOB{site} のピンには IO ロジックがない");
        }
        let bel = format!("IOLOGIC{site}O");
        if !used.insert((x, y, bel.clone())) {
            bail!("X{x}Y{y}/{bel} を複数の IO ロジックが使う（{name}）");
        }
        remove_port(d, ob, "I");
        d.connect(ob, "I", Dir::In, n_di);
        d.cells[ob].params.insert("IOLOGIC_IOB".into(), json!(1));
        let e = &mut d.cells[c];
        e.ports.clear();
        e.typ = "IOLOGICO_EMPTY".into();
        e.params.clear();
        e.params.insert("OUTMODE".into(), json!("EMPTY"));
        e.params.insert("C_STATIC_DLY".into(), dly);
        e.attrs.insert("IODELAY".into(), json!("OUT"));
        e.bel = Some((x, y, bel));
        connect_dyn(d, c, &dyn_pins);
        fixed.push(Fixed { cell: c, x, y });
    }
    Ok(())
}

pub fn pack(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>) -> Result<()> {
    let mut used: HashSet<(usize, usize, String)> = HashSet::new();
    output_iodelay(d, dev, fixed, &mut used)?;
    let (drv, users) = d.net_users();
    for c in 0..d.cells.len() {
        let t = d.cells[c].typ.clone();
        if d.cells[c].dead || !(is_out(&t) || is_in(&t)) {
            continue;
        }
        let name = d.cells[c].name.clone();
        let out = is_out(&t);
        // パッドのバッファ
        let (iob, (x, y, ib)) = if out {
            let q = if t == "OSER10" { "Q" } else { "Q0" };
            let n = d.cells[c].port(q).ok_or_else(|| anyhow!("{name} の {q} がつながっていない"))?;
            let ob = match users[n].as_slice() {
                [(u, p)] if p == "I" && matches!(d.cells[*u].typ.as_str(), "OBUF" | "TBUF" | "IOBUF") && d.nets[n].top_port.is_none() => *u,
                _ => bail!("{name} の {q} はパッドの出力のバッファ（OBUF・TBUF・IOBUF か差動の出力バッファ）にだけつなぐ"),
            };
            // Q1（OSER4・OSER8 のトライステートの制御）は、同じバッファの OEN にだけつなぐ
            let q1 = d.cells[c].port("Q1").filter(|n1| !users[*n1].is_empty());
            let oen = d.cells[ob].port("OEN");
            match (q1, oen) {
                (Some(n1), Some(o)) if n1 == o && users[n1].len() == 1 => {
                    remove_port(d, ob, "OEN");
                    d.cells[c].params.insert("IOLOGIC_TX".into(), json!(1));
                    // ビットストリームで TRI_MUX=TMDDR（OEN を IO ロジックから取る）にする
                    d.cells[ob].params.insert("NET_OEN".into(), json!("IOLOGIC"));
                }
                (Some(_), _) => bail!("{name} の Q1（トライステートの制御）は、Q0 と同じバッファの OEN にだけつなぐ"),
                (None, Some(o)) if d.cells[ob].typ != "OBUF" && o != d.gnd => {
                    bail!("{name} の出力のバッファ {} の OEN は IO ロジックの Q1 から駆動する", d.cells[ob].name)
                }
                (None, Some(_)) => remove_port(d, ob, "OEN"),
                (None, None) => {}
            }
            remove_port(d, c, q);
            remove_port(d, c, "Q1");
            if d.cells[c].params.get("IOLOGIC_TX").is_none() {
                for p in ["TX", "TX0", "TX1", "TX2", "TX3"] {
                    remove_port(d, c, p);
                }
            }
            remove_port(d, ob, "I");
            (ob, d.cells[ob].bel.clone().ok_or_else(|| anyhow!("{} のピンが決まっていない", d.cells[ob].name))?)
        } else {
            let n = d.cells[c].port("D").ok_or_else(|| anyhow!("{name} の D がつながっていない"))?;
            // パッドの入力のバッファ（IBUF・IOBUF）から直接か、IODELAY を通して
            let pad_in = |n: usize| match &drv[n] {
                Some((u, p)) if p == "O" && matches!(d.cells[*u].typ.as_str(), "IBUF" | "IOBUF") && users[n].len() == 1 => Some(*u),
                _ => None,
            };
            let (ibf, dly) = match &drv[n] {
                Some((u, p)) if p == "DO" && d.cells[*u].typ == "IODELAY" && users[n].len() == 1 => {
                    let dl = *u;
                    let di = d.cells[dl].port("DI").ok_or_else(|| anyhow!("{} の DI がつながっていない", d.cells[dl].name))?;
                    let b = pad_in(di).ok_or_else(|| anyhow!("{} の DI はパッドの入力のバッファからだけつなぐ", d.cells[dl].name))?;
                    if d.cells[dl].port("DF").is_some_and(|f| !users[f].is_empty()) {
                        bail!("{} の DF は未対応", d.cells[dl].name);
                    }
                    (b, Some(dl))
                }
                _ => (pad_in(n).ok_or_else(|| anyhow!("{name} の D はパッドの入力のバッファ（IBUF・IOBUF。IODELAY を通してもよい）からだけつなぐ"))?, None),
            };
            remove_port(d, c, "D");
            remove_port(d, ibf, "O");
            // IODELAY は同じ IO ロジックの中の遅延にする（制御の SDTAP・VALUE・SETN は IO ロジックのピン）
            if let Some(dl) = dly {
                if dev.family.starts_with("GW5A") {
                    let pins = gw5a_iodelay_dyn(d, dev, dl)?;
                    connect_dyn(d, c, &pins);
                } else {
                    for p in ["SDTAP", "VALUE", "SETN"] {
                        if let Some(n) = d.cells[dl].port(p) {
                            d.connect(c, p, Dir::In, n);
                        }
                    }
                }
                let v = d.cells[dl].params.get("C_STATIC_DLY").cloned().unwrap_or(json!(0));
                d.cells[c].params.insert("C_STATIC_DLY".into(), v);
                d.cells[c].attrs.insert("IODELAY".into(), json!("IN"));
                d.cells[dl].ports.clear();
                d.cells[dl].dead = true;
            }
            // Q の名前を IO ロジックの BEL のピンに合わせる（nextpnr の reconnect_ides_outs。GW1N は Q9 から詰める）
            let k = match t.as_str() {
                "IDDR" | "IDDRC" => 2,
                "IDES4" => 4,
                "IDES8" => 8,
                _ => 10,
            };
            for p in d.cells[c].ports.iter_mut() {
                if let Some(i) = p.name.strip_prefix('Q').and_then(|s| s.parse::<usize>().ok()) {
                    p.name = format!("Q{}", i + 10 - k);
                }
            }
            (ibf, d.cells[ibf].bel.clone().ok_or_else(|| anyhow!("{} のピンが決まっていない", d.cells[ibf].name))?)
        };
        let site = ib.strip_prefix("IOB").ok_or_else(|| anyhow!("{} が IOB に置かれていない", d.cells[iob].name))?.to_string();
        d.cells[iob].params.insert("IOLOGIC_IOB".into(), json!(1));
        let mode = match t.as_str() {
            "ODDR" | "ODDRC" => "ODDRX1",
            "OSER4" => "ODDRX2",
            "OSER8" => "ODDRX4",
            "OSER10" => "ODDRX5",
            "IDDR" | "IDDRC" => "IDDRX1",
            "IDES4" => "IDDRX2",
            "IDES8" => "IDDRX4",
            _ => "IDDRX5",
        };
        let mk = if out { "OUTMODE" } else { "INMODE" };
        d.cells[c].params.insert(mk.into(), json!(mode));
        let io = if out { "O" } else { "I" };
        if !has_iologic(dev, x, y, &site) {
            bail!("{name}（{t}）: X{x}Y{y}/IOB{site} のピンには IO ロジックがない");
        }
        let bel = format!("IOLOGIC{site}{io}");
        if !used.insert((x, y, bel.clone())) {
            bail!("X{x}Y{y}/{bel} を複数の IO ロジックが使う（{name}）");
        }
        d.cells[c].bel = Some((x, y, bel));
        fixed.push(Fixed { cell: c, x, y });

        // 2 サイトを使う種類: もう片方のサイトに IOLOGIC_DUMMY
        // GW5A の OSER8・IDES8 は 1 サイト（公式ツールは対の A・B の両方に IDES8 を置く。GW5AT-60B の 32 個の IDES8 で、
        // IO ロジックのヒューズが公式ツールと同じになるのを確かめた。Apicula には OSER8 の B 側のヒューズがない）
        let gw5a_single = dev.family.starts_with("GW5A") && matches!(t.as_str(), "OSER8" | "IDES8");
        if matches!(t.as_str(), "OSER8" | "OSER10" | "IDES8" | "IDES10") && !gw5a_single {
            let other = if site == "A" { "B" } else { "A" };
            let diff = param_str(&d.cells[iob], "DIFF_TYPE").is_some() || d.cells[iob].params.contains_key("PSEUDO_DIFF");
            let busy = d.cells.iter().any(|o| !o.dead && o.bel == Some((x, y, format!("IOB{other}"))));
            if busy && !diff {
                bail!("{name} は X{x}Y{y} の両方のサイトを使うので、IOB{other} のピンは使えない");
            }
            let abel = format!("IOLOGIC{other}{io}");
            if !used.insert((x, y, abel.clone())) {
                bail!("X{x}Y{y}/{abel} を複数の IO ロジックが使う（{name}）");
            }
            let aux = d.add_cell(&format!("{name}_aux$"), "IOLOGIC_DUMMY");
            for p in ["PCLK", "RESET"] {
                if let Some(n) = d.cells[c].port(p) {
                    d.connect(aux, p, Dir::In, n);
                }
            }
            d.cells[aux].params.insert(mk.into(), json!("DDRENABLE"));
            d.cells[aux].attrs.insert("IOLOGIC_TYPE".into(), json!("DUMMY"));
            d.cells[aux].attrs.insert("MAIN_CELL".into(), json!(name));
            d.cells[aux].bel = Some((x, y, abel));
            fixed.push(Fixed { cell: aux, x, y });
        }
    }
    // 残った IODELAY（入力の遅延の DO を IDES・IDDR でなく論理につなぐものなど）は置けない
    if let Some(c) = d.cells.iter().find(|c| !c.dead && c.typ == "IODELAY") {
        bail!(
            "{}: IODELAY は、DO を出力のバッファの I だけにつなぐか、DI をパッドの入力のバッファから取って DO を IDES・IDDR の D だけにつなぐときだけ対応",
            c.name
        );
    }
    if dev.clkdiv2_5a.is_empty()
        && let Some(c) = d.cells.iter().find(|c| !c.dead && c.typ == "CLKDIV2")
    {
        bail!("{} の CLKDIV2 は未対応（GW5AT-60B だけ）: {}", dev.family, c.name);
    }
    if dev.clkdiv5a.is_empty() { place_clkdiv(d, dev, fixed) } else { place_clkdiv_5a(d, dev, fixed) }
}

/// GW5A 系の CLKDIV を置く。CLKDIV は辺ごとの HCLK（`io2hclk` の番号）に 4 個ずつあり、`CLKDIV_i` の入力は HCLK の線 i から入る。
/// 同じネットを FCLK に使う IO ロジックが最も多い辺（なければ HCLKIN を駆動する IO の辺、それもなければ番号 0）の CLKDIV に置く。
/// nextpnr と同じく、`CLKDIV_0` と `CLKDIV_1`、`CLKDIV_2` と `CLKDIV_3` は片方しか使わない。FCLK の HCLK の線は配線で決める
fn place_clkdiv_5a(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>) -> Result<()> {
    let side_of = |d: &Design, c: CellId| -> Option<u8> {
        let (x, y, _) = d.cells[c].bel.clone()?;
        dev.io2hclk.get(&(y as u32, x as u32)).copied()
    };
    // HCLK の線は辺ごとに 4 本: FCLK のネットが 5 本以上ある辺は配線できない（配線の混雑が解けないまま反復を使い切る）
    let mut fclks: BTreeMap<u8, BTreeSet<usize>> = BTreeMap::new();
    for u in 0..d.cells.len() {
        if !d.cells[u].dead
            && (is_out(&d.cells[u].typ) || is_in(&d.cells[u].typ))
            && let (Some(n), Some(h)) = (d.cells[u].port("FCLK"), side_of(d, u))
        {
            fclks.entry(h).or_default().insert(n);
        }
    }
    for (h, nets) in &fclks {
        if nets.len() > 4 {
            let names: Vec<&str> = nets.iter().map(|&n| d.nets[n].name.as_str()).collect();
            bail!("HCLK {h} の辺の IO ロジックの FCLK が {} 本ある（HCLK の線は 4 本）: {}", nets.len(), names.join("、"));
        }
    }
    // CLKDIV2 を先に置く（CLKDIV2 の出力を HCLKIN にする CLKDIV は、同じ線の CLKDIV に置く）
    place_div_5a(d, dev, fixed, "CLKDIV2", &dev.clkdiv2_5a)?;
    place_div_5a(d, dev, fixed, "CLKDIV", &dev.clkdiv5a)
}

/// [`place_clkdiv_5a`] の、CLKDIV（`typ` = `CLKDIV`）か CLKDIV2 の 1 種類を置く。CLKDIV2 は出力の、CLKDIV は入力のネットを
/// FCLK に使う IO ロジックの辺に置く。
fn place_div_5a(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>, typ: &str, sites: &[gowin_chipdb::Clkdiv5a]) -> Result<()> {
    let side_of = |d: &Design, c: CellId| -> Option<u8> {
        let (x, y, _) = d.cells[c].bel.clone()?;
        dev.io2hclk.get(&(y as u32, x as u32)).copied()
    };
    let div2 = typ == "CLKDIV2";
    let (drivers, _) = d.net_users();
    let mut taken: HashSet<(u32, u32, u8)> = HashSet::new();
    for c in 0..d.cells.len() {
        if d.cells[c].dead || d.cells[c].typ != typ {
            continue;
        }
        let name = d.cells[c].name.clone();
        let hin = d.cells[c].port("HCLKIN").ok_or_else(|| anyhow!("{name} の HCLKIN がつながっていない"))?;
        let fclk = if div2 { d.cells[c].port("CLKOUT") } else { Some(hin) };
        let mut count: BTreeMap<u8, usize> = BTreeMap::new();
        for u in 0..d.cells.len() {
            if !d.cells[u].dead
                && (is_out(&d.cells[u].typ) || is_in(&d.cells[u].typ))
                && fclk.is_some()
                && d.cells[u].port("FCLK") == fclk
                && let Some(h) = side_of(d, u)
            {
                *count.entry(h).or_default() += 1;
            }
        }
        let side = count
            .iter()
            .max_by_key(|(h, n)| (**n, std::cmp::Reverse(**h)))
            .map(|(h, _)| *h)
            .or_else(|| drivers[hin].as_ref().and_then(|(dc, _)| side_of(d, *dc)))
            .unwrap_or(0);
        // HCLKIN の源（パッドのバッファなど）から HCLK の配線だけで届く CLKDIV を優先する（GW5AT-60B の GCLK のピンは
        // HCLK の 4 本のうち 1 本にしか入らない）。届くものがなければ、空いている最初のもの
        let reach = drivers[hin].as_ref().and_then(|(dc, port)| {
            let (x, y, bel) = d.cells[*dc].bel.clone()?;
            // CLKDIV2 の BEL は本ツールの補助データにだけある
            let w = match bel.strip_prefix("CLKDIV2_").and_then(|i| i.parse::<u8>().ok()) {
                Some(i) => dev
                    .clkdiv2_5a
                    .iter()
                    .find(|b| (b.col as usize, b.row as usize, b.idx) == (x, y, i))?
                    .pins
                    .iter()
                    .find(|(p, _)| p == port)?
                    .1
                    .clone(),
                None => dev.tile(x, y).bels.get(&bel)?.portmap.get(port)?.clone(),
            };
            Some(hclk_reach(dev, (y as u32, x as u32, w)))
        });
        // nextpnr と同じく、CLKDIV の 0 と 1、2 と 3 は片方しか使わない（CLKDIV2 は 4 個とも使える。ベンダーで確かめた）
        let free = |b: &&gowin_chipdb::Clkdiv5a| {
            b.hclk == side && !taken.contains(&(b.row, b.col, b.idx)) && (div2 || !taken.contains(&(b.row, b.col, b.idx ^ 1)))
        };
        let reachable = |b: &&gowin_chipdb::Clkdiv5a| {
            let pin = b.pins.iter().find(|(p, _)| p == "HCLKIN").map(|(_, w)| w.clone());
            match (&reach, pin) {
                (Some(r), Some(w)) => r.contains(&(b.row, b.col, w)),
                _ => false,
            }
        };
        let Some(b) = sites.iter().filter(free).find(reachable).or_else(|| sites.iter().find(free)) else {
            bail!("{name} を置く {typ} が HCLK {side} に空いていない");
        };
        taken.insert((b.row, b.col, b.idx));
        let (x, y) = (b.col as usize, b.row as usize);
        d.cells[c].bel = Some((x, y, format!("{typ}_{}", b.idx)));
        fixed.push(Fixed { cell: c, x, y });
    }
    Ok(())
}

/// `start`（行・列・ワイヤ）から、HCLK の PIP（`hclk_pips`）とノードだけをたどって届くワイヤ。
fn hclk_reach(dev: &Device, start: (u32, u32, String)) -> HashSet<(u32, u32, String)> {
    let mut node_of: HashMap<(u32, u32, &str), usize> = HashMap::new();
    for (i, (_, ws)) in dev.nodes.iter().enumerate() {
        for (r, c, w) in ws {
            node_of.insert((*r, *c, w.as_str()), i);
        }
    }
    let mut seen: HashSet<(u32, u32, String)> = HashSet::new();
    let mut stack = vec![start];
    while let Some(w) = stack.pop() {
        if !seen.insert(w.clone()) {
            continue;
        }
        let (r, c, name) = &w;
        if let Some(&i) = node_of.get(&(*r, *c, name.as_str())) {
            stack.extend(dev.nodes[i].1.iter().filter(|x| !seen.contains(*x)).cloned());
        }
        if let Some(t) = dev.hclk_pips.get(&(*r, *c)) {
            for (dst, srcs) in t {
                if srcs.contains_key(name.as_str()) {
                    stack.push((*r, *c, dst.clone()));
                }
            }
        }
    }
    seen
}

/// IO の中に入れた FF の種別の前に付ける名前（`OREG_DFFRE` など）。スライスの FF の処理と混ざらないように種別を変える。
pub const OREG: &str = "OREG_";

/// 出力のパッドのバッファの I だけを駆動する FF を、その IO の IO ロジック（`IOLOGIC{A,B}O`）に入れる。パッドまでの遅延が
/// 配置によらなくなり、論理セルの FF も減る。入れる条件は公式ツールで確かめた:
/// - Q の行き先が OBUF・TBUF・IOBUF（差動は P 側）の I 1 つだけ。内部でも使う FF、2 本のピンに出す FF は入れない
/// - 同じサイトにシリアライザ・デシリアライザがあれば入れない（CLK などのワイヤが共通）。入力の FF とは、クロック・CE・
///   セット／リセットを共有できれば並べてよい
///
/// 定数の SET・RESET などは、効かない値なら外す（効く値なら入れない）。
pub fn pack_out_ffs(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>) {
    let (drv, users) = d.net_users();
    let busy = iologic_cells(d);
    for ob in 0..d.cells.len() {
        if d.cells[ob].dead || !matches!(d.cells[ob].typ.as_str(), "OBUF" | "TBUF" | "IOBUF") {
            continue;
        }
        let Some((x, y, ib)) = d.cells[ob].bel.clone() else { continue };
        let Some(site) = ib.strip_prefix("IOB") else { continue };
        let Some(ff) = out_ff_candidate(d, dev, &drv, &users, ob) else { continue };
        let bel = format!("IOLOGIC{site}O");
        if busy.contains_key(&(x, y, bel.clone())) {
            continue;
        }
        if let Some(&i) = busy.get(&(x, y, format!("IOLOGIC{site}I")))
            && !(d.cells[i].typ.starts_with(IREG) && shareable(d, i, ff))
        {
            continue;
        }
        if !drop_const_ports(d, ff) {
            continue;
        }
        remove_port(d, ff, "Q");
        remove_port(d, ob, "I");
        d.cells[ob].params.insert("IOLOGIC_IOB".into(), json!(1));
        d.cells[ff].typ = format!("{OREG}{}", d.cells[ff].typ);
        d.cells[ff].bel = Some((x, y, bel));
        fixed.push(Fixed { cell: ff, x, y });
    }
}

/// 出力のバッファ `ob` の IO ロジックに入れられそうな FF（I を駆動し、Q の行き先がそれだけの FF。サイトの空きは見ない）。
fn out_ff_candidate(d: &Design, dev: &Device, drv: &[Option<(CellId, String)>], users: &[Vec<(CellId, String)>], ob: CellId) -> Option<CellId> {
    if d.cells[ob].dead || !matches!(d.cells[ob].typ.as_str(), "OBUF" | "TBUF" | "IOBUF") {
        return None;
    }
    let n = d.cells[ob].port("I")?;
    let (x, y, ib) = d.cells[ob].bel.clone()?;
    let site = ib.strip_prefix("IOB")?;
    let (ff, _) = drv[n].as_ref()?;
    let ok = d.cells[*ff].typ.starts_with("DFF")
        && users[n].len() == 1
        && d.nets[n].top_port.is_none()
        && has_iologic(dev, x, y, site);
    ok.then_some(*ff)
}

/// IO の中に入れた入力の FF の種別の前に付ける名前（`IREG_DFFE` など）。
pub const IREG: &str = "IREG_";

/// FF のセット／リセットのポート。
const SR_PORTS: [&str; 4] = ["SET", "RESET", "PRESET", "CLEAR"];

/// 定数の CE・セット／リセットを、効かない値なら外す。効く値なら（IO に入れられないので）false。
fn drop_const_ports(d: &mut Design, ff: usize) -> bool {
    let (vcc, gnd) = (d.vcc, d.gnd);
    let lsr = SR_PORTS.into_iter().find_map(|p| Some((p, d.cells[ff].port(p)?)));
    if d.cells[ff].port("CE") == Some(gnd) || lsr.is_some_and(|l| l.1 == vcc) {
        return false;
    }
    if d.cells[ff].port("CE") == Some(vcc) {
        remove_port(d, ff, "CE");
    }
    if let Some((p, _)) = lsr.filter(|l| l.1 == gnd) {
        remove_port(d, ff, p);
    }
    true
}

/// 同じサイトの入力と出力の FF は、クロック・CE・セット／リセットのワイヤを共有する。両方で使うなら同じネット、
/// セット／リセットは同期・非同期も同じでなければならない（片方だけで使うのはよい）。
fn shareable(d: &Design, a: usize, b: usize) -> bool {
    let (ca, cb) = (&d.cells[a], &d.cells[b]);
    let same = |p: &str| match (ca.port(p), cb.port(p)) {
        (Some(x), Some(y)) => x == y,
        _ => true,
    };
    let lsr = |c: &crate::design::Cell| SR_PORTS.into_iter().find_map(|p| Some((p, c.port(p)?)));
    let sync = |p: &str| matches!(p, "SET" | "RESET");
    let lsr_ok = match (lsr(ca), lsr(cb)) {
        (Some((pa, na)), Some((pb, nb))) => na == nb && sync(pa) == sync(pb),
        _ => true,
    };
    ca.port("CLK") == cb.port("CLK") && same("CE") && lsr_ok
}

/// IO ロジックの BEL に置いたセル。
fn iologic_cells(d: &Design) -> HashMap<(usize, usize, String), usize> {
    let mut busy = HashMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        if let Some(b) = c.bel.clone().filter(|b| b.2.starts_with("IOLOGIC") && !c.dead) {
            busy.insert(b, i);
        }
    }
    busy
}

/// 入力のパッドの値をそのまま取り込む FF を、その IO の IO ロジック（`IOLOGIC{A,B}I`）に入れる。D はパッドから直接
/// 入り、Q は A なら F0、B なら Q0 のワイヤに出る（公式ツールのビットストリームで確かめた）。入れる条件も公式ツールに合わせた:
/// - パッドの値を D に取り込む FF が 1 個だけ（2 個なら入れない）。パッドの値をほかの論理でも使うのはよい
/// - 同じサイトにデシリアライザ・シリアライザがあれば入れない（出力の FF は、クロックなどを共有できれば並べる）
///
/// `buf` は入力のバッファの種別（IBUF・IOBUF）。
pub fn pack_in_ffs(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>, buf: &str) {
    let (drv, users) = d.net_users();
    let busy = iologic_cells(d);
    for ib in 0..d.cells.len() {
        if d.cells[ib].dead || d.cells[ib].typ != buf {
            continue;
        }
        let (Some(n), Some((x, y, bel))) = (d.cells[ib].port("O"), d.cells[ib].bel.clone()) else { continue };
        let Some(site) = bel.strip_prefix("IOB") else { continue };
        let ffs: Vec<usize> = users[n].iter().filter(|(c, p)| p == "D" && d.cells[*c].typ.starts_with("DFF")).map(|u| u.0).collect();
        let tile = dev.tile(x, y);
        // IO タイルに論理セルがあれば、F0・Q0 はその出力なので使えない
        if ffs.len() != 1 || !has_iologic(dev, x, y, site) || tile.bels.contains_key("LUT0") {
            continue;
        }
        let ff = ffs[0];
        if busy.contains_key(&(x, y, format!("IOLOGIC{site}I"))) {
            continue;
        }
        // 双方向のピンで、出力の FF と並べられない（クロックなどを共有できない）とき、取り込む FF がほかのピンの出力の FF に
        // なれるなら、このピンは出力の FF に譲る（公式ツールと同じ）
        if let Some(o) = out_ff_candidate(d, dev, &drv, &users, ib)
            && o != ff
            && !shareable(d, o, ff)
            && d.cells[ff].port("Q").is_some_and(|q| users[q].len() == 1 && out_ff_candidate(d, dev, &drv, &users, users[q][0].0) == Some(ff))
        {
            continue;
        }
        if let Some(&o) = busy.get(&(x, y, format!("IOLOGIC{site}O")))
            && !(d.cells[o].typ.starts_with(OREG) && shareable(d, o, ff))
        {
            continue;
        }
        if !drop_const_ports(d, ff) {
            continue;
        }
        remove_port(d, ff, "D");
        d.cells[ib].params.insert("IOLOGIC_IOB".into(), json!(1));
        d.cells[ff].typ = format!("{IREG}{}", d.cells[ff].typ);
        d.cells[ff].bel = Some((x, y, format!("IOLOGIC{site}I")));
        fixed.push(Fixed { cell: ff, x, y });
    }
}

/// HCLK の選択肢: (HCLK のタイル (x, y), HCLK の番号 h, HCLK_OUT の番号 k)。
type HclkOpt = ((usize, usize), usize, usize);

/// HCLK_OUT の出どころの名前から HCLK の番号（GW1N-9C: `HCLK1_SECT1_IN`、GW2A: `HCLK0_SECT0_MUX2`）。
fn hclk_of_src(s: &str) -> Option<usize> {
    let r = s.strip_prefix("HCLK")?;
    let (h, rest) = r.split_once("_SECT")?;
    if rest == "1_IN" || rest.ends_with("_MUX2") { h.parse().ok() } else { None }
}

/// GW2A: HCLK (タイル t, 番号 h) のどのセクションが HCLK_OUT k を出すか（出どころ `HCLKh_SECTs_MUX2`）。
/// GW1N-9C の形（`HCLKh_SECT1_IN`）では None。
fn out_section(dev: &Device, t: (usize, usize), h: usize, k: usize) -> Option<usize> {
    let m = dev.hclk_pips.get(&(t.1 as u32, t.0 as u32))?.get(&format!("HCLK_OUT{k}"))?;
    m.keys().find_map(|s| s.strip_prefix(&format!("HCLK{h}_SECT"))?.strip_suffix("_MUX2")?.parse().ok())
}

/// IO タイル (x, y) の FCLK に出せる HCLK。
fn hclk_options(dev: &Device, node_of: &HashMap<(u32, u32, String), usize>, x: usize, y: usize) -> Vec<HclkOpt> {
    let mut v = Vec::new();
    let Some(t) = dev.hclk_pips.get(&(y as u32, x as u32)) else { return v };
    for k in [0, 1, 2, 3] {
        let out = format!("HCLK_OUT{k}");
        if !t.get("FCLKA").is_some_and(|m| m.contains_key(&out)) {
            continue;
        }
        let mut tiles: Vec<(u32, u32)> = vec![(y as u32, x as u32)];
        if let Some(&ni) = node_of.get(&(y as u32, x as u32, out.clone())) {
            tiles.extend(dev.nodes[ni].1.iter().filter(|w| w.2 == out).map(|w| (w.0, w.1)));
        }
        tiles.sort();
        tiles.dedup();
        for (r, col) in tiles {
            let Some(src) = dev.hclk_pips.get(&(r, col)).and_then(|m| m.get(&out)) else { continue };
            for s in src.keys() {
                let Some(h) = hclk_of_src(s) else { continue };
                if dev.tile(col as usize, r as usize).bels.contains_key(&format!("CLKDIV_HCLK{h}_SECT0")) {
                    v.push(((col as usize, r as usize), h, k));
                }
            }
        }
    }
    v
}

fn place_clkdiv(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>) -> Result<()> {
    let has_io = d.cells.iter().any(|c| !c.dead && (is_out(&c.typ) || is_in(&c.typ)) && !matches!(c.typ.as_str(), "ODDR" | "ODDRC" | "IDDR" | "IDDRC"));
    let has_div = d.cells.iter().any(|c| !c.dead && c.typ == "CLKDIV");
    if !has_io && !has_div {
        return Ok(());
    }
    if dev.hclk_pips.is_empty() {
        // GW5AT-60B: Apicula の DB に HCLK と CLKDIV がない
        let c = d.cells.iter().find(|c| !c.dead && (c.typ == "CLKDIV" || ((is_out(&c.typ) || is_in(&c.typ)) && c.port("FCLK").is_some())));
        if let Some(c) = c {
            bail!("{} の HCLK・CLKDIV は未対応（Apicula の DB にない）: {}（{}）", dev.family, c.name, c.typ);
        }
        return Ok(());
    }
    let mut node_of: HashMap<(u32, u32, String), usize> = HashMap::new();
    for (i, (_, ws)) in dev.nodes.iter().enumerate() {
        for w in ws {
            if w.2.starts_with("HCLK_OUT") {
                node_of.insert(w.clone(), i);
            }
        }
    }
    // FCLK のネット → それを使う IO ロジック
    let mut fclk_users: BTreeMap<usize, Vec<CellId>> = BTreeMap::new();
    for c in 0..d.cells.len() {
        if d.cells[c].dead || !(is_out(&d.cells[c].typ) || is_in(&d.cells[c].typ)) {
            continue;
        }
        if let Some(n) = d.cells[c].port("FCLK") {
            fclk_users.entry(n).or_default().push(c);
        }
    }
    // 全 CLKDIV の候補（セクション 0）
    let mut all: Vec<HclkOpt> = Vec::new();
    for (&(r, col), _) in dev.hclk_pips.iter() {
        for h in 0..2 {
            if dev.tile(col as usize, r as usize).bels.contains_key(&format!("CLKDIV_HCLK{h}_SECT0")) {
                all.push(((col as usize, r as usize), h, usize::MAX));
            }
        }
    }
    all.sort();
    let mut taken: HashSet<((usize, usize), usize)> = HashSet::new();
    // FCLK のネットごとに使う HCLK (タイル, 番号)（CLKDIV がない FCLK もここで決める）
    let mut net_hclk: HashMap<usize, ((usize, usize), usize)> = HashMap::new();
    // FCLK を複数の HCLK に入れるときの、IO ロジックごとの HCLK
    let mut cell_hclk: HashMap<CellId, ((usize, usize), usize)> = HashMap::new();
    // すべての IO ロジックに届く HCLK (タイル, 番号, 先頭の IO ロジックの HCLK_OUT)
    let common = |d: &Design, cells: &[CellId]| -> Result<Vec<HclkOpt>> {
        let mut opts: Option<Vec<HclkOpt>> = None;
        for &c in cells {
            let (x, y, _) = d.cells[c].bel.clone().unwrap();
            let o = hclk_options(dev, &node_of, x, y);
            opts = Some(match opts {
                None => o,
                Some(p) => p.into_iter().filter(|e| o.iter().any(|f| (f.0, f.1) == (e.0, e.1))).collect(),
            });
        }
        Ok(opts.unwrap_or_default())
    };
    for c in 0..d.cells.len() {
        if d.cells[c].dead || d.cells[c].typ != "CLKDIV" {
            continue;
        }
        let name = d.cells[c].name.clone();
        let hin = d.cells[c].port("HCLKIN").ok_or_else(|| anyhow!("{name} の HCLKIN がつながっていない"))?;
        let users = fclk_users.get(&hin).cloned().unwrap_or_default();
        let opts = if users.is_empty() {
            all.clone()
        } else if let Some(o) = net_hclk.get(&hin) {
            // 同じ FCLK の 2 個目以降の CLKDIV は、別の HCLK に置く
            let _ = o;
            all.clone()
        } else {
            let o = common(d, &users)?;
            if o.is_empty() {
                // 1 つの HCLK では届かない（左と下の辺など）: FCLK を複数の HCLK に入れる。多くの IO ロジックに届く HCLK から
                // 順に選んで分け、CLKDIV は最初（最も多い組）の HCLK に置く（DDR3 の PHY で、公式ツールも下と左の辺の HCLK を
                // 使い、CLKDIV は IO ロジックの多い下の辺に置いた）
                let mut rest = users.clone();
                let mut first = None;
                let mut busy = taken.clone();
                while !rest.is_empty() {
                    let mut count: BTreeMap<((usize, usize), usize), Vec<CellId>> = BTreeMap::new();
                    for &u in &rest {
                        let (x, y, _) = d.cells[u].bel.clone().unwrap();
                        for e in hclk_options(dev, &node_of, x, y) {
                            if !busy.contains(&(e.0, e.1)) {
                                count.entry((e.0, e.1)).or_default().push(u);
                            }
                        }
                    }
                    let Some((th, cs)) = count.into_iter().max_by_key(|(th, cs)| (cs.len(), std::cmp::Reverse(*th))) else {
                        bail!("{name} の FCLK を使う IO ロジック {} に届く空いた HCLK がない", d.cells[rest[0]].name);
                    };
                    busy.insert(th);
                    for &u in &cs {
                        cell_hclk.insert(u, th);
                    }
                    rest.retain(|u| !cs.contains(u));
                    if first.is_none() {
                        first = Some(th);
                    } else {
                        taken.insert(th);
                    }
                }
                let th = first.unwrap();
                vec![(th.0, th.1, 0)]
            } else {
                o
            }
        };
        let Some(&(t, h, k)) = opts.iter().find(|(t, h, _)| !taken.contains(&(*t, *h))) else {
            bail!("{name} を置く HCLK が空いていない");
        };
        taken.insert((t, h));
        if k != usize::MAX {
            net_hclk.insert(hin, (t, h));
        }
        // GW2A: IO ロジックの多い側のセクションに置く（同じ数ならセクション 0。Gowin の公式ツールと同じ）
        let mut n_sect = [0usize; 2];
        for &u in &users {
            let (x, y, _) = d.cells[u].bel.clone().unwrap();
            if let Some(o) = hclk_options(dev, &node_of, x, y).into_iter().find(|o| (o.0, o.1) == (t, h))
                && let Some(sec) = out_section(dev, t, h, o.2)
            {
                n_sect[sec.min(1)] += 1;
            }
        }
        let sect = usize::from(n_sect[1] > n_sect[0]);
        d.cells[c].bel = Some((t.0, t.1, format!("CLKDIV_HCLK{h}_SECT{sect}")));
        fixed.push(Fixed { cell: c, x: t.0, y: t.1 });
    }
    // IO ロジックの FCLK の HCLK_OUT
    for (n, cells) in &fclk_users {
        let th = match net_hclk.get(n) {
            Some(&th) => th,
            None => {
                let o = common(d, cells)?;
                let Some(&(t, h, _)) = o.iter().find(|(t, h, _)| !taken.contains(&(*t, *h))).or(o.first()) else {
                    bail!("IO ロジック {} の FCLK に届く HCLK がない", d.cells[cells[0]].name);
                };
                taken.insert((t, h));
                (t, h)
            }
        };
        // IO ロジックごとに、その HCLK から届く HCLK_OUT
        for &c in cells {
            let th = cell_hclk.get(&c).copied().unwrap_or(th);
            let (x, y, _) = d.cells[c].bel.clone().unwrap();
            let k = hclk_options(dev, &node_of, x, y)
                .into_iter()
                .find(|o| (o.0, o.1) == th)
                .map(|o| o.2)
                .ok_or_else(|| anyhow!("{} に HCLK X{}Y{} の {} から FCLK が届かない", d.cells[c].name, th.0.0, th.0.1, th.1))?;
            d.cells[c].attrs.insert("IOLOGIC_FCLK".into(), json!(format!("HCLK_OUT{k}")));
        }
    }
    Ok(())
}

/// 入力 1 本を反転するだけの LUT なら、その入力のネット（定数の入力と、つながっていない入力（1 とみなす）は固定）。
fn inverter_input(d: &Design, c: CellId) -> Option<usize> {
    let cell = &d.cells[c];
    let k: usize = cell.typ.strip_prefix("LUT")?.parse().ok().filter(|k| (1..=4).contains(k))?;
    if cell.dead || crate::pack::is_ssram_lut(cell) {
        return None;
    }
    let init = match cell.params.get("INIT")? {
        Value::String(s) => u64::from_str_radix(s.trim(), 2).ok()?,
        v => v.as_u64()?,
    };
    let ins: Vec<Option<usize>> = (0..k).map(|i| cell.port(&format!("I{i}"))).collect();
    let mut a = None;
    for &n in ins.iter().flatten() {
        if n != d.vcc && n != d.gnd {
            if a.is_some_and(|x| x != n) {
                return None;
            }
            a = Some(n);
        }
    }
    let a = a?;
    let f = |v: bool| {
        let idx = ins.iter().enumerate().fold(0usize, |idx, (i, n)| {
            let b = match *n {
                None => true,
                Some(n) if n == d.vcc => true,
                Some(n) if n == d.gnd => false,
                Some(_) => v,
            };
            idx | (usize::from(b) << i)
        });
        init >> idx & 1 == 1
    };
    (f(false) && !f(true)).then_some(a)
}

/// 反転するだけの LUT を、IO ロジックの反転に吸収する（公式ツールと同じ）:
/// - IO の中の FF の CE（`CEIOMUX_CE=INV`。入力と出力の FF で共有）・セット／リセット（`LSRMUX_LSR=INV`。同じく共有）
/// - TBUF・IOBUF の OEN（`TRIMUX_PADDT=INV`。IO ロジックを使わなくてもよい）
///
/// 公式ツールと同じく、反転の出力の行き先がすべて制御のピン（FF の CE・セット／リセット、OEN）のときだけ吸収する。
/// LUT の入力や FF の D にも行くなら吸収しない。IO の外の FF の制御のピンにも行くなら、そちらのために LUT を残す。
/// 吸収したセルには、パラメータ `<ポート>_INV`（値は吸収した LUT の名前。CE_INV・CLEAR_INV・OEN_INV など）を付け、
/// バッファは NET_OEN=INV にする。
pub fn absorb_inverters(d: &mut Design) -> usize {
    let (drv, users) = d.net_users();
    let mut n_abs = 0;
    for n in 0..d.nets.len() {
        let Some((lut, p)) = &drv[n] else { continue };
        if p != "F" || d.nets[n].top_port.is_some() || users[n].is_empty() {
            continue;
        }
        let Some(a) = inverter_input(d, *lut) else { continue };
        let is_ctrl = |c: CellId, p: &str| {
            let t = &d.cells[c].typ;
            ((t.starts_with("DFF") || t.starts_with(OREG) || t.starts_with(IREG)) && (p == "CE" || SR_PORTS.contains(&p)))
                || (matches!(t.as_str(), "TBUF" | "IOBUF") && p == "OEN" && param_str(&d.cells[c], "DIFF_TYPE").is_none())
        };
        if !users[n].iter().all(|(c, p)| is_ctrl(*c, p)) {
            continue;
        }
        let mut rest = 0;
        let lut_name = d.cells[*lut].name.clone();
        for (c, p) in &users[n] {
            let t = d.cells[*c].typ.clone();
            if p == "OEN" {
                d.cells[*c].params.insert("NET_OEN".into(), json!("INV"));
            } else if !(t.starts_with(OREG) || t.starts_with(IREG)) {
                rest += 1;
                continue;
            }
            // 吸収した LUT の名前（等価性の検査で反転を戻すため。io_ff.py）
            d.cells[*c].params.insert(format!("{p}_INV"), json!(lut_name));
            d.connect(*c, p, Dir::In, a);
            n_abs += 1;
        }
        if rest == 0 {
            d.cells[*lut].dead = true;
        }
    }
    n_abs
}

/// CEN が信号の DHCE（[`Design::from_json`] で CEN だけのセルにしたもの）を、止めるクロック（パラメータ `DHCE_CLK`）が
/// 届く HCLK ごとに、その HCLK の線 k の DHCE（`DHCE{k}`）に置く（GW5AT-60B。公式ツールも、HCLK の線ごとに DHCE を使う）。
/// 線は、そのクロックの CLKDIV がその HCLK にあればその線、なければ、ほかのクロックの CLKDIV と DHCE が使わず、クロックの
/// 源（パッド）から HCLK の配線で届く線。配線では、そのクロックにその HCLK のほかの線を使わせない（属性 `DHCE_HCLK`・
/// `DHCE_LINE`）
pub fn place_dhce(d: &mut Design, dev: &Device, fixed: &mut Vec<Fixed>) -> Result<()> {
    let cells: Vec<CellId> = (0..d.cells.len()).filter(|&c| !d.cells[c].dead && d.cells[c].typ == "DHCE").collect();
    if cells.is_empty() {
        return Ok(());
    }
    if dev.dhce_sites().is_empty() {
        bail!("DHCE {} は CEN を 0 につないだものだけを扱う（CEN が信号の DHCE は GW5AT-60B だけ）", d.cells[cells[0]].name);
    }
    let side_of = |d: &Design, c: CellId| -> Option<u8> {
        let (x, y, _) = d.cells[c].bel.clone()?;
        dev.io2hclk.get(&(y as u32, x as u32)).copied()
    };
    // CLKDIV・CLKDIV2 の (HCLK, 線) と、その入力のネット
    let mut divs: Vec<(u8, u8, NetId)> = Vec::new();
    for c in 0..d.cells.len() {
        let cell = &d.cells[c];
        if cell.dead || !matches!(cell.typ.as_str(), "CLKDIV" | "CLKDIV2") {
            continue;
        }
        let (Some((x, y, bel)), Some(hin)) = (cell.bel.clone(), cell.port("HCLKIN")) else { continue };
        let sites = if cell.typ == "CLKDIV2" { &dev.clkdiv2_5a } else { &dev.clkdiv5a };
        let idx = bel.rsplit('_').next().and_then(|i| i.parse::<u8>().ok());
        if let Some(b) = sites.iter().find(|b| (b.col as usize, b.row as usize, Some(b.idx)) == (x, y, idx)) {
            divs.push((b.hclk, b.idx, hin));
        }
    }
    let (drivers, users) = d.net_users();
    let mut taken: HashSet<(u8, u8)> = HashSet::new();
    for &c in &cells {
        let name = d.cells[c].name.clone();
        let clk_name = d.cells[c].params.get("DHCE_CLK").and_then(|v| v.as_str()).unwrap_or_default().to_string();
        let Some(clk) = d.nets.iter().position(|n| n.name == clk_name) else {
            bail!("DHCE {name} の止めるクロック {clk_name} がない");
        };
        // クロックが届く HCLK: FCLK に使う IO ロジックと、CLKDIV の HCLK
        let mut hclks: BTreeSet<u8> = BTreeSet::new();
        for u in 0..d.cells.len() {
            if !d.cells[u].dead
                && (is_out(&d.cells[u].typ) || is_in(&d.cells[u].typ))
                && d.cells[u].port("FCLK") == Some(clk)
                && let Some(h) = side_of(d, u)
            {
                hclks.insert(h);
            }
        }
        hclks.extend(divs.iter().filter(|v| v.2 == clk).map(|v| v.0));
        // 止めるクロックを使うものがなければ、DHCE は要らない
        if users[clk].is_empty() && d.ports.values().all(|(_, nets)| !nets.contains(&clk)) {
            log::info!("DHCE {name} のクロック {clk_name} を使うものがないので、DHCE を消す");
            d.cells[c].dead = true;
            continue;
        }
        if hclks.is_empty() {
            bail!("DHCE {name} のクロック {clk_name} は HCLK を通らない（IO ロジックの FCLK と CLKDIV の HCLKIN だけを止められる）");
        }
        // 源がパッドなら、HCLK の配線で届く線だけ
        let reach = drivers[clk].as_ref().and_then(|(dc, port)| {
            let (x, y, bel) = d.cells[*dc].bel.clone()?;
            let w = dev.tile(x, y).bels.get(&bel)?.portmap.get(port)?.clone();
            Some(hclk_reach(dev, (y as u32, x as u32, w)))
        });
        let mut first = true;
        for h in hclks {
            let site = dev.dhce_sites().iter().find(|s| s.hclk == h).ok_or_else(|| anyhow!("HCLK {h} に DHCE がない"))?;
            let own = divs.iter().find(|v| v.0 == h && v.2 == clk).map(|v| v.1);
            let k = match own {
                Some(k) => k,
                None => (0..4u8)
                    .find(|&k| {
                        !taken.contains(&(h, k))
                            && !divs.iter().any(|v| v.0 == h && v.1 == k && v.2 != clk)
                            && reach.as_ref().is_none_or(|r| r.iter().any(|(_, _, w)| *w == format!("HCLK{h}{k}")))
                    })
                    .ok_or_else(|| anyhow!("DHCE {name}（{clk_name}）に使える線が HCLK {h} に空いていない"))?,
            };
            if !taken.insert((h, k)) {
                bail!("DHCE {name}（{clk_name}）の HCLK {h} の線 {k} は、ほかの DHCE が使う");
            }
            let u = if first {
                c
            } else {
                let u = d.add_cell(&format!("{name}$hclk{h}"), "DHCE");
                let cen = d.cells[c].port("CEN").ok_or_else(|| anyhow!("DHCE {name} の CEN がない"))?;
                d.connect(u, "CEN", Dir::In, cen);
                d.cells[u].params = d.cells[c].params.clone();
                u
            };
            first = false;
            let (x, y) = (site.col as usize, site.row as usize);
            d.cells[u].bel = Some((x, y, format!("DHCE{k}")));
            d.cells[u].attrs.insert("DHCE_CLK".into(), json!(clk_name));
            d.cells[u].attrs.insert("DHCE_HCLK".into(), json!(h));
            d.cells[u].attrs.insert("DHCE_LINE".into(), json!(k));
            fixed.push(Fixed { cell: u, x, y });
            log::info!("DHCE {name}（{clk_name}）: HCLK {h} の線 {k}（X{x}Y{y}/DHCE{k}）");
        }
    }
    Ok(())
}
