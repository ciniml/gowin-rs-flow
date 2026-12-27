//! SystemVerilog で書かれた IP を Veryl の設計に取り込む。
//!
//! IP のモジュールの Target セルを、`gowin-sv` で WIR にした IP の中身で置き換える（[`inline_sv_ip`]）。合成の前に行うので、
//! IP の中の論理・メモリ・乗算も Veryl で書いたものと同じ合成になる。環境変数 `VERYL_GOWIN_SV=yosys` のときだけ、比較のために
//! Yosys で合成して取り込む（[`inline_sv_ip_yosys`]）。以下は Yosys を使うときの説明:
//!
//! - Veryl 側では、IP のモジュールをプリミティブと同じく「本体が `$sv::<IP>` のインスタンス 1 個だけ」のラッパーで使う。
//!   フロントエンドはそれを Target セル（prim = IP のモジュール名、パラメータはラッパーの param）にする
//! - `[metadata.gowin] sv_sources` に並べたファイルで定義されたモジュールの Target セルを、パラメータの組ごとに
//!   Yosys の `synth_gowin -noiopads` で合成し、出てきた Gowin のセルで置き換える（セル名は `<インスタンス名>.<Yosys の名前>`）
//! - IP の中のメモリは Yosys に割り当てさせない（Yosys が BSRAM に選ぶ DP は GW1N-9C にない。UG285）。
//!   `synth_gowin` を `memory -nomap` の後（map_ram の前）で止め、メモリの割り当て（map_ram・map_ffram）を飛ばして
//!   残りを続けると、`$mem_v2` が残り、ほかは Gowin のセルになる。`$mem_v2` は WIR のメモリとして取り込み、
//!   本ツールの合成（`gowin_synth::mem`）が BSRAM か FF にする。WIR で表せないメモリ（ワイドポートなど）があれば、
//!   その IP は `-nobram -nolutram` で最後まで Yosys に合成させる（メモリは FF になる）
//! - 取り込みは本ツールの合成の前に行う（Gowin のセルは合成でそのまま残る）

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::process::Command;

use anyhow::{Context, Result, anyhow, bail};
use serde_json::Value as J;
use wir::{CellId, CellKind, Design, FfReset, MemRead, MemWrite, Memory, Net, Param, Value};

/// ファイルで定義されているモジュールの名前。
fn module_names(files: &[PathBuf]) -> Result<HashSet<String>> {
    let mut out = HashSet::new();
    for f in files {
        let txt = std::fs::read_to_string(f).with_context(|| format!("{} が読めない", f.display()))?;
        for line in txt.lines() {
            let t = line.trim_start();
            if let Some(rest) = t.strip_prefix("module ") {
                let name: String = rest.trim_start().chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect();
                if !name.is_empty() {
                    out.insert(name);
                }
            }
        }
    }
    Ok(out)
}

/// Yosys の chparam に渡す値。
fn chparam_value(p: &Param) -> String {
    match p {
        Param::Int(i) => i.to_string(),
        Param::Str(s) => format!("\"{s}\""),
        Param::Bits(b) => format!("{}'b{}", b.len(), b.iter().rev().map(|x| if *x { '1' } else { '0' }).collect::<String>()),
    }
}

/// Yosys JSON のパラメータの値を WIR の Param にする。
pub(crate) fn param_of(v: &J) -> Param {
    match v {
        J::Number(n) => Param::Int(n.as_i64().unwrap_or(0)),
        J::String(s) if !s.is_empty() && s.chars().all(|c| matches!(c, '0' | '1' | 'x' | 'z')) => {
            Param::Bits(s.chars().rev().map(|c| c == '1').collect())
        }
        // 0/1 だけの文字列は、Yosys では末尾に空白を付けて出す
        J::String(s) => Param::Str(s.strip_suffix(' ').unwrap_or(s).to_string()),
        _ => Param::Str(v.to_string()),
    }
}

/// IP を 1 つ合成し、Yosys JSON のモジュールを返す。`keep_mem` なら `$mem_v2` を残す。
fn synth_ip(
    yosys: &Path,
    files: &[PathBuf],
    family: &str,
    prim: &str,
    params: &BTreeMap<String, Param>,
    work: &Path,
    keep_mem: bool,
) -> Result<J> {
    let tag = format!("{prim}_{:016x}{}", hash(params), if keep_mem { "" } else { "_ff" });
    // Yosys の cells_sim.v ではポートのない箱になっているプリミティブ（SerDes の GTR12）は、本ツールの宣言を箱として読ませる
    let extra = crate::svfront::extra_prims(files, work)?;
    let out = work.join(format!("{tag}.json"));
    let base = format!("synth_gowin -family {family} -top {prim} -noiopads -nobram -nolutram");
    // GTR12 を使う IP: synth_gowin の begin（cells_sim.v・cells_xtra の読み込み）を -nooverwrite にして自分で行う。
    // cells_xtra の GTR12 はポートのない箱で、先に読ませた本ツールの宣言を上書きしてしまう
    let (begin, from) = if extra.is_some() {
        (
            format!(
                "read_verilog -specify -lib -nooverwrite +/gowin/cells_sim.v; read_verilog -specify -lib -nooverwrite +/gowin/cells_xtra_{family}.v; hierarchy -check -top {prim}; "
            ),
            "coarse",
        )
    } else {
        (String::new(), "begin")
    };
    let synth = if keep_mem {
        format!("{begin}{base} -run {from}:map_ram; {base} -run map_gates: -json {}", out.display())
    } else if extra.is_some() {
        format!("{begin}{base} -run {from}: -json {}", out.display())
    } else {
        format!("{base} -json {}", out.display())
    };
    // まず slang（yosys-slang）で読む。Yosys の read_verilog -sv は SystemVerilog の一部（begin の中の構造体の
    // ローカル変数など）を読み違え、警告だけで回路が消えることがある。slang がない・読めないときは read_verilog に戻す。
    // 文字列のパラメータは -G で渡すと引用符が崩れるので、read_verilog で読む
    let files_str: Vec<String> = files.iter().map(|f| f.display().to_string()).collect();
    let mut tries = Vec::new();
    if !params.values().any(|v| matches!(v, Param::Str(_))) {
        let mut sc = format!("plugin -i slang; read_slang --top {prim} ");
        if let Some((f, names)) = &extra {
            for n in names {
                sc.push_str(&format!("--blackboxed-module {n} "));
            }
            sc.push_str(&format!("{} ", f.display()));
        }
        for (k, v) in params {
            sc.push_str(&format!("-G {k}={} ", chparam_value(v)));
        }
        sc.push_str(&format!("{}; {synth}", files_str.join(" ")));
        tries.push(("slang", sc));
    }
    let mut sc = String::new();
    if let Some((f, _)) = &extra {
        sc.push_str(&format!("read_verilog -lib {}; ", f.display()));
    }
    for f in &files_str {
        sc.push_str(&format!("read_verilog -sv {f}; "));
    }
    for (k, v) in params {
        sc.push_str(&format!("chparam -set {k} {} {prim}; ", chparam_value(v)));
    }
    sc.push_str(&synth);
    tries.push(("verilog", sc));
    for (i, (reader, script)) in tries.iter().enumerate() {
        let log = work.join(format!("{tag}.{reader}.log"));
        let st = Command::new(yosys)
            .arg("-q")
            .arg("-l")
            .arg(&log)
            .arg("-p")
            .arg(script)
            .status()
            .with_context(|| format!("{} が起動できない", yosys.display()))?;
        if st.success() {
            break;
        }
        if i + 1 == tries.len() {
            bail!("Yosys で IP {prim} を合成できなかった（{}）", log.display());
        }
        log::info!("IP {prim}: slang で読めなかったので read_verilog で読む（{}）", log.display());
    }
    let j: J = serde_json::from_str(&std::fs::read_to_string(&out)?)?;
    let m = j["modules"].get(prim).cloned().ok_or_else(|| anyhow!("Yosys の出力に {prim} がない"))?;
    Ok(m)
}

fn hash(params: &BTreeMap<String, Param>) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    format!("{params:?}").hash(&mut h);
    h.finish()
}

/// Yosys のファミリー名（synth_gowin -family）。
pub(crate) fn yosys_family(family: &str) -> &'static str {
    if family.starts_with("GW5A") {
        "gw5a"
    } else if family.starts_with("GW2A") {
        "gw2a"
    } else {
        "gw1n"
    }
}

/// `sv_sources` のモジュールの Target セルを、IP の中身に置き換える。置き換えた数を返す。
pub fn inline_sv_ip(d: &mut Design, files: &[PathBuf], family: &str, dir: &Path) -> Result<usize> {
    if files.is_empty() {
        return Ok(0);
    }
    let src = crate::svfront::read_sources(files, family, dir)?;
    let names: HashSet<&str> = src.module_names().collect();
    let mut cache: HashMap<(String, u64), Design> = HashMap::new();
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let mut count = 0;
    for i in 0..d.cells.len() {
        let CellKind::Target { prim, params, inputs, outputs } = d.cells[i].kind.clone() else { continue };
        if !names.contains(prim.as_str()) {
            continue;
        }
        let ip = match cache.entry((prim.clone(), hash(&params))) {
            std::collections::hash_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::hash_map::Entry::Vacant(e) => {
                e.insert(src.elaborate(&prim, &params).with_context(|| format!("SV の IP {prim} を読めない"))?)
            }
        };
        let inst = d.cells[i].name.clone().unwrap_or_else(|| format!("{prim}$c{i}"));
        let old = d.output(CellId(i as u32));
        let new = import_design(d, ip, &inst, &inputs, &outputs)?;
        replace.extend(old.0.into_iter().zip(new.0));
        d.cells[i].kind = CellKind::Buf(Value::default());
        count += 1;
    }
    // IP の出力が別の IP の入力や出力にそのままつながることがあるので、たどる
    let resolve = |mut n: Net| {
        for _ in 0..=replace.len() {
            match replace.get(&n) {
                Some(x) => n = *x,
                None => return n,
            }
        }
        // 出力が自分の入力に戻るだけの輪
        Net::Undef
    };
    d.map_all_nets(resolve);
    wir::clean::clean(d);
    if let Some(c) = wir::check::find_comb_loop(d) {
        let name = d.names.iter().find(|(_, v)| v.iter().any(|n| matches!(n, Net::Cell(i, _) if c.contains(i)))).map_or("?", |x| x.0);
        bail!("SV の IP をつないだら組合せループになった（{name} など）");
    }
    Ok(count)
}

/// IP の WIR のセルを `d` に写し、出力ポートの値（`outputs` の順に連結）を返す。
fn import_design(d: &mut Design, ip: &Design, inst: &str, inputs: &[(String, Value)], outputs: &[(String, usize)]) -> Result<Value> {
    if let Some(p) = ip.ports.iter().find(|p| p.tristate || p.dir == wir::PortDir::Inout) {
        bail!("{inst}: IP のポート {} は 3 ステート（未対応）", p.name);
    }
    let have = |n: &str| ip.ports.iter().any(|p| p.name == n);
    if let Some((n, _)) = inputs.iter().find(|x| !have(&x.0)) {
        bail!("{inst}: IP にラッパーの入力ポート {n} がない");
    }
    let base = d.cells.len() as u32;
    let map = |n: Net| match n {
        Net::Cell(c, b) => Net::Cell(CellId(c.0 + base), b),
        n => n,
    };
    for c in &ip.cells {
        let mut c = c.clone();
        if let CellKind::Input { port } = c.kind {
            // 入力ポートは、つなぐ値の仮配線にする
            let p = &ip.ports[port];
            let mut v = match inputs.iter().find(|x| x.0 == p.name) {
                Some((_, v)) => v.clone(),
                None => {
                    log::warn!("{inst}: IP の入力ポート {} がラッパーでつながっていない（x にする）", p.name);
                    Value::undef(p.width)
                }
            };
            if v.width() != p.width {
                bail!("{inst}: IP の入力ポート {} の幅が {}（ラッパーは {}）", p.name, p.width, v.width());
            }
            v.0.shrink_to_fit();
            c.kind = CellKind::Buf(v);
        } else {
            c.kind.map_inputs(map);
        }
        if let CellKind::Mem(m) = &mut c.kind {
            m.name = format!("{inst}.{}", m.name);
        }
        c.name = c.name.map(|n| format!("{inst}.{n}"));
        d.cells.push(c);
    }
    let copy = |v: &Value| Value(v.iter().map(|n| map(*n)).collect());
    for (n, v) in &ip.names {
        d.names.entry(format!("{inst}.{n}")).or_insert_with(|| copy(v));
    }
    d.instances.extend(ip.instances.iter().map(|(n, m)| (format!("{inst}.{n}"), m.clone())));
    d.inner_inputs.extend(ip.inner_inputs.iter().map(|n| format!("{inst}.{n}")));
    d.inner_inputs.extend(ip.ports.iter().filter(|p| p.dir == wir::PortDir::Input).map(|p| format!("{inst}.{}", p.name)));
    let mut out = Vec::new();
    for (n, w) in outputs {
        let k = ip.ports.iter().position(|p| p.name == *n && p.dir == wir::PortDir::Output);
        let v = k.and_then(|k| ip.outputs.get(&k)).ok_or_else(|| anyhow!("{inst}: IP にラッパーの出力ポート {n} がない"))?;
        if v.width() != *w {
            bail!("{inst}: IP の出力ポート {n} の幅が {}（ラッパーは {w}）", v.width());
        }
        out.extend(copy(v).0);
    }
    Ok(Value(out))
}

/// `sv_sources` のモジュールの Target セルを、Yosys で合成したセルに置き換える。置き換えた数を返す。
pub fn inline_sv_ip_yosys(d: &mut Design, files: &[PathBuf], family: &str, yosys: &Path, work: &Path) -> Result<usize> {
    if files.is_empty() {
        return Ok(0);
    }
    std::fs::create_dir_all(work)?;
    let names = module_names(files)?;
    let mut cache: HashMap<(String, u64), J> = HashMap::new();
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let mut count = 0;
    let n = d.cells.len();
    for i in 0..n {
        let CellKind::Target { prim, params, inputs, outputs } = d.cells[i].kind.clone() else { continue };
        if !names.contains(&prim) {
            continue;
        }
        let key = (prim.clone(), hash(&params));
        if !cache.contains_key(&key) {
            let m = synth_ip(yosys, files, yosys_family(family), &prim, &params, work, true)?;
            // WIR で表せないメモリがあれば、メモリを FF にする合成に切り替える
            let m = match unsupported_mem(&m) {
                None => m,
                Some(why) => {
                    eprintln!("SV の IP {prim}: メモリを取り込めない（{why}）ので Yosys で FF にする");
                    synth_ip(yosys, files, yosys_family(family), &prim, &params, work, false)?
                }
            };
            cache.insert(key.clone(), m);
        }
        let m = &cache[&key];
        let inst = d.cells[i].name.clone().unwrap_or_else(|| format!("{prim}$c{i}"));
        let old = d.output(CellId(i as u32));
        let new = import_module(d, m, &inst, &inputs, &outputs)?;
        for (a, b) in old.iter().zip(new.iter()) {
            replace.insert(*a, *b);
        }
        d.cells[i].kind = CellKind::Buf(Value::default());
        count += 1;
    }
    d.map_all_nets(|x| *replace.get(&x).unwrap_or(&x));
    wir::clean::clean(d);
    Ok(count)
}

/// Yosys JSON のモジュールのセルを WIR に足す。`inputs` は IP の入力ポートにつなぐ値、`outputs` は出力ポートの名前と幅。
/// 出力ポートの値（outputs の順に連結）を返す。
fn import_module(d: &mut Design, m: &J, inst: &str, inputs: &[(String, Value)], outputs: &[(String, usize)]) -> Result<Value> {
    let ports = m["ports"].as_object().ok_or_else(|| anyhow!("ports がない"))?;
    let cells = m["cells"].as_object().ok_or_else(|| anyhow!("cells がない"))?;
    let mut bit: HashMap<i64, Net> = HashMap::new();
    // 入力ポートのビット
    for (pname, p) in ports {
        let dir = p["direction"].as_str().unwrap_or("");
        let bits = p["bits"].as_array().ok_or_else(|| anyhow!("ポート {pname} の bits がない"))?;
        match dir {
            "input" => {
                let v = inputs.iter().find(|(k, _)| k == pname).map(|(_, v)| v.clone());
                if v.is_none() {
                    let have: Vec<&str> = inputs.iter().map(|(k, _)| k.as_str()).collect();
                    log::warn!("{inst}: IP の入力ポート {pname} がラッパーでつながっていない（x にする。ラッパーの入力: {}）", have.join(", "));
                }
                for (j, b) in bits.iter().enumerate() {
                    if let Some(id) = b.as_i64() {
                        // ラッパーでつながっていない入力は x
                        let net = v.as_ref().and_then(|v| v.0.get(j).copied()).unwrap_or(Net::Undef);
                        bit.insert(id, net);
                    }
                }
            }
            "output" => {}
            _ => bail!("IP のポート {pname} の向き {dir} は未対応"),
        }
    }
    // セルを作り、出力ビットのネットを決める
    let mut made: Vec<(CellId, Vec<(String, J)>)> = Vec::new();
    let mut mems: Vec<(CellId, &J)> = Vec::new();
    for (cname, c) in cells {
        let typ = c["type"].as_str().unwrap_or("");
        if typ == "$scopeinfo" {
            continue;
        }
        // Yosys の hilomap が作った定数のセルは WIR の定数にする（メモリのリセットや許可が定数だと分かるように）
        if typ == "GND" || typ == "VCC" {
            for b in c["connections"].as_object().into_iter().flat_map(|o| o.values()).flat_map(|v| v.as_array().cloned().unwrap_or_default()) {
                if let Some(bid) = b.as_i64() {
                    bit.insert(bid, if typ == "VCC" { Net::One } else { Net::Zero });
                }
            }
            continue;
        }
        if typ == "$mem_v2" {
            // メモリ: 出力（RD_DATA）のビットだけ先に決め、ポートは後で埋める
            let p = &c["parameters"];
            let memid = p["MEMID"].as_str().unwrap_or(cname).trim_start_matches('\\').trim_start_matches("$memory\\").to_string();
            let (width, size) = (pint(&p["WIDTH"]) as usize, pint(&p["SIZE"]) as usize);
            let name = format!("{inst}.{memid}");
            let m = Memory { name: name.clone(), width, depth: size, init: None, writes: vec![], reads: vec![] };
            let rd = c["connections"]["RD_DATA"].as_array().ok_or_else(|| anyhow!("{cname}: RD_DATA がない"))?;
            // 出力の幅は読み出しポートの数で決まるので、仮の読み出しポートを置く
            let nr = pint(&p["RD_PORTS"]) as usize;
            let mut m = m;
            m.reads = (0..nr)
                .map(|_| MemRead { clk: None, posedge: true, en: Net::One, addr: Value::default(), transparent: false, reset: None })
                .collect();
            let id = d.add_named(CellKind::Mem(Box::new(m)), name);
            let y = d.output(id);
            for (j, b) in rd.iter().enumerate() {
                if let Some(bid) = b.as_i64() {
                    bit.insert(bid, y.bit(j));
                }
            }
            mems.push((id, c));
            continue;
        }
        if typ.starts_with('$') {
            bail!("IP の合成結果に Yosys の内部セル {typ}（{cname}）が残っている");
        }
        let dirs = c["port_directions"].as_object().ok_or_else(|| anyhow!("{cname}: port_directions がない"))?;
        let conns = c["connections"].as_object().ok_or_else(|| anyhow!("{cname}: connections がない"))?;
        let mut outs = Vec::new();
        let mut ins = Vec::new();
        for (pn, bits) in conns {
            match dirs.get(pn).and_then(|v| v.as_str()) {
                Some("output") => outs.push((pn.clone(), bits.as_array().map_or(0, |a| a.len()))),
                Some("input") => ins.push((pn.clone(), bits.clone())),
                other => bail!("{cname}: ポート {pn} の向き {other:?} は未対応"),
            }
        }
        let params = c["parameters"].as_object().map(|p| p.iter().map(|(k, v)| (k.clone(), param_of(v))).collect()).unwrap_or_default();
        let id = d.add_named(
            CellKind::Target { prim: typ.to_string(), params, inputs: vec![], outputs: outs.clone() },
            format!("{inst}.{}", cname.trim_start_matches('\\')),
        );
        let y = d.output(id);
        let mut off = 0;
        for (pn, w) in &outs {
            for (j, b) in conns[pn].as_array().unwrap().iter().enumerate() {
                if let Some(bid) = b.as_i64() {
                    bit.insert(bid, y.bit(off + j));
                }
            }
            off += w;
        }
        made.push((id, ins));
    }
    let net_of = |b: &J, bit: &HashMap<i64, Net>| -> Result<Net> {
        Ok(match b {
            J::Number(n) => *bit.get(&n.as_i64().unwrap()).ok_or_else(|| anyhow!("駆動元のないビット {n}"))?,
            J::String(s) if s == "0" => Net::Zero,
            J::String(s) if s == "1" => Net::One,
            _ => Net::Undef,
        })
    };
    for (id, c) in mems {
        let get = |port: &str| -> Result<Value> {
            let bits = c["connections"][port].as_array().ok_or_else(|| anyhow!("$mem_v2 の {port} がない"))?;
            Ok(Value(bits.iter().map(|b| net_of(b, &bit)).collect::<Result<Vec<_>>>()?))
        };
        let m = mem_ports(c, &get)?;
        let CellKind::Mem(old) = &mut d.cells[id.index()].kind else { unreachable!() };
        let name = old.name.clone();
        **old = Memory { name, ..m };
    }
    for (id, ins) in made {
        let mut vals = Vec::new();
        for (pn, bits) in ins {
            let v = bits.as_array().unwrap().iter().map(|b| net_of(b, &bit)).collect::<Result<Vec<_>>>()?;
            vals.push((pn, Value(v)));
        }
        if let CellKind::Target { inputs, .. } = &mut d.cells[id.index()].kind {
            *inputs = vals;
        }
    }
    let mut out = Vec::new();
    for (pn, w) in outputs {
        let p = ports.get(pn).ok_or_else(|| anyhow!("IP にラッパーの出力ポート {pn} がない"))?;
        let bits = p["bits"].as_array().unwrap();
        if bits.len() != *w {
            bail!("IP の出力ポート {pn} の幅が {}（ラッパーは {w}）", bits.len());
        }
        for b in bits {
            out.push(net_of(b, &bit)?);
        }
    }
    Ok(Value(out))
}

/// Yosys JSON の整数のパラメータ（数か 2 進の文字列）。
pub(crate) fn pint(v: &J) -> i64 {
    match v {
        J::Number(n) => n.as_i64().unwrap_or(0),
        J::String(s) => i64::from_str_radix(s.trim(), 2).unwrap_or(0),
        _ => 0,
    }
}

/// 2 進の文字列のパラメータをビット列（LSB 先頭、x は None）にする。数なら `n` ビットに広げる。
pub(crate) fn pbits(v: &J, n: usize) -> Vec<Option<bool>> {
    match v {
        J::String(s) => {
            let mut b: Vec<Option<bool>> = s.trim().chars().rev().map(|c| match c {
                '1' => Some(true),
                '0' => Some(false),
                _ => None,
            }).collect();
            b.resize(n, Some(false));
            b
        }
        J::Number(x) => (0..n).map(|i| Some(i < 63 && (x.as_i64().unwrap_or(0) >> i) & 1 == 1)).collect(),
        _ => vec![None; n],
    }
}

/// WIR で表せない `$mem_v2` があれば、その理由。
pub(crate) fn unsupported_mem(m: &J) -> Option<String> {
    unsupported_mems(m).into_iter().next().map(|(cname, why)| format!("{cname}: {why}"))
}

/// 取り込めない `$mem_v2` ごとの（MEMID、理由）。
pub(crate) fn unsupported_mems(m: &J) -> Vec<(String, String)> {
    let Some(cells) = m["cells"].as_object() else { return Vec::new() };
    let mut out = Vec::new();
    for (cname, c) in cells {
        if c["type"].as_str() != Some("$mem_v2") {
            continue;
        }
        if let Some(why) = mem_unsupported(c) {
            let id = c["parameters"]["MEMID"].as_str().unwrap_or(cname).to_string();
            out.push((id, why));
        }
    }
    out
}

fn mem_unsupported(c: &J) -> Option<String> {
    {
        let p = &c["parameters"];
        let (nr, nw) = (pint(&p["RD_PORTS"]) as usize, pint(&p["WR_PORTS"]) as usize);
        let width = pint(&p["WIDTH"]) as usize;
        let con = |k: &str| c["connections"][k].as_array().cloned().unwrap_or_default();
        if pint(&p["OFFSET"]) != 0 {
            return Some("OFFSET が 0 でない".into());
        }
        if pbits(&p["RD_WIDE_CONTINUATION"], nr).iter().any(|b| *b != Some(false))
            || pbits(&p["WR_WIDE_CONTINUATION"], nw).iter().any(|b| *b != Some(false))
        {
            return Some("ワイドポート".into());
        }
        if pbits(&p["WR_CLK_ENABLE"], nw).iter().any(|b| *b != Some(true)) {
            return Some("クロックのない書き込みポート".into());
        }
        // 書き込みの優先順位: 前のポートが後のポートより優先、は表せない
        let pr = pbits(&p["WR_PRIORITY_MASK"], nw * nw);
        for i in 0..nw {
            for j in i + 1..nw {
                if pr[i * nw + j] == Some(true) {
                    return Some("書き込みポートの優先順位".into());
                }
            }
        }
        let clk_en = pbits(&p["RD_CLK_ENABLE"], nr);
        let tr = pbits(&p["RD_TRANSPARENCY_MASK"], nr * nw);
        let ce_over = pbits(&p["RD_CE_OVER_SRST"], nr);
        let rd_en = con("RD_EN");
        let srst = con("RD_SRST");
        let wr_clk = con("WR_CLK");
        let rd_clk = con("RD_CLK");
        for r in 0..nr {
            if clk_en[r] != Some(true) {
                continue;
            }
            // 透過は、同じクロックの書き込みポートすべてについて同じであること
            let same: Vec<bool> = (0..nw).filter(|w| wr_clk.get(*w) == rd_clk.get(r)).map(|w| tr[r * nw + w] == Some(true)).collect();
            if same.iter().any(|x| *x) && !same.iter().all(|x| *x) {
                return Some("書き込みポートの一部にだけ透過".into());
            }
            let en_const = rd_en.get(r).is_some_and(|b| b.as_str() == Some("1"));
            let srst_used = srst.get(r).is_some_and(|b| b.as_str() != Some("0"));
            if ce_over[r] == Some(true) && srst_used && !en_const {
                return Some("許可が同期リセットより優先".into());
            }
        }
        if pbits(&p["RD_INIT_VALUE"], nr * width).iter().any(|b| *b == Some(true)) {
            return Some("読み出しの出力の初期値".into());
        }
    }
    None
}

/// `$mem_v2` のパラメータとポートから WIR のメモリを作る（`unsupported_mem` で調べた後に呼ぶ）。
pub(crate) fn mem_ports(c: &J, get: &dyn Fn(&str) -> Result<Value>) -> Result<Memory> {
    let p = &c["parameters"];
    let (nr, nw) = (pint(&p["RD_PORTS"]) as usize, pint(&p["WR_PORTS"]) as usize);
    let width = pint(&p["WIDTH"]) as usize;
    let depth = pint(&p["SIZE"]) as usize;
    let ab = pint(&p["ABITS"]) as usize;
    let init = pbits(&p["INIT"], width * depth);
    let init = if init.iter().all(|b| b.is_none()) { None } else { Some(init.iter().map(|b| b.unwrap_or(false)).collect()) };
    let (wr_clk, wr_en, wr_addr, wr_data) = (get("WR_CLK")?, get("WR_EN")?, get("WR_ADDR")?, get("WR_DATA")?);
    let wpol = pbits(&p["WR_CLK_POLARITY"], nw);
    let writes = (0..nw)
        .map(|w| MemWrite {
            clk: wr_clk.bit(w),
            posedge: wpol[w] != Some(false),
            en: wr_en.slice(w * width, width),
            addr: wr_addr.slice(w * ab, ab),
            data: wr_data.slice(w * width, width),
        })
        .collect::<Vec<_>>();
    let (rd_clk, rd_en, rd_addr, rd_arst, rd_srst) = (get("RD_CLK")?, get("RD_EN")?, get("RD_ADDR")?, get("RD_ARST")?, get("RD_SRST")?);
    let clk_en = pbits(&p["RD_CLK_ENABLE"], nr);
    let rpol = pbits(&p["RD_CLK_POLARITY"], nr);
    let tr = pbits(&p["RD_TRANSPARENCY_MASK"], nr * nw);
    let av = pbits(&p["RD_ARST_VALUE"], nr * width);
    let sv = pbits(&p["RD_SRST_VALUE"], nr * width);
    let mut reads = Vec::new();
    for r in 0..nr {
        let addr = rd_addr.slice(r * ab, ab);
        if clk_en[r] != Some(true) {
            reads.push(MemRead { clk: None, posedge: true, en: Net::One, addr, transparent: false, reset: None });
            continue;
        }
        let clk = rd_clk.bit(r);
        let transparent = (0..nw).any(|w| writes[w].clk == clk && tr[r * nw + w] == Some(true));
        let val = |v: &[Option<bool>]| v[r * width..(r + 1) * width].iter().map(|b| b.unwrap_or(false)).collect::<Vec<_>>();
        let reset = if rd_arst.bit(r) != Net::Zero {
            Some(FfReset { net: rd_arst.bit(r), active_high: true, asynchronous: true, value: val(&av) })
        } else if rd_srst.bit(r) != Net::Zero {
            Some(FfReset { net: rd_srst.bit(r), active_high: true, asynchronous: false, value: val(&sv) })
        } else {
            None
        };
        reads.push(MemRead { clk: Some(clk), posedge: rpol[r] != Some(false), en: rd_en.bit(r), addr, transparent, reset });
    }
    Ok(Memory { name: String::new(), width, depth, init, writes, reads })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// IP の中身がラッパーのつなぎ方のとおりに入り、IP から別の IP へ、入力から出力への素通しもつながる。
    #[test]
    fn inline_ips() {
        let dir = std::env::temp_dir().join(format!("veryl-gowin-svip-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("ip.sv");
        std::fs::write(
            &f,
            "module pass(input [1:0] a, output [1:0] y); assign y = {a[0], a[1]}; endmodule
             module cnt #(parameter W = 2)(input clk, input [W-1:0] d, output logic [W-1:0] q); always_ff @(posedge clk) q <= q + d; endmodule",
        )
        .unwrap();
        let mut d = Design::new("top");
        let clk = d.add_input("clk", 1);
        let a = d.add_input("a", 2);
        let mut ip = |prim: &str, name: &str, inputs: Vec<(&str, Value)>, out: &str, w: usize, params: BTreeMap<String, Param>| {
            let id = d.add_named(
                CellKind::Target {
                    prim: prim.into(),
                    params,
                    inputs: inputs.into_iter().map(|(n, v)| (n.to_string(), v)).collect(),
                    outputs: vec![(out.into(), w)],
                },
                name,
            );
            d.output(id)
        };
        let p = ip("pass", "u_p", vec![("a", a.clone())], "y", 2, BTreeMap::new());
        let p2 = ip("pass", "u_p2", vec![("a", p)], "y", 2, BTreeMap::new());
        let q = ip("cnt", "u_c", vec![("clk", clk), ("d", p2.concat(&p2))], "q", 4, BTreeMap::from([("W".into(), Param::Int(4))]));
        d.add_output("q", q);
        d.add_output("y", p2);
        let n = inline_sv_ip(&mut d, &[f], "GW1N-9C", &dir).unwrap();
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(n, 3);
        // 2 回入れ替えると元に戻る
        let CellKind::Input { port: 1 } = d.cells[match d.outputs[&3].bit(0) {
            Net::Cell(c, 0) => c.index(),
            n => panic!("{n:?}"),
        }]
        .kind
        else {
            panic!("素通しの出力が入力につながっていない")
        };
        let ff = d.cells.iter().find_map(|c| if let CellKind::Dff(f) = &c.kind { Some(f) } else { None }).unwrap();
        assert_eq!(ff.d.width(), 4);
        assert!(d.names.contains_key("u_c.q"));
        assert!(!d.cells.iter().any(|c| matches!(c.kind, CellKind::Target { .. })));
    }
}
