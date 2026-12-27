//! SystemVerilog のトップを Yosys で読んで WIR にする（SV だけのプロジェクト、`gowin.toml` か `estimate --sv`）。
//!
//! - Yosys では読むところまで（`proc; flatten; memory -nomap` の後の語レベルの `$add`・`$mux`・`$dff`・`$mem_v2` など）
//!   にとどめ、論理の割り当て・メモリの割り当て・DSP は本ツールの合成に任せる（Veryl から通したときと同じ合成になる）
//! - Gowin のプリミティブ（IOBUF・PLL など）は Yosys の cells_sim.v をブラックボックスとして読み、Target セルにする
//! - 下位のモジュールのインスタンスは `$scopeinfo` から、その入力ポートは平坦化する前のモジュールの宣言から取り、
//!   見積もり（estimate）の内訳に使う
//! - 読み込みは slang（yosys-slang）を先に試し、読めなければ `read_verilog -sv`（svip と同じ）

use std::collections::{BTreeSet, HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::process::Command;

use anyhow::{Context, Result, anyhow, bail};
use serde_json::Value as J;
use wir::{CellId, CellKind, Design, FfReset, FlipFlop, Net, Value};

use crate::svip::{mem_ports, param_of, pbits, pint, unsupported_mem, unsupported_mems, yosys_family};

/// SV のファイルを読み、`top` を平坦にした WIR を返す。`work` に Yosys の JSON とログを置く。
pub fn lower_sv(files: &[PathBuf], top: &str, family: &str, yosys: &Path, work: &Path) -> Result<Design> {
    std::fs::create_dir_all(work)?;
    let (m, hier) = run_yosys(files, top, family, yosys, work, &[])?;
    let bad = unsupported_mems(&m);
    if bad.is_empty() {
        return convert(&m, &hier, top);
    }
    for (id, why) in &bad {
        eprintln!("SV: メモリ {} を取り込めない（{why}）ので、Yosys で FF にする", id.trim_start_matches('\\'));
    }
    let ids: Vec<String> = bad.into_iter().map(|(id, _)| id).collect();
    let (m, hier) = run_yosys(files, top, family, yosys, work, &ids)?;
    if let Some(why) = unsupported_mem(&m) {
        bail!("SV: メモリを取り込めない（{why}）");
    }
    convert(&m, &hier, top)
}

/// Yosys を走らせ、平坦にしたトップのモジュールと、平坦にする前の全モジュール（ポートの向きを見る）を返す。
/// `ff_mems` の MEMID のメモリは Yosys で FF にする（取り込めない形のもの）。
fn run_yosys(files: &[PathBuf], top: &str, family: &str, yosys: &Path, work: &Path, ff_mems: &[String]) -> Result<(J, J)> {
    let out = work.join(format!("{top}.json"));
    let hier = work.join(format!("{top}.hier.json"));
    let fam = yosys_family(family);
    // Gowin のプリミティブはブラックボックス。lib/gowin のラッパーから作った宣言（gowin_prims.v。パラメータがそろっている）と、
    // それにないものは Yosys の cells_sim.v・cells_xtra_<ファミリー>.v の宣言を使う。
    // - slang: ソースとして一緒に渡し、すべて --blackboxed-module にする（Yosys に読ませた箱では、slang からパラメータが
    //   見えず、上書きがエラーになり値も消える）。cells_sim.v は重複を除き、slang の読めない specify を外して写す
    // - read_verilog: -lib で読む（ALU などは lib_whitebox で中身があるので、読んだ後にすべて箱にする）
    let stub = work.join("gowin_prims.v");
    std::fs::write(&stub, include_str!("gowin_prims.v"))?;
    let lib = format!(
        "read_verilog -lib {}; read_verilog -lib -nooverwrite +/gowin/cells_sim.v +/gowin/cells_xtra_{fam}.v; blackbox =*",
        stub.display()
    );
    let (prims, names) = slang_prims(yosys, fam, work)?;
    let bbox: String = names.iter().map(|n| format!("--blackboxed-module {n} ")).collect();
    // 名前は `\\sr` の形。Yosys のスクリプトでは `\\` がそのまま通る（-p の引数でも、; で区切った中でも）
    let mem: String = std::iter::once("memory -nomap".to_string())
        .chain(ff_mems.iter().map(|id| format!("memory_map r:MEMID={id}")))
        .collect::<Vec<_>>()
        .join("; ");
    // opt から opt_merge を抜いたもの: 同じ形の式（SV の文脈の幅の `a * b` など）をまとめると、使う幅の違うものが
    // 1 つになり、使わない上位を切れなくなる（trim_unused_msbs）。まとめるのは切った後の合成の cse に任せる
    let opt = "opt_expr -mux_bool -mux_undef; opt_muxtree; opt_reduce; opt_dff; opt_clean";
    let rest = format!(
        "hierarchy -check -top {top}; proc; write_json {}; setattr -set keep 1 t:* t:$* %d; flatten; tribuf; {opt}; {opt}; {mem}; opt_clean; write_json {}",
        hier.display(),
        out.display()
    );
    let files_str: Vec<String> = files.iter().map(|f| f.display().to_string()).collect();
    // 公式ツールと同じく SYNTHESIS を定義しない（`ifndef SYNTHESIS の中に合成するモジュールを置いた設計もある）。
    // 宣言より前に使った識別子も公式ツールと同じく受け付ける。全部のファイルを 1 つのコンパイル単位にする（前のファイルで
    // `define したマクロを後のファイルで使う設計がある。公式ツールも同じ）
    let slang = "--no-synthesis-define --allow-use-before-declare --single-unit";
    let tries = [
        // --keep-hierarchy（モジュールの内訳のため）は「試験的」とあるので、だめなら階層なしで
        (
            "slang",
            format!("plugin -i slang; read_slang {bbox}{slang} --keep-hierarchy --top {top} {} {}; {rest}", prims.display(), files_str.join(" ")),
        ),
        ("slang-flat", format!("plugin -i slang; read_slang {bbox}{slang} --top {top} {} {}; {rest}", prims.display(), files_str.join(" "))),
        (
            "verilog",
            format!("{lib}; {}{rest}", files_str.iter().map(|f| format!("read_verilog -sv -nosynthesis {f}; ")).collect::<String>()),
        ),
    ];
    let mut first_err = Vec::new();
    for (i, (reader, script)) in tries.iter().enumerate() {
        let log = work.join(format!("{top}.{reader}.log"));
        // 標準エラーには Gowin のセルの宣言の重複の警告がたくさん出るので、エラーの行だけを見せる（全部はログに）
        let o = Command::new(yosys)
            .arg("-q")
            .arg("-l")
            .arg(&log)
            .arg("-p")
            .arg(script)
            .output()
            .with_context(|| format!("{} が起動できない", yosys.display()))?;
        if o.status.success() {
            break;
        }
        let err: Vec<String> = String::from_utf8_lossy(&o.stderr).lines().filter(|l| l.starts_with("ERROR")).map(String::from).collect();
        if i + 1 == tries.len() {
            // slang のエラーの方が分かりやすいことが多いので、最初の読み方のエラーも出す
            let mut msg = first_err;
            msg.extend(err);
            msg.dedup();
            bail!("Yosys で {top} を読めなかった（{}）\n{}", log.display(), msg.join("\n"));
        }
        if i == 0 {
            first_err = err;
        }
        log::info!("{top}: {reader} で読めなかったので次の読み方で読む（{}）", log.display());
    }
    let j: J = serde_json::from_str(&std::fs::read_to_string(&out)?)?;
    let m = j["modules"].get(top).cloned().ok_or_else(|| anyhow!("Yosys の出力に {top} がない"))?;
    let h: J = serde_json::from_str(&std::fs::read_to_string(&hier)?)?;
    Ok((m, h["modules"].clone()))
}

/// Yosys の cells_xtra_<ファミリー>.v ではポートのない箱になっているプリミティブ（SerDes の GTR12）の、本ツールの宣言の
/// ファイルとモジュールの名前。SV の IP を synth_gowin で合成するときに先に読ませる。IP がそれを使わなければ None。
pub(crate) fn extra_prims(files: &[PathBuf], work: &Path) -> Result<Option<(PathBuf, Vec<String>)>> {
    let ours = include_str!("gowin_prims.v");
    let src: String = files.iter().filter_map(|f| std::fs::read_to_string(f).ok()).collect();
    let (mut text, mut names) = (String::new(), Vec::new());
    for (n, block) in module_blocks(ours) {
        if n.starts_with("GTR12_") && src.contains(n.as_str()) {
            text.push_str(block);
            text.push('\n');
            names.push(n);
        }
    }
    if names.is_empty() {
        return Ok(None);
    }
    let path = work.join("gowin_prims_extra.v");
    std::fs::write(&path, text)?;
    Ok(Some((path, names)))
}

/// slang に渡すプリミティブの宣言のファイル（本ツールの宣言と Yosys の cells_sim.v など）と、そのモジュールの名前。
fn slang_prims(yosys: &Path, fam: &str, work: &Path) -> Result<(PathBuf, Vec<String>)> {
    let ours = include_str!("gowin_prims.v");
    let mut text = ours.to_string();
    let mut names: Vec<String> = module_blocks(ours).into_iter().map(|(n, _)| n).collect();
    let mut seen: std::collections::HashSet<String> = names.iter().cloned().collect();
    match yosys_share(yosys) {
        Some(share) => {
            for f in ["cells_sim.v".to_string(), format!("cells_xtra_{fam}.v")] {
                let p = share.join("gowin").join(&f);
                let Ok(t) = std::fs::read_to_string(&p) else { continue };
                for (n, block) in module_blocks(&t) {
                    if seen.insert(n.clone()) {
                        text.push_str(&strip_specify(block));
                        text.push('\n');
                        names.push(n);
                    }
                }
            }
        }
        None => log::warn!("Yosys の share/yosys が見つからないので、Gowin のプリミティブは本ツールの宣言だけを slang に渡す"),
    }
    let path = work.join("gowin_prims_slang.v");
    std::fs::write(&path, string_params(&text))?;
    Ok((path, names))
}

/// 型のないパラメータで既定値が文字列のもの（`parameter FCLKIN = "100.0"`）を `parameter string` にする。
/// 型がないと、slang は defparam で与えた文字列をビット列として Yosys に渡す（"50" → 0011010100110000）
fn string_params(text: &str) -> String {
    let re = regex::Regex::new(r#"\bparameter(\s+)([A-Za-z_]\w*)(\s*=\s*")"#).unwrap();
    re.replace_all(text, "parameter${1}string ${2}${3}").into_owned()
}

/// Yosys のデータのディレクトリ（`<bin>/../share/yosys`、なければ yosys-config --datdir）。
fn yosys_share(yosys: &Path) -> Option<PathBuf> {
    let bin = yosys.parent().filter(|p| !p.as_os_str().is_empty()).map(Path::to_path_buf).or_else(|| {
        // PATH から探す
        std::env::var_os("PATH").and_then(|p| std::env::split_paths(&p).find(|d| d.join(yosys).is_file()))
    })?;
    let share = bin.join("../share/yosys");
    if share.join("gowin").is_dir() {
        return Some(share);
    }
    let o = Command::new(bin.join("yosys-config")).arg("--datdir").output().ok()?;
    let d = PathBuf::from(String::from_utf8_lossy(&o.stdout).trim());
    d.join("gowin").is_dir().then_some(d)
}

/// 行頭の `module 名前` から `endmodule` までの塊（名前, 本文）。
fn module_blocks(text: &str) -> Vec<(String, &str)> {
    let mut out = Vec::new();
    let mut start: Option<(usize, String)> = None;
    let mut pos = 0;
    for line in text.split_inclusive('\n') {
        if let Some(rest) = line.strip_prefix("module") {
            let name: String = rest.trim_start().chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect();
            if !name.is_empty() && rest.starts_with(|c: char| c.is_whitespace() || c == '(' || c == '#') {
                start = Some((pos, name));
            }
        }
        pos += line.len();
        if line.starts_with("endmodule")
            && let Some((s, n)) = start.take()
        {
            out.push((n, &text[s..pos]));
        }
    }
    out
}

/// `specify` … `endspecify` を外す（slang は Yosys の cells_sim.v の一部の specify をエラーにする）。
fn strip_specify(block: &str) -> String {
    let mut out = String::new();
    let mut rest = block;
    while let Some(i) = rest.find("specify") {
        // 語の途中（endspecify の一部など）でないこと
        let before_ok = i == 0 || !rest.as_bytes()[i - 1].is_ascii_alphanumeric() && rest.as_bytes()[i - 1] != b'_';
        if !before_ok {
            out.push_str(&rest[..i + 7]);
            rest = &rest[i + 7..];
            continue;
        }
        out.push_str(&rest[..i]);
        match rest[i..].find("endspecify") {
            Some(j) => rest = &rest[i + j + "endspecify".len()..],
            None => {
                rest = "";
            }
        }
    }
    out.push_str(rest);
    out
}

/// 論理の検査・アサーションなど、回路にならないセル（捨てる）。
const IGNORED: &[&str] = &["$scopeinfo", "$check", "$print", "$assert", "$assume", "$cover", "$live", "$fair"];

struct Conv<'a> {
    d: Design,
    bit: HashMap<i64, Net>,
    undriven: BTreeSet<i64>,
    cells: &'a serde_json::Map<String, J>,
    /// `$neg` の出力（Y の JSON）→ そのセル。符号つきの `$shift` の量が `$neg` なら、左シフトにまとめる。
    neg_of: HashMap<String, &'a J>,
}

impl Conv<'_> {
    fn net(&mut self, b: &J) -> Net {
        match b {
            J::Number(n) => {
                let id = n.as_i64().unwrap_or(-1);
                match self.bit.get(&id) {
                    Some(x) => *x,
                    None => {
                        self.undriven.insert(id);
                        Net::Undef
                    }
                }
            }
            J::String(s) if s == "0" => Net::Zero,
            J::String(s) if s == "1" => Net::One,
            _ => Net::Undef,
        }
    }

    fn bits(&mut self, v: &J) -> Value {
        Value(v.as_array().map(|a| a.iter().map(|b| self.net(b)).collect()).unwrap_or_default())
    }

    fn port(&mut self, c: &J, p: &str) -> Value {
        let v = c["connections"][p].clone();
        self.bits(&v)
    }

    fn val(&mut self, k: CellKind) -> Value {
        self.d.add_value(k)
    }

    fn not1(&mut self, a: Net) -> Net {
        match a {
            Net::Zero => Net::One,
            Net::One => Net::Zero,
            _ => self.val(CellKind::Not(a.into())).bit(0),
        }
    }

    fn reduce_or(&mut self, v: Value) -> Net {
        match v.width() {
            0 => Net::Zero,
            1 => v.bit(0),
            _ => self.val(CellKind::ReduceOr(v)).bit(0),
        }
    }

    fn mux(&mut self, sel: Net, f: Value, t: Value) -> Value {
        match sel.as_const() {
            _ if f == t => f,
            Some(true) => t,
            Some(false) => f,
            None => self.val(CellKind::Mux { sel, f, t }),
        }
    }

    /// バレルシフタ。`left` でなければ右に、空いたビットは `fill`。量の上のビット（幅以上のシフト）はまとめて `fill` にする。
    fn barrel(&mut self, a: Value, n: &Value, left: bool, fill: Net) -> Value {
        let w = a.width();
        let mut v = a;
        let mut over = Vec::new();
        for k in 0..n.width() {
            let sh = 1usize.checked_shl(k as u32).unwrap_or(usize::MAX);
            if sh >= w.max(1) {
                over.push(n.bit(k));
                continue;
            }
            let t = Value(
                (0..w)
                    .map(|i| {
                        if left {
                            if i >= sh { v.bit(i - sh) } else { Net::Zero }
                        } else if i + sh < w {
                            v.bit(i + sh)
                        } else {
                            fill
                        }
                    })
                    .collect(),
            );
            v = self.mux(n.bit(k), v, t);
        }
        let any = self.reduce_or(Value(over));
        let f = Value(vec![if left { Net::Zero } else { fill }; w]);
        self.mux(any, v, f)
    }

    /// 除算と剰余（0 の方向に切り捨て）。gowin-front の lower と同じ引き戻し法。
    fn divmod(&mut self, a: Value, b: Value, signed: bool) -> (Value, Value) {
        let w = a.width();
        if signed {
            let (sa, sb) = (a.bit(w - 1), b.bit(w - 1));
            let na = self.val(CellKind::Sub(Value::zero(w), a.clone()));
            let nb = self.val(CellKind::Sub(Value::zero(w), b.clone()));
            let ua = self.mux(sa, a, na);
            let ub = self.mux(sb, b, nb);
            let (q, r) = self.divmod(ua, ub, false);
            let sq = self.val(CellKind::Xor(sa.into(), sb.into())).bit(0);
            let nq = self.val(CellKind::Sub(Value::zero(w), q.clone()));
            let nr = self.val(CellKind::Sub(Value::zero(w), r.clone()));
            return (self.mux(sq, q, nq), self.mux(sa, r, nr));
        }
        let mut r: Vec<Net> = Vec::new();
        let mut q = vec![Net::Zero; w];
        for i in (0..w).rev() {
            let n = w - i;
            let mut t = vec![a.bit(i)];
            t.extend(r.iter().copied());
            t.truncate(n);
            t.resize(n, Net::Zero);
            let t = Value(t);
            let hi_zero = if n < w {
                let any = self.reduce_or(Value((n..w).map(|k| b.bit(k)).collect()));
                self.not1(any)
            } else {
                Net::One
            };
            let tx = Value(t.iter().copied().chain([Net::Zero]).collect());
            let bx = Value((0..n).map(|k| b.bit(k)).chain([Net::Zero]).collect());
            let dx = self.val(CellKind::Sub(tx, bx));
            let ge_lo = self.not1(dx.bit(n));
            let ge = match (hi_zero, ge_lo) {
                (Net::One, x) => x,
                (x, y) => self.val(CellKind::And(x.into(), y.into())).bit(0),
            };
            let nr = self.mux(ge, t, dx.slice(0, n));
            q[i] = ge;
            r = nr.0;
        }
        r.resize(w, Net::Zero);
        (Value(q), Value(r))
    }

    /// 語レベルのセル 1 つの出力（出力ポートの順に連結）を作る。
    fn cell(&mut self, name: &str, c: &J) -> Result<Value> {
        let typ = c["type"].as_str().unwrap_or("");
        let p = &c["parameters"];
        let ps = |k: &str| pint(&p[k]) != 0;
        let (aw, bw, yw) = (pint(&p["A_WIDTH"]) as usize, pint(&p["B_WIDTH"]) as usize, pint(&p["Y_WIDTH"]) as usize);
        let (asg, bsg) = (ps("A_SIGNED"), ps("B_SIGNED"));
        let a = self.port(c, "A");
        let b = self.port(c, "B");
        let sg = asg && bsg;
        let bool_out = |n: Net| Value::from(n).resize(yw, false);
        Ok(match typ {
            "$not" => self.val(CellKind::Not(a.resize(yw, asg))),
            "$pos" => a.resize(yw, asg),
            "$neg" => self.val(CellKind::Sub(Value::zero(yw), a.resize(yw, asg))),
            "$and" | "$or" | "$xor" | "$xnor" | "$add" | "$sub" | "$mul" => {
                let (x, y) = (a.resize(yw, sg), b.resize(yw, sg));
                match typ {
                    "$and" => self.val(CellKind::And(x, y)),
                    "$or" => self.val(CellKind::Or(x, y)),
                    "$xor" => self.val(CellKind::Xor(x, y)),
                    "$xnor" => {
                        let v = self.val(CellKind::Xor(x, y));
                        self.val(CellKind::Not(v))
                    }
                    "$add" => self.val(CellKind::Add(x, y)),
                    "$sub" => self.val(CellKind::Sub(x, y)),
                    _ => self.val(CellKind::Mul(x, y)),
                }
            }
            "$eq" | "$ne" | "$eqx" | "$nex" | "$lt" | "$le" | "$gt" | "$ge" => {
                let w = aw.max(bw).max(1);
                let (x, y) = (a.resize(w, sg), b.resize(w, sg));
                let r = match typ {
                    "$eq" | "$eqx" | "$ne" | "$nex" => self.val(CellKind::Eq(x, y)).bit(0),
                    "$lt" | "$ge" => self.val(CellKind::Lt { a: x, b: y, signed: sg }).bit(0),
                    _ => self.val(CellKind::Lt { a: y, b: x, signed: sg }).bit(0),
                };
                let r = if matches!(typ, "$ne" | "$nex" | "$ge" | "$le") { self.not1(r) } else { r };
                bool_out(r)
            }
            "$reduce_and" => bool_out(self.val(CellKind::ReduceAnd(a)).bit(0)),
            "$reduce_or" | "$reduce_bool" => bool_out(self.reduce_or(a)),
            "$reduce_xor" | "$reduce_xnor" => {
                let r = self.val(CellKind::ReduceXor(a)).bit(0);
                bool_out(if typ == "$reduce_xnor" { self.not1(r) } else { r })
            }
            "$logic_not" => {
                let r = self.reduce_or(a);
                bool_out(self.not1(r))
            }
            "$logic_and" | "$logic_or" => {
                let (x, y) = (self.reduce_or(a), self.reduce_or(b));
                let k = if typ == "$logic_and" { CellKind::And(x.into(), y.into()) } else { CellKind::Or(x.into(), y.into()) };
                bool_out(self.val(k).bit(0))
            }
            "$mux" => {
                let s = self.port(c, "S").bit(0);
                self.mux(s, a, b)
            }
            "$pmux" => {
                // 選ぶ信号は高々 1 つが 1（並列）。Veryl の case と同じく Mux の鎖にする（S[0] が最後 = 優先。1 つだけ 1 なら同じ）。
                // 合成（gowin_synth::pmux）は、この形の鎖を並列の選択に作り直す
                let w = pint(&p["WIDTH"]) as usize;
                let s = self.port(c, "S");
                let mut acc = a;
                for i in (0..s.width()).rev() {
                    acc = self.mux(s.bit(i), acc, b.slice(i * w, w));
                }
                acc
            }
            "$bmux" => {
                let w = pint(&p["WIDTH"]) as usize;
                let s = self.port(c, "S");
                let mut level: Vec<Value> = (0..a.width() / w.max(1)).map(|i| a.slice(i * w, w)).collect();
                for k in 0..s.width() {
                    level = level.chunks(2).map(|ch| self.mux(s.bit(k), ch[0].clone(), ch[1].clone())).collect();
                }
                level.into_iter().next().unwrap_or_default()
            }
            "$bwmux" => {
                // ビットごとの選択: Y[i] = S[i] ? B[i] : A[i]
                let s = self.port(c, "S");
                let ns = self.val(CellKind::Not(s.clone()));
                let x = self.val(CellKind::And(a, ns));
                let y = self.val(CellKind::And(b, s));
                self.val(CellKind::Or(x, y))
            }
            "$demux" => {
                let w = pint(&p["WIDTH"]) as usize;
                let s = self.port(c, "S");
                let mut out = Vec::new();
                for i in 0..1usize << s.width() {
                    let e = self.val(CellKind::Eq(s.clone(), Value::from_u64(i as u64, s.width()))).bit(0);
                    out.extend(self.val(CellKind::And(a.clone(), Value(vec![e; w]))).0);
                }
                Value(out)
            }
            "$shl" | "$sshl" => {
                let x = a.resize(yw, asg);
                self.barrel(x, &b, true, Net::Zero)
            }
            "$shr" | "$sshr" | "$shift" | "$shiftx" => {
                let ww = aw.max(yw);
                let x = if typ == "$shiftx" { Value(a.0.iter().copied().chain(std::iter::repeat(Net::Undef)).take(ww).collect()) } else { a.resize(ww, asg) };
                let fill = match typ {
                    "$sshr" if asg => x.bit(ww - 1),
                    "$shiftx" => Net::Undef,
                    _ => Net::Zero,
                };
                // 量が −x（x は負にならない）なら x だけ左へ（`v[i * 8 +: 8]` の書き込みを slang がこう出す。
                // 引き算 2 回と左右のシフトを作らない）
                let neg_src = self.neg_of.get(&c["connections"]["B"].to_string()).copied().filter(|n| {
                    let np = &n["parameters"];
                    let na = n["connections"]["A"].as_array().map_or(0, |v| v.len());
                    // A が符号なしか、符号ビットが 0 で、Y が A より広い（−x があふれない）
                    let nonneg = pint(&np["A_SIGNED"]) == 0 || n["connections"]["A"].as_array().and_then(|v| v.last()).is_some_and(|b| b == "0");
                    nonneg && pint(&np["Y_WIDTH"]) as usize > na && pint(&np["Y_WIDTH"]) as usize == b.width()
                });
                let r = if matches!(typ, "$shift" | "$shiftx") && bsg && let Some(n) = neg_src {
                    let x_amt = self.port(n, "A");
                    self.barrel(x, &x_amt, true, Net::Zero)
                } else if matches!(typ, "$shift" | "$shiftx") && bsg && b.width() > 0 {
                    // 量が負なら左へ
                    let neg = b.bit(b.width() - 1);
                    let right = self.barrel(x.clone(), &b, false, fill);
                    let nb = self.val(CellKind::Sub(Value::zero(b.width()), b.clone()));
                    let left = self.barrel(x, &nb, true, Net::Zero);
                    self.mux(neg, right, left)
                } else {
                    self.barrel(x, &b, false, fill)
                };
                r.slice(0, yw)
            }
            "$div" | "$mod" => {
                let w = aw.max(bw).max(1);
                let (q, r) = self.divmod(a.resize(w, sg), b.resize(w, sg), sg);
                if typ == "$div" { q.resize(yw, sg) } else { r.resize(yw, sg) }
            }
            "$dff" | "$dffe" | "$adff" | "$adffe" | "$aldff" | "$aldffe" | "$sdff" | "$sdffe" | "$sdffce" => {
                let w = pint(&p["WIDTH"]) as usize;
                let clk = self.port(c, "CLK").bit(0);
                let mut d = self.port(c, "D");
                let ce = if typ.ends_with('e') {
                    let en = self.port(c, "EN").bit(0);
                    Some(if p["EN_POLARITY"].is_null() || ps("EN_POLARITY") { en } else { self.not1(en) })
                } else {
                    None
                };
                let val = |k: &str| pbits(&p[k], w).iter().map(|b| b.unwrap_or(false)).collect::<Vec<_>>();
                let mut reset = None;
                if typ.starts_with("$adff") {
                    let net = self.port(c, "ARST").bit(0);
                    reset = Some(FfReset { net, active_high: ps("ARST_POLARITY"), asynchronous: true, value: val("ARST_VALUE") });
                } else if typ.starts_with("$aldff") {
                    // 非同期ロード（slang は非同期リセットをこれで出す）: 読み込む値が定数なら非同期リセット
                    let net = self.port(c, "ALOAD").bit(0);
                    let ad = self.port(c, "AD");
                    let Some(value) = ad.iter().map(|n| n.as_const()).collect::<Option<Vec<bool>>>() else {
                        bail!("{name}: 非同期に定数でない値を読み込む FF（{typ}）は使えない");
                    };
                    reset = Some(FfReset { net, active_high: ps("ALOAD_POLARITY"), asynchronous: true, value });
                } else if typ.starts_with("$sdff") {
                    let net = self.port(c, "SRST").bit(0);
                    let r = FfReset { net, active_high: ps("SRST_POLARITY"), asynchronous: false, value: val("SRST_VALUE") };
                    if typ == "$sdffce" {
                        // 許可のあるときだけリセット: D に含める
                        let on = if r.active_high { net } else { self.not1(net) };
                        let rv = Value(r.value.iter().map(|b| Net::from_bool(*b)).collect());
                        d = self.mux(on, d, rv);
                    } else {
                        reset = Some(r);
                    }
                }
                let posedge = ps("CLK_POLARITY");
                self.val(CellKind::Dff(FlipFlop { clk, posedge, d, ce, reset, init: None }))
            }
            "$dlatch" | "$adlatch" | "$dlatchsr" | "$sr" => bail!("{name}: ラッチ（{typ}）は使えない（always_comb で代入しない場合のある変数）"),
            _ => bail!("{name}: Yosys のセル {typ} は未対応"),
        })
    }
}

fn convert(m: &J, hier: &J, top: &str) -> Result<Design> {
    let ports = m["ports"].as_object().ok_or_else(|| anyhow!("ports がない"))?;
    let cells = m["cells"].as_object().ok_or_else(|| anyhow!("cells がない"))?;
    let netnames = m["netnames"].as_object().ok_or_else(|| anyhow!("netnames がない"))?;
    let neg_of = cells.values().filter(|c| c["type"] == "$neg").map(|c| (c["connections"]["Y"].to_string(), c)).collect();
    let mut cv = Conv { d: Design::new(top), bit: HashMap::new(), undriven: BTreeSet::new(), cells, neg_of };
    // セル（3 ステートのバッファとプリミティブの IO を除く）の出力が駆動するビット。inout のポートのビットをこれで駆動して
    // いれば（`assign pad = x;`）、いつも駆動する出力にする
    let driven: HashSet<i64> = cells
        .values()
        .filter(|c| c["type"] != "$tribuf")
        .flat_map(|c| {
            let dirs = c["port_directions"].as_object();
            c["connections"]
                .as_object()
                .into_iter()
                .flatten()
                .filter(move |(pn, _)| dirs.and_then(|d| d.get(*pn)).and_then(|v| v.as_str()) == Some("output"))
                .flat_map(|(_, b)| b.as_array().cloned().unwrap_or_default())
        })
        .filter_map(|b| b.as_i64())
        .collect();
    // 入力と inout のポート（inout はパッドから読む値）
    for (pname, p) in ports {
        let bits = p["bits"].as_array().cloned().unwrap_or_default();
        let v = match p["direction"].as_str() {
            Some("input") => cv.d.add_input(pname, bits.len()),
            Some("inout") => cv.d.add_inout(pname, bits.len()),
            _ => continue,
        };
        let inout = p["direction"] == "inout";
        for (j, b) in bits.iter().enumerate() {
            if let Some(id) = b.as_i64()
                && !(inout && driven.contains(&id))
            {
                cv.bit.insert(id, v.bit(j));
            }
        }
    }
    // 1. 出力のビットを決める（語レベルのセルは仮配線の Buf、プリミティブとメモリはセルそのもの）
    let mut todo: Vec<(&str, &J, CellId)> = Vec::new();
    let mut tribufs: Vec<&J> = Vec::new();
    let mut ignored = 0;
    for (cname, c) in cells {
        let typ = c["type"].as_str().unwrap_or("");
        if IGNORED.contains(&typ) {
            ignored += (typ != "$scopeinfo") as usize;
            continue;
        }
        if typ == "$tribuf" {
            // Y が inout のポートならパッドの値のまま。出力のポート（と中の配線）は、出す値として A を読む
            tribufs.push(c);
            continue;
        }
        let name = cname.trim_start_matches('\\').trim_start_matches("$flatten\\").to_string();
        let conns = c["connections"].as_object().ok_or_else(|| anyhow!("{cname}: connections がない"))?;
        let dirs = c["port_directions"].as_object();
        let outs: Vec<(String, usize)> = conns
            .iter()
            .filter(|(pn, _)| dirs.and_then(|d| d.get(*pn)).and_then(|v| v.as_str()) == Some("output"))
            .map(|(pn, b)| (pn.clone(), b.as_array().map_or(0, |a| a.len())))
            .collect();
        let id = if typ == "$mem_v2" {
            let p = &c["parameters"];
            let memid = p["MEMID"].as_str().unwrap_or(cname).trim_start_matches('\\').trim_start_matches("$memory\\").to_string();
            let (width, depth, nr) = (pint(&p["WIDTH"]) as usize, pint(&p["SIZE"]) as usize, pint(&p["RD_PORTS"]) as usize);
            let reads = (0..nr)
                .map(|_| wir::MemRead { clk: None, posedge: true, en: Net::One, addr: Value::default(), transparent: false, reset: None })
                .collect();
            let mem = wir::Memory { name: memid.clone(), width, depth, init: None, writes: vec![], reads };
            cv.d.add_named(CellKind::Mem(Box::new(mem)), memid)
        } else if typ.starts_with('$') {
            let w: usize = outs.iter().map(|(_, w)| w).sum();
            cv.d.add_named(CellKind::Buf(Value::undef(w)), name.clone())
        } else {
            let params = p_map(&c["parameters"]);
            cv.d.add_named(CellKind::Target { prim: typ.to_string(), params, inputs: vec![], outputs: outs.clone() }, name.clone())
        };
        let y = cv.d.output(id);
        let mut off = 0;
        for (pn, w) in &outs {
            for (j, b) in conns[pn].as_array().unwrap().iter().enumerate() {
                if let Some(bid) = b.as_i64() {
                    cv.bit.insert(bid, y.bit(off + j));
                }
            }
            off += w;
        }
        todo.push((cname, c, id));
    }
    // 3 ステートのバッファ: まだ決まっていない Y（出力のポート・中の配線）は A の値
    let mut tri: HashMap<i64, (Net, Net)> = HashMap::new();
    let tri_placeholders: Vec<(Value, &J)> = tribufs
        .iter()
        .map(|c| {
            let ys = c["connections"]["Y"].as_array().cloned().unwrap_or_default();
            let ph = cv.d.add_value(CellKind::Buf(Value::undef(ys.len())));
            for (j, b) in ys.iter().enumerate() {
                if let Some(bid) = b.as_i64() {
                    cv.bit.entry(bid).or_insert(ph.bit(j));
                }
            }
            (ph, *c)
        })
        .collect();
    // 2. 中身を作る
    // 双方向の差動バッファ（TLVDS_IOBUF・ELVDS_IOBUF）。IO・IOB はトップの inout ポートに直接つなぐ
    let mut diff_iobufs: Vec<&J> = Vec::new();
    // 片側の IOBUF: O はパッドの値、パッドは I と OEN の 3 ステート（あとで IO バッファを入れる）
    let mut iobufs: Vec<&J> = Vec::new();
    for (cname, c, id) in todo {
        let typ = c["type"].as_str().unwrap_or("");
        if typ == "IOBUF" {
            let v = cv.bits(&c["connections"]["IO"]);
            if v.width() != 1 || !matches!(v.bit(0), Net::Cell(i, _) if matches!(cv.d.cells[i.index()].kind, CellKind::Input { .. })) {
                bail!("{cname}（IOBUF）: IO はトップの inout ポートの 1 ビットに直接つなぐ");
            }
            cv.d.cells[id.index()].kind = CellKind::Buf(v);
            iobufs.push(c);
            continue;
        }
        if typ == "$mem_v2" {
            let mut vals: HashMap<String, Value> = HashMap::new();
            for k in ["WR_CLK", "WR_EN", "WR_ADDR", "WR_DATA", "RD_CLK", "RD_EN", "RD_ADDR", "RD_ARST", "RD_SRST"] {
                let v = cv.port(c, k);
                vals.insert(k.to_string(), v);
            }
            let get = |k: &str| -> Result<Value> { vals.get(k).cloned().ok_or_else(|| anyhow!("$mem_v2 の {k} がない")) };
            let mem = mem_ports(c, &get)?;
            let CellKind::Mem(old) = &mut cv.d.cells[id.index()].kind else { unreachable!() };
            let name = old.name.clone();
            **old = wir::Memory { name, ..mem };
        } else if typ.starts_with('$') {
            let v = cv.cell(cname, c)?;
            cv.d.cells[id.index()].kind = CellKind::Buf(v);
        } else {
            let dirs = c["port_directions"].as_object();
            let mut ins = Vec::new();
            for (pn, b) in c["connections"].as_object().unwrap() {
                match dirs.and_then(|d| d.get(pn)).and_then(|v| v.as_str()) {
                    Some("output") => {}
                    Some("input") => {
                        // つないでいない入力（slang は x でつなぐ）は外す（Veryl から通したときと同じ）
                        let v = cv.bits(b);
                        if v.iter().any(|n| *n != Net::Undef) {
                            ins.push((pn.clone(), v));
                        }
                    }
                    Some("inout") if matches!(typ, "TLVDS_IOBUF" | "ELVDS_IOBUF") && matches!(pn.as_str(), "IO" | "IOB") => {
                        // 入力としてパッドから読む値をつなぐ（IO バッファを入れると、P・N の IOBUF の O になる）
                        let v = cv.bits(b);
                        if v.width() != 1 || !matches!(v.bit(0), Net::Cell(i, _) if matches!(cv.d.cells[i.index()].kind, CellKind::Input { .. })) {
                            bail!("{cname}（{typ}）: {pn} はトップの inout ポートの 1 ビットに直接つなぐ");
                        }
                        ins.push((pn.clone(), v));
                        if pn == "IO" {
                            diff_iobufs.push(c);
                        }
                    }
                    other => bail!("{cname}（{typ}）: ポート {pn} の向き {other:?} は未対応（inout のプリミティブはトップの inout に直接つなぐ）"),
                }
            }
            if let CellKind::Target { inputs, .. } = &mut cv.d.cells[id.index()].kind {
                *inputs = ins;
            }
        }
    }
    for (ph, c) in tri_placeholders {
        let a = cv.port(c, "A");
        let en = cv.port(c, "EN").bit(0);
        let ys = c["connections"]["Y"].as_array().cloned().unwrap_or_default();
        for (j, b) in ys.iter().enumerate() {
            if let Some(bid) = b.as_i64() {
                tri.insert(bid, (a.bit(j), en));
            }
        }
        let id = match ph.bit(0) {
            Net::Cell(id, _) => id,
            _ => unreachable!(),
        };
        cv.d.cells[id.index()].kind = CellKind::Buf(a);
    }
    for c in iobufs {
        let i = cv.port(c, "I").bit(0);
        let oen = cv.port(c, "OEN").bit(0);
        let oe = cv.d.add_value(CellKind::Not(Value::from(oen))).bit(0);
        if let Some(bid) = c["connections"]["IO"][0].as_i64()
            && tri.insert(bid, (i, oe)).is_some()
        {
            bail!("IO のパッドを 2 か所から駆動している");
        }
    }
    // 双方向の差動バッファ: P・N のパッドを I と OEN の 3 ステートにする（N 側の値は合成で外す）
    for c in diff_iobufs {
        let i = cv.port(c, "I").bit(0);
        let oen = cv.port(c, "OEN").bit(0);
        let oe = cv.d.add_value(CellKind::Not(Value::from(oen))).bit(0);
        for pn in ["IO", "IOB"] {
            if let Some(bid) = c["connections"][pn][0].as_i64() {
                if tri.insert(bid, (i, oe)).is_some() {
                    bail!("{pn} のパッドを 2 か所から駆動している");
                }
            }
        }
    }
    // 初期値（Q の配線の init 属性）
    let mut init: HashMap<i64, bool> = HashMap::new();
    for n in netnames.values() {
        if let Some(s) = n["attributes"]["init"].as_str() {
            let bits = n["bits"].as_array().cloned().unwrap_or_default();
            for (b, ch) in bits.iter().zip(s.chars().rev()) {
                if let (Some(id), '0' | '1') = (b.as_i64(), ch) {
                    init.insert(id, ch == '1');
                }
            }
        }
    }
    if !init.is_empty() {
        let by_net: HashMap<Net, bool> = init.iter().filter_map(|(id, v)| cv.bit.get(id).map(|n| (*n, *v))).collect();
        // Buf（仮配線）の出力のビットごとに、もとの FF のビットへ。Yosys は FF をまとめたり分けたりするので、Buf と FF の
        // ビットの並びは同じとは限らない（`logic [3:0] rs = 4'hf;` の FF が 1 ビットずつに分かれていて、初期値が消えていた）
        let mut sets: Vec<(CellId, usize, bool)> = Vec::new();
        for i in 0..cv.d.cells.len() {
            let CellKind::Buf(v) = &cv.d.cells[i].kind else { continue };
            for (j, n) in v.iter().enumerate() {
                if let Net::Cell(ff, k) = *n
                    && matches!(cv.d.cells[ff.index()].kind, CellKind::Dff(_))
                    && let Some(&b) = by_net.get(&Net::Cell(CellId(i as u32), j as u32)).or_else(|| by_net.get(n))
                {
                    sets.push((ff, k as usize, b));
                }
            }
        }
        for (ff, k, b) in sets {
            if let CellKind::Dff(f) = &mut cv.d.cells[ff.index()].kind {
                let w = f.d.width();
                let init = f.init.get_or_insert_with(|| vec![false; w]);
                if k < w {
                    init[k] = b;
                }
            }
        }
    }
    // 出力と inout のポート
    for (pname, p) in ports {
        let dir = p["direction"].as_str().unwrap_or("");
        if dir == "input" {
            continue;
        }
        let bits = p["bits"].as_array().cloned().unwrap_or_default();
        let is_tri = bits.iter().any(|b| b.as_i64().is_some_and(|id| tri.contains_key(&id)));
        let mut data = Vec::new();
        let mut oe = Vec::new();
        for b in &bits {
            match b.as_i64().and_then(|id| tri.get(&id)) {
                Some((a, e)) => {
                    data.push(*a);
                    oe.push(*e);
                }
                None if dir == "inout" && !b.as_i64().is_some_and(|id| driven.contains(&id)) => {
                    data.push(Net::Undef);
                    oe.push(Net::Zero);
                }
                None => {
                    data.push(cv.net(b));
                    oe.push(Net::One);
                }
            }
        }
        if dir == "inout" {
            let port = cv.d.ports.iter().position(|x| x.name == *pname).unwrap();
            cv.d.set_tristate(port, Value(data), Value(oe));
        } else if is_tri {
            cv.d.add_output(pname, Value::undef(bits.len()));
            let port = cv.d.ports.len() - 1;
            cv.d.set_tristate(port, Value(data), Value(oe));
        } else {
            cv.d.add_output(pname, Value(data));
        }
    }
    let undriven = cv.undriven.len();
    // 名前（ポートの名前はもう入っている）
    for (n, v) in netnames {
        if v["hide_name"].as_i64() == Some(1) || cv.d.names.contains_key(n) {
            continue;
        }
        let bits = v["bits"].clone();
        let val = cv.bits(&bits);
        cv.d.names.insert(n.clone(), val);
    }
    // インスタンスと、その入力ポートの名前
    for (cname, c) in cv.cells {
        if c["type"].as_str() != Some("$scopeinfo") || c["parameters"]["TYPE"].as_str() != Some("module") {
            continue;
        }
        let inst = cname.trim_start_matches('\\').to_string();
        let a = &c["attributes"];
        // read_verilog は module_hdlname に元の名前、slang は module が「名前$インスタンス」
        let module = match (a["module_hdlname"].as_str(), a["module"].as_str()) {
            (Some(h), _) => h.to_string(),
            (None, Some(m)) => m.split('$').next().filter(|x| !x.is_empty()).unwrap_or(m).to_string(),
            _ => "?".to_string(),
        };
        if let Some(mp) = a["module"].as_str().and_then(|k| hier[k]["ports"].as_object()) {
            for (pn, pp) in mp {
                if pp["direction"].as_str() == Some("input") {
                    let full = format!("{inst}.{pn}");
                    if cv.d.names.contains_key(&full) {
                        cv.d.inner_inputs.insert(full);
                    }
                }
            }
        }
        cv.d.instances.insert(inst, module);
    }
    if ignored > 0 {
        log::info!("SV: 検査のセル（$assert など）{ignored} 個を捨てた");
    }
    // 回路で使う配線に駆動がなければ x（名前だけの配線は数えない）
    if undriven > 0 {
        eprintln!("SV: 駆動のない配線のビットが {undriven} 本ある（x とする）");
    }
    let mut d = cv.d;
    wir::clean::clean(&mut d);
    trim_unused_msbs(&mut d);
    wir::clean::clean(&mut d);
    Ok(d)
}

/// 和・差・積・ビット演算・Mux の出力の、使わない上位のビットを切る（入力も同じ幅に切る。下位のビットは入力の下位だけで
/// 決まる）。SV の式は文脈の幅（`acc + a * b` を 36 ビットの FF に入れても 64 ビットなど）で来るが、Veryl からは使う幅で来る。
/// 合成の積和の認識（同じ幅の和の木、54 ビットまで）などは Veryl の形を前提にしているので、それに合わせる。
/// 変わらなくなるまで繰り返す（切った演算の入力の演算も使う幅が減る）。名前だけが使う上位のビットは x にする。
fn trim_unused_msbs(d: &mut Design) {
    for _ in 0..64 {
        let mut used: HashMap<CellId, usize> = HashMap::new();
        let mut f = |n: Net| {
            if let Net::Cell(c, b) = n {
                let e = used.entry(c).or_default();
                *e = (*e).max(b as usize + 1);
            }
        };
        for c in &d.cells {
            c.kind.for_each_input(&mut f);
        }
        for v in d.outputs.values() {
            v.iter().for_each(|n| f(*n));
        }
        let mut cut: HashMap<CellId, usize> = HashMap::new();
        for (i, c) in d.cells.iter_mut().enumerate() {
            let id = CellId(i as u32);
            let u = used.get(&id).copied().unwrap_or(0);
            let w = match &c.kind {
                CellKind::Add(a, _) | CellKind::Sub(a, _) | CellKind::Mul(a, _) => a.width(),
                CellKind::And(a, _) | CellKind::Or(a, _) | CellKind::Xor(a, _) | CellKind::Not(a) => a.width(),
                CellKind::Mux { f, .. } => f.width(),
                _ => continue,
            };
            if u == 0 || u >= w {
                continue;
            }
            let t = |v: &Value| v.slice(0, u);
            c.kind = match &c.kind {
                CellKind::Add(a, b) => CellKind::Add(t(a), t(b)),
                CellKind::Sub(a, b) => CellKind::Sub(t(a), t(b)),
                CellKind::Mul(a, b) => CellKind::Mul(t(a), t(b)),
                CellKind::And(a, b) => CellKind::And(t(a), t(b)),
                CellKind::Or(a, b) => CellKind::Or(t(a), t(b)),
                CellKind::Xor(a, b) => CellKind::Xor(t(a), t(b)),
                CellKind::Not(a) => CellKind::Not(t(a)),
                CellKind::Mux { sel, f, t: tv } => CellKind::Mux { sel: *sel, f: t(f), t: t(tv) },
                _ => unreachable!(),
            };
            cut.insert(id, u);
        }
        if cut.is_empty() {
            return;
        }
        for v in d.names.values_mut() {
            for n in v.0.iter_mut() {
                if let Net::Cell(c, b) = *n
                    && cut.get(&c).is_some_and(|u| b as usize >= *u)
                {
                    *n = Net::Undef;
                }
            }
        }
    }
}

fn p_map(p: &J) -> std::collections::BTreeMap<String, wir::Param> {
    p.as_object().map(|p| p.iter().map(|(k, v)| (k.clone(), param_of(v))).collect()).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn string_params_typed() {
        let t = "    parameter FCLKIN = \"100.0\",\n    parameter IDIV_SEL = 1,\nparameter RESET_MODE = \"SYNC\";\n    parameter [1:0] X = 2'b00,\n";
        assert_eq!(
            string_params(t),
            "    parameter string FCLKIN = \"100.0\",\n    parameter IDIV_SEL = 1,\nparameter string RESET_MODE = \"SYNC\";\n    parameter [1:0] X = 2'b00,\n"
        );
    }
    use serde_json::json;

    /// slang の形の非同期リセット（`$aldff`、読み込む値が定数）と、文脈の幅（8 ビット）で来る和の上位の切り捨て。
    #[test]
    fn convert_ff_and_trim() {
        let m = json!({
            "ports": {
                "clk": {"direction": "input", "bits": [2]},
                "rst": {"direction": "input", "bits": [3]},
                "a": {"direction": "input", "bits": [4, 5, 6, 7]},
                "q": {"direction": "output", "bits": [20, 21, 22, 23]}
            },
            "cells": {
                "$add$1": {"type": "$add",
                    "parameters": {"A_SIGNED": "0", "B_SIGNED": "0", "A_WIDTH": "100", "B_WIDTH": "1000", "Y_WIDTH": "1000"},
                    "port_directions": {"A": "input", "B": "input", "Y": "output"},
                    "connections": {"A": [4, 5, 6, 7], "B": [20, 21, 22, 23, "0", "0", "0", "0"], "Y": [10, 11, 12, 13, 14, 15, 16, 17]}},
                "r": {"type": "$aldff",
                    "parameters": {"WIDTH": "100", "CLK_POLARITY": "1", "ALOAD_POLARITY": "0"},
                    "port_directions": {"CLK": "input", "ALOAD": "input", "AD": "input", "D": "input", "Q": "output"},
                    "connections": {"CLK": [2], "ALOAD": [3], "AD": ["1", "0", "1", "0"], "D": [10, 11, 12, 13], "Q": [20, 21, 22, 23]}},
                "u_sub": {"type": "$scopeinfo", "parameters": {"TYPE": "module"},
                    "attributes": {"module": "Sub$top.u_sub"}, "port_directions": {}, "connections": {}}
            },
            "netnames": {
                "sum": {"hide_name": 0, "bits": [10, 11, 12, 13, 14, 15, 16, 17], "attributes": {}},
                "r": {"hide_name": 0, "bits": [20, 21, 22, 23], "attributes": {"init": "0101"}}
            }
        });
        let d = convert(&m, &json!({}), "top").unwrap();
        let st = d.stats();
        assert_eq!(st.get("Dff"), Some(&1));
        assert_eq!(st.get("Add"), Some(&1));
        for c in &d.cells {
            match &c.kind {
                CellKind::Dff(ff) => {
                    let r = ff.reset.as_ref().unwrap();
                    assert!(r.asynchronous && !r.active_high);
                    assert_eq!(r.value, vec![true, false, true, false]);
                    assert_eq!(ff.init, Some(vec![true, false, true, false]));
                }
                // 和は FF が使う下位 4 ビットだけになる
                CellKind::Add(a, _) => assert_eq!(a.width(), 4),
                _ => {}
            }
        }
        assert_eq!(d.instances.get("u_sub").map(String::as_str), Some("Sub"));
    }

    #[test]
    fn blocks_and_specify() {
        let t = "// x\nmodule A (input a);\n specify (a => b) = 1; endspecify\nendmodule\nmodule B #(parameter P = 1) ();\nendmodule\n";
        let b = module_blocks(t);
        assert_eq!(b.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>(), ["A", "B"]);
        let s = strip_specify(b[0].1);
        assert!(!s.contains("specify") && s.contains("endmodule"));
    }
}
