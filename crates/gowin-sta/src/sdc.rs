//! SDC のうち `create_clock`・`create_generated_clock`・`set_clock_groups`、クロックどうしの `set_false_path`
//! （`-from [get_clocks …]`・`-to [get_clocks …]`）と、FF から出る経路を外す `set_false_path -from [get_pins {…/Q}]`
//! （[`false_path_froms`]）、`set_multicycle_path`（クロックの組か、片側の FF）、両側を FF で指定した `set_false_path`・
//! `set_multicycle_path`（[`Sdc::reg_pairs`]）を読む。`report_*` は読み飛ばし、ほかの
//! コマンドは警告して無視する（無視しても、見る経路が増えるだけで、制約を緩めることはない）。
//!
//! 関係のあるクロック（同じ源から PLL・CLKDIV などで作ったもの）をまたぐ経路は、端の間隔の最小で検査する
//! （[`crate::pnr::PnrTiming::analyze`]）。`set_clock_groups` で別のグループにしたクロックどうしと、
//! `set_false_path` で外したクロックの組は検査しない。

use std::collections::HashMap;
use std::ops::{Deref, DerefMut};

use anyhow::{Result, anyhow, bail};

pub use crate::graph::{Multi, PathExc};

/// SDC の対象（`get_ports`・`get_nets`・`get_pins` と裸の名前）。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Object {
    Port(String),
    /// 本ツールのネットの名前（`/` を `.` にしたもの）。
    Net(String),
    /// 公式ツールのピンの名前（`inst/sub/CLKOUT0`）。
    Pin(String),
    /// `get_*` のない名前（ポートかネット）。
    Name(String),
}

/// `create_generated_clock`。周期 = 源の周期 × divide_by / multiply_by。
#[derive(Clone, Debug)]
pub struct Generated {
    pub name: String,
    pub source: Object,
    pub target: Object,
    pub mul: i64,
    pub div: i64,
    pub invert: bool,
    pub line: usize,
}

/// `set_clock_groups` の 1 行。グループが 1 つなら、そのクロックとほかのすべてのクロックが別。
#[derive(Clone, Debug)]
pub struct ClockGroups {
    pub line: usize,
    pub groups: Vec<Vec<String>>,
}

/// `set_multicycle_path` の片側（`-from`・`-to`）。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum McEnd {
    /// 指定なし（すべて）。
    Any,
    /// `get_clocks` のクロックの名前。
    Clocks(Vec<String>),
    /// FF（`get_pins`・`get_cells`・`get_regs` か裸の名前。公式ツールの名前のパターン）。
    Regs(Vec<String>),
}

/// `set_multicycle_path`（同じ -from・-to の `-setup` と `-hold` をまとめたもの）。
#[derive(Clone, Debug)]
pub struct Multicycle {
    pub line: usize,
    pub from: McEnd,
    pub to: McEnd,
    pub m: Multi,
}

/// SDC の制約。[`Deref`] で `create_clock` の周期の表（上位ポートまたはネットの名前 → 周期 ps）になる。
#[derive(Clone, Debug, Default)]
pub struct Sdc {
    pub periods: HashMap<String, i64>,
    /// `create_clock` の (クロックの名前, 周期の表のキー)。
    pub names: Vec<(String, String)>,
    pub generated: Vec<Generated>,
    pub groups: Vec<ClockGroups>,
    /// `set_false_path -from [get_clocks a] -to [get_clocks b]` の (from, to)。空はすべてのクロック。
    pub false_clocks: Vec<(Vec<String>, Vec<String>)>,
    pub multicycles: Vec<Multicycle>,
    /// `set_false_path -from [get_regs a] -to [get_regs b]`（両側を FF で指定したもの）の (行, from, to)。
    pub false_regs: Vec<(usize, Vec<String>, Vec<String>)>,
}

impl Deref for Sdc {
    type Target = HashMap<String, i64>;
    fn deref(&self) -> &Self::Target {
        &self.periods
    }
}

impl DerefMut for Sdc {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.periods
    }
}

impl Sdc {
    /// ほかのファイルの制約を足す。
    pub fn extend(&mut self, o: Sdc) {
        self.periods.extend(o.periods);
        self.names.extend(o.names);
        self.generated.extend(o.generated);
        self.groups.extend(o.groups);
        self.false_clocks.extend(o.false_clocks);
        self.multicycles.extend(o.multicycles);
        self.false_regs.extend(o.false_regs);
    }

    /// クロックの名前の集まり `a`・`b` が `set_clock_groups`・`set_false_path` で切り離されているか（a → b の向き）。
    pub fn excluded(&self, a: &[String], b: &[String]) -> bool {
        let hit = |pats: &[String], names: &[String]| pats.iter().any(|p| names.iter().any(|n| glob_match(p, n)));
        for g in &self.groups {
            let ia = g.groups.iter().position(|x| hit(x, a));
            let ib = g.groups.iter().position(|x| hit(x, b));
            match (ia, ib) {
                (Some(i), Some(j)) if i != j => return true,
                (Some(_), None) | (None, Some(_)) if g.groups.len() == 1 => return true,
                _ => {}
            }
        }
        self.false_clocks.iter().any(|(f, t)| (f.is_empty() || hit(f, a)) && (t.is_empty() || hit(t, b)))
    }
}

impl Sdc {
    /// クロックの名前の集まり `a` → `b` の経路の `set_multicycle_path`（クロックで指定したもの。後の行が勝つ）。
    pub fn clock_multi(&self, a: &[String], b: &[String]) -> Option<Multi> {
        let hit = |e: &McEnd, names: &[String]| match e {
            McEnd::Any => true,
            McEnd::Clocks(ps) => ps.iter().any(|p| names.iter().any(|n| glob_match(p, n))),
            McEnd::Regs(_) => false,
        };
        self.multicycles.iter().rev().find(|x| hit(&x.from, a) && hit(&x.to, b)).map(|x| x.m)
    }

    /// FF で指定した `set_multicycle_path`:（行, -from か, パターン, 倍率）。
    pub fn reg_multis(&self) -> Vec<(usize, bool, &[String], Multi)> {
        self.multicycles
            .iter()
            .filter_map(|x| match (&x.from, &x.to) {
                (McEnd::Regs(_), McEnd::Regs(_)) => None,
                (McEnd::Regs(p), _) => Some((x.line, true, p.as_slice(), x.m)),
                (_, McEnd::Regs(p)) => Some((x.line, false, p.as_slice(), x.m)),
                _ => None,
            })
            .collect()
    }

    /// 両側を FF で指定した例外（`set_false_path` と `set_multicycle_path`）:（行, -from のパターン, -to のパターン, 中身）。
    /// 行の順（後の行が勝つ）。
    pub fn reg_pairs(&self) -> Vec<(usize, &[String], &[String], PathExc)> {
        let mut v: Vec<_> = self
            .multicycles
            .iter()
            .filter_map(|x| match (&x.from, &x.to) {
                (McEnd::Regs(f), McEnd::Regs(t)) => Some((x.line, f.as_slice(), t.as_slice(), PathExc::Multi(x.m))),
                _ => None,
            })
            .chain(self.false_regs.iter().map(|(l, f, t)| (*l, f.as_slice(), t.as_slice(), PathExc::False)))
            .collect();
        v.sort_by_key(|x| x.0);
        v
    }
}

/// `set_multicycle_path` の 1 行を読んで `res` に足す（同じ -from・-to の行とまとめる）。
fn multicycle(res: &mut Sdc, t: &[&str], line: usize) -> Result<()> {
    let (mut from, mut to) = (McEnd::Any, McEnd::Any);
    let (mut setup, mut hold, mut start, mut n) = (false, false, false, None);
    let int = |s: &str| s.parse::<i64>().ok();
    let mut i = 1;
    while i < t.len() {
        match t[i] {
            "-setup" | "-hold" => {
                if t[i] == "-setup" { setup = true } else { hold = true }
                if let Some(v) = t.get(i + 1).and_then(|s| int(s)) {
                    n = Some(v);
                    i += 1;
                }
                i += 1;
            }
            "-start" => {
                start = true;
                i += 1;
            }
            "-end" => i += 1,
            "-from" | "-to" => {
                let mut j = i + 1;
                let kind = t.get(j).copied().unwrap_or("");
                let clocks = kind == "get_clocks";
                if matches!(kind, "get_clocks" | "get_pins" | "get_cells" | "get_regs") {
                    j += 1;
                }
                let mut v = Vec::new();
                while let Some(&x) = t.get(j) {
                    // 最後の数は倍率
                    if x.starts_with('-') || (j == t.len() - 1 && int(x).is_some()) {
                        break;
                    }
                    v.push(x.to_string());
                    j += 1;
                }
                if v.is_empty() {
                    bail!("SDC {line} 行目: {} の対象がない", t[i]);
                }
                let e = if clocks { McEnd::Clocks(v) } else { McEnd::Regs(v) };
                if t[i] == "-from" { from = e } else { to = e }
                i = j;
            }
            x if int(x).is_some() => {
                n = int(x);
                i += 1;
            }
            o => bail!("SDC {line} 行目: set_multicycle_path の {o} は扱わない（-setup・-hold・-start・-end・-from・-to だけ）"),
        }
    }
    let n = n.ok_or_else(|| anyhow!("SDC {line} 行目: set_multicycle_path の倍率がない"))?;
    if matches!((&from, &to), (McEnd::Regs(_), McEnd::Clocks(_)) | (McEnd::Clocks(_), McEnd::Regs(_))) {
        eprintln!("警告: SDC {line} 行目: set_multicycle_path の FF とクロックを混ぜた指定は扱わない。無視する");
        return Ok(());
    }
    if !hold {
        setup = true;
    }
    if (setup && n < 1) || n < 0 {
        bail!("SDC {line} 行目: set_multicycle_path の倍率 {n}");
    }
    let idx = match res.multicycles.iter().position(|x| x.from == from && x.to == to) {
        Some(k) => k,
        None => {
            res.multicycles.push(Multicycle { line, from, to, m: Multi::default() });
            res.multicycles.len() - 1
        }
    };
    let m = &mut res.multicycles[idx].m;
    if setup {
        m.setup = n;
        m.start = start;
    } else {
        m.hold = n;
    }
    Ok(())
}

/// 対象の指定（`get_ports x` など。`[`・`]`・`{`・`}` は外してある）を `t[i..]` から 1 つ読む。読んだ語の数も返す。
fn object(t: &[&str], i: usize) -> Option<(Object, usize)> {
    let name = |k: usize| t.get(i + k).filter(|s| !s.starts_with('-')).map(|s| s.to_string());
    match *t.get(i)? {
        "get_ports" => Some((Object::Port(name(1)?), 2)),
        // 階層の区切りは公式ツールの SDC では `/`、本ツールのネットの名前では `.`
        "get_nets" => Some((Object::Net(name(1)?.replace('/', ".")), 2)),
        "get_pins" => Some((Object::Pin(name(1)?), 2)),
        s if !s.starts_with('-') => Some((Object::Name(s.to_string()), 1)),
        _ => None,
    }
}

/// `-from`・`-to` などの後ろの `get_clocks a b …`（または裸の名前）。
fn clock_list(t: &[&str], mut i: usize) -> (Vec<String>, usize) {
    let mut v = Vec::new();
    while let Some(&s) = t.get(i) {
        if s.starts_with('-') {
            break;
        }
        if s != "get_clocks" {
            v.push(s.to_string());
        }
        i += 1;
    }
    (v, i)
}

/// SDC を読む。
pub fn parse(src: &str) -> Result<Sdc> {
    let mut res = Sdc::default();
    for (ln, line) in src.lines().enumerate() {
        let line = line.split('#').next().unwrap_or("").split("//").next().unwrap_or("").trim().trim_end_matches(';');
        if line.is_empty() {
            continue;
        }
        let sp = line.replace(['[', ']', '{', '}'], " ");
        let t: Vec<&str> = sp.split_whitespace().collect();
        if t[0].starts_with("report_") {
            continue;
        }
        if t[0] == "set_clock_groups" {
            // -group ごとのクロックの名前（get_clocks の引数と、裸の名前）。-name・-asynchronous などは除く
            let mut groups: Vec<Vec<String>> = Vec::new();
            let mut i = 1;
            while i < t.len() {
                match t[i] {
                    "-name" => i += 2,
                    "-group" => {
                        let (v, j) = clock_list(&t, i + 1);
                        groups.push(v);
                        i = j;
                    }
                    _ => i += 1,
                }
            }
            res.groups.push(ClockGroups { line: ln + 1, groups });
            continue;
        }
        if t[0] == "set_false_path" && from_only(&t).is_some() {
            continue;
        }
        if t[0] == "set_false_path" && !t.iter().any(|s| *s == "get_clocks") {
            // 両側を FF で指定したもの
            match reg_ends(&t) {
                Some((f, to)) if !f.is_empty() && !to.is_empty() => res.false_regs.push((ln + 1, f, to)),
                _ => eprintln!(
                    "警告: SDC {} 行目: set_false_path の FF の指定は -from だけか、-from と -to の両方だけを扱う。無視する",
                    ln + 1
                ),
            }
            continue;
        }
        if t[0] == "set_false_path" && t.iter().any(|s| *s == "get_clocks") {
            // クロックどうし（-from・-to の両方か片方。ほかの対象と混ぜたものは扱わない）
            let (mut from, mut to, mut ok) = (Vec::new(), Vec::new(), true);
            let mut i = 1;
            while i < t.len() {
                match t[i] {
                    "-from" | "-to" if t.get(i + 1) == Some(&"get_clocks") => {
                        let (v, j) = clock_list(&t, i + 1);
                        if t[i] == "-from" { from = v } else { to = v }
                        i = j;
                    }
                    _ => {
                        ok = false;
                        break;
                    }
                }
            }
            if ok && !(from.is_empty() && to.is_empty()) {
                res.false_clocks.push((from, to));
            } else {
                eprintln!("警告: SDC {} 行目: set_false_path は -from・-to の get_clocks だけ（または -from の get_pins だけ）を扱う。無視する", ln + 1);
            }
            continue;
        }
        if t[0] == "set_multicycle_path" {
            multicycle(&mut res, &t, ln + 1)?;
            continue;
        }
        if t[0] == "create_generated_clock" {
            let (mut name, mut source, mut target, mut mul, mut div, mut invert) = (None, None, None, 1i64, 1i64, false);
            let mut i = 1;
            while i < t.len() {
                let num = |k: usize| t.get(i + k).and_then(|v| v.parse::<i64>().ok()).filter(|v| *v > 0);
                match t[i] {
                    "-name" => {
                        name = t.get(i + 1).map(|s| s.to_string());
                        i += 2;
                    }
                    "-source" => {
                        let (o, k) = object(&t, i + 1).ok_or_else(|| anyhow!("SDC {} 行目: -source の対象がない", ln + 1))?;
                        source = Some(o);
                        i += 1 + k;
                    }
                    "-master_clock" => i += 2,
                    "-multiply_by" => {
                        mul = num(1).ok_or_else(|| anyhow!("SDC {} 行目: -multiply_by の値", ln + 1))?;
                        i += 2;
                    }
                    "-divide_by" => {
                        div = num(1).ok_or_else(|| anyhow!("SDC {} 行目: -divide_by の値", ln + 1))?;
                        i += 2;
                    }
                    "-invert" => {
                        invert = true;
                        i += 1;
                    }
                    "-add" | "-combinational" => i += 1,
                    o if o.starts_with('-') => bail!("SDC {} 行目: create_generated_clock の {o} は扱わない（-source・-multiply_by・-divide_by・-invert だけ）", ln + 1),
                    _ => {
                        let (o, k) = object(&t, i).ok_or_else(|| anyhow!("SDC {} 行目: 対象を読めない", ln + 1))?;
                        target = Some(o);
                        i += k;
                    }
                }
            }
            let source = source.ok_or_else(|| anyhow!("SDC {} 行目: -source がない", ln + 1))?;
            let target = target.ok_or_else(|| anyhow!("SDC {} 行目: 対象がない", ln + 1))?;
            let name = name.unwrap_or_else(|| match &target {
                Object::Port(s) | Object::Net(s) | Object::Pin(s) | Object::Name(s) => s.clone(),
            });
            res.generated.push(Generated { name, source, target, mul, div, invert, line: ln + 1 });
            continue;
        }
        if t[0] != "create_clock" {
            eprintln!("警告: SDC {} 行目: {} は無視する", ln + 1, t[0]);
            continue;
        }
        let mut period = None;
        let mut waveform = None;
        let mut name = None;
        let mut target = None;
        let mut i = 1;
        while i < t.len() {
            match t[i] {
                "-period" => {
                    period = t.get(i + 1).and_then(|v| v.parse::<f64>().ok());
                    i += 2;
                }
                "-name" => {
                    name = t.get(i + 1).map(|s| s.to_string());
                    i += 2;
                }
                "-waveform" => {
                    let v = |k: usize| t.get(i + k).and_then(|v| v.parse::<f64>().ok());
                    waveform = Some((v(1), v(2)));
                    i += 3;
                }
                "get_ports" => {
                    target = t.get(i + 1).map(|s| s.to_string());
                    i += 2;
                }
                "get_nets" => {
                    target = t.get(i + 1).map(|s| s.replace('/', "."));
                    i += 2;
                }
                _ => {
                    target = Some(t[i].to_string());
                    i += 1;
                }
            }
        }
        let period = period.filter(|p| *p > 0.0).ok_or_else(|| anyhow!("SDC {} 行目: -period がない", ln + 1))?;
        // 波形はデューティ 50%（上がりから半周期で下がる）だけ。上がりの位置（位相）は、create_clock のクロックは
        // それぞれが別の源なので、検査には効かない（関係のあるクロックの位相は、PLL などの設定から決める）
        if let Some(w) = waveform {
            match w {
                (Some(r), Some(f)) if ((f - r) * 2.0 - period).abs() < 0.002 => {
                    if r != 0.0 {
                        eprintln!("警告: SDC {} 行目: -waveform の上がりの位置 {r} ns は使わない", ln + 1);
                    }
                }
                _ => bail!("SDC {} 行目: -waveform はデューティ 50%（{{0 {}}}）だけを扱う", ln + 1, period / 2.0),
            }
        }
        let target = target.or(name.clone()).ok_or_else(|| anyhow!("SDC {} 行目: 対象がない", ln + 1))?;
        res.names.push((name.unwrap_or_else(|| target.clone()), target.clone()));
        res.periods.insert(target, (period * 1000.0).round() as i64);
    }
    Ok(res)
}

impl Sdc {
    /// グループ・`set_false_path` のクロックのうち、`create_clock`・`create_generated_clock` にないもの（行, 名前）。
    /// ほかのファイルの名前かもしれないので、呼ぶ側で警告だけ出す。
    pub fn unknown_group_clocks(&self) -> Vec<(usize, String)> {
        let known = |c: &str| self.names.iter().any(|(n, _)| glob_match(c, n)) || self.generated.iter().any(|g| glob_match(c, &g.name));
        let mut v = Vec::new();
        for g in &self.groups {
            for c in g.groups.iter().flatten().filter(|c| !known(c)) {
                v.push((g.line, c.clone()));
            }
        }
        v
    }
}

/// `set_false_path` の `-from`・`-to` の FF のパターン（`get_pins`・`get_cells`・`get_regs` か裸の名前）。
/// ほかのオプションがあれば None。
fn reg_ends(t: &[&str]) -> Option<(Vec<String>, Vec<String>)> {
    let (mut from, mut to) = (Vec::new(), Vec::new());
    let mut i = 1;
    while i < t.len() {
        let side = match t[i] {
            "-from" => &mut from,
            "-to" => &mut to,
            _ => return None,
        };
        i += 1;
        if matches!(t.get(i), Some(&"get_pins") | Some(&"get_cells") | Some(&"get_regs")) {
            i += 1;
        }
        while let Some(&x) = t.get(i).filter(|x| !x.starts_with('-')) {
            side.push(x.to_string());
            i += 1;
        }
    }
    Some((from, to))
}

/// `set_false_path -from [get_pins {a/b/Q}]`（`get_cells`・`get_regs` も）の対象。-from のほかのオプションがあれば None。
fn from_only(t: &[&str]) -> Option<Vec<String>> {
    if t.get(1) != Some(&"-from") || !matches!(t.get(2), Some(&"get_pins") | Some(&"get_cells") | Some(&"get_regs")) || t.len() < 4 {
        return None;
    }
    let pins = &t[3..];
    if pins.iter().any(|p| p.starts_with('-')) {
        return None;
    }
    Some(pins.iter().map(|p| p.to_string()).collect())
}

/// `set_false_path -from [get_pins {…}]` の対象のパターン（公式ツールの名前。`/` 区切り、`*` あり）と行番号。
pub fn false_path_froms(src: &str) -> Vec<(usize, String)> {
    let mut res = Vec::new();
    for (ln, line) in src.lines().enumerate() {
        let line = line.split('#').next().unwrap_or("").split("//").next().unwrap_or("").trim().trim_end_matches(';');
        let sp = line.replace(['[', ']', '{', '}'], " ");
        let t: Vec<&str> = sp.split_whitespace().collect();
        if t.first() == Some(&"set_false_path")
            && let Some(ps) = from_only(&t)
        {
            res.extend(ps.into_iter().map(|p| (ln + 1, p)));
        }
    }
    res
}

/// 公式ツールのピン・セルの名前のパターン（`a/b/sync*/Q`、`a/en_r_s0/Q`、`a/x_3_s0`）を、本ツールのネットの名前の
/// パターン（`.` 区切り）と、ビットの番号（あれば）にする。候補をいくつか返す: そのまま、FF の名前の `_s<n>` を外したもの、
/// さらに末尾の `_<n>` をビットの番号にしたもの。
pub fn vendor_name_patterns(p: &str) -> Vec<(String, Option<usize>)> {
    let p = p.trim_matches('"');
    // 末尾のピン名（Q など。大文字だけの成分）
    let p = match p.rsplit_once('/') {
        Some((a, b)) if !b.is_empty() && b.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit()) => a,
        _ => p,
    };
    let base = p.replace('/', ".");
    let mut res = vec![(base.clone(), None)];
    let strip_s = |s: &str| -> Option<String> {
        let (a, n) = s.rsplit_once("_s")?;
        (!n.is_empty() && n.chars().all(|c| c.is_ascii_digit())).then(|| a.to_string())
    };
    if let Some(a) = strip_s(&base) {
        res.push((a.clone(), None));
        if let Some((b, n)) = a.rsplit_once('_')
            && let Ok(n) = n.parse::<usize>()
        {
            res.push((b.to_string(), Some(n)));
        }
    }
    res
}

/// `*`・`?` のパターンに名前が合うか。
pub fn glob_match(pat: &str, s: &str) -> bool {
    fn go(p: &[u8], s: &[u8]) -> bool {
        match p.split_first() {
            None => s.is_empty(),
            Some((b'*', rest)) => (0..=s.len()).any(|i| go(rest, &s[i..])),
            Some((b'?', rest)) => !s.is_empty() && go(rest, &s[1..]),
            Some((c, rest)) => s.first() == Some(c) && go(rest, &s[1..]),
        }
    }
    go(pat.as_bytes(), s.as_bytes())
}

#[cfg(test)]
mod tests {
    #[test]
    fn false_paths() {
        let src = "set_false_path -from [get_pins {dp/sync_h/sync*/Q}]\nset_false_path -from [get_pins {a/b_s0/Q}] -to [get_pins {c/D}]\n";
        assert_eq!(super::false_path_froms(src), vec![(1, "dp/sync_h/sync*/Q".to_string())]);
        assert!(super::parse(src).unwrap().is_empty());
        let v = super::vendor_name_patterns("dp/u0/enable_r_s0/Q");
        assert_eq!(v, vec![("dp.u0.enable_r_s0".to_string(), None), ("dp.u0.enable_r".to_string(), None)]);
        let v = super::vendor_name_patterns("dp/x_3_s0/Q");
        assert_eq!(v[2], ("dp.x".to_string(), Some(3)));
        assert!(super::glob_match("dp.sync_h.sync*", "dp.sync_h.sync"));
        assert!(!super::glob_match("dp.sync_h.sync*", "dp.sync_h.meta"));
    }

    #[test]
    fn multicycle() {
        use super::{McEnd, Multi};
        let src = "set_multicycle_path -from [get_clocks {a}] -to [get_clocks {b}] -start -setup 2\n\
                   set_multicycle_path -from [get_clocks {a}] -to [get_clocks {b}] -start -hold 1\n\
                   set_multicycle_path 3 -setup -to [get_pins {u/r_s0/D}]\n\
                   set_multicycle_path -from {x/y} -setup 2\n";
        let s = super::parse(src).unwrap();
        assert_eq!(s.multicycles.len(), 3);
        let n = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        assert_eq!(s.clock_multi(&n(&["a"]), &n(&["b"])), Some(Multi { setup: 2, hold: 1, start: true }));
        assert_eq!(s.clock_multi(&n(&["b"]), &n(&["a"])), None);
        assert_eq!(s.multicycles[1].to, McEnd::Regs(n(&["u/r_s0/D"])));
        let r = s.reg_multis();
        assert_eq!(r.len(), 2);
        assert_eq!((r[0].1, r[0].3.setup, r[0].3.hold), (false, 3, 0));
        assert_eq!((r[1].1, r[1].2.to_vec(), r[1].3.setup), (true, n(&["x/y"]), 2));
        assert_eq!(Multi::from_attr(&Multi { setup: 3, hold: 2, start: true }.to_attr()), Some(Multi { setup: 3, hold: 2, start: true }));
        assert_eq!(Multi { setup: 2, hold: 0, start: false }.shifts(10), (10, 10));
        assert_eq!(Multi { setup: 2, hold: 1, start: false }.shifts(10), (10, 0));
        assert!(super::parse("set_multicycle_path 2 -through [get_pins {a}]\n").is_err());
        // 両側を FF で指定したもの
        let src = "set_multicycle_path -from [get_regs {a/b*}] -to [get_regs {c/d*}] -setup -end 2\n\
                   set_multicycle_path -from [get_regs {a/b*}] -to [get_regs {c/d*}] -hold -end 1\n\
                   set_false_path -from [get_regs {x*}] -to [get_regs {y* z}]\n\
                   set_false_path -from [get_regs {u/dly_* u/step*}]\n";
        let s = super::parse(src).unwrap();
        assert!(s.reg_multis().is_empty());
        let r = s.reg_pairs();
        assert_eq!(r.len(), 2);
        assert_eq!((r[0].0, r[0].1.to_vec(), r[0].2.to_vec()), (1, n(&["a/b*"]), n(&["c/d*"])));
        assert_eq!(r[0].3, super::PathExc::Multi(Multi { setup: 2, hold: 1, start: false }));
        assert_eq!((r[1].0, r[1].1.to_vec(), r[1].2.to_vec(), r[1].3), (3, n(&["x*"]), n(&["y*", "z"]), super::PathExc::False));
        assert_eq!(super::false_path_froms(src), vec![(4, "u/dly_*".to_string()), (4, "u/step*".to_string())]);
        use crate::graph::{parse_path_from, parse_path_to, path_to_attr};
        let v = vec![(3, super::PathExc::False), (1, super::PathExc::Multi(Multi { setup: 2, hold: 1, start: false }))];
        assert_eq!(parse_path_to(&path_to_attr(&v)), v);
        assert_eq!(parse_path_from("1,3"), vec![1, 3]);
    }

    #[test]
    fn generated_and_groups() {
        use super::Object;
        let src = "create_clock -name clock -period 20 -waveform {0 10} [get_ports {clock}]
create_generated_clock -name clock_27 -source [get_ports {clock}] -divide_by 50 -multiply_by 27 [get_pins {pll_27/PLLA_inst/CLKOUT0}]
create_generated_clock -name clock_byte -source [get_pins {pll_27/PLLA_inst/CLKOUT0}] -divide_by 1 -multiply_by 6 [get_pins {pll_dp/PLLA_inst/CLKOUT0}]
set_clock_groups -asynchronous -group [get_clocks {clock_27}] -group [get_clocks {clock_byte clock_serial}]
set_false_path -from [get_clocks {a}] -to [get_clocks {b}]
";
        let m = super::parse(src).unwrap();
        assert_eq!(m["clock"], 20000);
        assert_eq!(m.generated.len(), 2);
        let g = &m.generated[0];
        assert_eq!((g.name.as_str(), g.mul, g.div), ("clock_27", 27, 50));
        assert_eq!(g.source, Object::Port("clock".into()));
        assert_eq!(g.target, Object::Pin("pll_27/PLLA_inst/CLKOUT0".into()));
        assert_eq!(m.generated[1].source, Object::Pin("pll_27/PLLA_inst/CLKOUT0".into()));
        let v = |s: &[&str]| s.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        assert!(m.excluded(&v(&["clock_27"]), &v(&["x", "clock_byte"])));
        assert!(!m.excluded(&v(&["clock_byte"]), &v(&["clock_serial"])));
        assert!(!m.excluded(&v(&["clock"]), &v(&["clock_27"])));
        assert!(m.excluded(&v(&["a"]), &v(&["b"])));
        assert!(!m.excluded(&v(&["b"]), &v(&["a"])));
        // clock_serial はこのファイルにない
        assert_eq!(m.unknown_group_clocks(), vec![(4, "clock_serial".to_string())]);
        // グループが 1 つなら、ほかのすべてと別
        let m = super::parse("set_clock_groups -asynchronous -group [get_clocks {x}]").unwrap();
        assert!(m.excluded(&v(&["x"]), &v(&["y"])));
        assert!(!m.excluded(&v(&["y"]), &v(&["z"])));
    }

    #[test]
    fn create_clock() {
        let m = super::parse("# c\ncreate_clock -name clk -period 37.037 -add [get_ports {i_clk}]\n");
        // -add は知らないオプションだが対象は get_ports で決まる
        assert_eq!(m.unwrap()["i_clk"], 37037);
        assert!(super::parse("set_false_path -from x\nreport_timing -setup").unwrap().is_empty());
        let m = super::parse("create_clock -name c -period 37.037 -waveform {0 18.518} [get_ports {clk27}]").unwrap();
        assert_eq!(m["clk27"], 37037);
        assert!(super::parse("create_clock -period 10 -waveform {0 3} [get_ports a]").is_err());
        // 上がりの位置をずらしたデューティ 50% の波形は、位置を使わずに受け付ける
        assert_eq!(super::parse("create_clock -period 6.4 -waveform {0.618 3.818} [get_ports a]").unwrap()["a"], 6400);
        assert!(super::parse("create_clock -period 10 -waveform {1 3} [get_ports a]").is_err());
        assert!(super::parse("create_clock [get_ports a]").is_err());
        let m = super::parse("create_clock -name a -period 10 [get_ports x]\ncreate_clock -name b -period 20 [get_nets y]\nset_clock_groups -asynchronous -group [get_clocks {a}] -group [get_clocks {b}]").unwrap();
        assert_eq!((m["x"], m["y"]), (10000, 20000));
        let m = super::parse("create_clock -name r -period 8 [get_nets {u_serdes/q0_rx_clk}]").unwrap();
        assert_eq!(m["u_serdes.q0_rx_clk"], 8000);
    }
}
