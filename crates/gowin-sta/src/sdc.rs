//! SDC のうち `create_clock`・`create_generated_clock`・`set_clock_groups`、クロックどうしの `set_false_path`
//! （`-from [get_clocks …]`・`-to [get_clocks …]`）と、FF から出る経路を外す `set_false_path -from [get_pins {…/Q}]`
//! （[`false_path_froms`]）を読む。`report_*` は読み飛ばし、ほかのコマンド（`set_multicycle_path` など）は警告して無視する
//! （無視しても、見る経路が増えるだけで、制約を緩めることはない）。
//!
//! 関係のあるクロック（同じ源から PLL・CLKDIV などで作ったもの）をまたぐ経路は、端の間隔の最小で検査する
//! （[`crate::pnr::PnrTiming::analyze`]）。`set_clock_groups` で別のグループにしたクロックどうしと、
//! `set_false_path` で外したクロックの組は検査しない。

use std::collections::HashMap;
use std::ops::{Deref, DerefMut};

use anyhow::{Result, anyhow, bail};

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
        // 波形はデューティ 50%（0 で上がり、半周期で下がる）だけ
        if let Some(w) = waveform
            && !matches!(w, (Some(r), Some(f)) if r == 0.0 && (f * 2.0 - period).abs() < 0.002)
        {
            bail!("SDC {} 行目: -waveform はデューティ 50%（{{0 {}}}）だけを扱う", ln + 1, period / 2.0);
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

/// `set_false_path -from [get_pins {a/b/Q}]`（`get_cells` も）の対象。-from のほかのオプションがあれば None。
fn from_only(t: &[&str]) -> Option<Vec<String>> {
    if t.get(1) != Some(&"-from") || !matches!(t.get(2), Some(&"get_pins") | Some(&"get_cells")) || t.len() < 4 {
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
        assert!(super::parse("create_clock [get_ports a]").is_err());
        let m = super::parse("create_clock -name a -period 10 [get_ports x]\ncreate_clock -name b -period 20 [get_nets y]\nset_clock_groups -asynchronous -group [get_clocks {a}] -group [get_clocks {b}]").unwrap();
        assert_eq!((m["x"], m["y"]), (10000, 20000));
        let m = super::parse("create_clock -name r -period 8 [get_nets {u_serdes/q0_rx_clk}]").unwrap();
        assert_eq!(m["u_serdes.q0_rx_clk"], 8000);
    }
}
