//! SDC のうち `create_clock` と、FF から出る経路を外す `set_false_path -from [get_pins {…/Q}]`（[`false_path_froms`]）を読む。
//! `report_*` は読み飛ばし、ほかのコマンド（`-to` のある `set_false_path` など）は警告して無視する
//! （無視しても、見る経路が増えるだけで、制約を緩めることはない）。
//!
//! `set_clock_groups`（`-asynchronous`・`-exclusive` など）は警告せずに受け付ける: STA はクロックをまたぐ経路を
//! もともと検査しない（一覧に出すだけ）ので、指定しなくても同じ結果になる。グループに定義のないクロックがあれば警告する。

use std::collections::HashMap;

use anyhow::{Result, anyhow, bail};

/// 上位ポート（またはネット）の名前 → 周期（ps）。
pub fn parse(src: &str) -> Result<HashMap<String, i64>> {
    let mut res = HashMap::new();
    let mut names: Vec<String> = Vec::new();
    let mut groups: Vec<(usize, Vec<String>)> = Vec::new();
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
            // クロックの名前（get_clocks の引数と、裸の名前）。-name・-group などのオプションは除く
            let mut clocks = Vec::new();
            let mut i = 1;
            while i < t.len() {
                match t[i] {
                    "-name" => i += 2,
                    "get_clocks" => i += 1,
                    o if o.starts_with('-') => i += 1,
                    c => {
                        clocks.push(c.to_string());
                        i += 1;
                    }
                }
            }
            groups.push((ln + 1, clocks));
            continue;
        }
        if t[0] == "set_false_path" && from_only(&t).is_some() {
            continue;
        }
        if t[0] != "create_clock" {
            eprintln!("警告: SDC {} 行目: {} は無視する（create_clock だけを扱う）", ln + 1, t[0]);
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
                    // 階層の区切りは公式ツールの SDC では `/`、本ツールのネットの名前では `.`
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
        names.push(name.unwrap_or_else(|| target.clone()));
        res.insert(target, (period * 1000.0).round() as i64);
    }
    // ほかのファイルや生成クロック（PLL の出力など）の名前かもしれないので、エラーにはしない
    for (ln, clocks) in groups {
        for c in clocks.iter().filter(|c| !names.contains(c)) {
            eprintln!("警告: SDC {ln} 行目: set_clock_groups のクロック {c} はこのファイルの create_clock にない");
        }
    }
    Ok(res)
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
