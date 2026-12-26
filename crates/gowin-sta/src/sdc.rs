//! SDC のうち `create_clock` だけを読む。`report_*` は読み飛ばし、ほかのコマンド（`set_false_path` など）は警告して無視する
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

#[cfg(test)]
mod tests {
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
