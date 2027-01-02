mod gate;

use std::path::PathBuf;
use std::sync::Arc;

use anyhow::Result;
use clap::{Parser, Subcommand};
use gate::{Gate, Passed, Ticket};
use gowin_route::router::{Outrun, Race, Runner};

mod estimate;
mod replicate;
mod svfront;
mod svip;

#[derive(Parser)]
#[command(name = "veryl-gowin", version, about = "Veryl から GOWIN FPGA のビットストリームを作る")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Veryl の解析 IR を表示する（デバッグ用）
    DumpIr {
        /// Veryl プロジェクトのディレクトリ
        #[arg(default_value = ".")]
        dir: PathBuf,
    },
    /// Veryl を WIR に下ろして Yosys JSON で出力する（合成前のネットリスト）
    Front {
        #[arg(default_value = ".")]
        dir: PathBuf,
        /// トップモジュール（省略時は [metadata.gowin] top）
        #[arg(long)]
        top: Option<String>,
        /// 出力ファイル
        #[arg(short, long)]
        output: PathBuf,
    },
    /// Veryl を合成して Gowin のセルからなる Yosys JSON を出力する（nextpnr に渡せる）
    Synth {
        #[arg(default_value = ".")]
        dir: PathBuf,
        #[arg(long)]
        top: Option<String>,
        #[arg(short, long)]
        output: PathBuf,
    },
    /// 配置配線をせずに、合成した設計の規模（モジュールごとの内訳つき）と遅い経路を見積もる。
    /// ピンの割り当ては要らないので、下位のモジュールを --top にしてもよい
    Estimate {
        #[arg(default_value = ".")]
        dir: PathBuf,
        #[arg(long)]
        top: Option<String>,
        /// SystemVerilog のファイル（何度でも。渡すと dir の Veryl.toml は読まず、このファイルを読む）
        #[arg(long)]
        sv: Vec<PathBuf>,
        /// デバイス（Apicula の名前。省略時は [metadata.gowin] family）
        #[arg(short = 'd', long)]
        family: Option<String>,
        /// 型番（速度グレードを決める。省略時は [metadata.gowin] device）
        #[arg(long)]
        device: Option<String>,
        /// SDC で制約していないクロックの周波数（MHz）。合成もこの制約で行う（省略時は SDC だけ）
        #[arg(long)]
        mhz: Option<f64>,
        /// 表示する遅い経路の数
        #[arg(long, default_value_t = 10)]
        paths: usize,
        /// 速さより論理の少なさを優先して合成する
        #[arg(long)]
        area: bool,
        /// クロックの制約に余裕があっても速さを優先して合成する
        #[arg(long, conflicts_with = "area")]
        speed: bool,
        /// 合成したネットリスト（Yosys JSON）の出力先
        #[arg(short, long)]
        output: Option<PathBuf>,
    },
    /// 配置配線済みネットリストの配線を、Apicula から作った配線モデルで検査する（モデルの検証用）
    CheckRoute {
        netlist: PathBuf,
        #[arg(short = 'd', long, default_value = "GW1N-9C")]
        family: String,
    },
    /// Veryl のプロジェクトからビットストリームまで（合成 → 配置 → 配線 → ビットストリーム生成。すべて Rust）
    Build {
        #[arg(default_value = ".")]
        dir: PathBuf,
        #[arg(long)]
        top: Option<String>,
        /// 出力（省略時は <dir>/build/gowin/<top>.fs）
        #[arg(short, long)]
        output: Option<PathBuf>,
        /// 最初のシード（--tries が 2 以上なら seed, seed+1, … を試す）
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// シードを変えて並行して配置配線する数。STA の結果がいちばん良いものを使う。
        /// 省略時は 8。クロックの制約に余裕があって小ささを優先したときは、まず 2 通りを --fast の探索で試す
        #[arg(long)]
        tries: Option<usize>,
        /// 配置したシードのうち、見積もりの良いこの数だけを配線する（省略時は全部を配線する）。
        /// どれも配線できなければ、次に良いものへ進む
        #[arg(long)]
        route: Option<usize>,
        /// 配置の探索を減らして速くする（大きな設計でビルド全体が 1〜2 割短く、最大周波数は平均 1〜2% 低い）
        #[arg(long)]
        fast: bool,
        /// 速さより論理の少なさを優先して合成する（遅い経路の作り直しをしない）
        #[arg(long)]
        area: bool,
        /// クロックの制約に余裕があっても、論理を増やして速さを優先する（既定は、制約を満たす範囲で小さくする）
        #[arg(long, conflicts_with = "area")]
        speed: bool,
        /// 出力のパッドだけを駆動する FF・入力のパッドの値をそのまま取り込む FF を IO の中に入れない（既定は公式ツールと同じく入れる）
        #[arg(long)]
        no_io_ff: bool,
        /// タイミング違反のとき、違反の経路の上のファンアウトの大きいネットの元のセルを複製して配置配線をやり直すことをしない
        #[arg(long)]
        no_replicate: bool,
        /// 配置の焼きなましの LC の移動を GPU（CUDA）で試す（feature `gpu` でビルドしたときだけ。doc/gpu.md）
        #[arg(long)]
        gpu: bool,
    },
    /// 合成済みネットリスト（veryl-gowin synth の JSON）を配置配線する
    Pnr {
        netlist: PathBuf,
        #[arg(short, long)]
        output: PathBuf,
        /// 物理制約ファイル
        #[arg(long)]
        cst: PathBuf,
        /// 型番（例: GW1NR-LV9QN88PC6/I5）
        #[arg(long)]
        device: String,
        #[arg(short = 'd', long, default_value = "GW1N-9C")]
        family: String,
        #[arg(long)]
        top: Option<String>,
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// 普通の IO に使う兼用ピンの種類（Veryl.toml の gpio_pins と同じ。例: SSPI,READY,DONE）
        #[arg(long, value_delimiter = ',')]
        gpio_pins: Vec<String>,
        /// クロックの制約（create_clock）。いちばん良いシードを選ぶのに使う
        #[arg(long)]
        sdc: Option<PathBuf>,
        /// シードを変えて並行して配置配線する数。STA の結果がいちばん良いものを書く
        #[arg(long, default_value_t = 1)]
        tries: usize,
        /// 配置したシードのうち、見積もりの良いこの数だけを配線する（省略時は全部を配線する）
        #[arg(long)]
        route: Option<usize>,
        /// 配置の焼きなましの LC の移動を GPU（CUDA）で試す（feature `gpu` でビルドしたときだけ。doc/gpu.md）
        #[arg(long)]
        gpu: bool,
        /// この配置済みネットリストの位置から始める（大域配置の代わり。焼きなましの試行は減らす）
        #[arg(long)]
        start: Option<PathBuf>,
    },
    /// 配置配線済みネットリストの静的タイミング解析
    Sta {
        netlist: PathBuf,
        /// 型番（例: GW1NR-LV9QN88PC6/I5）。速度グレードを決める
        #[arg(long)]
        device: String,
        #[arg(short = 'd', long, default_value = "GW1N-9C")]
        family: String,
        /// 速度グレードを直接指定する（例: C6/I5_LV）
        #[arg(long)]
        speed: Option<String>,
        /// クロックの制約（create_clock）
        #[arg(long)]
        sdc: Option<PathBuf>,
        /// 終点ごとの到着時刻を JSON で出す（検証用）
        #[arg(long)]
        endpoints: Option<PathBuf>,
        /// BSRAM・DSP の遅延を nextpnr と同じ扱いにする（BSRAM は READ_MODE によらずバイパスの遅延、ROM と DSP は解析しない。nextpnr との比較用）
        #[arg(long)]
        nextpnr_bsram_timing: bool,
    },
    /// 配置済みネットリスト（nextpnr の JSON。既存の配線は捨てる）を配線し直す
    Route {
        netlist: PathBuf,
        #[arg(short, long)]
        output: PathBuf,
        #[arg(short = 'd', long, default_value = "GW1N-9C")]
        family: String,
        /// 型番（例: GW1NR-LV9QN88PC6/I5）。与えると、build と同じくタイミング駆動で配線する
        #[arg(long)]
        device: Option<String>,
    },
    /// 配置配線済みネットリスト（nextpnr の --write の JSON）からビットストリーム（.fs）を作る
    Pack {
        /// nextpnr が出した JSON
        netlist: PathBuf,
        #[arg(short, long)]
        output: PathBuf,
        /// デバイス（Apicula の名前。省略時はネットリストの packer.chipdb）
        #[arg(short = 'd', long)]
        family: Option<String>,
        /// Apicula のインストール先（省略時は APYCULA_DIR、OSS_CAD_SUITE などから探す）
        #[arg(long)]
        apycula: Option<PathBuf>,
    },
}

/// Yosys の実行ファイル（YOSYS、OSS_CAD_SUITE/bin/yosys、~/opt/oss-cad-suite*/bin/yosys の新しいもの、PATH の順に探す。
/// Apicula の探し方 `find_apycula_dir` に合わせた）。
fn yosys_path() -> PathBuf {
    if let Ok(y) = std::env::var("YOSYS") {
        return PathBuf::from(y);
    }
    let mut cands = Vec::new();
    if let Ok(o) = std::env::var("OSS_CAD_SUITE") {
        cands.push(PathBuf::from(o));
    }
    if let Some(home) = std::env::var_os("HOME")
        && let Ok(rd) = std::fs::read_dir(std::path::Path::new(&home).join("opt"))
    {
        let mut v: Vec<PathBuf> = rd
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("oss-cad-suite")))
            .collect();
        v.sort();
        v.reverse();
        cands.extend(v);
    }
    cands.into_iter().map(|c| c.join("bin/yosys")).find(|p| p.exists()).unwrap_or_else(|| PathBuf::from("yosys"))
}

/// 合成で何を優先するか。
#[derive(Clone, Copy, PartialEq)]
enum Goal {
    /// SDC の制約を満たす範囲で小さくする。制約がないか、間に合わなければ速さ。
    Auto,
    Speed,
    Area,
}

/// `[metadata.gowin] constraints` の .cst をつないだものと、.sdc のクロックの周期（ps）。
fn constraints(cfg: &gowin_front::GowinConfig, dir: &std::path::Path) -> Result<(String, gowin_sta::sdc::Sdc)> {
    let mut cst = String::new();
    let mut sdc = gowin_sta::sdc::Sdc::default();
    for c in &cfg.constraints {
        if c.ends_with(".sdc") {
            sdc.extend(gowin_sta::sdc::parse(&std::fs::read_to_string(dir.join(c))?)?);
            continue;
        }
        cst.push_str(&std::fs::read_to_string(dir.join(c))?);
        cst.push('\n');
    }
    // ほかの名前（PLL の出力の自動の名前など）かもしれないので、エラーにはしない
    for (ln, c) in sdc.unknown_group_clocks() {
        eprintln!("警告: SDC {ln} 行目: set_clock_groups のクロック {c} は create_clock・create_generated_clock にない");
    }
    Ok((cst, sdc))
}

/// Veryl のクロック領域の違うクロックのあいだの経路を見ない（Veryl の検査で、領域をまたぐ代入は `unsafe (cdc)` の
/// 中にしか書けない。つまり意図した乗り換え）。同じ領域のクロック（PLL の出力を入力と同じ領域で宣言したものなど）の
/// あいだは、関係があれば検査する。
fn veryl_domains(sdc: &mut gowin_sta::sdc::Sdc, doms: &std::collections::BTreeMap<String, u32>) {
    let mut by: std::collections::BTreeMap<u32, Vec<String>> = Default::default();
    for (n, g) in doms {
        by.entry(*g).or_default().push(n.clone());
    }
    if by.len() < 2 {
        return;
    }
    let groups: Vec<Vec<String>> = by.into_values().collect();
    for (i, a) in groups.iter().enumerate() {
        for (j, b) in groups.iter().enumerate() {
            if i != j {
                sdc.false_clocks.push((a.clone(), b.clone()));
            }
        }
    }
    // 表示は上の階層の名前を 3 つまで
    let show = |g: &Vec<String>| {
        let mut v: Vec<&String> = g.iter().collect();
        v.sort_by_key(|n| (n.matches('.').count(), n.len()));
        let mut s = v.iter().take(3).map(|n| n.as_str()).collect::<Vec<_>>().join(", ");
        if v.len() > 3 {
            s.push_str(&format!(" ほか {}", v.len() - 3));
        }
        format!("{{{s}}}")
    };
    eprintln!(
        "タイミング: Veryl のクロック領域 {} 個（{}）のあいだの経路は見ない（unsafe (cdc) の乗り換え）",
        groups.len(),
        groups.iter().map(show).collect::<Vec<_>>().join("・")
    );
}

/// .sdc の `set_false_path -from [get_pins {…}]` の対象（ファイル, 行, パターン）。
fn false_path_froms(cfg: &gowin_front::GowinConfig, dir: &std::path::Path) -> Result<Vec<(String, usize, String)>> {
    let mut res = Vec::new();
    for c in cfg.constraints.iter().filter(|c| c.ends_with(".sdc")) {
        let src = std::fs::read_to_string(dir.join(c))?;
        res.extend(gowin_sta::sdc::false_path_froms(&src).into_iter().map(|(ln, p)| (c.clone(), ln, p)));
    }
    Ok(res)
}

/// 合成の前の設計で、`set_false_path -from` の対象に合う名前とビット（[`tag_false_paths`] と同じ合わせ方。合成の
/// LUT マップの遅延の見積もりで、そこから出る経路を見ないため）。
fn false_path_names(d: &wir::Design, froms: &[(String, usize, String)]) -> Vec<(String, Option<usize>)> {
    let mut res = Vec::new();
    for (_, _, pat) in froms {
        for (p, bit) in gowin_sta::sdc::vendor_name_patterns(pat) {
            let found: Vec<_> = d.names.keys().filter(|n| gowin_sta::sdc::glob_match(&p, n)).map(|n| (n.clone(), bit)).collect();
            if !found.is_empty() {
                res.extend(found);
                break;
            }
        }
    }
    res
}

/// 合成したネットリスト（Yosys の JSON）で、`set_false_path -from` の対象の FF に属性 FALSE_PATH_FROM を付ける。
/// パターンは公式ツールの名前なので、ネットの名前（別名をすべて含む）に合わせ、そのネットを Q に出す FF を選ぶ。
fn tag_false_paths(mapped: &mut serde_json::Value, froms: &[(String, usize, String)]) {
    if froms.is_empty() {
        return;
    }
    let names = net_bits(mapped);
    let mut bits = std::collections::HashSet::new();
    for (file, ln, pat) in froms {
        let found = pattern_bits(&names, pat);
        if found.is_empty() {
            eprintln!("警告: {file} {ln} 行目: set_false_path -from の {pat} に合うネットがない");
        }
        bits.extend(found);
    }
    let n = tag_ffs(mapped, &bits, gowin_sta::graph::FALSE_PATH_FROM, "1");
    eprintln!("タイミング: set_false_path -from の FF {n} 個から出る経路を見ない");
}

/// 合成したネットリストで、FF で指定した `set_multicycle_path` の対象の FF に属性 MULTICYCLE_FROM・MULTICYCLE_TO を付ける。
/// 両側を FF で指定した `set_false_path`・`set_multicycle_path` は、-from の FF に属性 PATH_FROM、-to の FF に PATH_TO を付ける。
fn tag_multicycles(mapped: &mut serde_json::Value, sdc: &gowin_sta::sdc::Sdc) {
    let ms = sdc.reg_multis();
    let pairs = sdc.reg_pairs();
    if ms.is_empty() && pairs.is_empty() {
        return;
    }
    let names = net_bits(mapped);
    for (e, (ln, froms, tos, exc)) in pairs.iter().enumerate() {
        let bits = |pats: &[String]| {
            let mut b = std::collections::HashSet::new();
            for p in pats {
                b.extend(pattern_bits(&names, p));
            }
            b
        };
        let e = e as u32;
        let nf = edit_ffs(mapped, &bits(froms), &mut |a| {
            let mut v = a[gowin_sta::graph::PATH_FROM].as_str().map(gowin_sta::graph::parse_path_from).unwrap_or_default();
            if !v.contains(&e) {
                v.push(e);
            }
            a[gowin_sta::graph::PATH_FROM] = serde_json::json!(v.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","));
        });
        let nt = edit_ffs(mapped, &bits(tos), &mut |a| {
            let mut v = a[gowin_sta::graph::PATH_TO].as_str().map(gowin_sta::graph::parse_path_to).unwrap_or_default();
            if !v.iter().any(|x| x.0 == e) {
                v.push((e, *exc));
            }
            a[gowin_sta::graph::PATH_TO] = serde_json::json!(gowin_sta::graph::path_to_attr(&v));
        });
        let what = match exc {
            gowin_sta::graph::PathExc::False => "見ない".to_string(),
            gowin_sta::graph::PathExc::Multi(m) => format!("の倍率をセットアップ {}・ホールド {} にする", m.setup, m.hold),
        };
        if nf == 0 || nt == 0 {
            eprintln!("警告: SDC {ln} 行目: {} に合う FF がない", if nf == 0 { froms.join(" ") } else { tos.join(" ") });
        } else {
            eprintln!("タイミング: SDC {ln} 行目: FF {nf} 個から FF {nt} 個への経路{}{what}", if matches!(exc, gowin_sta::graph::PathExc::False) { "は" } else { "" });
        }
    }
    for (ln, from, pats, m) in ms {
        let mut bits = std::collections::HashSet::new();
        for pat in pats {
            bits.extend(pattern_bits(&names, pat));
        }
        let key = if from { gowin_sta::graph::MULTICYCLE_FROM } else { gowin_sta::graph::MULTICYCLE_TO };
        let n = tag_ffs(mapped, &bits, key, &m.to_attr());
        if n == 0 {
            eprintln!("警告: SDC {ln} 行目: set_multicycle_path の {} に合う FF がない", pats.join(" "));
        } else {
            eprintln!(
                "タイミング: set_multicycle_path（SDC {ln} 行目）: FF {n} 個{}経路の倍率をセットアップ {}・ホールド {} にする",
                if from { "から出る" } else { "で受ける" },
                m.setup,
                m.hold
            );
        }
    }
}

/// トップのモジュールのネットの名前と、そのビット。
fn net_bits(mapped: &serde_json::Value) -> Vec<(String, Vec<i64>)> {
    let Some(m) = mapped["modules"].as_object().and_then(|ms| ms.values().find(|m| m["attributes"]["top"].is_string())) else {
        return Vec::new();
    };
    m["netnames"]
        .as_object()
        .map(|o| o.iter().map(|(k, v)| (k.clone(), v["bits"].as_array().map(|a| a.iter().filter_map(|b| b.as_i64()).collect()).unwrap_or_default())).collect())
        .unwrap_or_default()
}

/// 公式ツールの名前のパターンに合うネットのビット（[`gowin_sta::sdc::vendor_name_patterns`] の候補を順に試す）。
fn pattern_bits(names: &[(String, Vec<i64>)], pat: &str) -> std::collections::HashSet<i64> {
    let mut found = std::collections::HashSet::new();
    for (p, bit) in gowin_sta::sdc::vendor_name_patterns(pat) {
        for (_, bs) in names.iter().filter(|(n, _)| gowin_sta::sdc::glob_match(&p, n)) {
            match bit {
                Some(k) => found.extend(bs.get(k).copied()),
                None => found.extend(bs.iter().copied()),
            }
        }
        // 配置配線のあとのネットリスト（nextpnr の形）は、複数ビットのネットを `x[3]` のように 1 ビットずつの名前にする
        if found.is_empty() {
            let each = match bit {
                Some(k) => format!("{p}[{k}]"),
                None => format!("{p}[*]"),
            };
            for (_, bs) in names.iter().filter(|(n, _)| gowin_sta::sdc::glob_match(&each, n)) {
                found.extend(bs.iter().copied());
            }
        }
        if !found.is_empty() {
            break;
        }
    }
    found
}

/// Q が `bits` のどれかの FF に属性 `key` = `val` を付ける。付けた数を返す。
fn tag_ffs(mapped: &mut serde_json::Value, bits: &std::collections::HashSet<i64>, key: &str, val: &str) -> usize {
    edit_ffs(mapped, bits, &mut |a| a[key] = serde_json::json!(val))
}

/// Q が `bits` のどれかの FF の属性を `f` で書き換える。書き換えた FF の数を返す。
fn edit_ffs(mapped: &mut serde_json::Value, bits: &std::collections::HashSet<i64>, f: &mut dyn FnMut(&mut serde_json::Value)) -> usize {
    let Some(m) = mapped["modules"].as_object_mut().and_then(|ms| ms.values_mut().find(|m| m["attributes"]["top"].is_string())) else {
        return 0;
    };
    let mut n = 0;
    if let Some(cells) = m["cells"].as_object_mut() {
        for c in cells.values_mut() {
            let is_ff = c["type"].as_str().is_some_and(|t| t.starts_with("DFF"));
            let q = c["connections"]["Q"][0].as_i64();
            if is_ff && q.is_some_and(|q| bits.contains(&q)) {
                f(&mut c["attributes"]);
                n += 1;
            }
        }
    }
    n
}

/// プロジェクトを WIR に下ろす。`sv` を渡すか、Veryl.toml がなく gowin.toml があれば SV のプロジェクトとして
/// 読む（[`svfront`]。`sv` を渡したときは gowin.toml の sv_sources の代わりにそのファイル）。
/// `family` はデバイスの上書き（SV では読むときに Gowin のプリミティブの宣言を選ぶのに使う）。
fn load(
    dir: &std::path::Path,
    top: Option<&str>,
    sv: &[PathBuf],
    family: Option<String>,
) -> Result<(wir::Design, gowin_front::GowinConfig)> {
    let sv_cfg = gowin_front::GowinConfig::read_sv_project(dir)?;
    if sv.is_empty() && sv_cfg.is_none() {
        let (d, mut cfg, _) = gowin_front::lower_project(dir, top)?;
        if family.is_some() {
            cfg.family = family;
        }
        return Ok((d, cfg));
    }
    let mut cfg = sv_cfg.unwrap_or_default();
    if family.is_some() {
        cfg.family = family;
    }
    let files: Vec<PathBuf> = if sv.is_empty() { cfg.sv_sources.iter().map(|f| dir.join(f)).collect() } else { sv.to_vec() };
    if files.is_empty() {
        anyhow::bail!("SV のファイルがない（gowin.toml の sv_sources か --sv）");
    }
    let top = top
        .map(String::from)
        .or_else(|| cfg.top.clone())
        .ok_or_else(|| anyhow::anyhow!("トップモジュールを --top か gowin.toml の top で指定する"))?;
    let family = cfg.family.clone().unwrap_or_else(|| "GW1N-9C".into());
    let d = if svfront::via_yosys()? {
        svfront::lower_sv_yosys(&files, &top, &family, &yosys_path(), &dir.join("build/gowin/sv"))?
    } else {
        svfront::lower_sv(&files, &top, &family, dir)?
    };
    // SV はもう全部取り込んだ（合成の前に IP として取り込み直さない）
    cfg.sv_sources.clear();
    cfg.top = Some(top);
    Ok((d, cfg))
}

/// 戻り値: 制約に余裕があり、小ささを優先したか。
/// 合成（SV の IP があれば先に取り込む）。
/// `default_period`（ps）: SDC で制約していない 1 ビットの入力ポートを、この周期のクロックとみなす（estimate の --mhz）。
fn synth_all(
    d: &mut wir::Design,
    cfg: &gowin_front::GowinConfig,
    dir: &std::path::Path,
    goal: Goal,
    default_period: Option<i64>,
) -> Result<bool> {
    // SV の IP は合成の前に取り込む（IP の中の論理やメモリも本ツールで合成するため）
    if !cfg.sv_sources.is_empty() {
        let files: Vec<PathBuf> = cfg.sv_sources.iter().map(|f| dir.join(f)).collect();
        let family = cfg.family.clone().unwrap_or_else(|| "GW1N-9C".into());
        if svfront::via_yosys()? {
            let n = svip::inline_sv_ip_yosys(d, &files, &family, &yosys_path(), &dir.join("build/gowin/svip"))?;
            eprintln!("SV の IP: {n} 個を Yosys で合成して取り込んだ");
        } else {
            let n = svip::inline_sv_ip(d, &files, &family, dir)?;
            eprintln!("SV の IP: {n} 個を取り込んだ");
        }
    }
    let family = cfg.family.as_deref().unwrap_or("GW1N-9C");
    let mut opts = gowin_synth::SynthOptions {
        dsp_mult9_slots: mult9_slots(family),
        bsram_forward_old: cfg.bsram_collision_forward,
        ..Default::default()
    };
    // 見積もりの 1 単位の ps。配置配線の結果では GW2A-18 C8 で 41〜47、GW1N-9C C6 で 67〜108、GW5A-25A C1/I0 で 34〜41
    // （DisplayPort の clock_27・clock_byte）だったので、余裕を見る
    opts.unit_ps = if family.starts_with("GW2A") || family.starts_with("GW5A") { 60.0 } else { 120.0 };
    let db = gowin_chipdb::find_apycula_dir().and_then(|dir| gowin_chipdb::ChipDb::load(&dir, family)).ok();
    if family.starts_with("GW5A") {
        // GW5A の DSP は乗算だけを MULT12X12・MULTALU27X18 にする（DB のタイルの数だけ。DB が読めなければ推論しない）。
        // FF は GW5A の種類だけ
        opts.dsp5a_tiles = db.as_ref().map_or(0, |db| db.dev.dsp5a_tiles());
        opts.dsp = opts.dsp5a_tiles > 0;
        opts.gw5a_ffs = true;
        // ALU に入る経路は LUT 1 段より遅い（[`gowin_synth::SynthOptions::alu_in_extra`]。1 単位は約 27 ps）
        opts.alu_in_extra = 10;
    }
    // M タイルのないデバイス（GW1NS-4 など）では SSRAM を推論しない（配置できない）。DB が読めなければ既定のまま
    if let Some(db) = &db
        && db.dev.ssram_tiles() == 0
    {
        opts.ssram = false;
        log::info!("{family} には SSRAM を置ける M タイルがないので、SSRAM を推論しない");
    }
    match goal {
        Goal::Auto => {
            opts.clock_periods = constraints(cfg, dir)?.1.periods;
            opts.false_path_from = false_path_names(d, &false_path_froms(cfg, dir)?);
            if let Some(p) = default_period {
                for port in d.ports.iter().filter(|p| p.dir != wir::PortDir::Output && p.width == 1) {
                    opts.clock_periods.entry(port.name.clone()).or_insert(p);
                }
            }
        }
        Goal::Speed => {}
        Goal::Area => (opts.sop, opts.delay_weight) = (false, 0.0),
    }
    // 調べもの用: GOWIN_SYNTH_OPTS="choices=0,lut_pack_rounds=0" のように合成の設定を変える
    if let Ok(s) = std::env::var("GOWIN_SYNTH_OPTS") {
        opts.set_from_str(&s).map_err(|e| anyhow::anyhow!(e))?;
        eprintln!("合成の設定: {s}");
    }
    gowin_synth::synthesize(d, &opts).map_err(|e| anyhow::anyhow!(e))
}

/// 9x9 の乗算器の数（DB の MULT9X9 の BEL の数。GW1N-9C は 40、GW2A-18 は 96）。
fn mult9_slots(family: &str) -> usize {
    if family.starts_with("GW2A-18") { 96 } else { gowin_synth::SynthOptions::default().dsp_mult9_slots }
}

fn check(d: &wir::Design) -> Result<()> {
    if let Err(errs) = wir::check::check(d) {
        for e in &errs {
            eprintln!("error: {e}");
        }
        anyhow::bail!("WIR の検査で {} 件のエラー", errs.len());
    }
    Ok(())
}

/// 配置配線済みネットリストのタイミング解析。
fn sta(
    db: &gowin_chipdb::ChipDb,
    arch: &gowin_chipdb::arch::Arch,
    json: &serde_json::Value,
    speed: &str,
    sdc: &gowin_sta::sdc::Sdc,
    nextpnr_bsram_timing: bool,
) -> Result<(gowin_sta::pnr::PnrTiming, gowin_sta::graph::Analysis)> {
    let mut dm = gowin_sta::delay::DelayModel::new(&db.dev, arch, speed)?;
    dm.bsram_exact = !nextpnr_bsram_timing;
    if nextpnr_bsram_timing {
        // nextpnr は DSP の遅延を持たない
        dm.cells.retain(|k, _| !k.starts_with("MULT"));
        dm.dsp_alu.clear();
    }
    sta_with(arch, &dm, json, sdc)
}

/// 作っておいた遅延モデルでのタイミング解析。
fn sta_with(
    arch: &gowin_chipdb::arch::Arch,
    dm: &gowin_sta::delay::DelayModel,
    json: &serde_json::Value,
    sdc: &gowin_sta::sdc::Sdc,
) -> Result<(gowin_sta::pnr::PnrTiming, gowin_sta::graph::Analysis)> {
    let t = gowin_sta::pnr::load(arch, dm, json, &|c, p| gowin_route::bel_pin(c, p))?;
    for c in t.unused_constraints(sdc) {
        eprintln!("警告: SDC のクロック {c} に当てはまるネットがない");
    }
    for (ln, c) in t.unresolved_generated(sdc) {
        eprintln!("警告: SDC {ln} 行目: create_generated_clock {c} の源か対象がネットリストにない（無視する）");
    }
    let a = t.analyze(sdc);
    Ok((t, a))
}

/// 配置配線に使う、デバイスだけで決まる表。作るのに秒単位かかるので、シードを変えた配置配線で共有する。
struct PnrModel {
    db: gowin_chipdb::ChipDb,
    arch: gowin_chipdb::arch::Arch,
    dm: gowin_sta::delay::DelayModel,
    place_delay: gowin_place::timing::DelayTable,
    route: gowin_route::router::RouteModel,
    /// 出力の FF を IO の中に入れる（[`gowin_place::PlaceOptions::io_ff`]）。
    io_ff: bool,
    /// 普通の IO に使う兼用ピンの種類（[`gowin_place::PlaceOptions::gpio_pins`]）。
    gpio_pins: Vec<String>,
    /// 配置したシードのうち、配線に進める数（None なら全部）。
    route_best: Option<usize>,
    /// 配置に GPU を使う（[`gowin_place::PlaceOptions::gpu`]）。
    gpu: bool,
}

impl PnrModel {
    fn load(family: &str, device: &str) -> Result<PnrModel> {
        let db = gowin_chipdb::ChipDb::load(&gowin_chipdb::find_apycula_dir()?, family)?;
        let speed = gowin_sta::delay::speed_of(&db.dev, device)?;
        let (arch, cells) = std::thread::scope(|s| {
            let h = s.spawn(|| gowin_sta::delay::cell_tables(&db.dev, &speed));
            (gowin_chipdb::arch::Arch::build(&db.dev), h.join().expect("遅延の表の計算が止まった"))
        });
        let dm = gowin_sta::delay::DelayModel::with_cells(&db.dev, &arch, &speed, cells?)?;
        let pip = gowin_sta::route_delay::pip_delays(&arch, &dm);
        let (place_delay, route) = std::thread::scope(|s| {
            let h = s.spawn(|| gowin_route::router::RouteModel::new(&arch, Some(&pip)));
            (gowin_place::timing::DelayTable::build(&arch, &pip), h.join().expect("配線の表の計算が止まった"))
        });
        Ok(PnrModel { db, arch, dm, place_delay, route, io_ff: true, gpio_pins: Vec::new(), route_best: None, gpu: false })
    }
}

/// タイミング駆動の配線。
fn route_timing(
    model: &PnrModel,
    placed: &serde_json::Value,
    nets: &[gowin_route::router::RouteNet],
    runner: Option<Arc<Runner>>,
    fast: bool,
    sdc: &gowin_sta::sdc::Sdc,
) -> Result<Vec<gowin_route::router::NetRoute>> {
    use std::collections::HashMap;
    let (arch, dm) = (&model.arch, &model.dm);
    let mut t = gowin_sta::pnr::load(arch, dm, placed, &|c, p| gowin_route::bel_pin(c, p))?;
    let by_name: HashMap<String, usize> = t.net_names.iter().enumerate().map(|(i, n)| (n.clone(), i)).collect();
    let mut opts = gowin_route::router::RouterOptions { quiet: runner.is_some(), runner, ..Default::default() };
    if fast {
        opts.refine_iters = 1;
    }
    // 調べもの用: GOWIN_ROUTE_OPTS="astar_fac=1.0" のように配線の設定を変える
    if let Ok(s) = std::env::var("GOWIN_ROUTE_OPTS") {
        for kv in s.split(',').filter(|kv| !kv.is_empty()) {
            let (k, v) = kv.split_once('=').ok_or_else(|| anyhow::anyhow!("GOWIN_ROUTE_OPTS: {kv}"))?;
            let v: f32 = v.parse().map_err(|_| anyhow::anyhow!("GOWIN_ROUTE_OPTS: {kv}"))?;
            match k {
                "astar_fac" => opts.astar_fac = v,
                "pres_fac" => opts.pres_fac = v,
                "pres_mult" => opts.pres_mult = v,
                "hist_fac" => opts.hist_fac = v,
                "max_crit" => opts.max_crit = v,
                "refine_iters" => opts.refine_iters = v as usize,
                _ => anyhow::bail!("GOWIN_ROUTE_OPTS: 知らない設定 {k}"),
            }
        }
    }
    gowin_route::router::route_timing(arch, nets, &opts, &model.route, &mut |routes| {
        for (net, r) in nets.iter().zip(routes) {
            if let Some(&n) = by_name.get(&net.name) {
                t.set_net_route(arch, dm, n, &r.pips);
            }
        }
        // 重要度は関係のあるクロックをまたぐ経路も含む（制約は、それを見つけるのに使う）
        let a = t.analyze(sdc);
        nets.iter()
            .map(|net| {
                let mut m: HashMap<_, f32> = HashMap::new();
                if let Some(&n) = by_name.get(&net.name) {
                    for &s in &t.graph.sinks[n] {
                        if let Some(&node) = t.nodes.get(&s) {
                            let e = m.entry(node).or_insert(0.0);
                            *e = e.max(a.crit[s]);
                        }
                    }
                }
                m
            })
            .collect()
    })
}

/// パッキング・配置・配線。配線済みネットリスト（nextpnr の出力と同じ形）と、表示する経過を返す。
/// いくつかのシードを並行して試すときは `runner` を渡す（配線の反復ごとの経過は出さない）。
#[allow(clippy::too_many_arguments)]
fn pnr(
    model: &PnrModel,
    netlist: &serde_json::Value,
    top: Option<&str>,
    cst: &str,
    device: &str,
    seed: u64,
    fast: bool,
    effort: f64,
    runner: Option<Arc<Runner>>,
    ticket: Option<&Ticket>,
    sdc: &gowin_sta::sdc::Sdc,
    cross: &ClockInfo,
    start: Option<&Start>,
) -> Result<(serde_json::Value, Vec<String>)> {
    let mut log = Vec::new();
    let t = std::time::Instant::now();
    let effort = if start.is_some() { effort * START_EFFORT } else { effort };
    let mut opts = gowin_place::PlaceOptions {
        seed,
        effort,
        io_ff: model.io_ff,
        gpio_pins: model.gpio_pins.clone(),
        gpu: model.gpu,
        cross: cross.0.clone(),
        clock_periods: cross.1.clone(),
        hint: start.map(|s| s.pos.clone()),
        ..Default::default()
    };
    if fast {
        opts = opts.fast();
    }
    // 偶数のシードは広い探索にする（[`gowin_place::PlaceOptions::wide`]）。どちらが速くなるかは設計による: 25K の
    // DisplayPort（8700 単位）では広い探索の方が 162 MHz を満たすシードが 16 中 8 → 13 と多く、20K の 2 コア（1 万単位）や
    // 78% 埋まった GW1N-9C では 5〜12% 遅い。複数のシードを並行すると両方を試して良い方を採る。シードで決まるので、
    // 同じシードで通し直せば同じ結果になる
    if seed % 2 == 0 && !fast {
        opts.wide.get_or_insert(true);
    }
    // 調べもの用: GOWIN_PLACE_OPTS="inner=2,timing=0.5" のように配置の設定を変える
    if let Ok(s) = std::env::var("GOWIN_PLACE_OPTS") {
        for kv in s.split(',').filter(|kv| !kv.is_empty()) {
            let (k, v) = kv.split_once('=').ok_or_else(|| anyhow::anyhow!("GOWIN_PLACE_OPTS: {kv}"))?;
            let v: f64 = v.parse().map_err(|_| anyhow::anyhow!("GOWIN_PLACE_OPTS: {kv}"))?;
            match k {
                "inner" => opts.inner = v,
                "timing" => opts.timing = v,
                "crit_exp" => opts.crit_exp = v,
                "max_moves" => opts.max_moves = v as usize,
                "cooling" => opts.cooling = v,
                "crit_move" => opts.crit_move = v,
                "wide" => opts.wide = Some(v > 0.0),
                "effort" => opts.effort = v,
                "t0_scale" => opts.t0_scale = v,
                "io_ff" => opts.io_ff = v > 0.0,
                "global" => opts.global = Some(v > 0.0),
                "global_t0" => opts.global_t0 = v,
                "global_rlim" => opts.global_rlim = v,
                "hint_t0" => opts.hint_t0 = v,
                "hint_rlim" => opts.hint_rlim = v,
                "straighten" => opts.straighten = v,
                "density" => opts.global_opts.density = v,
                "global_iters" => opts.global_opts.iters = v as usize,
                _ => anyhow::bail!("GOWIN_PLACE_OPTS: 知らない設定 {k}"),
            }
        }
    }
    let arch = &model.arch;
    let pr = gowin_place::place_netlist(&model.db.dev, arch, netlist, top, cst, device, &opts, &model.dm, &model.place_delay)?;
    if pr.est_period > 0 {
        log.push(format!("配置後の見積もり: {:.2} MHz", 1e6 / pr.est_period as f64));
    }
    let mut placed = pr.json;
    if let Some(ticket) = ticket
        && !ticket.wait(estimate_score(model, &placed, &pr.est_clocks, sdc)?)
    {
        return Err(Passed.into());
    }
    // SSRAM は 1 個で LUT 4 つの位置を使う。公式ツールは SSRAM を LUT と別に数える
    let ssram = placed["modules"]
        .as_object()
        .into_iter()
        .flat_map(|m| m.values())
        .filter_map(|m| m["cells"].as_object())
        .flat_map(|c| c.values())
        .filter(|c| c["type"] == "RAM16SDP4")
        .count();
    log.push(format!(
        "配置: LUT {}、ALU {}、FF {}（ほかに IO の中に {}）、費用 {}（{:.2} 秒）。LUT のうち FF への素通し {}、SSRAM {ssram} 個の分 {}（論理の LUT {}）",
        pr.luts,
        pr.alus,
        pr.ffs,
        pr.io_ffs,
        pr.cost,
        t.elapsed().as_secs_f64(),
        pr.pass_luts,
        4 * ssram,
        pr.luts - pr.pass_luts - 4 * ssram
    ));
    let nets = gowin_route::pnrjson::extract_nets(arch, &placed)?;
    let t = std::time::Instant::now();
    let routes = route_timing(model, &placed, &nets.nets, runner, fast, sdc)?;
    let npips: usize = routes.iter().map(|r| r.pips.len()).sum();
    log.push(format!("配線: ネット {}、PIP {}（{:.2} 秒）", nets.nets.len(), npips, t.elapsed().as_secs_f64()));
    gowin_route::pnrjson::write_routing(arch, &mut placed, &nets.nets, &routes);
    Ok((placed, log))
}

/// 関係のあるクロックの組（[`gowin_place::PlaceOptions::cross`]）。
type CrossRel = (String, gowin_sta::delay::Edge, String, gowin_sta::delay::Edge, gowin_sta::graph::Rel);

/// 関係のあるクロックの組と、クロックのネットの名前と制約の周期（[`gowin_place::PlaceOptions::clock_periods`]）。
type ClockInfo = (Vec<CrossRel>, Vec<(String, i64)>);

/// 複製のあと、前の配置から始めた結果が制約に届かないときに、最初からの配置も試す上限（最初の配置配線の秒数）。
const FRESH_RETRY_SECS: f64 = 120.0;

/// 前の配置から始めるときの焼きなましの試行の倍率。
const START_EFFORT: f64 = 0.25;

/// 前の配置（[`gowin_place::PlaceOptions::hint`]）。
struct Start {
    pos: Arc<std::collections::HashMap<String, (u16, u16, u8)>>,
}

impl Start {
    /// 配置済みネットリストのセルの NEXTPNR_BEL（`X<x>Y<y>/...`）から。
    fn from_placed(placed: &serde_json::Value) -> Start {
        let mut pos = std::collections::HashMap::new();
        for m in placed["modules"].as_object().into_iter().flat_map(|m| m.values()) {
            for (name, c) in m["cells"].as_object().into_iter().flatten() {
                let Some(bel) = c["attributes"]["NEXTPNR_BEL"].as_str() else { continue };
                let Some((xy, b)) = bel.split_once('/') else { continue };
                let Some((x, y)) = xy.strip_prefix('X').and_then(|r| r.split_once('Y')) else { continue };
                // タイルの中の場所（LUT3・DFF3 などの末尾の数字）。なければ u8::MAX
                let z = b.trim_start_matches(|c: char| !c.is_ascii_digit()).parse().unwrap_or(u8::MAX);
                if let (Ok(x), Ok(y)) = (x.parse(), y.parse()) {
                    pos.insert(name.clone(), (x, y, z));
                }
            }
        }
        Start { pos: Arc::new(pos) }
    }
}

/// 合成したネットリストから、関係のあるクロックの組とクロックの制約を求める（配置の前に 1 回）。
fn cross_rels(model: &PnrModel, netlist: &serde_json::Value, sdc: &gowin_sta::sdc::Sdc) -> Result<ClockInfo> {
    let t = gowin_sta::pnr::load(&model.arch, &model.dm, netlist, &|c, p| gowin_route::bel_pin(c, p))?;
    let mut nets: Vec<usize> = t.graph.domains.iter().map(|d| d.net).collect();
    nets.sort();
    nets.dedup();
    let periods = nets.into_iter().filter_map(|n| Some((t.net_names[n].clone(), t.period(sdc, n)?))).collect();
    Ok((t.relations(sdc), periods))
}

/// 配置後の見積もりの良さ（[`timing_score`] と同じ尺度。小さいほど良い）。
fn estimate_score(model: &PnrModel, placed: &serde_json::Value, est: &[(String, i64)], sdc: &gowin_sta::sdc::Sdc) -> Result<f64> {
    // クロックの制約（PLL を通した分も）は、ネットリストの側で求める
    let t = gowin_sta::pnr::load(&model.arch, &model.dm, placed, &|c, p| gowin_route::bel_pin(c, p))?;
    let period = |name: &str| t.net_names.iter().position(|n| n == name).and_then(|n| t.period(sdc, n));
    Ok(est.iter().map(|(n, p)| *p as f64 / period(n).unwrap_or(1_000_000) as f64).fold(0.0, f64::max))
}

/// タイミングの良さ（小さいほど良い）: クロックごとの「最小周期 / 制約の周期」の最大。制約のないクロックは 1 µs で割る。
/// ホールド違反があれば大きくする。
/// 関係のあるクロックをまたぐ経路は「必要な間隔 / 端の間隔」。
fn timing_score(a: &gowin_sta::graph::Analysis) -> f64 {
    let cross = a.cross.iter().filter_map(|x| x.check.as_ref()).map(|k| {
        (k.rel.setup - k.slack) as f64 / k.rel.setup.max(1) as f64 + if k.hold_slack < 0 { 1e3 } else { 0.0 }
    });
    a.clocks
        .iter()
        .map(|c| c.min_period as f64 / c.period.unwrap_or(1_000_000) as f64 + if c.hold_slack < 0 { 1e3 } else { 0.0 })
        .chain(cross)
        .fold(0.0, f64::max)
}

/// 制約の違反（クロックごとの周期か、関係のあるクロックをまたぐ経路）があるか。
fn violates(a: &gowin_sta::graph::Analysis) -> bool {
    a.clocks.iter().any(|c| c.period.is_some_and(|p| p < c.min_period)) || a.cross.iter().any(|x| x.check.as_ref().is_some_and(|k| k.slack < 0))
}

/// シードを変えて `tries` 回の配置配線を並行して行い、STA の結果がいちばん良いものを選ぶ。
/// どのシードも混雑で配線できなければ、配置の試行を増やしてもう一度行う。経過は選んだものだけ表示する。返すのは配線済みネットリストと、その STA の結果。
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn pnr_best(
    model: &PnrModel,
    netlist: &serde_json::Value,
    top: Option<&str>,
    cst: &str,
    device: &str,
    seed: u64,
    tries: usize,
    fast: bool,
    sdc: &gowin_sta::sdc::Sdc,
    start: Option<&Start>,
) -> Result<(serde_json::Value, gowin_sta::pnr::PnrTiming, gowin_sta::graph::Analysis)> {
    let mut effort = 1.0;
    let mut r = pnr_seeds(model, netlist, top, cst, device, seed, tries, fast, effort, sdc, start);
    if let Err(e) = &r
        && e.is::<gowin_route::router::Congested>()
    {
        eprintln!("{e}。配置の試行を {RETRY_EFFORT} 倍にしてやり直す");
        effort = RETRY_EFFORT;
        r = pnr_seeds(model, netlist, top, cst, device, seed, tries, fast, effort, sdc, start);
    }
    // IO ロジックのリセットの到着が FCLK の周期の倍数に近いと、IO ごとに動き出す拍がずれることがある（実機の DDR3）。
    // 近すぎればシードを変えてやり直す
    let mut round = 1;
    if let Ok((_, _, a)) = &r
        && let Some(sp) = a.iologic.iter().find(|sp| sp.near_edge() && !sp.avoidable())
    {
        // 到着のばらつきが FCLK の 1 周期より広ければ、シードを変えても直らない
        eprintln!(
            "警告: IO ロジックのリセットの到着のばらつき {:.3} ns が FCLK の周期 {:.3} ns に近いか広く、倍数をまたぐ（シードを変えても直らないので、やり直さない）",
            (sp.max - sp.min) as f64 / 1000.0,
            sp.fclk.unwrap_or(0) as f64 / 1000.0
        );
    }
    while let Ok((_, _, a)) = &r
        && a.iologic.iter().any(|sp| sp.near_edge() && sp.avoidable())
    {
        if round > RESET_EDGE_RETRIES {
            eprintln!(
                "警告: IO ロジックのリセットの到着が FCLK の周期の倍数から {:.3} ns 以内のまま（シードを {} 通り試した）",
                gowin_sta::pnr::RESET_EDGE_GUARD as f64 / 1000.0,
                tries.max(1) * (RESET_EDGE_RETRIES + 1)
            );
            break;
        }
        let next = seed + (round * tries.max(1)) as u64;
        eprintln!(
            "IO ロジックのリセットの到着が FCLK の周期の倍数に近い（{:.3} ns 未満）ので、シード {next} からやり直す",
            gowin_sta::pnr::RESET_EDGE_GUARD as f64 / 1000.0
        );
        r = pnr_seeds(model, netlist, top, cst, device, next, tries, fast, effort, sdc, start);
        round += 1;
    }
    r
}

/// IO ロジックのリセットの到着が FCLK の端に近いときに、シードを変えてやり直す回数。
const RESET_EDGE_RETRIES: usize = 4;

/// デバイスに入りきらないか混雑で配線できないかの失敗で、論理を減らせば通る見込みがあるか。
fn does_not_fit(e: &anyhow::Error) -> bool {
    e.is::<gowin_place::NoRoom>() || e.is::<gowin_route::router::Congested>()
}

/// どのシードでも同じ理由で失敗した（探索を増やしても通らない）。
#[derive(Debug)]
struct SameEverySeed;

impl std::fmt::Display for SameEverySeed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("どのシードでも同じ理由で失敗した")
    }
}

/// 混雑で配線できなかったときの、やり直しの配置の試行の倍率。
const RETRY_EFFORT: f64 = 3.0;

/// [`pnr_best`] の 1 回分。
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn pnr_seeds(
    model: &PnrModel,
    netlist: &serde_json::Value,
    top: Option<&str>,
    cst: &str,
    device: &str,
    seed: u64,
    tries: usize,
    fast: bool,
    effort: f64,
    sdc: &gowin_sta::sdc::Sdc,
    start: Option<&Start>,
) -> Result<(serde_json::Value, gowin_sta::pnr::PnrTiming, gowin_sta::graph::Analysis)> {
    let tries = tries.max(1);
    let t = std::time::Instant::now();
    let race = Race::new();
    let gate = model.route_best.filter(|&n| n < tries).map(|n| Gate::new(tries, n));
    let cross = cross_rels(model, netlist, sdc)?;
    let cross = &cross;
    let results: Vec<(u64, Option<Arc<Runner>>, Result<_>)> = std::thread::scope(|s| {
        let hs: Vec<_> = (0..tries as u64)
            .map(|k| {
                let runner = (tries > 1).then(|| race.enter());
                let r = runner.clone();
                let lost = runner.clone();
                let ticket = gate.as_ref().map(|g| g.ticket(k as usize));
                let h = s.spawn(move || -> Result<_> {
                    let (routed, log) = pnr(model, netlist, top, cst, device, seed + k, fast, effort, r, ticket.as_ref(), sdc, cross, start)?;

                    let (tm, a) = sta_with(&model.arch, &model.dm, &routed, sdc)?;
                    if let (Some(t), Some(r)) = (&ticket, lost) {
                        let good = !a.iologic.iter().any(|sp| sp.near_edge() && sp.avoidable()) && a.clocks.iter().all(|c| c.hold_slack >= 0);
                        t.done(move || good && !r.lost());
                    }
                    Ok((routed, log, tm, a))
                });
                (seed + k, runner, h)
            })
            .collect();
        hs.into_iter()
            .map(|(sd, r, h)| (sd, r, h.join().unwrap_or_else(|_| Err(anyhow::anyhow!("配置配線のスレッドが止まった")))))
            .collect()
    });
    let mut best = None;
    let mut best_score: Option<f64> = None;
    let mut first_err = None;
    let mut errs: Vec<String> = Vec::new();
    for (sd, runner, r) in results {
        // 打ち切りより先に配線し終えたものも、同じ条件で外す（実行の順番で結果が変わらないように）
        if runner.is_some_and(|r| r.lost()) {
            eprintln!("配置配線 シード {sd}: 打ち切り（{Outrun}）");
            continue;
        }
        match r {
            Ok((routed, log, tm, a)) => {
                // IO ロジックのリセットの到着が FCLK の端に近いものは、ほかがあれば選ばない（到着の幅が広く、どの配置でも
                // 倍数をまたぐものは、たまたま離れたシードを選んでも意味がないので見ない）
                let sc = timing_score(&a) + if a.iologic.iter().any(|sp| sp.near_edge() && sp.avoidable()) { 1e12 } else { 0.0 };
                if tries > 1 {
                    let f: Vec<String> = a.clocks.iter().map(|c| format!("{:.2}", c.fmax_mhz)).collect();
                    eprintln!("配置配線 シード {sd}: 最大 {} MHz", f.join("・"));
                }
                if best_score.is_none_or(|b| sc < b) {
                    best_score = Some(sc);
                    best = Some((sd, routed, log, tm, a));
                }
            }
            Err(e) if e.is::<Passed>() => {}
            Err(e) => {
                if tries > 1 {
                    eprintln!("配置配線 シード {sd}: 失敗（{e}）");
                }
                errs.push(e.to_string());
                first_err.get_or_insert(e);
            }
        }
    }
    let Some((sd, routed, log, tm, a)) = best else {
        let e = first_err.unwrap_or_else(|| anyhow::anyhow!("配置配線の結果がない"));
        // どのシードも同じ理由で失敗したら、シードを変えても通らない（CST にないピンなど）
        if errs.len() == tries && errs.iter().all(|x| *x == errs[0]) && !does_not_fit(&e) {
            return Err(e.context(SameEverySeed));
        }
        return Err(e);
    };
    if tries > 1 {
        eprintln!("シード {sd} を使う（{tries} 通りを並行、{:.2} 秒）", t.elapsed().as_secs_f64());
    }
    for l in log {
        eprintln!("{l}");
    }
    Ok((routed, tm, a))
}

/// ライブラリの `log` の出力: 警告はいつも、情報は環境変数 `GOWIN_LOG` があるとき（`GOWIN_LOG=debug` ならデバッグも）標準エラーに出す。
struct StderrLog;

impl log::Log for StderrLog {
    fn enabled(&self, m: &log::Metadata) -> bool {
        m.level() <= log::max_level()
    }
    fn log(&self, r: &log::Record) {
        if self.enabled(r.metadata()) {
            let tag = if r.level() <= log::Level::Warn { "警告: " } else { "" };
            eprintln!("{tag}{}", r.args());
        }
    }
    fn flush(&self) {}
}

static LOGGER: StderrLog = StderrLog;

fn main() -> Result<()> {
    let _ = log::set_logger(&LOGGER);
    log::set_max_level(match std::env::var("GOWIN_LOG").as_deref() {
        Ok("debug") => log::LevelFilter::Debug,
        Ok(_) => log::LevelFilter::Info,
        Err(_) => log::LevelFilter::Warn,
    });
    let cli = Cli::parse();
    match cli.cmd {
        Cmd::DumpIr { dir } => {
            let a = gowin_front::analyze_project(&dir)?;
            print!("{}", a.ir);
        }
        Cmd::Front { dir, top, output } => {
            let (d, _) = load(&dir, top.as_deref(), &[], None)?;
            check(&d)?;
            std::fs::write(&output, wir::yosys_json::to_string(&d))?;
            for (k, v) in d.stats() {
                eprintln!("{v:6} {k}");
            }
        }
        Cmd::Synth { dir, top, output } => {
            let (mut d, cfg) = load(&dir, top.as_deref(), &[], None)?;
            check(&d)?;
            synth_all(&mut d, &cfg, &dir, Goal::Auto, None)?;
            check(&d)?;
            std::fs::write(&output, wir::yosys_json::to_string(&d))?;
            for (k, v) in d.stats() {
                eprintln!("{v:6} {k}");
            }
        }
        Cmd::Estimate { dir, top, sv, family, device, mhz, paths, area, speed, output } => {
            let t0 = std::time::Instant::now();
            let (mut d, mut cfg) = load(&dir, top.as_deref(), &sv, family)?;
            if device.is_some() {
                cfg.device = device;
            }
            let fam = cfg.family.clone().unwrap_or_else(|| "GW1N-9C".into());
            let device = cfg.device.clone().ok_or_else(|| anyhow::anyhow!("型番がない（--device か [metadata.gowin] device）"))?;
            check(&d)?;
            let period = mhz.map(|f| (1e6 / f).round() as i64);
            let goal = if area { Goal::Area } else if speed { Goal::Speed } else { Goal::Auto };
            // DB と遅延の表は合成と並行して読む
            let model = std::thread::scope(|s| -> Result<_> {
                let h = s.spawn(|| -> Result<_> {
                    let db = gowin_chipdb::ChipDb::load(&gowin_chipdb::find_apycula_dir()?, &fam)?;
                    let speed = gowin_sta::delay::speed_of(&db.dev, &device)?;
                    let arch = gowin_chipdb::arch::Arch::build(&db.dev);
                    let dm = gowin_sta::delay::DelayModel::new(&db.dev, &arch, &speed)?;
                    Ok((arch, dm))
                });
                synth_all(&mut d, &cfg, &dir, goal, period)?;
                h.join().expect("DB の読み込みが止まった")
            })?;
            check(&d)?;
            let t_synth = t0.elapsed().as_secs_f64();
            if let Some(o) = output {
                std::fs::write(&o, wir::yosys_json::to_string(&d))?;
            }
            print!("{}", estimate::size_report(&d, cfg.family.as_deref().is_some_and(|f| f.starts_with("GW5A"))));
            let mut sdc = constraints(&cfg, &dir)?.1;
            veryl_domains(&mut sdc, &d.clock_domains);
            let (arch, mut dm) = model;
            let froms = false_path_froms(&cfg, &dir)?;
            print!("{}", estimate::timing_report(&d, &fam, &arch, &mut dm, &sdc, period, paths, &froms)?);
            eprintln!("合成 {t_synth:.1} 秒、全体 {:.1} 秒", t0.elapsed().as_secs_f64());
        }
        Cmd::CheckRoute { netlist, family } => {
            let json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&netlist)?)?;
            let db = gowin_chipdb::ChipDb::load(&gowin_chipdb::find_apycula_dir()?, &family)?;
            let t = std::time::Instant::now();
            let arch = gowin_chipdb::arch::Arch::build(&db.dev);
            eprintln!(
                "モデル: ノード {}、PIP {}、BEL {}（{:.2} 秒）",
                arch.num_nodes(),
                arch.pips.len(),
                arch.bels.len(),
                t.elapsed().as_secs_f64()
            );
            let rep = gowin_route::check::check_routing(&arch, &json)?;
            for e in rep.errors.iter().take(30) {
                eprintln!("error: {e}");
            }
            eprintln!("ネット {}、PIP {}、エラー {}", rep.nets, rep.pips, rep.errors.len());
            if !rep.errors.is_empty() {
                anyhow::bail!("配線がモデルと合わない");
            }
        }
        Cmd::Pnr { netlist, output, cst, device, family, top, seed, gpio_pins, sdc, tries, route, gpu, start } => {
            let start = match start {
                Some(f) => Some(Start::from_placed(&serde_json::from_str(&std::fs::read_to_string(f)?)?)),
                None => None,
            };
            let start = start.as_ref();
            let mut json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&netlist)?)?;
            let mut model = PnrModel::load(&family, &device)?;
            model.gpio_pins = gpio_pins;
            model.route_best = route;
            model.gpu = gpu;
            let sdc = match sdc {
                Some(f) => {
                    let src = std::fs::read_to_string(f)?;
                    let froms: Vec<_> = gowin_sta::sdc::false_path_froms(&src).into_iter().map(|(ln, p)| ("SDC".to_string(), ln, p)).collect();
                    tag_false_paths(&mut json, &froms);
                    let sdc = gowin_sta::sdc::parse(&src)?;
                    tag_multicycles(&mut json, &sdc);
                    sdc
                }
                None => Default::default(),
            };
            if tries > 1 {
                let cst = std::fs::read_to_string(&cst)?;
                let (routed, _, _) = pnr_seeds(&model, &json, top.as_deref(), &cst, &device, seed, tries, false, 1.0, &sdc, start)?;
                std::fs::write(&output, serde_json::to_string(&routed)?)?;
                return Ok(());
            }
            let cross = cross_rels(&model, &json, &sdc)?;
            let (placed, log) = pnr(&model, &json, top.as_deref(), &std::fs::read_to_string(&cst)?, &device, seed, false, 1.0, None, None, &sdc, &cross, start)?;
            for l in log {
                eprintln!("{l}");
            }
            std::fs::write(&output, serde_json::to_string(&placed)?)?;
        }
        Cmd::Build { dir, top, output, seed, tries, route, fast, area, speed, no_io_ff, no_replicate, gpu } => {
            let clock = std::time::Instant::now();
            let mut laps: Vec<(&str, f64)> = Vec::new();
            let lap = |what: &'static str, laps: &mut Vec<(&str, f64)>| {
                let t = clock.elapsed().as_secs_f64();
                let prev: f64 = laps.iter().map(|x| x.1).sum();
                laps.push((what, t - prev));
            };
            // 配置配線の表はデバイスだけで決まるので、フロントエンド・合成と並行して作る
            let early = gowin_front::GowinConfig::read(&dir)?;
            let model = match (&early.family, &early.device) {
                (Some(f), Some(d)) => {
                    let (f, d) = (f.clone(), d.clone());
                    Some(std::thread::spawn(move || PnrModel::load(&f, &d)))
                }
                _ => None,
            };
            let (mut d, cfg) = load(&dir, top.as_deref(), &[], None)?;
            check(&d)?;
            lap("フロント", &mut laps);
            let goal = match (area, speed) {
                (true, _) => Goal::Area,
                (_, true) => Goal::Speed,
                _ => Goal::Auto,
            };
            // 小ささを優先した結果が配置配線で制約に間に合わなければ速さ優先で、速さを優先した結果がデバイスに入らなければ
            // 小ささ優先で合成し直す
            let front = (goal != Goal::Area).then(|| d.clone());
            let relaxed = synth_all(&mut d, &cfg, &dir, goal, None)?;
            if relaxed {
                eprintln!("合成: クロックの制約に余裕があるので、小ささを優先した（速さを優先するなら --speed）");
            }
            lap("合成", &mut laps);
            let device = cfg.device.clone().ok_or_else(|| anyhow::anyhow!("[metadata.gowin] device がない"))?;
            let model = model.ok_or_else(|| anyhow::anyhow!("[metadata.gowin] family がない"))?;
            let mut model = model.join().map_err(|_| anyhow::anyhow!("デバイスの表の読み込みが止まった"))??;
            model.io_ff &= !no_io_ff;
            model.gpio_pins = cfg.gpio_pins.clone();
            model.route_best = route;
            model.gpu = gpu;
            let model = model;
            lap("デバイスの表の残り", &mut laps);
            let (cst, mut sdc) = constraints(&cfg, &dir)?;
            veryl_domains(&mut sdc, &d.clock_domains);
            let froms = false_path_froms(&cfg, &dir)?;
            let out_dir = dir.join("build/gowin");
            std::fs::create_dir_all(&out_dir)?;
            let write_mapped = |d: &wir::Design| -> Result<serde_json::Value> {
                let mapped_s = wir::yosys_json::to_string(d);
                let mut mapped: serde_json::Value = serde_json::from_str(&mapped_s)?;
                tag_false_paths(&mut mapped, &froms);
                tag_multicycles(&mut mapped, &sdc);
                let tagged = !froms.is_empty() || !sdc.reg_multis().is_empty() || !sdc.reg_pairs().is_empty();
                std::fs::write(out_dir.join("mapped.json"), if tagged { serde_json::to_string(&mapped)? } else { mapped_s })?;
                Ok(mapped)
            };
            let place_from = |d: &wir::Design, tries: usize, fast: bool, start: Option<&Start>| -> Result<_> {
                check(d)?;
                eprintln!("合成: {}", d.stats().iter().map(|(k, v)| format!("{k} {v}")).collect::<Vec<_>>().join("、"));
                let mapped = write_mapped(d)?;
                pnr_best(&model, &mapped, Some(&d.top), &cst, &device, seed, tries, fast, &sdc, start)
            };
            let place = |d: &wir::Design, tries: usize, fast: bool| place_from(d, tries, fast, None);
            let full = tries.unwrap_or(8);
            // 制約に余裕があれば、最大周波数を伸ばすための探索は要らない
            let quick = relaxed && tries.is_none() && !fast;
            let mut res = if quick { place(&d, 2, true) } else { place(&d, full, fast) };
            lap("配置配線", &mut laps);
            if quick && res.as_ref().is_err_and(|e| !e.is::<SameEverySeed>()) {
                eprintln!("軽い探索では配置配線できなかったので、探索を増やしてやり直す");
                res = place(&d, full, fast);
                lap("配置配線（やり直し）", &mut laps);
            }
            let violated = res.as_ref().is_ok_and(|(_, _, a)| violates(a));
            if relaxed && violated {
                eprintln!("小ささを優先した結果は制約に間に合わないので、速さを優先して合成し直す");
                d = front.clone().expect("小ささを優先したときは残してある");
                synth_all(&mut d, &cfg, &dir, Goal::Speed, None)?;
                lap("合成（やり直し）", &mut laps);
                let small = res;
                res = place(&d, full, fast);
                lap("配置配線（速さ優先）", &mut laps);
                if let Err(e) = &res
                    && does_not_fit(e)
                {
                    eprintln!("速さを優先した結果は入りきらない（{e}）ので、制約に間に合わないが、小ささを優先した結果を使う");
                    res = small;
                }
            } else if !relaxed
                && let Some(f) = front
                && let Err(e) = &res
                && does_not_fit(e)
            {
                eprintln!("速さを優先した結果は入りきらない（{e}）ので、小ささを優先して合成し直す");
                d = f;
                synth_all(&mut d, &cfg, &dir, Goal::Area, None)?;
                lap("合成（やり直し）", &mut laps);
                res = place(&d, full, fast);
                lap("配置配線（小ささ優先）", &mut laps);
            }
            // まだ違反なら、違反の経路の上のファンアウトの大きいネットの元のセルを複製してやり直す
            if !no_replicate
                && let Ok((routed, t, a)) = &mut res
                && violates(a)
            {
                let mut d2 = d.clone();
                if let Some(r) = replicate::replicate(&mut d2, routed, t, &sdc) {
                    eprintln!("タイミング: 違反の経路の上のファンアウトの大きいネット {} 本の元のセルを複製した（写し {} 個）。配置配線をやり直す", r.nets, r.copies);
                    let before = timing_score(a);
                    // 複製の組分けは今の配置の位置で決めたので、今の配置から始める（写しはつながる先の重心へ）
                    let start = Start::from_placed(routed);
                    let mut res2 = place_from(&d2, full, fast, Some(&start));
                    lap("配置配線（複製のあと）", &mut laps);
                    // 前の配置から始めると、探索が狭いので良くならないことがある。そのときは最初から配置し直して、良い方を採る
                    let score2 = |r: &Result<(serde_json::Value, gowin_sta::pnr::PnrTiming, gowin_sta::graph::Analysis)>| r.as_ref().map_or(f64::INFINITY, |(_, _, a)| timing_score(a));
                    // 最初の配置配線が短い（小さな設計）なら、制約に届かないときも最初からの配置を試す
                    let first_secs: f64 = laps.iter().filter(|x| x.0.starts_with("配置配線")).map(|x| x.1).sum();
                    let short = first_secs <= FRESH_RETRY_SECS && res2.as_ref().is_ok_and(|(_, _, a)| violates(a));
                    if score2(&res2) >= before || short {
                        eprintln!(
                            "前の配置から始めた結果が{}ので、最初から配置し直す",
                            if score2(&res2) >= before { "複製の前より良くない" } else { "制約に届かず、最初からの配置も短い" }
                        );
                        let res3 = place(&d2, full, fast);
                        lap("配置配線（複製のあと、最初から）", &mut laps);
                        if score2(&res3) < score2(&res2) {
                            res2 = res3;
                        }
                    }
                    match &res2 {
                        Ok((_, _, a2)) if timing_score(a2) < before => {
                            eprintln!("複製した結果を使う");
                            res = res2;
                            d = d2;
                        }
                        _ => {
                            eprintln!("複製しない結果の方が良いので、そちらを使う");
                            write_mapped(&d)?;
                        }
                    }
                }
            }
            let (mut routed, t, a) = res?;
            // SerDes の CSR は上位モジュールの属性にして、ビットストリームの生成（bits のサブコマンドも）に渡す
            if let Some(f) = &cfg.serdes_csr {
                let txt = std::fs::read_to_string(dir.join(f)).map_err(|e| anyhow::anyhow!("serdes_csr を読めない（{f}）: {e}"))?;
                gowin_bitgen::parse_serdes_csr(&txt)?;
                if let Some(m) = routed["modules"].as_object_mut().and_then(|m| m.values_mut().find(|m| m["attributes"]["top"].is_string() || m["attributes"]["top"].is_number())) {
                    m["attributes"]["GOWIN_SERDES_CSR"] = serde_json::Value::String(txt);
                } else {
                    anyhow::bail!("pnr.json に上位モジュールがない");
                }
            }
            std::fs::write(out_dir.join("pnr.json"), serde_json::to_string(&routed)?)?;
            let rep = t.report(&a);
            std::fs::write(out_dir.join("timing.rpt"), &rep)?;
            let in_io = |cell: &str| {
                let mods = routed["modules"].as_object().into_iter().flat_map(|m| m.values());
                mods.filter_map(|m| m["cells"][cell]["type"].as_str()).any(|t| gowin_route::io_ff(t).is_some())
            };
            for line in rep.lines().filter(|l| l.starts_with("IO ロジックのリセットの到着") || l.starts_with("DHCE の CEN の到着")) {
                eprintln!("タイミング: {line}");
            }
            for c in &a.clocks {
                let cons = c.period.map_or("制約なし".to_string(), |p| {
                    if p >= c.min_period {
                        format!("制約 {:.2} MHz、満たす", 1e6 / p as f64)
                    } else {
                        format!("制約 {:.2} MHz、違反。終点 {}、余裕の和 {:.3} ns", 1e6 / p as f64, c.failing, c.tns as f64 / 1000.0)
                    }
                });
                eprintln!("タイミング: {} 最大 {:.2} MHz（{cons}）", t.net_names[c.net], c.fmax_mhz);
                let ends = [c.path.pins.first(), c.path.pins.last()].map(|p| p.map(|&(p, _)| &t.graph.cell_names[t.graph.pins[p].cell]));
                if let Some(e) = ends.into_iter().flatten().find(|e| in_io(e))
                    && c.period.is_some_and(|p| p < c.min_period)
                {
                    eprintln!("ヒント: いちばん遅い経路は IO の中に入れた FF（{e}）を通る。--no-io-ff なら論理セルに置くので、間に合うことがある");
                }
                if c.hold_slack < 0 {
                    eprintln!("警告: ホールド違反 {:.3} ns", c.hold_slack as f64 / 1000.0);
                }
            }
            for x in &a.cross {
                let Some(k) = &x.check else { continue };
                let name = |d: gowin_sta::graph::Domain| {
                    format!("{}{}", t.net_names[d.net], if d.edge == gowin_sta::delay::Edge::Neg { "（立ち下がり）" } else { "" })
                };
                let ok = if k.slack >= 0 {
                    "満たす".to_string()
                } else {
                    format!("違反。終点 {}、余裕の和 {:.3} ns", k.failing, k.tns as f64 / 1000.0)
                };
                eprintln!(
                    "タイミング: {} → {} 余裕 {:.3} ns（端の間隔 {:.3} ns、{ok}）",
                    name(x.from),
                    name(x.to),
                    k.slack as f64 / 1000.0,
                    k.rel.setup as f64 / 1000.0
                );
                if k.hold_slack < 0 {
                    eprintln!("警告: ホールド違反 {:.3} ns", k.hold_slack as f64 / 1000.0);
                }
            }
            for w in rep.lines().filter(|l| l.starts_with("警告")) {
                eprintln!("{w}");
            }
            let fs = gowin_bitgen::generate(&model.db, &routed)?;
            let output = output.unwrap_or_else(|| out_dir.join(format!("{}.fs", d.top)));
            std::fs::write(&output, fs)?;
            lap("ビットストリーム", &mut laps);
            eprintln!("ビットストリーム: {}", output.display());
            eprintln!(
                "時間: 計 {:.1} 秒（{}）",
                clock.elapsed().as_secs_f64(),
                laps.iter().map(|(k, v)| format!("{k} {v:.1}")).collect::<Vec<_>>().join("、")
            );
        }
        Cmd::Sta { netlist, device, family, speed, sdc, endpoints, nextpnr_bsram_timing } => {
            let mut json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&netlist)?)?;
            let db = gowin_chipdb::ChipDb::load(&gowin_chipdb::find_apycula_dir()?, &family)?;
            let arch = gowin_chipdb::arch::Arch::build(&db.dev);
            let sdc = match sdc {
                Some(f) => {
                    let src = std::fs::read_to_string(f)?;
                    let froms: Vec<_> = gowin_sta::sdc::false_path_froms(&src).into_iter().map(|(ln, p)| ("SDC".to_string(), ln, p)).collect();
                    tag_false_paths(&mut json, &froms);
                    let sdc = gowin_sta::sdc::parse(&src)?;
                    tag_multicycles(&mut json, &sdc);
                    sdc
                }
                None => Default::default(),
            };
            let speed = speed.map_or_else(|| gowin_sta::delay::speed_of(&db.dev, &device), Ok)?;
            let (mut t, a) = sta(&db, &arch, &json, &speed, &sdc, nextpnr_bsram_timing)?;
            print!("{}", t.report(&a));
            // 調べもの用: 接続ごとの (dx, dy, 配線遅延, 配置の見積もり, 重要度) を書き出す
            if let Some(f) = std::env::var_os("GOWIN_STA_CONNS") {
                let dm = gowin_sta::delay::DelayModel::new(&db.dev, &arch, &speed)?;
                let pip = gowin_sta::route_delay::pip_delays(&arch, &dm);
                let table = gowin_place::timing::DelayTable::build(&arch, &pip);
                let mut out = String::new();
                for (net, sinks) in t.graph.sinks.iter().enumerate() {
                    let Some(dn) = t.graph.driver[net].and_then(|p| t.nodes.get(&p)) else { continue };
                    let (dx, dy, _) = arch.node_root[*dn as usize];
                    for &s in sinks {
                        let Some(sn) = t.nodes.get(&s) else { continue };
                        let (sx, sy, _) = arch.node_root[*sn as usize];
                        let est = table.get((dx as u32, dy as u32), (sx as u32, sy as u32));
                        out += &format!("{} {} {} {} {:.3} {}\n", dx.abs_diff(sx), dy.abs_diff(sy), t.route[s].max, est, a.crit[s], sinks.len());
                    }
                }
                std::fs::write(f, out)?;
            }
            // 調べもの用: 余裕の小さい経路（GOWIN_STA_PATHS_N 本、既定 200）を 1 行ずつ書き出す:
            // 余裕、LUT 段数、セルの遅延、配線の遅延、経路上の最大ファンアウトとそのネット、起点・終点のネット
            if let Some(f) = std::env::var_os("GOWIN_STA_PATHS") {
                let n: usize = std::env::var("GOWIN_STA_PATHS_N").ok().and_then(|v| v.parse().ok()).unwrap_or(200);
                t.graph.report_paths = n;
                let pa = t.analyze(&sdc);
                let g = &t.graph;
                let mut out = String::new();
                for (path, slack) in &pa.top_paths {
                    let (mut luts, mut cell, mut wire, mut fo, mut fo_net) = (0, 0i64, 0i64, 0usize, String::new());
                    let mut prev = path.launch_latency;
                    for &(p, at) in &path.pins {
                        let pin = &g.pins[p];
                        if pin.out {
                            let ty = &g.cell_types[pin.cell];
                            if ty.starts_with("LUT") || ty.starts_with("MUX2") {
                                luts += 1;
                            }
                            let k = g.sinks[pin.net].len();
                            if k > fo {
                                fo = k;
                                fo_net = t.net_names[pin.net].clone();
                            }
                            cell += at - prev;
                        } else {
                            wire += at - prev;
                        }
                        prev = at;
                    }
                    let first = &g.pins[path.pins[0].0];
                    let last = &g.pins[path.pins.last().unwrap().0];
                    out += &format!(
                        "{:.3} luts={luts} cell={:.3} wire={:.3} fo={fo} {fo_net} | {} -> {}.{}\n",
                        *slack as f64 / 1000.0,
                        cell as f64 / 1000.0,
                        wire as f64 / 1000.0,
                        t.net_names[first.net],
                        g.cell_names[last.cell],
                        last.port
                    );
                }
                std::fs::write(f, out)?;
            }
            if let Some(f) = endpoints {
                let v: Vec<_> = a
                    .endpoints
                    .iter()
                    .map(|e| {
                        let p = &t.graph.pins[e.pin];
                        let ev = |d: gowin_sta::graph::Domain| {
                            format!("{} {}", if d.edge == gowin_sta::delay::Edge::Pos { "posedge" } else { "negedge" }, t.net_names[d.net])
                        };
                        serde_json::json!({"cell": t.graph.cell_names[p.cell], "port": p.port, "from": ev(e.from), "to": ev(e.to), "ps": e.arrival})
                    })
                    .collect();
                std::fs::write(f, serde_json::to_string(&v)?)?;
            }
        }
        Cmd::Route { netlist, output, family, device } => {
            let mut json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&netlist)?)?;
            if let Some(device) = device {
                let model = PnrModel::load(&family, &device)?;
                let nets = gowin_route::pnrjson::extract_nets(&model.arch, &json)?;
                let t = std::time::Instant::now();
                let routes = route_timing(&model, &json, &nets.nets, None, false, &Default::default())?;
                let npips: usize = routes.iter().map(|r| r.pips.len()).sum();
                eprintln!("ネット {}、PIP {}（{:.2} 秒）", nets.nets.len(), npips, t.elapsed().as_secs_f64());
                gowin_route::pnrjson::write_routing(&model.arch, &mut json, &nets.nets, &routes);
            } else {
                let db = gowin_chipdb::ChipDb::load(&gowin_chipdb::find_apycula_dir()?, &family)?;
                let arch = gowin_chipdb::arch::Arch::build(&db.dev);
                let nets = gowin_route::pnrjson::extract_nets(&arch, &json)?;
                let t = std::time::Instant::now();
                let routes = gowin_route::router::route(&arch, &nets.nets, &Default::default())?;
                let npips: usize = routes.iter().map(|r| r.pips.len()).sum();
                eprintln!("ネット {}、PIP {}（{:.2} 秒）", nets.nets.len(), npips, t.elapsed().as_secs_f64());
                gowin_route::pnrjson::write_routing(&arch, &mut json, &nets.nets, &routes);
            }
            std::fs::write(&output, serde_json::to_string(&json)?)?;
        }
        Cmd::Pack { netlist, output, family, apycula } => {
            let json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&netlist)?)?;
            let family = match family {
                Some(f) => f,
                None => json["modules"]
                    .as_object()
                    .and_then(|m| m.values().next())
                    .and_then(|m| m["settings"]["packer.chipdb"].as_str())
                    .map(String::from)
                    .ok_or_else(|| anyhow::anyhow!("デバイスが分からない。-d で指定してください"))?,
            };
            let dir = match apycula {
                Some(d) => d,
                None => gowin_chipdb::find_apycula_dir()?,
            };
            let db = gowin_chipdb::ChipDb::load(&dir, &family)?;
            std::fs::write(&output, gowin_bitgen::generate(&db, &json)?)?;
        }
    }
    Ok(())
}
