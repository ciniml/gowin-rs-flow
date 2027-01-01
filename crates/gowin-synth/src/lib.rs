//! WIR の論理合成（GOWIN の LUT4 系 FPGA 向け）。
//!
//! 出力は Yosys `synth_gowin` と同じセル（IBUF・OBUF・TBUF・IOBUF、LUT1〜4、ALU、DFF 系）からなる WIR で、
//! Yosys JSON にすれば nextpnr-himbaechel にそのまま渡せる（交換点 B）。
//!
//! パスの順序:
//! 1. [`iomap`]: トップのポートに IBUF・OBUF・TBUF・IOBUF を入れる
//! 2. [`ffopt::extract_ce`]: FF の D 入力の「保持」マルチプレクサをクロックイネーブルにする
//! 3. [`mem`]: メモリを BSRAM（SDPB・SP・pROM）、SSRAM（RAM16SDP4）か FF にする
//! 4. [`mul`]: 乗算を DSP の乗算器（MULT9X9・MULT18X18）か部分積の加算にする
//!    [`dspreg`]: 乗算器の前後の FF を乗算器の中のレジスタに取り込む
//! 5. [`arith::fold_const_select`] で `K + (s ? x - 1 : x + 1)` を `x + (s ? K - 1 : K + 1)` の 1 つの加算に、
//!    [`arith::shorten_arith`] で `(p + q) + 1` を 1 本の引き算に、上位が片方 0 の比較を狭い比較にする。
//!    [`arith::trim_arith`] で加減算の下位の、計算のいらないビットを外す
//!    [`ffopt::const_ffs`] で値の変わらない FF（D が電源投入時の値の定数か自分の Q）を定数にする
//!    [`ffmap`] で FF を Gowin の DFF 系プリミティブにする（1 ビットずつ）
//! 6. [`arith`]: 加減算・大小比較を ALU のキャリーチェーンにする（そのあと `const_ffs` をもう一度、`merge_ffs` で同じ値になる FF をまとめる。保持する FF も）。
//!    幅の小さいものは (種類, 幅) ごとに LUT で作ってみて、小さくなるなら LUT にする（`choose_lut_arith`）
//! 7. [`lutmap`]: 残りの組合せ回路を AIG にして LUT4 と MUX2_LUT5〜8 に割り当てる

pub mod addtree;
pub mod aig;
pub mod arith;
pub mod choice;
mod clocks;
pub mod dspreg;
pub mod ffmap;
pub mod ffopt;
pub mod fraig;
pub mod iomap;
pub mod lutmap;
pub mod lutpack;
pub mod mem;
pub mod mul;
pub mod muladd;
pub mod narrow;
pub mod pmux;
pub mod prim;
pub mod refactor;
pub mod rewrite;
pub mod rom;
mod sop;

use std::collections::{BTreeMap, BTreeSet, HashMap};

use wir::{CellId, CellKind, Design, Net};

/// 合成の設定。
#[derive(Clone, Debug)]
pub struct SynthOptions {
    /// この幅以下の加減算・比較は ALU にせず LUT で作る（Yosys は 2。3 にすると hdmi_hw で LUT＋ALU が減り、ほかの例は変わらない）。
    pub alu_min_width: usize,
    /// この幅以下の加減算・比較は、(種類, 幅) ごとに LUT で作ってみて、小さくなるなら LUT にする（0 なら試さない）。
    pub alu_lut_max_width: usize,
    /// ほぼ定数を足すだけの加算（カウンタなど）で、LUT で作る形も試す幅の上限。桁上げは浅い木にするので、広くても遅くならない。
    pub inc_lut_max_width: usize,
    /// 優先カットの数（ノードあたりに残すカットの数）。
    pub cuts_per_node: usize,
    /// 厳密な面積（exact area）での選び直しの回数（area flow での面積回復のあと）。
    pub exact_area_rounds: usize,
    /// exact area のあと、複数の根が使う LUT を、根をまとめて替えて消せるか試す（[`lutmap`]）。
    pub eliminate: bool,
    /// LUT マップで、AIG の別の形（書き換えたもの、fraig の前の形）を選択肢として使う（[`choice`]）。
    pub choices: bool,
    /// 少ない入力だけで決まる論理（`case` の定数表など）を真理値表から作り直す（[`rom`]）。
    pub rom: bool,
    /// 遅い経路の論理を浅い積和形に作り直したものを、LUT マップの選択肢に加える（[`sop`]）。
    pub sop: bool,
    /// その作り直しで目指す深さ（今のいちばん遅い経路に対する %）。
    pub sop_target: u32,
    /// その作り直しを重ねる回数。
    pub sop_rounds: usize,
    /// 加減算を ALU と LUT のどちらで作るかを、面積 × 最長の到着時刻^これ で選ぶ（0 なら面積だけ）。
    pub delay_weight: f64,
    /// クロックの制約: ポート名 → 周期（ps）。空なら制約を見ずに速さを優先する。
    ///
    /// 全部のクロックが見積もりで制約に間に合うなら、遅い経路の作り直しをやめ、制約まで遅くしてよいものとして小さくする。
    pub clock_periods: HashMap<String, i64>,
    /// `set_false_path -from` の FF の出力の名前（`Design::names` のキーと、ビット。None なら全ビット）。LUT マップの遅延の
    /// 見積もりで、ここから出る経路を見ない（[`lutmap`]）。
    pub false_path_from: Vec<(String, Option<usize>)>,
    /// LUT マップの遅延の見積もりで、ALU の I0・I1 から SUM・COUT までに足す遅延（LUT 1 段 = 20 の単位）。GW5A では
    /// ALU を 1 個通る経路が LUT を 1 段通る経路より 0.28 ns 遅い（GW1N・GW2A では逆に 0.2 ns 速い。STA の遅延の表）。
    pub alu_in_extra: u32,
    /// 見積もりの時刻の 1 単位（LUT 1 段 = 20）を何 ps と見るか。制約に間に合うかどうかは、余裕を見た値で判断する。
    pub unit_ps: f64,
    /// LUT マップで、制約に余裕のある経路を遅くしてよい（[`synthesize`] が決める）。
    pub relax: bool,
    /// LUT マップのあとに LUT のまとまりを少ない LUT で作り直す回数の上限（[`lutpack`]）。0 なら行わない。
    pub lut_pack_rounds: usize,
    /// LUT にした結果を論理に戻して作り直す回数の上限（`refine`）。
    pub refine_rounds: usize,
    /// 面積回復の反復回数。
    pub area_rounds: usize,
    /// MUX2_LUT5〜8 を使う。
    pub wide_luts: bool,
    /// このビット数以上の RAM（書き込みのあるメモリ）を BSRAM にする。
    pub bsram_ram_min_bits: usize,
    /// このビット数以上の ROM（定数の配列）を BSRAM にする。小さい ROM は LUT の方が安い。
    pub bsram_rom_min_bits: usize,
    /// 読み書きのクロックが同じ SDPB で、書き込む前の値を読む読み出しと同じ番地への書き込みが同時に起きたときに、
    /// 書き込みを 1 クロック遅らせて書き込む前の値を正しく出す（[`mem`]。既定は false: 公式ツールと同じく何もせず、
    /// そのときの値は決まらない）。gowin.toml の `bsram_collision = "forward"`。
    pub bsram_forward_old: bool,
    /// BSRAM にしない RAM を SSRAM（RAM16SDP4）にする。
    pub ssram: bool,
    /// SSRAM にする RAM の最小のビット数と最大の語数（大きいと読み出しのマルチプレクサが大きくなる）。
    pub ssram_min_bits: usize,
    pub ssram_max_depth: usize,
    /// このビット数以下で SSRAM にできるメモリは、BSRAM にできても SSRAM にする。公式ツールは同期読み出しの
    /// 64×8・128×4（512 ビット）までを SSRAM、64×16・128×8（1024 ビット）からを BSRAM にする。
    pub ssram_pref_max_bits: usize,
    /// 16 語以下・この幅以下の非同期読み出しのメモリは、番地の FF を取り込んで BSRAM にすることをせず、SSRAM にする。
    pub ssram_async_max_width: usize,
    /// SSRAM を使わないとき（`ssram = false`）、書き込み 1 個でこのビット数以下のメモリは BSRAM にせず FF にする（0 なら使わない）。
    /// GW5AT-60B の公式ツールは 4 語 × 96 ビットを FF、256 語 × 75 ビットを BSRAM にする。
    /// 調べもの用（環境変数 GOWIN_SYNTH_OPTS="small_mem_ff_max_bits=512"）。SLogic32U3 では uclk が上がり pclk が下がったので、既定では使わない。
    pub small_mem_ff_max_bits: usize,
    /// 乗算を DSP の乗算器にする。
    pub dsp: bool,
    /// 使える 9x9 の乗算器の数（MULT18X18 は 2 つ使う。GW1N-9C は 40）。
    pub dsp_mult9_slots: usize,
    /// 入力の大きい方の幅がこれ未満の乗算は DSP にしない（Yosys の `synth_gowin` の MULT9X9 の最小幅と同じ 4）。
    pub dsp_min_width: usize,
    /// 乗算器の前後の FF を乗算器の中のレジスタ（AREG・BREG・PIPE_REG・OUT_REG）に取り込む。
    pub dsp_regs: bool,
    /// 積と和の組み合わせ（`a * b + c`、`acc += a * b` など）を DSP の積和（MULTALU18X18・MULTADDALU18X18）にする。
    pub dsp_alu: bool,
    /// GW5A の FF の種類だけを使う（[`ffmap`]）。
    pub gw5a_ffs: bool,
    /// GW5A 系の DSP のタイルの数。0 でなければ、乗算を GW5A の乗算器（MULT12X12・MULTALU27X18）にする（[`mul`]）。
    pub dsp5a_tiles: usize,
}

impl Default for SynthOptions {
    fn default() -> Self {
        SynthOptions {
            alu_min_width: 3,
            alu_lut_max_width: 6,
            inc_lut_max_width: 64,
            cuts_per_node: 8,
            refine_rounds: 4,
            area_rounds: 2,
            exact_area_rounds: 2,
            eliminate: true,
            choices: true,
            rom: true,
            sop: true,
            sop_target: 50,
            sop_rounds: 2,
            delay_weight: 1.0,
            clock_periods: HashMap::new(),
            false_path_from: Vec::new(),
            alu_in_extra: 0,
            bsram_forward_old: false,
            unit_ps: 100.0,
            relax: false,
            lut_pack_rounds: 4,
            wide_luts: true,
            bsram_ram_min_bits: 64,
            bsram_rom_min_bits: 1024,
            ssram: true,
            ssram_min_bits: 32,
            ssram_max_depth: 128,
            ssram_pref_max_bits: 512,
            ssram_async_max_width: 16,
            small_mem_ff_max_bits: 0,
            dsp: true,
            dsp_mult9_slots: 40,
            dsp_min_width: 4,
            dsp_regs: true,
            dsp_alu: true,
            dsp5a_tiles: 0,
            gw5a_ffs: false,
        }
    }
}

impl SynthOptions {
    /// `"choices=0,lut_pack_rounds=0"` のような文字列で設定を変える（調べもの用）。
    pub fn set_from_str(&mut self, s: &str) -> Result<(), String> {
        for kv in s.split(',').map(str::trim).filter(|kv| !kv.is_empty()) {
            let (k, v) = kv.split_once('=').ok_or_else(|| format!("合成の設定 {kv} に = がない"))?;
            let n = || v.parse::<usize>().map_err(|_| format!("合成の設定 {k} の値 {v} が数でない"));
            let b = || Ok::<bool, String>(n()? != 0);
            match k {
                "alu_min_width" => self.alu_min_width = n()?,
                "alu_lut_max_width" => self.alu_lut_max_width = n()?,
                "inc_lut_max_width" => self.inc_lut_max_width = n()?,
                "cuts_per_node" => self.cuts_per_node = n()?,
                "exact_area_rounds" => self.exact_area_rounds = n()?,
                "eliminate" => self.eliminate = b()?,
                "choices" => self.choices = b()?,
                "rom" => self.rom = b()?,
                "sop" => self.sop = b()?,
                "delay_weight" => self.delay_weight = n()? as f64 / 100.0,
                "unit_ps" => self.unit_ps = n()? as f64,
                "sop_rounds" => self.sop_rounds = n()?,
                "sop_target" => self.sop_target = n()? as u32,
                "lut_pack_rounds" => self.lut_pack_rounds = n()?,
                "refine_rounds" => self.refine_rounds = n()?,
                "area_rounds" => self.area_rounds = n()?,
                "wide_luts" => self.wide_luts = b()?,
                "ssram" => self.ssram = b()?,
                "ssram_pref_max_bits" => self.ssram_pref_max_bits = n()?,
                "small_mem_ff_max_bits" => self.small_mem_ff_max_bits = n()?,
                "dsp" => self.dsp = b()?,
                "dsp_regs" => self.dsp_regs = b()?,
                "dsp_alu" => self.dsp_alu = b()?,
                _ => return Err(format!("合成の設定 {k} はない")),
            }
        }
        Ok(())
    }
}

/// 合成全体を実行する。戻り値: クロックの制約に余裕があり、小ささを優先したか（[`SynthOptions::clock_periods`]）。
pub fn synthesize(design: &mut Design, opts: &SynthOptions) -> Result<bool, String> {
    iomap::insert_io_buffers(design);
    iomap::merge_diff_buffers(design)?;
    muladd::widen_ext_muls(design);
    narrow::narrow_arith(design);
    ffopt::extract_srst(design);
    ffopt::extract_ce(design);
    wir::clean::cse(design);
    wir::clean::clean(design);
    mem::map_memories(design, opts)?;
    ffopt::extract_ce(design);
    ffopt::extract_ce_bits(design, &opts.clock_periods);
    wir::clean::clean(design);
    let slots = if opts.dsp5a_tiles > 0 {
        opts.dsp5a_tiles.saturating_sub(dspreg::dsp5a_tiles_used(design))
    } else {
        opts.dsp_mult9_slots
    };
    let used = muladd::map_muladd(design, opts, slots);
    mul::map_mul(design, opts, used);
    if opts.dsp_regs {
        dspreg::absorb_dsp_regs(design);
        if opts.dsp5a_tiles > 0 {
            dspreg::absorb_dsp5a_regs(design, opts.dsp5a_tiles);
        }
        wir::clean::clean(design);
    }
    arith::fold_const_select(design);
    arith::shorten_arith(design);
    arith::share_sub_lt(design);
    arith::trim_arith(design);
    ffopt::const_ffs(design);
    pmux::parallel_mux(design);
    addtree::balance_adds(design);
    wir::clean::cse(design);
    wir::clean::clean(design);
    ffopt::fold_ce(design);
    ffmap::map_flipflops(design, opts.gw5a_ffs);
    if !opts.clock_periods.is_empty() {
        let relaxed = SynthOptions { sop: false, delay_weight: 0.0, relax: true, ..opts.clone() };
        if let Some(d) = choose_lut_arith(design, &relaxed) {
            *design = d;
            name_unnamed_ffs(design);
            return Ok(true);
        }
    }
    let fast = SynthOptions { relax: false, ..opts.clone() };
    *design = choose_lut_arith(design, &fast).expect("制約を見ないときは必ず決まる");
    name_unnamed_ffs(design);
    Ok(false)
}

fn is_dff(k: &CellKind) -> bool {
    matches!(k, CellKind::Target { prim, .. } if prim.starts_with("DFF"))
}

/// 名前のない FF の出力に、D の名前（`<D>$q`）か、なければ行き先の FF の名前（`<行き先>$in`）を付ける。
/// 途中の段で作った FF も、タイミングの報告などで元の設計のどこか分かるように。
fn name_unnamed_ffs(d: &mut Design) {
    let mut name_of: HashMap<Net, String> = HashMap::new();
    for (k, v) in &d.names {
        for (b, n) in v.iter().enumerate() {
            name_of.entry(*n).or_insert_with(|| if v.width() == 1 { k.clone() } else { format!("{k}[{b}]") });
        }
    }
    // ネット → それを入力に持つ FF（LUT などを 1 段まで通す）
    let mut sink_ff: HashMap<Net, Net> = HashMap::new();
    // 順序を決めるために BTreeMap（HashMap だと、どの FF の名前が付くかが実行ごとに変わり、配置まで変わった）
    let mut via: BTreeMap<Net, Vec<Net>> = BTreeMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        let id = CellId(i as u32);
        let mut ins = Vec::new();
        c.kind.for_each_input(|n| ins.push(n));
        if is_dff(&c.kind) {
            let q = Net::Cell(id, 0);
            for n in ins {
                sink_ff.entry(n).or_insert(q);
            }
        } else if c.output_width(d) == 1 {
            via.entry(Net::Cell(id, 0)).or_default().extend(ins);
        }
    }
    for (o, ins) in &via {
        if let Some(&q) = sink_ff.get(o) {
            for n in ins {
                sink_ff.entry(*n).or_insert(q);
            }
        }
    }
    let mut add = Vec::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Target { prim, inputs, .. } = &c.kind else { continue };
        if !prim.starts_with("DFF") {
            continue;
        }
        let q = d.output(CellId(i as u32));
        if q.iter().any(|n| name_of.contains_key(n)) {
            continue;
        }
        let dn = inputs.iter().find(|(p, _)| p == "D").map(|(_, v)| v.clone()).unwrap_or_default();
        let base = dn.iter().find_map(|n| name_of.get(n)).map(|n| format!("{n}$q")).or_else(|| {
            q.iter().find_map(|n| sink_ff.get(n).and_then(|s| name_of.get(s))).map(|n| format!("{n}$in"))
        });
        if let Some(b) = base {
            add.push((b, q));
        }
    }
    for (b, q) in add {
        let mut k = b.clone();
        let mut j = 1;
        while d.names.contains_key(&k) {
            k = format!("{b}{j}");
            j += 1;
        }
        d.names.insert(k, q);
    }
}

/// 合成の最後の段の結果。
struct Finished {
    /// 面積（配置で足されるものを含めた見積もり [`arith::area_estimate`]）と深さの点。小さいほど良い
    score: f64,
    /// 面積（[`arith::area_estimate`]）
    area: f64,
    worst: u32,
    /// 余裕のあるクロックを除いた最長（[`lutmap::Estimate::worst_tight`]）
    tight: u32,
    /// 見積もりでクロックの制約に間に合う（[`lutmap::Estimate::met`]）
    met: bool,
    design: Design,
}

/// 加減算・比較を ALU にして、残りを LUT にする（合成の最後の段）。
fn finish(mut d: Design, opts: &SynthOptions, lut: &BTreeSet<ArithClass>, memo: &lutpack::Memo) -> Finished {
    arith::map_arith(&mut d, opts, lut);
    ffopt::const_ffs(&mut d); // ALU の下位ビットを外して定数とわかった D
    ffopt::merge_ffs(&mut d);
    wir::clean::clean(&mut d);
    match lutmap::prepare(&d, opts, false) {
        Some(p) => emit(&d, &p.map(&d, opts, &lutmap::QUICK), opts, memo, false),
        None => {
            let met = !opts.clock_periods.is_empty();
            let est = lutmap::Estimate { worst: 0, worst_tight: 0, met };
            let area = arith::area_estimate(&d, opts.gw5a_ffs) as f64;
            Finished { score: est.score(area, opts), area, worst: 0, tight: 0, met, design: d }
        }
    }
}

/// LUT マップの結果を設計に入れて、LUT をまとめ直す。
///
/// `strict` でないときは、制約まで緩めていても（`opts.relax`）間に合わない形を捨てない。最初の LUT マップ（[`lutmap::QUICK`]）の
/// 深さは磨いたあと（[`refine`]）よりかなり深い（CPU で 1.5 倍）ので、間に合うかは磨いたあとで決める。
fn emit(d: &Design, m: &lutmap::Mapped, opts: &SynthOptions, memo: &lutpack::Memo, strict: bool) -> Finished {
    let mut t = d.clone();
    m.emit(&mut t);
    wir::clean::clean(&mut t);
    lutpack::lutpack(&mut t, opts.lut_pack_rounds, memo);
    // 磨くとき（strict。加減算の作り方は決まっている）は、余裕のあるクロックの深さを見ずに形を比べる。余裕のあるクロックの
    // わずかな深さの差で、小さい形を捨てていた（DisplayPort の aux_ch_inst の読み出しのマルチプレクサで ±250 LUT）。
    // 加減算の作り方を選ぶとき（strict でない）は、どの経路が遅いかで決まるので、全部のクロックの最長で比べる
    let est = if strict { tight_estimate(&m.est) } else { lutmap::Estimate { met: true, ..m.est } };
    let area = arith::area_estimate(&t, opts.gw5a_ffs) as f64;
    Finished { score: est.score(area, opts), area, worst: m.est.worst, tight: m.est.worst_tight, met: m.est.met, design: t }
}

/// 磨くときに形を比べる見積もり（余裕のあるクロックを除いた最長）。
fn tight_estimate(e: &lutmap::Estimate) -> lutmap::Estimate {
    lutmap::Estimate { worst: e.worst_tight.max(1), ..*e }
}

/// LUT にした設計を論理に戻し、形とやり方（[`lutmap::RECIPES`]）を変えて LUT マップし直すことをくり返して、小さくする。
///
/// 1 回で減る量は少なく、途中で少し増えてからの方が減ることもある。なので良いものを [`BEAM`] 個まで残し、まだ試していない
/// ものから続ける。
fn refine(mut first: Finished, opts: &SynthOptions, memo: &lutpack::Memo) -> Finished {
    /// 残す数。
    const BEAM: usize = 3;
    // 磨いたものと同じ物差しで比べる
    let est = lutmap::Estimate { worst: first.worst, worst_tight: first.tight, met: first.met };
    first.score = tight_estimate(&est).score(first.area, opts);
    if opts.relax && !first.met {
        // 磨いて間に合うものがあれば、そちらを採る
        first.score = f64::INFINITY;
    }
    let tm = std::env::var("GOWIN_SYNTH_TIME").is_ok();
    let t0 = std::time::Instant::now();
    // (試したか, 結果)
    let mut pool = vec![(false, first)];
    for round in 0..opts.refine_rounds {
        let from: Vec<&Design> = pool.iter_mut().filter_map(|x| (!std::mem::replace(&mut x.0, true)).then_some(&x.1.design)).collect();
        if from.is_empty() {
            break;
        }
        let one = |d: &Design| -> Vec<Finished> {
            let mut d = d.clone();
            lutpack::unlut(&mut d);
            wir::clean::clean(&mut d);
            let Some(p) = lutmap::prepare(&d, opts, true) else { return Vec::new() };
            let (d, p) = (&d, &p);
            std::thread::scope(|sc| {
                let hs: Vec<_> = lutmap::RECIPES.iter().map(|r| sc.spawn(move || emit(d, &p.map(d, opts, r), opts, memo, true))).collect();
                hs.into_iter().map(|h| h.join().expect("合成の試しが止まった")).collect()
            })
        };
        let new: Vec<Finished> = std::thread::scope(|sc| {
            let hs: Vec<_> = from.into_iter().map(|d| sc.spawn(|| one(d))).collect();
            hs.into_iter().flat_map(|h| h.join().expect("合成の試しが止まった")).collect()
        });
        if tm {
            let v: Vec<String> = new.iter().map(|x| format!("{:.1}", x.score)).collect();
            eprintln!("refine {round}: 今まで {:.1}、{}（{:.2} 秒）", pool[0].1.score, v.join(" "), t0.elapsed().as_secs_f64());
        }
        pool.extend(new.into_iter().filter(|x| x.score.is_finite()).map(|x| (false, x)));
        pool.sort_by(|a, b| a.1.score.total_cmp(&b.1.score));
        pool.dedup_by(|a, b| a.1.score == b.1.score && a.1.worst == b.1.worst);
        pool.truncate(BEAM);
    }
    pool.swap_remove(0).1
}

/// 加減算・比較の (種類, 幅)。
type ArithClass = (arith::ArithOp, usize);

/// 加減算の作り方を選んだあと、一緒に磨いて比べ直す形の、磨く前の点の上限（採った形の点に対する倍率）。
const REFINE_NEAR: f64 = 1.1;
/// 一緒に磨いて比べ直す形の数の上限（採った形のほか）。
const REFINE_ALT: usize = 2;

/// ALU にせず LUT で作る加減算・比較の (種類, 幅) を選び、その形で最後まで合成した設計を返す。
///
/// 小さな加減算は、まわりの論理（結果を選ぶ Mux など）と一緒に LUT にした方が小さいことも、ALU の方が小さいこともある
/// （hdmi_hw の TMDS では、`cnt ± diff` の 4 通りを選ぶ 5 ビットの加減算は LUT、1 の数を数える 4 ビットの加算は ALU の方が小さい）。
/// そこで幅が `alu_lut_max_width`（カウンタのようなほぼ定数の加算は `inc_lut_max_width`）以下の (種類, 幅) を 1 つずつ LUT にして最後まで合成してみて、配置で足されるものを含めた
/// 見積もり（[`arith::area_estimate`]）と最長の到着時刻から決まる点（`delay_weight`）が減るなら採る。
///
/// 1 回の試し（[`finish`]、LUT マップまで）は大きな設計で数秒かかるので、今の選び方に候補を 1 つ足したものを
/// 並行して試し、いちばん減るものを採る。減るものがなくなるまで繰り返す（片方だけでは効かず両方で効く組み合わせ
/// ＝加算と減算の結果を選ぶ Mux も、1 つ採ったあとの回で拾える）。最後に試した結果をそのまま使う（合成し直さない）。
///
/// `opts.relax` で、磨いたあとの形が見積もりで制約に間に合わないなら None。
fn choose_lut_arith(d: &Design, opts: &SynthOptions) -> Option<Design> {
    let max_width = |op: &arith::ArithOp| match op {
        arith::ArithOp::Inc => opts.inc_lut_max_width,
        _ => opts.alu_lut_max_width,
    };
    let cand: Vec<_> =
        arith::alu_classes(d, opts).into_iter().filter(|(op, w)| *w <= max_width(op)).collect();
    let t0 = std::time::Instant::now();
    let threads = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1).max(1);
    let memo = lutpack::Memo::default();
    // 試した選び方 → (見積もり、その形の設計)
    let mut done: BTreeMap<BTreeSet<ArithClass>, Finished> = BTreeMap::new();
    let eval = |done: &mut BTreeMap<BTreeSet<ArithClass>, Finished>, todo: Vec<BTreeSet<ArithClass>>| {
        let todo: Vec<_> = todo.into_iter().filter(|s| !done.contains_key(s)).collect::<BTreeSet<_>>().into_iter().collect();
        for chunk in todo.chunks(threads) {
            std::thread::scope(|sc| {
                let hs: Vec<_> = chunk.iter().map(|s| (s, sc.spawn(|| finish(d.clone(), opts, s, &memo)))).collect();
                for (s, h) in hs {
                    let x = h.join().expect("合成の試しが止まった");
                    log::debug!("LUT にする加減算 {s:?}: {}", x.score);
                    done.insert(s.clone(), x);
                }
            });
        }
    };
    let with = |lut: &BTreeSet<ArithClass>, add: &[ArithClass]| {
        let mut s = lut.clone();
        s.extend(add.iter().copied());
        s
    };
    let mut lut: BTreeSet<ArithClass> = BTreeSet::new();
    loop {
        // 試すもの: 今の形、候補を 1 つ足したもの、残りを全部足したもの（多くはどれも減るので、先に試しておく）
        let next = |lut: &BTreeSet<ArithClass>| {
            let rest: Vec<ArithClass> = cand.iter().filter(|c| !lut.contains(c)).copied().collect();
            let mut v = vec![lut.clone()];
            v.extend(rest.iter().map(|c| with(lut, &[*c])));
            v.push(with(lut, &rest));
            (rest, v)
        };
        let (rest, todo) = next(&lut);
        eval(&mut done, todo);
        let base = done[&lut].score;
        let mut better: Vec<(f64, ArithClass)> =
            rest.iter().map(|c| (done[&with(&lut, &[*c])].score, *c)).filter(|x| x.0 < base).collect();
        better.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        let Some(&(best, c)) = better.first() else { break };
        // 減るものをまとめて採ってみる。まとめた方が 1 つだけより悪ければ、いちばん減る 1 つだけ採る。
        // まとめたものを採ることが多いので、その次の回に試すものも一緒に並行して試しておく
        let all = with(&lut, &better.iter().map(|x| x.1).collect::<Vec<_>>());
        eval(&mut done, next(&all).1);
        lut = if better.len() > 1 && done[&all].score < best { all } else { with(&lut, &[c]) };
        // もう試さない形（採った組を含まないもの）の設計は捨てる。大きな設計ではメモリを食う
        done.retain(|s, _| s.is_superset(&lut));
    }
    if std::env::var("GOWIN_SYNTH_TIME").is_ok() {
        eprintln!("choose_lut_arith: 候補 {} 個、{:.2} 秒", cand.len(), t0.elapsed().as_secs_f64());
    }
    if !lut.is_empty() {
        log::info!("ALU にせず LUT で作る加減算・比較: {lut:?}");
    }
    // 磨くと LUT の多い形ほど縮むので（hdmi_hw の 5 ビットの加減算: 磨く前は ALU の方が小さく見え、磨いたあとは LUT の方が
    // 小さい）、磨く前の点が近い形（採った形の点の [`REFINE_NEAR`] 倍以内、[`REFINE_ALT`] 個まで）も磨いて、磨いたあとの点で決める
    let base = done[&lut].score;
    let mut alts: Vec<(f64, BTreeSet<ArithClass>)> = done
        .iter()
        .filter(|(s, x)| **s != lut && x.score.is_finite() && x.score <= base * REFINE_NEAR)
        .map(|(s, x)| (x.score, s.clone()))
        .collect();
    alts.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
    alts.truncate(REFINE_ALT);
    let mut tries = vec![lut.clone()];
    tries.extend(alts.into_iter().map(|x| x.1));
    let firsts: Vec<(BTreeSet<ArithClass>, Finished)> = tries.into_iter().map(|s| (s.clone(), done.remove(&s).unwrap())).collect();
    drop(done);
    let mut refined: Vec<(BTreeSet<ArithClass>, Finished)> = firsts.into_iter().map(|(s, f)| (s, refine(f, opts, &memo))).collect();
    if refined.len() > 1 {
        log::debug!(
            "磨いたあとの点: {}",
            refined.iter().map(|(s, f)| format!("{s:?} {:.1}", f.score)).collect::<Vec<_>>().join("、")
        );
    }
    // 同じ点なら最初に採った形
    let k = (0..refined.len()).min_by(|&i, &j| refined[i].1.score.total_cmp(&refined[j].1.score).then(i.cmp(&j))).unwrap();
    let (chosen, f) = refined.swap_remove(k);
    if chosen != lut {
        log::info!("磨いて比べ直し、ALU にせず LUT で作る加減算・比較を {chosen:?} にする");
    }
    let Finished { score, worst, met, design, .. } = f;
    if std::env::var("GOWIN_SYNTH_TIME").is_ok() {
        eprintln!("採った形の点 {score:.1}、最長の到着 {worst}、制約に間に合う {met}");
    }
    (!opts.relax || met).then_some(design)
}
