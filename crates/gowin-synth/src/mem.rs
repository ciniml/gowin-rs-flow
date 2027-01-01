//! メモリ（WIR の [`Memory`]）の合成。
//!
//! 1. [`absorb_read_ffs`]: 非同期読み出しの出力をそのまま受ける FF を、読み出しポートに取り込んで同期読み出しにする
//!    （Yosys の `memory_dff` の出力側と同じ）。
//!    取り込めなければ [`absorb_read_addr`]: 番地がすべて FF の出力（非同期リセットなし）なら、その FF の次の値を番地とする同期読み出しにする
//!    （書き込みと同じ番地なら書き込む値を読む = 透過。Yosys の `memory_dff` の番地側と同じ）。
//! 2. 同期読み出し 1 個・書き込み 0〜1 個のメモリを BSRAM にする（[`map_bsram`]）:
//!    - 書き込みなし（ROM）→ pROM
//!    - 読み出しと書き込みの番地が同じ信号で、読み出しの許可が常に 1 か書き込みの許可と同じで、読み出しにリセットがない → SP（WRITE_MODE = 2 で
//!      書き込む前の値を読む。透過の読み出しなら WRITE_MODE = 1 で書き込む値を読む）
//!    - それ以外 → SDPB。同じ番地への読み書きが同時に起きたときの BSRAM の出力は保証されない（UG285 3.3 節）。
//!      書き込む前の値を読む読み出しは、既定では何もしない（公式ツールと同じ。同時に起きたときの値は決まらない）。
//!      [`SynthOptions::bsram_forward_old`] なら Yosys の `memory_libmap` と同じく、書き込みを 1 クロック遅らせ、
//!      同じ番地なら遅らせた書き込みの値を出力に回す（データ 1 ビットに FF 2 個ほど）。
//!      透過の読み出しなら常に、遅らせずに、同じ番地なら書き込む値を出力に回す
//!    - 読み出しと書き込みのクロックが違えば SDPB（CLKA が書き込み、CLKB が読み出し）。同じ番地の読み書きが同時に起きたときの
//!      値は決まらない（回し込みはしない。Yosys と同じ）
//! 3. 書き込み 1 個（立ち上がり）の小さいメモリは SSRAM（RAM16SDP4。16 語 × 4 ビットで書き込みは同期、読み出しは非同期）にする
//!    （[`map_ssram`]）。語は 16 語ずつのバンクに分け、書き込みの許可は番地の上位で選び、読み出しはバンクをマルチプレクサで選ぶ。
//!    同期読み出しは非同期の読み出しを FF で受ける（書き込む前の値が読める。透過なら同じ番地への書き込みの値を回す）。
//!    読み出しポートが複数なら読み出しポートごとに SSRAM を複製する
//! 4. それ以外は FF と マルチプレクサにする（[`map_ffs`]）。
//!
//! 読み出しポートが 2 個以上でも、ポート 1 個ずつなら BSRAM にできるメモリは、ポートごとの写しに分けてから上を行う（[`split_reads`]）。
//! 番地・クロックが同じで、それぞれ BSRAM にするメモリは、幅を足した 1 つのメモリにまとめてから上を行う（[`merge_memories`]）。
//!
//! BSRAM のビット幅は 1/2/4/8/16/32 と X9 の 9/18/36（SPX9・SDPX9B・pROMX9。1 個 18432 ビット）から、語数が入る中で
//! 個数が最小になるものを選ぶ（GW1N-9C の SP は 16、SPX9 は 18 まで）。
//! 書き込みの許可がビットごとに違う場合は、許可が同じ列ごとに分けて別の BSRAM にする（[`plan_units`]）。
//! バイトイネーブルで書き分ける方法も実装してあるが、実機で正しく書けないので使わない（[`USE_BYTE_ENABLE`]）。
//! 同期読み出しのデータをそのまま受ける 2 段目の FF は、BSRAM の出力レジスタ（READ_MODE = 1）にする（[`pipeline_ff`]）。

use std::collections::{BTreeMap, HashMap};

use wir::{CellId, CellKind, Design, FfReset, FlipFlop, MemRead, Memory, Net, Param, Value};

use crate::SynthOptions;

/// BSRAM 1 個のビット数（パリティを除く）。
const BSRAM_BITS: usize = 16384;

pub fn map_memories(d: &mut Design, opts: &SynthOptions) -> Result<(), String> {
    drop_unused_reads(d);
    if push_ffs_through_muxes(d) {
        wir::clean::clean(d);
    }
    absorb_read_ffs(d);
    absorb_read_addr(d, opts);
    wir::clean::clean(d);
    split_reads(d, opts);
    merge_memories(d, opts);
    let n = d.cells.len();
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for i in 0..n {
        let CellKind::Mem(m) = &d.cells[i].kind else { continue };
        let m = (**m).clone();
        let id = CellId(i as u32);
        let old = d.output(id);
        // 小さいメモリは、BSRAM にできても SSRAM を先に選ぶ（公式ツールと同じく 512 ビットまで）
        let small = use_ssram(&m, opts) && m.width * m.depth <= opts.ssram_pref_max_bits;
        let new = if small_ff(&m, opts) {
            log::info!("メモリ {}（{} 語 × {} ビット）は小さいので FF にする", m.name, m.depth, m.width);
            map_ffs(d, &m)?
        } else if !small && use_bsram(&m, opts) {
            log::info!("メモリ {}（{} 語 × {} ビット）を BSRAM にする", m.name, m.depth, m.width);
            match pipeline_ff(d, &m, &old) {
                Some((ff, oce)) => {
                    // 出力レジスタ（READ_MODE = 1）に取り込む FF の Q を BSRAM の出力に付け替える
                    let q = d.output(ff);
                    let v = map_bsram(d, &m, Some(oce), opts.bsram_forward_old);
                    for (a, b) in q.iter().zip(v.iter()) {
                        replace.insert(*a, *b);
                    }
                    Value::undef(old.width())
                }
                None => map_bsram(d, &m, None, opts.bsram_forward_old),
            }
        } else if use_ssram(&m, opts) {
            log::info!("メモリ {}（{} 語 × {} ビット）を SSRAM にする", m.name, m.depth, m.width);
            map_ssram(d, &m)
        } else {
            if !m.writes.is_empty() {
                log::warn!("メモリ {}（{} 語 × {} ビット）は BSRAM にできないので FF にする", m.name, m.depth, m.width);
            }
            map_ffs(d, &m)?
        };
        for (a, b) in old.iter().zip(new.iter()) {
            replace.insert(*a, *b);
        }
        // Mem セルは参照されなくなるので clean で消える。書き込みだけのメモリも消える
        d.cells[i].kind = CellKind::Buf(Value::default());
    }
    d.map_all_nets(|x| *replace.get(&x).unwrap_or(&x));
    wir::clean::clean(d);
    Ok(())
}

/// どこからも使われない読み出しポートを消す（パラメータで止めた機能の読み出しなど。残ると読み出しポートが 2 個に見えて
/// BSRAM にできない）。
fn drop_unused_reads(d: &mut Design) {
    let uses = use_counts(d);
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for i in 0..d.cells.len() {
        let CellKind::Mem(m) = &d.cells[i].kind else { continue };
        if m.reads.len() < 2 {
            continue;
        }
        let old = d.output(CellId(i as u32));
        let w = m.width;
        let keep: Vec<usize> = (0..m.reads.len()).filter(|&j| (0..w).any(|k| uses.contains_key(&old.bit(j * w + k)))).collect();
        if keep.len() == m.reads.len() || keep.is_empty() {
            continue;
        }
        let mut nm = (**m).clone();
        nm.reads = keep.iter().map(|&j| m.reads[j].clone()).collect();
        let v = d.add_value(CellKind::Mem(Box::new(nm)));
        for (n, &j) in keep.iter().enumerate() {
            for k in 0..w {
                replace.insert(old.bit(j * w + k), v.bit(n * w + k));
            }
        }
        d.cells[i].kind = CellKind::Buf(Value::default());
    }
    if !replace.is_empty() {
        d.map_all_nets(|x| *replace.get(&x).unwrap_or(&x));
        wir::clean::clean(d);
    }
}

/// 読み出しポートが 2 個以上のメモリで、読み出しポート 1 個ずつなら BSRAM にできるものは、読み出しポートごとの写しに分ける
/// （書き込みと初期値は同じ。BSRAM は読み出しポートが 1 個なので、Yosys の `memory_libmap` と同じく複製する）。
fn split_reads(d: &mut Design, opts: &SynthOptions) {
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for i in 0..d.cells.len() {
        let CellKind::Mem(m) = &d.cells[i].kind else { continue };
        if m.reads.len() < 2 {
            continue;
        }
        let m = (**m).clone();
        let copies: Vec<Memory> = m
            .reads
            .iter()
            .enumerate()
            .map(|(j, r)| Memory { name: format!("{}$r{j}", m.name), reads: vec![r.clone()], ..m.clone() })
            .collect();
        if !copies.iter().all(|c| use_bsram(c, opts)) {
            continue;
        }
        log::info!("メモリ {} の読み出しポート {} 個を、それぞれ別の写しにする", m.name, m.reads.len());
        let old = d.output(CellId(i as u32));
        for (j, c) in copies.into_iter().enumerate() {
            let v = d.add_value(CellKind::Mem(Box::new(c)));
            for k in 0..m.width {
                replace.insert(old.bit(j * m.width + k), v.bit(k));
            }
        }
        d.cells[i].kind = CellKind::Buf(Value::default());
    }
    d.map_all_nets(|x| *replace.get(&x).unwrap_or(&x));
    wir::clean::clean(d);
}

/// 番地・クロック・読み出しの許可とリセットが同じで、それぞれ BSRAM にするメモリを、幅を足した 1 つのメモリにまとめる
/// （`mem_r[a] <= x[23:16]; mem_g[a] <= x[15:8]; …` のように色ごとに分けた FIFO が BSRAM 1 個になる。書き込みの許可は
/// ビットごとなので違ってよい）。出力レジスタ（[`pipeline_ff`]）は、どれにもないか、どれにもあって CE・リセットが同じときだけ
/// まとめ、FF も 1 つにする。
fn merge_memories(d: &mut Design, opts: &SynthOptions) {
    if d.cells.iter().filter(|c| matches!(c.kind, CellKind::Mem(_))).count() < 2 {
        return;
    }
    // 番地は読み出しの FF の取り込み（absorb_read_addr）でメモリごとに作るので、同じ論理をまとめてから比べる
    wir::clean::cse(d);
    // リセットは Not（absorb_read_ffs がメモリごとに作る）なら、その入力で比べる
    let rst = |n: Net| match n {
        Net::Cell(c, 0) => match &d.cells[c.index()].kind {
            CellKind::Not(a) if a.width() == 1 => (a.bit(0), true),
            _ => (n, false),
        },
        _ => (n, false),
    };
    // 書き込みのデータ・許可と読み出しのリセットの値を除いた形
    let shape = |m: &Memory| {
        let w: Vec<_> = m.writes.iter().map(|w| (w.clk, w.posedge, w.addr.clone())).collect();
        let r: Vec<_> = m
            .reads
            .iter()
            .map(|r| (r.clk, r.posedge, r.en, r.addr.clone(), r.transparent, r.reset.as_ref().map(|x| (rst(x.net), x.active_high, x.asynchronous))))
            .collect();
        (m.depth, m.init.is_some(), w, r)
    };
    let mut groups: Vec<(_, Vec<usize>)> = Vec::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Mem(m) = &c.kind else { continue };
        let small = use_ssram(m, opts) && m.width * m.depth <= opts.ssram_pref_max_bits;
        if small || small_ff(m, opts) || !use_bsram(m, opts) {
            continue;
        }
        let k = shape(m);
        match groups.iter_mut().find(|(g, _)| *g == k) {
            Some((_, v)) => v.push(i),
            None => groups.push((k, vec![i])),
        }
    }
    let mut replace: HashMap<Net, Net> = HashMap::new();
    for (_, ids) in groups.into_iter().filter(|(_, v)| v.len() > 1) {
        let mems: Vec<Memory> = ids
            .iter()
            .map(|&i| match &d.cells[i].kind {
                CellKind::Mem(m) => (**m).clone(),
                _ => unreachable!(),
            })
            .collect();
        let outs: Vec<Value> = ids.iter().map(|&i| d.output(CellId(i as u32))).collect();
        let pipes: Vec<Option<(CellId, Net)>> = mems.iter().zip(&outs).map(|(m, o)| pipeline_ff(d, m, o)).collect();
        let ffs: Vec<FlipFlop> = pipes
            .iter()
            .filter_map(|p| match p.map(|(c, _)| &d.cells[c.index()].kind) {
                Some(CellKind::Dff(ff)) => Some(ff.clone()),
                _ => None,
            })
            .collect();
        let same_ff = |a: &FlipFlop, b: &FlipFlop| {
            a.clk == b.clk
                && a.posedge == b.posedge
                && a.ce == b.ce
                && a.reset.as_ref().map(|r| (r.net, r.active_high, r.asynchronous)) == b.reset.as_ref().map(|r| (r.net, r.active_high, r.asynchronous))
        };
        if !(ffs.is_empty() || (ffs.len() == mems.len() && ffs.iter().all(|f| same_ff(f, &ffs[0])))) {
            continue;
        }
        let m0 = &mems[0];
        let width: usize = mems.iter().map(|m| m.width).sum();
        let cat = |f: &dyn Fn(&Memory) -> Value| Value(mems.iter().flat_map(|m| f(m).0).collect());
        let writes = (0..m0.writes.len())
            .map(|j| wir::MemWrite { en: cat(&|m| m.writes[j].en.clone()), data: cat(&|m| m.writes[j].data.clone()), ..m0.writes[j].clone() })
            .collect();
        let reads = (0..m0.reads.len())
            .map(|j| MemRead {
                reset: m0.reads[j].reset.as_ref().map(|r| FfReset {
                    value: mems.iter().flat_map(|m| m.reads[j].reset.as_ref().expect("同じ形").value.clone()).collect(),
                    ..r.clone()
                }),
                ..m0.reads[j].clone()
            })
            .collect();
        // 初期値: 語 i は、各メモリの語 i を順に並べたもの
        let init = m0.init.as_ref().map(|_| {
            (0..m0.depth)
                .flat_map(|i| mems.iter().flat_map(move |m| m.init.as_ref().expect("同じ形")[i * m.width..(i + 1) * m.width].to_vec()))
                .collect()
        });
        let name = mems.iter().map(|m| m.name.as_str()).collect::<Vec<_>>().join("+");
        log::info!("メモリ {name} を 1 つにまとめる（{} 語 × {width} ビット）", m0.depth);
        let nr = m0.reads.len();
        let merged = Memory { name, width, depth: m0.depth, init, writes, reads };
        let mv = d.add_value(CellKind::Mem(Box::new(merged)));
        // 読み出しポート j のデータ: 各メモリのポート j のデータを順に並べたもの
        let mut off = 0;
        for (m, o) in mems.iter().zip(&outs) {
            for j in 0..nr {
                for k in 0..m.width {
                    replace.insert(o.bit(j * m.width + k), mv.bit(j * width + off + k));
                }
            }
            off += m.width;
        }
        for &i in &ids {
            d.cells[i].kind = CellKind::Buf(Value::default());
        }
        if !ffs.is_empty() {
            // 出力レジスタも 1 つにする（D は上で付け替える読み出しのデータ）
            let ff = FlipFlop {
                d: Value(ffs.iter().flat_map(|f| f.d.0.clone()).collect()),
                reset: ffs[0].reset.as_ref().map(|r| FfReset { value: ffs.iter().flat_map(|f| f.reset.as_ref().expect("同じ形").value.clone()).collect(), ..r.clone() }),
                init: ffs.iter().any(|f| f.init.is_some()).then(|| ffs.iter().flat_map(|f| f.init.clone().unwrap_or(vec![false; f.d.width()])).collect()),
                ..ffs[0].clone()
            };
            let q = d.add_value(CellKind::Dff(ff));
            let mut off = 0;
            for p in &pipes {
                let (c, _) = p.expect("どれにもある");
                let old = d.output(c);
                for k in 0..old.width() {
                    replace.insert(old.bit(k), q.bit(off + k));
                }
                off += old.width();
                d.cells[c.index()].kind = CellKind::Buf(Value::default());
            }
        }
    }
    if !replace.is_empty() {
        // 1 回では、付け替えた先がさらに付け替えるネットのことがある（FF の D = 古いメモリの出力）
        d.map_all_nets(|x| {
            let mut x = x;
            while let Some(&y) = replace.get(&x) {
                x = y;
            }
            x
        });
        wir::clean::clean(d);
    }
}

/// ネットの参照数（セルの入力と出力ポート。名前は数えない）。
fn use_counts(d: &Design) -> HashMap<Net, usize> {
    let mut u: HashMap<Net, usize> = HashMap::new();
    for c in &d.cells {
        c.kind.for_each_input(|n| *u.entry(n).or_insert(0) += 1);
    }
    for v in d.outputs.values() {
        for n in v.iter() {
            *u.entry(*n).or_insert(0) += 1;
        }
    }
    u
}

/// 非同期読み出しのデータ全体をそのまま D に受ける FF（ほかに使われていないもの）を読み出しポートに取り込む。
/// FF のリセットは値がすべて 0 のときだけ取り込む（BSRAM の出力のリセットは 0 にする）。
/// FF の D がマルチプレクサの木で、葉に非同期読み出しのメモリの値があれば（CPU のバスの `ibus ? rom[a] : dbus ? ram[a] : 0` など）、
/// FF を葉と選択の側へ移す: 葉（メモリの値・ほかの値）と選択の信号をそれぞれ同じクロック・CE・リセットの FF で取り、
/// その後ろで選ぶ。メモリの値の FF は [`absorb_read_ffs`] で BSRAM の読み出しのレジスタになる。
/// リセットの値は 0 だけ（取った値がみな 0 になり、選択によらず 0。定数の葉も 0 だけ）。初期値は 0 か不定。
/// 戻り値: 変えたか。
pub fn push_ffs_through_muxes(d: &mut Design) -> bool {
    let uses = use_counts(d);
    // 非同期読み出しの値（語ごと）
    let mut reads: std::collections::HashSet<Value> = std::collections::HashSet::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Mem(m) = &c.kind else { continue };
        let out = d.output(CellId(i as u32));
        for (k, r) in m.reads.iter().enumerate() {
            if r.clk.is_none() && m.width > 0 {
                reads.insert(out.slice(k * m.width, m.width));
            }
        }
    }
    if reads.is_empty() {
        return false;
    }
    // 木の葉と選択を集める（各節はこの木だけで使うこと）
    enum Node {
        Leaf(Value),
        Mux(Net, Box<Node>, Box<Node>),
    }
    fn walk(d: &Design, v: &Value, uses: &HashMap<Net, usize>, root: bool, depth: usize) -> Option<Node> {
        if let Some(Net::Cell(c, 0)) = v.iter().next().copied()
            && depth < 8
            && let CellKind::Mux { sel, f, t } = &d.cells[c.index()].kind
            && *v == d.output(c)
            && (root || v.iter().all(|n| uses.get(n).copied().unwrap_or(0) == 1))
        {
            let f = walk(d, f, uses, false, depth + 1)?;
            let t = walk(d, t, uses, false, depth + 1)?;
            return Some(Node::Mux(*sel, Box::new(f), Box::new(t)));
        }
        Some(Node::Leaf(v.clone()))
    }
    fn leaves<'a>(n: &'a Node, out: &mut Vec<&'a Value>) {
        match n {
            Node::Leaf(v) => out.push(v),
            Node::Mux(_, f, t) => {
                leaves(f, out);
                leaves(t, out);
            }
        }
    }
    let mut plans = Vec::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Dff(ff) = &c.kind else { continue };
        if ff.reset.as_ref().is_some_and(|r| r.value.iter().any(|b| *b)) || ff.init.as_ref().is_some_and(|v| v.iter().any(|b| *b)) {
            continue;
        }
        let Some(tree @ Node::Mux(..)) = walk(d, &ff.d, &uses, true, 0) else { continue };
        let mut ls = Vec::new();
        leaves(&tree, &mut ls);
        let mut has_read = false;
        let mut ok = true;
        for l in &ls {
            if reads.contains(*l) {
                has_read = true;
                ok &= l.iter().all(|n| uses.get(n).copied().unwrap_or(0) == 1);
            } else if l.iter().any(|n| matches!(n, Net::One)) {
                ok = false;
            }
        }
        if has_read && ok {
            plans.push((CellId(i as u32), ff.clone(), tree));
        }
    }
    if plans.is_empty() {
        return false;
    }
    let mut replace: HashMap<Net, Net> = HashMap::new();
    // 移した先の FF に、元の FF の名前から作った名前を付ける（タイミングの報告などで名前が消えないように）
    let mut name_of: HashMap<Net, String> = HashMap::new();
    for (k, v) in &d.names {
        for n in v.iter() {
            name_of.entry(*n).or_insert_with(|| k.clone());
        }
    }
    for (id, ff, tree) in plans {
        let made: std::cell::RefCell<Vec<Value>> = Default::default();
        let reg = |d: &mut Design, v: Value| -> Value {
            if v.iter().all(|n| *n == Net::Zero) {
                return v;
            }
            let w = v.width();
            let init = ff.init.as_ref().map(|_| vec![false; w]);
            let reset = ff.reset.clone().map(|r| FfReset { value: vec![false; w], ..r });
            let nf = FlipFlop { clk: ff.clk, posedge: ff.posedge, d: v, ce: ff.ce, reset, init };
            let q = d.add_value(CellKind::Dff(nf));
            made.borrow_mut().push(q.clone());
            q
        };
        fn build(d: &mut Design, n: &Node, reg: &dyn Fn(&mut Design, Value) -> Value) -> Value {
            match n {
                Node::Leaf(v) => reg(d, v.clone()),
                Node::Mux(s, f, t) => {
                    let f = build(d, f, reg);
                    let t = build(d, t, reg);
                    let s = reg(d, Value::from(*s)).bit(0);
                    d.add_value(CellKind::Mux { sel: s, f, t })
                }
            }
        }
        let nv = build(d, &tree, &reg);
        if let Some(base) = d.output(id).iter().find_map(|n| name_of.get(n)).cloned() {
            for (k, q) in made.into_inner().into_iter().enumerate() {
                d.names.insert(format!("{base}$pre{k}"), q);
            }
        }
        log::debug!("FF {} をマルチプレクサの前へ移す（メモリの読み出しのレジスタにする）", d.cells[id.index()].name.clone().unwrap_or_default());
        for (a, b) in d.output(id).iter().zip(nv.iter()) {
            replace.insert(*a, *b);
        }
    }
    d.map_all_nets(|x| *replace.get(&x).unwrap_or(&x));
    true
}

pub fn absorb_read_ffs(d: &mut Design) {
    let uses = use_counts(d);
    // D の値 → FF
    let mut by_d: HashMap<Value, Vec<CellId>> = HashMap::new();
    for (i, c) in d.cells.iter().enumerate() {
        if let CellKind::Dff(ff) = &c.kind {
            by_d.entry(ff.d.clone()).or_default().push(CellId(i as u32));
        }
    }
    let mut replace: HashMap<Net, Net> = HashMap::new();
    let mut nots: Vec<(usize, usize, Net)> = Vec::new();
    for i in 0..d.cells.len() {
        let CellKind::Mem(m) = &d.cells[i].kind else { continue };
        let w = m.width;
        let out = d.output(CellId(i as u32));
        let mut updates: Vec<(usize, MemRead, CellId)> = Vec::new();
        for (k, r) in m.reads.iter().enumerate() {
            if r.clk.is_some() || w == 0 {
                continue;
            }
            let data = out.slice(k * w, w);
            let Some([j]) = by_d.get(&data).map(|v| v.as_slice()) else { continue };
            if data.iter().any(|n| uses.get(n).copied().unwrap_or(0) != 1) {
                continue;
            }
            let CellKind::Dff(ff) = &d.cells[j.index()].kind else { unreachable!() };
            if ff.reset.as_ref().is_some_and(|x| x.value.iter().any(|b| *b)) {
                continue;
            }
            let mut nr = r.clone();
            nr.clk = Some(ff.clk);
            nr.posedge = ff.posedge;
            nr.en = ff.ce.unwrap_or(Net::One);
            nr.reset = ff.reset.clone();
            updates.push((k, nr, *j));
        }
        for (k, nr, j) in updates {
            if nr.reset.as_ref().is_some_and(|x| !x.active_high) {
                nots.push((i, k, nr.reset.as_ref().unwrap().net));
            }
            let q = d.output(j);
            let data = out.slice(k * w, w);
            for (a, b) in q.iter().zip(data.iter()) {
                replace.insert(*a, *b);
            }
            let CellKind::Mem(m) = &mut d.cells[i].kind else { unreachable!() };
            m.reads[k] = nr;
        }
    }
    // 負論理のリセットは Not を挟んで正論理にする
    for (i, k, net) in nots {
        let inv = d.add_value(CellKind::Not(net.into())).bit(0);
        let CellKind::Mem(m) = &mut d.cells[i].kind else { unreachable!() };
        let r = m.reads[k].reset.as_mut().unwrap();
        r.net = inv;
        r.active_high = true;
    }
    d.map_all_nets(|x| *replace.get(&x).unwrap_or(&x));
}

/// 非同期読み出しの番地の各ビットが FF の出力（非同期リセットなし、すべて同じクロック）なら、その FF の次の値
/// （CE があれば `ce ? D : Q`、同期リセットがあれば `rst ? 値 : …`）を番地とする同期読み出し（透過、許可は常に 1）にする。FF はほかの利用者のために残す。
/// RTL では番地のレジスタが変わらなくても、その番地に書けば次のクロックで読む値が変わるので、許可は常に 1 にする。
///
/// 16 語以下で幅の狭いメモリ（UART の FIFO など）は、非同期読み出しのまま SSRAM にする。BSRAM にすると、小さいメモリに 1 個を使ううえ、
/// 同じ番地への書き込みの値を回す回路（番地の比較・FF・マルチプレクサ）の方が SSRAM より大きい。
/// BSRAM より SSRAM を先に選ぶ小さいメモリ（`ssram_pref_max_bits` 以下）も、同じく非同期読み出しのまま SSRAM にする。
pub fn absorb_read_addr(d: &mut Design, opts: &SynthOptions) {
    // (セル, ポート, クロック, 番地の各ビットの次の値: (CE, Q, D, 同期リセット（正論理のネット, 値）))
    type Bit = (Option<Net>, Net, Net, Option<(Net, bool, bool)>);
    let mut plans: Vec<(usize, usize, Net, bool, Vec<Bit>)> = Vec::new();
    for (i, c) in d.cells.iter().enumerate() {
        let CellKind::Mem(m) = &c.kind else { continue };
        if use_ssram(m, opts)
            && ((m.depth <= 16 && m.width <= opts.ssram_async_max_width) || m.width * m.depth <= opts.ssram_pref_max_bits)
            || small_ff(m, opts)
        {
            continue;
        }
        for (k, r) in m.reads.iter().enumerate() {
            if r.clk.is_some() {
                continue;
            }
            let mut clk: Option<(Net, bool)> = None;
            let mut bits = Vec::new();
            let mut ok = true;
            let mut any_ff = false;
            for n in r.addr.iter() {
                match n {
                    Net::Zero | Net::One => bits.push((None, *n, *n, None)),
                    Net::Cell(cid, b) => match &d.cells[cid.index()].kind {
                        // 非同期リセットの FF は取り込まない（リセットがかかったサイクルの途中で番地が変わるのを BSRAM では表せない。
                        // Yosys の memory_dff と同じ）。同期リセットは次の番地のマルチプレクサにする
                        CellKind::Dff(ff)
                            if ff.reset.as_ref().is_none_or(|r| !r.asynchronous) && clk.is_none_or(|x| x == (ff.clk, ff.posedge)) =>
                        {
                            clk = Some((ff.clk, ff.posedge));
                            let rst = ff.reset.as_ref().map(|r| (r.net, r.active_high, r.value[*b as usize]));
                            bits.push((ff.ce, *n, ff.d.bit(*b as usize), rst));
                            any_ff = true;
                        }
                        _ => ok = false,
                    },
                    Net::Undef => ok = false,
                }
            }
            // 書き込みのクロックが番地のレジスタと違っても取り込む（非同期 FIFO など）。クロックをまたいで同じ番地を書きながら
            // 読むときの値は、取り込む前（書いた直後に読める）と違う（Yosys の $mem_v2 と同じく、別のクロックの読み書きの
            // 衝突は決めない。公式ツールも BSRAM にする）
            if ok && any_ff {
                let (c, pe) = clk.unwrap();
                plans.push((i, k, c, pe, bits));
            }
        }
    }
    for (i, k, clk, posedge, bits) in plans {
        let na: Vec<Net> = bits
            .into_iter()
            .map(|(ce, q, dn, rst)| {
                let nx = match ce {
                    None => dn,
                    Some(e) => d.add_value(CellKind::Mux { sel: e, f: q.into(), t: dn.into() }).bit(0),
                };
                match rst {
                    None => nx,
                    Some((r, high, v)) => {
                        let (f, t) = if high { (nx, Net::from_bool(v)) } else { (Net::from_bool(v), nx) };
                        d.add_value(CellKind::Mux { sel: r, f: f.into(), t: t.into() }).bit(0)
                    }
                }
            })
            .collect();
        let CellKind::Mem(m) = &mut d.cells[i].kind else { unreachable!() };
        let r = &mut m.reads[k];
        r.clk = Some(clk);
        r.posedge = posedge;
        r.en = Net::One;
        r.addr = Value(na);
        r.transparent = true;
        r.reset = None;
    }
}

/// 同期読み出しのデータをそのまま D に受ける 2 段目の FF（BSRAM の出力レジスタ = READ_MODE 1 にできるもの）と、その CE。
/// 条件: ほかに使われていない、読み出しと同じクロック、リセットが読み出しのリセットと同じ（BSRAM の RESET は
/// ラッチと出力レジスタの両方を 0 にする）、初期値なし。
fn pipeline_ff(d: &Design, m: &Memory, data: &Value) -> Option<(CellId, Net)> {
    let [r] = m.reads.as_slice() else { return None };
    let clk = r.clk?;
    let uses = use_counts(d);
    if data.iter().any(|n| uses.get(n).copied().unwrap_or(0) != 1) {
        return None;
    }
    // 読み出しのリセットは absorb_read_ffs で正論理にしてある（負論理なら Not を挟んでいる）
    let same_reset = |fr: &Option<FfReset>| match (&r.reset, fr) {
        (None, None) => true,
        (Some(a), Some(b)) => {
            if a.asynchronous != b.asynchronous || b.value.iter().any(|v| *v) {
                return false;
            }
            if b.active_high {
                b.net == a.net
            } else {
                matches!(a.net, Net::Cell(c, 0) if d.cells[c.index()].kind == CellKind::Not(b.net.into()))
            }
        }
        _ => false,
    };
    d.cells.iter().enumerate().find_map(|(i, c)| match &c.kind {
        CellKind::Dff(ff)
            if ff.d == *data && ff.clk == clk && ff.posedge == r.posedge && same_reset(&ff.reset)
                && ff.init.as_ref().is_none_or(|v| v.iter().all(|b| !b)) =>
        {
            Some((CellId(i as u32), ff.ce.unwrap_or(Net::One)))
        }
        _ => None,
    })
}

/// BSRAM にするか。
fn use_bsram(m: &Memory, opts: &SynthOptions) -> bool {
    let [r] = m.reads.as_slice() else { return false };
    let Some(clk) = r.clk else { return false };
    if !r.posedge || m.writes.len() > 1 || m.depth > BSRAM_BITS || m.width == 0 {
        return false;
    }
    // 書き込みのクロックは読み出しと違ってもよい（SDPB の CLKA・CLKB）
    let _ = clk;
    if m.writes.iter().any(|w| !w.posedge) {
        return false;
    }
    let bits = m.width * m.depth;
    if m.writes.is_empty() { bits >= opts.bsram_rom_min_bits } else { bits >= opts.bsram_ram_min_bits }
}

/// X9 の BSRAM 1 個のビット数（9・18・36 ビット幅。パリティのビットもデータに使う）。
const BSRAM_X9_BITS: usize = 18432;

/// X9 の幅か（9・18・36）。
fn is_x9(bw: usize) -> bool {
    bw % 9 == 0
}

/// その幅の BSRAM 1 個に入る語数。
fn capacity(bw: usize) -> usize {
    if is_x9(bw) { BSRAM_X9_BITS / bw } else { BSRAM_BITS / bw }
}

/// ビット幅の選び方: 語数が入る幅の中で、個数が最小のもの（同じなら狭い方、X9 でない方）。
/// `max_bw` はふつうの幅の上限（SP は 16、ほかは 32）。X9 はその 9/8 倍まで。
fn choose_width(cols: usize, depth: usize, max_bw: usize) -> usize {
    let mut best = (usize::MAX, 0);
    for bw in [1usize, 2, 4, 8, 9, 16, 18, 32, 36] {
        let limit = if is_x9(bw) { max_bw * 9 / 8 } else { max_bw };
        if bw > limit || capacity(bw) < depth {
            continue;
        }
        let n = cols.div_ceil(bw);
        if n < best.0 {
            best = (n, bw);
        }
    }
    best.1
}

/// プリミティブ名（X9 なら `SPX9`・`SDPX9B`・`pROMX9`）と DI・DO の幅。
fn prim_name(base: &str, bw: usize) -> (String, usize) {
    match (is_x9(bw), base) {
        (false, _) => (base.into(), 32),
        (true, "SDPB") => ("SDPX9B".into(), 36),
        (true, b) => (format!("{b}X9"), 36),
    }
}

struct Ctx<'a> {
    d: &'a mut Design,
    clk: Net,
}

impl Ctx<'_> {
    fn dff(&mut self, d: Value, ce: Option<Net>, reset: Option<FfReset>) -> Value {
        let ce = ce.filter(|c| *c != Net::One);
        self.d.add_value(CellKind::Dff(FlipFlop { clk: self.clk, posedge: true, d, ce, reset, init: None }))
    }
    fn mux(&mut self, sel: Net, f: Value, t: Value) -> Value {
        self.d.add_value(CellKind::Mux { sel, f, t })
    }
}

/// BSRAM の番地（14 ビット）: 語の番地を上位に、下位 log2(bw) ビットは 0（16・32 ビット幅の書き込みでは 1。バイトイネーブルと、使わないビット）。
fn bsram_addr(addr: &Value, bw: usize, write: bool) -> Value {
    // X9 の幅（9・18・36）は 8・16・32 と同じ番地の並び
    let lo = (if is_x9(bw) { bw / 9 * 8 } else { bw }).trailing_zeros() as usize;
    let mut v = vec![Net::Zero; lo];
    // 16・32 ビット幅の書き込みは下位のビットがバイトイネーブル（AD[1:0]・AD[3:0]、1 で書く）。その上の使わないビット
    // （AD[3:2]・AD[4]）は UG285 では無関係とされているが、Yosys（PR #6579、Apicula の実機テストでの発見）にならって 1 にする。
    // なお、bsram_modes・sdpb_be_diag のバイトイネーブルの失敗はこれでは直らなかった（原因は別。USE_BYTE_ENABLE を参照）
    if write && bw >= 16 {
        v.fill(Net::One);
    }
    v.extend(addr.resize(14 - lo, false).0);
    Value(v)
}

fn int(v: i64) -> Param {
    Param::Int(v)
}

/// 初期値のパラメータ（INIT_RAM_00〜3F。0 だけのものは省く）。`word_bits(a)` は番地 a の語（bw ビット）。
/// X9 では 1 つが 288 ビット（語は詰めて並ぶ）。
fn init_params(params: &mut BTreeMap<String, Param>, depth: usize, bw: usize, word_bits: impl Fn(usize) -> Vec<bool>) {
    let (total, row) = if is_x9(bw) { (BSRAM_X9_BITS, 288) } else { (BSRAM_BITS, 256) };
    let mut all = vec![false; total];
    for a in 0..depth {
        for (j, b) in word_bits(a).into_iter().enumerate() {
            all[a * bw + j] = b;
        }
    }
    for (k, chunk) in all.chunks(row).enumerate() {
        if chunk.iter().any(|b| *b) {
            params.insert(format!("INIT_RAM_{k:02X}"), Param::Bits(chunk.to_vec()));
        }
    }
}

/// 書き込みのある BSRAM（SP・SDPB）の初期値。メモリの列 c を BSRAM の語の位置 pos に置く。
fn unit_init(params: &mut BTreeMap<String, Param>, m: &Memory, u: &Unit) {
    let Some(init) = &m.init else { return };
    init_params(params, m.depth, u.bw, |a| {
        let mut v = vec![false; u.bw];
        for (pos, c) in u.columns() {
            if pos < u.bw {
                v[pos] = init[a * m.width + c];
            }
        }
        v
    });
}

fn reset_parts(r: &MemRead) -> (Net, &'static str) {
    match &r.reset {
        None => (Net::Zero, "SYNC"),
        Some(x) => (x.net, if x.asynchronous { "ASYNC" } else { "SYNC" }),
    }
}

/// BSRAM にして、読み出しのデータ（幅 = m.width）を返す。`oce` があれば出力レジスタ（READ_MODE = 1）を使い、
/// データは 1 クロック遅れる（OCE = 1 のときに出力レジスタが更新される）。
fn map_bsram(d: &mut Design, m: &Memory, oce: Option<Net>, forward_old: bool) -> Value {
    let read_mode = int(oce.is_some() as i64);
    let oce_v = Value::from(oce.unwrap_or(Net::One));
    let r = &m.reads[0];
    let clk = r.clk.unwrap();
    let ab = m.abits();
    let mut cx = Ctx { d, clk };
    let mut out = vec![Net::Undef; m.width];
    let (rst, rst_mode) = reset_parts(r);
    let ra = r.addr.resize(ab, false);

    let Some(w) = m.writes.first() else {
        // ROM
        let cols: Vec<usize> = (0..m.width).collect();
        let bw = choose_width(cols.len(), m.depth, 32);
        let (prim, dw) = prim_name("pROM", bw);
        for (s, sl) in cols.chunks(bw).enumerate() {
            let mut params = BTreeMap::new();
            params.insert("READ_MODE".into(), read_mode.clone());
            params.insert("BIT_WIDTH".into(), int(bw as i64));
            params.insert("RESET_MODE".into(), Param::Str(rst_mode.into()));
            if let Some(init) = &m.init {
                init_params(&mut params, m.depth, bw, |a| sl.iter().map(|c| init[a * m.width + c]).collect());
            }
            let inputs = vec![
                ("CLK".to_string(), Value::from(clk)),
                ("CE".into(), Value::from(r.en)),
                ("OCE".into(), oce_v.clone()),
                ("RESET".into(), Value::from(rst)),
                ("AD".into(), bsram_addr(&ra, bw, false)),
            ];
            let cell = cx.d.add_named(
                CellKind::Target { prim: prim.clone(), params, inputs, outputs: vec![("DO".into(), dw)] },
                format!("{}$rom{s}", m.name),
            );
            let dout = cx.d.output(cell);
            for (j, c) in sl.iter().enumerate() {
                out[*c] = dout.bit(j);
            }
        }
        return Value(out);
    };

    // 書き込みの許可が同じ列ごとに分ける（許可が 0 の列は書かれないので不定）
    let mut groups: Vec<(Net, Vec<usize>)> = Vec::new();
    for c in 0..m.width {
        let e = w.en.bit(c);
        if e == Net::Zero {
            continue;
        }
        match groups.iter_mut().find(|(g, _)| *g == e) {
            Some((_, v)) => v.push(c),
            None => groups.push((e, vec![c])),
        }
    }
    let wa = w.addr.resize(ab, false);
    // SP の RESET は書き込み中は 0 にしなければならない（UG285 4 章）ので、読み出しにリセットがあれば SDPB にする
    let same_clk = w.clk == clk;
    let single_port = same_clk && wa == ra && r.reset.is_none() && (r.en == Net::One || groups.iter().all(|(e, _)| *e == r.en));
    if single_port {
        // SP の透過（WRITE_MODE = 1）でバイトイネーブルの一部だけ書くときの出力は UG285 に書かれていないので、
        // バイトイネーブルは書き込む前の値を読む場合（WRITE_MODE = 2）だけ使う
        let units = plan_units(&groups, m.depth, 16, !r.transparent);
        for (s, u) in units.iter().enumerate() {
            let bw = u.bw;
            let (prim, dw) = prim_name("SP", bw);
            let mut params = BTreeMap::new();
            params.insert("READ_MODE".into(), read_mode.clone());
            params.insert("WRITE_MODE".into(), int(if r.transparent { 1 } else { 2 }));
            params.insert("BIT_WIDTH".into(), int(bw as i64));
            params.insert("BLK_SEL".into(), int(0));
            params.insert("RESET_MODE".into(), Param::Str(rst_mode.into()));
            unit_init(&mut params, m, u);
            let mut di = vec![Net::Zero; dw];
            for (pos, c) in u.columns() {
                di[pos] = w.data.bit(c);
            }
            let ens: Vec<Net> = u.lanes.iter().map(|l| groups[l.group].0).collect();
            let wre = or_all(cx.d, &ens);
            let inputs = vec![
                ("CLK".to_string(), Value::from(clk)),
                ("CE".into(), Value::from(r.en)),
                ("WRE".into(), Value::from(wre)),
                ("OCE".into(), oce_v.clone()),
                ("RESET".into(), Value::from(rst)),
                ("BLKSEL".into(), Value::zero(3)),
                ("AD".into(), u.addr(&wa, &ens)),
                ("DI".into(), Value(di)),
            ];
            let cell = cx.d.add_named(
                CellKind::Target { prim, params, inputs, outputs: vec![("DO".into(), dw)] },
                format!("{}$sp{s}", m.name),
            );
            let dout = cx.d.output(cell);
            for (pos, c) in u.columns() {
                out[c] = dout.bit(pos);
            }
        }
        return Value(out);
    }

    // SDPB: 書き込む前の値を読むなら書き込みを 1 クロック遅らせる（透過なら遅らせない）。
    // 読み書きのクロックが違えば、同じ番地の読み書きの順序は決まらないので、遅らせも回し込みもしない（Yosys と同じ）
    // 書き込む前の値を読む同期読み出しは、`forward_old`（[`SynthOptions::bsram_forward_old`]）のときだけ回し込む
    // （公式ツールは回し込まない）。透過の読み出しは常に回し込む
    let coll = same_clk && (r.transparent || forward_old);
    let delay = coll && !r.transparent;
    let (wa_d, wd_d) = if delay {
        (cx.dff(wa.clone(), None, None), cx.dff(w.data.clone(), None, None))
    } else {
        (wa.clone(), w.data.clone())
    };
    let rd_reset = r.reset.clone().map(|x| FfReset { value: vec![false], ..x });
    // 同じ番地への読み書きが同時に起きたら、遅らせた書き込みの値を出す（許可が同じ列ごと）
    let same = cx.d.add_value(CellKind::Eq(wa_d.clone(), ra.clone())).bit(0);
    let mut we_ds = Vec::new();
    let mut hits = Vec::new();
    let mut fwds: HashMap<usize, Net> = HashMap::new();
    for (en, cols) in &groups {
        let we_d = if delay { cx.dff(Value::from(*en), None, None).bit(0) } else { *en };
        if !coll {
            we_ds.push(we_d);
            continue;
        }
        let hit = cx.d.add_value(CellKind::And(we_d.into(), same.into())).bit(0);
        let mut hit_q = cx.dff(Value::from(hit), Some(r.en), rd_reset.clone()).bit(0);
        let fwd = Value(cols.iter().map(|c| wd_d.bit(*c)).collect());
        let mut fwd_q = cx.dff(fwd, Some(r.en), None);
        if let Some(o) = oce {
            // 出力レジスタと同じだけ遅らせる
            hit_q = cx.dff(Value::from(hit_q), Some(o), rd_reset.clone()).bit(0);
            fwd_q = cx.dff(fwd_q, Some(o), None);
        }
        for (j, c) in cols.iter().enumerate() {
            fwds.insert(*c, fwd_q.bit(j));
        }
        we_ds.push(we_d);
        hits.push(hit_q);
    }
    let units = plan_units(&groups, m.depth, 32, true);
    for (s, u) in units.iter().enumerate() {
        let bw = u.bw;
        let (prim, dw) = prim_name("SDPB", bw);
        let mut params = BTreeMap::new();
        params.insert("READ_MODE".into(), read_mode.clone());
        params.insert("BIT_WIDTH_0".into(), int(bw as i64));
        params.insert("BIT_WIDTH_1".into(), int(bw as i64));
        params.insert("BLK_SEL_0".into(), int(0));
        params.insert("BLK_SEL_1".into(), int(0));
        params.insert("RESET_MODE".into(), Param::Str(rst_mode.into()));
        unit_init(&mut params, m, u);
        let mut di = vec![Net::Zero; dw];
        for (pos, c) in u.columns() {
            di[pos] = wd_d.bit(c);
        }
        let ens: Vec<Net> = u.lanes.iter().map(|l| we_ds[l.group]).collect();
        let cea = or_all(cx.d, &ens);
        let inputs = vec![
            ("CLKA".to_string(), Value::from(w.clk)),
            ("CEA".into(), Value::from(cea)),
            ("RESETA".into(), Value::from(Net::Zero)),
            ("ADA".into(), u.addr(&wa_d, &ens)),
            ("DI".into(), Value(di)),
            ("BLKSELA".into(), Value::zero(3)),
            ("CLKB".into(), Value::from(clk)),
            ("CEB".into(), Value::from(r.en)),
            ("OCE".into(), oce_v.clone()),
            ("RESETB".into(), Value::from(rst)),
            ("ADB".into(), bsram_addr(&ra, bw, false)),
            ("BLKSELB".into(), Value::zero(3)),
        ];
        let cell = cx.d.add_named(
            CellKind::Target { prim, params, inputs, outputs: vec![("DO".into(), dw)] },
            format!("{}$sdp{s}", m.name),
        );
        let dout = cx.d.output(cell);
        for l in &u.lanes {
            let ram = Value((0..l.cols.len()).map(|j| dout.bit(l.pos + j)).collect());
            if !coll {
                for (j, c) in l.cols.iter().enumerate() {
                    out[*c] = ram.bit(j);
                }
                continue;
            }
            let f = Value(l.cols.iter().map(|c| fwds[c]).collect());
            let o = cx.mux(hits[l.group], ram, f);
            for (j, c) in l.cols.iter().enumerate() {
                out[*c] = o.bit(j);
            }
        }
    }
    Value(out)
}

/// BSRAM 1 個に入れる列のまとまり（許可が同じ列。`pos` は DI/DO の中の先頭のビット）。
struct Lane {
    group: usize,
    pos: usize,
    cols: Vec<usize>,
}

/// BSRAM 1 個の割り当て。`be` ならレーン（8 ビット）ごとに許可が違い、バイトイネーブルで書き分ける。
struct Unit {
    bw: usize,
    be: bool,
    lanes: Vec<Lane>,
}

impl Unit {
    /// (DI/DO の位置, メモリの列)
    fn columns(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        self.lanes.iter().flat_map(|l| l.cols.iter().enumerate().map(move |(j, c)| (l.pos + j, *c)))
    }
    /// 書き込みの番地。`ens` はレーンごとの許可（バイトイネーブルにする）。
    fn addr(&self, wa: &Value, ens: &[Net]) -> Value {
        let mut a = bsram_addr(wa, self.bw, true);
        if self.be {
            for k in 0..self.bw / 8 {
                a.0[k] = Net::Zero;
            }
            for (l, e) in self.lanes.iter().zip(ens) {
                a.0[l.pos / 8] = *e;
            }
        }
        a
    }
}

/// BSRAM のバイトイネーブルを使うか。使わない: GW1NR-9C の実機では、直前のサイクルに書いたレーンをこのサイクルで
/// 書かない（イネーブルを 1 → 0 にする）と、そのレーンにも（一部のビットだけのこともある）書き込まれてしまう。
/// 漏れ方は BSRAM の場所や配線で変わり、Gowin の公式ツールで作ったビットストリームでも同じだった。
/// イネーブルが書かないサイクルの間にだけ変わる使い方では起きないが、合成ではそれを保証できない。
const USE_BYTE_ENABLE: bool = false;

/// 許可が同じ列のまとまりを BSRAM に割り当てる。まとまりごとに別の BSRAM にする方法と、8 ビットのレーンに分けて
/// 16・32 ビット幅の BSRAM のバイトイネーブルで書き分ける方法（`allow_be`）のうち、個数が少ない方を選ぶ。
fn plan_units(groups: &[(Net, Vec<usize>)], depth: usize, max_bw: usize, allow_be: bool) -> Vec<Unit> {
    let mut plain = Vec::new();
    for (g, (_, cols)) in groups.iter().enumerate() {
        let bw = choose_width(cols.len(), depth, max_bw);
        for sl in cols.chunks(bw) {
            plain.push(Unit { bw, be: false, lanes: vec![Lane { group: g, pos: 0, cols: sl.to_vec() }] });
        }
    }
    if !USE_BYTE_ENABLE || !allow_be || groups.len() < 2 {
        return plain;
    }
    let lanes: Vec<(usize, Vec<usize>)> =
        groups.iter().enumerate().flat_map(|(g, (_, cols))| cols.chunks(8).map(move |sl| (g, sl.to_vec()))).collect();
    let mut best: Option<(usize, usize)> = None;
    for bw in [16usize, 32] {
        if bw > max_bw || BSRAM_BITS / bw < depth {
            continue;
        }
        let n = lanes.len().div_ceil(bw / 8);
        if best.is_none_or(|(bn, _)| n < bn) {
            best = Some((n, bw));
        }
    }
    let Some((n, bw)) = best else { return plain };
    if n >= plain.len() {
        return plain;
    }
    lanes
        .chunks(bw / 8)
        .map(|ch| Unit {
            bw,
            be: true,
            lanes: ch.iter().enumerate().map(|(k, (g, cols))| Lane { group: *g, pos: k * 8, cols: cols.clone() }).collect(),
        })
        .collect()
}

/// 1 ビットの OR（1 個ならそのまま）。
fn or_all(d: &mut Design, nets: &[Net]) -> Net {
    let mut v: Vec<Net> = Vec::new();
    for n in nets {
        if !v.contains(n) {
            v.push(*n);
        }
    }
    let mut acc = v[0];
    for n in &v[1..] {
        acc = d.add_value(CellKind::Or(acc.into(), (*n).into())).bit(0);
    }
    acc
}

/// FF とマルチプレクサにする。読み出しのデータ（幅 = m.width × 読み出しポート数）を返す。
fn map_ffs(d: &mut Design, m: &Memory) -> Result<Value, String> {
    let w = m.width;
    let clk = m.writes.first().map(|x| (x.clk, x.posedge));
    if m.writes.iter().any(|x| Some((x.clk, x.posedge)) != clk) {
        return Err(format!("メモリ {}: クロックの違う書き込みポートは未対応", m.name));
    }
    // 語ごとの値（words は現在の値、nexts は次のクロックの値。透過の同期読み出しは nexts を読む）
    let mut words: Vec<Value> = Vec::with_capacity(m.depth);
    let mut nexts: Vec<Value> = Vec::with_capacity(m.depth);
    for a in 0..m.depth {
        let init = m.init.as_ref().map(|v| Value(v[a * w..(a + 1) * w].iter().map(|b| Net::from_bool(*b)).collect()));
        let Some((clk, posedge)) = clk else {
            let v = init.unwrap_or_else(|| Value::undef(w));
            words.push(v.clone());
            nexts.push(v);
            continue;
        };
        let ff = d.add_named(CellKind::Buf(Value::undef(w)), format!("{}[{a}]", m.name));
        let q = d.output(ff);
        // 信号の名前（タイミングの報告で FF を指すため）
        d.names.insert(format!("{}[{a}]", m.name), q.clone());
        let mut next = q.clone();
        for wp in &m.writes {
            let ab = wp.addr.width();
            let here = d.add_value(CellKind::Eq(wp.addr.clone(), Value::from_u64(a as u64, ab))).bit(0);
            let bits: Vec<Net> = (0..w)
                .map(|b| {
                    let en = wp.en.bit(b);
                    let sel = if en == Net::One {
                        here
                    } else if en == Net::Zero {
                        Net::Zero
                    } else {
                        d.add_value(CellKind::And(en.into(), here.into())).bit(0)
                    };
                    if sel == Net::Zero {
                        next.bit(b)
                    } else {
                        d.add_value(CellKind::Mux { sel, f: next.bit(b).into(), t: wp.data.bit(b).into() }).bit(0)
                    }
                })
                .collect();
            next = Value(bits);
        }
        let init_bits = init.map(|v| v.iter().map(|n| *n == Net::One).collect());
        d.cells[ff.index()].kind = CellKind::Dff(FlipFlop { clk, posedge, d: next.clone(), ce: None, reset: None, init: init_bits });
        words.push(q);
        nexts.push(next);
    }
    let mut out = Value::default();
    for (ri, r) in m.reads.iter().enumerate() {
        // 番地で語を選ぶ（範囲外は不定）
        let mut level = if r.clk.is_some() && r.transparent { nexts.clone() } else { words.clone() };
        for k in 0..r.addr.width() {
            if level.len() == 1 && k >= m.abits() {
                break;
            }
            let mut nx = Vec::new();
            for p in level.chunks(2) {
                let t = p.get(1).cloned().unwrap_or_else(|| Value::undef(w));
                nx.push(if p[0] == t { t } else { d.add_value(CellKind::Mux { sel: r.addr.bit(k), f: p[0].clone(), t }) });
            }
            level = nx;
        }
        let v = level.into_iter().next().unwrap_or_else(|| Value::undef(w));
        let v = match r.clk {
            None => v,
            Some(c) => {
                let q = d.add_value(CellKind::Dff(FlipFlop {
                    clk: c,
                    posedge: r.posedge,
                    d: v,
                    ce: Some(r.en).filter(|e| *e != Net::One),
                    reset: r.reset.clone(),
                    init: None,
                }));
                // 読み出しのレジスタに名前を付ける（タイミングの報告で名前が消えないように）
                d.names.insert(format!("{}$rd{ri}", m.name), q.clone());
                q
            }
        };
        out = out.concat(&v);
    }
    Ok(out)
}

/// SSRAM がなく、BSRAM にするには小さすぎるので FF にするメモリ（[`SynthOptions::small_mem_ff_max_bits`]）。
fn small_ff(m: &Memory, opts: &SynthOptions) -> bool {
    let [w] = m.writes.as_slice() else { return false };
    !opts.ssram && w.posedge && m.width > 0 && !m.reads.is_empty() && m.width * m.depth <= opts.small_mem_ff_max_bits
}

fn use_ssram(m: &Memory, opts: &SynthOptions) -> bool {
    let [w] = m.writes.as_slice() else { return false };
    let bits = m.width * m.depth;
    opts.ssram && w.posedge && m.width > 0 && m.depth <= opts.ssram_max_depth && bits >= opts.ssram_min_bits && !m.reads.is_empty()
}

/// SSRAM（RAM16SDP4）にして、読み出しのデータ（幅 = m.width × 読み出しポート数）を返す。
fn map_ssram(d: &mut Design, m: &Memory) -> Value {
    let w = &m.writes[0];
    let banks = m.depth.div_ceil(16);
    let bank_bits = (usize::BITS - (banks.max(1) - 1).leading_zeros()) as usize; // バンクの番号のビット数
    let abits = 4 + bank_bits;
    // 書き込みの許可が同じ列ごとに 4 列ずつ（許可が 0 の列も初期値を読むために置く）
    let mut groups: Vec<(Net, Vec<usize>)> = Vec::new();
    for c in 0..m.width {
        let e = w.en.bit(c);
        match groups.iter_mut().find(|(g, _)| *g == e) {
            Some((_, v)) => v.push(c),
            None => groups.push((e, vec![c])),
        }
    }
    let units: Vec<(Net, Vec<usize>)> = groups.iter().flat_map(|(e, cols)| cols.chunks(4).map(|ch| (*e, ch.to_vec()))).collect();
    // バンクの書き込みの選択: 番地の 4 ビット目より上がバンクの番号と等しい（語数を超える番地には書かない）
    let wa = w.addr.clone();
    let hi = if wa.width() > 4 { wa.slice(4, wa.width() - 4) } else { Value::default() };
    let sel: Vec<Net> = (0..banks)
        .map(|b| if hi.width() == 0 { if b == 0 { Net::One } else { Net::Zero } } else { d.add_value(CellKind::Eq(hi.clone(), Value::from_u64(b as u64, hi.width()))).bit(0) })
        .collect();
    let wad = wa.resize(4.max(wa.width()), false).slice(0, 4);
    let mut out = Value::default();
    for (ri, r) in m.reads.iter().enumerate() {
        let ra = r.addr.resize(abits.max(r.addr.width()), false);
        let rad = ra.slice(0, 4);
        let mut level: Vec<Value> = Vec::with_capacity(banks);
        for b in 0..banks {
            let mut word = vec![Net::Undef; m.width];
            for (ui, (en, cols)) in units.iter().enumerate() {
                let wre = match (*en, sel[b]) {
                    (Net::Zero, _) | (_, Net::Zero) => Net::Zero,
                    (e, Net::One) => e,
                    (Net::One, s) => s,
                    (e, s) => d.add_value(CellKind::And(e.into(), s.into())).bit(0),
                };
                let mut params = BTreeMap::new();
                for (k, &c) in cols.iter().enumerate() {
                    let bits: Vec<bool> =
                        (0..16).map(|a| m.init.as_ref().is_some_and(|init| b * 16 + a < m.depth && init[(b * 16 + a) * m.width + c])).collect();
                    params.insert(format!("INIT_{k}"), Param::Bits(bits));
                }
                let di = Value((0..4).map(|k| cols.get(k).map_or(Net::Zero, |&c| w.data.bit(c))).collect());
                let inputs = vec![
                    ("CLK".to_string(), Value::from(w.clk)),
                    ("WRE".into(), Value::from(wre)),
                    ("WAD".into(), wad.clone()),
                    ("RAD".into(), rad.clone()),
                    ("DI".into(), di),
                ];
                let cell = d.add_named(
                    CellKind::Target { prim: "RAM16SDP4".into(), params, inputs, outputs: vec![("DO".into(), 4)] },
                    format!("{}$ssram{ri}_{b}_{ui}", m.name),
                );
                let dout = d.output(cell);
                for (k, &c) in cols.iter().enumerate() {
                    word[c] = dout.bit(k);
                }
            }
            level.push(Value(word));
        }
        // バンクを番地の上位で選ぶ
        for k in 0..bank_bits {
            let mut nx = Vec::new();
            for p in level.chunks(2) {
                let t = p.get(1).cloned().unwrap_or_else(|| Value::undef(m.width));
                nx.push(d.add_value(CellKind::Mux { sel: ra.bit(4 + k), f: p[0].clone(), t }));
            }
            level = nx;
        }
        let mut v = level.into_iter().next().unwrap();
        if let Some(clk) = r.clk {
            if r.transparent && clk == w.clk && r.posedge {
                // 同じ番地への書き込みの値を回す（許可が同じ列ごと）
                let same = d.add_value(CellKind::Eq(w.addr.resize(abits.max(w.addr.width()), false), ra.resize(abits.max(w.addr.width()), false))).bit(0);
                let mut bits = v.0.clone();
                for (en, cols) in &groups {
                    if *en == Net::Zero {
                        continue;
                    }
                    let hit = if *en == Net::One { same } else { d.add_value(CellKind::And((*en).into(), same.into())).bit(0) };
                    for &c in cols {
                        bits[c] = d.add_value(CellKind::Mux { sel: hit, f: bits[c].into(), t: w.data.bit(c).into() }).bit(0);
                    }
                }
                v = Value(bits);
            }
            v = d.add_value(CellKind::Dff(FlipFlop {
                clk,
                posedge: r.posedge,
                d: v,
                ce: Some(r.en).filter(|e| *e != Net::One),
                reset: r.reset.clone(),
                init: None,
            }));
            d.names.insert(format!("{}$rd{ri}", m.name), v.clone());
        }
        out = out.concat(&v);
    }
    out
}
