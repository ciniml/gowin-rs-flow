//! 焼きなましの前の大域配置（SimPL に近い方式）。
//!
//! 焼きなましだけでは、大きな設計で関係のある回路が寄り集まる前に探索が尽き、モジュールがチップ全面に薄く広がる
//! （Tang Primer 25K の DisplayPort で、162 MHz の回路の FF がチップの幅いっぱいに散らばり、配線の遅延が経路の 8 割になった）。
//! そこで、単位の位置を連続値として配線長（ネットごとの星形の 2 乗の和）が小さくなるように求め、密度が上がりすぎないように
//! 広げてから、近くの置ける場所に置く。焼きなましはそこから低い温度で始める。
//!
//! 1. 下限: 各単位を、つながるネットの重心の重み付きの平均へ動かす（Jacobi 法。固定の単位（IO など）が錨になる）。
//! 2. 上限: 位置の順を保ったまま、論理のタイルの容量に合わせて再帰的に 2 分割して広げる。
//! 3. 広げた位置へ単位を引く重みを少しずつ増やしながら 1・2 を繰り返す。
//! 4. 置く: ALU チェーン・MUX2_LUT の組・LC の順に、広げた位置にいちばん近い置ける場所へ。BSRAM は同じ種類のサイトのうち近いものへ。
//!
//! 置けなければ（ほとんど埋まった設計など）何も変えずに false を返し、もとの初期配置のまま焼きなます。

use super::{Occ, Placer, Unit};
use std::collections::HashMap;
use crate::region;

/// 大域配置の設定。
#[derive(Clone, Copy, Debug)]
pub struct GlobalOptions {
    /// 広げるときの論理のタイルの密度の目標（LUT の場所に対する割合）。設計の使用率より小さければ使用率。
    pub density: f64,
    /// 外側の繰り返しの回数。
    pub iters: usize,
}

impl Default for GlobalOptions {
    fn default() -> Self {
        GlobalOptions { density: 0.8, iters: 40 }
    }
}

/// 位置の変数になる単位。
#[derive(Clone, Copy)]
enum Var {
    Lc(usize),
    Chain(usize),
    Wide(usize),
    /// DSP・BSRAM の動かせる組（`dsp_movable` の番号）。
    Site,
}

pub(super) fn place(pl: &mut Placer, seed: u64, o: &GlobalOptions) -> bool {
    let t0 = std::time::Instant::now();
    let ok = place_inner(pl, seed, o);
    log::info!("大域配置: {}（{:.2} 秒）", if ok { "済み" } else { "置けないので初期配置のまま" }, t0.elapsed().as_secs_f64());
    ok
}

/// ネット: 変数の並びと、固定の点の和と数。
struct Net {
    vars: Vec<usize>,
    fx: f64,
    fy: f64,
    nf: f64,
    w: f64,
}

/// 位置の変数・動かすサイトの組・ネットと、変数ごとのネット。
struct Setup {
    vars: Vec<Var>,
    site_vars: Vec<usize>,
    nets: Vec<Net>,
    var_nets: Vec<Vec<usize>>,
}

fn setup(pl: &Placer) -> Option<Setup> {
    let (nl, nc, nw) = (pl.p.lcs.len(), pl.p.chains.len(), pl.p.wides.len());
    // DSP の鎖があれば DSP のサイトは動かさない（鎖の向きの制約）。BSRAM（種類 1）は動かす
    let dsp_cas = pl.p.dsp.cas.iter().any(|c| c.0 || c.1);
    let site_vars: Vec<usize> = (0..pl.dsp_movable.len())
        .filter(|&i| {
            let g = pl.dsp_movable[i];
            pl.p.dsp.kind_of(pl.dsp_site[g]) == 1 || !dsp_cas
        })
        .collect();
    let mut vars: Vec<Var> = Vec::new();
    vars.extend((0..nl).map(Var::Lc));
    vars.extend((0..nc).map(Var::Chain));
    vars.extend((0..nw).map(Var::Wide));
    vars.extend(site_vars.iter().map(|_| Var::Site));
    let nv = vars.len();
    if nv < 2 {
        return None;
    }
    // 単位 → 変数（なければ固定の位置）
    let mut group_var = vec![usize::MAX; pl.p.dsp.sites.len()];
    for (k, &i) in site_vars.iter().enumerate() {
        group_var[pl.dsp_movable[i]] = nl + nc + nw + k;
    }
    let var_of = |u: Unit| -> Option<usize> {
        match u {
            Unit::Lc(i) => Some(i),
            Unit::Chain(i) => Some(nl + i),
            Unit::Wide(i) => Some(nl + nc + i),
            Unit::Dsp(k) => {
                let g = pl.p.dsp.cells[k].1;
                Some(group_var[g]).filter(|&v| v != usize::MAX)
            }
            _ => None,
        }
    };
    let mut nets = Vec::new();
    for (n, us) in pl.net_units.iter().enumerate() {
        if us.len() < 2 {
            continue;
        }
        let mut net = Net { vars: Vec::new(), fx: 0.0, fy: 0.0, nf: 0.0, w: 0.0 };
        for &u in us {
            match var_of(u) {
                Some(v) => net.vars.push(v),
                None => {
                    let (x, y) = pl.unit_pos(u, n);
                    net.fx += x as f64;
                    net.fy += y as f64;
                    net.nf += 1.0;
                }
            }
        }
        if net.vars.is_empty() {
            continue;
        }
        net.w = 1.0 / (us.len() as f64 - 1.0);
        nets.push(net);
    }
    let mut var_nets: Vec<Vec<usize>> = vec![Vec::new(); nv];
    for (i, n) in nets.iter().enumerate() {
        for &v in &n.vars {
            var_nets[v].push(i);
        }
    }
    Some(Setup { vars, site_vars, nets, var_nets })
}

/// ネットの重心 `cents` から、変数 `v` を引く先（錨 `(ax, ay)` を重み `alpha` で含む）。
fn pull(s: &Setup, cents: &[(f64, f64)], v: usize, anchor: (f64, f64, f64)) -> Option<(f64, f64)> {
    let (mut sx, mut sy, mut sw) = (anchor.2 * anchor.0, anchor.2 * anchor.1, anchor.2);
    for &i in &s.var_nets[v] {
        let w = s.nets[i].w;
        sx += w * cents[i].0;
        sy += w * cents[i].1;
        sw += w;
    }
    (sw > 0.0).then(|| (sx / sw, sy / sw))
}

fn centroids(s: &Setup, px: &[f64], py: &[f64]) -> Vec<(f64, f64)> {
    s.nets
        .iter()
        .map(|n| {
            let (mut sx, mut sy) = (n.fx, n.fy);
            for &v in &n.vars {
                sx += px[v];
                sy += py[v];
            }
            let k = n.vars.len() as f64 + n.nf;
            (sx / k, sy / k)
        })
        .collect()
}

fn place_inner(pl: &mut Placer, seed: u64, o: &GlobalOptions) -> bool {
    let (nl, nc, nw) = (pl.p.lcs.len(), pl.p.chains.len(), pl.p.wides.len());
    let Some(st) = setup(pl) else { return false };
    let (vars, site_vars) = (&st.vars, &st.site_vars);
    let nv = vars.len();
    // 面積（LC の場所の数）と、領域の制約
    let area = |v: usize| -> f64 {
        match vars[v] {
            Var::Lc(_) => 1.0,
            Var::Chain(i) => pl.p.chains[i].alus.len() as f64,
            Var::Wide(i) => pl.p.wides[i].luts.len() as f64,
            Var::Site => 0.0,
        }
    };
    let reg_of = |v: usize| -> u16 {
        match vars[v] {
            Var::Lc(i) => pl.lc_reg[i],
            Var::Chain(i) => pl.chain_reg[i],
            Var::Wide(i) => pl.wide_reg[i],
            Var::Site => region::NONE,
        }
    };
    let (cols, rows) = (pl.cols, pl.rows);
    // 論理のタイルの容量（LC の場所。SSRAM のタイルと固定の領域は除く）
    let mut cap = vec![vec![0.0f64; cols]; rows];
    let mut total_cap = 0.0;
    for y in 0..rows {
        for x in 0..cols {
            if pl.logic[y][x] && pl.occ[y][x].iter().all(|o| !matches!(o, Occ::Ssram(_))) && pl.excl[y][x] == region::NONE {
                cap[y][x] = 8.0;
                total_cap += 8.0;
            }
        }
    }
    let total_area: f64 = (0..nv).map(area).sum();
    if total_cap <= 0.0 {
        return false;
    }
    let density = o.density.max(total_area / total_cap * 1.05).min(1.0);
    for row in cap.iter_mut() {
        for c in row.iter_mut() {
            *c *= density;
        }
    }
    // 領域の外接矩形
    let reg_box: Vec<(f64, f64, f64, f64)> = pl
        .p
        .regions
        .iter()
        .map(|r| {
            let (mut x0, mut x1, mut y0, mut y1) = (cols, 0, rows, 0);
            for y in 0..rows {
                for x in 0..cols {
                    if r.contains(x, y) {
                        (x0, x1, y0, y1) = (x0.min(x), x1.max(x), y0.min(y), y1.max(y));
                    }
                }
            }
            (x0 as f64, x1 as f64, y0 as f64, y1 as f64)
        })
        .collect();
    let clamp_reg = |v: usize, p: (f64, f64)| -> (f64, f64) {
        let r = reg_of(v);
        if r == region::NONE {
            return p;
        }
        let (x0, x1, y0, y1) = reg_box[r as usize];
        (p.0.clamp(x0, x1.max(x0)), p.1.clamp(y0, y1.max(y0)))
    };

    // 初期位置: 中央のまわりに小さくばらまく（対称性を崩す）
    let mut rng = super::Rng(seed.wrapping_mul(0xD1B54A32D192ED03) | 1);
    let (cx, cy) = (cols as f64 / 2.0, rows as f64 / 2.0);
    let mut px: Vec<f64> = (0..nv).map(|_| cx + rng.unit() - 0.5).collect();
    let mut py: Vec<f64> = (0..nv).map(|_| cy + rng.unit() - 0.5).collect();
    let mut ax = px.clone();
    let mut ay = py.clone();
    let mut alpha = 0.0f64;
    for it in 0..o.iters {
        // 下限: ネットの重心へ
        for _ in 0..if it == 0 { 30 } else { 6 } {
            let cents = centroids(&st, &px, &py);
            for v in 0..nv {
                if let Some(q) = pull(&st, &cents, v, (ax[v], ay[v], alpha)) {
                    (px[v], py[v]) = clamp_reg(v, q);
                }
            }
        }
        // 上限: 広げる
        let logic_vars: Vec<usize> = (0..nv).filter(|&v| area(v) > 0.0).collect();
        let (sx, sy) = spread(&cap, &logic_vars, &px, &py, &area, cols, rows);
        for (k, &v) in logic_vars.iter().enumerate() {
            (ax[v], ay[v]) = clamp_reg(v, (sx[k], sy[k]));
        }
        // サイトの組: 近いサイトへ
        let sites = assign_sites(pl, &site_vars, &(nl + nc + nw..nv).map(|v| (px[v], py[v])).collect::<Vec<_>>());
        for (k, s) in sites.iter().enumerate() {
            let (x, y) = pl.p.dsp.sites[*s];
            (ax[nl + nc + nw + k], ay[nl + nc + nw + k]) = (x as f64, y as f64);
        }
        // 錨の重み: 線形に増やす（最後は広げた位置にほぼ着く）
        alpha = 0.02 * (it + 1) as f64 * (it + 1) as f64 / o.iters as f64;
    }

    // 置く。失敗したら元に戻す
    let saved = (pl.occ.clone(), pl.lc_loc.clone(), pl.chain_loc.clone(), pl.wide_loc.clone(), pl.dsp_site.clone());
    if legalize(pl, vars, &ax, &ay, &[], &mut rng, false) || legalize(pl, vars, &ax, &ay, &[], &mut rng, true) {
        let sites = assign_sites(pl, &site_vars, &(nl + nc + nw..nv).map(|v| (ax[v], ay[v])).collect::<Vec<_>>());
        apply_sites(pl, &site_vars, &sites);
        true
    } else {
        (pl.occ, pl.lc_loc, pl.chain_loc, pl.wide_loc, pl.dsp_site) = saved;
        false
    }
}

/// 位置の順を保ったまま、容量に合わせて広げる（再帰的な 2 分割）。戻り値は `vs` と同じ並びの位置。
fn spread(
    cap: &[Vec<f64>],
    vs: &[usize],
    px: &[f64],
    py: &[f64],
    area: &dyn Fn(usize) -> f64,
    cols: usize,
    rows: usize,
) -> (Vec<f64>, Vec<f64>) {
    let mut out_x = vec![0.0; vs.len()];
    let mut out_y = vec![0.0; vs.len()];
    let idx: Vec<usize> = (0..vs.len()).collect();
    // 容量の 2 次元の累積和
    let mut sum = vec![vec![0.0f64; cols + 1]; rows + 1];
    for y in 0..rows {
        for x in 0..cols {
            sum[y + 1][x + 1] = cap[y][x] + sum[y][x + 1] + sum[y + 1][x] - sum[y][x];
        }
    }
    let capr = |x0: usize, x1: usize, y0: usize, y1: usize| sum[y1][x1] - sum[y0][x1] - sum[y1][x0] + sum[y0][x0];
    struct Ctx<'a> {
        vs: &'a [usize],
        px: &'a [f64],
        py: &'a [f64],
        area: &'a dyn Fn(usize) -> f64,
        out_x: &'a mut [f64],
        out_y: &'a mut [f64],
    }
    fn rec(c: &mut Ctx, capr: &dyn Fn(usize, usize, usize, usize) -> f64, mut items: Vec<usize>, x0: usize, x1: usize, y0: usize, y1: usize) {
        if items.is_empty() {
            return;
        }
        let (w, h) = (x1 - x0, y1 - y0);
        if w <= 1 && h <= 1 || items.len() == 1 {
            // 葉: 矩形の中へ（元の位置を矩形に収める）
            for &k in &items {
                let v = c.vs[k];
                c.out_x[k] = c.px[v].clamp(x0 as f64, (x1 - 1) as f64);
                c.out_y[k] = c.py[v].clamp(y0 as f64, (y1 - 1) as f64);
            }
            return;
        }
        let horiz = w >= h;
        // 容量が半分になる切れ目
        let total = capr(x0, x1, y0, y1);
        let (lo, hi) = if horiz { (x0, x1) } else { (y0, y1) };
        let mut cut = lo + 1;
        let mut best = f64::INFINITY;
        for m in lo + 1..hi {
            let left = if horiz { capr(x0, m, y0, y1) } else { capr(x0, x1, y0, m) };
            let d = (left - total / 2.0).abs();
            if d < best {
                best = d;
                cut = m;
            }
        }
        let left_cap = if horiz { capr(x0, cut, y0, y1) } else { capr(x0, x1, y0, cut) };
        let frac = if total > 0.0 { left_cap / total } else { 0.5 };
        // 位置の順に並べ、面積の割合で分ける
        let key = |k: usize| if horiz { c.px[c.vs[k]] } else { c.py[c.vs[k]] };
        items.sort_by(|&a, &b| key(a).total_cmp(&key(b)));
        let tot_area: f64 = items.iter().map(|&k| (c.area)(c.vs[k])).sum();
        let mut acc = 0.0;
        let mut split = 0;
        for (j, &k) in items.iter().enumerate() {
            if acc + (c.area)(c.vs[k]) / 2.0 > tot_area * frac {
                break;
            }
            acc += (c.area)(c.vs[k]);
            split = j + 1;
        }
        let right = items.split_off(split);
        if horiz {
            rec(c, capr, items, x0, cut, y0, y1);
            rec(c, capr, right, cut, x1, y0, y1);
        } else {
            rec(c, capr, items, x0, x1, y0, cut);
            rec(c, capr, right, x0, x1, cut, y1);
        }
    }
    let mut c = Ctx { vs, px, py, area, out_x: &mut out_x, out_y: &mut out_y };
    rec(&mut c, &capr, idx, 0, cols, 0, rows);
    (out_x, out_y)
}

/// 動かせるサイトの組（`site_vars`）を、同じ種類の空いたサイトのうち位置にいちばん近いものへ（貪欲）。戻り値はサイトの番号。
fn assign_sites(pl: &Placer, site_vars: &[usize], pos: &[(f64, f64)]) -> Vec<usize> {
    let n = pl.p.dsp.sites.len();
    let mut taken = vec![false; n];
    for g in 0..n {
        let movable = site_vars.iter().any(|&i| pl.dsp_movable[i] == g);
        if !movable && !pl.dsp_group[g].is_empty() {
            taken[pl.dsp_site[g]] = true;
        }
        if pl.p.dsp.locked[g] {
            taken[pl.dsp_site[g]] = true;
        }
    }
    let mut out = vec![0; site_vars.len()];
    for (k, &i) in site_vars.iter().enumerate() {
        let g = pl.dsp_movable[i];
        let kind = pl.p.dsp.kind_of(pl.dsp_site[g]) as usize;
        let (x, y) = pos[k];
        let best = pl.dsp_kind_sites[kind]
            .iter()
            .copied()
            .filter(|&s| !taken[s])
            .min_by(|&a, &b| {
                let d = |s: usize| {
                    let (sx, sy) = pl.p.dsp.sites[s];
                    (sx as f64 - x).abs() + (sy as f64 - y).abs()
                };
                d(a).total_cmp(&d(b))
            })
            .unwrap_or(pl.dsp_site[g]);
        taken[best] = true;
        out[k] = best;
    }
    out
}

/// サイトの割り当てを反映する（空のサイトの組には残りのサイトを割り当てる）。DSP の鎖の向きが崩れるなら変えない。
fn apply_sites(pl: &mut Placer, site_vars: &[usize], sites: &[usize]) {
    let n = pl.p.dsp.sites.len();
    let old = pl.dsp_site.clone();
    let mut used = vec![false; n];
    let mut new = vec![usize::MAX; n];
    for (k, &i) in site_vars.iter().enumerate() {
        let g = pl.dsp_movable[i];
        new[g] = sites[k];
        used[sites[k]] = true;
    }
    for g in 0..n {
        if new[g] == usize::MAX && (!pl.dsp_group[g].is_empty() || pl.p.dsp.locked[g]) && !site_vars.iter().any(|&i| pl.dsp_movable[i] == g) {
            new[g] = old[g];
            used[old[g]] = true;
        }
    }
    // 空の組: 同じ種類の残りのサイト
    for g in 0..n {
        if new[g] != usize::MAX {
            continue;
        }
        let kind = pl.p.dsp.kind_of(old[g]) as usize;
        if let Some(&s) = pl.dsp_kind_sites[kind].iter().find(|&&s| !used[s]) {
            new[g] = s;
            used[s] = true;
        } else {
            pl.dsp_site = old;
            return;
        }
    }
    pl.dsp_site = new;
    let mut at = vec![0; n];
    for (g, &s) in pl.dsp_site.iter().enumerate() {
        at[s] = g;
    }
    let cas = |li: usize| pl.p.dsp.cas[at[li / 2] * 2 + li % 2];
    if !(0..2 * n).all(|li| !(cas(li).0 && pl.p.dsp.next_macro(li).is_some_and(|m| cas(m).1))) {
        pl.dsp_site = old;
    }
}

/// 目標の位置のまわりを近い順に回る（マンハッタン距離）。
fn around(x: f64, y: f64, cols: usize, rows: usize, mut f: impl FnMut(usize, usize) -> bool) -> bool {
    let (x0, y0) = (x.round().clamp(0.0, (cols - 1) as f64) as i64, y.round().clamp(0.0, (rows - 1) as f64) as i64);
    for d in 0..(cols + rows) as i64 {
        for dx in -d..=d {
            let dy = d - dx.abs();
            for sy in if dy == 0 { vec![0] } else { vec![dy, -dy] } {
                let (tx, ty) = (x0 + dx, y0 + sy);
                if tx < 0 || ty < 0 || tx >= cols as i64 || ty >= rows as i64 {
                    continue;
                }
                if f(tx as usize, ty as usize) {
                    return true;
                }
            }
        }
    }
    false
}

/// 前の配置（セルの名前 → タイル）から始める。前の配置にない単位（複製した写しなど）は、つながる単位の位置の重心へ。
/// 前の配置にある LC を先に置くので、それらはほぼ元のタイルに戻る。置けなければ何も変えずに false。
pub(super) fn from_hint(pl: &mut Placer, hint: &HashMap<String, (u16, u16, u8)>, seed: u64) -> bool {
    let t0 = std::time::Instant::now();
    let Some(st) = setup(pl) else { return false };
    let nv = st.vars.len();
    let at = |c: crate::design::CellId| hint.get(&pl.d.cells[c].name).map(|&(x, y, _)| (x as f64, y as f64));
    let mean = |ps: Vec<(f64, f64)>| (!ps.is_empty()).then(|| (ps.iter().map(|p| p.0).sum::<f64>() / ps.len() as f64, ps.iter().map(|p| p.1).sum::<f64>() / ps.len() as f64));
    let mut k = 0;
    let known: Vec<Option<(f64, f64)>> = st
        .vars
        .iter()
        .map(|&v| match v {
            Var::Lc(i) => at(pl.p.lcs[i].lut).or_else(|| pl.p.lcs[i].ff.and_then(at)),
            // チェーンは先頭の ALU のタイル（legalize は中央を目標にするので、その分ずらす）
            Var::Chain(i) => {
                let c = &pl.p.chains[i];
                c.alus.first().and_then(|&a| at(a)).map(|(x, y)| (x + (c.tiles() as f64 - 1.0) / 2.0, y))
            }
            // MUX2_LUT の組は基準の LUT のタイル
            Var::Wide(i) => pl.p.wides[i].luts.first().and_then(|&c| at(c)),
            Var::Site => {
                let g = pl.dsp_movable[st.site_vars[k]];
                k += 1;
                mean(pl.dsp_group[g].iter().filter_map(|&j| at(pl.p.dsp.cells[j].0)).collect())
            }
        })
        .collect();
    let nknown = known.iter().filter(|p| p.is_some()).count();
    if nknown * 2 < nv {
        log::info!("前の配置: 単位 {nv} のうち {nknown} しか見つからないので使わない");
        return false;
    }
    let (cx, cy) = (pl.cols as f64 / 2.0, pl.rows as f64 / 2.0);
    let mut px: Vec<f64> = known.iter().map(|p| p.map_or(cx, |p| p.0)).collect();
    let mut py: Vec<f64> = known.iter().map(|p| p.map_or(cy, |p| p.1)).collect();
    // 前の配置にないものだけ、つながるものの重心へ（前の配置にあるものは動かさない）
    for _ in 0..30 {
        let cents = centroids(&st, &px, &py);
        for v in (0..nv).filter(|&v| known[v].is_none()) {
            if let Some(q) = pull(&st, &cents, v, (0.0, 0.0, 0.0)) {
                (px[v], py[v]) = q;
            }
        }
    }
    // LC は前の配置のタイルの中の場所を先に試す（FF を置けない場所や制御信号の組のそろい方を保つ）
    let first: Vec<Option<usize>> = st
        .vars
        .iter()
        .zip(&known)
        .map(|(&v, k)| {
            k.as_ref()?;
            if let Var::Wide(i) = v {
                let z = pl.p.wides[i].luts.first().and_then(|&c| hint.get(&pl.d.cells[c].name)).map(|h| h.2).filter(|&z| z < 8);
                return Some(z.map_or(usize::MAX, |z| z as usize));
            }
            let Var::Lc(i) = v else { return Some(usize::MAX) };
            let l = &pl.p.lcs[i];
            let z = hint.get(&pl.d.cells[l.lut].name).map(|h| h.2).filter(|&z| z < 8).or_else(|| l.ff.and_then(|f| hint.get(&pl.d.cells[f].name)).map(|h| h.2).filter(|&z| z < 8));
            Some(z.map_or(usize::MAX, |z| z as usize))
        })
        .collect();
    let mut rng = super::Rng(seed.wrapping_mul(0xD1B54A32D192ED03) | 1);
    let saved = (pl.occ.clone(), pl.lc_loc.clone(), pl.chain_loc.clone(), pl.wide_loc.clone(), pl.dsp_site.clone());
    let ok = legalize(pl, &st.vars, &px, &py, &first, &mut rng, false) || legalize(pl, &st.vars, &px, &py, &first, &mut rng, true);
    if ok {
        let sites = assign_sites(pl, &st.site_vars, &(nv - st.site_vars.len()..nv).map(|v| (px[v], py[v])).collect::<Vec<_>>());
        apply_sites(pl, &st.site_vars, &sites);
        let (mut moved, mut dist) = (0usize, 0.0f64);
        for (v, &u) in st.vars.iter().enumerate() {
            let (Some((hx, hy)), Var::Lc(i)) = (known[v], u) else { continue };
            let (x, y, _) = pl.lc_loc[i];
            let d = (x as f64 - hx).abs() + (y as f64 - hy).abs();
            if d > 0.0 {
                moved += 1;
                dist += d;
            }
        }
        log::info!("前の配置から始める: 元のタイルから動いた LC {moved}（平均 {:.1} タイル）", dist / moved.max(1) as f64);
    } else {
        (pl.occ, pl.lc_loc, pl.chain_loc, pl.wide_loc, pl.dsp_site) = saved;
    }
    log::info!(
        "前の配置から始める: {}（単位 {nv}、前の配置にないもの {}、{:.2} 秒）",
        if ok { "済み" } else { "置けないので使わない" },
        nv - nknown,
        t0.elapsed().as_secs_f64()
    );
    ok
}

/// `first` が Some の LC を先に置き、その値（8 未満なら）のタイルの中の場所を先に試す（空なら全部ばらばらの順）。
/// `ff_first` なら FF のある LC を先に置く（置けなかったときのやり直し用）。
fn legalize(pl: &mut Placer, vars: &[Var], ax: &[f64], ay: &[f64], first: &[Option<usize>], rng: &mut super::Rng, ff_first: bool) -> bool {
    let (cols, rows) = (pl.cols, pl.rows);
    for o in pl.occ.iter_mut().flatten().flatten() {
        if matches!(o, Occ::Lc(_) | Occ::Chain(_) | Occ::Wide(_)) {
            *o = Occ::Free;
        }
    }
    // チェーン（長いものから）
    let mut chains: Vec<usize> = (0..vars.len()).filter(|&v| matches!(vars[v], Var::Chain(_))).collect();
    chains.sort_by_key(|&v| if let Var::Chain(i) = vars[v] { std::cmp::Reverse(pl.p.chains[i].alus.len()) } else { unreachable!() });
    for v in chains {
        let Var::Chain(i) = vars[v] else { unreachable!() };
        // 目標はチェーンの中央
        let x = ax[v] - (pl.p.chains[i].tiles() as f64 - 1.0) / 2.0;
        let mut at = None;
        around(x, ay[v], cols, rows, |tx, ty| {
            if pl.chain_fits(i, tx, ty) {
                at = Some((tx, ty));
                true
            } else {
                false
            }
        });
        let Some((tx, ty)) = at else {
            log::debug!("大域配置の合法化: チェーン {i} を置けない");
            return false;
        };
        pl.set_chain(i, tx, ty, Occ::Chain(i));
        pl.chain_loc[i] = (tx, ty);
    }
    // MUX2_LUT の組（大きいものから）
    let mut wides: Vec<usize> = (0..vars.len()).filter(|&v| matches!(vars[v], Var::Wide(_))).collect();
    wides.sort_by_key(|&v| if let Var::Wide(i) = vars[v] { std::cmp::Reverse(pl.p.wides[i].luts.len()) } else { unreachable!() });
    for v in wides {
        let Var::Wide(i) = vars[v] else { unreachable!() };
        let step = pl.p.wides[i].step();
        let mut at = None;
        let pz = first.get(v).copied().flatten().filter(|&z| z < 8 && z % step == 0);
        around(ax[v], ay[v], cols, rows, |tx, ty| {
            for z0 in pz.into_iter().chain((0..8).step_by(step).filter(|&z| Some(z) != pz)) {
                if pl.wide_in_range(i, (tx, ty, z0)) && pl.wide_slots(i, (tx, ty, z0)).iter().all(|&(x, y, z)| pl.occ[y][x][z] == Occ::Free) {
                    at = Some((tx, ty, z0));
                    return true;
                }
            }
            false
        });
        let Some(l) = at else {
            log::debug!("大域配置の合法化: MUX2_LUT の組 {i} を置けない");
            return false;
        };
        for (x, y, z) in pl.wide_slots(i, l) {
            pl.occ[y][x][z] = Occ::Wide(i);
        }
        pl.wide_loc[i] = l;
    }
    // LC（ばらばらの順。FF の制御信号の組がそろうように）
    let mut lcs: Vec<usize> = (0..vars.len()).filter(|&v| matches!(vars[v], Var::Lc(_))).collect();
    for k in (1..lcs.len()).rev() {
        lcs.swap(k, rng.below(k + 1));
    }
    // `ff_first` なら FF のある LC を先に: ほとんど埋まる設計（60K の USB3 の DDR3 版で LUT 93%）では、後に回った FF の
    // ある LC の近くに制御信号の組の合う FF の空きが残らず、大域配置をまるごと捨てていた（焼きなましが初期配置の
    // 配線長の費用 424 万から始まり、配置に 590 秒）。FF のない LC はどの空きにも入る
    let no_ff = |v: usize| ff_first && matches!(vars[v], Var::Lc(i) if pl.p.lcs[i].ff.is_none());
    lcs.sort_by_key(|&v| (first.get(v).is_some_and(|f| f.is_none()), no_ff(v)));
    for v in lcs {
        let Var::Lc(i) = vars[v] else { unreachable!() };
        let mut at = None;
        let pz = first.get(v).copied().flatten().filter(|&z| z < 8);
        around(ax[v], ay[v], cols, rows, |tx, ty| {
            if !pl.logic[ty][tx] || !pl.lc_reg_ok(i, tx, ty) {
                return false;
            }
            for z in pz.into_iter().chain((0..8).filter(|&z| Some(z) != pz)) {
                if pl.occ[ty][tx][z] == Occ::Free && pl.lc_can_go(i, tx, ty, z) {
                    pl.occ[ty][tx][z] = Occ::Lc(i);
                    if pl.slice_ok(tx, ty, z) {
                        at = Some((tx, ty, z));
                        return true;
                    }
                    pl.occ[ty][tx][z] = Occ::Free;
                }
            }
            false
        });
        let Some(l) = at else {
            log::debug!("大域配置の合法化: LC {i}（FF {}）を置けない", pl.p.lcs[i].ff.is_some());
            return false;
        };
        pl.lc_loc[i] = l;
    }
    true
}
