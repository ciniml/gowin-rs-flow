//! 焼きなましの LC の移動を GPU（CUDA）でまとめて試す（doc/gpu.ja.md）。
//!
//! 温度ごとに、LC の移動は GPU、チェーン・Wide・SSRAM・DSP の移動と重要度の計算は CPU で行う。CUDA のライブラリは
//! 実行時に開く（cudarc の dynamic-loading）ので、ビルドに CUDA は要らない。
//!
//! 並行して配置するシードの移動は、1 つのスレッド（[`dispatch`]）が 1 回の起動にまとめる。シードごとのステップの進み方は
//! そのシードだけで決まるので、どのシードと相乗りしても結果は同じ。

use std::collections::BTreeMap;
use std::ffi::c_void;
use std::sync::mpsc::{Receiver, Sender, SyncSender, channel, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use anyhow::{Context, Result};
use cudarc::driver::{CudaContext, CudaFunction, CudaSlice, CudaStream, DevicePtr, DeviceRepr, sys};

use super::{Occ, Placer, Rng, try_pick};
use crate::region;

const SRC: &str = include_str!("gpu_anneal.cu");
/// 1 ステップの移動の数の上限（カーネルの番号の作り方で 16384 まで）と、その既定。
const MAX_PROP: usize = 16384;
const DEFAULT_PROP: usize = 4096;
/// 1 回の起動に加わるシードの数の上限（定数メモリ 64 KB に入る数）。
const MAX_REPS: usize = 224;
/// まとめて出すステップの数の範囲。
const CHUNK: usize = 64;
const MIN_CHUNK: usize = 4;
/// ブロックの大きさ。
const BLOCK: usize = 128;
const MIN_PROP: usize = 128;
/// 1 回にまとめて出すステップの数の上限。
const MAX_STEPS: usize = 4096;
/// 大きいネットの外接矩形を求め直す間隔（ステップ）。
const SPAN_EVERY: usize = 16;
/// これより小さい重要度の接続は、GPU では見ない。
const CRIT_MIN: f64 = 1e-3;
/// ネットがこれより多い LC も同じ。
const HEAVY_NETS: usize = 12;

/// 調べもの用の設定（環境変数 GOWIN_GPU_OPTS="rounds=8,max_prop=1024"）。
struct Tune {
    /// 1 つの温度の中で、GPU と CPU を交互に動かす回数。
    rounds: usize,
    /// 接続がこれより多い LC は、1 ステップ全体を待たせるので、GPU では動かさず CPU で動かす。
    heavy: usize,
    min_prop: usize,
    max_prop: usize,
    /// 1 ステップで 1 つのスレッドが、受理されるまで続けて試す回数の上限。
    tries: u32,
    /// 同じネットに触る移動を 1 ステップに許す（費用の変化が近似になる）。
    loose: u32,
}

impl Tune {
    fn from_env() -> Tune {
        let mut t = Tune { rounds: 8, heavy: 48, min_prop: MIN_PROP, max_prop: DEFAULT_PROP, tries: 1, loose: 1 };
        for kv in std::env::var("GOWIN_GPU_OPTS").unwrap_or_default().split(',') {
            if let Some((k, v)) = kv.split_once('=')
                && let Ok(v) = v.parse()
            {
                match k {
                    "rounds" => t.rounds = v,
                    "heavy" => t.heavy = v,
                    "loose" => t.loose = v as u32,
                    "tries" => t.tries = (v as u32).max(1),
                    "min_prop" => t.min_prop = v,
                    "max_prop" => t.max_prop = v.min(MAX_PROP),
                    _ => eprintln!("GOWIN_GPU_OPTS: 知らない設定 {k}"),
                }
            }
        }
        t
    }
}

/// カーネルの引数（gpu_anneal.cu の `Params` と同じ並び）。
#[repr(C)]
#[derive(Clone, Copy)]
struct Params {
    ptr: [sys::CUdeviceptr; 26],
    nlc: u32,
    nprop: u32,
    nbig: u32,
    cols: u32,
    rows: u32,
    step: u32,
    nsteps: u32,
    first: u32,
    range: u32,
    tries: u32,
    loose: u32,
    seed: u64,
    wwire: f32,
    wtime: f32,
    temp: f32,
    pmedian: f32,
    pcrit: f32,
}

/// 起動の係への依頼: `p.nsteps` ステップ進める。
struct Job {
    p: Params,
    done: SyncSender<Result<(), String>>,
}

/// 全シードで共有するもの。
struct Shared {
    ctx: Arc<CudaContext>,
    jobs: Mutex<Sender<Vec<Job>>>,
    /// シードによらない表（同じ中身なら 1 つだけ置き、GPU のキャッシュを分け合う）。
    tables: Mutex<Vec<(Vec<u32>, Arc<CudaSlice<u32>>)>>,
    /// 相乗りしたシードの数（2 のべきに丸める）→ (秒, ステップ, スレッド × ステップ, シード × ステップ)
    load: Mutex<BTreeMap<usize, [f64; 4]>>,
    /// カーネルごとの秒数（propose、apply、spans）。環境変数 GOWIN_GPU_KTIME があるときだけ、1 つずつ待って測る。
    ktime: Mutex<[f64; 3]>,
    sync: bool,
}

struct Kernels {
    stream: Arc<CudaStream>,
    propose: CudaFunction,
    apply: CudaFunction,
    rebox: CudaFunction,
    spans: CudaFunction,
    params: sys::CUdeviceptr,
}

static SHARED: Mutex<Option<Arc<Shared>>> = Mutex::new(None);

impl Shared {
    fn get() -> Result<Arc<Shared>> {
        let mut g = SHARED.lock().unwrap();
        if let Some(s) = &*g {
            return Ok(s.clone());
        }
        let ctx = CudaContext::new(0).context("CUDA のデバイスを開けない")?;
        let ptx = cudarc::nvrtc::compile_ptx(format!("#define MAX_REPS {MAX_REPS}\n#define SPAN_EVERY {SPAN_EVERY}\n{}\n{SRC}", std::env::var("GOWIN_GPU_DEFS").unwrap_or_default().replace(',', "\n"))).map_err(|e| anyhow::anyhow!("CUDA のカーネルのコンパイル: {e:?}"))?;
        let m = ctx.load_module(ptx)?;
        let stream = ctx.new_stream()?;
        let ps = m.get_global("PS", &stream)?;
        anyhow::ensure!(ps.len() == MAX_REPS * size_of::<Params>(), "カーネルの Params の大きさが合わない");
        let k = Kernels { propose: m.load_function("propose")?, apply: m.load_function("apply")?, rebox: m.load_function("rebox")?, spans: m.load_function("spans")?, params: ps.device_ptr(&stream).0, stream: stream.clone() };
        let (tx, rx) = channel();
        let s = Arc::new(Shared { ctx, jobs: Mutex::new(tx), tables: Mutex::default(), load: Mutex::default(), ktime: Mutex::default(), sync: std::env::var_os("GOWIN_GPU_KTIME").is_some() });
        let s2 = s.clone();
        std::thread::spawn(move || dispatch(&s2, &k, &rx));
        *g = Some(s.clone());
        Ok(s)
    }

    /// 中身の同じ表があればそれを、なければ GPU に送って返す。
    fn table(&self, stream: &Arc<CudaStream>, v: &[u32]) -> Result<Arc<CudaSlice<u32>>> {
        let v = if v.is_empty() { &[0][..] } else { v };
        let mut g = self.tables.lock().unwrap();
        if let Some((_, s)) = g.iter().find(|(x, _)| x == v) {
            return Ok(s.clone());
        }
        let s = Arc::new(stream.clone_htod(v)?);
        stream.synchronize()?;
        g.push((v.to_vec(), s.clone()));
        Ok(s)
    }
}

/// 起動の係。来ている依頼をまとめて [`CHUNK`] ステップずつ進め、終わったものから返す。
fn dispatch(sh: &Shared, k: &Kernels, rx: &Receiver<Vec<Job>>) {
    let mut run: Vec<Job> = Vec::new();
    loop {
        if run.is_empty() {
            match rx.recv() {
                Ok(j) => run.extend(j),
                Err(_) => return,
            }
        }
        while run.len() < MAX_REPS
            && let Ok(j) = rx.try_recv()
        {
            run.extend(j);
        }
        match advance(sh, k, &mut run) {
            Ok(()) => run.retain(|j| {
                let more = j.p.step < j.p.nsteps;
                if !more {
                    let _ = j.done.send(Ok(()));
                }
                more
            }),
            Err(e) => {
                for j in run.drain(..) {
                    let _ = j.done.send(Err(e.to_string()));
                }
            }
        }
    }
}

fn advance(sh: &Shared, k: &Kernels, run: &mut [Job]) -> Result<()> {
    sh.ctx.bind_to_thread()?;
    let c = Instant::now();
    // いちばん早く終わるシードに合わせて区切り、終わったシードがほかを待たないようにする
    let left = run.iter().map(|j| (j.p.nsteps - j.p.step) as usize).min().unwrap_or(0);
    let n = left.clamp(MIN_CHUNK, CHUNK);
    let blocks = |f: &dyn Fn(&Params) -> u32| -> Vec<u32> {
        run.iter().enumerate().flat_map(|(r, j)| (0..f(&j.p).div_ceil(BLOCK as u32)).map(move |b| (r as u32) << 16 | b)).collect()
    };
    let (mv, sp) = (blocks(&|p| p.nprop), blocks(&|p| p.nbig));
    let ps: Vec<Params> = run.iter().map(|j| j.p).collect();
    let map = k.stream.clone_htod(&[&mv[..], &sp[..]].concat())?;
    // SAFETY: PS は Params が MAX_REPS 個の大きさで、run はそれより少ない。ps は下の synchronize まで生きている
    unsafe { cudarc::driver::result::memcpy_htod_async(k.params, &ps, k.stream.cu_stream())? };
    let at = map.device_ptr(&k.stream).0;
    let mut kt = [0.0; 3];
    let mut launch = |f: &CudaFunction, map: u64, tick: u32, n: usize, which: usize| -> Result<()> {
        let c = Instant::now();
        let (mut map, mut tick) = (map, tick);
        let mut args = [(&mut map as *mut u64).cast::<c_void>(), (&mut tick as *mut u32).cast::<c_void>()];
        // SAFETY: 引数はカーネルの宣言と同じ。指す先は、依頼した側が返事を待つ間ずっと持っている
        unsafe { cudarc::driver::result::launch_kernel(f.cu_function(), (n as u32, 1, 1), (BLOCK as u32, 1, 1), 0, k.stream.cu_stream(), &mut args)? };
        if sh.sync {
            k.stream.synchronize()?;
            kt[which] += c.elapsed().as_secs_f64();
        }
        Ok(())
    };
    for t in 0..n {
        if !sp.is_empty() && run.iter().any(|j| (j.p.step as usize + t) % SPAN_EVERY == 0) {
            launch(&k.spans, at + 4 * mv.len() as u64, t as u32, sp.len(), 2)?;
        }
        launch(&k.propose, at, t as u32, mv.len(), 0)?;
        launch(&k.apply, at, t as u32, mv.len(), 1)?;
        if run[0].p.loose != 0 {
            launch(&k.rebox, at, t as u32, mv.len(), 1)?;
        }
    }
    k.stream.synchronize()?;
    let (mut threads, mut reps) = (0.0, 0.0);
    for j in run.iter_mut() {
        let d = n.min((j.p.nsteps - j.p.step) as usize);
        threads += (d * j.p.nprop as usize) as f64;
        reps += d as f64;
        j.p.step += d as u32;
    }
    for (a, b) in sh.ktime.lock().unwrap().iter_mut().zip(kt) {
        *a += b;
    }
    let mut g = sh.load.lock().unwrap();
    let e = g.entry(run.len().next_power_of_two()).or_default();
    for (a, b) in e.iter_mut().zip([c.elapsed().as_secs_f64(), n as f64, threads, reps]) {
        *a += b;
    }
    Ok(())
}

pub struct Stats {
    /// 実際に試した数（GPU は 1 ステップずつまとめて試すので、頼んだ数とちょうどには合わない）。
    pub n: usize,
    pub acc: usize,
    pub cum: f64,
    pub s1: f64,
    pub s2: f64,
}

pub struct Gpu {
    shared: Arc<Shared>,
    stream: Arc<CudaStream>,
    p: Params,
    pos: CudaSlice<u32>,
    lcsite: CudaSlice<u32>,
    occ: CudaSlice<i32>,
    hx: CudaSlice<u32>,
    hy: CudaSlice<u32>,
    boxes: CudaSlice<u32>,
    skey: CudaSlice<u32>,
    lcstart: CudaSlice<u32>,
    cto: CudaSlice<u32>,
    ccrit: CudaSlice<f32>,
    stat: CudaSlice<i32>,
    /// 参照を保つだけのもの。
    _keep: (Vec<Arc<CudaSlice<u32>>>, Vec<CudaSlice<u32>>, Vec<CudaSlice<i32>>, CudaSlice<f32>),
    /// 通しのステップの番号。
    first: u32,
    nprop: usize,
    /// 1 ステップで 1 スレッドが試した数（直前の実績）。
    per_thread: f64,
    tune: Tune,
    /// GPU で動かす LC（先頭から）と、CPU で動かす LC。
    light: usize,
    heavy: Vec<usize>,
    /// (GPU で試した数, 評価した数, 実行した数, 競合で捨てた数, ステップ数)
    n: [usize; 5],
    /// (準備, GPU, 取り込み, CPU の移動) の秒数。
    t: [f64; 4],
}

fn ptr<T: DeviceRepr>(s: &CudaSlice<T>, st: &CudaStream) -> sys::CUdeviceptr {
    s.device_ptr(st).0
}

fn csr(v: impl Iterator<Item = Vec<u32>>) -> (Vec<u32>, Vec<u32>) {
    let (mut start, mut items) = (vec![0], Vec::new());
    for x in v {
        items.extend(x);
        start.push(items.len() as u32);
    }
    if items.is_empty() {
        items.push(0);
    }
    (start, items)
}

impl Gpu {
    pub fn new(pl: &Placer, seed: u64) -> Result<Gpu> {
        anyhow::ensure!(pl.cols <= 256 && pl.rows <= 256, "GPU の配置は 256 × 256 タイルまで");
        let shared = Shared::get()?;
        let stream = shared.ctx.new_stream()?;
        let (nl, nn) = (pl.lc_loc.len(), pl.net_units.len());
        let big = |n: usize| pl.big.id[n] != u32::MAX;
        let pack = |t: super::Term| t.unit | t.dx << 24;
        let (ns, term) = csr((0..nn).map(|n| {
            let r = pl.flat.start[n] as usize..pl.flat.start[n + 1] as usize;
            if big(n) { Vec::new() } else { pl.flat.terms[r].iter().map(|&t| pack(t)).collect() }
        }));
        let (lns, ln) = csr((0..nl).map(|i| pl.lc_nets[i].iter().filter(|&&n| !big(n)).map(|&n| n as u32).collect()));
        let (lbs, lb) = csr((0..nl).map(|i| pl.lc_nets[i].iter().filter(|&&n| big(n)).map(|&n| pl.big.id[n]).collect()));
        let nbig = pl.big.hx.len();
        let sites = pl.cols * pl.rows * 8;
        let tune = Tune::from_env();
        // 領域の制約のある LC は CPU で動かす（GPU は領域を知らない）
        let (light, heavy): (Vec<usize>, Vec<usize>) = (0..nl).partition(|&i| {
            pl.lc_conns[i].len() <= tune.heavy && pl.lc_nets[i].len() <= HEAVY_NETS && pl.lc_reg[i] == region::NONE
        });
        let ffmask: Vec<u32> = (0..pl.rows * pl.cols)
            .map(|t| (0..8).filter(|&z| z >= 6 || !pl.ff_ok(t % pl.cols, t / pl.cols, z)).fold(0, |m, z| m | 1 << z))
            .collect();
        let ffmask = shared.table(&stream, &ffmask)?;
        let picks = shared.table(&stream, &light.iter().map(|&i| i as u32).collect::<Vec<_>>())?;
        let [ns, term, lns, ln, lbs, lb, lckey] =
            [&ns, &term, &lns, &ln, &lbs, &lb, &pl.lc_key].map(|v| shared.table(&stream, v).expect("GPU のメモリが足りない"));
        let table = stream.clone_htod(&pl.table.t[..])?;
        let pos = stream.alloc_zeros::<u32>(pl.flat.pos.len())?;
        let lcsite = stream.alloc_zeros::<u32>(nl.max(1))?;
        let occ = stream.alloc_zeros::<i32>(sites)?;
        let hx = stream.alloc_zeros::<u32>((nbig * pl.cols).max(1))?;
        let hy = stream.alloc_zeros::<u32>((nbig * pl.rows).max(1))?;
        let span = stream.alloc_zeros::<u32>((nbig * 4).max(1))?;
        let skey = stream.alloc_zeros::<u32>(sites)?;
        let lcstart = stream.alloc_zeros::<u32>(nl + 1)?;
        let cto = stream.alloc_zeros::<u32>((2 * pl.wires.len()).max(1))?;
        let ccrit = stream.alloc_zeros::<f32>((2 * pl.wires.len()).max(1))?;
        let boxes = stream.alloc_zeros::<u32>(nn.max(1))?;
        let ctile = stream.alloc_zeros::<u32>(sites / 2)?;
        let cnet = stream.alloc_zeros::<u32>(nn.max(1))?;
        let prop = stream.alloc_zeros::<i32>(4 * MAX_PROP)?;
        let pdc = stream.alloc_zeros::<i32>(MAX_PROP)?;
        let stat = stream.alloc_zeros::<i32>(8 * MAX_STEPS)?;
        let q = |s: &CudaSlice<u32>| ptr(s, &stream);
        let p = Params {
            ptr: [
                q(&pos),
                q(&lcsite),
                ptr(&occ, &stream),
                q(&hx),
                q(&hy),
                q(&span),
                q(&skey),
                q(&lckey),
                q(&ns),
                q(&term),
                q(&lns),
                q(&ln),
                q(&lbs),
                q(&lb),
                q(&lcstart),
                q(&cto),
                ptr(&ccrit, &stream),
                ptr(&table, &stream),
                q(&ctile),
                q(&cnet),
                ptr(&prop, &stream),
                ptr(&pdc, &stream),
                ptr(&stat, &stream),
                q(&boxes),
                q(&picks),
                q(&ffmask),
            ],
            nlc: light.len() as u32,
            nprop: 0,
            nbig: nbig as u32,
            cols: pl.cols as u32,
            rows: pl.rows as u32,
            step: 0,
            nsteps: 0,
            first: 0,
            range: 1,
            tries: tune.tries,
            loose: tune.loose,
            seed,
            wwire: 0.0,
            wtime: 0.0,
            temp: 0.0,
            pmedian: pl.median as f32,
            pcrit: pl.crit_move as f32,
        };
        let _keep = (vec![ns, term, lns, ln, lbs, lb, lckey, picks, ffmask], vec![span, ctile, cnet], vec![prop, pdc], table);
        stream.synchronize()?;
        Ok(Gpu {
            shared,
            stream,
            p,
            pos,
            lcsite,
            occ,
            hx,
            hy,
            boxes,
            skey,
            lcstart,
            cto,
            ccrit,
            stat,
            _keep,
            first: 0,
            nprop: tune.max_prop.min(1024),
            per_thread: 1.0,
            tune,
            light: light.len(),
            heavy,
            n: [0; 5],
            t: [0.0; 4],
        })
    }

    /// 起動の係に頼み、終わるまで待つ。
    fn run(&self, p: Params) -> Result<()> {
        self.stream.synchronize()?;
        let (done, wait) = sync_channel(1);
        self.shared.jobs.lock().unwrap().send(vec![Job { p, done }]).map_err(|_| anyhow::anyhow!("GPU の起動の係が止まった"))?;
        wait.recv()?.map_err(|e| anyhow::anyhow!("GPU: {e}"))
    }

    /// CPU の配置と重要度を GPU に送る。
    fn upload(&mut self, pl: &Placer) -> Result<()> {
        let st = &self.stream;
        let pos: Vec<u32> = pl.flat.pos.iter().map(|&(x, y)| x | y << 16).collect();
        let site: Vec<u32> = pl.lc_loc.iter().map(|&(x, y, z)| ((y * pl.cols + x) * 8 + z) as u32).collect();
        let (mut occ, mut key) = (Vec::with_capacity(pl.cols * pl.rows * 8), Vec::with_capacity(pl.cols * pl.rows * 8));
        for y in 0..pl.rows {
            for x in 0..pl.cols {
                for z in 0..8 {
                    // exclusive の領域のタイルと、領域の制約のある LC は、GPU からは動かせないものとして見せる
                    let (o, k) = match pl.occ[y][x][z] {
                        _ if !pl.logic[y][x] || pl.excl[y][x] != region::NONE => (-2, pl.slot_key(x, y, z)),
                        Occ::Free => (-1, 0),
                        Occ::Lc(i) if pl.lc_reg[i] == region::NONE => (i as i32, 0),
                        _ => (-2, pl.slot_key(x, y, z)),
                    };
                    occ.push(o);
                    key.push(k);
                }
            }
        }
        let boxes: Vec<u32> = pl.boxes.iter().map(|b| b.x0 | b.x1 << 8 | b.y0 << 16 | b.y1 << 24).collect();
        st.memcpy_htod(&boxes, &mut self.boxes)?;
        st.memcpy_htod(&pos, &mut self.pos)?;
        st.memcpy_htod(&site, &mut self.lcsite)?;
        st.memcpy_htod(&occ, &mut self.occ)?;
        st.memcpy_htod(&key, &mut self.skey)?;
        if !pl.big.hx.is_empty() {
            st.memcpy_htod(&pl.big.hx.concat(), &mut self.hx)?;
            st.memcpy_htod(&pl.big.hy.concat(), &mut self.hy)?;
        }
        Ok(())
    }

    fn upload_crit(&mut self, pl: &Placer) -> Result<()> {
        let st = &self.stream;
        let (mut start, mut to, mut crit) = (vec![0u32], Vec::new(), Vec::new());
        for i in 0..pl.lc_loc.len() {
            for w in pl.lc_conns[i].iter().map(|&c| &pl.wires[c]).filter(|w| w.crit > CRIT_MIN) {
                let o = if w.from.unit as usize == i { w.to } else { w.from };
                to.push(o.unit | o.dx << 24);
                crit.push(w.crit as f32);
            }
            start.push(to.len() as u32);
        }
        st.memcpy_htod(&start, &mut self.lcstart)?;
        if !to.is_empty() {
            st.memcpy_htod(&to, &mut self.cto)?;
            st.memcpy_htod(&crit, &mut self.ccrit)?;
        }
        Ok(())
    }

    /// GPU の配置を CPU の表に取り込む。
    fn download(&mut self, pl: &mut Placer) -> Result<()> {
        let site = self.stream.clone_dtoh(&self.lcsite)?;
        for t in pl.occ.iter_mut().flatten().flatten() {
            if matches!(t, Occ::Lc(_)) {
                *t = Occ::Free;
            }
        }
        for (i, &s) in site.iter().enumerate().take(pl.lc_loc.len()) {
            let (t, z) = (s as usize / 8, s as usize % 8);
            let (x, y) = (t % pl.cols, t / pl.cols);
            pl.lc_loc[i] = (x, y, z);
            pl.occ[y][x][z] = Occ::Lc(i);
            pl.flat.pos[i] = (x as u32, y as u32);
        }
        pl.resync();
        Ok(())
    }

    /// 1 つの温度の移動（`inner` 回分）。
    pub fn anneal(&mut self, pl: &mut Placer, rng: &mut Rng, inner: usize, rlim: f64, t: f64) -> Result<Stats> {
        let mut out = Stats { n: 0, acc: 0, cum: 0.0, s1: 0.0, s2: 0.0 };
        pl.undo_pending();
        let c = Instant::now();
        self.upload_crit(pl)?;
        self.t[0] += c.elapsed().as_secs_f64();
        let nl = pl.lc_loc.len();
        let all = pl.p.chains.len() + pl.p.wides.len() + pl.p.ssrams.len() + pl.dsp_movable.len() + nl;
        // GPU で動かさない単位: 接続の多い LC、チェーン、Wide、SSRAM、DSP
        let others = all - self.light;
        let rounds = self.tune.rounds;
        for _ in 0..rounds {
            let on_gpu = inner * self.light / all / rounds;
            self.lcs(pl, on_gpu, rlim, t, &mut out)?;
            let c = Instant::now();
            for _ in 0..inner * others / all / rounds {
                let k = rng.below(others);
                let pick = self.heavy.get(k).copied().unwrap_or_else(|| nl + k - self.heavy.len());
                if let Some(dc) = try_pick(pl, rng, pick, rlim, t) {
                    out.acc += 1;
                    out.cum += dc;
                }
                out.n += 1;
                (out.s1, out.s2) = (out.s1 + out.cum, out.s2 + out.cum * out.cum);
            }
            pl.undo_pending();
            self.t[3] += c.elapsed().as_secs_f64();
        }
        Ok(out)
    }

    fn lcs(&mut self, pl: &mut Placer, moves: usize, rlim: f64, t: f64, out: &mut Stats) -> Result<()> {
        let c = Instant::now();
        self.upload(pl)?;
        self.t[0] += c.elapsed().as_secs_f64();
        let c = Instant::now();
        let mut p = self.p;
        (p.range, p.temp) = (rlim.max(1.0) as u32, t as f32);
        (p.wwire, p.wtime) = (pl.w_wire as f32, pl.w_time as f32);
        let cum0 = out.cum;
        if let Some(at) = std::env::var("GOWIN_GPU_BENCH").ok().and_then(|v| v.parse::<u32>().ok())
            && self.first >= at
        {
            self.bench(&p)?;
        }
        let mut left = moves as f64;
        while left > 0.0 {
            // 競合で捨てた分は試したことにしないので、少しずつ出して数える。1 ステップの試行の数は直前の実績から見積もる
            let steps = ((left / (self.nprop as f64 * self.per_thread)).ceil() as usize).clamp(1, 256.min(MAX_STEPS));
            (p.first, p.nprop) = (self.first, self.nprop as u32);
            self.stream.memset_zeros(&mut self.stat)?;
            (p.step, p.nsteps) = (0, steps as u32);
            self.run(p)?;
            self.first += steps as u32;
            let stat = self.stream.clone_dtoh(&self.stat)?;
            let sum = |k: usize| stat.chunks(8).take(steps).map(|s| s[k] as usize).sum::<usize>();
            let (done, evals, lost, tried) = (sum(1), sum(2), sum(3), sum(4));
            // 競合で捨てたのは受理した移動だけなので、同じ割合の試行をなかったことにする（受理率を低く見積もると、
            // 探索範囲が早く縮んで悪い配置に固まる）
            let kept = if done + lost > 0 { done as f64 / (done + lost) as f64 } else { 1.0 };
            for s in stat.chunks(8).take(steps) {
                let n = s[4] as f64 * kept;
                out.cum += s[0] as f64 / 256.0;
                out.s1 += out.cum * n;
                out.s2 += out.cum * out.cum * n;
            }
            out.n += (tried as f64 * kept) as usize;
            out.acc += done;
            left -= tried as f64 * kept;
            self.per_thread = if self.tune.tries == 1 { 1.0 } else { tried as f64 / (steps * self.nprop) as f64 };
            pl.evals += (evals as f64 * kept) as usize;
            for (a, b) in self.n.iter_mut().zip([tried, evals, done, lost, steps]) {
                *a += b;
            }
            // 受理した移動の 1/3 より多くが競合したら減らし、1/8 より少なければ増やす
            if 3 * lost > done + lost {
                self.nprop = (self.nprop / 2).max(self.tune.min_prop);
            } else if 8 * lost < done + lost {
                self.nprop = (self.nprop * 2).min(self.tune.max_prop);
            }
        }
        self.t[1] += c.elapsed().as_secs_f64();
        let c = Instant::now();
        let cost = |pl: &Placer| pl.w_wire * pl.total() + pl.w_time * pl.wires.iter().map(|w| w.crit * w.delay).sum::<f64>();
        let before = cost(pl);
        self.download(pl)?;
        self.t[2] += c.elapsed().as_secs_f64();
        if std::env::var_os("GOWIN_GPU_CHECK").is_some() {
            eprintln!("GPU の差分の検査: 積んだ変化 {:.1}、計算し直した変化 {:.1}（温度 {t:.3}、1 ステップ {} 個）", out.cum - cum0, cost(pl) - before, self.nprop);
        }
        Ok(())
    }

    /// 調べもの用（GOWIN_GPU_BENCH=<通しのステップ>）: いまの状態を複製し、シードの数と移動の数を変えて速さを測って終わる。
    fn bench(&mut self, p: &Params) -> Result<()> {
        let st = self.stream.clone();
        // 書き換える表（Params::ptr の番号）と大きさ（u32 の数）
        let (nu, nl, nn, tiles) = (self.pos.len(), self.lcsite.len(), self.boxes.len(), (p.cols * p.rows) as usize);
        let nb = (p.nbig as usize).max(1);
        let own = [
            (0, nu), (1, nl), (2, tiles * 8), (3, self.hx.len()), (4, self.hy.len()), (5, nb * 4), (6, tiles * 8), (14, self.lcstart.len()), (15, self.cto.len()),
            (16, self.ccrit.len()), (18, tiles * 4), (19, nn), (20, 4 * MAX_PROP), (21, MAX_PROP), (22, 8 * MAX_STEPS), (23, nn),
        ];
        eprintln!("温度 {:.3}、範囲 {}", p.temp, p.range);
        let steps = 256u32;
        for (tries, loose) in [(1u32, 0u32), (1, 1), (8, 0), (8, 1)] {
            for (reps, nprop) in [(1usize, 1024u32), (1, 4096), (8, 1024), (8, 4096), (32, 1024), (64, 1024), (64, 4096)] {
                let mut keep: Vec<CudaSlice<u32>> = Vec::new();
                let mut jobs = Vec::new();
                let mut waits = Vec::new();
                for r in 0..reps {
                    let mut q = *p;
                    for (k, n) in own {
                        let d = st.alloc_zeros::<u32>(n)?;
                        // SAFETY: どちらも n 個の 4 バイトの値の並び
                        unsafe { cudarc::driver::result::memcpy_dtod_async(d.device_ptr(&st).0, p.ptr[k], 4 * n, st.cu_stream())? };
                        q.ptr[k] = d.device_ptr(&st).0;
                        keep.push(d);
                    }
                    (q.seed, q.step, q.nsteps, q.nprop, q.first, q.tries, q.loose) = (p.seed + r as u64, 0, steps, nprop, self.first, tries, loose);
                    let (done, wait) = sync_channel(1);
                    jobs.push(Job { p: q, done });
                    waits.push(wait);
                }
                st.memset_zeros(&mut self.stat)?;
                st.synchronize()?;
                self.shared.load.lock().unwrap().clear();
                *self.shared.ktime.lock().unwrap() = [0.0; 3];
                self.shared.jobs.lock().unwrap().send(jobs)?;
                for w in waits {
                    w.recv()?.map_err(|e| anyhow::anyhow!("GPU: {e}"))?;
                }
                let sec: f64 = self.shared.load.lock().unwrap().values().map(|v| v[0]).sum();
                let us = |s: f64| s / steps as f64 * 1e6;
                let k = *self.shared.ktime.lock().unwrap();
                // 有効な試行（競合で捨てた割合を除く）
                let mut tot = [0.0; 5];
                for d in keep.chunks(own.len()) {
                    for v in st.clone_dtoh(&d[14])?.chunks(8).take(steps as usize) {
                        for (t, &x) in tot.iter_mut().zip(v) {
                            *t += x as i32 as f64;
                        }
                    }
                }
                let kept = tot[1] / (tot[1] + tot[3]).max(1.0);
                eprintln!(
                    "{tries:2} 回{} {reps:2} シード × {nprop:4}: {:5.0} µs/ステップ（propose {:.0}、apply {:.0}）、試行 {:6.1} M/秒、有効 {:6.1} M/秒（残る割合 {:.2}）、実行 {:5.2} M/秒",
                    if loose == 1 { "・緩い" } else { "" }, us(sec), us(k[0]), us(k[1]), tot[4] / sec / 1e6, tot[4] * kept / sec / 1e6, kept, tot[1] / sec / 1e6
                );
            }
        }
        anyhow::bail!("GOWIN_GPU_BENCH: 測り終えた")
    }

    pub fn report(&self) -> String {
        let [tried, evals, done, lost, steps] = self.n;
        let [up, gpu, down, cpu] = self.t;
        format!(
            "GPU: 試行 {tried}（評価 {evals}、実行 {done}、競合 {lost}）、ステップ {steps}、GPU {gpu:.2} 秒（{:.1} M 試行/秒）、送り {up:.2}、取り込み {down:.2}、CPU の移動 {cpu:.2} 秒",
            tried as f64 / gpu / 1e6
        )
    }

    /// 相乗りの数ごとの、1 ステップの時間と試行の速さ（全シードの合計）。
    pub fn load(&self) -> String {
        let g = self.shared.load.lock().unwrap();
        let mut s = format!("GPU の相乗り（合計 {:.2} 秒）:", g.values().map(|v| v[0]).sum::<f64>());
        for (k, [sec, steps, threads, reps]) in g.iter() {
            s += &format!("\n  〜{k} シード: {sec:.2} 秒、平均 {:.1} シード・{:.0} 移動/ステップ、{:.0} µs/ステップ、{:.1} M 試行/秒", reps / steps, threads / steps, sec / steps * 1e6, threads / sec / 1e6);
        }
        s
    }
}

impl Placer<'_> {
    /// 採用されなかった移動の跡（`flat.pos` と `big.pending`）を片づける。
    fn undo_pending(&mut self) {
        self.move_units(&[]);
    }

    /// LC の位置をまとめて変えたあと、位置から決まる表（外接矩形・費用・大きいネットの数・接続の遅延）を作り直す。
    fn resync(&mut self) {
        self.flat.undo.clear();
        self.big.pending.clear();
        for n in 0..self.net_units.len() {
            self.boxes[n] = self.flat.bbox(n);
            self.net_cost[n] = if self.net_units[n].len() < 2 { 0.0 } else { self.boxes[n].half() };
            let b = self.big.id[n];
            if b != u32::MAX {
                let b = b as usize;
                self.big.hx[b].fill(0);
                self.big.hy[b].fill(0);
                for k in self.flat.start[n] as usize..self.flat.start[n + 1] as usize {
                    let (x, y) = self.flat.at(self.flat.terms[k]);
                    self.big.hx[b][x as usize] += 1;
                    self.big.hy[b][y as usize] += 1;
                }
            }
        }
        for k in 0..self.wires.len() {
            let w = self.wires[k];
            self.wires[k].delay = self.table.get(self.flat.at(w.from), self.flat.at(w.to)) as f64;
        }
    }
}
