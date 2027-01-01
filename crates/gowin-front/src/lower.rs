//! 解析 IR（veryl_analyzer::ir）→ WIR。
//!
//! - 子インスタンスは平坦化する（階層名は `u_child.` のように前置する）。
//! - 変数ごとに仮配線（Buf セル）を作り、各宣言（always_comb / always_ff / インスタンス出力）が
//!   駆動するビットを集めて最後に Buf の入力を埋める。Buf は `wir::clean` で消える。
//! - 文は記号実行する: 変数の「現在の値」を環境に持ち、if/case は環境を複製して両側を実行し、
//!   違いを Mux で合流させる。
//! - 式の幅の決め方は veryl-synthesizer（`conv/expression.rs`）に合わせる。

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use anyhow::{Result, anyhow, bail};
use veryl_analyzer::ir::{
    self as air, AssignDestination, Component, Declaration, Expression, Factor, Module, Op, Statement, TypeKind,
    VarId, VarKind,
};
use veryl_analyzer::symbol::{ClockDomain, SymbolId, SymbolKind};
use veryl_analyzer::symbol_table;
use veryl_analyzer::value::Value as AValue;
use veryl_parser::resource_table::TokenId;
use veryl_metadata::{Build, ClockType, ResetType};
use wir::{CellId, CellKind, Design, FfReset, FlipFlop, MemRead, MemWrite, Memory, Net, Value};

/// 未対応の構文。
#[derive(Debug, thiserror::Error)]
#[error("未対応: {0}")]
pub struct Unsupported(pub String);

fn unsupported<T>(what: impl Into<String>) -> Result<T> {
    Err(Unsupported(what.into()).into())
}

/// トップモジュール `top` を WIR に下ろす。
pub fn lower(ir: &air::Ir, top: &str, build: &Build) -> Result<Design> {
    lower_in(ir, top, build, std::path::Path::new("."))
}

/// `lower` と同じ。`$readmemh` の相対パスは `dir`（プロジェクトの場所）から探す。
pub fn lower_in(ir: &air::Ir, top: &str, build: &Build, dir: &std::path::Path) -> Result<Design> {
    let m = ir
        .components
        .iter()
        .find_map(|c| match c {
            Component::Module(m) if m.name.to_string() == top => Some(m),
            _ => None,
        })
        .ok_or_else(|| anyhow!("トップモジュール {top} が見つからない"))?;
    // 調べるとき用: 解析器の IR を表示する
    if std::env::var_os("GOWIN_DUMP_IR").is_some() {
        eprintln!("{m}");
    }
    let mut d = Design::new(top);
    let mut lw = Lowerer {
        d: &mut d,
        build,
        mems: BTreeMap::new(),
        next_wid: 0,
        ctx: Default::default(),
        call_depth: 0,
        dir: dir.to_path_buf(),
        domains: var_domains(),
        next_domain: 0,
    };
    lw.module(m, "", None, HashMap::new())?;
    wir::clean::clean(&mut d);
    Ok(d)
}

struct Lowerer<'a> {
    d: &'a mut Design,
    build: &'a Build,
    /// メモリ（配列の変数、定数の配列の動的な参照）。キーは階層名。
    mems: BTreeMap<String, MemBuild>,
    next_wid: u64,
    /// 定数の評価（添字・ビット選択など）に使う解析器の文脈。展開中の for の変数の値を入れておく。
    ctx: std::cell::RefCell<veryl_analyzer::Context>,
    /// 関数の呼び出しの深さ（再帰の検出）。
    call_depth: usize,
    /// プロジェクトの場所（`$readmemh` の相対パスの起点）。
    dir: std::path::PathBuf,
    /// 変数・ポートの宣言の字句 → クロック領域（解析器の記号表から）。
    domains: HashMap<TokenId, ClockDomain>,
    /// 次に割り当てる（階層をまたいだ）クロック領域の番号。
    next_domain: u32,
}

/// クロック領域の、モジュールの中での名前（`'a` の記号。省略した領域は None）。
type DomainKey = Option<SymbolId>;

/// 記号表の変数・ポートのクロック領域を、宣言の字句で引けるようにする。
fn var_domains() -> HashMap<TokenId, ClockDomain> {
    symbol_table::get_all()
        .into_iter()
        .filter_map(|s| match &s.kind {
            SymbolKind::Variable(v) => Some((s.token.id, v.clock_domain)),
            SymbolKind::Port(p) => Some((s.token.id, p.clock_domain)),
            _ => None,
        })
        .collect()
}

/// 作りかけのメモリ。読み出しは Buf の仮配線にしておき、モジュールの最後に Mem セルを作って埋める。
struct MemBuild {
    /// 宣言したモジュールの接頭辞。
    owner: String,
    width: usize,
    depth: usize,
    init: Option<Vec<bool>>,
    writes: Vec<MemWrite>,
    reads: Vec<(MemRead, CellId)>,
}

/// always_ff の中のメモリへの書き込み（まだ条件で絞っていないもの）。
#[derive(Clone)]
struct PendingWrite {
    id: u64,
    mem: String,
    /// ビットごとの許可。
    en: Value,
    addr: Value,
    data: Value,
}

/// 変数 1 つ分の情報。
struct Slot {
    name: String,
    width: usize,
    /// Buf の出力（他から参照される値）。定数（param/const）は値そのもの。
    signal: Value,
    buf: Option<CellId>,
    /// ビットごとの駆動元。
    driver: Vec<Option<Net>>,
    kind: VarKind,
    /// 配列なら (要素の幅, 各次元の大きさ)。
    array: Option<(usize, Vec<usize>)>,
    /// メモリとして扱う配列なら、メモリのキー（階層名）。
    mem: Option<String>,
    /// 3 ステートの駆動（トップの inout・出力だけ）: ビットごとの（出す値, 出力の許可）。
    tri: Vec<Option<(Net, Net)>>,
}

struct Scope<'m> {
    m: &'m Module,
    /// トップのモジュールか。
    top: bool,
    prefix: String,
    slots: HashMap<VarId, Slot>,
    /// クロックの変数の、階層をまたいだ領域の番号。
    cdom: HashMap<VarId, u32>,
}

/// always_ff の中の `let` で宣言した変数か（モジュールの `let` は always_ff の中で代入されない）。always_ff の中でも
/// 代入した値をそのまま読み、FF にしない。
fn is_block_let(sc: &Scope, id: VarId) -> bool {
    sc.m.variables.get(&id).is_some_and(|v| v.kind == VarKind::Let)
}

/// 記号実行の環境: ブロック内で代入された変数の現在値と、代入されたビット。
#[derive(Clone)]
struct Env {
    vals: HashMap<VarId, Value>,
    assigned: HashMap<VarId, Vec<bool>>,
    /// メモリへの書き込み（順に、後のものが優先）。
    writes: Vec<PendingWrite>,
    /// always_ff の中（代入は非ブロッキング）。式で読む変数は、この中で代入した値ではなく現在の値（FF の Q）。
    nonblocking: bool,
    /// for の中で break したか（Zero: していない、One: した、ほか: 実行時に決まる）。break 後の文は実行しない。
    brk: Net,
}

impl Default for Env {
    fn default() -> Self {
        Env { vals: HashMap::new(), assigned: HashMap::new(), writes: Vec::new(), nonblocking: false, brk: Net::Zero }
    }
}

impl<'a> Lowerer<'a> {
    /// モジュールを下ろす。`inputs` は子インスタンスとして呼ばれたときの入力ポートの値。
    fn module<'m>(
        &mut self,
        m: &'m Module,
        prefix: &str,
        inputs: Option<&HashMap<VarId, Value>>,
        mut dmap: HashMap<DomainKey, u32>,
    ) -> Result<Scope<'m>> {
        let is_top = inputs.is_none();
        let mut cdom = HashMap::new();
        let mut slots = HashMap::new();
        let not_mem = non_memory_vars(m);
        // 変数を決まった順で並べる（出力の決定性のため）
        let mut ids: Vec<&VarId> = m.variables.keys().collect();
        ids.sort();
        for id in ids {
            let v = &m.variables[id];
            let name = format!("{prefix}{}", path_str(&v.path));
            let width = var_width(v).ok_or_else(|| anyhow!("{name}: 幅が決まらない"))?;
            let array = if v.r#type.array.is_empty() {
                None
            } else {
                let ew = v.r#type.total_width().ok_or_else(|| anyhow!("{name}: 要素の幅が決まらない"))?;
                let dims = v.r#type.array.iter().map(|d| d.ok_or_else(|| anyhow!("{name}: 配列の大きさが決まらない"))).collect::<Result<Vec<_>>>()?;
                Some((ew, dims))
            };
            let slot = match v.kind {
                VarKind::Param | VarKind::Const => {
                    let signal = match &array {
                        // 定数の配列: 要素 i をビット [i * 幅, (i + 1) * 幅) に置く
                        Some((ew, _)) if v.value.len() > 1 => Value(v.value.iter().flat_map(|x| avalue_to_value(x, *ew).0).collect()),
                        _ => v.value.first().map(|x| avalue_to_value(x, width)).unwrap_or_else(|| Value::undef(width)),
                    };
                    let signal = signal.resize(width, false);
                    Slot { name, width, signal, buf: None, driver: vec![], kind: v.kind, array, mem: None, tri: vec![] }
                }
                VarKind::Variable if array.as_ref().is_some_and(|(_, d)| d.len() == 1) && !not_mem.contains(id) => {
                    // メモリ: always_ff の中だけで（リセットなしで）書かれる 1 次元の配列
                    let (ew, dims) = array.clone().unwrap();
                    self.mems.insert(name.clone(), MemBuild { owner: prefix.to_string(), width: ew, depth: dims[0], init: None, writes: vec![], reads: vec![] });
                    Slot { name: name.clone(), width, signal: Value::default(), buf: None, driver: vec![], kind: v.kind, array, mem: Some(name), tri: vec![] }
                }
                _ => {
                    let buf = self.d.add_named(CellKind::Buf(Value::undef(width)), name.clone());
                    let signal = self.d.output(buf);
                    Slot { name, width, signal, buf: Some(buf), driver: vec![None; width], kind: v.kind, array, mem: None, tri: vec![] }
                }
            };
            slots.insert(*id, slot);
            if v.r#type.is_clock() && !matches!(v.kind, VarKind::Param | VarKind::Const) {
                let key = self.var_domain(m, v);
                let next = &mut self.next_domain;
                let gid = *dmap.entry(key).or_insert_with(|| {
                    *next += 1;
                    *next - 1
                });
                cdom.insert(*id, gid);
                self.d.clock_domains.insert(format!("{prefix}{}", path_str(&v.path)), gid);
            }
        }
        let mut sc = Scope { m, top: is_top, prefix: prefix.to_string(), slots, cdom };
        // 関数の引数・戻り値の変数（m.ports に入っているが、モジュールのポートではない）
        let fn_vars: HashSet<VarId> = m
            .functions
            .values()
            .flat_map(|f| f.functions.iter().flat_map(|b| b.arg_map.values().copied().chain(b.ret)))
            .collect();

        // 入力ポート
        for (path, id) in &m.ports {
            if fn_vars.contains(id) {
                continue;
            }
            let slot = sc.slots.get_mut(id).unwrap();
            if slot.kind == VarKind::Inout {
                if !is_top {
                    return unsupported(format!("トップでないモジュールの inout ポート {}", slot.name));
                }
                // パッドから読む値。駆動は assign の `c ? x : 'z` から（`tri`）
                let val = self.d.add_inout(path_str(path), slot.width);
                for (i, n) in val.iter().enumerate() {
                    slot.driver[i] = Some(*n);
                }
                slot.tri = vec![None; slot.width];
                continue;
            }
            if slot.kind != VarKind::Input {
                continue;
            }
            let val = if is_top {
                self.d.add_input(path_str(path), slot.width)
            } else {
                inputs.unwrap().get(id).cloned().unwrap_or_else(|| Value::undef(slot.width))
            };
            for (i, n) in val.iter().enumerate() {
                slot.driver[i] = Some(*n);
            }
        }

        for decl in &m.declarations {
            self.declaration(&mut sc, decl)?;
        }

        // このモジュールのメモリを作る
        let keys: Vec<String> = self.mems.iter().filter(|(_, b)| b.owner == prefix).map(|(k, _)| k.clone()).collect();
        for k in keys {
            let mb = self.mems.remove(&k).unwrap();
            let mem = Memory {
                name: k.clone(),
                width: mb.width,
                depth: mb.depth,
                init: mb.init,
                writes: mb.writes,
                reads: mb.reads.iter().map(|(r, _)| r.clone()).collect(),
            };
            let cell = self.d.add_named(CellKind::Mem(Box::new(mem)), k.clone());
            let out = self.d.output(cell);
            for (i, (_, buf)) in mb.reads.iter().enumerate() {
                self.d.cell_mut(*buf).kind = CellKind::Buf(out.slice(i * mb.width, mb.width));
            }
        }

        // 仮配線を埋める
        let mut undriven = Vec::new();
        for slot in sc.slots.values() {
            if let Some(buf) = slot.buf {
                let v = Value(slot.driver.iter().map(|x| x.unwrap_or(Net::Undef)).collect());
                if slot.driver.iter().any(|x| x.is_none()) && matches!(slot.kind, VarKind::Variable | VarKind::Output) {
                    undriven.push(slot.name.clone());
                }
                self.d.cell_mut(buf).kind = CellKind::Buf(v);
                self.d.names.insert(slot.name.clone(), slot.signal.clone());
                if !is_top && slot.kind == VarKind::Input {
                    self.d.inner_inputs.insert(slot.name.clone());
                }
            }
        }
        if !undriven.is_empty() {
            undriven.sort();
            log::debug!("駆動されないビットのある変数: {}", undriven.join(", "));
        }

        if is_top {
            let mut outs: Vec<(&air::VarPath, &VarId)> = m.ports.iter().filter(|(_, id)| !fn_vars.contains(id)).collect();
            outs.sort_by_key(|(p, _)| path_str(p));
            for (path, id) in outs {
                let slot = &sc.slots[id];
                let tri = |slot: &Slot, i: usize, d: Net| slot.tri.get(i).copied().flatten().unwrap_or((d, Net::One));
                match slot.kind {
                    VarKind::Output => {
                        self.d.add_output(path_str(path), slot.signal.clone());
                        if slot.tri.iter().any(|t| t.is_some()) {
                            let p = self.d.ports.len() - 1;
                            let (data, oe): (Vec<Net>, Vec<Net>) =
                                (0..slot.width).map(|i| tri(slot, i, slot.driver[i].unwrap_or(Net::Undef))).unzip();
                            self.d.set_tristate(p, Value(data), Value(oe));
                        }
                    }
                    VarKind::Inout => {
                        // 駆動しないビットは出さない
                        let p = self.d.ports.iter().position(|x| x.name == path_str(path)).unwrap();
                        let (data, oe): (Vec<Net>, Vec<Net>) =
                            (0..slot.width).map(|i| slot.tri[i].unwrap_or((Net::Undef, Net::Zero))).unzip();
                        self.d.set_tristate(p, Value(data), Value(oe));
                    }
                    _ => {}
                }
            }
        }
        Ok(sc)
    }

    fn declaration(&mut self, sc: &mut Scope, decl: &Declaration) -> Result<()> {
        match decl {
            Declaration::Comb(c) => {
                if let [Statement::Assign(a)] = c.statements.as_slice()
                    && self.tri_assign(sc, a)?
                {
                    return Ok(());
                }
                let mut env = Env::default();
                self.exec(sc, &c.statements, &mut env, false)?;
                if !env.writes.is_empty() {
                    return unsupported("always_comb の中での配列（メモリ）への書き込み");
                }
                self.commit(sc, &env, |_, v| Ok(v.clone()))?;
            }
            Declaration::Ff(ff) => self.ff(sc, ff)?,
            Declaration::Inst(inst) => self.inst(sc, inst)?,
            Declaration::Initial(x) => self.initial(sc, &x.statements)?,
            Declaration::Final(_) | Declaration::Null => {}
            Declaration::External(_) => return unsupported("external（component）宣言"),
            Declaration::Unsupported(_) => return unsupported("解析器が未対応とした宣言"),
        }
        Ok(())
    }

    /// initial の中の `$readmemh(ファイル, メモリ)` を、メモリの初期値にする。ほかの文は合成では見ない
    /// （FF の初期値は Gowin では 0 で、ここでは扱わない）。
    fn initial(&mut self, sc: &mut Scope, stmts: &[Statement]) -> Result<()> {
        for st in stmts {
            let Statement::SystemFunctionCall(c) = st else { continue };
            let air::SystemFunctionKind::Readmemh(file, out) = &c.kind else { continue };
            let file = self.const_string(sc, &file.0)?;
            let dsts = out.local();
            let [d] = dsts else { return unsupported("$readmemh の書き込み先（変数 1 つ）") };
            let slot = sc.slots.get(&d.id).ok_or_else(|| anyhow!("$readmemh: 未知の変数"))?;
            let Some(key) = slot.mem.clone() else {
                return unsupported(format!("$readmemh の書き込み先 {} がメモリでない", slot.name));
            };
            let path = self.dir.join(&file);
            let text = std::fs::read_to_string(&path).map_err(|e| anyhow!("$readmemh: {} が読めない: {e}", path.display()))?;
            let mb = self.mems.get_mut(&key).unwrap();
            let (w, depth) = (mb.width, mb.depth);
            let init = mb.init.get_or_insert_with(|| vec![false; w * depth]);
            for (i, word) in parse_hex_words(&text)? {
                if i >= depth {
                    bail!("$readmemh: {}: 番地 {i:#x} がメモリの大きさ {depth} を超える", path.display());
                }
                for (j, b) in word.iter().take(w).enumerate() {
                    init[i * w + j] = *b;
                }
            }
        }
        Ok(())
    }

    /// 文字列の定数（文字列のリテラルか、文字列の param）。
    fn const_string(&self, sc: &Scope, e: &Expression) -> Result<String> {
        if let Expression::Term(f) = e {
            match f.as_ref() {
                Factor::Value(ct) => {
                    if let Ok(v) = ct.get_value() {
                        return Ok(avalue_to_string(v));
                    }
                }
                Factor::Variable(id, ..) => {
                    if let Some(v) = sc.m.variables.get(id).and_then(|v| v.value.first()) {
                        return Ok(avalue_to_string(v));
                    }
                }
                _ => {}
            }
        }
        unsupported("文字列の定数でない $readmemh のファイル名")
    }

    /// 環境で代入されたビットを、変数の駆動元として登録する。
    fn commit(&mut self, sc: &mut Scope, env: &Env, mut f: impl FnMut(VarId, &Value) -> Result<Value>) -> Result<()> {
        let mut ids: Vec<&VarId> = env.assigned.keys().collect();
        ids.sort();
        for id in ids {
            let mask = &env.assigned[id];
            let v = f(*id, &env.vals[id])?;
            let slot = sc.slots.get_mut(id).unwrap();
            if slot.kind == VarKind::Inout {
                bail!("inout ポート {} への代入は、assign で `c ? x : 'z` の形にする", slot.name);
            }
            for (i, set) in mask.iter().enumerate() {
                if *set {
                    if slot.driver[i].is_some() || slot.tri.get(i).is_some_and(|t| t.is_some()) {
                        bail!("{}[{i}] が複数の場所から駆動されている", slot.name);
                    }
                    slot.driver[i] = Some(v.bit(i));
                }
            }
        }
        Ok(())
    }

    /// トップの inout・出力ポートへの 3 ステートの assign（`c ? x : 'z` など）。そうでなければ false。
    fn tri_assign(&mut self, sc: &mut Scope, a: &air::AssignStatement) -> Result<bool> {
        if !sc.top || a.hier_dst.is_some() {
            return Ok(false);
        }
        let tri_dst = |d: &AssignDestination| matches!(sc.slots[&d.id].kind, VarKind::Inout | VarKind::Output);
        if !a.dst.iter().all(tri_dst) {
            return Ok(false);
        }
        let total: usize = a.dst.iter().map(|d| self.dst_width(sc, d)).collect::<Result<Vec<_>>>()?.iter().sum();
        let env = Env::default();
        let (data, oe) = match self.tri_eval(sc, &env, &a.expr, total)? {
            Some(x) => x,
            None if a.dst.iter().any(|d| sc.slots[&d.id].kind == VarKind::Inout) => (self.eval(sc, &env, &a.expr, total)?, Value::ones(total)),
            None => return Ok(false),
        };
        // 代入先のビットの範囲は、ふつうの代入と同じ方法で求める
        let mut ed = Env::default();
        self.assign_dsts(sc, &mut ed, &a.dst, &data)?;
        let mut eo = Env::default();
        self.assign_dsts(sc, &mut eo, &a.dst, &oe)?;
        let mut ids: Vec<&VarId> = ed.assigned.keys().collect();
        ids.sort();
        for id in ids {
            let slot = sc.slots.get_mut(id).unwrap();
            if slot.tri.is_empty() {
                slot.tri = vec![None; slot.width];
            }
            for (i, set) in ed.assigned[id].iter().enumerate() {
                if *set {
                    if slot.tri[i].is_some() || (slot.kind != VarKind::Inout && slot.driver[i].is_some()) {
                        bail!("{}[{i}] が複数の場所から駆動されている", slot.name);
                    }
                    slot.tri[i] = Some((ed.vals[id].bit(i), eo.vals[id].bit(i)));
                    if slot.kind == VarKind::Output {
                        // モジュールの中で出力を読むと、出す値になる
                        slot.driver[i] = Some(ed.vals[id].bit(i));
                    }
                }
            }
        }
        Ok(true)
    }

    /// 式を（出す値, 出力の許可）にする。`'z` を含まなければ None。
    /// 扱うのは `'z` のリテラル（一部のビットだけ z でもよい）と、それを枝に持つ条件演算子（入れ子も可）。
    fn tri_eval(&mut self, sc: &Scope, env: &Env, e: &Expression, width: usize) -> Result<Option<(Value, Value)>> {
        if let Expression::Term(f) = e
            && let Factor::Value(ct) = f.as_ref()
            && let Ok(v) = ct.get_value()
        {
            let vw = v.width();
            let v = if vw == 0 { v.expand(width.max(1), false).into_owned() } else { v.clone() };
            let (payload, mask) = (v.payload(), v.mask_xz());
            let z = |i: usize| i < v.width() && mask.bit(i as u64) && payload.bit(i as u64);
            if !(0..width).any(z) {
                return Ok(None);
            }
            let data = avalue_to_value(&v, width);
            let oe = Value((0..width).map(|i| Net::from_bool(!z(i))).collect());
            return Ok(Some((data, oe)));
        }
        if let Some(f) = fix_arm_order(e) {
            return self.tri_eval(sc, env, &f, width);
        }
        if let Expression::Ternary(c, a, b, _) = e {
            let ta = self.tri_eval(sc, env, a, width)?;
            let tb = self.tri_eval(sc, env, b, width)?;
            if ta.is_none() && tb.is_none() {
                return Ok(None);
            }
            let s = self.cond(sc, env, c)?;
            let full = |this: &mut Self, t: Option<(Value, Value)>, x: &Expression| -> Result<(Value, Value)> {
                Ok(match t {
                    Some(t) => t,
                    None => (this.eval(sc, env, x, width)?, Value::ones(width)),
                })
            };
            let (da, oa) = full(self, ta, a)?;
            let (db, ob) = full(self, tb, b)?;
            // 出さない側（'z）のビットの値は使われないので、反対側の値にする（`if oe ? q : 'z` の I が q そのものになり、
            // FF を IO の中に入れられる）
            let pick = |x: &Value, ox: &Value, y: &Value| Value((0..width).map(|i| if ox.bit(i) == Net::Zero { y.bit(i) } else { x.bit(i) }).collect());
            let (da, db) = (pick(&da, &oa, &db), pick(&db, &ob, &da));
            let m = self.mux(s, db.clone(), da.clone());
            let data = Value((0..width).map(|i| if da.bit(i) == db.bit(i) { da.bit(i) } else { m.bit(i) }).collect());
            let oe = self.mux(s, ob, oa);
            return Ok(Some((data, oe)));
        }
        if let Expression::Concatenation(items, _) = e
            && items.iter().any(|(x, _)| has_z(x))
        {
            // {a, 'z} など（繰り返しのない連結だけ。各要素はそれぞれの幅）
            let (mut data, mut oe) = (Value::default(), Value::default());
            for (x, rep) in items.iter().rev() {
                if rep.is_some() {
                    return unsupported("'z を含む繰り返しの連結");
                }
                let xw = self_width(x);
                let (d, o) = match self.tri_eval(sc, env, x, xw)? {
                    Some(t) => t,
                    None => (self.eval(sc, env, x, xw)?, Value::ones(xw)),
                };
                data = data.concat(&d);
                oe = oe.concat(&o);
            }
            return Ok(Some((data.resize(width, false), oe.resize(width, false))));
        }
        if has_z(e) {
            return unsupported("この形の式の中の 'z（3 ステートは `c ? x : 'z`・連結・'z のリテラルで書く）");
        }
        Ok(None)
    }

    fn ff(&mut self, sc: &mut Scope, ff: &air::FfDeclaration) -> Result<()> {
        let clk_slot = &sc.slots[&ff.clock.id];
        let clk = clk_slot.signal.bit(0);
        let posedge = match &sc.m.variables[&ff.clock.id].r#type.kind {
            TypeKind::ClockPosedge => true,
            TypeKind::ClockNegedge => false,
            TypeKind::Clock => matches!(self.build.clock_type, ClockType::PosEdge),
            k => bail!("{}: クロックの型ではない ({k:?})", clk_slot.name),
        };
        let reset_info = match &ff.reset {
            None => None,
            Some(r) => {
                let slot = &sc.slots[&r.id];
                let (active_high, asynchronous) = match &sc.m.variables[&r.id].r#type.kind {
                    TypeKind::ResetAsyncHigh => (true, true),
                    TypeKind::ResetAsyncLow => (false, true),
                    TypeKind::ResetSyncHigh => (true, false),
                    TypeKind::ResetSyncLow => (false, false),
                    TypeKind::Reset => match self.build.reset_type {
                        ResetType::AsyncHigh => (true, true),
                        ResetType::AsyncLow => (false, true),
                        ResetType::SyncHigh => (true, false),
                        ResetType::SyncLow => (false, false),
                    },
                    k => bail!("{}: リセットの型ではない ({k:?})", slot.name),
                };
                Some((slot.signal.bit(0), active_high, asynchronous))
            }
        };

        // if_reset を分ける
        let (rst_stmts, norm_stmts): (&[Statement], &[Statement]) = match ff.statements.as_slice() {
            [Statement::IfReset(x)] => (&x.true_side, &x.false_side),
            stmts => {
                if stmts.iter().any(|s| matches!(s, Statement::IfReset(_))) {
                    return unsupported("always_ff の中で if_reset 以外の文と if_reset を並べる書き方");
                }
                (&[], stmts)
            }
        };
        let mut norm = Env { nonblocking: true, ..Default::default() };
        self.exec(sc, norm_stmts, &mut norm, true)?;
        let mut rst = Env { nonblocking: true, ..Default::default() };
        if reset_info.is_some() {
            self.exec(sc, rst_stmts, &mut rst, true)?;
        }

        if !rst.writes.is_empty() {
            return unsupported("if_reset の中での配列（メモリ）への書き込み");
        }
        // メモリへの書き込み。リセット中は書かない
        let not_rst = reset_info.map(|(net, active_high, _)| if active_high { self.not1(net) } else { net });
        let writes = self.merge_same_addr_writes(std::mem::take(&mut norm.writes));
        for w in writes {
            let en = match not_rst {
                None => w.en,
                Some(nr) => {
                    let mut cache: HashMap<Net, Net> = HashMap::new();
                    Value(w.en.iter().map(|e| *cache.entry(*e).or_insert_with(|| self.and1(*e, nr))).collect())
                }
            };
            if en.iter().all(|e| *e == Net::Zero) {
                continue;
            }
            self.mems.get_mut(&w.mem).unwrap().writes.push(MemWrite { clk, posedge, en, addr: w.addr, data: w.data });
        }

        // always_ff の中の let は、そのブロックの中だけの値（FF にしない）
        let ids: BTreeSet<VarId> =
            norm.assigned.keys().chain(rst.assigned.keys()).copied().filter(|id| !is_block_let(sc, *id)).collect();
        let mut merged = Env::default();
        for id in ids {
            let slot = &sc.slots[&id];
            let q_placeholder = slot.signal.clone();
            let d = norm.vals.get(&id).cloned().unwrap_or_else(|| q_placeholder.clone());
            let mut mask = norm.assigned.get(&id).cloned().unwrap_or_else(|| vec![false; slot.width]);
            let q = match reset_info {
                None => self.d.add_value(CellKind::Dff(FlipFlop { clk, posedge, d, ce: None, reset: None, init: None })),
                Some((net, active_high, asynchronous)) => {
                    // if_reset の中で書かないビットは、リセットの間は値を保つ（SystemVerilog の if (rst) … else … と同じ）。
                    // リセットのない FF にし、リセットの間は Q を D に戻す
                    let rmask = rst.assigned.get(&id).cloned().unwrap_or_else(|| vec![false; slot.width]);
                    for (a, b) in mask.iter_mut().zip(&rmask) {
                        *a |= *b;
                    }
                    let rv = rst.vals.get(&id).cloned().unwrap_or_else(|| q_placeholder.clone());
                    let (with_rst, held): (Vec<usize>, Vec<usize>) = (0..slot.width).partition(|&i| rmask[i]);
                    let mut q = vec![Net::Zero; slot.width];
                    if !with_rst.is_empty() {
                        let mut value = Vec::with_capacity(with_rst.len());
                        for &i in &with_rst {
                            match rv.bit(i) {
                                Net::Zero | Net::Undef => value.push(false),
                                Net::One => value.push(true),
                                Net::Cell(..) => {
                                    return unsupported(format!("{}: リセット値が定数でない", slot.name));
                                }
                            }
                        }
                        let dd = Value(with_rst.iter().map(|&i| d.bit(i)).collect());
                        let reset = Some(FfReset { net, active_high, asynchronous, value });
                        let qq = self.d.add_value(CellKind::Dff(FlipFlop { clk, posedge, d: dd, ce: None, reset, init: None }));
                        for (k, &i) in with_rst.iter().enumerate() {
                            q[i] = qq.bit(k);
                        }
                    }
                    if !held.is_empty() {
                        let rst_active = if active_high { net } else { self.not1(net) };
                        let dn = Value(held.iter().map(|&i| d.bit(i)).collect());
                        let qp = Value(held.iter().map(|&i| q_placeholder.bit(i)).collect());
                        let dd = self.mux(rst_active, dn, qp);
                        let qq = self.d.add_value(CellKind::Dff(FlipFlop { clk, posedge, d: dd, ce: None, reset: None, init: None }));
                        for (k, &i) in held.iter().enumerate() {
                            q[i] = qq.bit(k);
                        }
                    }
                    Value(q)
                }
            };
            merged.vals.insert(id, q);
            merged.assigned.insert(id, mask);
        }
        self.commit(sc, &merged, |_, v| Ok(v.clone()))
    }

    fn inst(&mut self, sc: &mut Scope, inst: &air::InstDeclaration) -> Result<()> {
        let child = match inst.component.as_ref() {
            Component::Module(m) => m,
            Component::Interface(_) => return Ok(()),
            Component::SystemVerilog(x) => {
                return unsupported(format!("SystemVerilog のインスタンス {}（プリミティブは Veryl のラッパーで指定する）", x.name));
            }
        };
        // インターフェースのポートの、向きのあるメンバー（modport の input・output）は inputs・outputs にも入っているので、
        // interface_bindings の同じメンバーは見なくてよい。向きのないメンバー（`bus: interface` のポート）は未対応
        for b in &inst.interface_bindings {
            // modport の外のメンバー（解析器が依存関係を調べるためだけに持つもの）。子の本体からは参照されない
            if child.interface_members.contains_key(&b.child) {
                continue;
            }
            let kind = child.variables.get(&b.child).map(|v| v.kind);
            if !matches!(kind, Some(VarKind::Input | VarKind::Output)) {
                let name = child.variables.get(&b.child).map(|v| format!("{}（{}）", path_str(&v.path), v.kind)).unwrap_or_else(|| format!("（子の変数 {:?} がない。親 {:?}）", b.child, b.parent));
                return unsupported(format!("インスタンス {} のインターフェースの向きのないメンバー {name}", inst.name));
            }
        }
        if let Some(prim) = prim_name(child) {
            return self.prim_inst(sc, inst, child, &prim);
        }
        let hier: String = inst.hierarchy.iter().map(|h| format!("{h}.")).collect();
        let prefix = format!("{}{hier}{}.", sc.prefix, inst.name);
        self.d.instances.insert(prefix.trim_end_matches('.').to_string(), child.name.to_string());
        let mut inputs = HashMap::new();
        let env = Env::default();
        for i in &inst.inputs {
            let w = child.variables.get(&i.id).and_then(var_width).ok_or_else(|| anyhow!("子のポートの幅が不明"))?;
            let v = self.eval(sc, &env, &i.expr, w)?;
            inputs.insert(i.id, v);
        }
        let dmap = self.child_domains(sc, child, inst);
        let child_scope = self.module(child, &prefix, Some(&inputs), dmap)?;
        let outs: Vec<(Vec<AssignDestination>, Value)> = inst
            .outputs
            .iter()
            .map(|o| (o.dst.clone(), child_scope.slots[&o.id].signal.clone()))
            .collect();
        drop(child_scope);
        let mut env = Env::default();
        for (dst, v) in outs {
            self.assign_dsts(sc, &mut env, &dst, &v)?;
        }
        self.commit(sc, &env, |_, v| Ok(v.clone()))
    }

    /// 変数のクロック領域（ポートは port_types、それ以外は記号表）。
    fn var_domain(&self, m: &Module, v: &air::Variable) -> DomainKey {
        let cd = match m.port_types.get(&v.path) {
            Some((_, cd)) => *cd,
            None => self.domains.get(&v.token.beg.id).copied().unwrap_or_default(),
        };
        cd.domain_id()
    }

    /// 子のインスタンスの領域を、クロックのポートにつないだ親の変数の領域につなぐ（つながらない領域は新しい番号）。
    fn child_domains(&self, sc: &Scope, child: &Module, inst: &air::InstDeclaration) -> HashMap<DomainKey, u32> {
        let mut dmap = HashMap::new();
        let mut link = |cid: VarId, pid: VarId| {
            let Some(cv) = child.variables.get(&cid) else { return };
            if !cv.r#type.is_clock() {
                return;
            }
            if let Some(g) = sc.cdom.get(&pid) {
                dmap.entry(self.var_domain(child, cv)).or_insert(*g);
            }
        };
        for i in &inst.inputs {
            if let Expression::Term(f) = &i.expr
                && let Factor::Variable(pid, ..) = f.as_ref()
            {
                link(i.id, *pid);
            }
        }
        for o in &inst.outputs {
            if let [d] = o.dst.as_slice() {
                link(o.id, d.id);
            }
        }
        dmap
    }

    /// プリミティブのラッパーのインスタンスを、Gowin のセル（WIR の Target）にする。
    /// パラメータはラッパーの param の値（文字列は文字列、それ以外は整数）、ポートはラッパーのポート名のまま。
    fn prim_inst(&mut self, sc: &mut Scope, inst: &air::InstDeclaration, child: &Module, prim: &str) -> Result<()> {
        let mut ids: Vec<&VarId> = child.variables.keys().collect();
        ids.sort();
        let mut params = std::collections::BTreeMap::new();
        let mut outputs = Vec::new();
        for id in &ids {
            let v = &child.variables[id];
            let name = path_str(&v.path);
            match v.kind {
                VarKind::Param => {
                    let Some(val) = v.value.first() else { continue };
                    let p = if v.r#type.kind == TypeKind::String {
                        wir::Param::Str(avalue_to_string(val))
                    } else if val.width() > 63 || matches!(v.r#type.kind, TypeKind::Bit | TypeKind::Logic) {
                        // BSRAM の INIT_RAM_xx（256 / 288 ビット）など、`bit`・`logic` で宣言したもの。宣言の幅のビット列のまま渡す
                        // （Yosys と同じ。gowin_pack は GW5A の DSP の P_SEL などを 1 ビットの文字列 "1" として読む）
                        let w = var_width(v).unwrap_or(val.width());
                        let bits = avalue_to_value(val, w);
                        let b = bits
                            .iter()
                            .map(|b| match b {
                                Net::One => Some(true),
                                Net::Zero => Some(false),
                                _ => None,
                            })
                            .collect::<Option<Vec<bool>>>();
                        wir::Param::Bits(b.ok_or_else(|| anyhow!("{prim} のパラメータ {name} が定数でない"))?)
                    } else {
                        let w = val.width().min(63);
                        let bits = avalue_to_value(val, w);
                        let n = bits.iter().enumerate().try_fold(0i64, |acc, (i, b)| match b {
                            Net::One => Some(acc | (1 << i)),
                            Net::Zero => Some(acc),
                            _ => None,
                        });
                        wir::Param::Int(n.ok_or_else(|| anyhow!("{prim} のパラメータ {name} が定数でない"))?)
                    };
                    params.insert(name, p);
                }
                VarKind::Output => {
                    let w = var_width(v).ok_or_else(|| anyhow!("{prim} のポート {name} の幅が不明"))?;
                    outputs.push((**id, name, w));
                }
                _ => {}
            }
        }
        let env = Env::default();
        let mut inputs = Vec::new();
        for i in &inst.inputs {
            let v = &child.variables[&i.id];
            let w = var_width(v).ok_or_else(|| anyhow!("{prim} のポートの幅が不明"))?;
            inputs.push((path_str(&v.path), self.eval(sc, &env, &i.expr, w)?));
        }
        let name = format!("{}{}", sc.prefix, inst.name);
        let cell = self.d.add_named(
            CellKind::Target {
                prim: prim.to_string(),
                params,
                inputs,
                outputs: outputs.iter().map(|(_, n, w)| (n.clone(), *w)).collect(),
            },
            name,
        );
        let y = self.d.output(cell);
        let mut env = Env::default();
        let mut off = 0;
        for (id, _, w) in &outputs {
            let v = y.slice(off, *w);
            off += w;
            for o in inst.outputs.iter().filter(|o| o.id == *id) {
                self.assign_dsts(sc, &mut env, &o.dst, &v)?;
            }
        }
        self.commit(sc, &env, |_, v| Ok(v.clone()))
    }

    // ---- 文 ----

    fn exec(&mut self, sc: &Scope, stmts: &[Statement], env: &mut Env, in_ff: bool) -> Result<()> {
        for s in stmts {
            self.guarded(sc, env, |lw, e| lw.stmt(sc, s, e, in_ff))?;
        }
        Ok(())
    }

    /// break していなければ f を実行する（break したかが実行時に決まるなら、した場合は env をそのまま残す）。
    fn guarded(&mut self, sc: &Scope, env: &mut Env, f: impl FnOnce(&mut Self, &mut Env) -> Result<()>) -> Result<()> {
        match env.brk {
            Net::One => Ok(()),
            Net::Zero => f(self, env),
            b => {
                let mut t = env.clone();
                t.brk = Net::Zero;
                f(self, &mut t)?;
                let old = env.clone();
                // b ? old : t
                *env = self.merge(sc, b, &t, &old);
                Ok(())
            }
        }
    }

    /// 関数を呼ぶ（本体をその場で展開する）。出力の引数は呼び出し側の env に代入する。戻り値を返す。
    /// `return` は戻り値の変数への代入（本体の最後でなくても、そこで抜けはしない。Veryl の return は最後に置く）。
    fn call(&mut self, sc: &Scope, env: &mut Env, x: &air::FunctionCall) -> Result<Option<Value>> {
        let f = sc.m.functions.get(&x.id).ok_or_else(|| anyhow!("未知の関数 {}", x.id))?;
        let body = f.get_function(x.index.as_deref().unwrap_or(&[])).ok_or_else(|| anyhow!("関数 {} の本体がない", f.name))?;
        self.call_depth += 1;
        if self.call_depth > 64 {
            bail!("関数 {} の呼び出しが深すぎる（再帰）", f.name);
        }
        // 関数の中の変数はブロッキング。always_ff から呼ぶときは、モジュールの変数は現在の値（FF の Q）を読む
        let mut fe = Env { nonblocking: false, ..Default::default() };
        if !env.nonblocking {
            fe.vals = env.vals.clone();
        }
        for (path, e) in x.inputs.iter() {
            let id = *body.arg_map.get(path).ok_or_else(|| anyhow!("関数 {} の引数 {path} がない", f.name))?;
            let w = sc.slots.get(&id).ok_or_else(|| anyhow!("関数 {} の引数 {path} の変数がない", f.name))?.width;
            let v = self.eval(sc, env, e, w)?;
            fe.vals.insert(id, v);
            fe.assigned.insert(id, vec![true; w]);
        }
        let r = self.exec(sc, &body.statements, &mut fe, false);
        self.call_depth -= 1;
        r?;
        if !fe.writes.is_empty() {
            return unsupported("関数の中でのメモリへの書き込み");
        }
        for (path, dsts) in x.outputs.iter() {
            let id = *body.arg_map.get(path).ok_or_else(|| anyhow!("関数 {} の引数 {path} がない", f.name))?;
            let v = fe.vals.get(&id).cloned().unwrap_or_else(|| Value::undef(sc.slots[&id].width));
            self.assign_dsts(sc, env, dsts, &v)?;
        }
        Ok(body.ret.map(|r| fe.vals.get(&r).cloned().unwrap_or_else(|| Value::undef(sc.slots[&r].width))))
    }

    /// for を展開する（範囲は定数）。ループの変数は self.ctx に定数として入れる。
    fn for_stmt(&mut self, sc: &Scope, x: &air::ForStatement, env: &mut Env, in_ff: bool) -> Result<()> {
        let w = x.var_type.total_width().unwrap_or(32);
        let signed = x.var_type.signed;
        let (start, end) = x.range.bounds();
        let (start, end) = {
            let mut c = self.ctx.borrow_mut();
            (start.eval_value(&mut c), end.eval_value(&mut c))
        };
        let (Some(start), Some(end)) = (start, end) else { return unsupported("範囲が定数でない for") };
        let mut iters: Vec<usize> = Vec::new();
        const LIMIT: usize = 1 << 16;
        match &x.range {
            air::ForRange::Forward { inclusive, step, .. } => {
                let mut i = start;
                while if *inclusive { i <= end } else { i < end } {
                    iters.push(i);
                    i += (*step).max(1);
                    if iters.len() > LIMIT {
                        bail!("for の回数が多すぎる");
                    }
                }
            }
            air::ForRange::Reverse { inclusive, step, .. } => {
                let mut v = Vec::new();
                let mut i = start;
                while if *inclusive { i <= end } else { i < end } {
                    v.push(i);
                    i += (*step).max(1);
                    if v.len() > LIMIT {
                        bail!("for の回数が多すぎる");
                    }
                }
                iters = v.into_iter().rev().collect();
            }
            air::ForRange::Stepped { inclusive, step, op, .. } => {
                let mut i = start;
                while if *inclusive { i <= end } else { i < end } {
                    iters.push(i);
                    let n = match op {
                        air::Op::Add => i.checked_add(*step),
                        air::Op::Sub => i.checked_sub(*step),
                        air::Op::Mul => i.checked_mul(*step),
                        air::Op::Div => i.checked_div(*step),
                        air::Op::LogicShiftL | air::Op::ArithShiftL => i.checked_shl(*step as u32),
                        air::Op::LogicShiftR | air::Op::ArithShiftR => i.checked_shr(*step as u32),
                        _ => return unsupported(format!("for の step の演算 {op}")),
                    };
                    match n {
                        Some(n) if n != i => i = n,
                        _ => break,
                    }
                    if iters.len() > LIMIT {
                        bail!("for の回数が多すぎる");
                    }
                }
            }
        }
        let var = sc.m.variables.get(&x.var_id).cloned();
        let saved = self.ctx.borrow().variables.get(&x.var_id).cloned();
        let mut r = Ok(());
        for i in iters {
            if env.brk == Net::One {
                break;
            }
            let av = AValue::U64(veryl_analyzer::value::ValueU64::new(i as u64, w, signed));
            let mut v = var.clone().unwrap_or_else(|| panic!("for の変数 {} の宣言がない", x.var_id));
            v.value = vec![av];
            self.ctx.borrow_mut().variables.insert(x.var_id, v);
            r = self.guarded(sc, env, |lw, e| lw.exec(sc, &x.body, e, in_ff));
            if r.is_err() {
                break;
            }
        }
        {
            let mut c = self.ctx.borrow_mut();
            match saved {
                Some(v) => c.variables.insert(x.var_id, v),
                None => c.variables.remove(&x.var_id),
            };
        }
        // break はこの for を抜けるだけ
        env.brk = Net::Zero;
        r
    }

    fn stmt(&mut self, sc: &Scope, s: &Statement, env: &mut Env, in_ff: bool) -> Result<()> {
        match s {
            Statement::Assign(a) => {
                if a.hier_dst.is_some() {
                    return unsupported("階層参照への代入");
                }
                let total: usize = a.dst.iter().map(|d| self.dst_width(sc, d)).collect::<Result<Vec<_>>>()?.iter().sum();
                let v = self.eval(sc, env, &a.expr, total)?;
                self.assign_dsts(sc, env, &a.dst, &v)
            }
            Statement::If(x) => {
                let c = self.cond(sc, env, &x.cond)?;
                match c.as_const() {
                    Some(true) => self.exec(sc, &x.true_side, env, in_ff),
                    Some(false) => self.exec(sc, &x.false_side, env, in_ff),
                    None => {
                        let mut t = env.clone();
                        self.exec(sc, &x.true_side, &mut t, in_ff)?;
                        let mut f = env.clone();
                        self.exec(sc, &x.false_side, &mut f, in_ff)?;
                        *env = self.merge(sc, c, &f, &t);
                        Ok(())
                    }
                }
            }
            Statement::Case(x) => {
                let keep = self.case_keep(sc, x, env, in_ff)?;
                self.case(sc, x, 0, env, in_ff, keep.as_ref())
            }
            Statement::IfReset(_) => unsupported("always_ff の先頭以外の if_reset"),
            Statement::For(x) => self.for_stmt(sc, x, env, in_ff),
            Statement::SystemFunctionCall(_) => {
                log::warn!("システム関数呼び出しは合成では無視する");
                Ok(())
            }
            Statement::FunctionCall(x) => {
                self.call(sc, env, x)?;
                Ok(())
            }
            Statement::TbMethodCall(_) => Ok(()),
            Statement::Break => {
                env.brk = Net::One;
                Ok(())
            }
            Statement::Unsupported(_) => unsupported("解析器が未対応とした文"),
            Statement::Null => Ok(()),
        }
    }

    /// `case` の腕が互いに排他（ラベルがどれも定数で、すべて違う）なら、`default` が値を変えうる変数の集合を返す。
    ///
    /// 腕が排他なら、ある腕で値を変えない変数は、その腕を選んだときの値が「後ろの腕をどれも選ばないとき」の値、
    /// つまり `default` の値と同じになる。`default` もその変数を変えないなら、その腕の選択（`sel ? 前の値 : 後ろの腕`）は
    /// いらない。CSR のように多くの腕を持つ `case` で、腕ごとに全部のレジスタへ選択が入るのを防ぐ。
    fn case_keep(&mut self, sc: &Scope, x: &air::CaseStatement, env: &Env, in_ff: bool) -> Result<Option<BTreeSet<VarId>>> {
        if x.arms.len() < 2 {
            return Ok(None);
        }
        // ラベルは同じ幅で比べる（幅の違う同じ数を、違うラベルと見ないように）
        let mut w = self_width(&x.case_target);
        for arm in &x.arms {
            for p in &arm.patterns {
                let air::CasePattern::Eq(e) = p else { return Ok(None) };
                w = w.max(self_width(e));
            }
        }
        let mut seen: HashSet<Vec<bool>> = HashSet::new();
        for arm in &x.arms {
            let mut mine: HashSet<Vec<bool>> = HashSet::new();
            for p in &arm.patterns {
                let air::CasePattern::Eq(e) = p else { return Ok(None) };
                let v = self.eval(sc, env, e, w)?;
                let Some(bits) = v.0.iter().map(|n| n.as_const()).collect::<Option<Vec<bool>>>() else {
                    return Ok(None);
                };
                mine.insert(bits);
            }
            for b in mine {
                if !seen.insert(b) {
                    return Ok(None);
                }
            }
        }
        let mut d = env.clone();
        self.exec(sc, &x.default, &mut d, in_ff)?;
        let changed = d
            .vals
            .iter()
            .filter(|(id, v)| env.vals.get(id).unwrap_or(&sc.slots[id].signal) != *v)
            .map(|(id, _)| *id)
            .collect();
        Ok(Some(changed))
    }

    fn case(
        &mut self,
        sc: &Scope,
        x: &air::CaseStatement,
        i: usize,
        env: &mut Env,
        in_ff: bool,
        keep: Option<&BTreeSet<VarId>>,
    ) -> Result<()> {
        if i == x.arms.len() {
            return self.exec(sc, &x.default, env, in_ff);
        }
        let arm = &x.arms[i];
        let tw = self_width(&x.case_target);
        let mut terms = Vec::new();
        for p in &arm.patterns {
            let t = match p {
                air::CasePattern::Eq(e) => {
                    let w = tw.max(self_width(e));
                    let a = self.eval(sc, env, &x.case_target, w)?;
                    let b = self.eval(sc, env, e, w)?;
                    self.eq(a, b)
                }
                air::CasePattern::Range { lo, hi, inclusive } => {
                    let w = tw.max(self_width(lo)).max(self_width(hi));
                    let t = self.eval(sc, env, &x.case_target, w)?;
                    let lo = self.eval(sc, env, lo, w)?;
                    let hi = self.eval(sc, env, hi, w)?;
                    let below_lo = self.lt(t.clone(), lo, false);
                    let ge_lo = self.not1(below_lo);
                    let le_hi = if *inclusive {
                        let gt = self.lt(hi, t, false);
                        self.not1(gt)
                    } else {
                        self.lt(t, hi, false)
                    };
                    self.and1(ge_lo, le_hi)
                }
            };
            terms.push(t);
        }
        let c = terms.into_iter().reduce(|a, b| self.or1(a, b)).unwrap_or(Net::Zero);
        match c.as_const() {
            Some(true) => self.exec(sc, &arm.body, env, in_ff),
            Some(false) => self.case(sc, x, i + 1, env, in_ff, keep),
            None => {
                let mut t = env.clone();
                self.exec(sc, &arm.body, &mut t, in_ff)?;
                let mut f = env.clone();
                self.case(sc, x, i + 1, &mut f, in_ff, keep)?;
                let merged = self.merge(sc, c, &f, &t);
                if let Some(changed) = keep {
                    // この腕で変わらず、default でも変わらない変数は、後ろの腕の値をそのまま使う（case_keep）
                    // ビットごとにも同じ（`x[31:0] = …` の腕では、上のビットは後ろの腕の値のまま）
                    let mut merged = merged;
                    let ids: Vec<VarId> = merged.vals.keys().copied().collect();
                    for id in ids {
                        if changed.contains(&id) {
                            continue;
                        }
                        let base = env.vals.get(&id).unwrap_or(&sc.slots[&id].signal);
                        let vt = t.vals.get(&id).unwrap_or(&sc.slots[&id].signal);
                        let vf = f.vals.get(&id).unwrap_or(&sc.slots[&id].signal);
                        if vt == base {
                            merged.vals.insert(id, vf.clone());
                        } else if vt.width() == base.width() && vt.iter().zip(base.iter()).any(|(a, b)| a == b) {
                            let m = &merged.vals[&id];
                            let bits = (0..vt.width()).map(|i| if vt.bit(i) == base.bit(i) { vf.bit(i) } else { m.bit(i) }).collect();
                            merged.vals.insert(id, Value::new(bits));
                        }
                    }
                    *env = merged;
                } else {
                    *env = merged;
                }
                Ok(())
            }
        }
    }

    /// 2 つの環境を `sel` で合流させる（sel=1 で `t`）。
    fn merge(&mut self, sc: &Scope, sel: Net, f: &Env, t: &Env) -> Env {
        let ids: BTreeSet<VarId> = f.vals.keys().chain(t.vals.keys()).copied().collect();
        let brk = self.mux(sel, Value::from(f.brk), Value::from(t.brk)).bit(0);
        let mut out = Env { nonblocking: f.nonblocking, brk, ..Default::default() };
        for id in ids {
            let base = &sc.slots[&id].signal;
            let vf = f.vals.get(&id).unwrap_or(base).clone();
            let vt = t.vals.get(&id).unwrap_or(base).clone();
            let v = self.mux(sel, vf, vt);
            out.vals.insert(id, v);
            let w = sc.slots[&id].width;
            let mf = f.assigned.get(&id).cloned().unwrap_or_else(|| vec![false; w]);
            let mt = t.assigned.get(&id).cloned().unwrap_or_else(|| vec![false; w]);
            out.assigned.insert(id, mf.iter().zip(&mt).map(|(a, b)| *a || *b).collect());
        }
        // メモリへの書き込み: 分岐の前からあるもの（同じ id）はそのまま、分岐の中で増えたものはメモリごとに順に組にして sel で選ぶ
        // （両側は同時には起きないので、組にしても優先順位は変わらない）
        let common = f.writes.iter().zip(&t.writes).take_while(|(a, b)| a.id == b.id).count();
        out.writes = f.writes[..common].to_vec();
        let mut keys: Vec<&String> = f.writes[common..].iter().chain(&t.writes[common..]).map(|w| &w.mem).collect();
        keys.sort();
        keys.dedup();
        for k in keys {
            let fw: Vec<&PendingWrite> = f.writes[common..].iter().filter(|w| &w.mem == k).collect();
            let tw: Vec<&PendingWrite> = t.writes[common..].iter().filter(|w| &w.mem == k).collect();
            for i in 0..fw.len().max(tw.len()) {
                let (a, b) = (fw.get(i).copied(), tw.get(i).copied());
                let any = a.or(b).unwrap();
                let w = any.en.width();
                let aw = a.map_or(0, |x| x.addr.width()).max(b.map_or(0, |x| x.addr.width()));
                let pick = |x: Option<&PendingWrite>, f: fn(&PendingWrite) -> Value| x.map(f).unwrap_or_else(|| f(any));
                let en_f = a.map(|x| x.en.clone()).unwrap_or_else(|| Value::zero(w));
                let en_t = b.map(|x| x.en.clone()).unwrap_or_else(|| Value::zero(w));
                // 許可はビットごとに作る（同じ組み合わせのビットは同じネットにして、合成で列を分けずに済むようにする）
                let mut cache: HashMap<(Net, Net), Net> = HashMap::new();
                let mut en_bits = Vec::with_capacity(w);
                for (bf, bt) in en_f.iter().zip(en_t.iter()) {
                    let n = match cache.get(&(*bf, *bt)) {
                        Some(n) => *n,
                        None => {
                            let n = self.mux(sel, Value::from(*bf), Value::from(*bt)).bit(0);
                            cache.insert((*bf, *bt), n);
                            n
                        }
                    };
                    en_bits.push(n);
                }
                let en = Value(en_bits);
                let addr_f = pick(a, |x| x.addr.clone()).resize(aw, false);
                let addr_t = pick(b, |x| x.addr.clone()).resize(aw, false);
                let addr = self.mux(sel, addr_f, addr_t);
                let data_f = pick(a, |x| x.data.clone());
                let data_t = pick(b, |x| x.data.clone());
                let data = self.mux(sel, data_f, data_t);
                self.next_wid += 1;
                out.writes.push(PendingWrite { id: self.next_wid, mem: k.clone(), en, addr, data });
            }
        }
        out
    }

    fn dst_width(&self, sc: &Scope, d: &AssignDestination) -> Result<usize> {
        if self.dst_dynamic(sc, d) {
            return d.total_width(&mut self.ctx.borrow_mut()).ok_or_else(|| anyhow!("{}: 代入先の幅が不明", sc.slots[&d.id].name));
        }
        Ok(self.dst_range(sc, d)?.1)
    }

    /// 代入先の添字・ビット選択が定数でない（メモリでない変数）か。
    fn dst_dynamic(&self, sc: &Scope, d: &AssignDestination) -> bool {
        let Some(slot) = sc.slots.get(&d.id) else { return false };
        if slot.mem.is_some() {
            return false;
        }
        let mut ctx = self.ctx.borrow_mut();
        let idx_dyn = !d.index.indices.is_empty()
            && slot.array.as_ref().is_some_and(|(_, dims)| const_index(&mut ctx, &d.index.indices, dims).is_none());
        let ty = if d.index.indices.is_empty() { sc.m.variables[&d.id].r#type.clone() } else { elem_type(&sc.m.variables[&d.id].r#type) };
        let sel_dyn = !d.select.is_empty() && d.select.eval_value(&mut ctx, &ty, false).is_none();
        idx_dyn || sel_dyn
    }

    /// 定数でない添字・ビット選択への代入: 書く可能性のある場所ごとに「添字が一致すれば part、でなければ今の値」にする。
    fn assign_dynamic(&mut self, sc: &Scope, env: &mut Env, d: &AssignDestination, part: &Value) -> Result<()> {
        let slot = &sc.slots[&d.id];
        let name = slot.name.clone();
        if slot.buf.is_none() {
            bail!("{name} は代入できない（定数）");
        }
        let var_ty = sc.m.variables[&d.id].r#type.clone();
        // 要素の候補: (条件, 要素の先頭のビット, 要素の幅)
        let mut elems: Vec<(Net, usize, usize)> = Vec::new();
        let ety;
        if d.index.indices.is_empty() {
            elems.push((Net::One, 0, slot.width));
            ety = var_ty.clone();
        } else {
            let Some((ew, dims)) = slot.array.clone() else { bail!("{name}: 配列でない変数に添字がある") };
            if d.index.range.is_some() || d.index.indices.len() != dims.len() {
                return unsupported(format!("{name}: 配列の範囲・一部の次元への代入"));
            }
            ety = elem_type(&var_ty);
            let total: usize = dims.iter().product();
            if total > 4096 {
                return unsupported(format!("{name}: 要素が多すぎる配列への定数でない添字での代入"));
            }
            let mut idx = Vec::new();
            for e in &d.index.indices {
                if e.comptime().r#type.signed {
                    return unsupported(format!("{name}: 符号付きの添字での配列への代入"));
                }
                idx.push(self.eval(sc, env, e, self_width(e).max(1))?);
            }
            for flat in 0..total {
                // 次元ごとの添字（先頭の次元が上位）
                let mut rem = flat;
                let mut ks = vec![0usize; dims.len()];
                for j in (0..dims.len()).rev() {
                    ks[j] = rem % dims[j];
                    rem /= dims[j];
                }
                let mut c = Net::One;
                for (j, k) in ks.iter().enumerate() {
                    let iv = &idx[j];
                    if iv.width() < 64 && (*k as u64) >> iv.width() != 0 {
                        c = Net::Zero;
                        break;
                    }
                    let e = self.eq(iv.clone(), Value::from_u64(*k as u64, iv.width()));
                    c = self.and1(c, e);
                }
                if c != Net::Zero {
                    elems.push((c, flat * ew, ew));
                }
            }
        }
        // 要素の中の場所の候補: (条件, 要素の中の先頭, 幅)
        let w = part.width();
        let mut places: Vec<(Net, usize)> = Vec::new();
        let ew = elems.first().map_or(slot.width, |e| e.2);
        if d.select.is_empty() {
            let off = match &d.comptime.part_select {
                Some(ps) => ps.part_select.iter().map(|p| p.pos).sum(),
                None => 0,
            };
            places.push((Net::One, off));
        } else if let Some((hi, lo)) = d.select.eval_value(&mut self.ctx.borrow_mut(), &ety, false) {
            if hi - lo + 1 != w {
                bail!("{name}: 代入の幅が合わない");
            }
            places.push((Net::One, lo));
        } else {
            let [index] = d.select.0.as_slice() else {
                return unsupported(format!("{name}: 添字が 2 つ以上ある、定数でないビット選択への代入"));
            };
            let step = match &d.select.1 {
                None | Some((air::VarSelectOp::Step, _)) => w,
                Some((air::VarSelectOp::PlusColon, _)) => 1,
                Some(_) => return unsupported(format!("{name}: 定数でないビット選択（-: と :）への代入")),
            };
            if index.comptime().r#type.signed {
                return unsupported(format!("{name}: 符号付きの添字によるビット選択への代入"));
            }
            let iw = self_width(index).max(1);
            let idx = self.eval(sc, env, index, iw)?;
            let n = ew.div_ceil(step);
            for p in 0..n {
                if iw < 64 && (p as u64) >> iw != 0 {
                    break;
                }
                let c = self.eq(idx.clone(), Value::from_u64(p as u64, iw));
                places.push((c, p * step));
            }
        }
        let mut cur = env.vals.get(&d.id).cloned().unwrap_or_else(|| slot.signal.clone());
        let mut mask = env.assigned.get(&d.id).cloned().unwrap_or_else(|| vec![false; slot.width]);
        for (ce, base, ewid) in &elems {
            for (cp, off) in &places {
                let c = self.and1(*ce, *cp);
                if c == Net::Zero {
                    continue;
                }
                for i in 0..w {
                    if off + i >= *ewid {
                        break;
                    }
                    let b = base + off + i;
                    cur.0[b] = self.mux(c, Value::from(cur.bit(b)), Value::from(part.bit(i))).bit(0);
                    mask[b] = true;
                }
            }
        }
        env.vals.insert(d.id, cur);
        env.assigned.insert(d.id, mask);
        Ok(())
    }

    /// 代入先のビット範囲 (下位, 幅)。メモリの要素への代入なら、要素の中の範囲。
    fn dst_range(&self, sc: &Scope, d: &AssignDestination) -> Result<(usize, usize)> {
        let slot = sc.slots.get(&d.id).ok_or_else(|| anyhow!("未知の変数 {}", d.id))?;
        let var_ty = &sc.m.variables[&d.id].r#type;
        let (base, ty, full) = if d.index.indices.is_empty() {
            if slot.mem.is_some() {
                return unsupported(format!("{}: 配列全体への代入", slot.name));
            }
            (0, var_ty.clone(), slot.width)
        } else {
            let Some((ew, dims)) = &slot.array else { bail!("{}: 配列でない変数に添字がある", slot.name) };
            if d.index.range.is_some() || d.index.indices.len() != dims.len() {
                return unsupported(format!("{}: 配列の範囲・一部の次元への代入", slot.name));
            }
            let base = if slot.mem.is_some() {
                0
            } else {
                let flat = const_index(&mut self.ctx.borrow_mut(), &d.index.indices, dims)
                    .ok_or_else(|| Unsupported(format!("{}: 定数でない添字での配列への代入（メモリとして扱えない配列）", slot.name)))?;
                flat * ew
            };
            (base, elem_type(var_ty), *ew)
        };
        if d.select.is_empty() {
            if let Some(ps) = &d.comptime.part_select {
                let off: usize = ps.part_select.iter().map(|p| p.pos).sum();
                let w = ps.part_select.last().and_then(|p| p.r#type.total_width()).ok_or_else(|| anyhow!("メンバの幅が不明"))?;
                return Ok((base + off, w));
            }
            return Ok((base, full));
        }
        let (hi, lo) = d
            .select
            .eval_value(&mut self.ctx.borrow_mut(), &ty, false)
            .ok_or_else(|| Unsupported(format!("{}: 定数でないビット選択への代入", slot.name)))?;
        Ok((base + lo, hi - lo + 1))
    }

    /// `{a, b} = v` の代入（先頭の代入先が上位ビット）。
    fn assign_dsts(&mut self, sc: &Scope, env: &mut Env, dsts: &[AssignDestination], v: &Value) -> Result<()> {
        let mut top = v.width();
        for d in dsts {
            if self.dst_dynamic(sc, d) {
                let w = self.dst_width(sc, d)?;
                if top < w {
                    bail!("代入の幅が合わない");
                }
                let part = v.slice(top - w, w);
                top -= w;
                self.assign_dynamic(sc, env, d, &part)?;
                continue;
            }
            let (lo, w) = self.dst_range(sc, d)?;
            if top < w {
                bail!("代入の幅が合わない");
            }
            let part = v.slice(top - w, w);
            top -= w;
            let slot = &sc.slots[&d.id];
            if let Some(key) = &slot.mem {
                if !env.nonblocking {
                    return unsupported(format!("{}: always_ff の外での配列（メモリ）への書き込み", slot.name));
                }
                let ew = slot.array.as_ref().unwrap().0;
                let idx = &d.index.indices[0];
                let addr = self.eval(sc, env, idx, self_width(idx))?;
                let en = Value((0..ew).map(|i| Net::from_bool(i >= lo && i < lo + w)).collect());
                let mut data = Value::undef(ew);
                for i in 0..w {
                    data.0[lo + i] = part.bit(i);
                }
                self.next_wid += 1;
                env.writes.push(PendingWrite { id: self.next_wid, mem: key.clone(), en, addr, data });
                continue;
            }
            if slot.buf.is_none() {
                bail!("{} は代入できない（定数）", slot.name);
            }
            let cur = env.vals.entry(d.id).or_insert_with(|| slot.signal.clone());
            let mask = env.assigned.entry(d.id).or_insert_with(|| vec![false; slot.width]);
            for i in 0..w {
                cur.0[lo + i] = part.bit(i);
                mask[lo + i] = true;
            }
        }
        Ok(())
    }

    // ---- 式 ----

    /// 条件式を 1 ビットにする（多ビットなら OR 縮約）。
    fn cond(&mut self, sc: &Scope, env: &Env, e: &Expression) -> Result<Net> {
        let w = self_width(e).max(1);
        let v = self.eval(sc, env, e, w)?;
        Ok(self.reduce_or(v))
    }

    fn eval(&mut self, sc: &Scope, env: &Env, e: &Expression, width: usize) -> Result<Value> {
        let signed = e.comptime().expr_context.signed;
        // 幅のない全ビットのリテラル（'0・'1・'x・'z。アナライザでは幅 0）は式の幅に広げる
        if let Expression::Term(f) = e
            && let Factor::Value(ct) = f.as_ref()
            && let Ok(v) = ct.get_value()
            && v.width() == 0
        {
            let w = width.max(1);
            return Ok(avalue_to_value(&v.expand(w, false), w).resize(width, false));
        }
        let cv = try_constant(&mut self.ctx.borrow_mut(), e);
        if let Some(v) = cv {
            return Ok(v.resize(width, signed && e.comptime().r#type.signed));
        }
        let raw = self.eval_raw(sc, env, e, width)?;
        Ok(raw.resize(width, signed))
    }

    fn eval_raw(&mut self, sc: &Scope, env: &Env, e: &Expression, width: usize) -> Result<Value> {
        let w = width.max(1);
        match e {
            Expression::Term(f) => self.factor(sc, env, f),
            Expression::Unary(op, x, _) => self.unary(sc, env, *op, x, w),
            Expression::Binary(x, Op::As, _, ct) => {
                let cw = ct.r#type.total_width().ok_or_else(|| anyhow!("キャストの幅が不明"))?;
                let ow = x.comptime().r#type.total_width().unwrap_or(cw);
                let v = self.eval(sc, env, x, cw.max(ow))?;
                Ok(v.resize(cw, x.comptime().r#type.signed))
            }
            Expression::Binary(x, op, y, ct) => self.binary(sc, env, x, *op, y, w, ct.expr_context.signed),
            Expression::Ternary(..) if let Some(f) = fix_arm_order(e) => self.eval(sc, env, &f, w),
            Expression::Ternary(c, a, b, _) => {
                let s = self.cond(sc, env, c)?;
                let t = self.eval(sc, env, a, w)?;
                let f = self.eval(sc, env, b, w)?;
                Ok(self.mux(s, f, t))
            }
            Expression::Concatenation(items, _) => {
                let mut out = Value::default();
                for (x, rep) in items.iter().rev() {
                    let xw = self_width(x);
                    let v = self.eval(sc, env, x, xw)?;
                    let n = match rep {
                        None => 1,
                        Some(r) => try_constant(&mut self.ctx.borrow_mut(), r).and_then(|v| v.as_const_u64()).ok_or_else(|| anyhow!("繰り返し数が定数でない"))?
                            as usize,
                    };
                    for _ in 0..n {
                        out = out.concat(&v);
                    }
                }
                Ok(out)
            }
            Expression::ArrayLiteral(..) => unsupported("配列リテラル"),
            // メンバーは宣言の順（解析器が並べ、省略したメンバーは default の式）で、先頭が上位。
            // 各メンバーの式はメンバーの幅を文脈にして評価する（SystemVerilog の代入パターンと同じ）
            Expression::StructConstructor(ty, members, _) => {
                let mut out = Value::default();
                for (name, x) in members.iter().rev() {
                    let mw = ty
                        .get_member_type(*name)
                        .and_then(|t| t.total_width())
                        .ok_or_else(|| anyhow!("構造体の構築式: メンバー {name} の幅が不明"))?;
                    let v = self.eval(sc, env, x, mw)?;
                    out = out.concat(&v.resize(mw, false));
                }
                Ok(out)
            }
        }
    }

    fn factor(&mut self, sc: &Scope, env: &Env, f: &Factor) -> Result<Value> {
        match f {
            Factor::Value(ct) => {
                let v = ct.get_value().map_err(|_| anyhow!("数値でない値"))?;
                let w = ct.r#type.total_width().unwrap_or(v.width());
                Ok(avalue_to_value(v, w))
            }
            Factor::ResetValue(kind, pol, _) => {
                let active_high = matches!(pol, air::ResetPolarity::High);
                let active = matches!(kind, air::ResetValueKind::Active);
                Ok(Value::from(Net::from_bool(active_high == active)))
            }
            Factor::Variable(id, index, select, ct) => {
                // 展開中の for の変数は定数
                let lv = self.ctx.borrow().variables.get(id).filter(|_| index.indices.is_empty()).map(|v| {
                    let w = v.r#type.total_width().unwrap_or(32);
                    avalue_to_value(&v.value[0], w)
                });
                if let Some(base) = lv {
                    if select.is_empty() {
                        return Ok(base);
                    }
                    let sel = select.eval_value(&mut self.ctx.borrow_mut(), &sc.m.variables[id].r#type, false);
                    let Some((hi, lo)) = sel else { return unsupported("for の変数の定数でないビット選択") };
                    return Ok(base.slice(lo, hi - lo + 1));
                }
                let slot = sc.slots.get(id).ok_or_else(|| anyhow!("未知の変数 {id}"))?;
                let name = slot.name.clone();
                let var_ty = &sc.m.variables[id].r#type;
                let (base, ty) = if index.indices.is_empty() {
                    if slot.mem.is_some() {
                        return unsupported(format!("{name}: 配列（メモリ）全体の参照"));
                    }
                    let base = if env.nonblocking && !is_block_let(sc, *id) {
                        slot.signal.clone()
                    } else {
                        env.vals.get(id).unwrap_or(&slot.signal).clone()
                    };
                    (base, var_ty.clone())
                } else {
                    (self.array_elem(sc, env, *id, index)?, elem_type(var_ty))
                };
                if select.is_empty() {
                    if let Some(ps) = &ct.part_select {
                        let off: usize = ps.part_select.iter().map(|p| p.pos).sum();
                        let w = ps.part_select.last().and_then(|p| p.r#type.total_width()).ok_or_else(|| anyhow!("メンバの幅が不明"))?;
                        return Ok(base.slice(off, w));
                    }
                    return Ok(base);
                }
                let sel = select.eval_value(&mut self.ctx.borrow_mut(), &ty, false);
                let Some((hi, lo)) = sel else {
                    return self.dynamic_select(sc, env, &name, base, select, ct);
                };
                if hi >= base.width() {
                    bail!("{name}: ビット選択 [{hi}:{lo}] が範囲外");
                }
                Ok(base.slice(lo, hi - lo + 1))
            }
            Factor::HierVariable(_) => unsupported("階層参照"),
            Factor::SystemFunctionCall(x) => match &x.kind {
                // 符号の有無は外側の式の型（comptime）が持つので、値は引数をそのまま自分の幅で
                air::SystemFunctionKind::Signed(a) | air::SystemFunctionKind::Unsigned(a) => {
                    let w = self_width(&a.0).max(1);
                    self.eval(sc, env, &a.0, w)
                }
                air::SystemFunctionKind::Onehot(a) => {
                    // ちょうど 1 ビットだけ 1: (x != 0) && (x & (x - 1)) == 0
                    let w = self_width(&a.0).max(1);
                    let v = self.eval(sc, env, &a.0, w)?;
                    let nz = self.reduce_or(v.clone());
                    let one = Value::from_u64(1, w);
                    let m1 = self.d.add_value(CellKind::Sub(v.clone(), one));
                    let and: Value = Value(v.iter().zip(m1.iter()).map(|(a, b)| self.and1(*a, *b)).collect());
                    let any = self.reduce_or(and);
                    let none = self.not1(any);
                    Ok(Value::from(self.and1(nz, none)))
                }
                k => unsupported(format!("システム関数 {}（定数でないもの）", match k {
                    air::SystemFunctionKind::Bits(_) => "$bits",
                    air::SystemFunctionKind::Size(..) => "$size",
                    air::SystemFunctionKind::Clog2(_) => "$clog2",
                    air::SystemFunctionKind::Readmemh(..) => "$readmemh",
                    air::SystemFunctionKind::Display(_) => "$display",
                    air::SystemFunctionKind::Write(_) => "$write",
                    air::SystemFunctionKind::Assert { .. } => "$assert",
                    air::SystemFunctionKind::Finish => "$finish",
                    _ => "?",
                })),
            },
            Factor::FunctionCall(x) => {
                let mut e = env.clone();
                self.call(sc, &mut e, x)?.ok_or_else(|| anyhow!("戻り値のない関数を式で使っている"))
            }
            Factor::Anonymous(_) => unsupported("無名の値"),
            Factor::Unknown(_) => unsupported("不明な値"),
        }
    }

    /// 配列の要素（`a[i]`）の値。メモリなら読み出しポートを作る。
    fn array_elem(&mut self, sc: &Scope, env: &Env, id: VarId, index: &air::VarIndex) -> Result<Value> {
        let slot = &sc.slots[&id];
        let name = slot.name.clone();
        let Some((ew, dims)) = slot.array.clone() else { bail!("{name}: 配列でない変数に添字がある") };
        if index.range.is_some() || index.indices.len() != dims.len() {
            return unsupported(format!("{name}: 配列の範囲・一部の次元の参照"));
        }
        if let Some(key) = slot.mem.clone() {
            let idx = &index.indices[0];
            let addr = self.eval(sc, env, idx, self_width(idx))?;
            return Ok(self.mem_read(&key, addr));
        }
        let flat_val = if env.nonblocking && !is_block_let(sc, id) {
            slot.signal.clone()
        } else {
            env.vals.get(&id).unwrap_or(&slot.signal).clone()
        };
        let flat = const_index(&mut self.ctx.borrow_mut(), &index.indices, &dims);
        if let Some(flat) = flat {
            if (flat + 1) * ew > flat_val.width() {
                bail!("{name}: 添字が範囲外");
            }
            return Ok(flat_val.slice(flat * ew, ew));
        }
        if dims.len() != 1 {
            // 多次元: 先頭の次元から順に、部分配列を選ぶマルチプレクサ。範囲外は 0
            let mut cur = flat_val;
            for (j, e) in index.indices.iter().enumerate() {
                if e.comptime().r#type.signed {
                    return unsupported(format!("{name}: 符号付きの添字"));
                }
                let sub: usize = dims[j + 1..].iter().product::<usize>() * ew;
                let addr = self.eval(sc, env, e, self_width(e).max(1))?;
                let zero = Value::zero(sub);
                let mut level: Vec<Value> = (0..dims[j]).map(|i| cur.slice(i * sub, sub)).collect();
                for k in 0..addr.width() {
                    let mut next = Vec::new();
                    for p in level.chunks(2) {
                        let t = p.get(1).cloned().unwrap_or_else(|| zero.clone());
                        next.push(self.mux(addr.bit(k), p[0].clone(), t));
                    }
                    level = next;
                }
                cur = level.into_iter().next().unwrap_or(zero);
            }
            return Ok(cur);
        }
        let idx = &index.indices[0];
        let addr = self.eval(sc, env, idx, self_width(idx))?;
        if matches!(slot.kind, VarKind::Param | VarKind::Const) && flat_val.is_const() {
            // 定数の配列: 初期値付きで書き込みのないメモリ（ROM）にする。LUT にするか BSRAM にするかは合成で決める
            let key = slot.name.clone();
            if !self.mems.contains_key(&key) {
                let init = flat_val.iter().map(|n| *n == Net::One).collect();
                self.mems.insert(
                    key.clone(),
                    MemBuild { owner: sc.prefix.clone(), width: ew, depth: dims[0], init: Some(init), writes: vec![], reads: vec![] },
                );
            }
            return Ok(self.mem_read(&key, addr));
        }
        // 変数の配列（レジスタの集まり）: 要素を選ぶマルチプレクサ。範囲外は 0
        let zero = Value::zero(ew);
        let mut level: Vec<Value> = (0..dims[0]).map(|i| flat_val.slice(i * ew, ew)).collect();
        for k in 0..addr.width() {
            let mut next = Vec::new();
            for p in level.chunks(2) {
                let t = p.get(1).cloned().unwrap_or_else(|| zero.clone());
                next.push(self.mux(addr.bit(k), p[0].clone(), t));
            }
            level = next;
        }
        Ok(level.into_iter().next().unwrap_or(zero))
    }

    /// メモリの非同期読み出しポートを作り、読んだ値（仮配線）を返す。
    fn mem_read(&mut self, key: &str, addr: Value) -> Value {
        let w = self.mems[key].width;
        let buf = self.d.add(CellKind::Buf(Value::undef(w)));
        let r = MemRead { clk: None, posedge: true, en: Net::One, addr, transparent: false, reset: None };
        self.mems.get_mut(key).unwrap().reads.push((r, buf));
        self.d.output(buf)
    }

    /// 添字が定数でないビット選択（`a[i]`、`a[i+:W]`、`a[i step W]`）。範囲外は 0。
    fn dynamic_select(
        &mut self,
        sc: &Scope,
        env: &Env,
        name: &str,
        base: Value,
        select: &air::VarSelect,
        ct: &air::Comptime,
    ) -> Result<Value> {
        let w = ct.r#type.total_width().ok_or_else(|| anyhow!("{name}: ビット選択の幅が不明"))?;
        let [index] = select.0.as_slice() else {
            return unsupported(format!("{name}: 添字が 2 つ以上ある、定数でないビット選択"));
        };
        // 添字 1 あたりのビット数
        let step = match &select.1 {
            None | Some((air::VarSelectOp::Step, _)) => w,
            Some((air::VarSelectOp::PlusColon, _)) => 1,
            Some(_) => return unsupported(format!("{name}: 定数でないビット選択（-: と :）")),
        };
        if index.comptime().r#type.signed {
            return unsupported(format!("{name}: 符号付きの添字によるビット選択"));
        }
        let iw = self_width(index).max(1);
        let idx = self.eval(sc, env, index, iw)?;
        let elem = |i: usize| Value((0..w).map(|b| if i * step + b < base.width() { base.bit(i * step + b) } else { Net::Zero }).collect());
        let n = base.width().div_ceil(step);
        // 添字の下位ビットから 2 つずつ選ぶ
        let mut level: Vec<Value> = (0..n).map(elem).collect();
        let zero = Value(vec![Net::Zero; w]);
        for k in 0..iw {
            let s = idx.bit(k);
            let mut next = Vec::new();
            for p in level.chunks(2) {
                let t = p.get(1).cloned().unwrap_or_else(|| zero.clone());
                next.push(self.mux(s, p[0].clone(), t));
            }
            level = next;
        }
        Ok(level.into_iter().next().unwrap_or(zero))
    }

    /// 量が定数でないシフト（バレルシフタ）。
    fn barrel(&mut self, op: Op, a: Value, n: &Value, signed: bool) -> Value {
        let w = a.width();
        let fill = if op == Op::ArithShiftR && signed { a.bit(w - 1) } else { Net::Zero };
        let left = matches!(op, Op::LogicShiftL | Op::ArithShiftL);
        let mut v = a;
        for k in 0..n.width() {
            let sh = 1usize.checked_shl(k as u32).unwrap_or(usize::MAX);
            let t = Value(
                (0..w)
                    .map(|i| {
                        if left {
                            if i >= sh { v.bit(i - sh) } else { Net::Zero }
                        } else if i.checked_add(sh).is_some_and(|j| j < w) {
                            v.bit(i + sh)
                        } else {
                            fill
                        }
                    })
                    .collect(),
            );
            v = self.mux(n.bit(k), v, t);
        }
        v
    }

    fn unary(&mut self, sc: &Scope, env: &Env, op: Op, x: &Expression, w: usize) -> Result<Value> {
        let sw = x.comptime().expr_context.width.max(1);
        Ok(match op {
            Op::BitNot => {
                let v = self.eval(sc, env, x, w)?;
                self.d.add_value(CellKind::Not(v))
            }
            Op::LogicNot => {
                let v = self.eval(sc, env, x, sw)?;
                let o = self.reduce_or(v);
                Value::from(self.not1(o))
            }
            Op::BitAnd | Op::BitNand => {
                let v = self.eval(sc, env, x, sw)?;
                let r = self.d.add_value(CellKind::ReduceAnd(v)).bit(0);
                Value::from(if op == Op::BitNand { self.not1(r) } else { r })
            }
            Op::BitOr | Op::BitNor => {
                let v = self.eval(sc, env, x, sw)?;
                let r = self.reduce_or(v);
                Value::from(if op == Op::BitNor { self.not1(r) } else { r })
            }
            Op::BitXor | Op::BitXnor => {
                let v = self.eval(sc, env, x, sw)?;
                let r = self.d.add_value(CellKind::ReduceXor(v)).bit(0);
                Value::from(if op == Op::BitXnor { self.not1(r) } else { r })
            }
            Op::Add => self.eval(sc, env, x, w)?,
            Op::Sub => {
                let v = self.eval(sc, env, x, w)?;
                self.d.add_value(CellKind::Sub(Value::zero(w), v))
            }
            _ => return unsupported(format!("単項演算子 {op:?}")),
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn binary(&mut self, sc: &Scope, env: &Env, x: &Expression, op: Op, y: &Expression, w: usize, signed: bool) -> Result<Value> {
        let cmp_w = self_width(x).max(self_width(y)).max(1);
        Ok(match op {
            Op::BitAnd | Op::BitOr | Op::BitXor | Op::BitXnor => {
                let a = self.eval(sc, env, x, w)?;
                let b = self.eval(sc, env, y, w)?;
                match op {
                    Op::BitAnd => self.d.add_value(CellKind::And(a, b)),
                    Op::BitOr => self.d.add_value(CellKind::Or(a, b)),
                    Op::BitXor => self.d.add_value(CellKind::Xor(a, b)),
                    _ => {
                        let t = self.d.add_value(CellKind::Xor(a, b));
                        self.d.add_value(CellKind::Not(t))
                    }
                }
            }
            Op::LogicAnd | Op::LogicOr => {
                let a = self.cond(sc, env, x)?;
                let b = self.cond(sc, env, y)?;
                Value::from(if op == Op::LogicAnd { self.and1(a, b) } else { self.or1(a, b) })
            }
            Op::Add | Op::Sub | Op::Mul => {
                let a = self.eval(sc, env, x, w)?;
                let b = self.eval(sc, env, y, w)?;
                if op == Op::Add {
                    self.d.add_value(CellKind::Add(a, b))
                } else if op == Op::Mul {
                    self.mul(a, b)
                } else {
                    self.d.add_value(CellKind::Sub(a, b))
                }
            }
            Op::Div | Op::Rem => {
                let a = self.eval(sc, env, x, w)?;
                let b = self.eval(sc, env, y, w)?;
                let (q, r) = self.divmod(a, b, signed);
                if op == Op::Div { q } else { r }
            }
            Op::Eq | Op::Ne => {
                let a = self.eval(sc, env, x, cmp_w)?;
                let b = self.eval(sc, env, y, cmp_w)?;
                let e = self.eq(a, b);
                Value::from(if op == Op::Ne { self.not1(e) } else { e })
            }
            Op::EqWildcard | Op::NeWildcard => {
                // `a ==? b`: b の x・z のビットは比べない（b は定数のときだけ。定数でなければ == と同じ）
                let a = self.eval(sc, env, x, cmp_w)?;
                let b = self.eval(sc, env, y, cmp_w)?;
                let keep: Vec<usize> = (0..cmp_w).filter(|i| b.bit(*i) != Net::Undef).collect();
                let a = Value(keep.iter().map(|i| a.bit(*i)).collect());
                let b = Value(keep.iter().map(|i| b.bit(*i)).collect());
                let e = if keep.is_empty() { Net::One } else { self.eq(a, b) };
                Value::from(if op == Op::NeWildcard { self.not1(e) } else { e })
            }
            Op::Less | Op::LessEq | Op::Greater | Op::GreaterEq => {
                let s = x.comptime().expr_context.signed && y.comptime().expr_context.signed;
                let a = self.eval(sc, env, x, cmp_w)?;
                let b = self.eval(sc, env, y, cmp_w)?;
                Value::from(match op {
                    Op::Less => self.lt(a, b, s),
                    Op::Greater => self.lt(b, a, s),
                    Op::LessEq => {
                        let g = self.lt(b, a, s);
                        self.not1(g)
                    }
                    _ => {
                        let l = self.lt(a, b, s);
                        self.not1(l)
                    }
                })
            }
            Op::LogicShiftL | Op::LogicShiftR | Op::ArithShiftL | Op::ArithShiftR => {
                let a = self.eval(sc, env, x, w)?;
                let cn = try_constant(&mut self.ctx.borrow_mut(), y);
                let Some(n) = cn.and_then(|v| v.as_const_u64()) else {
                    let nw = self_width(y).max(1);
                    let n = self.eval(sc, env, y, nw)?;
                    return Ok(self.barrel(op, a, &n, signed));
                };
                let n = n as usize;
                let mut out = vec![Net::Zero; w];
                for (i, o) in out.iter_mut().enumerate() {
                    *o = match op {
                        Op::LogicShiftL | Op::ArithShiftL => {
                            if i >= n { a.bit(i - n) } else { Net::Zero }
                        }
                        Op::LogicShiftR => {
                            if i + n < w { a.bit(i + n) } else { Net::Zero }
                        }
                        _ => {
                            if i + n < w {
                                a.bit(i + n)
                            } else if signed {
                                a.bit(w - 1)
                            } else {
                                Net::Zero
                            }
                        }
                    };
                }
                Value(out)
            }
            _ => return unsupported(format!("二項演算子 {op:?}")),
        })
    }

    // ---- セルを作る小道具（定数のときはその場で畳む） ----

    /// 同じメモリへの続いた書き込みで番地が同じ信号のものを 1 つにまとめる（後の書き込みが優先: 許可はビットごとの OR、
    /// データは後の許可で選ぶ）。語の一部ずつを別の if で書く設計でも書き込みポートが 1 個になり、BSRAM にできる。
    fn merge_same_addr_writes(&mut self, writes: Vec<PendingWrite>) -> Vec<PendingWrite> {
        let mut out: Vec<PendingWrite> = Vec::new();
        for w in writes {
            // 同じメモリへの直前の書き込み（間に別のメモリへの書き込みがあってもよい）
            let prev = out.iter().rposition(|x| x.mem == w.mem);
            match prev {
                Some(i) if out[i].addr == w.addr => {
                    let p = out[i].clone();
                    let mut en_cache: HashMap<(Net, Net), Net> = HashMap::new();
                    let mut en = Vec::with_capacity(w.en.width());
                    let mut data = Vec::with_capacity(w.en.width());
                    for b in 0..w.en.width() {
                        let (e1, e2) = (p.en.bit(b), w.en.bit(b));
                        let e = match en_cache.get(&(e1, e2)) {
                            Some(n) => *n,
                            None => {
                                let n = self.or1(e1, e2);
                                en_cache.insert((e1, e2), n);
                                n
                            }
                        };
                        en.push(e);
                        data.push(self.mux(e2, Value::from(p.data.bit(b)), Value::from(w.data.bit(b))).bit(0));
                    }
                    self.next_wid += 1;
                    out[i] = PendingWrite { id: self.next_wid, mem: w.mem, en: Value(en), addr: w.addr, data: Value(data) };
                }
                _ => out.push(w),
            }
        }
        out
    }

    /// 除算と剰余（SV と同じく 0 の方向に切り捨て、剰余の符号は被除数と同じ）。0 で割ったときの値は決めない（SV では x）。
    /// 符号なしで 2 のべき乗の定数で割るならシフトとマスク。ほかは引き戻し法の割り算器（ビットごとに 1 段。
    /// 段の幅は部分剰余が取りうる幅だけ）。符号付きは絶対値で割って符号を直す。
    fn divmod(&mut self, a: Value, b: Value, signed: bool) -> (Value, Value) {
        let w = a.width();
        if !signed && let Some(c) = b.as_const_u64() && c != 0 && c.is_power_of_two() {
            let k = c.trailing_zeros() as usize;
            let q = Value((0..w).map(|i| if i + k < w { a.bit(i + k) } else { Net::Zero }).collect());
            let r = Value((0..w).map(|i| if i < k { a.bit(i) } else { Net::Zero }).collect());
            return (q, r);
        }
        if signed {
            let (sa, sb) = (a.bit(w - 1), b.bit(w - 1));
            let na = self.d.add_value(CellKind::Sub(Value::zero(w), a.clone()));
            let nb = self.d.add_value(CellKind::Sub(Value::zero(w), b.clone()));
            let ua = self.mux(sa, a, na);
            let ub = self.mux(sb, b, nb);
            let (q, r) = self.divmod(ua, ub, false);
            let sq = self.d.add_value(CellKind::Xor(Value::from(sa), Value::from(sb))).bit(0);
            let nq = self.d.add_value(CellKind::Sub(Value::zero(w), q.clone()));
            let nr = self.d.add_value(CellKind::Sub(Value::zero(w), r.clone()));
            return (self.mux(sq, q, nq), self.mux(sa, r, nr));
        }
        // 引き戻し法: 上のビットから。部分剰余 r（< b）に a のビットを足した t は、i ビット目の段で w - i ビットに収まる
        let mut r: Vec<Net> = Vec::new();
        let mut q = vec![Net::Zero; w];
        for i in (0..w).rev() {
            let n = w - i;
            let mut t = vec![a.bit(i)];
            t.extend(r.iter().copied());
            t.truncate(n);
            while t.len() < n {
                t.push(Net::Zero);
            }
            let t = Value(t);
            let bl = Value((0..n).map(|k| b.bit(k)).collect());
            // t >= b: b の n ビットより上が 0 で、t >= b の下位
            let hi_zero = if n < w {
                let hi = Value((n..w).map(|k| b.bit(k)).collect());
                let any = self.reduce_or(hi);
                self.not1(any)
            } else {
                Net::One
            };
            // t - b を 1 ビット広く計算し、最上位（借り）が 0 なら t >= b（比較器を別に作らない）
            let tx = Value(t.iter().copied().chain([Net::Zero]).collect());
            let bx = Value(bl.iter().copied().chain([Net::Zero]).collect());
            let dx = self.d.add_value(CellKind::Sub(tx, bx));
            let ge_lo = self.not1(dx.bit(n));
            let ge = self.and1(hi_zero, ge_lo);
            let diff = dx.slice(0, n);
            let nr = self.mux(ge, t, diff);
            q[i] = ge;
            r = nr.0;
        }
        while r.len() < w {
            r.push(Net::Zero);
        }
        (Value(q), Value(r))
    }

    fn mux(&mut self, sel: Net, f: Value, t: Value) -> Value {
        if f == t {
            return f;
        }
        match sel.as_const() {
            Some(true) => t,
            Some(false) => f,
            None => {
                // 両側で同じビットは選ばずにそのまま通す。always_comb の中で配列の要素を for で順に書くと、まだ書いていない
                // ビットは変数自身（仮配線）のままなので、幅全体の Mux にするとセルの単位では自分自身を通るループに見える
                let diff: Vec<usize> = (0..f.width()).filter(|&i| f.bit(i) != t.bit(i)).collect();
                if diff.len() == f.width() {
                    return self.d.add_value(CellKind::Mux { sel, f, t });
                }
                let m = self.d.add_value(CellKind::Mux {
                    sel,
                    f: Value(diff.iter().map(|&i| f.bit(i)).collect()),
                    t: Value(diff.iter().map(|&i| t.bit(i)).collect()),
                });
                let mut out = f;
                for (k, &i) in diff.iter().enumerate() {
                    out.0[i] = m.bit(k);
                }
                out
            }
        }
    }

    fn reduce_or(&mut self, v: Value) -> Net {
        if v.width() == 1 {
            return v.bit(0);
        }
        if v.iter().any(|n| *n == Net::One) {
            return Net::One;
        }
        if v.iter().all(|n| *n == Net::Zero) {
            return Net::Zero;
        }
        self.d.add_value(CellKind::ReduceOr(v)).bit(0)
    }

    fn not1(&mut self, a: Net) -> Net {
        match a {
            Net::Zero => Net::One,
            Net::One => Net::Zero,
            _ => self.d.add_value(CellKind::Not(Value::from(a))).bit(0),
        }
    }

    /// 積（下位 `a.width()` ビット）。両方が定数ならその場で計算する。
    fn mul(&mut self, a: Value, b: Value) -> Value {
        let w = a.width();
        if w <= 64
            && let (Some(x), Some(y)) = (a.as_const_u64(), b.as_const_u64())
        {
            return Value::from_u64(x.wrapping_mul(y), w);
        }
        self.d.add_value(CellKind::Mul(a, b))
    }

    fn and1(&mut self, a: Net, b: Net) -> Net {
        match (a, b) {
            (Net::Zero, _) | (_, Net::Zero) => Net::Zero,
            (Net::One, x) | (x, Net::One) => x,
            _ => self.d.add_value(CellKind::And(a.into(), b.into())).bit(0),
        }
    }

    fn or1(&mut self, a: Net, b: Net) -> Net {
        match (a, b) {
            (Net::One, _) | (_, Net::One) => Net::One,
            (Net::Zero, x) | (x, Net::Zero) => x,
            _ => self.d.add_value(CellKind::Or(a.into(), b.into())).bit(0),
        }
    }

    fn eq(&mut self, a: Value, b: Value) -> Net {
        if let (Some(x), Some(y)) = (a.as_const_u64(), b.as_const_u64()) {
            return Net::from_bool(x == y);
        }
        self.d.add_value(CellKind::Eq(a, b)).bit(0)
    }

    fn lt(&mut self, a: Value, b: Value, signed: bool) -> Net {
        self.d.add_value(CellKind::Lt { a, b, signed }).bit(0)
    }
}

// ---- 補助関数 ----

/// 配列の要素の型（配列の次元を外したもの）。
fn elem_type(t: &air::Type) -> air::Type {
    let mut t = t.clone();
    t.array = Default::default();
    t
}

/// すべて定数の添字なら、平坦にした要素の番号（先頭の次元が上位）。
fn const_index(ctx: &mut veryl_analyzer::Context, indices: &[Expression], dims: &[usize]) -> Option<usize> {
    let mut flat = 0usize;
    for (e, n) in indices.iter().zip(dims) {
        let i = try_constant(ctx, e)?.as_const_u64()? as usize;
        if i >= *n {
            return None;
        }
        flat = flat * n + i;
    }
    Some(flat)
}

/// メモリとして扱えない（always_comb・インスタンスの出力・if_reset の中で代入される）変数。
fn non_memory_vars(m: &Module) -> HashSet<VarId> {
    /// regs: comb・if_reset の中で書く変数（レジスタ・配線）。ff: always_ff の本体で書く配列の (定数の添字で書く, 定数でない添字で書く)。
    /// for の変数は ctx に入れて定数とみなす（展開すると定数になる）。
    struct W<'a> {
        m: &'a Module,
        ctx: veryl_analyzer::Context,
        regs: HashSet<VarId>,
        const_w: HashSet<VarId>,
        dyn_w: HashSet<VarId>,
    }
    impl W<'_> {
        fn walk(&mut self, stmts: &[Statement], ff_body: bool) {
            for s in stmts {
                match s {
                    Statement::Assign(a) => {
                        for d in &a.dst {
                            if !ff_body {
                                self.regs.insert(d.id);
                            } else if d.index.indices.is_empty() {
                                // 配列全体への代入（`a_q = a;`）: レジスタにする
                                if self.m.variables.get(&d.id).is_some_and(|v| !v.r#type.array.is_empty()) {
                                    self.const_w.insert(d.id);
                                }
                            } else {
                                if d.index.indices.iter().all(|e| try_constant(&mut self.ctx, e).is_some()) {
                                    self.const_w.insert(d.id);
                                } else {
                                    self.dyn_w.insert(d.id);
                                }
                            }
                        }
                    }
                    Statement::If(x) => {
                        self.walk(&x.true_side, ff_body);
                        self.walk(&x.false_side, ff_body);
                    }
                    Statement::IfReset(x) => {
                        self.walk(&x.true_side, false);
                        self.walk(&x.false_side, ff_body);
                    }
                    Statement::Case(x) => {
                        for a in &x.arms {
                            self.walk(&a.body, ff_body);
                        }
                        self.walk(&x.default, ff_body);
                    }
                    Statement::For(x) => {
                        let Some(mut v) = self.m.variables.get(&x.var_id).cloned() else { continue };
                        let w = x.var_type.total_width().unwrap_or(32);
                        v.value = vec![AValue::U64(veryl_analyzer::value::ValueU64::new(0, w, x.var_type.signed))];
                        let saved = self.ctx.variables.insert(x.var_id, v);
                        self.walk(&x.body, ff_body);
                        match saved {
                            Some(v) => self.ctx.variables.insert(x.var_id, v),
                            None => self.ctx.variables.remove(&x.var_id),
                        };
                    }
                    _ => {}
                }
            }
        }
    }
    let mut w = W { m, ctx: Default::default(), regs: HashSet::new(), const_w: HashSet::new(), dyn_w: HashSet::new() };
    for d in &m.declarations {
        match d {
            Declaration::Comb(c) => w.walk(&c.statements, false),
            Declaration::Ff(ff) => w.walk(&ff.statements, true),
            Declaration::Inst(i) => {
                for o in &i.outputs {
                    w.regs.extend(o.dst.iter().map(|d| d.id));
                }
            }
            _ => {}
        }
    }
    // always_ff の本体で定数の添字（for の変数を含む）でだけ書く配列もレジスタにする（シフトレジスタなど）
    let mut out = w.regs;
    out.extend(w.const_w.difference(&w.dyn_w));
    out
}

/// プリミティブのラッパー（本体が `$sv::` のインスタンス 1 個だけのモジュール）なら、プリミティブの名前。
fn prim_name(m: &Module) -> Option<String> {
    let mut found = None;
    for d in &m.declarations {
        match d {
            Declaration::Inst(i) => match i.component.as_ref() {
                Component::SystemVerilog(x) if found.is_none() => found = Some(x.name.to_string()),
                _ => return None,
            },
            Declaration::Null => {}
            _ => return None,
        }
    }
    found
}

/// 文字列のパラメータ（上位バイトが先頭の文字）を文字列にする。
/// `$readmemh` の中身: (番地, ビット列（下位から）)。`@番地` と `//` のコメントに対応する。
fn parse_hex_words(text: &str) -> Result<Vec<(usize, Vec<bool>)>> {
    let mut out = Vec::new();
    let mut addr = 0usize;
    for line in text.lines() {
        let line = line.split("//").next().unwrap_or("");
        for tok in line.split_whitespace() {
            if let Some(a) = tok.strip_prefix('@') {
                addr = usize::from_str_radix(a, 16).map_err(|_| anyhow!("$readmemh: 番地 {tok}"))?;
                continue;
            }
            let mut bits = Vec::new();
            for ch in tok.chars().rev().filter(|c| *c != '_') {
                let v = ch.to_digit(16).ok_or_else(|| anyhow!("$readmemh: 16 進でない {tok}"))?;
                for k in 0..4 {
                    bits.push((v >> k) & 1 == 1);
                }
            }
            out.push((addr, bits));
            addr += 1;
        }
    }
    Ok(out)
}

fn avalue_to_string(v: &AValue) -> String {
    let w = v.width();
    let p = v.payload();
    let bytes: Vec<u8> = (0..w / 8)
        .rev()
        .map(|k| (0..8).fold(0u8, |acc, b| acc | ((p.bit((k * 8 + b) as u64) as u8) << b)))
        .filter(|&c| c != 0)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

/// 変数の名前。Veryl の予約語の識別子（`r#clock`）は、SystemVerilog の名前（`clock`）にする
/// （プリミティブ・sv_sources のモジュールのポートとパラメータの名前に使う）。
fn path_str(p: &air::VarPath) -> String {
    p.0.iter().map(|s| {
        let s = s.to_string();
        match s.strip_prefix("r#") {
            Some(x) => x.to_string(),
            None => s,
        }
    }).collect::<Vec<_>>().join(".")
}

fn var_width(v: &air::Variable) -> Option<usize> {
    let w = v.r#type.total_width()?;
    let a = v.r#type.total_array().unwrap_or(1);
    Some(w * a.max(1))
}

/// 式の型の幅（自己決定の幅）。
fn self_width(e: &Expression) -> usize {
    e.comptime().r#type.total_width().unwrap_or(e.comptime().expr_context.width).max(1)
}

/// 定数の式なら値を返す（veryl-synthesizer の try_constant と同じ方法）。
fn try_constant(ctx: &mut veryl_analyzer::Context, e: &Expression) -> Option<Value> {
    if let Expression::Term(f) = e
        && let Factor::Value(ct) = f.as_ref()
    {
        let v = ct.get_value().ok()?;
        let w = ct.r#type.total_width().unwrap_or(v.width());
        return Some(avalue_to_value(v, w));
    }
    // 展開中の for の変数（ctx に値がある）を含む式は、解析器から見ると実行時に決まる式
    if e.comptime().runtime_dependent && ctx.variables.is_empty() {
        return None;
    }
    let v = e.eval_value(ctx)?;
    if v.is_xz() {
        return None;
    }
    let w = e.comptime().r#type.total_width().unwrap_or(v.width());
    Some(avalue_to_value(&v, w))
}

/// `switch`・`case` の式の腕の順を直した条件演算子の連なりを返す（直す必要がなければ None）。
///
/// veryl-analyzer 0.22.1 は `switch { c1: e1, c2: e2, c3: e3, default: d }` を
/// `c1 ? e1 : (c3 ? e3 : (c2 ? e2 : d))` にする（2 つ目からの腕を、いつも 1 つ目の腕のすぐ後ろに差し込むので、
/// 2 つ目より後ろの腕の順が逆になる）。`switch` では先の腕が勝つので、条件が同時に成り立つと違う値になる
/// （Veryl が出す SV は正しい順）。こうしてできた連なりの条件演算子はどれも元の式と同じトークンの範囲を持つので、
/// それで見分けて、腕を [1 つ目, 2 つ目, …] の順に並べ直す。並べ直したあとの内側の条件演算子には腕の条件の
/// トークンの範囲を付けて、もう一度直されないようにする。
fn fix_arm_order(e: &Expression) -> Option<Expression> {
    let Expression::Ternary(c1, e1, rest, ct) = e else { return None };
    let same = |t: &air::Comptime| t.token.beg.id == ct.token.beg.id && t.token.end.id == ct.token.end.id;
    let mut arms = vec![(c1.as_ref(), e1.as_ref())];
    let mut cur = rest.as_ref();
    while let Expression::Ternary(c, x, z, t) = cur
        && same(t)
    {
        arms.push((c.as_ref(), x.as_ref()));
        cur = z.as_ref();
    }
    if arms.len() < 3 {
        return None;
    }
    arms[1..].reverse();
    let mut out = cur.clone();
    for (i, (c, x)) in arms.iter().enumerate().rev() {
        let mut t = ct.clone();
        if i > 0 {
            t.token = c.comptime().token;
        }
        out = Expression::Ternary(Box::new((*c).clone()), Box::new((*x).clone()), Box::new(out), t);
    }
    Some(out)
}

/// 式が z のビットを持つリテラルを含むか。
fn has_z(e: &Expression) -> bool {
    match e {
        Expression::Term(f) => match f.as_ref() {
            Factor::Value(ct) => ct.get_value().is_ok_and(|v| {
                let (p, m) = (v.payload(), v.mask_xz());
                let w = if v.width() == 0 { 1 } else { v.width() };
                (0..w as u64).any(|i| m.bit(i) && p.bit(i))
            }),
            _ => false,
        },
        Expression::Unary(_, x, _) => has_z(x),
        Expression::Binary(x, _, y, _) => has_z(x) || has_z(y),
        Expression::Ternary(c, a, b, _) => has_z(c) || has_z(a) || has_z(b),
        Expression::Concatenation(items, _) => items.iter().any(|(x, r)| has_z(x) || r.as_ref().is_some_and(has_z)),
        _ => false,
    }
}

fn avalue_to_value(v: &AValue, width: usize) -> Value {
    let payload = v.payload();
    let mask = v.mask_xz();
    let vw = v.width();
    Value(
        (0..width)
            .map(|i| {
                let i64_ = i as u64;
                if i < vw && mask.bit(i64_) {
                    Net::Undef
                } else if i < vw {
                    Net::from_bool(payload.bit(i64_))
                } else if v.signed() && vw > 0 && payload.bit((vw - 1) as u64) {
                    // 符号拡張
                    Net::One
                } else {
                    Net::Zero
                }
            })
            .collect(),
    )
}
