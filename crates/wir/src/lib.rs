//! 語レベルのネットリスト中間表現（WIR）。
//!
//! 設計方針:
//! - 値はネット（1 ビットの信号）の並び。切り出し・連結はセルを作らずに表現する。
//! - 各ネットはちょうど 1 つのセル出力か定数。
//! - 語レベルのセル・ビットレベルのセル（LUT）・ターゲットセル（Gowin のプリミティブ）を 1 つの IR に同居させる。
//! - セルは添字（[`CellId`]）で参照するアリーナ形式。

pub mod fasthash;
pub mod check;
pub mod clean;
pub mod yosys_json;

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// セルの添字。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CellId(pub u32);

impl CellId {
    pub fn index(self) -> usize {
        self.0 as usize
    }
}

/// 1 ビットの信号。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Net {
    Zero,
    One,
    /// 未定義（x）。最適化では好きな値に置き換えてよい。
    Undef,
    /// セル `cell` の出力の `bit` ビット目。
    Cell(CellId, u32),
}

impl Net {
    pub fn from_bool(b: bool) -> Self {
        if b { Net::One } else { Net::Zero }
    }

    pub fn as_const(self) -> Option<bool> {
        match self {
            Net::Zero => Some(false),
            Net::One => Some(true),
            _ => None,
        }
    }

    pub fn is_const(self) -> bool {
        !matches!(self, Net::Cell(..))
    }
}

/// 値 = ネットの並び（LSB 先頭）。
#[derive(Clone, Debug, PartialEq, Eq, Hash, Default)]
pub struct Value(pub Vec<Net>);

impl Value {
    pub fn new(nets: Vec<Net>) -> Self {
        Value(nets)
    }

    pub fn zero(width: usize) -> Self {
        Value(vec![Net::Zero; width])
    }

    pub fn ones(width: usize) -> Self {
        Value(vec![Net::One; width])
    }

    pub fn undef(width: usize) -> Self {
        Value(vec![Net::Undef; width])
    }

    /// 整数定数（下位 `width` ビット）。
    pub fn from_u64(v: u64, width: usize) -> Self {
        Value((0..width).map(|i| Net::from_bool(i < 64 && (v >> i) & 1 == 1)).collect())
    }

    pub fn width(&self) -> usize {
        self.0.len()
    }

    pub fn bit(&self, i: usize) -> Net {
        self.0[i]
    }

    pub fn slice(&self, lo: usize, width: usize) -> Value {
        Value(self.0[lo..lo + width].to_vec())
    }

    /// `self` を下位、`hi` を上位として連結する。
    pub fn concat(&self, hi: &Value) -> Value {
        let mut v = self.0.clone();
        v.extend_from_slice(&hi.0);
        Value(v)
    }

    /// 幅を合わせる（切り詰め、またはゼロ拡張／符号拡張）。
    pub fn resize(&self, width: usize, signed: bool) -> Value {
        let mut v = self.0.clone();
        if v.len() >= width {
            v.truncate(width);
        } else {
            let fill = if signed { v.last().copied().unwrap_or(Net::Zero) } else { Net::Zero };
            v.resize(width, fill);
        }
        Value(v)
    }

    /// すべて定数なら整数として返す（64 ビットまで、Undef は不可）。
    pub fn as_const_u64(&self) -> Option<u64> {
        if self.width() > 64 {
            return None;
        }
        let mut r = 0u64;
        for (i, n) in self.0.iter().enumerate() {
            match n.as_const()? {
                true => r |= 1 << i,
                false => {}
            }
        }
        Some(r)
    }

    pub fn is_const(&self) -> bool {
        self.0.iter().all(|n| n.is_const())
    }

    pub fn iter(&self) -> impl Iterator<Item = &Net> {
        self.0.iter()
    }
}

impl From<Net> for Value {
    fn from(n: Net) -> Self {
        Value(vec![n])
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortDir {
    Input,
    Output,
    Inout,
}

/// トップのポート。入力ポートは [`CellKind::Input`] セルの出力として値を持つ。
///
/// 3 ステートのポート（`tristate`）: [`Design::outputs`] の値は幅が 2 倍で、下半分が出す値、上半分が出力の許可
/// （1 で出す）。IO バッファを入れる（`gowin_synth::iomap`）と、ふつうの幅（パッドのネット）になり `tristate` は外れる。
/// - inout: いつも 3 ステート。Input セルがパッドから読む値を持つ。
/// - 出力: `'z` を出すことのあるもの。
#[derive(Clone, Debug)]
pub struct Port {
    pub name: String,
    pub dir: PortDir,
    pub width: usize,
    /// 入力・inout: Input セル。出力: 駆動する値は [`Design::outputs`] に置く。
    pub cell: Option<CellId>,
    pub tristate: bool,
}

/// フリップフロップのリセット（セット／リセット値付き）。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FfReset {
    pub net: Net,
    /// true: 1 でリセットがかかる。
    pub active_high: bool,
    /// 非同期リセットか。
    pub asynchronous: bool,
    /// リセット時の値（定数）。
    pub value: Vec<bool>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FlipFlop {
    pub clk: Net,
    /// true: 立ち上がりエッジ。
    pub posedge: bool,
    pub d: Value,
    /// クロックイネーブル（None は常に有効）。
    pub ce: Option<Net>,
    pub reset: Option<FfReset>,
    /// 電源投入時の初期値（None は不定）。
    pub init: Option<Vec<bool>>,
}

/// メモリの書き込みポート（クロックの立ち上がり／立ち下がりで書く）。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MemWrite {
    pub clk: Net,
    pub posedge: bool,
    /// ビットごとの書き込み許可（幅 = メモリの語の幅）。
    pub en: Value,
    pub addr: Value,
    pub data: Value,
}

/// メモリの読み出しポート。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MemRead {
    /// 同期読み出しのクロック（None は非同期読み出し）。
    pub clk: Option<Net>,
    pub posedge: bool,
    /// 同期読み出しの許可（0 なら出力を保持）。非同期読み出しでは使わない（One）。
    pub en: Net,
    pub addr: Value,
    /// 同期読み出しで、同じクロックの書き込みと同じ番地なら書き込む値を読む（true）か、書き込む前の値を読む（false）か。
    pub transparent: bool,
    /// 同期読み出しの出力のリセット（FF と同じ意味。同期リセットは許可より優先）。
    pub reset: Option<FfReset>,
}

/// 語の配列（Yosys の `$mem_v2` に相当）。出力は読み出しポートのデータを順に連結したもの。
/// 書き込みポートは後のものが優先。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Memory {
    /// メモリの名前（Yosys JSON の MEMID）。
    pub name: String,
    pub width: usize,
    pub depth: usize,
    /// 初期値（語 i のビット j が `init[i * width + j]`）。None は不定。
    pub init: Option<Vec<bool>>,
    pub writes: Vec<MemWrite>,
    pub reads: Vec<MemRead>,
}

impl Memory {
    /// 番地のビット数（1 以上）。
    pub fn abits(&self) -> usize {
        (usize::BITS - (self.depth.max(2) - 1).leading_zeros()) as usize
    }
}

/// ターゲットのパラメータ値。
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Param {
    Int(i64),
    /// ビット列（LSB 先頭）。
    Bits(Vec<bool>),
    Str(String),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CellKind {
    /// トップの入力ポート（出力幅 = ポート幅）。
    Input { port: usize },
    /// 値をそのまま出す。フロントエンドの仮配線（変数のプレースホルダ）に使い、`clean` で消える。
    Buf(Value),
    Not(Value),
    And(Value, Value),
    Or(Value, Value),
    Xor(Value, Value),
    /// `sel` が 0 なら `f`、1 なら `t`。
    Mux { sel: Net, f: Value, t: Value },
    /// 加算（出力幅 = 入力幅。入力は同じ幅にそろえておく）。
    Add(Value, Value),
    Sub(Value, Value),
    /// 積の下位ビット（入力と出力は同じ幅。符号付きの積は入力を符号拡張しておけば同じ）
    Mul(Value, Value),
    /// 等しければ 1（1 ビット）。
    Eq(Value, Value),
    /// a < b なら 1（1 ビット）。
    Lt { a: Value, b: Value, signed: bool },
    /// 全ビットの AND / OR / XOR（1 ビット）。
    ReduceAnd(Value),
    ReduceOr(Value),
    ReduceXor(Value),
    Dff(FlipFlop),
    /// k 入力 LUT（k ≤ 6）。`table` の i ビット目が入力 i（inputs[0] が LSB）のときの出力。
    Lut { table: u64, inputs: Vec<Net> },
    /// 語の配列（RAM・ROM）。
    Mem(Box<Memory>),
    /// ターゲットのプリミティブ。
    Target {
        prim: String,
        params: BTreeMap<String, Param>,
        inputs: Vec<(String, Value)>,
        outputs: Vec<(String, usize)>,
    },
}

#[derive(Clone, Debug)]
pub struct Cell {
    pub kind: CellKind,
    /// 階層名（デバッグ・制約用）。
    pub name: Option<String>,
}

impl Cell {
    /// 出力のビット幅。
    pub fn output_width(&self, design: &Design) -> usize {
        match &self.kind {
            CellKind::Input { port } => design.ports[*port].width,
            CellKind::Buf(a) | CellKind::Not(a) => a.width(),
            CellKind::And(a, _) | CellKind::Or(a, _) | CellKind::Xor(a, _) => a.width(),
            CellKind::Mux { f, .. } => f.width(),
            CellKind::Add(a, _) | CellKind::Sub(a, _) | CellKind::Mul(a, _) => a.width(),
            CellKind::Eq(..)
            | CellKind::Lt { .. }
            | CellKind::ReduceAnd(_)
            | CellKind::ReduceOr(_)
            | CellKind::ReduceXor(_)
            | CellKind::Lut { .. } => 1,
            CellKind::Dff(ff) => ff.d.width(),
            CellKind::Mem(m) => m.width * m.reads.len(),
            CellKind::Target { outputs, .. } => outputs.iter().map(|(_, w)| w).sum(),
        }
    }
}

impl CellKind {
    /// 入力のネットをすべて訪れる。
    pub fn for_each_input(&self, mut f: impl FnMut(Net)) {
        let mut v = |x: &Value| x.0.iter().for_each(|n| f(*n));
        match self {
            CellKind::Input { .. } => {}
            CellKind::Buf(a) | CellKind::Not(a) => v(a),
            CellKind::ReduceAnd(a) | CellKind::ReduceOr(a) | CellKind::ReduceXor(a) => v(a),
            CellKind::And(a, b)
            | CellKind::Or(a, b)
            | CellKind::Xor(a, b)
            | CellKind::Add(a, b)
            | CellKind::Sub(a, b)
            | CellKind::Mul(a, b)
            | CellKind::Eq(a, b)
            | CellKind::Lt { a, b, .. } => {
                v(a);
                v(b);
            }
            CellKind::Mux { sel, f: a, t: b } => {
                v(&Value::from(*sel));
                v(a);
                v(b);
            }
            CellKind::Dff(ff) => {
                v(&Value::from(ff.clk));
                v(&ff.d);
                if let Some(ce) = ff.ce {
                    v(&Value::from(ce));
                }
                if let Some(r) = &ff.reset {
                    v(&Value::from(r.net));
                }
            }
            CellKind::Lut { inputs, .. } => inputs.iter().for_each(|n| v(&Value::from(*n))),
            CellKind::Mem(m) => {
                for w in &m.writes {
                    v(&Value::from(w.clk));
                    v(&w.en);
                    v(&w.addr);
                    v(&w.data);
                }
                for r in &m.reads {
                    if let Some(c) = r.clk {
                        v(&Value::from(c));
                    }
                    v(&Value::from(r.en));
                    v(&r.addr);
                    if let Some(x) = &r.reset {
                        v(&Value::from(x.net));
                    }
                }
            }
            CellKind::Target { inputs, .. } => inputs.iter().for_each(|(_, x)| v(x)),
        }
    }

    /// 入力のネットを書き換える。
    pub fn map_inputs(&mut self, mut f: impl FnMut(Net) -> Net) {
        let mut v = |x: &mut Value| x.0.iter_mut().for_each(|n| *n = f(*n));
        match self {
            CellKind::Input { .. } => {}
            CellKind::Buf(a) | CellKind::Not(a) => v(a),
            CellKind::ReduceAnd(a) | CellKind::ReduceOr(a) | CellKind::ReduceXor(a) => v(a),
            CellKind::And(a, b)
            | CellKind::Or(a, b)
            | CellKind::Xor(a, b)
            | CellKind::Add(a, b)
            | CellKind::Sub(a, b)
            | CellKind::Mul(a, b)
            | CellKind::Eq(a, b)
            | CellKind::Lt { a, b, .. } => {
                v(a);
                v(b);
            }
            CellKind::Mux { sel, f: a, t: b } => {
                let mut s = Value::from(*sel);
                v(&mut s);
                *sel = s.0[0];
                v(a);
                v(b);
            }
            CellKind::Dff(ff) => {
                let mut c = Value::from(ff.clk);
                v(&mut c);
                ff.clk = c.0[0];
                v(&mut ff.d);
                if let Some(ce) = &mut ff.ce {
                    let mut x = Value::from(*ce);
                    v(&mut x);
                    *ce = x.0[0];
                }
                if let Some(r) = &mut ff.reset {
                    let mut x = Value::from(r.net);
                    v(&mut x);
                    r.net = x.0[0];
                }
            }
            CellKind::Lut { inputs, .. } => {
                for n in inputs.iter_mut() {
                    let mut x = Value::from(*n);
                    v(&mut x);
                    *n = x.0[0];
                }
            }
            CellKind::Mem(m) => {
                let one = |n: &mut Net, v: &mut dyn FnMut(&mut Value)| {
                    let mut x = Value::from(*n);
                    v(&mut x);
                    *n = x.0[0];
                };
                for w in &mut m.writes {
                    one(&mut w.clk, &mut v);
                    v(&mut w.en);
                    v(&mut w.addr);
                    v(&mut w.data);
                }
                for r in &mut m.reads {
                    if let Some(c) = &mut r.clk {
                        one(c, &mut v);
                    }
                    one(&mut r.en, &mut v);
                    v(&mut r.addr);
                    if let Some(x) = &mut r.reset {
                        one(&mut x.net, &mut v);
                    }
                }
            }
            CellKind::Target { inputs, .. } => inputs.iter_mut().for_each(|(_, x)| v(x)),
        }
    }

    /// 順序セル（出力がクロックで更新される、または外部から来る）か。組合せループの判定で使う。
    pub fn is_sequential_or_source(&self) -> bool {
        matches!(self, CellKind::Input { .. } | CellKind::Dff(_) | CellKind::Mem(_))
            || matches!(self, CellKind::Target { prim, .. } if prim.starts_with("DFF"))
            // IO ロジック（入出力ともクロックで取り込む）と CLKDIV
            || matches!(self, CellKind::Target { prim, .. } if matches!(prim.as_str(),
                "OSER4" | "OSER8" | "OSER10" | "ODDR" | "ODDRC" | "IDES4" | "IDES8" | "IDES10" | "IDDR" | "IDDRC" | "CLKDIV" | "CLKDIV2"))
            // SerDes のハードブロック（出力はクロックで取り込んだ値か、ブロックの中で作るクロック。life クロックを CK_AHB_I に
            // 戻すのが決まりの使い方）
            || matches!(self, CellKind::Target { prim, .. } if matches!(prim.as_str(), "GTR12_QUADA" | "GTR12_UPARA"))
            // BSRAM（読み出しはいつもクロックで取り込む。書く値が読んだ値に依存してもループではない）
            || matches!(self, CellKind::Target { prim, .. } if matches!(prim.as_str(),
                "SP" | "SPX9" | "SDPB" | "SDPX9B" | "DPB" | "DPX9B" | "pROM" | "pROMX9" | "ROM"))
            || matches!(self, CellKind::Target { prim, params, .. } if prim.starts_with("MULT")
                && ["OUT_REG", "PIPE_REG", "OUT0_REG"].iter().any(|k| {
                    // 積和（MULTALU など）は C などの経路が PIPE_REG を通らないので OUT_REG だけ。MULT36X36 は OUT0_REG・OUT1_REG
                    // を両方そろえて使う
                    (*k != "PIPE_REG" || !prim.contains("ALU"))
                        && match params.get(*k) {
                            Some(Param::Bits(b)) => b.iter().any(|x| *x),
                            Some(Param::Int(v)) => *v != 0,
                            _ => false,
                        }
                }))
    }
}

/// 設計全体（平坦化済みのトップ 1 つ）。
#[derive(Clone, Debug, Default)]
pub struct Design {
    pub top: String,
    pub cells: Vec<Cell>,
    pub ports: Vec<Port>,
    /// 出力ポートごとの駆動値（`ports` の添字 → 値）。
    pub outputs: BTreeMap<usize, Value>,
    /// 名前付きの信号（デバッグ・制約・Yosys JSON の netnames）。
    pub names: BTreeMap<String, Value>,
    /// 下位のモジュールのインスタンス（階層名 → モジュール名）。見積もり（veryl-gowin estimate）の内訳に使う。
    pub instances: BTreeMap<String, String>,
    /// `names` のうち、下位のモジュールの入力ポート（駆動が親の側にある名前）。
    pub inner_inputs: BTreeSet<String>,
    /// クロックの変数（階層名）→ Veryl のクロック領域の番号（階層をまたいでつないだもの）。領域の違うクロックの
    /// あいだは Veryl の検査で `unsafe (cdc)` を通したもの（意図した乗り換え）なので、STA で見ない。SV では空。
    pub clock_domains: BTreeMap<String, u32>,
}

impl Design {
    pub fn new(top: impl Into<String>) -> Self {
        Design {
            top: top.into(),
            ..Default::default()
        }
    }

    pub fn add(&mut self, kind: CellKind) -> CellId {
        let id = CellId(self.cells.len() as u32);
        self.cells.push(Cell { kind, name: None });
        id
    }

    pub fn add_named(&mut self, kind: CellKind, name: impl Into<String>) -> CellId {
        let id = self.add(kind);
        self.cells[id.index()].name = Some(name.into());
        id
    }

    pub fn cell(&self, id: CellId) -> &Cell {
        &self.cells[id.index()]
    }

    pub fn cell_mut(&mut self, id: CellId) -> &mut Cell {
        &mut self.cells[id.index()]
    }

    /// セルの出力全体を値として返す。
    pub fn output(&self, id: CellId) -> Value {
        let w = self.cell(id).output_width(self);
        Value((0..w as u32).map(|b| Net::Cell(id, b)).collect())
    }

    /// セルを追加して、その出力を返す。
    pub fn add_value(&mut self, kind: CellKind) -> Value {
        let id = self.add(kind);
        self.output(id)
    }

    pub fn add_input(&mut self, name: impl Into<String>, width: usize) -> Value {
        let name = name.into();
        let port = self.ports.len();
        self.ports.push(Port {
            name: name.clone(),
            dir: PortDir::Input,
            width,
            cell: None,
            tristate: false,
        });
        let id = self.add_named(CellKind::Input { port }, name.clone());
        self.ports[port].cell = Some(id);
        let v = self.output(id);
        self.names.insert(name, v.clone());
        v
    }

    pub fn add_output(&mut self, name: impl Into<String>, value: Value) {
        let name = name.into();
        let port = self.ports.len();
        self.ports.push(Port {
            name: name.clone(),
            dir: PortDir::Output,
            width: value.width(),
            cell: None,
            tristate: false,
        });
        self.names.insert(name, value.clone());
        self.outputs.insert(port, value);
    }

    /// inout ポートを足す。返すのはパッドから読む値（Input セルの出力）。
    /// 出す値と出力の許可は [`Design::set_tristate`] で決める（決めなければ出さない）。
    pub fn add_inout(&mut self, name: impl Into<String>, width: usize) -> Value {
        let name = name.into();
        let port = self.ports.len();
        self.ports.push(Port { name: name.clone(), dir: PortDir::Inout, width, cell: None, tristate: true });
        let id = self.add_named(CellKind::Input { port }, name.clone());
        self.ports[port].cell = Some(id);
        let v = self.output(id);
        self.names.insert(name, v.clone());
        self.outputs.insert(port, Value::undef(width).concat(&Value::zero(width)));
        v
    }

    /// 3 ステートのポートの、出す値と出力の許可（1 で出す）。出力ポートなら 3 ステートにする。
    pub fn set_tristate(&mut self, port: usize, data: Value, oe: Value) {
        let p = &mut self.ports[port];
        assert!(data.width() == p.width && oe.width() == p.width);
        p.tristate = true;
        self.outputs.insert(port, data.concat(&oe));
    }

    /// すべての参照（セル入力・出力ポート・名前）のネットを書き換える。
    pub fn map_all_nets(&mut self, mut f: impl FnMut(Net) -> Net) {
        for c in &mut self.cells {
            c.kind.map_inputs(&mut f);
        }
        for v in self.outputs.values_mut() {
            v.0.iter_mut().for_each(|n| *n = f(*n));
        }
        for v in self.names.values_mut() {
            v.0.iter_mut().for_each(|n| *n = f(*n));
        }
    }

    /// セルの種類ごとの数（レポート用）。
    pub fn stats(&self) -> BTreeMap<String, usize> {
        let mut m = BTreeMap::new();
        for c in &self.cells {
            let k = match &c.kind {
                CellKind::Input { .. } => "Input".to_string(),
                CellKind::Buf(_) => "Buf".into(),
                CellKind::Not(_) => "Not".into(),
                CellKind::And(..) => "And".into(),
                CellKind::Or(..) => "Or".into(),
                CellKind::Xor(..) => "Xor".into(),
                CellKind::Mux { .. } => "Mux".into(),
                CellKind::Add(..) => "Add".into(),
                CellKind::Sub(..) => "Sub".into(),
                CellKind::Mul(..) => "Mul".into(),
                CellKind::Eq(..) => "Eq".into(),
                CellKind::Lt { .. } => "Lt".into(),
                CellKind::ReduceAnd(_) => "ReduceAnd".into(),
                CellKind::ReduceOr(_) => "ReduceOr".into(),
                CellKind::ReduceXor(_) => "ReduceXor".into(),
                CellKind::Dff(_) => "Dff".into(),
                CellKind::Mem(_) => "Mem".into(),
                CellKind::Lut { inputs, .. } => format!("LUT{}", inputs.len()),
                CellKind::Target { prim, .. } => prim.clone(),
            };
            *m.entry(k).or_insert(0) += 1;
        }
        m
    }
}

impl fmt::Display for Net {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Net::Zero => write!(f, "0"),
            Net::One => write!(f, "1"),
            Net::Undef => write!(f, "x"),
            Net::Cell(c, b) => write!(f, "c{}.{}", c.0, b),
        }
    }
}
