//! Gowin のプリミティブを WIR のターゲットセルとして作る小道具。

use std::collections::BTreeMap;

use wir::{CellKind, Design, Net, Param, Value};

/// 1 出力のプリミティブを作り、出力ネットを返す。
pub fn add1(d: &mut Design, prim: &str, params: BTreeMap<String, Param>, inputs: Vec<(&str, Net)>, out: &str) -> Net {
    let inputs = inputs.into_iter().map(|(k, n)| (k.to_string(), Value::from(n))).collect();
    d.add_value(CellKind::Target { prim: prim.into(), params, inputs, outputs: vec![(out.into(), 1)] }).bit(0)
}

/// プリミティブ名か（Target セルでその名前か）。
pub fn is_prim(kind: &CellKind, name: &str) -> bool {
    matches!(kind, CellKind::Target { prim, .. } if prim == name)
}

/// Target セルの入力ポートの値。
pub fn input<'a>(kind: &'a CellKind, port: &str) -> Option<&'a Value> {
    match kind {
        CellKind::Target { inputs, .. } => inputs.iter().find(|(k, _)| k == port).map(|(_, v)| v),
        _ => None,
    }
}
