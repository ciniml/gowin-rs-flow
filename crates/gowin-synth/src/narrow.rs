//! 加減算と大小比較の幅を、上位の定数のビットを除いて狭める。
//!
//! Veryl（SystemVerilog）では `x >= 656` や `x + 64` の定数が 32 ビットなので、10 ビットの `x` でも 32 ビットで計算する。
//! そのままだと 32 ビットの ALU のチェーンになり、面積も遅延も大きい。ここでは次のように書き換える。
//! - 符号なしの比較 `a < b`: a・b とも上位が 0 のビットは除く。符号付きは上位が符号の繰り返しのビットを除く
//! - 加算 `a + b`: a・b とも k ビットに収まるなら k + 1 ビットで足し、それより上は 0
//! - 減算 `a - b`: a・b とも k ビットに収まるなら k + 1 ビットで引き、それより上は最上位（借り）の繰り返し
//!
//! - マルチプレクサ: 両側が同じネットのビットは、そのネットにする（`v ? 1 : 0` が 32 ビットの mux になるため）
//!
//! 書き換えた結果の定数のビットが次の演算を狭められるので、変わらなくなるまで繰り返す。

use std::collections::HashMap;

use wir::{CellId, CellKind, Design, Net, Value};

/// 0 でない最上位のビットの位置 + 1（すべて 0 なら 0）。
fn sig_bits(v: &Value) -> usize {
    (0..v.width()).rev().find(|&i| v.bit(i) != Net::Zero).map_or(0, |i| i + 1)
}

/// 符号の繰り返しを除いた幅（最上位と同じネットが続く分を除く。最低 1）。
fn sig_bits_signed(v: &Value) -> usize {
    let w = v.width();
    let top = v.bit(w - 1);
    let mut k = w;
    while k > 1 && v.bit(k - 2) == top {
        k -= 1;
    }
    k
}

pub fn narrow_arith(d: &mut Design) {
    loop {
        let mut replace: HashMap<Net, Net> = HashMap::new();
        for i in 0..d.cells.len() {
            let id = CellId(i as u32);
            match d.cells[i].kind.clone() {
                // 両側が同じネットのビットはそのネット（`v ? 1 : 0` の 32 ビットの上位の 0 を定数にして、次の演算を狭める）
                CellKind::Mux { f, t, .. } => {
                    for j in 0..f.width() {
                        if f.bit(j) == t.bit(j) {
                            replace.insert(Net::Cell(id, j as u32), f.bit(j));
                        }
                    }
                }
                CellKind::Lt { a, b, signed } => {
                    let w = a.width();
                    let k = if signed { sig_bits_signed(&a).max(sig_bits_signed(&b)) } else { sig_bits(&a).max(sig_bits(&b)).max(1) };
                    if k < w {
                        let n = d.add_value(CellKind::Lt { a: a.slice(0, k), b: b.slice(0, k), signed }).bit(0);
                        replace.insert(Net::Cell(id, 0), n);
                    }
                }
                CellKind::Add(a, b) | CellKind::Sub(a, b) => {
                    let add = matches!(d.cells[i].kind, CellKind::Add(..));
                    let w = a.width();
                    let k = sig_bits(&a).max(sig_bits(&b));
                    if k + 1 < w {
                        let ext = |v: &Value| Value::new(v.slice(0, k).iter().copied().chain([Net::Zero]).collect());
                        let (na, nb) = (ext(&a), ext(&b));
                        let r = d.add_value(if add { CellKind::Add(na, nb) } else { CellKind::Sub(na, nb) });
                        for j in 0..w {
                            let n = if j <= k {
                                r.bit(j)
                            } else if add {
                                Net::Zero
                            } else {
                                r.bit(k)
                            };
                            replace.insert(Net::Cell(id, j as u32), n);
                        }
                    }
                }
                _ => {}
            }
        }
        // マルチプレクサのビットの置き換えは、セルが残るので毎回見つかる。実際に置き換わるネットがなくなったら終わり
        let mut changed = false;
        d.map_all_nets(|n| match replace.get(&n) {
            Some(&m) if m != n => {
                changed = true;
                m
            }
            _ => n,
        });
        if !changed {
            return;
        }
        wir::clean::clean(d);
    }
}
