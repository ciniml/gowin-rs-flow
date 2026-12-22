//! GW2A 系: 使っている論理セルの、使っていない配線に固定の値をつなぐヒューズ（Apicula の `gowin_pack.py` の
//! `GW2A.get_unused_wire_fuses` を移植したもの）。
//!
//! ヒューズを立てないと、スパン（N10 など）・X0 のワイヤと LUT の入力は、alonenode の表にある既定のつながり（そのセルの
//! Q0・F0 などの出力）のままになる。使っているセルではその出力が動くので、使っていないワイヤも一緒に動く。
//! Gowin の公式ツールは、これらのワイヤに VCC などの固定の値をつなぐ。PIP をひとつも使っていないセルは、何も動かないのでそのまま。
//!
//! 順序: gowin_pack はセルを (x, y) の順に、セルの中は DB の PIP の表の順に見る。スパンのワイヤの元のセルが前に固定したかどうかで
//! 選ぶ src が変わることがあるので、セルの順は合わせる。セルの中は dest の名前の順にする。

use std::collections::{BTreeSet, HashSet};

use gowin_chipdb::{ChipDb, Coord};

use crate::netlist::Pip;

fn is_span_wire(w: &str) -> bool {
    // [NSEW][128]\d0
    let b = w.as_bytes();
    b.len() == 4 && b"NSEW".contains(&b[0]) && b"128".contains(&b[1]) && b[2].is_ascii_digit() && b[3] == b'0'
}

fn is_segment(w: &str) -> bool {
    // [NSEW][128]\d\d
    let b = w.as_bytes();
    b.len() == 4 && b"NSEW".contains(&b[0]) && b"128".contains(&b[1]) && b[2].is_ascii_digit() && b[3].is_ascii_digit()
}

fn is_x_wire(w: &str) -> bool {
    // X0\d
    let b = w.as_bytes();
    b.len() == 3 && b[0] == b'X' && b[1] == b'0' && b[2].is_ascii_digit()
}

fn is_lut_input(w: &str) -> bool {
    // [ABCD][0-5]
    let b = w.as_bytes();
    b.len() == 2 && b"ABCD".contains(&b[0]) && (b'0'..=b'5').contains(&b[1])
}

/// 区間のワイヤ（`N13` など）の元のセル (x, y) と、そこでのワイヤ名（区間 0）。`chipdb.wire2global` と同じく、端で折り返す。
fn segment_root(db: &ChipDb, x: usize, y: usize, w: &str) -> (usize, usize, String) {
    let b = w.as_bytes();
    let mut dir = b[0];
    let seg = (b[3] - b'0') as i64;
    let (dr, dc) = match dir {
        b'N' => (1, 0),
        b'E' => (0, -1),
        b'S' => (-1, 0),
        _ => (0, 1),
    };
    let flip = |d: u8| match d {
        b'N' => b'S',
        b'S' => b'N',
        b'E' => b'W',
        _ => b'E',
    };
    let (rows, cols) = (db.dev.rows() as i64, db.dev.cols() as i64);
    // 1 から数える
    let mut r = y as i64 + 1 + dr * seg;
    let mut c = x as i64 + 1 + dc * seg;
    if r < 1 {
        r = 1 - r;
        dir = flip(dir);
    }
    if c < 1 {
        c = 1 - c;
        dir = flip(dir);
    }
    if r > rows {
        r = 2 * rows + 1 - r;
        dir = flip(dir);
    }
    if c > cols {
        c = 2 * cols + 1 - c;
        dir = flip(dir);
    }
    let name = format!("{}{}0", dir as char, &w[1..3]);
    ((c - 1) as usize, (r - 1) as usize, name)
}

/// 立てるヒューズ (x, y, ビット)。
pub(crate) fn fuses(db: &ChipDb, pips: &[Pip]) -> Vec<(usize, usize, Vec<Coord>)> {
    let driven: HashSet<(usize, usize, &str)> = pips.iter().map(|p| (p.x, p.y, p.dest.as_str())).collect();
    let used: BTreeSet<(usize, usize)> = pips.iter().map(|p| (p.x, p.y)).collect();
    let cells: Vec<(usize, usize)> = used.iter().copied().filter(|&(x, y)| db.dev.tile(x, y).bels.contains_key("LUT0")).collect();
    let mut parked: HashSet<(usize, usize, String)> = HashSet::new();
    let mut out = Vec::new();

    let park = |out: &mut Vec<_>, parked: &mut HashSet<_>, x: usize, y: usize, dest: &str, src: &str| {
        let t = db.dev.tile(x, y);
        let mut bits: Vec<Coord> = t.pips.get(dest).and_then(|m| m.get(src)).cloned().unwrap_or_default();
        for (srcs, b) in t.alonenode.get(dest).into_iter().flatten() {
            if !srcs.contains(src) {
                bits.extend(b.iter().copied());
            }
        }
        if !bits.is_empty() {
            out.push((x, y, bits));
        }
        parked.insert((x, y, dest.to_string()));
    };
    let unused = |parked: &HashSet<(usize, usize, String)>, x: usize, y: usize, dest: &str| {
        !driven.contains(&(x, y, dest)) && !parked.contains(&(x, y, dest.to_string()))
    };
    let is_static_segment = |parked: &HashSet<(usize, usize, String)>, x: usize, y: usize, src: &str| {
        if !is_segment(src) {
            return false;
        }
        let (rx, ry, name) = segment_root(db, x, y, src);
        !used.contains(&(rx, ry)) || parked.contains(&(rx, ry, name))
    };
    let sorted_dests = |x: usize, y: usize| {
        let mut v: Vec<&String> = db.dev.tile(x, y).pips.keys().collect();
        v.sort();
        v
    };
    let sorted_srcs = |x: usize, y: usize, dest: &str| {
        let mut v: Vec<&String> = db.dev.tile(x, y).pips[dest].keys().collect();
        v.sort();
        v
    };

    // スパン・X0 のワイヤで、VCC か VSS をつなげるもの
    for &(x, y) in &cells {
        for dest in sorted_dests(x, y) {
            if (is_span_wire(dest) || is_x_wire(dest)) && unused(&parked, x, y, dest) {
                let srcs = &db.dev.tile(x, y).pips[dest];
                if let Some(src) = ["VCC", "VSS"].into_iter().find(|s| srcs.contains_key(*s)) {
                    park(&mut out, &mut parked, x, y, dest, src);
                }
            }
        }
    }
    // 残りは、固定した区間のワイヤから
    for &(x, y) in &cells {
        for dest in sorted_dests(x, y) {
            if (is_span_wire(dest) || is_x_wire(dest)) && unused(&parked, x, y, dest) {
                let src = sorted_srcs(x, y, dest).into_iter().find(|s| is_static_segment(&parked, x, y, s)).cloned();
                if let Some(src) = src {
                    park(&mut out, &mut parked, x, y, dest, &src);
                }
            }
        }
    }
    // LUT の入力: VCC か VSS、固定した X0 のワイヤ、固定した区間のワイヤ
    for &(x, y) in &cells {
        for dest in sorted_dests(x, y) {
            if !is_lut_input(dest) || driven.contains(&(x, y, dest.as_str())) {
                continue;
            }
            let srcs = sorted_srcs(x, y, dest);
            let src = ["VCC", "VSS"]
                .into_iter()
                .find(|s| db.dev.tile(x, y).pips[dest.as_str()].contains_key(*s))
                .map(String::from)
                .or_else(|| srcs.iter().find(|s| is_x_wire(s) && parked.contains(&(x, y, s.to_string()))).map(|s| s.to_string()))
                .or_else(|| srcs.iter().find(|s| is_static_segment(&parked, x, y, s)).map(|s| s.to_string()));
            if let Some(src) = src {
                park(&mut out, &mut parked, x, y, dest, &src);
            }
        }
    }
    out
}
