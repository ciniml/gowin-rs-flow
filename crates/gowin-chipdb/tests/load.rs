//! インストール済みの Apicula があるときだけ動く読み込みテスト。

use gowin_chipdb::{ChipDb, find_apycula_dir};

#[test]
fn load_gw1n_9c() {
    let Ok(dir) = find_apycula_dir() else {
        eprintln!("Apicula が無いので省略");
        return;
    };
    let db = ChipDb::load(&dir, "GW1N-9C").unwrap();
    let d = &db.dev;
    assert_eq!((d.rows(), d.cols()), (29, 47));
    assert!(d.tiles.values().any(|t| t.bels.contains_key("LUT0")));
    assert!(d.width() > 0 && d.height() > 0);
    assert!(!d.cmd_hdr.is_empty() && !d.cmd_ftr.is_empty());
    assert_eq!(db.ids.attr("iob", "IO_TYPE").unwrap(), 0);
    assert!(db.dev.logicinfo.contains_key("SLICE"));
    eprintln!("{}x{} bits, banks {:?}", d.height(), d.width(), d.bank_tiles());
}

/// SSRAM を置ける M タイル: GW1NS-4 にはない（合成で SSRAM を推論しない）。
#[test]
fn ssram_tiles() {
    let Ok(dir) = find_apycula_dir() else {
        eprintln!("Apicula が無いので省略");
        return;
    };
    for (family, has) in [("GW1N-9C", true), ("GW2A-18C", true), ("GW1NS-4", false)] {
        let n = ChipDb::load(&dir, family).unwrap().dev.ssram_tiles();
        eprintln!("{family}: M タイル {n}");
        assert_eq!(n > 0, has, "{family}");
    }
}

/// GW5AT-60B のタイルをまたぐノードを、nextpnr の `create_nodes_with_empty_area` と同じ手順で作った表と比べる。
/// 表（scripts/nodes60.py の出力）を GOWIN_NODES60 に置いたときだけ。
#[test]
fn gw5at60_nodes() {
    let (Ok(dir), Ok(path)) = (find_apycula_dir(), std::env::var("GOWIN_NODES60")) else {
        eprintln!("Apicula か GOWIN_NODES60 が無いので省略");
        return;
    };
    let db = ChipDb::load(&dir, "GW5AT-60B").unwrap();
    let arch = gowin_chipdb::arch::Arch::build(&db.dev);
    let text = std::fs::read_to_string(path).unwrap();
    let (mut split, mut missing, mut owner) = (0, 0, std::collections::HashMap::new());
    let mut merged = 0;
    for (li, line) in text.lines().enumerate() {
        let t: Vec<&str> = line.split(' ').collect();
        let ids: Vec<Option<u32>> =
            t.chunks(3).map(|c| arch.node(c[0].parse().unwrap(), c[1].parse().unwrap(), c[2]).map(|n| n as u32)).collect();
        // 行き先のタイルにワイヤがない（PIP がない）ものは、どちらのモデルでも使えないので比べない
        let present: Vec<u32> = ids.iter().flatten().copied().collect();
        if ids[0].is_none() {
            missing += 1;
            continue;
        }
        if present.iter().any(|&n| n != present[0]) {
            if split < 5 {
                eprintln!("分かれている: {line}");
            }
            split += 1;
        }
        if let Some(prev) = owner.insert(present[0], li) {
            if merged < 5 {
                eprintln!("ほかのノードとつながっている: {line} / {}", text.lines().nth(prev).unwrap());
            }
            merged += 1;
        }
    }
    eprintln!("ノード {}、出元がない {missing}、分かれている {split}、ほかとつながる {merged}", text.lines().count());
    assert_eq!((split, merged), (0, 0));
}

/// GW5A-25A の PLLA の専用のクロック入力の表: IO の位置名と PLLA の場所が DB にあるもの。
#[test]
fn gw5a25_plla_pin_inputs() {
    let Ok(dir) = find_apycula_dir() else {
        eprintln!("Apicula が無いので省略");
        return;
    };
    let db = ChipDb::load(&dir, "GW5A-25A").unwrap();
    let d = &db.dev;
    let mut n = 0;
    for io in &d.io_cfg {
        let Some(pi) = d.plla_pin_input(io) else { continue };
        assert!(d.io_loc_to_xy(io).is_ok(), "{io}");
        assert!(d.plla.iter().any(|p| (p.row, p.col) == pi.site), "{io} → {:?}", pi.site);
        assert!(pi.clkin_sel >= 1 && pi.clkin_sel <= 6, "{io}");
        n += 1;
    }
    assert_eq!(n, 15);
    assert_eq!(d.plla_pin_input("IOB12A").unwrap().clkin_sel, 1);
    assert!(d.plla_pin_input("IOB24A").is_none());
}
