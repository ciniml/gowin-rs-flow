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
