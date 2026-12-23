//! ビットマップを `.fs`（GW1N / GW2A 系）に書き出す。Apicula の `bslib.write_bitstream`、
//! `Bitstream_GW1_2.fill_header_footer`・`write_bitstream_with_bsram_init` と同じ出力になるようにしている（無圧縮）。

use std::fmt::Write as _;

/// CRC-16/ARC（多項式 0x8005 のビット反転 0xA001、初期値 0）。
fn crc16_arc(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xA001 } else { crc >> 1 };
        }
    }
    crc
}

fn bits(out: &mut String, bytes: &[u8]) {
    for b in bytes {
        let _ = write!(out, "{b:08b}");
    }
}

/// `bitmap[row][col]`（0/1、行数 = デバイスの高さ、列数 = 幅）を `.fs` の文字列にする。
/// `bsram_init`（BSRAM の初期値、同じ列数）はその後ろのフレームとして書く。チェックサムは `bitmap` だけで計算する。
pub fn write_fs(bitmap: &[Vec<u8>], bsram_init: &[Vec<u8>], hdr: &[Vec<u8>], ftr: &[Vec<u8>], multiboot_addr: u32) -> String {
    write_fs_impl(bitmap, bsram_init, hdr, ftr, multiboot_addr, None)
}

/// GW5A 系（`Bitstream_GW5A`）: `bitmap` は転置済み。フッターのチェックサムの前に 0x68 の行が入り、
/// 構成データの後ろに追加のスロット（PLL・ADC。番号とビットマップ）を書く。
/// `bsram_init` は BSRAM の初期値（`bsram::init_map_gw5a` の行）、`bsram_cols` は初期値を持つ BSRAM の列（同じ順）。
pub fn write_fs_gw5a(
    bitmap: &[Vec<u8>],
    hdr: &[Vec<u8>],
    ftr: &[Vec<u8>],
    multiboot_addr: u32,
    slots: &[(u8, Vec<Vec<u8>>)],
    bsram_init: &[Vec<u8>],
    bsram_cols: &[usize],
) -> String {
    write_fs_impl(bitmap, &[], hdr, ftr, multiboot_addr, Some((slots, bsram_init, bsram_cols)))
}

/// `bslib.write_gw5_bsram_init_map`: 隣り合う BSRAM（3 列おき）の並びごとに、空の列の数とデータの行を書く。
fn write_gw5a_bsram_init(out: &mut String, mut crcdat: Vec<u8>, init: &[Vec<u8>], cols: &[usize]) {
    // 並びの最初の列 / 3 → ブロック数（Python の dict と同じく、最初に出た順）
    let mut seqs: Vec<(usize, usize)> = Vec::new();
    let mut last: i64 = -1;
    let mut cur = 0;
    for &c in cols {
        if c as i64 == last {
            continue;
        }
        if c as i64 - last != 3 {
            let k = c / 3;
            cur = seqs.iter().position(|(s, _)| *s == k).unwrap_or_else(|| {
                seqs.push((k, 0));
                seqs.len() - 1
            });
        }
        seqs[cur].1 += 1;
        last = c as i64;
    }
    let rows: Vec<Vec<u8>> = init.iter().map(|r| pack_bits(r.iter().copied())).collect();
    let mut first = 0;
    for (start, cnt) in seqs {
        let put = |out: &mut String, crcdat: &mut Vec<u8>, ba: &[u8]| {
            crcdat.extend_from_slice(ba);
            bits(out, ba);
        };
        put(out, &mut crcdat, &[0x12, 0, 0, 0]);
        out.push('\n');
        put(out, &mut crcdat, &[0x70, 0, 0, (start + 1) as u8]);
        put(out, &mut crcdat, &vec![0u8; start + 1]);
        out.push('\n');
        put(out, &mut crcdat, &[0x4e, 0x80, (cnt % 256) as u8, (cnt >> 8) as u8]);
        out.push('\n');
        for r in &rows[first..first + 256 * cnt] {
            bits(out, r);
            crcdat.extend_from_slice(r);
            let crc = crc16_arc(&crcdat);
            crcdat = vec![0xff; 6];
            bits(out, &[(crc & 0xff) as u8, (crc >> 8) as u8]);
            out.push_str(&"1".repeat(48));
            out.push('\n');
        }
        first += 256 * cnt;
        let end = [0xffu8; 18];
        crcdat.extend_from_slice(&end);
        bits(out, &end);
        let crc = crc16_arc(&crcdat);
        crcdat = Vec::new();
        bits(out, &[(crc & 0xff) as u8, (crc >> 8) as u8]);
        out.push('\n');
    }
}

fn pack_bits(bits: impl IntoIterator<Item = u8>) -> Vec<u8> {
    let mut v = Vec::new();
    let (mut byte, mut cnt) = (0u8, 0);
    for b in bits {
        byte = (byte << 1) | b;
        cnt += 1;
        if cnt == 8 {
            v.push(byte);
            byte = 0;
            cnt = 0;
        }
    }
    v
}

fn write_fs_impl(
    bitmap: &[Vec<u8>],
    bsram_init: &[Vec<u8>],
    hdr: &[Vec<u8>],
    ftr: &[Vec<u8>],
    multiboot_addr: u32,
    gw5a: Option<(&[(u8, Vec<Vec<u8>>)], &[Vec<u8>], &[usize])>,
) -> String {
    let gw5a_slots = gw5a.map(|g| g.0);
    let h = bitmap.len() + bsram_init.len();
    let w = bitmap[0].len();
    // 左右反転した各行
    let flipped: Vec<Vec<u8>> = bitmap.iter().map(|r| r.iter().rev().copied().collect()).collect();
    let flipped_init: Vec<Vec<u8>> = bsram_init.iter().map(|r| r.iter().rev().copied().collect()).collect();

    // 構成データのチェックサム: 全行を連続したビット列として 8 ビットずつ詰め、
    // 偶数番目のバイトの和 × 256 + 奇数番目のバイトの和の下位 16 ビット（端数のビットは捨てる）
    let mut sum_even: u64 = 0;
    let mut sum_odd: u64 = 0;
    let (mut byte, mut cnt, mut nbytes) = (0u32, 0, 0usize);
    for r in &flipped {
        for &b in r {
            byte = (byte << 1) | b as u32;
            cnt += 1;
            if cnt == 8 {
                if nbytes % 2 == 0 { sum_even += byte as u64 } else { sum_odd += byte as u64 }
                nbytes += 1;
                byte = 0;
                cnt = 0;
            }
        }
    }
    let checksum = ((sum_even * 256 + sum_odd) & 0xffff) as u16;

    let mut hdr: Vec<Vec<u8>> = hdr.to_vec();
    let mut ftr: Vec<Vec<u8>> = ftr.to_vec();
    ftr[1] = ((0x0Au64 << 56) | checksum as u64).to_be_bytes().to_vec();
    if gw5a_slots.is_some() {
        ftr.insert(1, vec![0x68, 0, 0, 0, 0, 0, 0, 0]);
    }
    // SPI フラッシュ上の次のビットストリームの番地（マルチブート）
    if let Some(cmd) = hdr.iter_mut().find(|c| c.first() == Some(&0xd2)) {
        cmd[4..8].copy_from_slice(&multiboot_addr.to_be_bytes());
    }
    // 最後のヘッダ行の 2 バイト目以降 = フレーム数
    let last = hdr.last_mut().unwrap();
    last.truncate(2);
    last.extend_from_slice(&(h as u16).to_be_bytes());

    // 各行の左に 1 を詰めて 8 の倍数にし、バイトにする
    let padlen = w.div_ceil(8) * 8 - w;
    let frames: Vec<Vec<u8>> = flipped
        .iter()
        .chain(flipped_init.iter())
        .map(|r| {
            let mut v = Vec::with_capacity((padlen + w) / 8);
            let (mut byte, mut cnt) = (0u8, 0);
            for b in std::iter::repeat_n(1u8, padlen).chain(r.iter().copied()) {
                byte = (byte << 1) | b;
                cnt += 1;
                if cnt == 8 {
                    v.push(byte);
                    byte = 0;
                    cnt = 0;
                }
            }
            v
        })
        .collect();

    let mut out = String::new();
    let _ = writeln!(out, "//CheckSum: 0x{checksum:04X}");
    let _ = writeln!(out, "//UserCode: 0x{:08X}", checksum as u32);
    let mut crcdat: Vec<u8> = Vec::new();
    let mut preamble: i32 = 3;
    for ba in &hdr {
        if preamble == 0 && ba[0] != 0xd2 {
            crcdat.extend_from_slice(ba);
        }
        preamble = (preamble - 1).max(0);
        bits(&mut out, ba);
        out.push('\n');
    }
    for ba in &frames {
        bits(&mut out, ba);
        crcdat.extend_from_slice(ba);
        let crc = crc16_arc(&crcdat);
        crcdat = vec![0xff; 6];
        bits(&mut out, &[(crc & 0xff) as u8, (crc >> 8) as u8]);
        out.push_str(&"1".repeat(48));
        out.push('\n');
    }
    bits(&mut out, &ftr[0]);
    out.push('\n');
    // スロットのあとの CRC の続き（BSRAM の初期値に引き継ぐ）
    let mut crc_carry: Vec<u8> = Vec::new();
    if let Some(slots) = gw5a_slots.filter(|s| !s.is_empty()) {
        // `bslib.write_bitstream` の extra_slots
        let mut crcdat: Vec<u8> = Vec::new();
        let pre = [0x6a, 0, 0, 0, 0, 0, 0, 0xff];
        crcdat.extend_from_slice(&pre);
        bits(&mut out, &pre);
        out.push('\n');
        let pre2 = [0x6d, 0, 0, 0];
        crcdat.extend_from_slice(&pre2);
        bits(&mut out, &pre2);
        bits(&mut out, &[0xff; 16]);
        out.push('\n');
        for (idx, bm) in slots {
            let h = [0x6a, 0, 0, 0, 0, 0, 0, *idx];
            crcdat.extend_from_slice(&h);
            bits(&mut out, &h);
            out.push('\n');
            let (rows, cols) = (bm.len(), bm[0].len());
            let h2 = [0x6b, 0x80, 0, ((rows * cols) / 8) as u8];
            crcdat.extend_from_slice(&h2);
            bits(&mut out, &h2);
            // 転置して左右反転し、行ごとにバイトにする
            for c in (0..cols).map(|c| c) {
                let row: Vec<u8> = (0..rows).rev().map(|r| bm[r][c]).collect();
                let ba = pack_bits(row);
                crcdat.extend_from_slice(&ba);
                bits(&mut out, &ba);
            }
            let crc = crc16_arc(&crcdat);
            crcdat = vec![0xff; 2];
            bits(&mut out, &[(crc & 0xff) as u8, (crc >> 8) as u8]);
            out.push_str(&"1".repeat(128));
            out.push('\n');
        }
        crc_carry = crcdat;
    }
    if let Some((_, init, cols)) = gw5a
        && !cols.is_empty()
    {
        write_gw5a_bsram_init(&mut out, crc_carry, init, cols);
    }
    for ba in &ftr[1..] {
        bits(&mut out, ba);
        out.push('\n');
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_arc_check_value() {
        // CRC-16/ARC の検査値
        assert_eq!(crc16_arc(b"123456789"), 0xBB3D);
    }

    #[test]
    fn small_bitmap() {
        // 2 行 x 4 列。各行は左右反転して左に 1 を 4 個詰める
        let bm = vec![vec![1, 0, 0, 0], vec![0, 1, 1, 1]];
        let hdr = vec![vec![0xff; 4], vec![0xa5, 0xc3], vec![0x06, 0], vec![0x3b, 0x80, 0, 0]];
        let ftr = vec![vec![0x68, 0, 0, 0], vec![0; 8]];
        let s = write_fs(&bm, &[], &hdr, &ftr, 0);
        let lines: Vec<&str> = s.lines().collect();
        assert_eq!(lines[5], "00111011100000000000000000000010"); // フレーム数 2
        assert!(lines[6].starts_with("11110001"));
        assert!(lines[7].starts_with("11111110"));
        // チェックサムは詰め物なしで全行を連続に並べたビット列: 0001 1110 → 0x1E が偶数番目 → 0x1E00
        assert_eq!(lines[0], "//CheckSum: 0x1E00");
        assert_eq!(lines[lines.len() - 1], format!("{:064b}", (0x0Au64 << 56) | 0x1E00));
    }
}
