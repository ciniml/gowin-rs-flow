# gowin-rs-flow

[![CI](https://github.com/ciniml/gowin-rs-flow/actions/workflows/ci.yml/badge.svg)](https://github.com/ciniml/gowin-rs-flow/actions/workflows/ci.yml)

[English](README.md)

[Veryl](https://veryl-lang.org/) の設計から GOWIN の FPGA のビットストリームを作る、Rust 製のツールチェーンです。
論理合成・パッキング・配置・配線・静的タイミング解析・ビットストリーム生成を、すべて Rust で行います。
主な経路では、公式ツールも Yosys・nextpnr も使いません。

> **状態: 試験的。** 実際のデザインを実機で動かせます。たとえば Tang Primer 20K 用の、DDR3 コントローラと HDMI 出力を持つ
> RV32IMAC の SoC をビルドでき、その SoC で Linux が起動します。ただし、まだ荒削りです。コマンドの表示・
> メッセージ・文書はほとんど日本語で、オプションは予告なく変わります。

## できること

- **フロントエンド**: Veryl の解析器の elaborate 済み IR を、SystemVerilog を経由せずに直接読み、語レベルのネットリスト
  （WIR）にします。
- **論理合成**: ALU・DSP の乗算器・BSRAM・SSRAM を推論します。面積優先・遅延優先の LUT マップ、FF の最適化、
  クロックイネーブルとセット・リセットの割り当ても行います。
- **配置配線**: パッキング、焼きなましの配置、グローバルクロック網を含む PathFinder の配線を行います。
  IO ロジック（OSER・IDES・IODELAY）、PLL（rPLL）、差動 IO、JTAG にも対応しています。
- **静的タイミング解析**: Apicula のタイミングの表から作った遅延モデルで、クロックごとの最大周波数を出します。
- **ビットストリーム生成**: `openFPGALoader` で書き込める `.fs` を出します。
- **SystemVerilog（任意）**: `sv_sources` に並べたモジュールを、本ツールの SystemVerilog フロントエンドで読み、
  Veryl の設計と一緒に合成します。すべて SystemVerilog で書いた設計も、`gowin.toml` から作れます
  （[使い方](doc/usage.ja.md#systemverilog-のプロジェクト)）。

## 対応デバイス

| ファミリ | 実機で確かめたボード |
|---|---|
| GW1N-9C（GW1NR-9） | Tang Nano 9K |
| GW2A-18C（GW2A-18、GW2AR-18） | Tang Nano 20K、Tang Primer 20K |
| GW5A-25A | Tang Primer 25K（DisplayPort の設計。下の「合成の例」） |
| GW1NS-4 | ビルドと等価性の検査は通る。実機ではまだ試していない（PLLVR は未対応） |

GW5A-25A（Tang Primer 25K）は対応の途中です。実機では、下の「合成の例」の DisplayPort の設計が動くことを確かめました。`build` は、LUT・FF・ALU・IO・BSRAM・PLLA（`gowin::PLLA`）・内蔵発振器 OSCA（`gowin::OSCA`）・IO ロジック（ODDR・IDDR、OSER・IDES の 4・8・10）・CLKDIV でできた設計なら最後まで通ります。GW5A の DSP（`gowin::MULT12X12`・`gowin::MULTALU27X18`・`gowin::MULTADDALU12X12`・`gowin::MULT27X36`。演算子の鎖 CASO → CASI と、A の入力のシフトの鎖 SOA → SIA）は、インスタンスすれば配置でき、`*` は MULT12X12・MULTALU27X18・MULT27X36 に推論します（Yosys は LUT で組みます）。前後の FF は DSP のレジスタに取り込み、`a * b + c`・累算・前置加算器（`(p + q) * z`）は MULTALU27X18 に、小さい `a * b + c * d` は MULTADDALU12X12 に、もっと長い積の和は MULTALU27X18 の鎖にします。DB に DSP の遅延もないので、STA は DSP を通る経路を調べません。パッドの隣の FF は、ほかのファミリと同じく IO の中に入れます（`--no-io-ff` で止められます）。GW5A には GW_JTAG がありません。DB に GW5A の IO ロジックの遅延がないので、STA は IO ロジックを通る経路を調べません。ビットストリーム生成（`pack`）は、nextpnr-himbaechel で配置配線したネットリストも扱え、LUT・FF・ALU・IO・BSRAM（初期値を含む）・DSP（MULT12X12、MULTADDALU12X12、MULTALU27X18）・IO ロジック・CLKDIV・OSCA・PLLA について gowin_pack と同じビットストリームを書きます。

GW5AT-60B（Tang Mega 60K、Tang Console 60K）は、実機ではまだ試していません。`build` は、LUT・FF・ALU・IO・BSRAM・SSRAM・PLLA・OSCA・DSP でできた設計なら最後まで通り、gowin_pack と同じビットストリームを書きます（DSP は、gowin_pack にこのチップの DSP の処理がないので、GW5A-25A の処理を借りた gowin_pack と比べました）。DSP は、同じ配置をベンダーのツールに与えて作ったビットストリームとも比べ、9 例で設定のビットが一致しました。パッドの隣の FF は、ほかのファミリと同じく IO の中に入れます。gowin_pack にはこのチップの IO の中の FF がないので、これも同じやり方でベンダーのビットストリームと比べました。配線のモデルは nextpnr のこのチップのものと同じで、左上の空き領域で折り返す線と、それを飛び越す線があります。nextpnr にはまだこのチップの DB がないので、nextpnr の手順で作ったノードと比べて確かめました。Apicula の DB にこのチップの HCLK・CLKDIV がないので、本ツールの補助データで足しています（[doc/apicula-and-vendor-data.ja.md](doc/apicula-and-vendor-data.ja.md)）。CLKDIV と、HCLK を使う IO ロジック（OSER・IDES の 4・8・10）も通り、20 本の GCLK のピンのそれぞれを高速クロックにして、ベンダーのビットストリームと比べました。高速クロックは、IO ロジックと同じ辺の GCLK のピンから入れてください。ロジックからのクロックと、ほかの辺の HCLK からのクロックには、まだ対応していません。SerDes のハードブロック（`GTR12_QUADA` と `GTR12_UPARA`。SystemVerilog からインスタンスします）も使えます。ポートがファブリックにつながる場所はベンダーのツールで測って補助データに入れ、ベンダーの SerDes の IP の CSR ファイルは、ベンダーと同じ形でビットストリームに入れます（[doc/usage.ja.md](doc/usage.ja.md#serdesgw5at-60b)）。クアッドの入力のつながりはベンダーのビットストリームと比べました。SerDes は実機ではまだ動かしていません。`GW_JTAG` も同じように補助データで使え、設定とパッドのビットはベンダーのビットストリームと一致しました。ほかのファミリには対応していません。

## 必要なもの

- Rust（stable、edition 2024）
- **Project Apicula**（Python のパッケージ `apycula`）: チップのデータベースに使います。データベースは、
  インストールされた Apicula から実行時に読むので、このリポジトリには入っていません。探す場所は、`APYCULA_DIR`、
  `OSS_CAD_SUITE`、`~/opt/oss-cad-suite*`、`PATH` の `python3` の順です。Apicula 0.36（OSS CAD Suite 2026-11-21 に
  入っているもの、または `pip install apycula==0.36`）で確かめています。
- 任意:
  - **Yosys**（OSS CAD Suite のもの）: 検証用のスクリプトに使います。
  - `openFPGALoader`: ビットストリームの書き込みに使います。

## ビルドと使い方

```sh
cargo build --release
target/release/veryl-gowin build examples/blink      # → examples/blink/build/gowin/Top.fs
openFPGALoader -b tangnano9k examples/blink/build/gowin/Top.fs
```

設定は、プロジェクトの `Veryl.toml` の `[metadata.gowin]` に書きます:

```toml
[metadata.gowin]
top = "Top"
device = "GW1NR-LV9QN88PC6/I5"
family = "GW1N-9C"
constraints = ["constraints/tangnano9k.cst", "constraints/tangnano9k.sdc"]
# sv_sources = ["ip/foo.v"]   # SystemVerilog の IP
```

Gowin のプリミティブ（rPLL、BSRAM、OSER10 など）は、`lib/gowin` の Veryl のラッパーを通して使います。
ほかのサブコマンド:

| サブコマンド | すること |
|---|---|
| `front` | Veryl を合成前のネットリスト（Yosys JSON）にする |
| `synth` | Gowin のセルに合成する |
| `estimate` | 合成して、配置配線をせずにモジュールごとの規模と遅い経路を見積もる（[使い方](doc/usage.ja.md#配置配線をしない見積もりestimate)） |
| `pnr` | 合成済みのネットリストを配置配線する |
| `sta` | 配線済みのネットリストのタイミングを解析する |
| `pack` | 配線済みのネットリストからビットストリームを作る |
| `check-route` | 配線済みのネットリストを配線モデルで検査する |

オプションは、各サブコマンドの `--help` で確かめられます。

## 合成の例

`examples/` のいくつかの例を、既定のオプションの `veryl-gowin build` で作った結果です（2026-12-22）。
LUT は論理の LUT だけの数で、FF の前の素通しの LUT と、SSRAM に使う LUT は含めていません。最大周波数は本ツールの
タイミング解析の値で、配置のシードによって少し変わります。

| 例 | デバイス（ボード） | LUT | ALU | FF | BSRAM・DSP | 最大周波数 |
|---|---|---|---|---|---|---|
| `blink` | GW1NR-9（Tang Nano 9K） | 45 | 0 | 30 | | 119.9 MHz |
| `hdmi_hw`: HDMI に 1280x720 のカラーバー（OSER10・ELVDS） | GW1NR-9（Tang Nano 9K） | 391 | 46 | 191 | | pclk 121.8 MHz |
| `mem2r_hw`: 読み出しポートが 2 個のメモリ（BSRAM の複製） | GW1NR-9（Tang Nano 9K） | 294 | 26 | 272 | SDPB 3 | 103.2 MHz |
| `padd_hw`: DSP の前置加算器 | GW1NR-9（Tang Nano 9K） | 427 | 84 | 322 | MULT18X18 3、MULT9X9 2 | 91.5 MHz |
| `mul36_hw`: DSP の 36 ビットの乗算器 | GW1NR-9（Tang Nano 9K） | 462 | 26 | 322 | MULT36X36 2、MULTALU36X18 4 | 95.5 MHz |
| `sha256_tp20k`: 1 サイクルに SHA-256 の 1 ラウンド | GW2A-18（Tang Primer 20K） | 2323 | 646 | 1845 | | 101.2 MHz |

ほかのリポジトリの大きめの設計 2 つを、手元のコピーで作った結果です（2026-12-22）。どちらも、できたビットストリームが
合成後のネットリストと等価なことを `scripts/equiv_unpack.py` で確かめています。

| 設計 | デバイス（ボード） | LUT | ALU | FF | BSRAM・DSP・SSRAM | 最大周波数 |
|---|---|---|---|---|---|---|
| [cpu_riscv_veryl](https://github.com/ciniml/cpu_riscv_veryl): DDR3・microSD・Ethernet を使う RV32IMAC の CPU と SoC | GW2A-18（Tang Primer 20K） | 15525 | 1220 | 8566 | SDPB 27、SDPX9B 3、MULT36X36 1、SSRAM 48 | CPU のクロック 35.4 MHz |
| [ethernet_hub75](https://github.com/ciniml/fpga_samples/tree/main/eda/ethernet_hub75): RMII のイーサネットで UDP のフレームを受けて HUB75 の LED パネルに出す | GW2A-18（Tang Primer 20K） | 3118 | 314 | 1556 | SDPB 44、SSRAM 34 | sys_clk 87.5 MHz、rx_clk 122.0 MHz |

CPU は、実機で OpenSBI と Linux 5.15 がログインのプロンプトまで起動します。本ツールで通すために、上位を Veryl で
書き直しています（元は SystemVerilog）。ethernet_hub75 は、まだ実機では動かしていません。

GW5A-25A の設計を、すべて SystemVerilog のまま（`gowin.toml`）作った結果です（2026-12-28）。

| 設計 | デバイス（ボード） | LUT | ALU | FF | BSRAM・DSP | 最大周波数 |
|---|---|---|---|---|---|---|
| [display_port_typec](https://github.com/ciniml/fpga_samples/tree/main/eda/display_port_typec)（`BOARD=pmod_dp`）: Pmod の DisplayPort の基板に 4 レーン（OSER10）でテストパターンを出す。AUX・HPD を FemtoRV で制御 | GW5A-25A（Tang Primer 25K） | 9549 | 718 | 4551 | SDPB 18、pROM 1、MULT27X36 2 | clock_byte 172.1 MHz（制約 162 MHz） |

実機では、CPU が起動し、4 レーンのリンクトレーニングが通り、メインリンクのビット誤り率が公式ツールで作ったものと同じ程度
（レーンごとに 0〜0.6 エラー/秒）です。

## 検証

各段の結果を、それとは独立した基準と比べています:

- **論理合成**: Yosys を使い、フロントエンドのネットリストとの形式的な等価性と、有界モデル検査で確かめます
  （`scripts/equiv_front.sh`・`scripts/equiv_synth.sh`・`scripts/bmc_synth.sh`）。
- **フロー全体**: ビットストリームを Apicula の `gowin_unpack` で戻し、合成後のネットリストと等価であることを
  証明します（`scripts/equiv_unpack.py`）。
- **タイミング**: nextpnr のタイミング解析と比べます（`scripts/cmp_sta.py`）。
- **実機**: `examples/` の例を実機で確かめています。

`scripts/hw_bsram_be/` のスクリプトは、ビットストリームの形式を調べるために
GOWIN EDA を動かして、その出力を観察します。これらは各自でインストールした GOWIN EDA が必要です。
ツールを使うだけなら要りません。

## 文書

- [使い方](doc/usage.ja.md): プロジェクトの設定、制約、プリミティブ、推論、オプション
- [構成](doc/architecture.ja.md): 各段、クレート、各段の検証の方法
- [Apicula とベンダーのデータ](doc/apicula-and-vendor-data.ja.md): Apicula から使っているものと、それ以外の調べ方
- [GPU での配置](doc/gpu.ja.md): NVIDIA の GPU で配置する（ビルドの feature で選ぶ）

## ほかのプロジェクトとの関係

- **[Project Apicula](https://github.com/YosysHQ/apicula)**: このツールチェーンは、Apicula のチップのデータベースに
  依存しています（実行時に読みます）。ビットストリーム生成は、Apicula の `gowin_pack.py` のうち GW1N・GW2A の部分を
  Rust に移植したものです。
- **[nextpnr](https://github.com/YosysHQ/nextpnr)**: 配線グラフの規則・遅延の規則と、パッキングの規則の一部は、
  nextpnr の Gowin のアーキテクチャに沿っています。

両者のライセンスと、移植した部分の一覧は [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) にあります。

ベンダーのデータについて:

- このリポジトリには、GOWIN のソフトウェアも、そのデータファイルも、それらから作ったチップのデータベースも
  入っていません。
- ビットストリームの形式やタイミングの調べ方は、文書に記録しています。調べるときは公式ツールの出力を観察し
  （ブラックボックスのファジング）、ベンダーのバイナリの逆コンパイルはしていません。

このプロジェクトは GOWIN Semiconductor とは関係がなく、同社の承認を受けたものでもありません。

## ライセンス

次のどちらかを選べます:

- Apache License, Version 2.0（[LICENSE-APACHE](LICENSE-APACHE)）
- MIT license（[LICENSE-MIT](LICENSE-MIT)）

ほかのプロジェクトから移植した部分は、元の表示を保ちます（[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)）。
