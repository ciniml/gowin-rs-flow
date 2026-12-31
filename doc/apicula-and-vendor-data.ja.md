# Apicula とベンダーのデータ

[English](apicula-and-vendor-data.md)

## Project Apicula から使っているもの

- **チップのデータベース（実行時に読む）**: `gowin-chipdb` が、手元にインストールされた `apycula` パッケージの
  `<family>.msgpack.xz` と `attrids.py` を読みます。探す場所は、`APYCULA_DIR`、`OSS_CAD_SUITE`、
  `~/opt/oss-cad-suite*`、`PATH` の `python3` の順です。このリポジトリには、データベースは入っていません
  （例外は、下の補助データだけです）。Apicula 0.36（OSS CAD Suite 2026-11-21 に入っている開発版と、PyPI の版。例のビットストリームはどちらでも同じ）で
  確かめています。データベースの形式は
  安定したインターフェースではないので、ほかの版では読めないことがあります。
- **Rust に移植したコード**: ビットストリーム生成は、`gowin_pack.py` と `bslib.py` のうち GW1N・GW2A の部分の移植です。
  配線グラフの規則・遅延の規則と、パッキングの規則の一部は、nextpnr の Gowin のアーキテクチャに沿っています。
  移植した部分の一覧と、MIT（Apicula）・ISC（nextpnr）の表示は [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)
  にあります。
- **検証の基準のツール**: 検証用のスクリプトで、`gowin_unpack` と `gowin_pack` を使います。

## このプロジェクトが自分で調べたもの

いくつかの機能には、Apicula のデータベースにない知識が要りました。たとえば次のものです:

- IO の中の FF のヒューズ
- GW2A-18 と GW5AT-60B の長配線の網（GW5AT-60B では入口、中心のクロスバーとそれを有効にするヒューズ、スパインのタップ）
- 実機での BSRAM のバイトイネーブルと、DSP のクロックイネーブルの動き
- IO ロジックへのリセットの到着の時刻

これらは、次の方法だけで調べました:

- **ベンダーのツールの出力の観察**: 小さなデザインを GOWIN EDA で作り、できたビットストリームを比べる
  （ブラックボックスのファジング。Project X-Ray・Project Trellis や、Apicula 自身のファザーと同じ方法）。
- **実機での測定**: JTAG と UART で、メモリの中身や信号を読み出す。

このプロジェクトは、ベンダーのソフトウェアの逆コンパイル・逆アセンブル・改変をしていません。ベンダーの暗号化された
ファイルの解読もしていません。ベンダーのソフトウェアやデータファイルも配布していません。調べた結果は、事実
（ヒューズの位置、タイミングの値）としてソースのコメントに記録しています。


## 補助データ

Apicula の GW5AT-60B のデータベースには、HCLK と CLKDIV がありません。本ツールは
`crates/gowin-chipdb/data/gw5at60b_hclk.json` を組み込み、データベースを読むときに足します。中身は、HCLK の
スイッチ（PIP とヒューズの位置）、それを GCLK のピン・IO ロジック・グローバルクロックにつなぐ線、CLKDIV の場所、
IO がどの HCLK を使うかです。

- PIP とヒューズの位置は、ベンダーの `GW5AT-60B.fse`（Apicula がデータベースを作るのと同じファイル）の HCLK の表
  （wire の表 48）から取りました。表の並びは GW5A-25A と同じなので、線の名前は Apicula の GW5A-25A のデータベースに
  合わせています。
- 表にないものは、ベンダーのビットストリームで測りました。20 本の GCLK のピンと各辺について、小さなデザイン
  （IDES4 と CLKDIV）をベンダーのツールに通し、ビットストリームを比べました。ロジックからの入口（L2HCLK）は、各辺で
  FF の出力を 4 つの OSER4 の FCLK に入れて、HCLK の間の橋は、10 本の GCLK のピンからほかの 4 辺の OSER4 を動かして
  測りました。
- `scripts/gw5at60b_hclk.py` で、GOWIN EDA（`--ide` か `GOWIN_IDE`）と Apicula から作り直せます。`.fse` の読み方は
  Apicula の `fse_parser` に沿っています。

SerDes のブロック（`GTR12_QUADA`・`GTR12_UPARA`）も Apicula の DB にありません。ポートがファブリックにつながる場所
（ポートのビットごとに、使うタイルとワイヤ）を `crates/gowin-chipdb/data/gw5at60b_gtr.json` に持ち、同じように
プログラムに組み込んで、読み込むときに足します。

- ベンダーのツールに普通の試験の回路を通して測りました。10 個の回路で、入力のビットをそれぞれ自分の番号の 1 ビット
  に従って 0 か 1 にし、さらに 20 個の回路で、出力のビットを同じやり方で FF で受けるか受けないかにしました（確かめの
  ために反転したものも）。ベンダーの配線を Apicula の DB で読み、ワイヤからドライバまでたどりました。ベンダーの
  バイナリや暗号化された IP は読んでいません。
- `scripts/gw5at60b_gtr.py` で、試験の回路を作り、GOWIN EDA に通して、ファイルを作り直せます。

`GW_JTAG` もこのチップの Apicula の DB にありません。ポートがファブリックにつながる場所、設定のビットのタイル、
JTAG のピンからファブリックへのワイヤ、そのピンに Gowin EDA が立てる IO のビット（2 本は Apicula の DB に IO が
ありません）を `crates/gowin-chipdb/data/gw5at60b_jtag.json` に持ちます。

- ワイヤは、ベンダーの `.dat` の `JtagIns`・`JtagOuts` の表を Apicula の `dat_parser` で読んだものです。タイルと
  ビットは SerDes と同じく普通の試験の回路で測りました（出力を 2 進の番号に従って FF で受ける回路と、GW_JTAG と
  そのパッドのあるなしでのビットストリームの比較）。
- `scripts/gw5at60b_jtag.py` で、試験の回路を作り、GOWIN EDA に通して、ファイルを作り直せます。

## 利用者への注意

- このツールを使うのに要るのは Apicula で、GOWIN EDA は要りません。Apicula は、GOWIN EDA のデータファイルから
  データベースを作っています。その方法は Apicula の文書を参照してください。
- GOWIN EDA を自分で動かす場合（`scripts/hw_bsram_be/` のスクリプトなど）は、その使用許諾契約に従ってください。
- GOWIN とデバイスの名前は、その所有者の商標です。このプロジェクトは GOWIN Semiconductor とは関係がなく、同社の
  承認を受けたものでもありません。
- この文書は法的な助言ではありません。
