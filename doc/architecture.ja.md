# 構成

[English](architecture.md)

```text
Veryl のソース
  │  veryl-analyzer（elaborate 済みの IR）
  ▼
gowin-front ──▶ WIR（語レベルのネットリスト）       ◀── gowin-sv（SystemVerilog、任意）
  │
  ▼
gowin-synth ──▶ Gowin のセル（LUT1〜4、MUX2_LUT5〜8、ALU、DFF 系、BSRAM、SSRAM、DSP、IO、IO ロジック、PLL）
  │
  ▼
gowin-place ──▶ パッキングと配置                   ◀── gowin-chipdb（Apicula のデータベースを実行時に読む）
  │
  ▼
gowin-route ──▶ 配線
  │
  ├──▶ gowin-sta    静的タイミング解析（複数のシードの結果から最良のものを選ぶ）
  ▼
gowin-bitgen ──▶ .fs のビットストリーム
```

段と段の間のネットリストは、Yosys JSON で書き出せます。合成したネットリストは nextpnr-himbaechel で配置配線
できます。逆に、nextpnr が配置配線したネットリストは `veryl-gowin pack` でビットストリームにできます。
こうした交換点を使い、各段を既存のオープンソースのフローと突き合わせて確かめてきました。

## クレート

| クレート | 役割 |
|---|---|
| `wir` | 語レベルのネットリスト（値がネットの束のセル）。Yosys JSON の読み書き |
| `gowin-front` | Veryl の解析器の elaborate 済みの IR を WIR にする: 式、`always_ff`・`always_comb`、メモリ、インスタンス、プリミティブのラッパー |
| `gowin-sv` | SystemVerilog のフロントエンド: 前処理、構文解析、階層の展開、手続きの記号実行による WIR への変換 |
| `gowin-synth` | 論理合成: IO バッファ、クロックイネーブル、メモリの割り当て、乗算と DSP のレジスタ、FF の最適化、ALU のチェーン、AIG による LUT マップ |
| `gowin-chipdb` | Apicula のチップのデータベースを読み、配線グラフ・BEL・ヒューズの表を作る |
| `gowin-place` | パッキング（LUT＋FF、ALU のチェーン、幅の広いマルチプレクサ、SSRAM、BSRAM、DSP、IO と IO ロジック）と焼きなましの配置 |
| `gowin-route` | PathFinder の配線、グローバルクロック網、長配線 |
| `gowin-sta` | Apicula の遅延の表を使う、クロックごとの静的タイミング解析 |
| `gowin-bitgen` | セルと配線ごとのヒューズと、ビットストリームのファイル |
| `veryl-gowin` | 各段をつなぐコマンドラインのツール |

## 論理合成

1. トップのポートに IO バッファを入れます。
2. FF の前の「保持」のマルチプレクサをクロックイネーブルに、定数を選ぶマルチプレクサを同期リセットにします。
3. メモリを BSRAM・SSRAM・FF に割り当てます。BSRAM には、読み出しの番地と出力のレジスタを取り込みます。
4. 乗算を DSP に割り当て、前後のレジスタを取り込みます。
5. 値の変わらない FF を、候補の FF をまとめて帰納法で証明して消します。同じ FF はまとめます。
6. 加算・減算・比較は、LUT より小さくなるときに ALU のチェーンにします。
7. 残りの論理を AIG にして、LUT4 と MUX2_LUT5〜8 に割り当てます。割り当てには、構造の選択肢を持つカットの
   列挙、面積の回復、ALU・SSRAM・DSP を通る経路も含む遅延のモデルを使います。どのクロックの制約にも余裕が
   あれば、小ささを優先します。

## 配置配線

- 配置は、パッキングした単位の焼きなましで、費用は配線の外接矩形の半周長です。温度の調整は VPR と同じ方式です。
  単位が 3000 以上の設計では、先に大域配置（配線長の 2 乗の和を小さくし、再帰的な 2 分割で広げる。SimPL に近い方式）をして、
  近くの空いた場所に置いてから、低い温度・狭い範囲で焼きなまします。これがないと、大きな設計がチップ全面に薄く広がりました。
- 配線は、Apicula のデータベースから作った配線グラフの上の PathFinder です。クロックはグローバル網に載せます。
  ファンアウトの大きいネットの一部は、長配線に載せます。GW2A-18 では複数の IO ロジックのリセットに届くネット、GW5AT-60B では
  ファンアウト 64 以上で、いちばん遠い終点が空いた入口よりずっと遠いネットを 8 本まで。
- 複数のシードで並行して配置配線し、タイミングのいちばん良い結果を使います。
  それでもタイミングを満たさなければ、余裕が 0.5 ns 未満の経路の上の、ファンアウト 16 以上のネットの元のセル（LUT・FF）を複製し、
  配置で近い行き先の組ごとに写しをつないで、配置配線をやり直します。良い方の結果を使います。

## 検証

| 対象 | 方法 |
|---|---|
| フロントエンド | Veryl が出す SystemVerilog を Yosys で読んだものとの、形式的な等価性（`scripts/equiv_front.sh`） |
| SystemVerilog のフロントエンド | 同じソースを Yosys（yosys-slang）で読んだネットリスト（`VERYL_GOWIN_SV=yosys`）との、有界モデル検査・レジスタごとの等価性・乱数シミュレーション |
| 論理合成 | フロントエンドのネットリストと合成後のネットリストの、等価性と有界モデル検査（`scripts/equiv_synth.sh`、`scripts/bmc_synth.sh`） |
| 配線 | `veryl-gowin check-route` で、配線のすべての経路を配線モデルで検査 |
| パッキング | `scripts/check_pack.py` で、配置済みのネットリストのパッキングの規則を検査 |
| ビットストリーム | Apicula の `gowin_unpack` でネットリストに戻し、合成後のネットリストと等価であることを証明（`scripts/equiv_unpack.py`） |
| ビットストリーム生成 | 同じ配置配線済みのネットリストから Apicula の `gowin_pack` が作るものと、バイト単位で比較（`scripts/cmp_bitgen.sh`） |
| タイミング | nextpnr のタイミング解析と、到着時刻を比較（`scripts/cmp_sta.py`） |
| 実機 | `*_hw`・`*_tp20k` の例が、Tang Nano 9K・Tang Nano 20K・Tang Primer 20K の上で自己検査をする |
