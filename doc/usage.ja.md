# 使い方

[English](usage.md)

## プロジェクトの設定

`veryl-gowin` は、普通の Veryl のプロジェクトを読みます。本ツールの設定は、`Veryl.toml` の `[metadata.gowin]` に
書きます:

```toml
[metadata.gowin]
top = "Top"                                   # トップのモジュール
device = "GW2A-LV18PG256C8/I7"                # 型番（パッケージとスピードグレード）
family = "GW2A-18C"                           # Apicula のファミリ名
constraints = ["constraints/pins.cst", "constraints/timing.sdc"]
sv_sources = ["ip/crc8.v"]                    # 任意: SystemVerilog の IP
gpio_pins = ["SSPI", "READY", "DONE"]         # 任意: 普通の IO に使う兼用ピン
serdes_csr = "ip/serdes.csr"                  # 任意: SerDes の CSR ファイル（GW5AT-60B。下の SerDes を参照）
bsram_collision = "forward"                   # 任意: SDPB で書き込む前の値を正しく読む（下のメモリを参照）
```

Gowin のプリミティブを使うときは、ラッパーのライブラリを依存に足します:

```toml
[dependencies]
gowin = { path = "<このリポジトリの場所>/lib/gowin" }
```

### SystemVerilog のプロジェクト

SystemVerilog（または Verilog）で書いた設計には、Veryl のプロジェクトは要りません。プロジェクトのディレクトリに
`gowin.toml` を置き（隣に `Veryl.toml` は置かない）、同じキーを最上位に書いて、`sv_sources` にすべてのソースを
並べます:

```toml
top = "top"
device = "GW1NR-LV9QN88PC6/I5"
family = "GW1N-9C"
sv_sources = ["rtl/top.sv", "rtl/uart.sv"]
constraints = ["top.cst", "top.sdc"]
```

`build`・`synth`・`front`・`estimate` は、ソースを本ツールの SystemVerilog フロントエンドで読みます（Yosys は
要りません）。語レベルのネットリストを Veryl の設計と同じ合成にかけるので、ALU・DSP・BSRAM・SSRAM の推論も同じです。
配列は、いつも要素 1 つずつ使い、クロックの `always` のノンブロッキング代入で変数の番地に書くか、初期値だけを与えて
変数の番地で読むとき（ROM）に、メモリになります。それ以外の配列（配列で書いたシフトレジスタや、リセットで消す配列など）は
FF になります。すべてのファイルが 1 つのコンパイル単位で、あるファイルで定義したマクロは後のファイルでも使えます。
Gowin EDA と同じく、マクロ `SYNTHESIS` は定義せず、宣言より前に使った識別子も受け付けます。`$readmemh` の相対パスは、
プロジェクトのディレクトリ、ソースのファイルの隣の順に探します。`estimate --sv <ファイル>`（何度でも）なら、
プロジェクトのファイルなしで同じことをします。

読めるのは、言語のうち合成できる部分です: パラメータ（`parameter type` も）、`generate`、パッケージ、インターフェース
（modport の向きは調べません）、パックした・しない構造体・共用体・配列、列挙、関数とタスク（再帰も）、代入パターン、
ストリーム演算子、`let`、クロックのエッジの `iff`、ループ、`defparam`、初期値のための `initial`。クラスと手続きの途中のイベントは
エラーにします。遅延・アサーション・`$display` と、`// synthesis translate_off`〜`translate_on` の間は無視します。

環境変数 `VERYL_GOWIN_SV=yosys` を設定すると、代わりに Yosys で読みます（yosys-slang があればそれで、なければ
`read_verilog -sv`）。2 つのフロントエンドを比べるためのもので、自動で切り替わることはありません。

Gowin のプリミティブ（rPLL・OSER10・IOBUF・DSP など）は、そのままインスタンスできます。パラメータとポートは
`lib/gowin` のラッパーと、Yosys の Gowin のセルのライブラリのものです（宣言は本ツールに入っています）。ラッパーも、`veryl build` が出した
SystemVerilog として使えます。

例では、`veryl build` が出した SystemVerilog が Veryl のフロントエンドのネットリストと等価なことを確かめました。
合成した規模も、多くは数 % 以内でした。使えないもの: ラッチ、非同期のセットとリセットの両方を持つ FF、定数でない値の
非同期ロード、指数が定数でない `**`（底が 2 のべき乗のときを除く）。

## 制約

- **CST**: `IO_LOC`（ピン）と `IO_PORT`（IO の規格、プルアップ・プルダウン、駆動の強さなど）を読みます。
  文の終わりは `;` でも行の終わりでもかまいません。ほかの文は、警告を出して読み飛ばします。
- **外から入れる基準電圧**（GW5A。CST）: `USE_VREF_DRIVER vref_b1 E5;` でピン E5 から基準電圧 `vref_b1` を入れ、
  `IO_PORT "x" IO_TYPE=SSTL33_I VREF=vref_b1;` で SSTL・HSTL の入力がそれと比べます（Gowin EDA と同じ）。GW5AT-60B で
  Gowin EDA 1.9.12 のビットストリームと比べて確かめました。
- **内蔵の SDRAM**（SDRAM 入りの GW1NR-9。GW1NR-LV9QN88C6/I5 など。PSRAM の QN88P は除く）: Gowin EDA と同じく、
  上位のポートを `O_sdram_clk`・`O_sdram_cke`・`O_sdram_cs_n`・`O_sdram_ras_n`・`O_sdram_cas_n`・`O_sdram_wen_n`・
  `O_sdram_dqm[1:0]`・`O_sdram_addr[11:0]`・`O_sdram_ba[1:0]`・`IO_sdram_dq[15:0]` という名前にすると、`IO_LOC` なしで
  SDRAM の IO につながります（パッケージのピンではありません）。IO_TYPE は、`IO_PORT` で指定しなければ LVCMOS33 です。
  IO の位置は Apicula の `doc/sdram.md` によります。バンク 2（SDRAM の DQ の側）は Gowin EDA と同じく 3.3 V に固定なので
  （CT1136）、バンク 2 のほかの IO も 3.3 V の規格にします。
- **配置の領域**（CST）: `GROUP g = { "*u_trace_tx/u_*" };` と `GRP_LOC g R[2:18]C[40:55];` で、名前の合う論理
  （LUT・FF・ALU・MUX2_LUT・SSRAM）を矩形（複数可）の中に置きます。矩形のあとに `exclusive` を書くと、ほかの論理を
  中に置きません。パターンは `*` を使え、階層の区切りは `/` でも `.` でもかまいません。合成で論理のセルの名前は
  なくなるので、セル自身の名前（プリミティブ）か、駆動する信号の名前（FF の出力はレジスタの名前）で合わせます。
  名前のないセルは、駆動する先が全部その領域にあれば領域に入れます。名前の合う BSRAM は領域の中の BSRAM に置き
  （Gowin EDA は GRP_LOC に BSRAM を入れられません）、ほかの BSRAM は exclusive の領域に置きません。DSP・IO には
  効きません。領域の幅より
  長い ALU のチェーンは、その行の領域を端から端まで覆うなら、はみ出して置きます。
- **PLL の場所**（CST）: `INS_LOC "u_pll" R10C56;` で、rPLL のインスタンス `u_pll`（`*` が使えます）を、その
  タイルの PLL に置きます。指さなければ、空いている場所に順に置きます。GW2A-18C の上の 2 か所（R10C1・R10C56）は
  Apicula の DB で使えないことになっているので、`INS_LOC` で指したときだけ使います（Gowin EDA はそこにも置きます）。
  GW5AT-60B の PLLA は、公式ツールの名前 `PLL_T[0]`〜`PLL_R[1]` でも指せます。8 か所のうち Apicula にあるのは 3 か所で、
  残りの 5 か所は本ツールの補助データ（`scripts/gw5at60b_pll.py`）から足し、Apicula の 3 か所の後に使います。
- **SDC**: `create_clock` を読みます（`-period`、`-name`、デューティ 50% の `-waveform`（上がりの位置は警告を出して使わない）、`[get_ports …]`、
  `[get_nets …]`。階層の区切りは Gowin EDA と同じく `/` でもかまいません）。PLL・CLKDIV・CLKDIV2・DCS の出力の
  周期は、入力のクロックとパラメータから決めます。`create_generated_clock`（`-source`・`-multiply_by`・
  `-divide_by`・`-invert`。対象は `[get_pins {inst/sub/CLKOUT0}]`・`[get_ports …]`・`[get_nets …]`）で比と名前を
  与えられます。
- **関係のあるクロックをまたぐ経路**は、Gowin EDA と同じく検査します。関係のあるクロックとは、同じ `create_clock`
  のクロックから PLL・CLKDIV・CLKDIV2・1 入力の LUT（そのまま・反転）で作ったものどうしです。送り側の端から
  受け側の次の端までの間隔の最小（27 MHz → 74.25 MHz なら 37.037 / 11 = 3.367 ns）に間に合う必要があります。
  PLL の出力のクロックは、入力のクロックより決まった時間だけ遅れて届くものとします（Gowin EDA の報告から測った値:
  GW1N 0.20 ns、GW2A 1.54 ns、GW5A-25A 1.33 ns、GW5AT-60B 2.91 ns）。端の位置が決まらないもの（位相やデューティを
  変える PLL の出力、3.5 分周の CLKDIV、DCS の出力）と、源に `create_clock` のないクロックの間は検査しません。
  `set_clock_groups`（`-asynchronous`・`-exclusive`）は、別のグループのクロックどうしを切り離します。どのグループ
  にもないクロックは源と関係のあるままで、グループが 1 つだけのコマンドは、そのグループをほかのすべてのクロックから
  切り離します。グループには `create_clock`・`create_generated_clock` の名前、ネットの名前、Gowin EDA が PLL の
  出力に自動で付ける名前（`u_pll/PLLA_inst/CLKOUT0.default_gen_clk`）を書けます。
  `set_false_path -from [get_clocks …] -to [get_clocks …]`（片方は省略可）は、そのクロックの間の経路を外します。
  関係のないクロックをまたぐ経路は、一覧に出すだけで検査しません。わざと同期化してまたぐ経路には、Gowin EDA と
  同じく `set_clock_groups` が要ります。ただし Veryl の設計では、Veryl のクロック領域（`'a`・`'b` など）の違う
  クロックどうしは検査しません。Veryl では、領域をまたぐ代入は `unsafe (cdc)` の中にしか書けないからです。領域は、
  インスタンスのクロックのポートのつながりで階層をまたいでたどります。またぐ経路を検査させたいとき（入力と歩調の
  そろった PLL の出力など）は、両方のクロックを同じ領域で宣言します。見つけた領域は build の出力に出ます。
- **ほかの SDC**: `set_false_path -from [get_pins {…/Q}]`（`get_cells`・`get_regs` も）は、合う FF から出る経路を
  STA とタイミングを見た配置配線から外します。パターンは Gowin EDA の名前（階層の区切りは `/`、`*` が使えます。
  レジスタの名前の後ろの `_s<n>` と末尾の `/Q` も）で、合成したネットリストのネットの名前（別名をすべて含む）と
  比べます。両側に FF を書いたもの（`-from […] -to […]`）は、`-from` の FF から `-to` の FF への経路だけを外します。
  `report_*` は読み飛ばします。ほかのコマンド（`-to` の FF だけのものと `-through` のある `set_false_path`、
  `set_max_delay` など）は、警告を出して無視します。
- **`set_multicycle_path`**（`-setup`・`-hold`・`-start`・`-end`）は、クロックの組（`-from`・`-to` の片方か両方に
  `[get_clocks …]`。どちらもなければすべての経路）か、片側の FF（`-from` か `-to` に `[get_pins …]`・`[get_cells …]`・
  `[get_regs …]` か裸の名前。合わせ方は `set_false_path` と同じ。もう片側は書かない）、両側の FF の間の経路に使えます。SDC の決まりどおり、
  `-setup N` は受け側のクロック（`-start` なら送り側）の N − 1 周期あとの端でセットアップを検査し、ホールドの検査も
  一緒にずれるので、普通は `-hold N−1` と組にします。FF の `-from` では、周期は送り側のクロックのものです。最大周波数は、
  経路の遅延を倍率で割って出します。`-through` と、FF とクロックを混ぜたものは扱いません。配置は倍率を見ません。

クロックの制約は、合成の方針にも使います。どのクロックにも余裕があれば小ささを優先し、そうでなければ速さを
優先します（下の `--area`・`--speed` も参照）。

## プリミティブ

`lib/gowin` の Veryl のラッパー（`gowin::rPLL`、`gowin::OSER10` など）をインスタンスします。ラッパーの本体は空で、
本ツールが Gowin のセルにします。

| 種類 | プリミティブ |
|---|---|
| クロック | `rPLL`、`PLLA`（GW5A。動的な位相の調整は `DYN_DPA_EN` で使え、ほかの動的な設定は未対応）、`OSCA`（GW5A。OSCOUT = 210 MHz / FREQ_DIV で、STA はこの周期を使います）、`CLKDIV`、`CLKDIV2`（GW5AT-60B）、`DCS`（GW1N。論理の DCS 1 個を、クロックが通る象限のスパインごとのハードウェアの DCS にします）、`DHCE`（`CEN` を 0 につないだものは素通しの線にします。`CEN` を信号にしたものは GW5AT-60B だけで、IO ロジックの FCLK と CLKDIV に行くクロックに使えます。論理の DHCE 1 個を、クロックが通る HCLK ごとのハードウェアの DHCE にし、クロックをその HCLK の線に載せます。`CEN` を信号にした DHCE を通る FCLK の IO ロジックは、FCLK を止めている間にリセットを解く形とみなし、リセットの到着と FCLK の周期の関係は調べません。代わりに、複数の DHCE に届く `CEN` の到着のばらつきを報告します） |
| IO ロジック | `OSER4`、`OSER8`、`OSER10`、`ODDR`、`IDES4`、`IDES8`、`IDES10`、`IDDR`、`IODELAY`（入力・出力、固定の遅延。GW1N・GW2A・GW5AT-60B。GW5AT-60B は DLYSTEP の動的な遅延も。入力の遅延は IDES・IDDR に入れるときだけ） |
| 差動 IO | `ELVDS_OBUF`、`TLVDS_OBUF`、`ELVDS_IBUF`、`TLVDS_IBUF`、`ELVDS_IOBUF`、`TLVDS_IOBUF`（`IO`・`IOB` はトップの inout ポートに直接つなぐ） |
| メモリ | `SDPB`、`pROM`（推論するメモリにはラッパーは要りません。下を参照） |
| DSP | `MULTALU18X18`、`MULTADDALU18X18`（乗算は推論します）。GW5A: `MULT12X12`、`MULTALU27X18`、`MULTADDALU12X12`、`MULT27X36`（演算子の鎖 CASO → CASI と、MULTALU27X18 の A の入力のシフトの鎖 SOA → SIA は、続いた DSP のタイルに置きます。乗算は推論します） |
| JTAG | `GW_JTAG`、`JtagDr`（ユーザーの JTAG 命令で読み書きできるデータレジスタ） |

### SerDes（GW5AT-60B）

SerDes のクアッドは、Gowin EDA と同じプリミティブ `GTR12_QUADA` と `GTR12_UPARA` を SystemVerilog からインスタンスして
使います（SystemVerilog のプロジェクトか、`examples/sv_ip` のように Veryl のラッパーをつけた `sv_sources`）。
Veryl のラッパーはありません。数百あるポートを Veryl ではすべてつながないといけないためです。

- Gowin EDA の決まりどおりにつないでください。クアッドの `FABRIC_CM_LIFE_CLK_O` を、クアッドの `CK_AHB_I` と
  `GTR12_UPARA` の `UPAR_CLK` につなぎ、`AHB_RSTN` と `AHB_RSTN_O`、`TEST_DEC_EN` と `QUAD_CFG_TEST_DEC_EN` を
  それぞれつなぎます。後の 2 組はチップの中でつながっていて、配線しません。つないでいない入力は、Gowin EDA と
  同じく 0 にします。
- クアッドの静的な設定は、Gowin EDA の SerDes の IP が出す CSR ファイル（`serdes.csr`。`upar_write_driver(アドレス,値)`
  の行）です。`serdes_csr` で指定すると、Gowin EDA と同じ形・同じ場所でビットストリームに書き込みを入れます。
  指定しなければ CSR の書き込みはなく、`GTR12_UPARA` から回路がレジスタを書けます。
- 対応していないもの: `GTR12_PMACA` とほかの GTR12 の種類、`CLK_VIQ_I`・`QUAD_PCIE_CLK`・`PCIE_DIV2_REG`・
  `PCIE_DIV4_REG`・`PMAC_LN_RSTN` をロジックから駆動すること（定数にしかできません）、出力の `AHB_CLK_O`・
  `CKP_MIPI_*`・`CKN_MIPI_*` を使うこと（Gowin EDA の IP のように、どこにも行かない配線につなぐのはかまいません）。
  レーンと基準クロックのピン（`LN0_RXP_I`、`LN0_TXP_O`、`REFCLKP0_I` など）は専用のパッドです。つながないか、
  Gowin EDA の IP と同じく入力を 0 にしてください。Gowin EDA の暗号化された SerDes の IP（UPAR のアービタなど）は使えません。

### GW_JTAG（GW5AT-60B）

`GW_JTAG` は、Gowin EDA のポート（SystemVerilog。`tck_pad_i`・`tms_pad_i`・`tdi_pad_i`・`tdo_pad_o` つき）でも、
`lib/gowin` のラッパーのポート（パッドのポートなし）でもインスタンスできます。

- パッドのポートは JTAG の専用ピンです。上位のポートに直接か、IBUF・OBUF を挟んでつなぎます（IBUF・OBUF は外し、
  ピンに `IO_LOC` は要りません）。つないだときは、ピンの IO を Gowin EDA と同じに設定します。TCK・TMS・TDI のパッドを
  ロジックでも読むときは、そのピンからファブリックへのワイヤから受けます。
- `pause_dr_o` はファブリックへのワイヤがありません（Gowin EDA も配線しません）。つないだロジックは 1 を読みます
  （警告を出します）。
- `tck_o` は普通の配線で運びます。Gowin EDA は、Apicula の DB にない経路でグローバルクロックに載せます。

## 推論するもの

- **算術**: 加算・減算・比較は、LUT より小さいか速いときに ALU のチェーンにします。
- **乗算**: `*` を MULT9X9・MULT18X18・MULT36X36 にします。設計が許せば、前置加算器とレジスタも取り込みます。
  GW5A では MULT12X12・MULTALU27X18 にし（広い積は 26 × 17 ビットずつに分け、ALU で足します）、前後の FF を
  AREG・BREG・DREG と PREG・OREG に取り込みます。`(p ± q) * z`（p・q が符号付きで 26 ビット、z が 18 ビットまで）は
  前置加算器を使います。積が 1 つで MULTALU27X18 に収まる和（`a * b ± c`、`acc += a * b`、消去つきの累算も）は、
  その C の入力と累算を使います。符号付き 12 × 12 ビットに収まる積ちょうど 2 つの和（`a * b ± c * d`、累算も）は
  MULTADDALU12X12 にします。そのほかの、MULTALU27X18 に収まる積 2 つ以上の和は、MULTALU27X18 の鎖（CASO → CASI。
  続いた DSP のタイルに置き、累算は最後の DSP で行います）にします。符号付き 27 × 36 ビットに収まり、ほかの組み方だと
  2 タイル以上かかる積は MULT27X36（続いた 2 タイル）にします。
- **メモリ**: `always_ff` で書く配列を、大きさと読み方に応じて BSRAM（SP・SDPB。読み出しの番地と出力のレジスタを
  取り込みます）、SSRAM（RAM16SDP4）、FF のどれかにします。512 ビットまでのメモリは SSRAM を優先します。
  SSRAM のタイルがないデバイス（GW1NS-4）では FF にします。
  読み書きのクロックが同じ SDPB で、同じ番地への読み書きが同時に起きたときの出力は決まりません（UG285）。既定では
  Gowin EDA と同じく何も足さないので、書き込む前の値を読むはずの読み出しは、そのとき値が決まりません。
  `bsram_collision = "forward"` にすると、Yosys と同じく書き込みを 1 クロック遅らせ、同じ番地なら書き込みの値を
  出力に回します（データ 1 ビットに FF 2 個ほど）。書き込む値を読む読み出しは、常に回し込みます。
- **定数の表**: 初期値のある読み出し専用の配列は、pROM か論理にします。
- 読み出しポートがブロックの持つ数より多いメモリは、複製します。
- **リセット**: `always_ff` の中で `if_reset` が書かない変数（またはそのビット）は、SystemVerilog と同じく、
  リセットの間は値を保ちます。リセットのない FF にし、リセットの間は値を止めます。

## `build` のオプション

| オプション | 意味 |
|---|---|
| `--top <名前>` | トップのモジュールを変える |
| `-o <ファイル>` | 出力（既定は `<dir>/build/gowin/<top>.fs`） |
| `--tries <n>` | シードを変えて `n` 通りを並行して配置配線し、タイミングのいちばん良いものを使う（既定 8） |
| `--route <n>` | 配置したシードのうち、見積もりのタイミングが良い `n` 個だけを配線する（既定は全部）。使える結果が出なければ、次の `n` 個へ進む |
| `--seed <n>` | 最初のシード |
| `--gpu` | 配置の LC の移動を NVIDIA の GPU で試す（feature `gpu` を付けたビルドだけ。[GPU での配置](gpu.ja.md)） |
| `--fast` | 配置の探索を減らす（大きな設計で 1〜2 割速く、最大周波数は平均 1〜2% 下がる） |
| `--area` | 速さより LUT の少なさを優先する |
| `--speed` | クロックの制約に余裕があっても、速さを優先する |
| `--no-io-ff` | パッドの隣の FF を IO の中に入れない |
| `--no-replicate` | タイミングを満たさないとき、違反の経路の上のファンアウトの大きいネットの元のセルを複製して配置配線をやり直すことをしない。複製のあとの配置は、前の配置から始めて（写しはつながる先の重心へ）、低い温度で短く焼きなます。複製の前より良くならないか、制約に届かず最初の配置配線が 120 秒以下なら、最初からも配置して良い方を使う |

ほかのサブコマンド（`front`、`synth`、`pnr`、`sta`、`pack`、`check-route`）は、それぞれ 1 段だけを行います。
`--help` を参照してください。

## 配置配線をしない見積もり（`estimate`）

`veryl-gowin estimate [dir]` は、`build` と同じくプロジェクトを合成し、数秒から数十秒で次を出します。

- 設計全体と、モジュールのインスタンスごと（下位を含む）のセルの数（LUT、MUX2、ALU、FF、SSRAM、BSRAM、DSP）
- クロックごとの最大周波数と、遅い経路（LUT の段数と、始点・終点の信号）
- LUT の段数がいちばん多い経路

ピンを割り当てないので、どのモジュールでもトップにできます（`--top`）。そのときポートは制約しません。デバイスは
Apicula の DB にあれば使えます。

| オプション | 意味 |
|---|---|
| `--top <名前>` | 合成するモジュール |
| `--sv <ファイル>` | dir のプロジェクトの代わりに、この SystemVerilog のファイルを読む（何度でも。[SystemVerilog のプロジェクト](#systemverilog-のプロジェクト)） |
| `-d <ファミリ>`、`--device <型番>` | `[metadata.gowin]` の代わりのデバイスと型番（速度グレード） |
| `--mhz <f>` | SDC で制約していないクロックの周波数。合成もこれを目標にする |
| `--paths <n>` | 表示する遅い経路の数（既定 10。終点の信号ごとに 1 本） |
| `--area`、`--speed` | `build` と同じ |
| `-o <ファイル>` | 合成したネットリストも書き出す |

規模は `build` と同じです。モジュールごとの内訳は推定です。合成後のセルには階層が残らないので、セルは駆動する信号の
モジュールに数え、名前のない論理は、それを使うモジュールの共通の親に数えます。タイミングは配線後と同じ解析に、
配置配線した例に合わせたファンアウトごとの配線の遅延を入れたものです（LUT の入力は、配線で重要な信号が入るいちばん
速いピンとして計算します）。GW1N-9C・GW2A-18C・GW5A-25A の配置配線した 61 例では、見積もりの最大周波数は配置配線後の
0.98 倍（中央値）で、49 例が −20%〜+25% に入りました。とても小さい設計は遅め（0.6 倍まで）、GW1N の DSP や幅の広い
マルチプレクサの多い設計は速め（1.7 倍まで）に出ます（配置で配線が長くなるため）。

## 環境変数

| 変数 | 意味 |
|---|---|
| `APYCULA_DIR` | インストールした `apycula` パッケージの場所 |
| `OSS_CAD_SUITE` | OSS CAD Suite の場所（Apicula と、`VERYL_GOWIN_SV=yosys` のときの Yosys を探すのに使う） |
| `YOSYS` | Yosys の実行ファイル（`VERYL_GOWIN_SV=yosys` のときだけ使う） |
| `VERYL_GOWIN_SV` | `yosys` なら、SystemVerilog を組み込みのフロントエンドでなく Yosys で読む（比較用） |
| `GOWIN_LOG` | 情報のメッセージも出す（値は何でもよい。`debug` ならデバッグのメッセージも） |
| `GOWIN_ROUTE_DUMP` | 配線が混雑を解けずにあきらめるとき、取り合っているノードと、それを使うネットを出す（値は何でもよい） |
| `GOWIN_SYNTH_OPTS`、`GOWIN_PLACE_OPTS`、`GOWIN_ROUTE_OPTS` | 試験用の調整（例: `GOWIN_SYNTH_OPTS="ssram=0,dsp=0"`） |

## 制限

- GW5A-25A の PLLA のクロック入力: CLKIN が PLL の専用入力のピン（ピンの機能名が `xPLLn_T_INm`・`LPLL1_C_IN1` のものと、その対の T 側の IOB12A）から直接来ていれば、`INS_LOC` のない PLLA はその PLL に置き、専用の入力を使います（公式ツールと同じ）。この表は、ピンごとに公式ツールでビルドして測ったものです。それ以外は、グローバルのクロック網を通します。`INS_LOC` のないほかの PLLA は、空いている PLL のうち中央の列のもの（上、次に下）を、四隅のものより先に使います。Primer 25K の DisplayPort のデザインで、シリアルのクロックの PLL を R1C46 に置くと動き、R1C1・R1C92 ではリンクを保てなかったためです。
- ファミリ: GW1N-9C、GW2A-18/18C、GW1NS-4。GW1NS-4 の PLLVR には、まだ対応していません。GW5A-25A は、LUT・FF・ALU・IO・BSRAM・PLLA・OSCA・IO ロジック・CLKDIV と、DSP（インスタンスしたものと、`*` から推論したもの）なら `build` が通ります（パッドの隣の FF は、ほかのファミリと同じく IO の中に入れます。GW5A には GW_JTAG がありません。DB に遅延がないので、STA は IO ロジックと DSP を調べません）。`pack` は nextpnr で配置配線したネットリストも扱えます。入力だけのバンクの BANK_VCCIO は、ほかのファミリと同じく IO の規格の電圧にします（gowin_pack は 1.2 V）。GW5AT-60B は、LUT・FF・ALU・IO・BSRAM・SSRAM・PLLA・OSCA・DSP なら `build` が通ります（DSP は GW5A-25A と同じ。Apicula の DB に DSP のタイルの種類がないので、DSP の BEL があるタイルを使います。パッドの隣の FF は IO の中に入れます）。CLKDIV・CLKDIV2 と HCLK を使う IO ロジックも通ります（Apicula の DB に HCLK がないので、本ツールの HCLK の補助データを使います。高速クロックは、同じ辺の GCLK のピンからと、ほかの辺の GCLK のピンから HCLK の間の橋を通って（HCLK 0 → 3 → 4 → 1 → 2 と 2 → 1 → 4 → 3 → 0 の向きの鎖）と、PLL やロジックからグローバル網か一般配線を通って HCLK の入口（L2HCLK）から。J16・L6・M17 のピンは、Apicula の DB に IO ロジックのピンがないので、IO ロジックなしの IO だけに使えます）。SerDes のクアッド（`GTR12_QUADA`・`GTR12_UPARA`）と `GW_JTAG` も、本ツールの補助データで使えます（実機では未確認）。入力だけのバンクは GW5A-25A と同じ扱いです。
- SDC: `create_clock`・`create_generated_clock`・`set_clock_groups` と、`set_false_path`・`set_multicycle_path` の一部だけです（`set_max_delay`・入出力の遅延はありません）。タイミングを見た配置配線は、関係のあるクロックをまたぐ経路も詰めます（重要度は、端の間隔に対する必要な間隔の割合）。
