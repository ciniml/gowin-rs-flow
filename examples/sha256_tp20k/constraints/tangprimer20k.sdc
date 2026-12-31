# Tang Primer 20K の 27 MHz 発振器
create_clock -name i_clk -period 37.037 [get_ports {i_clk}]
# 27 MHz と PLL の出力（clk）の間は、周波数の実測の同期化だけ
set_clock_groups -asynchronous -group [get_clocks {i_clk}]
