# Tang Nano 9K の 27 MHz 発振器
create_clock -name i_clk -period 37.037 [get_ports {i_clk}]
# 27 MHz と PLL の出力（clk_b）の間は、同期化してまたぐ（要求・応答の受け渡し）
set_clock_groups -asynchronous -group [get_clocks {i_clk}]
