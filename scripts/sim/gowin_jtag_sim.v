// sim_compare.py 用の GW_JTAG のモデル。出力はテストベンチの tb.jtag（毎サイクル乱数）で、gold と gate が同じ値を見る。
// 入力（tdo_er1_i・tdo_er2_i）は、インスタンスの階層名で gold 側か gate 側かを見分けて tb.tdo_g・tb.tdo_t に出し、
// テストベンチが出力ポートと同じように比べる（JTAG で読み出す値の確認）。
module GW_JTAG(output tck_o, output tdi_o, output test_logic_reset_o, output run_test_idle_er1_o,
  output run_test_idle_er2_o, output shift_dr_capture_dr_o, output update_dr_o,
  output enable_er1_o, output enable_er2_o, input tdo_er1_i, input tdo_er2_i);
  assign {enable_er2_o, enable_er1_o, update_dr_o, shift_dr_capture_dr_o, run_test_idle_er2_o,
          run_test_idle_er1_o, test_logic_reset_o, tdi_o, tck_o} = tb.jtag;
  reg is_gold;
  initial begin : side
    string p;
    p = $sformatf("%m");
    is_gold = p.substr(0, 8) == "tb.u_gold";
  end
  always @* if (is_gold) tb.tdo_g = {tdo_er2_i, tdo_er1_i}; else tb.tdo_t = {tdo_er2_i, tdo_er1_i};
endmodule
