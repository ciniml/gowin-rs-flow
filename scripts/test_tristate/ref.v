// 3 ステートの試験の参照（Veryl の src/top.veryl と同じ回路を素の Verilog で書いたもの）
module ref(input en, input s0, input s1, input [3:0] d, inout [3:0] a, inout [1:0] b, inout c, output [1:0] t, output [3:0] u);
  assign a = en ? d : 4'bz;
  assign b[1] = d[0];
  assign b[0] = 1'bz;
  assign c = s0 ? d[0] : (s1 ? 1'bz : d[1]);
  assign t = en ? d[1:0] : 2'bz;
  assign u = a ^ {b, c, 1'b0};
endmodule
