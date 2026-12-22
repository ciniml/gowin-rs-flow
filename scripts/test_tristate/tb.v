// 3 ステートの試験: WIR・合成後のネットリスト（gold）と参照（ref.v）を、入力の全 128 通りで z も含めて比べる
module tb;
  reg en, s0, s1; reg [3:0] d;
  wire [3:0] a0, a1; wire [1:0] b0, b1, t0, t1; wire c0, c1; wire [3:0] u0, u1;
  gold g(.en(en), .s0(s0), .s1(s1), .d(d), .a(a0), .b(b0), .c(c0), .t(t0), .u(u0));
  ref  r(.en(en), .s0(s0), .s1(s1), .d(d), .a(a1), .b(b1), .c(c1), .t(t1), .u(u1));
  integer i, bad;
  // 参照が x・z のビットは比べない（z を読んだ演算の 4 値の扱いの差）
  function ueq(input [3:0] g, input [3:0] r);
    integer k; begin ueq = 1; for (k = 0; k < 4; k = k + 1) if ((r[k] === 1'b0 || r[k] === 1'b1) && g[k] !== r[k]) ueq = 0; end
  endfunction
  initial begin
    bad = 0;
    for (i = 0; i < 128; i = i + 1) begin
      {en, s0, s1, d} = i; #1;
      if (a0 !== a1 || b0 !== b1 || c0 !== c1 || t0 !== t1 || !ueq(u0, u1)) begin
        bad = bad + 1;
        if (bad < 5) $display("NG i=%0d a=%b/%b b=%b/%b c=%b/%b t=%b/%b u=%b/%b", i, a0, a1, b0, b1, c0, c1, t0, t1, u0, u1);
      end
    end
    $display("不一致 %0d / 128", bad);
  end
endmodule
