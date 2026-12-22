// 1 のビットの数（組合せ回路）。sv_ip の例で Yosys に合成させる IP。
module popcount #(
    parameter W = 32
) (
    input      [W-1:0]         a,
    output reg [$clog2(W+1)-1:0] n
);
    integer i;
    always @* begin
        n = 0;
        for (i = 0; i < W; i = i + 1)
            n = n + a[i];
    end
endmodule
