// 遅延線（メモリ 1 個。同じ番地に書きながら、書く前の値を読む）。sv_ip の例で Yosys に合成させる IP。
// dout は din の 2**AW + 1 クロック前の値（書き始めてから 2**AW クロックの間は不定）。
// veryl-gowin は Yosys に `memory -nomap` までを任せ、残ったメモリ（$mem_v2）を取り込んで BSRAM（SP）にする。
module delay_line #(
    parameter W  = 16,
    parameter AW = 9
) (
    input              clk,
    input              rst_n,
    input      [W-1:0] din,
    output reg [W-1:0] dout
);
    reg [W-1:0] mem [0:(1<<AW)-1];
    reg [AW-1:0] ptr;

    always @(posedge clk) begin
        mem[ptr] <= din;
        dout <= mem[ptr];
    end

    always @(posedge clk or negedge rst_n)
        if (!rst_n) ptr <= 0;
        else ptr <= ptr + 1;
endmodule
