// CRC-8（多項式 POLY、MSB ファースト、1 クロックに 1 バイト）。sv_ip の例で Yosys に合成させる IP。
// veryl-gowin のフロントエンドが扱えない function と for を使っている。
module crc8 #(
    parameter [7:0] POLY = 8'h07,
    parameter [7:0] INIT = 8'h00
) (
    input            clk,
    input            rst_n,
    input            en,
    input      [7:0] din,
    output reg [7:0] crc
);
    function [7:0] step(input [7:0] c, input [7:0] d);
        integer i;
        reg [7:0] x;
        begin
            x = c ^ d;
            for (i = 0; i < 8; i = i + 1)
                x = x[7] ? ((x << 1) ^ POLY) : (x << 1);
            step = x;
        end
    endfunction

    always @(posedge clk or negedge rst_n)
        if (!rst_n) crc <= INIT;
        else if (en) crc <= step(crc, din);
endmodule
