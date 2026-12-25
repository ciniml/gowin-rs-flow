// Gowin のプリミティブの宣言（中身なし）。scripts/gen_prim_stubs.py で lib/gowin のラッパーから作った。手で直さない。
// SV のプロジェクトを Yosys で読むときに、パラメータとポートの向きを知らせるために使う（crates/veryl-gowin/src/svfront.rs）。

module CLKDIV #(
    parameter DIV_MODE = "2",
    parameter GSREN = "false"
) (
    output CLKOUT,
    input CALIB,
    input HCLKIN,
    input RESETN
);
endmodule

module ELVDS_IBUF (
    output O,
    input I,
    input IB
);
endmodule

module ELVDS_OBUF (
    output O,
    output OB,
    input I
);
endmodule

module GW_JTAG (
    output tck_o,
    output tdi_o,
    output test_logic_reset_o,
    output run_test_idle_er1_o,
    output run_test_idle_er2_o,
    output shift_dr_capture_dr_o,
    output update_dr_o,
    output enable_er1_o,
    output enable_er2_o,
    input tdo_er1_i,
    input tdo_er2_i
);
endmodule

module IDDR #(
    parameter Q0_INIT = 0,
    parameter Q1_INIT = 0
) (
    output Q0,
    output Q1,
    input D,
    input CLK
);
endmodule

module IDES10 #(
    parameter GSREN = "false",
    parameter LSREN = "true"
) (
    output Q0,
    output Q1,
    output Q2,
    output Q3,
    output Q4,
    output Q5,
    output Q6,
    output Q7,
    output Q8,
    output Q9,
    input D,
    input CALIB,
    input PCLK,
    input FCLK,
    input RESET
);
endmodule

module IDES4 #(
    parameter GSREN = "false",
    parameter LSREN = "true"
) (
    output Q0,
    output Q1,
    output Q2,
    output Q3,
    input D,
    input CALIB,
    input PCLK,
    input FCLK,
    input RESET
);
endmodule

module IDES8 #(
    parameter GSREN = "false",
    parameter LSREN = "true"
) (
    output Q0,
    output Q1,
    output Q2,
    output Q3,
    output Q4,
    output Q5,
    output Q6,
    output Q7,
    input D,
    input CALIB,
    input PCLK,
    input FCLK,
    input RESET
);
endmodule

module IODELAY #(
    parameter C_STATIC_DLY = 0
) (
    input DI,
    input SDTAP,
    input SETN,
    input VALUE,
    output DF,
    output DO
);
endmodule

module MULT12X12 #(
    parameter AREG_CLK = "BYPASS",
    parameter AREG_CE = "CE0",
    parameter AREG_RESET = "RESET0",
    parameter BREG_CLK = "BYPASS",
    parameter BREG_CE = "CE0",
    parameter BREG_RESET = "RESET0",
    parameter PREG_CLK = "BYPASS",
    parameter PREG_CE = "CE0",
    parameter PREG_RESET = "RESET0",
    parameter OREG_CLK = "BYPASS",
    parameter OREG_CE = "CE0",
    parameter OREG_RESET = "RESET0",
    parameter MULT_RESET_MODE = "SYNC"
) (
    output [24-1:0] DOUT,
    input [12-1:0] A,
    input [12-1:0] B,
    input [2-1:0] CLK,
    input [2-1:0] CE,
    input [2-1:0] RESET
);
endmodule

module MULT27X36 #(
    parameter AREG_CLK = "BYPASS",
    parameter AREG_CE = "CE0",
    parameter AREG_RESET = "RESET0",
    parameter BREG_CLK = "BYPASS",
    parameter BREG_CE = "CE0",
    parameter BREG_RESET = "RESET0",
    parameter DREG_CLK = "BYPASS",
    parameter DREG_CE = "CE0",
    parameter DREG_RESET = "RESET0",
    parameter PADDSUB_IREG_CLK = "BYPASS",
    parameter PADDSUB_IREG_CE = "CE0",
    parameter PADDSUB_IREG_RESET = "RESET0",
    parameter PREG_CLK = "BYPASS",
    parameter PREG_CE = "CE0",
    parameter PREG_RESET = "RESET0",
    parameter PSEL_IREG_CLK = "BYPASS",
    parameter PSEL_IREG_CE = "CE0",
    parameter PSEL_IREG_RESET = "RESET0",
    parameter OREG_CLK = "BYPASS",
    parameter OREG_CE = "CE0",
    parameter OREG_RESET = "RESET0",
    parameter MULT_RESET_MODE = "SYNC",
    parameter DYN_P_SEL = "FALSE",
    parameter P_SEL = 0,
    parameter DYN_P_ADDSUB = "FALSE",
    parameter P_ADDSUB = 0
) (
    output [63-1:0] DOUT,
    input [27-1:0] A,
    input [36-1:0] B,
    input [26-1:0] D,
    input PSEL,
    input PADDSUB,
    input [2-1:0] CLK,
    input [2-1:0] CE,
    input [2-1:0] RESET
);
endmodule

module MULTADDALU12X12 #(
    parameter A0REG_CLK = "BYPASS",
    parameter A0REG_CE = "CE0",
    parameter A0REG_RESET = "RESET0",
    parameter A1REG_CLK = "BYPASS",
    parameter A1REG_CE = "CE0",
    parameter A1REG_RESET = "RESET0",
    parameter B0REG_CLK = "BYPASS",
    parameter B0REG_CE = "CE0",
    parameter B0REG_RESET = "RESET0",
    parameter B1REG_CLK = "BYPASS",
    parameter B1REG_CE = "CE0",
    parameter B1REG_RESET = "RESET0",
    parameter ACCSEL_IREG_CLK = "BYPASS",
    parameter ACCSEL_IREG_CE = "CE0",
    parameter ACCSEL_IREG_RESET = "RESET0",
    parameter CASISEL_IREG_CLK = "BYPASS",
    parameter CASISEL_IREG_CE = "CE0",
    parameter CASISEL_IREG_RESET = "RESET0",
    parameter ADDSUB0_IREG_CLK = "BYPASS",
    parameter ADDSUB0_IREG_CE = "CE0",
    parameter ADDSUB0_IREG_RESET = "RESET0",
    parameter ADDSUB1_IREG_CLK = "BYPASS",
    parameter ADDSUB1_IREG_CE = "CE0",
    parameter ADDSUB1_IREG_RESET = "RESET0",
    parameter PREG0_CLK = "BYPASS",
    parameter PREG0_CE = "CE0",
    parameter PREG0_RESET = "RESET0",
    parameter PREG1_CLK = "BYPASS",
    parameter PREG1_CE = "CE0",
    parameter PREG1_RESET = "RESET0",
    parameter FB_PREG_EN = "FALSE",
    parameter ACCSEL_PREG_CLK = "BYPASS",
    parameter ACCSEL_PREG_CE = "CE0",
    parameter ACCSEL_PREG_RESET = "RESET0",
    parameter CASISEL_PREG_CLK = "BYPASS",
    parameter CASISEL_PREG_CE = "CE0",
    parameter CASISEL_PREG_RESET = "RESET0",
    parameter ADDSUB0_PREG_CLK = "BYPASS",
    parameter ADDSUB0_PREG_CE = "CE0",
    parameter ADDSUB0_PREG_RESET = "RESET0",
    parameter ADDSUB1_PREG_CLK = "BYPASS",
    parameter ADDSUB1_PREG_CE = "CE0",
    parameter ADDSUB1_PREG_RESET = "RESET0",
    parameter OREG_CLK = "BYPASS",
    parameter OREG_CE = "CE0",
    parameter OREG_RESET = "RESET0",
    parameter MULT_RESET_MODE = "SYNC",
    parameter [48-1:0] PRE_LOAD = 48'h000000000000,
    parameter DYN_ADD_SUB_0 = "FALSE",
    parameter ADD_SUB_0 = 0,
    parameter DYN_ADD_SUB_1 = "FALSE",
    parameter ADD_SUB_1 = 0,
    parameter DYN_CASI_SEL = "FALSE",
    parameter CASI_SEL = 0,
    parameter DYN_ACC_SEL = "FALSE",
    parameter ACC_SEL = 0
) (
    output [48-1:0] DOUT,
    output [48-1:0] CASO,
    input [12-1:0] A0,
    input [12-1:0] B0,
    input [12-1:0] A1,
    input [12-1:0] B1,
    input [48-1:0] CASI,
    input ACCSEL,
    input CASISEL,
    input [2-1:0] ADDSUB,
    input [2-1:0] CLK,
    input [2-1:0] CE,
    input [2-1:0] RESET
);
endmodule

module MULTADDALU18X18 #(
    parameter A0REG = 0,
    parameter A1REG = 0,
    parameter B0REG = 0,
    parameter B1REG = 0,
    parameter CREG = 0,
    parameter PIPE0_REG = 0,
    parameter PIPE1_REG = 0,
    parameter OUT_REG = 0,
    parameter ASIGN0_REG = 0,
    parameter ASIGN1_REG = 0,
    parameter ACCLOAD_REG0 = 0,
    parameter ACCLOAD_REG1 = 0,
    parameter BSIGN0_REG = 0,
    parameter BSIGN1_REG = 0,
    parameter SOA_REG = 0,
    parameter B_ADD_SUB = 0,
    parameter C_ADD_SUB = 0,
    parameter MULTADDALU18X18_MODE = 0,
    parameter MULT_RESET_MODE = "SYNC"
) (
    input [18-1:0] A0,
    input [18-1:0] B0,
    input [18-1:0] A1,
    input [18-1:0] B1,
    input [54-1:0] C,
    input [2-1:0] ASIGN,
    input [2-1:0] BSIGN,
    input [2-1:0] ASEL,
    input [2-1:0] BSEL,
    input [18-1:0] SIA,
    input [18-1:0] SIB,
    input ACCLOAD,
    input CE,
    input CLK,
    input RESET,
    input [55-1:0] CASI,
    output [54-1:0] DOUT,
    output [55-1:0] CASO,
    output [18-1:0] SOA,
    output [18-1:0] SOB
);
endmodule

module MULTALU18X18 #(
    parameter AREG = 0,
    parameter BREG = 0,
    parameter CREG = 0,
    parameter DREG = 0,
    parameter DSIGN_REG = 0,
    parameter ASIGN_REG = 0,
    parameter BSIGN_REG = 0,
    parameter ACCLOAD_REG0 = 0,
    parameter ACCLOAD_REG1 = 0,
    parameter PIPE_REG = 0,
    parameter OUT_REG = 0,
    parameter B_ADD_SUB = 0,
    parameter C_ADD_SUB = 0,
    parameter MULTALU18X18_MODE = 0,
    parameter MULT_RESET_MODE = "SYNC"
) (
    input [18-1:0] A,
    input [18-1:0] B,
    input [54-1:0] C,
    input [54-1:0] D,
    input ASIGN,
    input BSIGN,
    input DSIGN,
    input ACCLOAD,
    input CE,
    input CLK,
    input RESET,
    input [55-1:0] CASI,
    output [54-1:0] DOUT,
    output [55-1:0] CASO
);
endmodule

module MULTALU27X18 #(
    parameter AREG_CLK = "BYPASS",
    parameter AREG_CE = "CE0",
    parameter AREG_RESET = "RESET0",
    parameter BREG_CLK = "BYPASS",
    parameter BREG_CE = "CE0",
    parameter BREG_RESET = "RESET0",
    parameter DREG_CLK = "BYPASS",
    parameter DREG_CE = "CE0",
    parameter DREG_RESET = "RESET0",
    parameter C_IREG_CLK = "BYPASS",
    parameter C_IREG_CE = "CE0",
    parameter C_IREG_RESET = "RESET0",
    parameter PSEL_IREG_CLK = "BYPASS",
    parameter PSEL_IREG_CE = "CE0",
    parameter PSEL_IREG_RESET = "RESET0",
    parameter PADDSUB_IREG_CLK = "BYPASS",
    parameter PADDSUB_IREG_CE = "CE0",
    parameter PADDSUB_IREG_RESET = "RESET0",
    parameter ADDSUB0_IREG_CLK = "BYPASS",
    parameter ADDSUB0_IREG_CE = "CE0",
    parameter ADDSUB0_IREG_RESET = "RESET0",
    parameter ADDSUB1_IREG_CLK = "BYPASS",
    parameter ADDSUB1_IREG_CE = "CE0",
    parameter ADDSUB1_IREG_RESET = "RESET0",
    parameter CSEL_IREG_CLK = "BYPASS",
    parameter CSEL_IREG_CE = "CE0",
    parameter CSEL_IREG_RESET = "RESET0",
    parameter CASISEL_IREG_CLK = "BYPASS",
    parameter CASISEL_IREG_CE = "CE0",
    parameter CASISEL_IREG_RESET = "RESET0",
    parameter ACCSEL_IREG_CLK = "BYPASS",
    parameter ACCSEL_IREG_CE = "CE0",
    parameter ACCSEL_IREG_RESET = "RESET0",
    parameter PREG_CLK = "BYPASS",
    parameter PREG_CE = "CE0",
    parameter PREG_RESET = "RESET0",
    parameter ADDSUB0_PREG_CLK = "BYPASS",
    parameter ADDSUB0_PREG_CE = "CE0",
    parameter ADDSUB0_PREG_RESET = "RESET0",
    parameter ADDSUB1_PREG_CLK = "BYPASS",
    parameter ADDSUB1_PREG_CE = "CE0",
    parameter ADDSUB1_PREG_RESET = "RESET0",
    parameter CSEL_PREG_CLK = "BYPASS",
    parameter CSEL_PREG_CE = "CE0",
    parameter CSEL_PREG_RESET = "RESET0",
    parameter CASISEL_PREG_CLK = "BYPASS",
    parameter CASISEL_PREG_CE = "CE0",
    parameter CASISEL_PREG_RESET = "RESET0",
    parameter ACCSEL_PREG_CLK = "BYPASS",
    parameter ACCSEL_PREG_CE = "CE0",
    parameter ACCSEL_PREG_RESET = "RESET0",
    parameter C_PREG_CLK = "BYPASS",
    parameter C_PREG_CE = "CE0",
    parameter C_PREG_RESET = "RESET0",
    parameter FB_PREG_EN = "FALSE",
    parameter SOA_PREG_EN = "FALSE",
    parameter OREG_CLK = "BYPASS",
    parameter OREG_CE = "CE0",
    parameter OREG_RESET = "RESET0",
    parameter MULT_RESET_MODE = "SYNC",
    parameter [48-1:0] PRE_LOAD = 48'h000000000000,
    parameter DYN_P_SEL = "FALSE",
    parameter P_SEL = 0,
    parameter DYN_P_ADDSUB = "FALSE",
    parameter P_ADDSUB = 0,
    parameter DYN_A_SEL = "FALSE",
    parameter A_SEL = 0,
    parameter DYN_ADD_SUB_0 = "FALSE",
    parameter ADD_SUB_0 = 0,
    parameter DYN_ADD_SUB_1 = "FALSE",
    parameter ADD_SUB_1 = 0,
    parameter DYN_C_SEL = "FALSE",
    parameter C_SEL = 1,
    parameter DYN_CASI_SEL = "FALSE",
    parameter CASI_SEL = 0,
    parameter DYN_ACC_SEL = "FALSE",
    parameter ACC_SEL = 0,
    parameter MULT12X12_EN = "FALSE"
) (
    output [48-1:0] DOUT,
    output [48-1:0] CASO,
    output [27-1:0] SOA,
    input [27-1:0] A,
    input [27-1:0] SIA,
    input [18-1:0] B,
    input [48-1:0] C,
    input [26-1:0] D,
    input [48-1:0] CASI,
    input ACCSEL,
    input PSEL,
    input ASEL,
    input PADDSUB,
    input CSEL,
    input CASISEL,
    input [2-1:0] ADDSUB,
    input [2-1:0] CLK,
    input [2-1:0] CE,
    input [2-1:0] RESET
);
endmodule

module ODDR #(
    parameter TXCLK_POL = 0,
    parameter INIT = 0
) (
    output Q0,
    output Q1,
    input D0,
    input D1,
    input TX,
    input CLK
);
endmodule

module OSCA #(
    parameter FREQ_DIV = 100
) (
    output OSCOUT,
    input OSCEN
);
endmodule

module OSER10 #(
    parameter GSREN = "false",
    parameter LSREN = "true"
) (
    output Q,
    input D0,
    input D1,
    input D2,
    input D3,
    input D4,
    input D5,
    input D6,
    input D7,
    input D8,
    input D9,
    input PCLK,
    input FCLK,
    input RESET
);
endmodule

module OSER4 #(
    parameter GSREN = "false",
    parameter LSREN = "true",
    parameter HWL = "false",
    parameter TXCLK_POL = 0
) (
    output Q0,
    output Q1,
    input D0,
    input D1,
    input D2,
    input D3,
    input TX0,
    input TX1,
    input PCLK,
    input FCLK,
    input RESET
);
endmodule

module OSER8 #(
    parameter GSREN = "false",
    parameter LSREN = "true",
    parameter HWL = "false",
    parameter TXCLK_POL = 0
) (
    output Q0,
    output Q1,
    input D0,
    input D1,
    input D2,
    input D3,
    input D4,
    input D5,
    input D6,
    input D7,
    input TX0,
    input TX1,
    input TX2,
    input TX3,
    input PCLK,
    input FCLK,
    input RESET
);
endmodule

module PLLA #(
    parameter FCLKIN = "100.0",
    parameter IDIV_SEL = 1,
    parameter FBDIV_SEL = 1,
    parameter ODIV0_SEL = 8,
    parameter ODIV1_SEL = 8,
    parameter ODIV2_SEL = 8,
    parameter ODIV3_SEL = 8,
    parameter ODIV4_SEL = 8,
    parameter ODIV5_SEL = 8,
    parameter ODIV6_SEL = 8,
    parameter MDIV_SEL = 8,
    parameter MDIV_FRAC_SEL = 0,
    parameter ODIV0_FRAC_SEL = 0,
    parameter CLKOUT0_EN = "TRUE",
    parameter CLKOUT1_EN = "FALSE",
    parameter CLKOUT2_EN = "FALSE",
    parameter CLKOUT3_EN = "FALSE",
    parameter CLKOUT4_EN = "FALSE",
    parameter CLKOUT5_EN = "FALSE",
    parameter CLKOUT6_EN = "FALSE",
    parameter CLKFB_SEL = "INTERNAL",
    parameter CLKOUT0_DT_DIR = 1,
    parameter CLKOUT1_DT_DIR = 1,
    parameter CLKOUT2_DT_DIR = 1,
    parameter CLKOUT3_DT_DIR = 1,
    parameter CLKOUT0_DT_STEP = 0,
    parameter CLKOUT1_DT_STEP = 0,
    parameter CLKOUT2_DT_STEP = 0,
    parameter CLKOUT3_DT_STEP = 0,
    parameter CLK0_IN_SEL = 0,
    parameter CLK0_OUT_SEL = 0,
    parameter CLK1_IN_SEL = 0,
    parameter CLK1_OUT_SEL = 0,
    parameter CLK2_IN_SEL = 0,
    parameter CLK2_OUT_SEL = 0,
    parameter CLK3_IN_SEL = 0,
    parameter CLK3_OUT_SEL = 0,
    parameter [2-1:0] CLK4_IN_SEL = 0,
    parameter CLK4_OUT_SEL = 0,
    parameter CLK5_IN_SEL = 0,
    parameter CLK5_OUT_SEL = 0,
    parameter CLK6_IN_SEL = 0,
    parameter CLK6_OUT_SEL = 0,
    parameter DYN_DPA_EN = "FALSE",
    parameter CLKOUT0_PE_COARSE = 0,
    parameter CLKOUT0_PE_FINE = 0,
    parameter CLKOUT1_PE_COARSE = 0,
    parameter CLKOUT1_PE_FINE = 0,
    parameter CLKOUT2_PE_COARSE = 0,
    parameter CLKOUT2_PE_FINE = 0,
    parameter CLKOUT3_PE_COARSE = 0,
    parameter CLKOUT3_PE_FINE = 0,
    parameter CLKOUT4_PE_COARSE = 0,
    parameter CLKOUT4_PE_FINE = 0,
    parameter CLKOUT5_PE_COARSE = 0,
    parameter CLKOUT5_PE_FINE = 0,
    parameter CLKOUT6_PE_COARSE = 0,
    parameter CLKOUT6_PE_FINE = 0,
    parameter DYN_PE0_SEL = "FALSE",
    parameter DYN_PE1_SEL = "FALSE",
    parameter DYN_PE2_SEL = "FALSE",
    parameter DYN_PE3_SEL = "FALSE",
    parameter DYN_PE4_SEL = "FALSE",
    parameter DYN_PE5_SEL = "FALSE",
    parameter DYN_PE6_SEL = "FALSE",
    parameter DE0_EN = "FALSE",
    parameter DE1_EN = "FALSE",
    parameter DE2_EN = "FALSE",
    parameter DE3_EN = "FALSE",
    parameter DE4_EN = "FALSE",
    parameter DE5_EN = "FALSE",
    parameter DE6_EN = "FALSE",
    parameter RESET_I_EN = "FALSE",
    parameter RESET_O_EN = "FALSE",
    parameter SSC_EN = "FALSE"
) (
    input CLKIN,
    input CLKFB,
    input RESET,
    input PLLPWD,
    input RESET_I,
    input RESET_O,
    input [3-1:0] PSSEL,
    input PSDIR,
    input PSPULSE,
    input SSCPOL,
    input SSCON,
    input [7-1:0] SSCMDSEL,
    input [3-1:0] SSCMDSEL_FRAC,
    input MDCLK,
    input [2-1:0] MDOPC,
    input MDAINC,
    input [8-1:0] MDWDI,
    output [8-1:0] MDRDO,
    output LOCK,
    output CLKOUT0,
    output CLKOUT1,
    output CLKOUT2,
    output CLKOUT3,
    output CLKOUT4,
    output CLKOUT5,
    output CLKOUT6,
    output CLKFBOUT
);
endmodule

module SDPB #(
    parameter READ_MODE = 0,
    parameter BIT_WIDTH_0 = 32,
    parameter BIT_WIDTH_1 = 32,
    parameter [3-1:0] BLK_SEL_0 = 0,
    parameter [3-1:0] BLK_SEL_1 = 0,
    parameter RESET_MODE = "SYNC",
    parameter [256-1:0] INIT_RAM_00 = 0,
    parameter [256-1:0] INIT_RAM_01 = 0,
    parameter [256-1:0] INIT_RAM_02 = 0,
    parameter [256-1:0] INIT_RAM_03 = 0,
    parameter [256-1:0] INIT_RAM_04 = 0,
    parameter [256-1:0] INIT_RAM_05 = 0,
    parameter [256-1:0] INIT_RAM_06 = 0,
    parameter [256-1:0] INIT_RAM_07 = 0,
    parameter [256-1:0] INIT_RAM_08 = 0,
    parameter [256-1:0] INIT_RAM_09 = 0,
    parameter [256-1:0] INIT_RAM_0A = 0,
    parameter [256-1:0] INIT_RAM_0B = 0,
    parameter [256-1:0] INIT_RAM_0C = 0,
    parameter [256-1:0] INIT_RAM_0D = 0,
    parameter [256-1:0] INIT_RAM_0E = 0,
    parameter [256-1:0] INIT_RAM_0F = 0,
    parameter [256-1:0] INIT_RAM_10 = 0,
    parameter [256-1:0] INIT_RAM_11 = 0,
    parameter [256-1:0] INIT_RAM_12 = 0,
    parameter [256-1:0] INIT_RAM_13 = 0,
    parameter [256-1:0] INIT_RAM_14 = 0,
    parameter [256-1:0] INIT_RAM_15 = 0,
    parameter [256-1:0] INIT_RAM_16 = 0,
    parameter [256-1:0] INIT_RAM_17 = 0,
    parameter [256-1:0] INIT_RAM_18 = 0,
    parameter [256-1:0] INIT_RAM_19 = 0,
    parameter [256-1:0] INIT_RAM_1A = 0,
    parameter [256-1:0] INIT_RAM_1B = 0,
    parameter [256-1:0] INIT_RAM_1C = 0,
    parameter [256-1:0] INIT_RAM_1D = 0,
    parameter [256-1:0] INIT_RAM_1E = 0,
    parameter [256-1:0] INIT_RAM_1F = 0,
    parameter [256-1:0] INIT_RAM_20 = 0,
    parameter [256-1:0] INIT_RAM_21 = 0,
    parameter [256-1:0] INIT_RAM_22 = 0,
    parameter [256-1:0] INIT_RAM_23 = 0,
    parameter [256-1:0] INIT_RAM_24 = 0,
    parameter [256-1:0] INIT_RAM_25 = 0,
    parameter [256-1:0] INIT_RAM_26 = 0,
    parameter [256-1:0] INIT_RAM_27 = 0,
    parameter [256-1:0] INIT_RAM_28 = 0,
    parameter [256-1:0] INIT_RAM_29 = 0,
    parameter [256-1:0] INIT_RAM_2A = 0,
    parameter [256-1:0] INIT_RAM_2B = 0,
    parameter [256-1:0] INIT_RAM_2C = 0,
    parameter [256-1:0] INIT_RAM_2D = 0,
    parameter [256-1:0] INIT_RAM_2E = 0,
    parameter [256-1:0] INIT_RAM_2F = 0,
    parameter [256-1:0] INIT_RAM_30 = 0,
    parameter [256-1:0] INIT_RAM_31 = 0,
    parameter [256-1:0] INIT_RAM_32 = 0,
    parameter [256-1:0] INIT_RAM_33 = 0,
    parameter [256-1:0] INIT_RAM_34 = 0,
    parameter [256-1:0] INIT_RAM_35 = 0,
    parameter [256-1:0] INIT_RAM_36 = 0,
    parameter [256-1:0] INIT_RAM_37 = 0,
    parameter [256-1:0] INIT_RAM_38 = 0,
    parameter [256-1:0] INIT_RAM_39 = 0,
    parameter [256-1:0] INIT_RAM_3A = 0,
    parameter [256-1:0] INIT_RAM_3B = 0,
    parameter [256-1:0] INIT_RAM_3C = 0,
    parameter [256-1:0] INIT_RAM_3D = 0,
    parameter [256-1:0] INIT_RAM_3E = 0,
    parameter [256-1:0] INIT_RAM_3F = 0
) (
    input CLKA,
    input CEA,
    input CLKB,
    input CEB,
    input OCE,
    input RESETA,
    input RESETB,
    input [14-1:0] ADA,
    input [14-1:0] ADB,
    input [32-1:0] DI,
    input [3-1:0] BLKSELA,
    input [3-1:0] BLKSELB,
    output [32-1:0] DO
);
endmodule

module TLVDS_IBUF (
    output O,
    input I,
    input IB
);
endmodule

module TLVDS_OBUF (
    output O,
    output OB,
    input I
);
endmodule

module pROM #(
    parameter READ_MODE = 0,
    parameter BIT_WIDTH = 32,
    parameter RESET_MODE = "SYNC",
    parameter [256-1:0] INIT_RAM_00 = 0,
    parameter [256-1:0] INIT_RAM_01 = 0,
    parameter [256-1:0] INIT_RAM_02 = 0,
    parameter [256-1:0] INIT_RAM_03 = 0,
    parameter [256-1:0] INIT_RAM_04 = 0,
    parameter [256-1:0] INIT_RAM_05 = 0,
    parameter [256-1:0] INIT_RAM_06 = 0,
    parameter [256-1:0] INIT_RAM_07 = 0,
    parameter [256-1:0] INIT_RAM_08 = 0,
    parameter [256-1:0] INIT_RAM_09 = 0,
    parameter [256-1:0] INIT_RAM_0A = 0,
    parameter [256-1:0] INIT_RAM_0B = 0,
    parameter [256-1:0] INIT_RAM_0C = 0,
    parameter [256-1:0] INIT_RAM_0D = 0,
    parameter [256-1:0] INIT_RAM_0E = 0,
    parameter [256-1:0] INIT_RAM_0F = 0,
    parameter [256-1:0] INIT_RAM_10 = 0,
    parameter [256-1:0] INIT_RAM_11 = 0,
    parameter [256-1:0] INIT_RAM_12 = 0,
    parameter [256-1:0] INIT_RAM_13 = 0,
    parameter [256-1:0] INIT_RAM_14 = 0,
    parameter [256-1:0] INIT_RAM_15 = 0,
    parameter [256-1:0] INIT_RAM_16 = 0,
    parameter [256-1:0] INIT_RAM_17 = 0,
    parameter [256-1:0] INIT_RAM_18 = 0,
    parameter [256-1:0] INIT_RAM_19 = 0,
    parameter [256-1:0] INIT_RAM_1A = 0,
    parameter [256-1:0] INIT_RAM_1B = 0,
    parameter [256-1:0] INIT_RAM_1C = 0,
    parameter [256-1:0] INIT_RAM_1D = 0,
    parameter [256-1:0] INIT_RAM_1E = 0,
    parameter [256-1:0] INIT_RAM_1F = 0,
    parameter [256-1:0] INIT_RAM_20 = 0,
    parameter [256-1:0] INIT_RAM_21 = 0,
    parameter [256-1:0] INIT_RAM_22 = 0,
    parameter [256-1:0] INIT_RAM_23 = 0,
    parameter [256-1:0] INIT_RAM_24 = 0,
    parameter [256-1:0] INIT_RAM_25 = 0,
    parameter [256-1:0] INIT_RAM_26 = 0,
    parameter [256-1:0] INIT_RAM_27 = 0,
    parameter [256-1:0] INIT_RAM_28 = 0,
    parameter [256-1:0] INIT_RAM_29 = 0,
    parameter [256-1:0] INIT_RAM_2A = 0,
    parameter [256-1:0] INIT_RAM_2B = 0,
    parameter [256-1:0] INIT_RAM_2C = 0,
    parameter [256-1:0] INIT_RAM_2D = 0,
    parameter [256-1:0] INIT_RAM_2E = 0,
    parameter [256-1:0] INIT_RAM_2F = 0,
    parameter [256-1:0] INIT_RAM_30 = 0,
    parameter [256-1:0] INIT_RAM_31 = 0,
    parameter [256-1:0] INIT_RAM_32 = 0,
    parameter [256-1:0] INIT_RAM_33 = 0,
    parameter [256-1:0] INIT_RAM_34 = 0,
    parameter [256-1:0] INIT_RAM_35 = 0,
    parameter [256-1:0] INIT_RAM_36 = 0,
    parameter [256-1:0] INIT_RAM_37 = 0,
    parameter [256-1:0] INIT_RAM_38 = 0,
    parameter [256-1:0] INIT_RAM_39 = 0,
    parameter [256-1:0] INIT_RAM_3A = 0,
    parameter [256-1:0] INIT_RAM_3B = 0,
    parameter [256-1:0] INIT_RAM_3C = 0,
    parameter [256-1:0] INIT_RAM_3D = 0,
    parameter [256-1:0] INIT_RAM_3E = 0,
    parameter [256-1:0] INIT_RAM_3F = 0
) (
    input CLK,
    input CE,
    input OCE,
    input RESET,
    input [14-1:0] AD,
    output [32-1:0] DO
);
endmodule

module rPLL #(
    parameter FCLKIN = "100.0",
    parameter DYN_IDIV_SEL = "false",
    parameter IDIV_SEL = 0,
    parameter DYN_FBDIV_SEL = "false",
    parameter FBDIV_SEL = 0,
    parameter DYN_ODIV_SEL = "false",
    parameter ODIV_SEL = 8,
    parameter PSDA_SEL = "0000",
    parameter DYN_DA_EN = "false",
    parameter DUTYDA_SEL = "1000",
    parameter CLKOUT_FT_DIR = 1,
    parameter CLKOUTP_FT_DIR = 1,
    parameter CLKOUT_DLY_STEP = 0,
    parameter CLKOUTP_DLY_STEP = 0,
    parameter CLKFB_SEL = "internal",
    parameter CLKOUT_BYPASS = "false",
    parameter CLKOUTP_BYPASS = "false",
    parameter CLKOUTD_BYPASS = "false",
    parameter DYN_SDIV_SEL = 2,
    parameter CLKOUTD_SRC = "CLKOUT",
    parameter CLKOUTD3_SRC = "CLKOUT",
    parameter DEVICE = "GW1NR-9C"
) (
    input CLKIN,
    input CLKFB,
    input RESET,
    input RESET_P,
    input [6-1:0] FBDSEL,
    input [6-1:0] IDSEL,
    input [6-1:0] ODSEL,
    input [4-1:0] PSDA,
    input [4-1:0] DUTYDA,
    input [4-1:0] FDLY,
    output CLKOUT,
    output LOCK,
    output CLKOUTP,
    output CLKOUTD,
    output CLKOUTD3
);
endmodule
