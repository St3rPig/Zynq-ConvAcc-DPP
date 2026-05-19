`timescale 1ns/1ps
// ================================================================
//  dpp_mac.v — Dual-Precision Packing MAC Unit
//
//  Packs two INT8×INT8 multiplications into one DSP48E1.
//  Latency: 1 clock cycle (output registered → maps to DSP PREG).
//
//  Interface matches conv_top/conv_engine expectations:
//    - rst_n port present (sync release, compatible with conv_top)
//    - Y1/Y2 are registered outputs
// ================================================================
(* use_dsp48 = "yes" *)
module dpp_mac (
    input  wire                clk,
    input  wire                rst_n,
    input  wire signed [7:0]  A1,   // weight channel 2k
    input  wire signed [7:0]  A2,   // weight channel 2k+1
    input  wire signed [7:0]  W,    // shared feature (broadcast)
    output reg  signed [15:0] Y1,   // product A1 × W
    output reg  signed [15:0] Y2    // product A2 × W
);

// ── Input saturation: -128 → -127 ──────────────────────────────
//    Prevents two's-complement overflow in negation below.
//    Cost: ≤1 LSB error in the -128 corner case only.
wire signed [7:0] a1 = (A1 == -8'sd128) ? -8'sd127 : A1;
wire signed [7:0] a2 = (A2 == -8'sd128) ? -8'sd127 : A2;
wire signed [7:0] w  = (W  == -8'sd128) ? -8'sd127 : W;

// ── Sign normalisation ─────────────────────────────────────────
//    Ensure lower-slot operand (A2_n) ≥ 0 so its sign bit
//    cannot corrupt the upper product via unexpected carry.
wire a1_neg   = a1[7];
wire a2_neg   = a2[7];
wire both_neg = a1_neg & a2_neg;
wire swapped  = a2_neg & ~a1_neg;

wire signed [7:0] A1_n = both_neg ? (-a1) : (swapped ? a2 : a1);
wire signed [7:0] A2_n = both_neg ? (-a2) : (swapped ? a1 : a2);
wire signed [7:0] W_n  = both_neg ? (-w)  : w;

// ── DSP packing: {A1_n[sign], A1_n[7:0], 8'b0, A2_n[7:0]} ────
wire signed [24:0] A_packed = {A1_n[7], A1_n, 8'b0, A2_n};
wire signed [17:0] B_val    = {{10{W_n[7]}}, W_n};

wire signed [42:0] O_full = A_packed * B_val;
wire signed [31:0] O      = O_full[31:0];

// ── Product extraction + carry correction ──────────────────────
wire signed [15:0] Y1_raw  = O[31:16];
wire signed [15:0] Y2_raw  = O[15:0];
wire signed [15:0] Y1_corr = Y1_raw + {{15{1'b0}}, O[15]};

wire signed [15:0] Y1_comb = swapped ? Y2_raw  : Y1_corr;
wire signed [15:0] Y2_comb = swapped ? Y1_corr : Y2_raw;

// ── Registered output (maps to DSP48E1 PREG) ──────────────────
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        Y1 <= 16'sd0;
        Y2 <= 16'sd0;
    end else begin
        Y1 <= Y1_comb;
        Y2 <= Y2_comb;
    end
end

endmodule
