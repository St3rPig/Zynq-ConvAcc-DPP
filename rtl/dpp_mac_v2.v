`timescale 1ns/1ps
// ================================================================
//  dpp_mac_v2.v — DPP MAC Unit, DSP48E1 C-port carry correction
//
//  Functionally identical to dpp_mac.v.  The only structural change:
//  the fabric LUT carry correction  (Y1_raw + O[15])  is replaced by
//  feeding the same +1 term into the DSP48E1 C-port post-adder.
//  This lets PREG=1 absorb the output register inside the DSP,
//  removing the DSP→LUT→fabric-FF routing delay that exists in V1.
//
//  Latency  : 1 clock cycle  (AREG=BREG=MREG=CREG=0, PREG=1)
//  OPMODE   : 7'b0110001  →  P = C + M   (Z=C, Y=0, X=M)
//  ALUMODE  : 4'b0000     →  P = Z + X + Y + CIN  (standard add)
//
//  Carry correction formula — strict equivalence with V1:
//    compensate_bit = (A2_n != 0) & W_n[7]
//  Rationale: A2_n >= 0 always (sign normalisation).  The lower
//  product A2_n * W_n is negative iff A2_n > 0 AND W_n < 0.
//  Using W_n[7] alone (as in the TCAS-I 2025 Product Compensator)
//  over-predicts when A2_n=0 and W_n<0, adding a spurious +1 to Y1.
//  See docs/carry_correction_analysis.md for full proof.
//
//  Simulation requires Xilinx UNISIM library (Vivado xsim).
// ================================================================
module dpp_mac_v2 (
    input  wire                clk,
    input  wire                rst_n,
    input  wire signed [7:0]  A1,   // weight channel 2k
    input  wire signed [7:0]  A2,   // weight channel 2k+1
    input  wire signed [7:0]  W,    // shared feature (broadcast)
    output wire signed [15:0] Y1,   // product A1 × W  (PREG inside DSP)
    output wire signed [15:0] Y2    // product A2 × W  (PREG inside DSP)
);

// ── Input saturation: -128 → -127 ──────────────────────────────
wire signed [7:0] a1 = (A1 == -8'sd128) ? -8'sd127 : A1;
wire signed [7:0] a2 = (A2 == -8'sd128) ? -8'sd127 : A2;
wire signed [7:0] w  = (W  == -8'sd128) ? -8'sd127 : W;

// ── Sign normalisation (identical to dpp_mac.v) ─────────────────
wire a1_neg   = a1[7];
wire a2_neg   = a2[7];
wire both_neg = a1_neg & a2_neg;
wire swapped  = a2_neg & ~a1_neg;

wire signed [7:0] A1_n = both_neg ? (-a1) : (swapped ? a2 : a1);
wire signed [7:0] A2_n = both_neg ? (-a2) : (swapped ? a1 : a2);
wire signed [7:0] W_n  = both_neg ? (-w)  : w;

// ── DSP packing (identical to dpp_mac.v) ───────────────────────
wire signed [24:0] A_packed = {A1_n[7], A1_n, 8'b0, A2_n};
wire signed [17:0] B_val    = {{10{W_n[7]}}, W_n};

// ── Carry correction via C port (strict equivalence with V1) ────
// A2_n >= 0 always; product A2_n*W_n < 0 iff (A2_n != 0) && (W_n < 0).
wire compensate_bit = (A2_n != 8'b0) & W_n[7];
// +1 placed at bit 16 of C: adds 1 to the upper-half output (Y1 lane)
wire [47:0] product_compensator = {31'b0, compensate_bit, 16'b0};

// ── DSP48E1 ─────────────────────────────────────────────────────
wire [47:0] P_out;

DSP48E1 #(
    .AREG           (0),
    .BREG           (0),
    .CREG           (0),
    .MREG           (0),
    .PREG           (1),          // output register inside DSP
    .DREG           (0),
    .ADREG          (0),
    .USE_MULT       ("MULTIPLY"),
    .USE_DPORT      ("FALSE"),
    .USE_PATTERN_DETECT ("NO_PATDET"),
    .AUTORESET_PATDET   ("NO_RESET"),
    .SEL_MASK       ("MASK"),
    .SEL_PATTERN    ("PATTERN"),
    .MASK           (48'h3fffffffffff),
    .PATTERN        (48'h000000000000),
    .A_INPUT        ("DIRECT"),
    .B_INPUT        ("DIRECT")
) u_dsp (
    .CLK      (clk),
    .A        ({{5{A_packed[24]}}, A_packed}),  // sign-extend 25→30 bits
    .B        (B_val),
    .C        (product_compensator),
    .D        (25'b0),
    .OPMODE   (7'b0110001),   // Z=C, Y=0, X=M  → P = C + M
    .ALUMODE  (4'b0000),      // P = Z + X + Y + CIN
    .INMODE   (5'b00000),
    .CARRYIN  (1'b0),
    .CEA1     (1'b1), .CEA2  (1'b1),
    .CEB1     (1'b1), .CEB2  (1'b1),
    .CEC      (1'b1),
    .CECARRYIN(1'b0),
    .CECTRL   (1'b1),
    .CED      (1'b0), .CEAD  (1'b0),
    .CEM      (1'b1),
    .CEP      (1'b1),           // always enable P register
    .RSTA     (1'b0), .RSTB  (1'b0),
    .RSTC     (1'b0), .RSTD  (1'b0),
    .RSTM     (1'b0),
    .RSTP     (~rst_n),         // synchronous reset for PREG
    .RSTALLCARRYIN (1'b0),
    .RSTALUMODE    (1'b0),
    .RSTCTRL       (1'b0),
    .RSTINMODE     (1'b0),
    .ACIN     (30'b0),
    .BCIN     (18'b0),
    .PCIN     (48'b0),
    .CARRYCASCIN   (1'b0),
    .MULTSIGNIN    (1'b0),
    .P        (P_out),
    .ACOUT    (), .BCOUT    (), .PCOUT    (),
    .CARRYOUT (), .CARRYCASCOUT (), .MULTSIGNOUT (),
    .OVERFLOW (), .UNDERFLOW ()
);

// ── Extract and swap ────────────────────────────────────────────
// P_out[31:16] = A1_n*W_n with carry absorbed  → Y1 lane
// P_out[15:0]  = A2_n*W_n  (carry doesn't affect lower half)
wire signed [15:0] Y1_dsp = P_out[31:16];
wire signed [15:0] Y2_dsp = P_out[15:0];

assign Y1 = swapped ? Y2_dsp : Y1_dsp;
assign Y2 = swapped ? Y1_dsp : Y2_dsp;

endmodule
