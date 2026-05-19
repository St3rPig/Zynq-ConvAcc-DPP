`timescale 1ns/1ps
// ================================================================
//  tb_dpp_int8.v  -  Testbench for dpp_mac + conv_engine_int8
//  Verilog-2001 compatible (Vivado 2019.1)
//
//  NOTE: P must be a supported value: 8, 64, or 256.
//        P=2 is NOT supported (LOG2P localparam has no case for it).
//
//  Part A: dpp_mac unit test — all 8 sign combinations
//  Part B: conv_engine_int8 integration
//          P=8, IC=1, OC=8, H=W=3
//          All 8 OC channels use weight=1, bias=0, shift=0
//          x[0][h][w] = 1 for all h,w
//
//  Expected: y[oc][h][w] = valid_neighbor_count
//    [0][0]=4  [0][1]=6  [0][2]=4
//    [1][0]=6  [1][1]=9  [1][2]=6
//    [2][0]=4  [2][1]=6  [2][2]=4
//  All 8 OC channels produce identical results.
// ================================================================

`define P_TEST   8    // Supported values: 8, 64, 256
`define CLK_HALF 5
`define TIMEOUT  200000

module tb_dpp_int8;

// ================================================================
// PART A: dpp_mac unit test
// ================================================================
reg  signed [7:0]  A1_t, A2_t, W_t;
wire signed [15:0] Y1_t, Y2_t;

dpp_mac u_dpp_test (
    .clk(clk), .rst_n(1'b1),        // clk shared with Part B; rst_n held deasserted
    .A1(A1_t), .A2(A2_t), .W(W_t),
    .Y1(Y1_t), .Y2(Y2_t)
);

integer dpp_pass, dpp_fail;

task check_dpp;
    input signed [7:0]  a1, a2, w;
    input signed [15:0] exp_y1, exp_y2;
    input        [7:0]  cnum;
    begin
        @(posedge clk); #1;
        A1_t = a1; A2_t = a2; W_t = w;
        @(posedge clk); #1;          // wait one cycle for registered MAC output
        if (Y1_t === exp_y1 && Y2_t === exp_y2) begin
            $display("  [PASS] Case%0d A1=%0d A2=%0d W=%0d Y1=%0d Y2=%0d",
                     cnum, a1, a2, w, Y1_t, Y2_t);
            dpp_pass = dpp_pass + 1;
        end else begin
            $display("  [FAIL] Case%0d A1=%0d A2=%0d W=%0d",
                     cnum, a1, a2, w);
            $display("         Got    Y1=%0d Y2=%0d", Y1_t, Y2_t);
            $display("         Expect Y1=%0d Y2=%0d", exp_y1, exp_y2);
            dpp_fail = dpp_fail + 1;
        end
    end
endtask

// ================================================================
// PART B: conv_engine_int8 integration test
// ================================================================
localparam P      = `P_TEST;
localparam MAX_HW = 16;
localparam MAX_IC = 16;
localparam MAX_OC = 256;
localparam DW     = 8;
localparam ACCW   = 32;

localparam T_IC = 1;
localparam T_OC = P;    // one group: OC = P
localparam T_H  = 3;
localparam T_W  = 3;

reg clk, rst_n;
initial clk = 1'b0;
always #`CLK_HALF clk = ~clk;

reg [7:0]  cfg_ic;
reg [8:0]  cfg_oc;
reg [6:0]  cfg_h, cfg_w;
reg [5:0]  cfg_shift;
reg        start;
wire       done, busy;

reg [11:0]           feat_wr_addr;
reg signed [DW-1:0]  feat_wr_data;
reg                  feat_wr_en;

reg [7:0]            wgt_wr_oc;
reg [7:0]            wgt_wr_inner;
reg signed [DW-1:0]  wgt_wr_data;
reg                  wgt_wr_en;

reg [7:0]            bias_wr_addr;
reg signed [31:0]    bias_wr_data;
reg                  bias_wr_en;

reg  [15:0]           out_rd_addr;
wire signed [DW-1:0]  out_rd_data;

conv_engine_int8 #(
    .P(P), .MAX_HW(MAX_HW), .MAX_IC(MAX_IC),
    .MAX_OC(MAX_OC), .DW(DW), .ACCW(ACCW)
) u_eng (
    .clk(clk), .rst_n(rst_n),
    .cfg_ic(cfg_ic), .cfg_oc(cfg_oc),
    .cfg_h(cfg_h),   .cfg_w(cfg_w),
    .cfg_shift(cfg_shift),
    .start(start), .done(done), .busy(busy),
    .feat_wr_addr(feat_wr_addr), .feat_wr_data(feat_wr_data),
    .feat_wr_en(feat_wr_en),
    .wgt_wr_oc(wgt_wr_oc), .wgt_wr_inner(wgt_wr_inner),
    .wgt_wr_data(wgt_wr_data), .wgt_wr_en(wgt_wr_en),
    .bias_wr_addr(bias_wr_addr), .bias_wr_data(bias_wr_data),
    .bias_wr_en(bias_wr_en),
    .out_rd_addr(out_rd_addr), .out_rd_data(out_rd_data)
);

task write_feat;
    input [3:0] ic; input [3:0] h; input [3:0] w;
    input signed [DW-1:0] data;
    begin
        @(posedge clk); #1;
        feat_wr_addr = {ic, h, w};
        feat_wr_data = data;
        feat_wr_en   = 1'b1;
        @(posedge clk); #1;
        feat_wr_en   = 1'b0;
    end
endtask

task write_wgt;
    input [7:0] oc; input [7:0] inner;
    input signed [DW-1:0] data;
    begin
        @(posedge clk); #1;
        wgt_wr_oc    = oc;
        wgt_wr_inner = inner;
        wgt_wr_data  = data;
        wgt_wr_en    = 1'b1;
        @(posedge clk); #1;
        wgt_wr_en    = 1'b0;
    end
endtask

task write_bias;
    input [7:0] oc; input signed [31:0] data;
    begin
        @(posedge clk); #1;
        bias_wr_addr = oc;
        bias_wr_data = data;
        bias_wr_en   = 1'b1;
        @(posedge clk); #1;
        bias_wr_en   = 1'b0;
    end
endtask

task read_out;
    input  [15:0]            addr;
    output reg signed [7:0]  data;
    begin
        @(posedge clk); #1;
        out_rd_addr = addr;
        @(posedge clk); #1;
        @(posedge clk); #1;
        data = out_rd_data;
    end
endtask

// Expected: valid neighbor count for each (h,w) position
// All P channels use weight=1, so output = valid_count
reg signed [7:0] exp_val [0:8];  // index = h*3+w

integer eng_pass, eng_fail;
integer h, w, oc_idx, ii, idx;
reg signed [DW-1:0] got;

initial begin
    $dumpfile("tb_dpp_int8.vcd");
    $dumpvars(0, tb_dpp_int8);

    // ── Part A ──────────────────────────────────────────────────
    dpp_pass = 0; dpp_fail = 0;
    A1_t = 0; A2_t = 0; W_t = 0;

    $display("");
    $display("============================================");
    $display("  PART A: dpp_mac unit test");
    $display("============================================");

    check_dpp( 8'sd5,  8'sd3,  8'sd4,  16'sd20,  16'sd12, 8'd1);
    check_dpp( 8'sd5, -8'sd3,  8'sd4,  16'sd20, -16'sd12, 8'd2);
    check_dpp(-8'sd5,  8'sd3,  8'sd4, -16'sd20,  16'sd12, 8'd3);
    check_dpp(-8'sd5, -8'sd3,  8'sd4, -16'sd20, -16'sd12, 8'd4);
    check_dpp( 8'sd5,  8'sd3, -8'sd4, -16'sd20, -16'sd12, 8'd5);
    check_dpp( 8'sd5, -8'sd3, -8'sd4, -16'sd20,  16'sd12, 8'd6);
    check_dpp(-8'sd5,  8'sd3, -8'sd4,  16'sd20, -16'sd12, 8'd7);
    check_dpp(-8'sd5, -8'sd3, -8'sd4,  16'sd20,  16'sd12, 8'd8);
    check_dpp( 8'sd0,  8'sd3,  8'sd4,  16'sd0,   16'sd12, 8'd9);
    check_dpp( 8'sd5,  8'sd0,  8'sd4,  16'sd20,  16'sd0,  8'd10);
    check_dpp( 8'sd5,  8'sd3,  8'sd0,  16'sd0,   16'sd0,  8'd11);
    check_dpp( 8'sd127,  8'sd1,  8'sd1,  16'sd127,  16'sd1,  8'd12);
    check_dpp(-8'sd127,  8'sd1,  8'sd1, -16'sd127,  16'sd1,  8'd13);
    check_dpp( 8'sd127,  8'sd1, -8'sd1, -16'sd127, -16'sd1,  8'd14);

    $display("");
    $display("  dpp_mac: PASS=%0d FAIL=%0d", dpp_pass, dpp_fail);

    if (dpp_fail > 0) begin
        $display("  Fix dpp_mac before Part B."); $finish;
    end

    // ── Part B ──────────────────────────────────────────────────
    $display("");
    $display("============================================");
    $display("  PART B: conv_engine_int8 integration");
    $display("  P=%0d IC=%0d OC=%0d H=%0d W=%0d",
             P, T_IC, T_OC, T_H, T_W);
    $display("  All %0d OC channels: weight=1, bias=0", T_OC);
    $display("  Expected: valid_neighbor_count per position");
    $display("  [4,6,4 / 6,9,6 / 4,6,4] for all OC");
    $display("============================================");

    eng_pass = 0; eng_fail = 0;

    // valid_count: corners=4, edges=6, center=9
    exp_val[0]=8'sd4; exp_val[1]=8'sd6; exp_val[2]=8'sd4;
    exp_val[3]=8'sd6; exp_val[4]=8'sd9; exp_val[5]=8'sd6;
    exp_val[6]=8'sd4; exp_val[7]=8'sd6; exp_val[8]=8'sd4;

    // Reset
    rst_n = 1'b0; start = 1'b0;
    feat_wr_en = 1'b0; wgt_wr_en = 1'b0; bias_wr_en = 1'b0;
    cfg_ic = T_IC; cfg_oc = T_OC;
    cfg_h  = T_H;  cfg_w  = T_W;
    cfg_shift = 6'd0;
    repeat(10) @(posedge clk);
    rst_n = 1'b1;
    repeat(5) @(posedge clk);

    // Load features: x[0][h][w] = 1
    $display("  Loading features (all 1)...");
    for (h = 0; h < T_H; h = h + 1)
        for (w = 0; w < T_W; w = w + 1)
            write_feat(4'd0, h[3:0], w[3:0], 8'sd1);

    // Load weights: all OC, all kernel positions = 1
    $display("  Loading weights (all OC, all kernel = 1)...");
    for (oc_idx = 0; oc_idx < T_OC; oc_idx = oc_idx + 1)
        for (ii = 0; ii < 9; ii = ii + 1)
            write_wgt(oc_idx[7:0], ii[7:0], 8'sd1);

    // Load biases: zero
    $display("  Loading biases (all 0)...");
    for (oc_idx = 0; oc_idx < T_OC; oc_idx = oc_idx + 1)
        write_bias(oc_idx[7:0], 32'sd0);

    // Start
    $display("  Starting computation...");
    @(posedge clk); #1; start = 1'b1;
    @(posedge clk); #1; start = 1'b0;

    @(posedge done);
    @(posedge clk);
    $display("  Done received.");
    $display("");

    // Verify: check OC=0 and OC=P-1 (first and last channel)
    // All channels should give identical results (weight=1 for all)
    $display("  Checking OC=0 (first channel):");
    for (h = 0; h < T_H; h = h + 1) begin
        for (w = 0; w < T_W; w = w + 1) begin
            idx = h * T_W + w;
            read_out({8'd0, h[3:0], w[3:0]}, got);
            if (got === exp_val[idx]) begin
                $display("    [PASS] OC=0 [%0d][%0d]=%0d", h, w, got);
                eng_pass = eng_pass + 1;
            end else begin
                $display("    [FAIL] OC=0 [%0d][%0d] got=%0d expect=%0d",
                         h, w, got, exp_val[idx]);
                eng_fail = eng_fail + 1;
            end
        end
    end

    $display("  Checking OC=%0d (last channel):", T_OC-1);
    for (h = 0; h < T_H; h = h + 1) begin
        for (w = 0; w < T_W; w = w + 1) begin
            idx = h * T_W + w;
            read_out({(T_OC-1)[7:0], h[3:0], w[3:0]}, got);
            if (got === exp_val[idx]) begin
                $display("    [PASS] OC=%0d [%0d][%0d]=%0d", T_OC-1, h, w, got);
                eng_pass = eng_pass + 1;
            end else begin
                $display("    [FAIL] OC=%0d [%0d][%0d] got=%0d expect=%0d",
                         T_OC-1, h, w, got, exp_val[idx]);
                eng_fail = eng_fail + 1;
            end
        end
    end

    $display("");
    $display("============================================");
    $display("  SUMMARY");
    $display("  Part A dpp_mac:      PASS=%0d FAIL=%0d",
             dpp_pass, dpp_fail);
    $display("  Part B conv_engine:  PASS=%0d FAIL=%0d",
             eng_pass, eng_fail);
    if (dpp_fail == 0 && eng_fail == 0)
        $display("  *** ALL TESTS PASSED ***");
    else
        $display("  *** %0d TESTS FAILED ***", dpp_fail + eng_fail);
    $display("============================================");
    $finish;
end

initial begin
    #`TIMEOUT;
    $display("[TIMEOUT] %0d ns exceeded", `TIMEOUT);
    $finish;
end

endmodule
