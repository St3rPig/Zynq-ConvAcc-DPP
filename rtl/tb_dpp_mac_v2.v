`timescale 1ns/1ps
// ================================================================
//  tb_dpp_mac_v2.v — Verification testbench for dpp_mac_v2
//  Verilog-2001 compatible  |  Vivado 2019.1  |  xsim required
//
//  Requires Xilinx UNISIM library for DSP48E1 primitive simulation.
//  Run in Vivado: add both dpp_mac.v, dpp_mac_v2.v, tb_dpp_mac_v2.v
//  to a simulation-only fileset and launch Behavioral Simulation.
//
//  PART A — Directed tests (12 hand-crafted cases, covers all sign
//            combinations, zero inputs, saturation corner cases).
//            Fast; catches gross errors immediately.
//
//  PART B — Exhaustive equivalence (all 256^3 = 16,777,216 cases).
//            Compares dpp_mac_v2 output against:
//              (1) dpp_mac (V1) — direct cycle-by-cycle comparison
//              (2) Integer reference — a*w after -128 saturation
//            Enable with `FULL_TEST = 1 (default ON).
//            Expected wall time: ~5 min in Vivado xsim.
// ================================================================

`define CLK_HALF  5          // 100 MHz (faster for exhaustive sweep)
`define TIMEOUT   5000000000 // 5 s in ns — covers full exhaustive run

// Set to 0 to skip Part B and run only directed tests.
`define FULL_TEST 1

module tb_dpp_mac_v2;

// ── Clock & reset ───────────────────────────────────────────────
reg clk, rst_n;
initial clk = 1'b0;
always #`CLK_HALF clk = ~clk;

// ── Shared stimulus ─────────────────────────────────────────────
reg signed [7:0] A1_in, A2_in, W_in;

// ── V2 DUT ──────────────────────────────────────────────────────
wire signed [15:0] Y1_v2, Y2_v2;
dpp_mac_v2 u_v2 (
    .clk(clk), .rst_n(rst_n),
    .A1(A1_in), .A2(A2_in), .W(W_in),
    .Y1(Y1_v2), .Y2(Y2_v2)
);

// ── V1 reference ────────────────────────────────────────────────
wire signed [15:0] Y1_v1, Y2_v1;
dpp_mac u_v1 (
    .clk(clk), .rst_n(rst_n),
    .A1(A1_in), .A2(A2_in), .W(W_in),
    .Y1(Y1_v1), .Y2(Y2_v1)
);

// ── Integer reference function ──────────────────────────────────
// Exact a*w after -128 → -127 saturation; fits in 16 bits.
function automatic signed [15:0] ref_prod;
    input signed [7:0] a, w;
    reg signed [7:0] as, ws;
    begin
        as = (a == -8'sd128) ? -8'sd127 : a;
        ws = (w == -8'sd128) ? -8'sd127 : w;
        ref_prod = $signed(as) * $signed(ws);
    end
endfunction

// ── Counters ────────────────────────────────────────────────────
integer pass_a, fail_a;
integer err_v1, err_ref, total;

// ── Part A: directed test task ───────────────────────────────────
// Timing mirrors tb_dpp_int8.v: apply inputs after posedge+#1,
// then wait one more posedge before reading registered output.
task check_v2;
    input signed [7:0]  a1, a2, w;
    input signed [15:0] ey1, ey2;
    input        [7:0]  cnum;
    begin
        @(posedge clk); #1;
        A1_in = a1; A2_in = a2; W_in = w;
        @(posedge clk); #1;
        if (Y1_v2 === ey1 && Y2_v2 === ey2) begin
            $display("  [PASS] Case%0d  A1=%4d A2=%4d W=%4d  Y1=%6d Y2=%6d",
                     cnum, a1, a2, w, Y1_v2, Y2_v2);
            pass_a = pass_a + 1;
        end else begin
            $display("  [FAIL] Case%0d  A1=%4d A2=%4d W=%4d",
                     cnum, a1, a2, w);
            $display("         got    Y1=%6d Y2=%6d", Y1_v2, Y2_v2);
            $display("         expect Y1=%6d Y2=%6d", ey1, ey2);
            fail_a = fail_a + 1;
        end
        // Also cross-check V2 == V1 for this case
        if (Y1_v2 !== Y1_v1 || Y2_v2 !== Y2_v1)
            $display("  [WARN] V2 != V1 on Case%0d  V1: Y1=%6d Y2=%6d",
                     cnum, Y1_v1, Y2_v1);
    end
endtask

// ── Main test ───────────────────────────────────────────────────
integer a1_i, a2_i, w_i;
reg signed [15:0] ey1, ey2;

initial begin
    $dumpfile("tb_dpp_mac_v2.vcd");
    $dumpvars(0, tb_dpp_mac_v2);

    rst_n = 0; A1_in = 0; A2_in = 0; W_in = 0;
    pass_a = 0; fail_a = 0; err_v1 = 0; err_ref = 0; total = 0;

    repeat(4) @(posedge clk);
    rst_n = 1;
    repeat(2) @(posedge clk);

    // ====================================================
    // PART A: Directed tests
    // ====================================================
    $display("");
    $display("================================================");
    $display("  PART A: dpp_mac_v2 Directed Tests");
    $display("================================================");

    // All eight sign combinations
    check_v2( 8'sd5,  8'sd3,  8'sd4,  16'sd20,  16'sd12, 8'd1);
    check_v2( 8'sd5, -8'sd3,  8'sd4,  16'sd20, -16'sd12, 8'd2);
    check_v2(-8'sd5,  8'sd3,  8'sd4, -16'sd20,  16'sd12, 8'd3);
    check_v2(-8'sd5, -8'sd3,  8'sd4, -16'sd20, -16'sd12, 8'd4);
    check_v2( 8'sd5,  8'sd3, -8'sd4, -16'sd20, -16'sd12, 8'd5);
    check_v2( 8'sd5, -8'sd3, -8'sd4, -16'sd20,  16'sd12, 8'd6);
    check_v2(-8'sd5,  8'sd3, -8'sd4,  16'sd20, -16'sd12, 8'd7);
    check_v2(-8'sd5, -8'sd3, -8'sd4,  16'sd20,  16'sd12, 8'd8);
    // Zero inputs (A2_n=0 edge case — paper formula would fail here with W<0)
    check_v2( 8'sd0,  8'sd3,  8'sd4,  16'sd0,   16'sd12, 8'd9);
    check_v2( 8'sd5,  8'sd0,  8'sd4,  16'sd20,  16'sd0,  8'd10);
    check_v2( 8'sd5,  8'sd0, -8'sd7,  -16'sd35, 16'sd0,  8'd11); // A2=0, W<0
    check_v2( 8'sd0, -8'sd3, -8'sd4,  16'sd0,   16'sd12, 8'd12); // A1=0, A2<0→swapped
    // Saturation corner
    check_v2( 8'sd127, 8'sd127,  8'sd127,  16'sd16129, 16'sd16129, 8'd13);
    check_v2(-8'sd127, 8'sd127, -8'sd127, -16'sd16129, 16'sd16129, 8'd14);
    // -128 saturation: (-128)*5 → (-127)*5 = -635
    check_v2(-8'sd128,  8'sd1,  8'sd5, -16'sd635,  16'sd5, 8'd15);

    $display("");
    $display("  Part A: PASS=%0d  FAIL=%0d", pass_a, fail_a);

    if (fail_a > 0) begin
        $display("  Part A failed — fix dpp_mac_v2 before running Part B.");
        $finish;
    end

    // ====================================================
    // PART B: Exhaustive equivalence (all 256^3 cases)
    // ====================================================
    if (`FULL_TEST) begin
        $display("");
        $display("================================================");
        $display("  PART B: Exhaustive Equivalence (16,777,216 cases)");
        $display("  Comparing V2 vs V1 and V2 vs integer reference.");
        $display("  Expected wall time: ~5 min in Vivado xsim.");
        $display("================================================");

        // Pipelining: apply inputs AFTER posedge+#1, read on NEXT posedge.
        // This avoids a wasted idle cycle between checks.
        // Offset: the first @(posedge clk) below latches the default inputs
        //         (0,0,0) — those outputs are ignored (we never compare them).
        @(posedge clk); #1;

        for (a1_i = -128; a1_i <= 127; a1_i = a1_i + 1) begin
            for (a2_i = -128; a2_i <= 127; a2_i = a2_i + 1) begin
                for (w_i = -128; w_i <= 127; w_i = w_i + 1) begin
                    // Apply inputs (already #1 past previous posedge)
                    A1_in = a1_i[7:0];
                    A2_in = a2_i[7:0];
                    W_in  = w_i[7:0];
                    @(posedge clk); #1;

                    // Outputs now reflect the inputs we just applied
                    ey1 = ref_prod(A1_in, W_in);
                    ey2 = ref_prod(A2_in, W_in);

                    if (Y1_v2 !== Y1_v1 || Y2_v2 !== Y2_v1) begin
                        err_v1 = err_v1 + 1;
                        if (err_v1 <= 8)
                            $display("  [V2!=V1] A1=%4d A2=%4d W=%4d | Y1: v2=%6d v1=%6d | Y2: v2=%6d v1=%6d",
                                $signed(A1_in),$signed(A2_in),$signed(W_in),
                                Y1_v2, Y1_v1, Y2_v2, Y2_v1);
                    end

                    if (Y1_v2 !== ey1 || Y2_v2 !== ey2) begin
                        err_ref = err_ref + 1;
                        if (err_ref <= 8)
                            $display("  [V2!=REF] A1=%4d A2=%4d W=%4d | Y1: got=%6d exp=%6d | Y2: got=%6d exp=%6d",
                                $signed(A1_in),$signed(A2_in),$signed(W_in),
                                Y1_v2, ey1, Y2_v2, ey2);
                    end

                    total = total + 1;
                end
            end
        end

        $display("");
        $display("  Tested : %0d cases", total);
        $display("  V2 vs V1  : %0d mismatches", err_v1);
        $display("  V2 vs REF : %0d mismatches", err_ref);
    end

    // ====================================================
    // Summary
    // ====================================================
    $display("");
    $display("================================================");
    $display("  SUMMARY");
    $display("  Part A (directed)  : PASS=%0d  FAIL=%0d", pass_a, fail_a);
    if (`FULL_TEST) begin
        $display("  Part B (exhaustive): %0d cases tested", total);
        $display("    vs V1  : %0d mismatches", err_v1);
        $display("    vs REF : %0d mismatches", err_ref);
    end
    if (fail_a == 0 && err_v1 == 0 && err_ref == 0)
        $display("  *** ALL TESTS PASSED ***");
    else
        $display("  *** FAILURES DETECTED ***");
    $display("================================================");
    $finish;
end

// ── Watchdog ────────────────────────────────────────────────────
initial begin
    #`TIMEOUT;
    $display("[TIMEOUT] Simulation exceeded %0d ns", `TIMEOUT);
    $finish;
end

endmodule
