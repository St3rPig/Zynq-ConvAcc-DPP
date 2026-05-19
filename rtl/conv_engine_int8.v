`timescale 1ns/1ps
// ================================================================
//  conv_engine_int8.v — INT8 Convolution Engine with DPP MAC
//
//  接口与已验证的 conv_top 完全兼容 (含 state_out 调试端口)
//
//  Pipeline:  BRAM read (1 cyc) → MAC registered output (1 cyc)
//  FSM per output pixel:
//    S_ADDR   (1)        : prime BRAM address, reset accumulators
//    S_PIPE   (1)        : pipeline warmup
//    S_MAC    (IC*9 - 1) : steady-state accumulation
//    S_DRAIN  (1)        : flush pipeline stage 1
//    S_DRAIN2 (1)        : flush pipeline stage 2
//    S_WBACK  (P)        : serial writeback (bias + shift + clamp)
// ================================================================
module conv_engine_int8 #(
    parameter P             = 128,
    parameter MAX_HW        = 16,
    parameter MAX_IC        = 16,
    parameter MAX_OC        = 256,
    parameter DW            = 8,
    parameter ACCW          = 48,
    parameter USE_CPORT_DPP = 0,   // 0=dpp_mac (fabric LUT), 1=dpp_mac_v2 (DSP C-port)
    parameter FEAT_ABITS = $clog2(MAX_IC * MAX_HW * MAX_HW),
    parameter OUT_ABITS  = $clog2(MAX_OC * MAX_HW * MAX_HW),
    parameter OC_BITS    = $clog2(MAX_OC)
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [7:0]  cfg_ic,
    input  wire [8:0]  cfg_oc,
    input  wire [6:0]  cfg_h,
    input  wire [6:0]  cfg_w,
    input  wire [5:0]  cfg_shift,

    input  wire        start,
    output reg         done,
    output reg         busy,
    output reg  [2:0]  state_out,   // FSM state for debug (ILA probe / future AXI)

    input  wire [FEAT_ABITS-1:0]  feat_wr_addr,
    input  wire signed [DW-1:0]   feat_wr_data,
    input  wire                   feat_wr_en,

    input  wire [OC_BITS-1:0]     wgt_wr_oc,
    input  wire [7:0]             wgt_wr_inner,
    input  wire signed [DW-1:0]   wgt_wr_data,
    input  wire                   wgt_wr_en,

    input  wire [OC_BITS-1:0]     bias_wr_addr,
    input  wire signed [31:0]     bias_wr_data,
    input  wire                   bias_wr_en,

    input  wire [OUT_ABITS-1:0]   out_rd_addr,
    output reg  signed [DW-1:0]   out_rd_data
);

// ================================================================
// Derived parameters
// ================================================================
function integer clog2_safe;
    input integer val;
    clog2_safe = (val <= 1) ? 1 : $clog2(val);
endfunction

localparam HW_BITS   = clog2_safe(MAX_HW);
localparam IC_BITS   = clog2_safe(MAX_IC);
localparam P_BITS    = clog2_safe(P);
localparam LOG2P     = (P == 1) ? 0 : $clog2(P);
localparam NGRP      = MAX_OC / P;
localparam GRP_BITS  = clog2_safe(NGRP);
localparam FEAT_DEPTH = MAX_IC * MAX_HW * MAX_HW;
localparam OUT_DEPTH  = MAX_OC * MAX_HW * MAX_HW;
localparam WGT_GRP_STRIDE = MAX_IC * 9;
localparam WGT_DEPTH      = NGRP * WGT_GRP_STRIDE;
localparam WGT_ABITS      = clog2_safe(WGT_DEPTH);
localparam COORD_W = HW_BITS + 2;
localparam [P_BITS-1:0] BANK_MASK = P - 1;

// ================================================================
// Compile-time validation (Vivado 2019.1 compatible)
// ================================================================
initial begin
    if ((P & (P - 1)) != 0)
        $display("ERROR [conv_engine] P=%0d is not a power of 2", P);
    if (MAX_OC % P != 0)
        $display("ERROR [conv_engine] MAX_OC=%0d not divisible by P=%0d", MAX_OC, P);
end

// ================================================================
// Feature memory (BRAM)
// ================================================================
(* ram_style = "block" *)
reg signed [DW-1:0] feat_mem [0 : FEAT_DEPTH - 1];
always @(posedge clk)
    if (feat_wr_en) feat_mem[feat_wr_addr] <= feat_wr_data;

// ================================================================
// Output memory (BRAM)
// ================================================================
(* ram_style = "block" *)
reg signed [DW-1:0] out_mem [0 : OUT_DEPTH - 1];
always @(posedge clk)
    out_rd_data <= out_mem[out_rd_addr];

reg                   out_wr_en;
reg [OUT_ABITS-1:0]  out_wr_addr_r;
reg signed [DW-1:0]  out_wr_data_r;
always @(posedge clk)
    if (out_wr_en) out_mem[out_wr_addr_r] <= out_wr_data_r;

// ================================================================
// Bias memory (distributed)
// ================================================================
(* ram_style = "distributed" *)
reg signed [31:0] bias_mem [0 : MAX_OC - 1];
always @(posedge clk)
    if (bias_wr_en) bias_mem[bias_wr_addr] <= bias_wr_data;

// ================================================================
// Weight banks [P × WGT_DEPTH]
//   depth ≤ 256 → distributed (LUTRAM), else → block (BRAM)
//   P=128, NGRP=2: WGT_DEPTH=288 → block (but 288×8=2304 bits
//     fits in BRAM18K with room to spare)
//   P=256, NGRP=1: WGT_DEPTH=144 → distributed (saves BRAM)
// ================================================================
wire [WGT_ABITS-1:0] wgt_rd_addr;
wire [P*DW-1:0]      wgt_rd_bus;

wire [P_BITS-1:0]    wr_bsel   = wgt_wr_oc[P_BITS-1:0] & BANK_MASK;  // bank = OC mod P
wire [OC_BITS-1:0]   wr_grp_id = wgt_wr_oc >> LOG2P;                  // group = OC div P
wire [WGT_ABITS-1:0] wr_baddr  = wr_grp_id[GRP_BITS-1:0] * WGT_GRP_STRIDE  // row = group_start
                                + {{(WGT_ABITS-8){1'b0}}, wgt_wr_inner};    //     + ic*9 + kh*3 + kw

genvar gi;
generate
// P independent banks, one per OC lane.  Each bank stores weights
// for all groups × IC × 3×3 positions (WGT_DEPTH entries of DW bits).
// WGT_DEPTH ≤ 256: use LUTRAM (fits in 6-LUT slices, saves BRAM).
// WGT_DEPTH > 256: use BRAM (avoids excessive LUT consumption).
for (gi = 0; gi < P; gi = gi + 1) begin : gen_wgt
    if (WGT_DEPTH <= 256) begin : dist
        (* ram_style = "distributed" *)
        reg signed [DW-1:0] mem [0 : WGT_DEPTH - 1];
        always @(posedge clk)
            if (wgt_wr_en && (wr_bsel == gi[P_BITS-1:0]))
                mem[wr_baddr] <= wgt_wr_data;
        reg signed [DW-1:0] rd_r;
        always @(posedge clk)
            rd_r <= mem[wgt_rd_addr];
        assign wgt_rd_bus[gi*DW +: DW] = rd_r;
    end else begin : bram
        (* ram_style = "block" *)
        reg signed [DW-1:0] mem [0 : WGT_DEPTH - 1];
        always @(posedge clk)
            if (wgt_wr_en && (wr_bsel == gi[P_BITS-1:0]))
                mem[wr_baddr] <= wgt_wr_data;
        reg signed [DW-1:0] rd_r;
        always @(posedge clk)
            rd_r <= mem[wgt_rd_addr];
        assign wgt_rd_bus[gi*DW +: DW] = rd_r;
    end
end
endgenerate

// ================================================================
// MAC datapath
// ================================================================
wire signed [2*DW-1:0] mac_prod [0 : P-1];

reg signed [DW-1:0] feat_data_r;
reg                 in_bounds_r;
wire signed [DW-1:0] feat_masked = in_bounds_r ? feat_data_r : {DW{1'b0}};

generate
if (P == 1) begin : gen_mac_single
    wire signed [DW-1:0] wgt_val = wgt_rd_bus[DW-1:0];
    (* use_dsp = "yes" *)
    reg signed [2*DW-1:0] prod_r;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) prod_r <= 0;
        else        prod_r <= feat_masked * wgt_val;
    assign mac_prod[0] = prod_r;
end else begin : gen_mac_dpp
    for (genvar mi = 0; mi < P/2; mi = mi + 1) begin : u_dpp
        wire signed [DW-1:0] wgt_even = wgt_rd_bus[(2*mi)*DW +: DW];
        wire signed [DW-1:0] wgt_odd  = wgt_rd_bus[(2*mi+1)*DW +: DW];

        if (USE_CPORT_DPP == 0) begin : v1
            dpp_mac mac_inst (
                .clk   (clk),
                .rst_n (rst_n),
                .A1    (wgt_even),
                .A2    (wgt_odd),
                .W     (feat_masked),
                .Y1    (mac_prod[2*mi]),
                .Y2    (mac_prod[2*mi+1])
            );
        end else begin : v2
            dpp_mac_v2 mac_inst (
                .clk   (clk),
                .rst_n (rst_n),
                .A1    (wgt_even),
                .A2    (wgt_odd),
                .W     (feat_masked),
                .Y1    (mac_prod[2*mi]),
                .Y2    (mac_prod[2*mi+1])
            );
        end
    end
end
endgenerate

// ================================================================
// FSM encoding
// ================================================================
localparam [2:0]
    S_IDLE   = 3'd0,
    S_ADDR   = 3'd1,
    S_PIPE   = 3'd2,
    S_MAC    = 3'd3,
    S_DRAIN  = 3'd4,
    S_DRAIN2 = 3'd5,
    S_WBACK  = 3'd6,
    S_DONE   = 3'd7;

reg [2:0] state;

// ================================================================
// FSM counters
// ================================================================
reg [IC_BITS-1:0]   ic_cnt;
reg [1:0]           kh_cnt, kw_cnt;
reg [HW_BITS-1:0]   oh, ow;
reg [GRP_BITS-1:0]  grp_cnt;
reg [P_BITS-1:0]    p_wr;
reg [WGT_ABITS-1:0] grp_wgt_base;
reg [7:0]           ic_wgt_off;

// ================================================================
// Group termination (OC-domain, overflow-safe)
// ================================================================
reg [9:0] oc_after_grp;
always @(*) begin
    oc_after_grp = 10'd0;
    oc_after_grp[GRP_BITS-1:0] = grp_cnt;
    oc_after_grp = (oc_after_grp + 10'd1) << LOG2P;
end
wire grp_is_last = (oc_after_grp >= {1'b0, cfg_oc});

// ================================================================
// Address computation
//
// COORD_W = HW_BITS + 2 gives a signed extended coordinate:
//   bit[COORD_W-1]     = sign (1 → negative, i.e. outside top/left pad)
//   bits[COORD_W-2 : 0] = magnitude for upper-bound comparison
//
// ih_s = oh + kh_cnt - 1  (signed; -1 accounts for pad=1)
// ih_valid: sign bit must be 0 (non-negative) AND value < cfg_h
//   cfg_h[COORD_W-2:0] (not cfg_h[HW_BITS-1:0]) is required so that
//   cfg_h=16 (0x10) zero-extends correctly into COORD_W bits.
//   Using [HW_BITS-1:0] would truncate to 0 for power-of-2 sizes,
//   incorrectly marking the last row as valid.
// ================================================================
wire signed [COORD_W-1:0] ih_s =
    $signed({{(COORD_W-HW_BITS){1'b0}}, oh}) +
    $signed({{(COORD_W-2){1'b0}}, kh_cnt})   -
    $signed({{(COORD_W-1){1'b0}}, 1'b1});

wire signed [COORD_W-1:0] iw_s =
    $signed({{(COORD_W-HW_BITS){1'b0}}, ow}) +
    $signed({{(COORD_W-2){1'b0}}, kw_cnt})   -
    $signed({{(COORD_W-1){1'b0}}, 1'b1});

wire ih_valid = ~ih_s[COORD_W-1] && (ih_s[COORD_W-2:0] < cfg_h[COORD_W-2:0]);
wire iw_valid = ~iw_s[COORD_W-1] && (iw_s[COORD_W-2:0] < cfg_w[COORD_W-2:0]);
wire in_bounds = ih_valid && iw_valid;

wire [FEAT_ABITS-1:0] feat_rd_addr_w =
    {ic_cnt, ih_s[HW_BITS-1:0], iw_s[HW_BITS-1:0]};

wire [3:0] kh_times_3 = {kh_cnt, 1'b0} + {2'b00, kh_cnt};
assign wgt_rd_addr = grp_wgt_base
                   + {{(WGT_ABITS-8){1'b0}}, ic_wgt_off}
                   + {{(WGT_ABITS-4){1'b0}}, kh_times_3}
                   + {{(WGT_ABITS-2){1'b0}}, kw_cnt};

// ================================================================
// Feature pipeline register
// ================================================================
always @(posedge clk) begin
    feat_data_r <= feat_mem[feat_rd_addr_w];
    in_bounds_r <= in_bounds;
end

// ================================================================
// Accumulators
// ================================================================
reg signed [ACCW-1:0] acc [0 : P-1];

// ================================================================
// Writeback datapath
// ================================================================
wire [OC_BITS-1:0] oc_wr_idx = (grp_cnt << LOG2P) + p_wr;
wire [OUT_ABITS-1:0] out_wr_addr_w = {oc_wr_idx, oh, ow};
wire signed [31:0]     bias_val    = bias_mem[oc_wr_idx];
wire signed [ACCW-1:0] acc_biased  = acc[p_wr] + $signed(bias_val);
wire signed [ACCW-1:0] acc_shifted = acc_biased >>> cfg_shift;

localparam signed [ACCW-1:0] SAT_POS =  {{(ACCW-DW){1'b0}}, {(DW-1){1'b1}}};
localparam signed [ACCW-1:0] SAT_NEG = -SAT_POS;

wire signed [DW-1:0] clamped =
    (acc_shifted > SAT_POS) ? SAT_POS[DW-1:0] :
    (acc_shifted < SAT_NEG) ? SAT_NEG[DW-1:0] :
    acc_shifted[DW-1:0];

// ================================================================
// Main FSM
//
// Pipeline timing:
//   Cycle N   (S_MAC) : address[k] on BRAM input
//   Cycle N+1         : feat_data_r = data[k], MAC computes
//   Cycle N+2 (S_MAC) : mac_prod[k] valid → accumulate
//
// S_ADDR primes address[0], S_PIPE warms pipeline with address[1],
// S_MAC accumulates products[0..last-2] while sending addresses[2..last].
// S_DRAIN accumulates product[last-1], S_DRAIN2 accumulates product[last].
// ================================================================
localparam [WGT_ABITS-1:0] WGT_GRP_STRIDE_W = WGT_GRP_STRIDE;
integer fpi;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state         <= S_IDLE;
        state_out     <= S_IDLE;
        done          <= 1'b0;
        busy          <= 1'b0;
        ic_cnt        <= {IC_BITS{1'b0}};
        kh_cnt        <= 2'd0;
        kw_cnt        <= 2'd0;
        oh            <= {HW_BITS{1'b0}};
        ow            <= {HW_BITS{1'b0}};
        grp_cnt       <= {GRP_BITS{1'b0}};
        p_wr          <= {P_BITS{1'b0}};
        grp_wgt_base  <= {WGT_ABITS{1'b0}};
        ic_wgt_off    <= 8'd0;
        out_wr_en     <= 1'b0;
        out_wr_addr_r <= {OUT_ABITS{1'b0}};
        out_wr_data_r <= {DW{1'b0}};
        for (fpi = 0; fpi < P; fpi = fpi + 1)
            acc[fpi] <= {ACCW{1'b0}};
    end else begin
        done      <= 1'b0;
        out_wr_en <= 1'b0;
        state_out <= state;

        case (state)

        S_IDLE: begin
            if (start) begin
                busy         <= 1'b1;
                oh           <= {HW_BITS{1'b0}};
                ow           <= {HW_BITS{1'b0}};
                grp_cnt      <= {GRP_BITS{1'b0}};
                grp_wgt_base <= {WGT_ABITS{1'b0}};
                ic_cnt       <= {IC_BITS{1'b0}};
                kh_cnt       <= 2'd0;
                kw_cnt       <= 2'd0;
                ic_wgt_off   <= 8'd0;
                state        <= S_ADDR;
            end
        end

        S_ADDR: begin
            for (fpi = 0; fpi < P; fpi = fpi + 1)
                acc[fpi] <= {ACCW{1'b0}};
            kw_cnt <= 2'd1;
            state  <= S_PIPE;
        end

        // Pipeline warmup: advance counter once, no accumulation yet
        S_PIPE: begin
            if (kw_cnt == 2'd2) begin
                kw_cnt <= 2'd0;
                if (kh_cnt == 2'd2) begin
                    kh_cnt     <= 2'd0;
                    ic_cnt     <= ic_cnt + 1;
                    ic_wgt_off <= ic_wgt_off + 8'd9;
                end else
                    kh_cnt <= kh_cnt + 1;
            end else
                kw_cnt <= kw_cnt + 1;
            state <= S_MAC;
        end

        // Steady-state: accumulate mac_prod AND advance address
        S_MAC: begin
            // Accumulate (mac_prod is valid from 2 cycles ago)
            for (fpi = 0; fpi < P; fpi = fpi + 1)
                acc[fpi] <= acc[fpi] + $signed(mac_prod[fpi]);

            // Check if we just sent the LAST address
            if (ic_cnt == cfg_ic[IC_BITS-1:0] - 1'b1
                && kh_cnt == 2'd2 && kw_cnt == 2'd2) begin
                p_wr  <= {P_BITS{1'b0}};
                state <= S_DRAIN;
            end else begin
                // Advance 3×3×IC address (NESTED if-else, not flat)
                if (kw_cnt == 2'd2) begin
                    kw_cnt <= 2'd0;
                    if (kh_cnt == 2'd2) begin
                        kh_cnt     <= 2'd0;
                        ic_cnt     <= ic_cnt + 1;
                        ic_wgt_off <= ic_wgt_off + 8'd9;
                    end else
                        kh_cnt <= kh_cnt + 1;
                end else
                    kw_cnt <= kw_cnt + 1;
            end
        end

        // Flush pipeline stage 1: accumulate product[last-1]
        S_DRAIN: begin
            for (fpi = 0; fpi < P; fpi = fpi + 1)
                acc[fpi] <= acc[fpi] + $signed(mac_prod[fpi]);
            state <= S_DRAIN2;
        end

        // Flush pipeline stage 2: accumulate product[last]
        S_DRAIN2: begin
            for (fpi = 0; fpi < P; fpi = fpi + 1)
                acc[fpi] <= acc[fpi] + $signed(mac_prod[fpi]);
            state <= S_WBACK;
        end

        S_WBACK: begin
            out_wr_en     <= 1'b1;
            out_wr_addr_r <= out_wr_addr_w;
            out_wr_data_r <= clamped;

            if (p_wr == P - 1) begin
                p_wr       <= {P_BITS{1'b0}};
                ic_cnt     <= {IC_BITS{1'b0}};
                kh_cnt     <= 2'd0;
                kw_cnt     <= 2'd0;
                ic_wgt_off <= 8'd0;

                if (ow == cfg_w[HW_BITS-1:0] - 1'b1) begin
                    ow <= {HW_BITS{1'b0}};
                    if (oh == cfg_h[HW_BITS-1:0] - 1'b1) begin
                        oh <= {HW_BITS{1'b0}};
                        if (grp_is_last)
                            state <= S_DONE;
                        else begin
                            grp_cnt      <= grp_cnt + 1;
                            grp_wgt_base <= grp_wgt_base + WGT_GRP_STRIDE_W;
                            state        <= S_ADDR;
                        end
                    end else begin
                        oh    <= oh + 1;
                        state <= S_ADDR;
                    end
                end else begin
                    ow    <= ow + 1;
                    state <= S_ADDR;
                end
            end else
                p_wr <= p_wr + 1;
        end

        S_DONE: begin
            done  <= 1'b1;
            busy  <= 1'b0;
            state <= S_IDLE;
        end

        default: begin
            state <= S_IDLE;
            done  <= 1'b0;
            busy  <= 1'b0;
        end

        endcase
    end
end

endmodule
