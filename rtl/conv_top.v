`timescale 1ns/1ps
// ================================================================
//  conv_top.v — AXI-Lite slave wrapper for conv_engine_int8
//
//  Platform : xc7z015clg485-2  |  Vivado 2019.1  |  PYNQ v2.4
//  Clock    : FCLK_CLK0 (parameterised, default 50 MHz)
//
//  Key design decisions:
//    1. Synchronous reset release (2-stage synchroniser) — avoids
//       metastability on the ~20 k FFs when P=256.
//    2. AXI-Lite handshake supports AW/W arriving in any order.
//    3. Cycle counter measures only PL computation (start→done).
//    4. Port widths derived from engine parameters (no magic numbers).
//
//  Register map (byte address, 32-bit words):
//  ┌────────┬──────────────┬─────┬──────────────────────────────────┐
//  │ Offset │ Name         │ R/W │ Description                      │
//  ├────────┼──────────────┼─────┼──────────────────────────────────┤
//  │ 0x00   │ CTRL         │ R/W │ W: bit0=start   R: bit1=busy     │
//  │ 0x04   │ CFG_ICOC     │  W  │ [24:16]=OC  [7:0]=IC             │
//  │ 0x08   │ CFG_HW       │  W  │ [22:16]=H   [6:0]=W              │
//  │ 0x0C   │ CFG_SHIFT    │  W  │ [5:0]=right-shift amount         │
//  │ 0x10   │ FEAT_WR      │  W  │ [27:16]=addr  [DW-1:0]=INT8      │
//  │ 0x14   │ WGT_WR_OC    │  W  │ [7:0]=oc index (latch)           │
//  │ 0x18   │ WGT_WR       │  W  │ [23:16]=inner [DW-1:0]=INT8      │
//  │ 0x1C   │ BIAS_ADDR    │  W  │ [7:0]=oc index (latch)           │
//  │ 0x20   │ BIAS_DATA    │  W  │ INT32, triggers write            │
//  │ 0x24   │ OUT_ADDR     │  W  │ [15:0]=read address (latch)      │
//  │ 0x28   │ OUT_DATA     │  R  │ [7:0]=INT8 result (sign-extended) │
//  │ 0x2C   │ CYCLE_LO     │  R  │ compute cycles [31:0]            │
//  │ 0x30   │ CYCLE_HI     │  R  │ compute cycles [47:32]           │
//  └────────┴──────────────┴─────┴──────────────────────────────────┘
// ================================================================
module conv_top #(
    parameter P             = 128,
    parameter MAX_HW        = 16,
    parameter MAX_IC        = 16,
    parameter MAX_OC        = 256,
    parameter DW            = 8,
    parameter ACCW          = 48,
    parameter USE_CPORT_DPP = 0,   // 0=dpp_mac (V1), 1=dpp_mac_v2 (C-port)
    parameter C_S_AXI_DATA_WIDTH = 32,
    parameter C_S_AXI_ADDR_WIDTH = 6
)(
    input  wire        s_axi_aclk,
    input  wire        s_axi_aresetn,

    // AXI-Lite write address channel
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] s_axi_awaddr,
    input  wire                           s_axi_awvalid,
    output reg                            s_axi_awready,

    // AXI-Lite write data channel
    input  wire [C_S_AXI_DATA_WIDTH-1:0]   s_axi_wdata,
    input  wire [C_S_AXI_DATA_WIDTH/8-1:0] s_axi_wstrb,
    input  wire                             s_axi_wvalid,
    output reg                              s_axi_wready,

    // AXI-Lite write response channel
    output reg  [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,

    // AXI-Lite read address channel
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] s_axi_araddr,
    input  wire                           s_axi_arvalid,
    output reg                            s_axi_arready,

    // AXI-Lite read data channel
    output reg  [C_S_AXI_DATA_WIDTH-1:0] s_axi_rdata,
    output reg  [1:0]                     s_axi_rresp,
    output reg                            s_axi_rvalid,
    input  wire                           s_axi_rready
);

// ================================================================
// Derived parameters (mirrors conv_engine_int8 localparams)
// ================================================================
localparam FEAT_DEPTH = MAX_IC * MAX_HW * MAX_HW;
localparam FEAT_ABITS = (FEAT_DEPTH <= 1) ? 1 : $clog2(FEAT_DEPTH);
localparam OUT_DEPTH  = MAX_OC * MAX_HW * MAX_HW;
localparam OUT_ABITS  = (OUT_DEPTH  <= 1) ? 1 : $clog2(OUT_DEPTH);
localparam OC_BITS    = (MAX_OC <= 1) ? 1 : $clog2(MAX_OC);

wire clk = s_axi_aclk;

// ================================================================
// Section 1 : Reset synchroniser  (async assert, sync release)
//
//   s_axi_aresetn is driven by the PS and may have significant
//   skew across the PL fabric.  The synchroniser ensures all FFs
//   see a clean, glitch-free, clock-synchronous deassertion.
//
//   Cost: 2 FFs + negligible routing.
// ================================================================
reg [1:0] rst_sync_pipe;
wire      rst_n;   // synchronised active-low reset for all PL logic

always @(posedge clk or negedge s_axi_aresetn) begin
    if (!s_axi_aresetn)
        rst_sync_pipe <= 2'b00;
    else
        rst_sync_pipe <= {rst_sync_pipe[0], 1'b1};
end
assign rst_n = rst_sync_pipe[1];

// ================================================================
// Section 2 : Configuration registers
// ================================================================
reg [7:0]  cfg_ic;
reg [8:0]  cfg_oc;
reg [6:0]  cfg_h;
reg [6:0]  cfg_w;
reg [5:0]  cfg_shift;

// ================================================================
// Section 3 : Engine control & data interface signals
// ================================================================
reg                        eng_start;
wire                       eng_done;
wire                       eng_busy;
wire [2:0]                 eng_state_out; // FSM state debug port

// Feature write
reg [FEAT_ABITS-1:0]     feat_wr_addr;
reg signed [DW-1:0]      feat_wr_data;
reg                       feat_wr_en;

// Weight write
reg [OC_BITS-1:0]        wgt_wr_oc;
reg [7:0]                wgt_wr_inner;
reg signed [DW-1:0]      wgt_wr_data;
reg                       wgt_wr_en;
reg [OC_BITS-1:0]        wgt_oc_latch;

// Bias write
reg [OC_BITS-1:0]        bias_wr_addr;
reg signed [31:0]        bias_wr_data;
reg                       bias_wr_en;
reg [OC_BITS-1:0]        bias_addr_latch;

// Output read
reg  [OUT_ABITS-1:0]     out_rd_addr;
wire signed [DW-1:0]     out_rd_data;

// ================================================================
// Section 4 : conv_engine_int8 instantiation
// ================================================================
conv_engine_int8 #(
    .P             (P),
    .MAX_HW        (MAX_HW),
    .MAX_IC        (MAX_IC),
    .MAX_OC        (MAX_OC),
    .DW            (DW),
    .ACCW          (ACCW),
    .USE_CPORT_DPP (USE_CPORT_DPP),
    .FEAT_ABITS    (FEAT_ABITS),
    .OUT_ABITS     (OUT_ABITS),
    .OC_BITS       (OC_BITS)
) u_engine (
    .clk          (clk),
    .rst_n        (rst_n),
    .cfg_ic       (cfg_ic),
    .cfg_oc       (cfg_oc),
    .cfg_h        (cfg_h),
    .cfg_w        (cfg_w),
    .cfg_shift    (cfg_shift),
    .start        (eng_start),
    .done         (eng_done),
    .busy         (eng_busy),
    .state_out    (eng_state_out),
    .feat_wr_addr (feat_wr_addr),
    .feat_wr_data (feat_wr_data),
    .feat_wr_en   (feat_wr_en),
    .wgt_wr_oc    (wgt_wr_oc),
    .wgt_wr_inner (wgt_wr_inner),
    .wgt_wr_data  (wgt_wr_data),
    .wgt_wr_en    (wgt_wr_en),
    .bias_wr_addr (bias_wr_addr),
    .bias_wr_data (bias_wr_data),
    .bias_wr_en   (bias_wr_en),
    .out_rd_addr  (out_rd_addr),
    .out_rd_data  (out_rd_data)
);

// ================================================================
// Section 5 : Cycle counter  (start → done, exclusive)
//
//   Counts the number of clock cycles between start assertion and
//   done assertion.  The cycle when start fires counts as cycle 0;
//   the cycle when done fires is NOT counted (done signals
//   completion, not work).
//
//   Counter is latched when counting stops, readable any time.
// ================================================================
reg [47:0] cycle_cnt;
reg        counting;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        cycle_cnt <= 48'd0;
        counting  <= 1'b0;
    end else begin
        if (eng_start) begin
            cycle_cnt <= 48'd0;
            counting  <= 1'b1;
        end else if (eng_done) begin
            counting  <= 1'b0;
            // cycle_cnt retains final value for readback
        end else if (counting) begin
            cycle_cnt <= cycle_cnt + 48'd1;
        end
    end
end

// ================================================================
// Section 6 : AXI-Lite write channel
//
//   AW and W can arrive in any order.  We latch each independently
//   (aw_done / w_done), then process the write when both are ready.
//   bresp is issued in the same cycle as the register side-effect.
//   bvalid is held until bready confirms reception.
// ================================================================
reg        aw_done;
reg [5:0]  aw_addr_r;
reg        w_done;
reg [31:0] w_data_r;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        s_axi_awready  <= 1'b0;
        s_axi_wready   <= 1'b0;
        s_axi_bvalid   <= 1'b0;
        s_axi_bresp    <= 2'b00;
        aw_done         <= 1'b0;
        w_done          <= 1'b0;
        aw_addr_r       <= 6'd0;
        w_data_r        <= 32'd0;

        // Configuration defaults
        cfg_ic          <= 8'd16;
        cfg_oc          <= 9'd256;
        cfg_h           <= 7'd16;
        cfg_w           <= 7'd16;
        cfg_shift       <= 6'd7;

        // Pulse/control defaults
        eng_start       <= 1'b0;
        feat_wr_en      <= 1'b0;
        feat_wr_addr    <= {FEAT_ABITS{1'b0}};
        feat_wr_data    <= {DW{1'b0}};
        wgt_wr_en       <= 1'b0;
        wgt_wr_oc       <= {OC_BITS{1'b0}};
        wgt_wr_inner    <= 8'd0;
        wgt_wr_data     <= {DW{1'b0}};
        wgt_oc_latch    <= {OC_BITS{1'b0}};
        bias_wr_en      <= 1'b0;
        bias_wr_addr    <= {OC_BITS{1'b0}};
        bias_wr_data    <= 32'd0;
        bias_addr_latch <= {OC_BITS{1'b0}};
        out_rd_addr     <= {OUT_ABITS{1'b0}};
    end else begin

        // ---- Self-clearing pulses ----
        eng_start  <= 1'b0;
        feat_wr_en <= 1'b0;
        wgt_wr_en  <= 1'b0;
        bias_wr_en <= 1'b0;

        // ---- AW channel: latch address ----
        if (s_axi_awvalid && !aw_done) begin
            s_axi_awready <= 1'b1;
            aw_addr_r     <= s_axi_awaddr[5:0];
            aw_done       <= 1'b1;
        end else begin
            s_axi_awready <= 1'b0;
        end

        // ---- W channel: latch data ----
        if (s_axi_wvalid && !w_done) begin
            s_axi_wready <= 1'b1;
            w_data_r     <= s_axi_wdata;
            w_done       <= 1'b1;
        end else begin
            s_axi_wready <= 1'b0;
        end

        // ---- Process write when both channels complete ----
        if (aw_done && w_done) begin
            aw_done      <= 1'b0;
            w_done       <= 1'b0;
            s_axi_bvalid <= 1'b1;
            s_axi_bresp  <= 2'b00;     // OKAY

            case (aw_addr_r)
                // 0x00 CTRL: bit[0] = start (write-1-to-trigger)
                6'h00: begin
                    if (w_data_r[0] && !eng_busy)
                        eng_start <= 1'b1;
                end

                // 0x04 CFG_ICOC: [24:16]=OC, [7:0]=IC
                6'h04: begin
                    cfg_ic <= w_data_r[7:0];
                    cfg_oc <= w_data_r[24:16];
                end

                // 0x08 CFG_HW: [22:16]=H, [6:0]=W
                6'h08: begin
                    cfg_w <= w_data_r[6:0];
                    cfg_h <= w_data_r[22:16];
                end

                // 0x0C CFG_SHIFT: [5:0]=shift
                6'h0C: begin
                    cfg_shift <= w_data_r[5:0];
                end

                // 0x10 FEAT_WR: [27:16]=addr, [DW-1:0]=data
                6'h10: begin
                    feat_wr_addr <= w_data_r[FEAT_ABITS+15:16];
                    feat_wr_data <= $signed(w_data_r[DW-1:0]);
                    feat_wr_en   <= 1'b1;
                end

                // 0x14 WGT_WR_OC: [7:0]=oc latch
                6'h14: begin
                    wgt_oc_latch <= w_data_r[OC_BITS-1:0];
                end

                // 0x18 WGT_WR: [23:16]=inner, [DW-1:0]=data
                6'h18: begin
                    wgt_wr_oc    <= wgt_oc_latch;
                    wgt_wr_inner <= w_data_r[23:16];
                    wgt_wr_data  <= $signed(w_data_r[DW-1:0]);
                    wgt_wr_en    <= 1'b1;
                end

                // 0x1C BIAS_ADDR: [7:0]=oc latch
                6'h1C: begin
                    bias_addr_latch <= w_data_r[OC_BITS-1:0];
                end

                // 0x20 BIAS_DATA: INT32 data, triggers write
                6'h20: begin
                    bias_wr_addr <= bias_addr_latch;
                    bias_wr_data <= $signed(w_data_r);
                    bias_wr_en   <= 1'b1;
                end

                // 0x24 OUT_ADDR: [15:0]=read address latch
                6'h24: begin
                    out_rd_addr <= w_data_r[OUT_ABITS-1:0];
                end

                default: ; // ignore writes to undefined registers
            endcase
        end

        // ---- B channel: clear bvalid on handshake ----
        if (s_axi_bvalid && s_axi_bready)
            s_axi_bvalid <= 1'b0;
    end
end

// ================================================================
// Section 7 : AXI-Lite read channel
//
//   Single-cycle arready pulse, rdata available one cycle later.
//   rvalid held until rready confirms reception.
// ================================================================
reg [5:0] ar_addr_r;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        s_axi_arready <= 1'b0;
        s_axi_rvalid  <= 1'b0;
        s_axi_rdata   <= 32'd0;
        s_axi_rresp   <= 2'b00;
        ar_addr_r     <= 6'd0;
    end else begin

        // ---- AR channel: accept read address ----
        if (s_axi_arvalid && !s_axi_rvalid) begin
            s_axi_arready <= 1'b1;
            ar_addr_r     <= s_axi_araddr[5:0];
        end else begin
            s_axi_arready <= 1'b0;
        end

        // ---- R channel: present data one cycle after AR handshake ----
        if (s_axi_arready) begin
            s_axi_rvalid <= 1'b1;
            s_axi_rresp  <= 2'b00;  // OKAY

            case (ar_addr_r)
                // 0x00 CTRL: bit[1]=busy
                6'h00:   s_axi_rdata <= {30'd0, eng_busy, 1'b0};

                // 0x28 OUT_DATA: sign-extend INT8 to 32 bits
                6'h28:   s_axi_rdata <= {{(32-DW){out_rd_data[DW-1]}},
                                          out_rd_data};

                // 0x2C CYCLE_LO: lower 32 bits
                6'h2C:   s_axi_rdata <= cycle_cnt[31:0];

                // 0x30 CYCLE_HI: upper 16 bits
                6'h30:   s_axi_rdata <= {16'd0, cycle_cnt[47:32]};

                default: s_axi_rdata <= 32'd0;
            endcase
        end

        // ---- R channel: clear rvalid on handshake ----
        if (s_axi_rvalid && s_axi_rready)
            s_axi_rvalid <= 1'b0;
    end
end

endmodule
