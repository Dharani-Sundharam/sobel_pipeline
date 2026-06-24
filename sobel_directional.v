// =============================================================================
// sobel_directional.v
// Project : Tang Nano 4K — Sci-Fi HUD AR Edge Pipeline
//
// Purpose
// -------
// Accepts the blurred 8-bit grayscale stream and calculates:
//   1. Edge Magnitude (L1 Norm: |Gx| + |Gy|)
//   2. Edge Direction Code (0=Horizontal, 1=Vertical, 2=Diagonal)
//
// BRAM usage : 2 × BSRAMb  (one 640×8 line buffer each)
// Multipliers: ZERO — uses simple adder trees, shifts, and abs() logic.
//
// Direction Logic (Multiplier-Free Canny-style Quantization)
// ----------------------------------------------------------
// Standard Canny categorizes angles into 0, 45, 90, 135 degrees using
// boundaries at tan(22.5°) ≈ 0.414 and tan(67.5°) ≈ 2.414.
//
// We approximate this using shifts (×2 and ÷2):
//   If |Gx| > 2 × |Gy|  → Vertical Edge   (Code 1)  [gradient is horizontal]
//   If |Gy| > 2 × |Gx|  → Horizontal Edge (Code 0)  [gradient is vertical]
//   Otherwise           → Diagonal Edge   (Code 2)
// =============================================================================

`timescale 1ns / 1ps

module sobel_directional #(
    parameter H_ACTIVE = 640,
    parameter V_ACTIVE = 480
)(
    input  wire        clk,
    input  wire        rst_n,

    // Input: Blurred grayscale stream
    input  wire        blur_vs,
    input  wire        blur_href,
    input  wire        blur_valid,
    input  wire [7:0]  blur_data,

    // Output: Magnitude and Direction
    output reg         sobel_vs,
    output reg         sobel_href,
    output reg         sobel_valid,
    output reg  [7:0]  sobel_mag,
    output reg  [1:0]  sobel_dir    // 0=Horiz, 1=Vert, 2=Diag
);

// ─────────────────────────────────────────────────────────────────────────────
// 1.  Sync edge detection & counters
// ─────────────────────────────────────────────────────────────────────────────
reg blur_vs_d, blur_href_d;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin blur_vs_d <= 1'b0; blur_href_d <= 1'b0; end
    else        begin blur_vs_d <= blur_vs; blur_href_d <= blur_href; end
end

wire frame_start = blur_vs  & ~blur_vs_d;
wire href_fall   = blur_href_d & ~blur_href;

reg [$clog2(H_ACTIVE)-1:0] h_cnt;
reg [$clog2(V_ACTIVE)-1:0] v_cnt;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin h_cnt <= 0; v_cnt <= 0; end
    else begin
        if (frame_start) begin
            h_cnt <= 0; v_cnt <= 0;
        end else if (blur_valid) begin
            h_cnt <= (h_cnt == H_ACTIVE-1) ? 0 : h_cnt + 1'b1;
        end else if (href_fall) begin
            if (v_cnt < V_ACTIVE-1) v_cnt <= v_cnt + 1'b1;
        end
    end
end

// ─────────────────────────────────────────────────────────────────────────────
// 2.  BRAM ping-pong line buffers (2 BSRAMb used)
// ─────────────────────────────────────────────────────────────────────────────
(* ram_style = "block" *) reg [7:0] bram0 [0:H_ACTIVE-1];
(* ram_style = "block" *) reg [7:0] bram1 [0:H_ACTIVE-1];

reg line_sel;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)           line_sel <= 1'b0;
    else if (frame_start) line_sel <= 1'b0;
    else if (href_fall)   line_sel <= ~line_sel;
end

always @(posedge clk) begin
    if (blur_valid) begin
        if (!line_sel) bram0[h_cnt] <= blur_data;
        else           bram1[h_cnt] <= blur_data;
    end
end

reg [7:0] bram0_rd, bram1_rd;
always @(posedge clk) begin
    bram0_rd <= bram0[h_cnt];
    bram1_rd <= bram1[h_cnt];
end

wire [7:0] old_line = line_sel ? bram1_rd : bram0_rd;
wire [7:0] mid_line = line_sel ? bram0_rd : bram1_rd;

// ─────────────────────────────────────────────────────────────────────────────
// 3.  Pipeline delay & shift registers
// ─────────────────────────────────────────────────────────────────────────────
reg        valid_d1, valid_d2;
reg [7:0]  data_d1;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        valid_d1 <= 1'b0; valid_d2 <= 1'b0; data_d1  <= 8'd0;
    end else begin
        valid_d1 <= blur_valid;
        valid_d2 <= valid_d1;
        if (blur_valid) data_d1 <= blur_data;
    end
end

reg [7:0] sr0_0, sr0_1, sr0_2;
reg [7:0] sr1_0, sr1_1, sr1_2;
reg [7:0] sr2_0, sr2_1, sr2_2;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        sr0_0<=0; sr0_1<=0; sr0_2<=0;
        sr1_0<=0; sr1_1<=0; sr1_2<=0;
        sr2_0<=0; sr2_1<=0; sr2_2<=0;
    end else if (valid_d1) begin
        sr0_0 <= sr0_1;  sr0_1 <= sr0_2;  sr0_2 <= old_line;
        sr1_0 <= sr1_1;  sr1_1 <= sr1_2;  sr1_2 <= mid_line;
        sr2_0 <= sr2_1;  sr2_1 <= sr2_2;  sr2_2 <= data_d1;
    end
end

// ─────────────────────────────────────────────────────────────────────────────
// 4.  Sobel Kernel & Absolute Value
//
//  Gx: [-1  0 +1]   Gy: [+1 +2 +1]
//      [-2  0 +2]       [ 0  0  0]
//      [-1  0 +1]       [-1 -2 -1]
// ─────────────────────────────────────────────────────────────────────────────
wire [7:0] p00=sr0_0, p01=sr0_1, p02=sr0_2;
wire [7:0] p10=sr1_0,            p12=sr1_2;
wire [7:0] p20=sr2_0, p21=sr2_1, p22=sr2_2;

// Adders (10-bit wide to prevent overflow: 255*4 = 1020 max)
wire [9:0] gx_pos = {2'b0, p02} + {1'b0, p12, 1'b0} + {2'b0, p22};
wire [9:0] gx_neg = {2'b0, p00} + {1'b0, p10, 1'b0} + {2'b0, p20};

wire [9:0] gy_pos = {2'b0, p00} + {1'b0, p01, 1'b0} + {2'b0, p02};
wire [9:0] gy_neg = {2'b0, p20} + {1'b0, p21, 1'b0} + {2'b0, p22};

// Absolute differences
wire [9:0] abs_gx = (gx_pos > gx_neg) ? (gx_pos - gx_neg) : (gx_neg - gx_pos);
wire [9:0] abs_gy = (gy_pos > gy_neg) ? (gy_pos - gy_neg) : (gy_neg - gy_pos);

// Magnitude = |Gx| + |Gy| (L1 norm, bounded to 255)
wire [10:0] mag_sum = abs_gx + abs_gy;
wire [7:0]  mag_clamped = (mag_sum > 255) ? 8'd255 : mag_sum[7:0];

// ─────────────────────────────────────────────────────────────────────────────
// 5.  Direction Logic
// ─────────────────────────────────────────────────────────────────────────────
// If |Gx| > 2 * |Gy|  --> Vertical Edge (Code 1)
// If |Gy| > 2 * |Gx|  --> Horizontal Edge (Code 0)
// Else                --> Diagonal Edge (Code 2)
wire [10:0] gx_x2 = {abs_gx, 1'b0};
wire [10:0] gy_x2 = {abs_gy, 1'b0};

wire is_vert  = (abs_gx > gy_x2);
wire is_horiz = (abs_gy > gx_x2);

wire [1:0] dir_code = is_vert  ? 2'd1 :
                      is_horiz ? 2'd0 : 
                                 2'd2 ; // Diagonal

// ─────────────────────────────────────────────────────────────────────────────
// 6.  Output Registers & Sync Delay
// ─────────────────────────────────────────────────────────────────────────────
wire in_active = valid_d2;

reg [2:0] vs_sr, href_sr;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        vs_sr <= 0; href_sr <= 0;
    end else begin
        vs_sr   <= {vs_sr[1:0],   blur_vs};
        href_sr <= {href_sr[1:0], blur_href};
    end
end

reg [9:0] h_cnt_d1, h_cnt_d2;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        h_cnt_d1 <= 10'd0;
        h_cnt_d2 <= 10'd0;
    end else begin
        if (blur_valid) h_cnt_d1 <= h_cnt;
        if (valid_d1)   h_cnt_d2 <= h_cnt_d1;
    end
end

wire border_mask = (h_cnt_d2 < 2) || (v_cnt < 2) || (h_cnt_d2 > H_ACTIVE-2) || (v_cnt > V_ACTIVE-2);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        sobel_valid <= 1'b0;
        sobel_mag   <= 8'd0;
        sobel_dir   <= 2'd0;
        sobel_vs    <= 1'b0;
        sobel_href  <= 1'b0;
    end else begin
        sobel_valid <= in_active;
        sobel_vs    <= vs_sr[2];
        sobel_href  <= href_sr[2];
        
        if (in_active) begin
            sobel_mag <= border_mask ? 8'd0 : mag_clamped;
            sobel_dir <= dir_code;
        end else begin
            sobel_mag <= 8'd0;
            sobel_dir <= 2'd0;
        end
    end
end

endmodule
