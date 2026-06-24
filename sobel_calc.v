// =============================================================================
// Module  : sobel_calc.v
// Project : Tang Nano 4K – Real-Time Sobel Edge Detection Pipeline
// Author  : Antigravity (for Dharani Sundharam)
// Board   : Sipeed Tang Nano 4K (Gowin GW1NSR-LV4C)
// Toolchain: Gowin EDA (Verilog-2001 compliant)
//
// Purpose
// -------
// Accepts the 3×3 grayscale pixel window from line_buffer.v and computes
// the Sobel edge magnitude.  Outputs a single RGB565 pixel (white = edge,
// black = no edge) suitable for feeding into the Sipeed frame-buffer write
// path that leads to DVI_TX_Top.
//
// Sobel kernels
// ─────────────
//        Gx               Gy
//   [-1  0 +1]       [-1 -2 -1]
//   [-2  0 +2]       [ 0  0  0]
//   [-1  0 +1]       [+1 +2 +1]
//
// Magnitude approximation
// ────────────────────────
//   |Gx| + |Gy|  (L1 norm – no square root needed, fits in DSP)
//   Threshold applied → white (16'hFFFF) or black (16'h0000) RGB565 output.
//
// Pipeline latency: 3 clock cycles after window_valid goes high.
// =============================================================================

`timescale 1ns / 1ps

module sobel_calc #(
    // Threshold: pixels with magnitude > THRESHOLD are classified as edges.
    // Range 0-510 (sum of two 8-bit absolute values).
    // Typical starting value: 50–80.
    parameter THRESHOLD = 8'd60
)(
    input  wire        clk,
    input  wire        rst_n,

    // ── Window input (from line_buffer.v) ───────────────────────────────
    input  wire        window_valid,
    input  wire [7:0]  p00, p01, p02,  // Row 0 (top)
    input  wire [7:0]  p10, p11, p12,  // Row 1 (middle)
    input  wire [7:0]  p20, p21, p22,  // Row 2 (bottom)

    // ── Edge pixel output ────────────────────────────────────────────────
    output reg         edge_valid,
    output reg  [15:0] edge_pixel       // RGB565: 16'hFFFF = white, 16'h0000 = black
);

// =============================================================================
// Stage 1 (Cycle 1): Signed extension and partial sums for Gx and Gy
//
// Gx column differences (no multiply needed – coefficients are ±1 and ±2):
//   Gx = (-p00 + p02) + 2*(-p10 + p12) + (-p20 + p22)
//      = (p02 - p00) + 2*(p12 - p10) + (p22 - p20)
//
// Gy row differences:
//   Gy = (-p00 - 2*p01 - p02) + (p20 + 2*p21 + p22)
//      = (p20 - p00) + 2*(p21 - p01) + (p22 - p02)
//
// All intermediate values are sign-extended to 11 bits to handle:
//   maximum single-pixel difference: 255 - 0 = 255  (9 bits)
//   after ×2 weighting:              510            (10 bits)
//   sum of three weighted terms:     1530           (11 bits signed)
// =============================================================================

// Sign-extend 8-bit pixels to 10-bit signed for subtraction
wire signed [9:0] s00 = {2'b0, p00};
wire signed [9:0] s01 = {2'b0, p01};
wire signed [9:0] s02 = {2'b0, p02};
wire signed [9:0] s10 = {2'b0, p10};
wire signed [9:0] s12 = {2'b0, p12};
wire signed [9:0] s20 = {2'b0, p20};
wire signed [9:0] s21 = {2'b0, p21};
wire signed [9:0] s22 = {2'b0, p22};

// Stage 1 registers
reg signed [10:0] gx_s1, gy_s1;
reg               valid_s1;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        gx_s1  <= 11'sd0;
        gy_s1  <= 11'sd0;
        valid_s1 <= 1'b0;
    end else begin
        valid_s1 <= window_valid;

        // Gx = (p02 - p00) + 2*(p12 - p10) + (p22 - p20)
        gx_s1 <= (s02 - s00) + ((s12 - s10) <<< 1) + (s22 - s20);

        // Gy = (p20 - p00) + 2*(p21 - p01) + (p22 - p02)
        gy_s1 <= (s20 - s00) + ((s21 - s01) <<< 1) + (s22 - s02);
    end
end

// =============================================================================
// Stage 2 (Cycle 2): Absolute values and L1 magnitude
//   |Gx| + |Gy|  max value = 4*255 = 1020  → fits in 10 bits unsigned
// =============================================================================
reg [10:0] magnitude_s2;
reg        valid_s2;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        magnitude_s2 <= 11'd0;
        valid_s2     <= 1'b0;
    end else begin
        valid_s2     <= valid_s1;
        magnitude_s2 <= ($signed(gx_s1) < 11'sd0 ? -gx_s1 : gx_s1)
                      + ($signed(gy_s1) < 11'sd0 ? -gy_s1 : gy_s1);
    end
end

// =============================================================================
// Stage 3 (Cycle 3): Threshold and RGB565 output
//   White (edge)  = 16'hFFFF  →  R=11111, G=111111, B=11111
//   Black (no edge)= 16'h0000
// =============================================================================
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        edge_valid <= 1'b0;
        edge_pixel <= 16'h0000;
    end else begin
        edge_valid <= valid_s2;
        edge_pixel <= (magnitude_s2 > {3'b0, THRESHOLD}) ? 16'hFFFF : 16'h0000;
    end
end

endmodule
// =============================================================================
// End of sobel_calc.v
// =============================================================================
