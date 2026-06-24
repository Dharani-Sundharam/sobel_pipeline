// =============================================================================
// Module  : sobel_calc.v
// Project : Tang Nano 4K – Real-Time Sobel Edge Detection Pipeline
// Author  : Antigravity (for Dharani Sundharam)
//
// Purpose
// -------
// Calculates the standard 3x3 Sobel magnitude from the sliding window provided
// by line_buffer.v.
// =============================================================================

`timescale 1ns / 1ps

module sobel_calc #(
    parameter THRESHOLD = 8'd45
)(
    input  wire        clk,
    input  wire        rst_n,

    // Input from line_buffer.v
    input  wire        window_valid,
    input  wire [7:0]  p00, p01, p02,
    input  wire [7:0]  p10, p11, p12,
    input  wire [7:0]  p20, p21, p22,

    // Output
    output reg         edge_valid,
    output reg  [7:0]  edge_mag,
    output reg         is_edge
);

// -----------------------------------------------------------------------------
// 1. Sobel Gradient X and Y (Multiplier-free)
// -----------------------------------------------------------------------------
// Gx = -p00 - 2*p10 - p20 + p02 + 2*p12 + p22
wire [10:0] gx_pos = {2'b0, p02} + {1'b0, p12, 1'b0} + {2'b0, p22};
wire [10:0] gx_neg = {2'b0, p00} + {1'b0, p10, 1'b0} + {2'b0, p20};
wire [10:0] abs_gx = (gx_pos > gx_neg) ? (gx_pos - gx_neg) : (gx_neg - gx_pos);

// Gy = -p00 - 2*p01 - p02 + p20 + 2*p21 + p22
wire [10:0] gy_pos = {2'b0, p20} + {1'b0, p21, 1'b0} + {2'b0, p22};
wire [10:0] gy_neg = {2'b0, p00} + {1'b0, p01, 1'b0} + {2'b0, p02};
wire [10:0] abs_gy = (gy_pos > gy_neg) ? (gy_pos - gy_neg) : (gy_neg - gy_pos);

// -----------------------------------------------------------------------------
// 2. Magnitude Approximation: |Gx| + |Gy|
// -----------------------------------------------------------------------------
wire [11:0] mag_sum = abs_gx + abs_gy;
wire [7:0]  mag_clamped = (mag_sum > 255) ? 8'd255 : mag_sum[7:0];

// -----------------------------------------------------------------------------
// 3. Output Registers
// -----------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        edge_valid <= 1'b0;
        edge_mag   <= 8'd0;
        is_edge    <= 1'b0;
    end else begin
        edge_valid <= window_valid;
        if (window_valid) begin
            edge_mag <= mag_clamped;
            is_edge  <= (mag_clamped > THRESHOLD);
        end else begin
            edge_mag <= 8'd0;
            is_edge  <= 1'b0;
        end
    end
end

endmodule
