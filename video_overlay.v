// =============================================================================
// video_overlay.v
// Project : Tang Nano 4K — Sci-Fi HUD AR Edge Pipeline
//
// Purpose
// -------
// Converts the NMS thinned edges into vibrant neon colors based on direction.
// 0 (Horizontal) -> Neon Blue
// 1 (Vertical)   -> Neon Red
// 2 (Diagonal)   -> Neon Green
// =============================================================================

`timescale 1ns / 1ps

module video_overlay #(
    parameter THRESHOLD = 8'd60
)(
    input  wire        clk,
    input  wire        rst_n,

    // Input from nms_thinning
    input  wire        nms_vs,
    input  wire        nms_href,
    input  wire        nms_valid,
    input  wire [7:0]  nms_mag,
    input  wire [1:0]  nms_dir,

    // Output to Frame Buffer (RGB565 format)
    output reg         out_vs,
    output reg         out_de,
    output reg [15:0]  out_rgb
);

// Colors in RGB565: {R[4:0], G[5:0], B[4:0]}
localparam COLOR_BLUE  = 16'b00000_000000_11111;
localparam COLOR_RED   = 16'b11111_000000_00000;
localparam COLOR_GREEN = 16'b00000_111111_00000;
localparam COLOR_BLACK = 16'b00000_000000_00000;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        out_vs  <= 1'b0;
        out_de  <= 1'b0;
        out_rgb <= 16'd0;
    end else begin
        out_vs <= nms_vs;
        out_de <= nms_valid; // NMS valid includes latency & frame bounds
        
        if (nms_valid && nms_mag > THRESHOLD) begin
            case (nms_dir)
                2'd0: out_rgb <= COLOR_BLUE;
                2'd1: out_rgb <= COLOR_RED;
                2'd2: out_rgb <= COLOR_GREEN;
                default: out_rgb <= COLOR_BLACK;
            endcase
        end else begin
            out_rgb <= COLOR_BLACK;
        end
    end
end

endmodule
