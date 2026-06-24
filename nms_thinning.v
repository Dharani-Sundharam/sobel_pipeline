// =============================================================================
// nms_thinning.v
// Project : Tang Nano 4K — Sci-Fi HUD AR Edge Pipeline
//
// Purpose
// -------
// Performs a 1D Horizontal Non-Maximum Suppression (NMS) to thin vertical edges.
// 
// BRAM usage: ZERO.
// We use a simple 3-tap horizontal shift register. If an edge is marked as
// Vertical (gradient is horizontal), we suppress the center pixel if it is
// weaker than its left or right neighbor.
// =============================================================================

`timescale 1ns / 1ps

module nms_thinning (
    input  wire        clk,
    input  wire        rst_n,

    // Input from sobel_directional
    input  wire        sobel_vs,
    input  wire        sobel_href,
    input  wire        sobel_valid,
    input  wire [7:0]  sobel_mag,
    input  wire [1:0]  sobel_dir,

    // Output: Thinned Magnitude
    output reg         nms_vs,
    output reg         nms_href,
    output reg         nms_valid,
    output reg  [7:0]  nms_mag,
    output reg  [1:0]  nms_dir
);

// 3-tap Shift Registers
reg [7:0] mag_sr [2:0];
reg [1:0] dir_sr [2:0];

reg valid_d1, valid_d2;
reg vs_d1, vs_d2;
reg href_d1, href_d2;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        mag_sr[0] <= 0; mag_sr[1] <= 0; mag_sr[2] <= 0;
        dir_sr[0] <= 0; dir_sr[1] <= 0; dir_sr[2] <= 0;
        valid_d1 <= 0; valid_d2 <= 0;
        vs_d1 <= 0; vs_d2 <= 0;
        href_d1 <= 0; href_d2 <= 0;
    end else begin
        valid_d1 <= sobel_valid;
        valid_d2 <= valid_d1;
        
        vs_d1 <= sobel_vs; vs_d2 <= vs_d1;
        href_d1 <= sobel_href; href_d2 <= href_d1;

        if (sobel_valid) begin
            mag_sr[2] <= sobel_mag;
            mag_sr[1] <= mag_sr[2];
            mag_sr[0] <= mag_sr[1];
            
            dir_sr[2] <= sobel_dir;
            dir_sr[1] <= dir_sr[2];
            dir_sr[0] <= dir_sr[1];
        end
    end
end

// Center pixel is mag_sr[1]. Left is mag_sr[0], Right is mag_sr[2].
// We only suppress if Direction == 1 (Vertical edge -> gradient is horizontal)
wire is_vert = (dir_sr[1] == 2'd1);
wire suppress = is_vert && ((mag_sr[1] < mag_sr[0]) || (mag_sr[1] < mag_sr[2]));

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        nms_valid <= 1'b0;
        nms_vs    <= 1'b0;
        nms_href  <= 1'b0;
        nms_mag   <= 8'd0;
        nms_dir   <= 2'd0;
    end else begin
        nms_valid <= valid_d2;
        nms_vs    <= vs_d2;
        nms_href  <= href_d2;
        
        nms_dir   <= dir_sr[1];
        nms_mag   <= suppress ? 8'd0 : mag_sr[1];
    end
end

endmodule
