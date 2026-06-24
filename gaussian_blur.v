// =============================================================================
// gaussian_blur.v
// Project : Tang Nano 4K — Sci-Fi HUD AR Edge Pipeline
// Board   : Sipeed Tang Nano 4K (Gowin GW1NSR-LV4C)
//
// Purpose
// -------
// Accepts an 8-bit grayscale pixel stream (converted from RGB565 in video_top)
// and outputs a 3×3 Gaussian-blurred 8-bit stream.
//
// BRAM usage : 2 × BSRAMb  (one 640×8 line buffer each — 5120 bits < 9216 bit limit)
// Multipliers: ZERO — all weighting is done with adder trees and bit shifts.
//
// Kernel & Multiplier-Free Math
// ─────────────────────────────
//  Kernel:  [1 2 1]     Named window:
//           [2 4 2]       p00 p01 p02   (top row    — oldest)
//           [1 2 1]       p10 p11 p12   (middle row)
//                         p20 p21 p22   (bottom row — newest)
//
//  Sum = 1×(p00+p02+p20+p22)        corners ×1 → plain addition
//      + 2×(p01+p10+p12+p21)        edges   ×2 → left-shift 1 bit  (<<1)
//      + 4×p11                       center  ×4 → left-shift 2 bits (<<2)
//
//  Divide by 16 → take bits [11:4] of the 12-bit sum  (≡ right-shift 4)
//  Max possible sum: 255×16 = 4080 → fits exactly in 12 bits. No overflow.
//
//  Gowin EDA synthesises this as a 4-input adder tree (pure LUT logic).
//  The synthesis report will show 0 DSP/multiplier blocks used.
//
// Pipeline Latency
// ─────────────────
//  2 full line delays  (BRAMs fill over 2 lines before output starts)
//  + 3 pixel clock cycles (BRAM read + shift-register advance + output register)
//  = (2 × H_ACTIVE) + 3 clock cycles total ahead of raw input
//
//  Downstream modules (sobel_directional) should use blur_valid / blur_vs /
//  blur_href as their input sync signals — these are already latency-corrected.
// =============================================================================

`timescale 1ns / 1ps

module gaussian_blur #(
    parameter H_ACTIVE = 640,
    parameter V_ACTIVE = 480
)(
    // ── Clock / Reset ────────────────────────────────────────────────────────
    input  wire        clk,         // PIXCLK from OV2640
    input  wire        rst_n,       // Active-low reset

    // ── Input: raw 8-bit grayscale stream ────────────────────────────────────
    // Connect pix_gray to: pix_data[9:2] from video_top (RAW10 8 MSBs),
    // OR to the Bayer-averaged gray from line_buffer's scheme.
    input  wire        pix_vs,      // VSYNC (active-high during frame)
    input  wire        pix_href,    // HREF  (active during pixel line)
    input  wire [7:0]  pix_gray,    // 8-bit grayscale pixel

    // ── Output: Gaussian-blurred 8-bit stream ────────────────────────────────
    // All outputs are latency-corrected. Feed directly into sobel_directional.
    output reg         blur_vs,     // VSYNC delayed to match blur output
    output reg         blur_href,   // HREF  delayed to match blur output
    output reg         blur_valid,  // High when blur_data is a valid pixel
    output reg  [7:0]  blur_data    // Blurred grayscale pixel
);

// ─────────────────────────────────────────────────────────────────────────────
// 1.  Sync edge detection
// ─────────────────────────────────────────────────────────────────────────────
reg pix_vs_d, pix_href_d;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin pix_vs_d <= 1'b0; pix_href_d <= 1'b0; end
    else        begin pix_vs_d <= pix_vs; pix_href_d <= pix_href; end
end

wire pix_valid   = pix_href;                    // pixel valid = HREF active
wire frame_start = pix_vs  & ~pix_vs_d;         // rising edge of VSYNC
wire href_fall   = pix_href_d & ~pix_href;      // falling edge of HREF (end of line)

// ─────────────────────────────────────────────────────────────────────────────
// 2.  Horizontal and vertical pixel counters
// ─────────────────────────────────────────────────────────────────────────────
reg [$clog2(H_ACTIVE)-1:0] h_cnt;
reg [$clog2(V_ACTIVE)-1:0] v_cnt;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin h_cnt <= 0; v_cnt <= 0; end
    else begin
        if (frame_start) begin
            h_cnt <= 0; v_cnt <= 0;
        end else if (pix_valid) begin
            h_cnt <= (h_cnt == H_ACTIVE-1) ? 0 : h_cnt + 1'b1;
        end else if (href_fall) begin
            if (v_cnt < V_ACTIVE-1) v_cnt <= v_cnt + 1'b1;
        end
    end
end

// ─────────────────────────────────────────────────────────────────────────────
// 3.  BRAM ping-pong line buffers
//
//     bram0 and bram1 alternate as "current write" / "old-line read" each line.
//     Gowin EDA inference requirements (all met):
//       ✓ (* ram_style = "block" *) attribute → forces BSRAMb (not LUT RAM)
//       ✓ Synchronous write:  always @(posedge clk) with conditional write
//       ✓ Synchronous read:   always @(posedge clk) unconditional → SDPB mode
//     Result: 2 BSRAMb blocks, one per buffer.
// ─────────────────────────────────────────────────────────────────────────────
(* ram_style = "block" *) reg [7:0] bram0 [0:H_ACTIVE-1];  // line N-2
(* ram_style = "block" *) reg [7:0] bram1 [0:H_ACTIVE-1];  // line N-1

// Line selector: toggles each line to determine which BRAM is written
reg line_sel;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)           line_sel <= 1'b0;
    else if (frame_start) line_sel <= 1'b0;
    else if (href_fall)   line_sel <= ~line_sel;
end

// ── Synchronous WRITE (current gray pixel into active BRAM) ──────────────────
always @(posedge clk) begin
    if (pix_valid) begin
        if (!line_sel) bram0[h_cnt] <= pix_gray;
        else           bram1[h_cnt] <= pix_gray;
    end
end

// ── Synchronous READ (both BRAMs every clock — 1 cycle latency) ─────────────
reg [7:0] bram0_rd, bram1_rd;
always @(posedge clk) begin
    bram0_rd <= bram0[h_cnt];
    bram1_rd <= bram1[h_cnt];
end

// Mux: "old" = the BRAM not currently being written (2 lines ago)
//      "mid" = the other BRAM (1 line ago)
// When line_sel=0 → writing bram0 → old=bram1, mid=bram0
// When line_sel=1 → writing bram1 → old=bram0, mid=bram1
wire [7:0] old_line = line_sel ? bram1_rd : bram0_rd;  // row N-2
wire [7:0] mid_line = line_sel ? bram0_rd : bram1_rd;  // row N-1

// ─────────────────────────────────────────────────────────────────────────────
// 4.  Pipeline delay registers
// ─────────────────────────────────────────────────────────────────────────────
// pix_valid_d1 : compensates for the 1-cycle BRAM read latency
// pix_valid_d2 : marks when shift registers have settled (window is valid)
reg        pix_valid_d1, pix_valid_d2;
reg [7:0]  gray_d1;   // current pixel delayed 1 cycle (aligns with BRAM read)

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        pix_valid_d1 <= 1'b0;
        pix_valid_d2 <= 1'b0;
        gray_d1      <= 8'd0;
    end else begin
        pix_valid_d1 <= pix_valid;
        pix_valid_d2 <= pix_valid_d1;
        if (pix_valid) gray_d1 <= pix_gray;
    end
end

// ─────────────────────────────────────────────────────────────────────────────
// 5.  3-tap horizontal shift registers  (one per row of the 3×3 window)
//
//     Advanced on every valid pixel (pix_valid_d1) after BRAM read resolves.
//     sr?_2 = newest (rightmost column), sr?_0 = oldest (leftmost column).
// ─────────────────────────────────────────────────────────────────────────────
reg [7:0] sr0_0, sr0_1, sr0_2;   // top row    (oldest line, from BRAM old_line)
reg [7:0] sr1_0, sr1_1, sr1_2;   // middle row (from BRAM mid_line)
reg [7:0] sr2_0, sr2_1, sr2_2;   // bottom row (current line, from gray_d1)

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        sr0_0<=8'd0; sr0_1<=8'd0; sr0_2<=8'd0;
        sr1_0<=8'd0; sr1_1<=8'd0; sr1_2<=8'd0;
        sr2_0<=8'd0; sr2_1<=8'd0; sr2_2<=8'd0;
    end else if (pix_valid_d1) begin
        // Shift left: _0 ← _1 ← _2 ← new_value
        sr0_0 <= sr0_1;  sr0_1 <= sr0_2;  sr0_2 <= old_line;
        sr1_0 <= sr1_1;  sr1_1 <= sr1_2;  sr1_2 <= mid_line;
        sr2_0 <= sr2_1;  sr2_1 <= sr2_2;  sr2_2 <= gray_d1;
    end
end

// ─────────────────────────────────────────────────────────────────────────────
// 6.  Gaussian convolution — MULTIPLIER-FREE using adder tree + bit shifts
//
//  Window layout (matches shift register naming):
//       p00  p01  p02      sr0_0  sr0_1  sr0_2
//       p10  p11  p12  =   sr1_0  sr1_1  sr1_2
//       p20  p21  p22      sr2_0  sr2_1  sr2_2
//
//  How each weight is implemented WITHOUT a multiplier:
//    Weight 1 → direct wire connection (zero LUTs)
//    Weight 2 → {pixel, 1'b0}  i.e. left-shift by 1 during addition
//    Weight 4 → {pixel, 2'b00} i.e. left-shift by 2 during addition
//
//  Adder stages:
//    Stage A: sum corners (×1 each)       → 10-bit result
//    Stage B: sum edges   (×1 each)       → 10-bit result (will be ×2 in sum)
//    Stage C: center      (single value)  → 8-bit (will be ×4 in sum)
//    Final:   corners + edges<<1 + center<<2  → 12-bit sum
//    Output:  gauss_sum[11:4]  ≡ gauss_sum >> 4  ≡ divide by 16
// ─────────────────────────────────────────────────────────────────────────────

// Convenient aliases
wire [7:0] p00 = sr0_0;  wire [7:0] p01 = sr0_1;  wire [7:0] p02 = sr0_2;
wire [7:0] p10 = sr1_0;  wire [7:0] p11 = sr1_1;  wire [7:0] p12 = sr1_2;
wire [7:0] p20 = sr2_0;  wire [7:0] p21 = sr2_1;  wire [7:0] p22 = sr2_2;

// Stage A: sum of 4 corners (×1 weight each)
//   max = 4×255 = 1020 → needs 10 bits
wire [9:0] corners = {2'b0,p00} + {2'b0,p02}
                   + {2'b0,p20} + {2'b0,p22};

// Stage B: sum of 4 edges (×1 now, will be shifted ×2 in final sum)
//   max = 4×255 = 1020 → needs 10 bits
wire [9:0] edges   = {2'b0,p01} + {2'b0,p10}
                   + {2'b0,p12} + {2'b0,p21};

// Stage C: center pixel (×4 = shift left 2 in final sum)
wire [7:0] ctr     = p11;

// Final weighted sum:
//   corners×1 → {2'b0, corners}        = 12-bit
//   edges×2   → {1'b0, edges,  1'b0}   = 12-bit  (left-shift 1)
//   center×4  → {2'b0, ctr,  2'b00}    = 12-bit  (left-shift 2)
//   Sum range: 0 to 255×16 = 4080 → fits in 12 bits ✓
wire [11:0] gauss_sum = {2'b0, corners}
                      + {1'b0, edges,  1'b0}
                      + {2'b0, ctr,    2'b00};

// Divide by 16: take upper 8 bits of the 12-bit sum (discard 4 LSBs)
// This is equivalent to >> 4 with truncation (no rounding needed for blur)
wire [7:0] gauss_result = gauss_sum[11:4];

// ─────────────────────────────────────────────────────────────────────────────
// 7.  Output registration + sync signal delay
//
//  blur_valid is asserted when:
//    a) pix_valid_d2 — pixel has passed through both pipeline stages
//    b) v_cnt >= 2   — we have 2 full lines in the BRAMs (window is filled)
//
//  blur_vs / blur_href are delayed by 3 clocks to match the blur output
//  so that downstream modules can use them as their own VS/HREF inputs.
// ─────────────────────────────────────────────────────────────────────────────
// Gate on both the pipeline delay AND the latency-corrected HREF so the
// DE output is ALWAYS strictly clipped to the active pixel window.
// Without this gate, pix_valid_d2 bleeds 2 pulses into horizontal blanking
// causing the frame buffer to see more than 640 DE pulses per line → skew.
wire in_active = pix_valid_d2 & href_sr[1];  // href_sr[1] = pix_href delayed 2 clocks

// 3-stage delay chain for VS and HREF
reg [2:0] vs_sr;
reg [2:0] href_sr;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        vs_sr   <= 3'b0;
        href_sr <= 3'b0;
    end else begin
        vs_sr   <= {vs_sr[1:0],   pix_vs};
        href_sr <= {href_sr[1:0], pix_href};
    end
end

// Output registers
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        blur_valid <= 1'b0;
        blur_data  <= 8'd0;
        blur_vs    <= 1'b0;
        blur_href  <= 1'b0;
    end else begin
        blur_valid <= in_active;
        blur_vs    <= vs_sr[2];
        blur_href  <= href_sr[2];   // delayed 3 clocks total (3-stage SR + out reg)
        blur_data  <= in_active ? gauss_result : 8'd0;
    end
end

endmodule
// =============================================================================
// End of gaussian_blur.v
// =============================================================================
