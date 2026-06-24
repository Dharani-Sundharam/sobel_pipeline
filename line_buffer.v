// =============================================================================
// Module  : line_buffer.v
// Project : Tang Nano 4K – Real-Time Sobel Edge Detection Pipeline
// Author  : Antigravity (for Dharani Sundharam)
// Board   : Sipeed Tang Nano 4K (Gowin GW1NSR-LV4C)
// Toolchain: Gowin EDA (Verilog-2001 compliant)
//
// Purpose
// -------
// Accepts the raw 10-bit pixel stream from the OV2640 camera interface
// (as used in the Sipeed camera_hdmi example: video_top.v) and produces a
// fully-registered, flat 3×3 sliding window of 8-bit grayscale values.
// The window feeds directly into sobel_calc.v.
//
// Input pixel format
// ------------------
// The Sipeed camera_hdmi example drives cam_data[15:0] using the RAW10
// mapping:
//     cam_data = {PIXDATA[9:5], PIXDATA[9:4], PIXDATA[9:5]}  // "RGB565"
// Because the camera is configured for RAW / Bayer output the three
// colour channels all carry luminance-equivalent data.  We convert to
// grayscale by taking the upper byte of cam_data (the "red" field) which
// is simply PIXDATA[9:2] – a free, zero-LUT operation.
//
// BRAM inference strategy (Gowin EDA)
// ------------------------------------
// Gowin EDA infers Block RAM from:
//     1. A 2-D reg array  reg [W-1:0] mem [0:DEPTH-1]
//     2. A synchronous write  (always @(posedge clk))
//     3. A synchronous read   (always @(posedge clk))   ← true dual-port BRAM
//        OR an asynchronous read (assign out = mem[addr]) ← inferred as
//        read-first BRAM with the read registered externally.
// We use the synchronous-read pattern so Gowin maps both line buffers to
// the on-chip BSRAMs automatically (no EBR pragma required).
// A line of 640 pixels × 8 bits needs ≈640 bytes per buffer → fits
// comfortably in one 8 kB BSRAMb per line.
//
// Interface (mirrors the Sipeed frame-buffer write side)
// -------------------------------------------------------
//   clk           – PIXCLK from OV2640 (driven by PIXCLK pin, ≈24 MHz)
//   rst_n         – active-low reset (sys_resetn from top)
//   pix_vs        – VSYNC (positive when frame is valid, matches VSYNC pin)
//   pix_href      – HREF (active when a pixel is being clocked)
//   pix_data[9:0] – PIXDATA from the OV2640 (raw 10-bit)
//   window_valid  – asserted when all 9 pixels of the window are valid
//                   (i.e., we have consumed at least 2 full lines + 2 pixels
//                   of the third line and are inside an active display area)
//   p00..p22[7:0] – 3×3 window, row-major, top-left to bottom-right
//                   p00 p01 p02   ← oldest row
//                   p10 p11 p12
//                   p20 p21 p22   ← current (newest) row, p22 newest pixel
// =============================================================================

`timescale 1ns / 1ps

module line_buffer #(
    // Horizontal active pixels per line.  Change to 1280 for UXGA mode.
    parameter H_ACTIVE = 640,
    // Vertical active lines per frame.
    parameter V_ACTIVE = 480
)(
    // ── Clock / Reset ──────────────────────────────────────────────────────
    input  wire        clk,         // PIXCLK (~24 MHz from OV2640)
    input  wire        rst_n,       // Active-low synchronous reset

    // ── Camera parallel interface (from video_top.v) ────────────────────
    input  wire        pix_vs,      // VSYNC  (high during active frame)
    input  wire        pix_href,    // HREF   (high during active pixel line)
    input  wire [9:0]  pix_data,    // PIXDATA[9:0]

    // ── 3×3 window output ──────────────────────────────────────────────
    output reg         window_valid,
    // Row 0 (oldest line in buffer)
    output reg  [7:0]  p00, p01, p02,
    // Row 1 (middle line in buffer)
    output reg  [7:0]  p10, p11, p12,
    // Row 2 (current/newest line)
    output reg  [7:0]  p20, p21, p22
);

// =============================================================================
// 1. Grayscale conversion + Bayer demosaic (2-tap horizontal average)
//    RAW10 Bayer: adjacent pixels alternate R/G or G/B channels.
//    A simple 2-tap horizontal average (current + previous) >> 1 blends
//    each R-G or G-B pair into a neutral luminance value, eliminating
//    the false 1-pixel-period grid that Sobel would otherwise detect.
// =============================================================================
wire [7:0] gray_raw = pix_data[9:2];  // 8 MSBs of RAW10

reg  [7:0] gray_prev;                 // previous pixel in the same line
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        gray_prev <= 8'd0;
    else if (pix_valid)
        gray_prev <= gray_raw;
end

// Average of current and previous pixel — 1-cycle delayed but aligned
// with BRAM write which also has 1-cycle delay on pix_valid_d1.
wire [7:0] gray = (gray_raw[7:1] + gray_prev[7:1]);  // (a+b)/2, no overflow

// =============================================================================
// 2. VSYNC / HREF edge detection and pixel counter
// =============================================================================
reg pix_vs_d, pix_href_d;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        pix_vs_d   <= 1'b0;
        pix_href_d <= 1'b0;
    end else begin
        pix_vs_d   <= pix_vs;
        pix_href_d <= pix_href;
    end
end

// Pixel valid: a new pixel arrives on the rising edge of HREF (HREF goes
// high at the start of a line), then stays high for each active pixel.
// In the Sipeed example hcnt toggles, but for RAW10 each PIXCLK edge
// with HREF=1 is one pixel.  We gate directly on pix_href.
wire pix_valid = pix_href;

// Frame start: falling edge of VSYNC (Sipeed example: VSYNC is active-low
// at the HyperRAM side but the raw pin is active-high).  We reset counters
// on the rising edge of VSYNC (start of a new frame).
wire frame_start = pix_vs & ~pix_vs_d;   // rising edge of VSYNC

// =============================================================================
// 3. Horizontal and vertical pixel counters
//    These track where we are within the frame so we can gate window_valid.
// =============================================================================
reg [$clog2(H_ACTIVE)-1:0] h_cnt;  // column index within active line
reg [$clog2(V_ACTIVE)-1:0] v_cnt;  // row index within active frame
reg href_fall;                      // falling edge of HREF (end of line)

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        h_cnt     <= 0;
        v_cnt     <= 0;
        href_fall <= 1'b0;
    end else begin
        href_fall <= pix_href_d & ~pix_href; // detect falling edge

        if (frame_start) begin
            h_cnt <= 0;
            v_cnt <= 0;
        end else if (pix_valid) begin
            if (h_cnt == H_ACTIVE - 1)
                h_cnt <= 0;
            else
                h_cnt <= h_cnt + 1'b1;
        end else if (href_fall) begin
            // End of a line – increment row counter
            if (v_cnt < V_ACTIVE - 1)
                v_cnt <= v_cnt + 1'b1;
        end
    end
end

// =============================================================================
// 4. Dual-port BRAM line buffers
//    We need two BRAMs:
//      bram0 – stores line (n-2), the oldest row in the 3×3 window
//      bram1 – stores line (n-1), the middle row
//    The current pixels arrive directly from the camera and fill the newest row.
//
//    Gowin BRAM inference rules applied:
//      • Declared as 2-D reg array  (triggers BSRAMb mapping)
//      • Synchronous write (posedge clk)
//      • Synchronous read  (posedge clk)
//    The Gowin synthesis engine recognises this pattern as a simple dual-port
//    BRAM (SDPB) and maps it to one BSRAMb macro per buffer (9k bits ÷ 8 bits
//    wide = 1152 deep → sufficient for 640 pixels).
// =============================================================================
// --- BRAM storage arrays ---
(* ram_style = "block" *) reg [7:0] bram0 [0:H_ACTIVE-1]; // line N-2
(* ram_style = "block" *) reg [7:0] bram1 [0:H_ACTIVE-1]; // line N-1

// Write address follows h_cnt.  We write to the BRAM whose "turn" it is
// to receive the oldest line being pushed out of the current line.
// The write pointer is simply h_cnt – pixels arrive in order.
wire [$clog2(H_ACTIVE)-1:0] wr_addr = h_cnt;
wire [$clog2(H_ACTIVE)-1:0] rd_addr = h_cnt; // read same address (one-cycle lag)

// We ping-pong which BRAM is written each line using a 2-bit line counter.
// line_sel[1:0]:
//   00 → write to bram0 (first line of frame)
//   01 → write to bram1
//   10 → write to bram0 (overwriting oldest)
//   11 → write to bram1 …
// bram0 always holds the line that is now 2 lines behind the current write.
// Rather than a full rotate, we simply alternate write targets between the
// two BRAMs and read from the OTHER one for each window row.

reg [1:0] line_sel; // which BRAM to write this line
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        line_sel <= 2'd0;
    end else if (frame_start) begin
        line_sel <= 2'd0;
    end else if (href_fall) begin
        // Toggle between 0 and 1 after each line
        line_sel <= line_sel + 1'b1;
    end
end

// --- Synchronous BRAM writes ---
// On each active pixel: write the incoming gray value to whichever BRAM
// is currently selected for writing.
always @(posedge clk) begin
    if (pix_valid) begin
        if (line_sel[0] == 1'b0)
            bram0[wr_addr] <= gray;  // write to bram0
        else
            bram1[wr_addr] <= gray;  // write to bram1
    end
end

// --- Synchronous BRAM reads ---
// We read from the "other" BRAM (the one not being written) to get the
// line that is 1 cycle behind.  One additional pipeline stage gives us
// the line that is 2 cycles behind.
reg [7:0] bram0_rd_data, bram1_rd_data;
always @(posedge clk) begin
    // Always read both (Gowin EDA handles unused outputs cleanly).
    bram0_rd_data <= bram0[rd_addr];
    bram1_rd_data <= bram1[rd_addr];
end

// Mux: when writing bram0, the "old" line is in bram1 and vice versa.
// old_line_data  → row 0 of the window (2 lines ago)
// mid_line_data  → row 1 of the window (1 line ago)
// new pixel gray → row 2 of the window (current)
wire [7:0] old_line_data = (line_sel[0] == 1'b0) ? bram1_rd_data : bram0_rd_data;
wire [7:0] mid_line_data = (line_sel[0] == 1'b0) ? bram0_rd_data : bram1_rd_data;

// =============================================================================
// 5. 3-pixel horizontal shift registers
//    Each shift register holds the last 3 values read from its respective row.
//    The BRAM read has a 1-cycle latency, so pix_valid is pipeline-delayed.
// =============================================================================

// --- Pipeline delay for pix_valid (compensate for 1-cycle BRAM read latency) ---
reg pix_valid_d1, pix_valid_d2;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        pix_valid_d1 <= 1'b0;
        pix_valid_d2 <= 1'b0;
    end else begin
        pix_valid_d1 <= pix_valid;
        pix_valid_d2 <= pix_valid_d1;
    end
end

// --- Shift registers (3 taps each) ---
// Row 0: shift register fed by old_line_data (BRAM0/1 read output, 1-cycle lag)
reg [7:0] sr0_0, sr0_1, sr0_2; // sr0_2 is the newest (rightmost column)
// Row 1: shift register fed by mid_line_data
reg [7:0] sr1_0, sr1_1, sr1_2;
// Row 2: shift register fed directly by gray (registered by 1 cycle to align)
reg [7:0] gray_d1;
reg [7:0] sr2_0, sr2_1, sr2_2;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        gray_d1 <= 8'd0;
        sr0_0 <= 8'd0; sr0_1 <= 8'd0; sr0_2 <= 8'd0;
        sr1_0 <= 8'd0; sr1_1 <= 8'd0; sr1_2 <= 8'd0;
        sr2_0 <= 8'd0; sr2_1 <= 8'd0; sr2_2 <= 8'd0;
    end else begin
        // Align current pixel with 1-cycle BRAM read latency
        if (pix_valid)
            gray_d1 <= gray;

        // Shift registers advance on each valid pixel (1-cycle delayed)
        if (pix_valid_d1) begin
            // Row 0 (oldest line): fed by BRAM read output
            sr0_0 <= sr0_1;
            sr0_1 <= sr0_2;
            sr0_2 <= old_line_data;

            // Row 1 (middle line): fed by BRAM read output
            sr1_0 <= sr1_1;
            sr1_1 <= sr1_2;
            sr1_2 <= mid_line_data;

            // Row 2 (current line): fed by 1-cycle delayed gray
            sr2_0 <= sr2_1;
            sr2_1 <= sr2_2;
            sr2_2 <= gray_d1;
        end
    end
end

// =============================================================================
// 6. Window output and validity flag
//    The window is valid when:
//      a) We are in active display area (pix_valid_d2 delayed by 2)
//      b) We have accumulated at least 2 full lines (v_cnt >= 2)
//      c) We are at least 2 pixels into the current line (h_cnt >= 2)
//         The BRAM + shift register pipeline adds 2 clock latencies, so
//         we gate on (h_cnt >= 2) which is already satisfied after the first
//         two valid pixels of the third line.
// =============================================================================
// Output all 640 pixels per line so the frame buffer gets exactly
// I_rd_hres=640 pixels — removing the h_cnt>=2 gate that was causing
// a 2-pixel deficit per line (resulting in a diagonal skew).
// The v_cnt>=2 guard still discards the first 2 rows while the BRAMs fill.
wire in_active_region = pix_valid_d2 && (v_cnt >= 2);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        window_valid <= 1'b0;
        p00 <= 8'd0; p01 <= 8'd0; p02 <= 8'd0;
        p10 <= 8'd0; p11 <= 8'd0; p12 <= 8'd0;
        p20 <= 8'd0; p21 <= 8'd0; p22 <= 8'd0;
    end else begin
        window_valid <= in_active_region;

        if (in_active_region) begin
            // Row 0 (oldest)  – left to right
            p00 <= sr0_0;  p01 <= sr0_1;  p02 <= sr0_2;
            // Row 1 (middle)
            p10 <= sr1_0;  p11 <= sr1_1;  p12 <= sr1_2;
            // Row 2 (newest/current)
            p20 <= sr2_0;  p21 <= sr2_1;  p22 <= sr2_2;
        end
    end
end

endmodule
// =============================================================================
// End of line_buffer.v
// =============================================================================
