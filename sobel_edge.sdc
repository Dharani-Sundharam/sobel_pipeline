//Copyright (C)2014-2021 GOWIN Semiconductor Corporation.
//File Title: Timing Constraints — Sobel Edge Detection (Tang Nano 4K)
//            Reverted to 1280x720 @ 74.25 MHz pixel clock
//
// I_clk     = 27 MHz         → period = 37.037 ns
// PIXCLK    = ~24 MHz        → period = 41.667 ns
// serial_clk = 371.25 MHz    → period = 2.694  ns
// pix_clk   = 74.25 MHz      → period = 13.468 ns

create_clock -name I_clk      -period 37.037 -waveform {0 18.518} [get_ports {I_clk}]      -add
create_clock -name PIXCLK     -period 41.667 -waveform {0 20.833} [get_ports {PIXCLK}]     -add
create_clock -name serial_clk -period  2.694 -waveform {0  1.347} [get_nets  {serial_clk}] -add
create_clock -name pix_clk    -period 13.468 -waveform {0  6.734} [get_nets  {pix_clk}]    -add
