# Sci-Fi HUD AR Edge Pipeline for Tang Nano 4K

This repository contains an advanced, real-time "Sci-Fi HUD" hardware edge-detection pipeline built for the **Sipeed Tang Nano 4K** FPGA. It processes a live video feed from an OV2640 camera, applies advanced computer vision techniques purely in hardware (Verilog), and outputs a neon-colored augmented reality overlay via HDMI.

---

## 🌟 Key Features

* **Real-Time 640x480 Video Processing**: Processes the live camera feed at full frame rate with a fixed 10-clock cycle pipeline latency.
* **Multiplier-Free Gaussian Blur**: Applies a 3x3 Gaussian smoothing filter to eliminate camera noise before edge detection, using only adder-trees and bit-shifts (0 DSPs used).
* **Directional Sobel Filter**: Calculates the $G_x$ and $G_y$ gradients, computes the approximated magnitude ($|G_x| + |G_y|$), and quantizes the edge direction into Horizontal, Vertical, or Diagonal.
* **Non-Maximum Suppression (NMS)**: Thins thick edges into sharp, 1-pixel wide lines by suppressing pixels that are not local maximums in the direction of the gradient.
* **Neon Sci-Fi Overlay**: Color-codes the thinned edges based on their orientation:
  * 🔴 **Red**: Vertical Edges
  * 🔵 **Blue**: Horizontal Edges
  * 🟢 **Green**: Diagonal Edges
* **Perfect Sync**: Guaranteed frame buffer synchronization with border masking to prevent false glowing artifacts on the edges of the display.

---

## 🏗️ Hardware Architecture

The core of the project is the 4-stage pipelined datapath. It relies on Gowin Block RAMs (BSRAMb) configured as ping-pong line buffers to create a 3x3 sliding window for the spatial filters.

```mermaid
graph TD
    cam[OV2640 Camera] -->|RAW10 Pixels| top(Video Top / Grayscale)
    
    subgraph Edge Detection Pipeline [Advanced AR Edge Pipeline]
        blur[Stage 1: Gaussian Blur 3x3]
        sobel[Stage 2: Directional Sobel]
        nms[Stage 3: Non-Maximum Suppression]
        overlay[Stage 4: Sci-Fi Video Overlay]
        
        blur -->|Blurred Grayscale| sobel
        sobel -->|Magnitude| nms
        sobel -->|Direction| nms
        nms -->|Thinned Magnitude| overlay
        nms -->|Direction| overlay
    end
    
    top -->|8-bit Grayscale| blur
    
    overlay -->|Neon RGB565 Stream| fb[Gowin Video Frame Buffer]
    fb -->|Scaled Video| hdmi[HDMI / DVI Output]

    classDef stage fill:#2e2e4a,stroke:#6a6ab5,stroke-width:2px,color:#fff;
    class blur,sobel,nms,overlay stage;
```

### Pipeline Latency & Timing
The pipeline is designed to be perfectly lockstepped with the incoming `HREF` and `VSYNC` signals from the camera. The total delay from the camera pin to the Frame Buffer write port is exactly **10 clock cycles**:
- **Gaussian Blur**: 3 clocks
- **Sobel Filter**: 3 clocks
- **NMS Thinning**: 3 clocks
- **Overlay**: 1 clock

---

## 📁 File Structure

* `video_top.v` - The top-level integration. Handles the clock generation, camera interface, I2C configuration, and instantiates the pipeline.
* `gaussian_blur.v` - Maintains two BSRAM line buffers and a 3x3 shift register array. Performs a multiplier-free convolution using the `[1 2 1, 2 4 2, 1 2 1]` kernel.
* `sobel_directional.v` - Takes the blurred output, maintains its own line buffers, and applies the Sobel operator. Outputs edge magnitude and a 2-bit direction code.
* `nms_thinning.v` - Uses 1D horizontal shift registers to suppress non-maximum pixels, sharpening the edges.
* `video_overlay.v` - Translates the output into a rich RGB565 neon color palette and generates the final Data Enable (`DE`) and VSYNC signals.
* `line_buffer.v` & `sobel_calc.v` - The legacy basic pipeline (kept for reference purposes).

---

## 🚀 How to Build & Run

### Prerequisites
* **Gowin EDA** (V1.9.9 or later recommended)
* **Sipeed Tang Nano 4K** board
* **OV2640 Camera** module (connected to the board interface)
* HDMI Display

### Steps
1. Open the Gowin project file (`sobel_edge.gprj`) in Gowin EDA.
2. In the Design window, right-click the project name and click **Clean** to ensure a fresh build.
3. Run **Synthesis** (`F7`) to compile the Verilog source.
4. Run **Place & Route** (`F8`) to map the design to the GW1NSR-LV4C hardware.
5. Open the **Programmer** and burn the generated `.fs` bitstream to the FPGA.
6. Look at your HDMI monitor!

---

## 🛠️ Known Artifacts & Fixes
* **Diagonal Slanting:** Fixed by ensuring the pipeline outputs exactly `640` active `DE` pulses per line without dropping any trailing pixels. 
* **Flickering Sync:** Fixed by matching the active-low VSYNC polarity required by the Gowin Video Frame Buffer IP.
* **Left-Edge Glowing Lines:** Fixed by injecting a tracking `border_mask` in the Sobel stage, forcefully clearing false gradients generated from the zero-padded kernel boundaries.
