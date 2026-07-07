# Sci-Fi HUD AR Edge Pipeline for Tang Nano 4K

This repository contains an advanced, real-time "Sci-Fi HUD" hardware edge-detection pipeline built for the **Sipeed Tang Nano 4K** FPGA. It processes a live video feed from an OV2640 camera, applies advanced computer vision techniques purely in hardware (Verilog), and outputs a neon-colored augmented reality overlay via HDMI.

This pipeline was designed from the ground up to achieve maximum performance using zero DSP multipliers and minimal block RAM (BSRAMb), operating in a perfectly lockstepped, 10-clock latency datapath.

---

## 🌟 Key Features

* **Real-Time 640x480 Video Processing**: Processes the live camera feed at the native camera pixel clock (~24MHz) with a microscopic latency of just 10 clock cycles.
* **Multiplier-Free Spatial Filtering**: All Gaussian and Sobel convolutions are implemented using highly optimized, multiplier-free adder trees and arithmetic bit-shifts (0 DSP macros used).
* **Directional Edge Analysis**: Calculates approximated gradient magnitude ($|G_x| + |G_y|$) and quantizes the gradient angle into three spatial bins: Horizontal, Vertical, and Diagonal.
* **Non-Maximum Suppression (NMS)**: Thins thick edge responses into razor-sharp, 1-pixel wide lines by performing gradient-aware local maxima suppression.
* **Neon Sci-Fi Overlay**: Encodes edge topologies into vibrant RGB565 colors:
  * 🔴 **Red**: Vertical Edges
  * 🔵 **Blue**: Horizontal Edges
  * 🟢 **Green**: Diagonal Edges
* **Intelligent Border Masking**: Tracks dynamic horizontal and vertical beam counters to gracefully mask off image borders, preventing false edges caused by zero-padded kernel boundaries.

---

## 🏗️ Hardware Architecture

The core of the project is a 4-stage pipelined datapath. To perform 2D spatial filtering (3x3 kernels) on a 1D pixel stream, the architecture utilizes Gowin Block RAMs (BSRAMb) configured as ping-pong line buffers to create a 3x3 sliding window.

```mermaid
graph TD
    cam[OV2640 Camera] -->|RAW10 Pixels| top(Video Top: Grayscale Conversion)
    
    subgraph Edge Detection Pipeline [Advanced AR Edge Pipeline]
        blur[Stage 1: Gaussian Blur 3x3<br>2x BSRAM Line Buffers]
        sobel[Stage 2: Directional Sobel<br>2x BSRAM Line Buffers]
        nms[Stage 3: 1D Non-Maximum Suppression<br>Shift Registers]
        overlay[Stage 4: Sci-Fi Video Overlay<br>RGB565 Palette Mapper]
        
        blur -->|Blurred Grayscale Stream| sobel
        sobel -->|Edge Magnitude| nms
        sobel -->|Edge Direction| nms
        nms -->|Thinned Magnitude| overlay
        nms -->|Edge Direction| overlay
    end
    
    top -->|8-bit Grayscale Stream| blur
    
    overlay -->|Neon RGB565 Stream| fb[Gowin Video Frame Buffer DDR3]
    fb -->|Scaled Video Stream| hdmi[HDMI / DVI Output Controller]

    classDef stage fill:#2e2e4a,stroke:#6a6ab5,stroke-width:2px,color:#fff;
    class blur,sobel,nms,overlay stage;
```

---

## 🔍 Detailed Module Breakdown

### 1. `gaussian_blur.v`
Camera sensors are notoriously noisy. Calculating derivatives (edges) on raw noise results in a chaotic, speckled output. This module acts as a low-pass filter.
- **Line Buffers**: Instantiates two arrays of `reg [7:0] bram [0:639]`. Using Gowin's synthesis inference (`ram_style="block"`), a synchronous write and synchronous read infers dedicated on-chip BSRAMb macros instead of eating up logic LUTs.
- **Multiplier-Free Math**: The standard Gaussian kernel `[1 2 1; 2 4 2; 1 2 1]` is applied. Instead of multiplying by 2 or 4, the module simply shifts the 8-bit bus left by 1 bit (`<< 1`) or 2 bits (`<< 2`). The 9 values are summed into a 12-bit accumulator, and then right-shifted by 4 (`>> 4`) to divide by 16.

### 2. `sobel_directional.v`
Takes the smoothed output and calculates the spatial derivatives.
- **Gradients**: Uses the classic Sobel operators. $G_x$ measures horizontal intensity changes, and $G_y$ measures vertical intensity changes.
- **Direction Quantization**: Rather than calculating an expensive inverse tangent (`atan2(Gy, Gx)`), the module approximates the angle using simple magnitude comparisons:
  - If $|G_y| > 2 \times |G_x|$ ➔ The edge is horizontal.
  - If $|G_x| > 2 \times |G_y|$ ➔ The edge is vertical.
  - Otherwise ➔ The edge is diagonal.
- **Border Masking**: A deeply pipelined tracking counter delays the horizontal pixel coordinate (`h_cnt`) to perfectly align with the data arriving from the BRAM. It forces the output to `0` on the borders of the frame, masking out the artificial edges created by the pipeline's zero-padding.

### 3. `nms_thinning.v`
A Sobel filter usually returns "thick" edges that are several pixels wide, which ruins the "Sci-Fi" aesthetic.
- **1D Suppression**: This module tracks the last 3 pixels in a horizontal shift register. If the pixel is determined to be a *vertical* edge (meaning the gradient flows horizontally), it checks if the center pixel's magnitude is strictly greater than its left and right neighbors. If it isn't, the pixel is suppressed (forced to `0`).

### 4. `video_overlay.v`
The final stage acts as a palette mapper.
- Converts the thinned 8-bit magnitude back into a 16-bit RGB565 space.
- Applies a hard threshold to cut out weak, ambient gradients.
- Maps the 2-bit direction code into distinct hex colors: `16'b00000_000000_11111` (Blue), `16'b11111_000000_00000` (Red), etc.

---

## ⏱️ Pipeline Latency & Timing Analysis

The pipeline is designed to be perfectly lockstepped with the incoming `HREF` (Data Enable) and `VSYNC` signals from the camera. The frame buffer IP on the Tang Nano expects a continuous, perfectly timed stream of 640 pixels per line.

By avoiding asynchronous FIFOs, the pipeline maintains synchronous delay matching. The total delay from the camera pin to the Frame Buffer write port is exactly **10 clock cycles**:

| Module | Processing Operation | Wait States | Cumulative Latency |
| :--- | :--- | :--- | :--- |
| **Gaussian Blur** | BRAM Read (1) + Shift Register (1) + Out Reg (1) | 3 clocks | 3 clocks |
| **Sobel Directional** | BRAM Read (1) + Shift Register (1) + Out Reg (1) | 3 clocks | 6 clocks |
| **NMS Thinning** | 3-Tap Shift Register Propagation (3) | 3 clocks | 9 clocks |
| **Video Overlay** | RGB565 Multiplexing and Registration (1) | 1 clock | **10 clocks** |

To prevent the video frame from skewing diagonally, the `HREF` and `VSYNC` signals are passed through parallel shift registers matching these exact latencies. Thus, when `out_de` goes high to write the pixel into DDR3 memory, the timing bounds are mathematically identical to the raw camera feed.

---

## 📁 File Structure

* `video_top.v` - Top-level integration. Handles the clock generation, camera interface, active-low VSYNC synchronization, and pipeline instantiation.
* `gaussian_blur.v` - Stage 1 (Blur).
* `sobel_directional.v` - Stage 2 (Edges + Direction).
* `nms_thinning.v` - Stage 3 (Thinning).
* `video_overlay.v` - Stage 4 (Colors).
* `line_buffer.v` & `sobel_calc.v` - The legacy basic pipeline (kept for reference purposes).

---

## 🚀 How to Build & Run

### Prerequisites
* **Gowin EDA** (V1.9.9 or later recommended)
* **Sipeed Tang Nano 4K** board
* **OV2640 Camera** module
* HDMI Display

### Steps
1. Open the Gowin project file (`sobel_edge.gprj`) in Gowin EDA.
2. In the Design window, right-click the project name and click **Clean** to ensure a fresh build cache.
3. Run **Synthesis** (`F7`) to compile the Verilog source.
4. Run **Place & Route** (`F8`) to map the design to the GW1NSR-LV4C hardware limits.
5. Open the **Programmer** and burn the generated `.fs` bitstream to the FPGA's SRAM or Flash.
6. Look at your HDMI monitor to see the HUD!

---

## 🖼️ Results / Demo

The images below show the Sci-Fi HUD AR Edge Pipeline running live on the Tang Nano 4K, capturing real-time neon-colored edge detection output on the HDMI display.

![Sci-Fi HUD AR Edge Detection Output - Image 1](image1%20(1).jpeg)

![Sci-Fi HUD AR Edge Detection Output - Image 2](image1%20(2).jpeg)
