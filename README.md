# RP2040 3-Axis CNC Controller & PC GUI (MicroPython + PIO + DMA)

> **⚠️ DISCLAIMER / DEMO NOTICE**
> This project was created strictly for **educational, experimental, and demonstration purposes**. It is **not** certified or intended for unsupervised industrial or production CNC machining. Always supervise the machine during operation, test movements without a cutting tool/laser first, and ensure proper hardware safety interlocks (physical emergency stop switches) are in place. Use entirely at your own risk.

> **📄 OPEN SOURCE LICENSE**
> This software is **Open Source** and released under the **MIT License**. You are free to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the software, provided that the original copyright notice and disclaimer are included.

---

## Overview

This repository provides a complete, lightweight **3-axis (X, Y, Z) CNC and Laser/Spindle motion control system** built for the **Raspberry Pi Pico (RP2040)** using **MicroPython**, paired with a **PC-side graphical user interface (GUI)** written in Python (`tkinter`).

Unlike traditional software-timed step generators, this controller offloads pulse generation to the RP2040's **Programmable I/O (PIO)** state machines running at a fixed **125 MHz** clock (8 ns resolution) and feeds pre-calculated motion segments via **DMA (Direct Memory Access)**—eliminating jitter and Python garbage-collection pauses during motion.

---

## Key Features

### 1. Raspberry Pi Pico Firmware (`cnc_controller_3axis_usb_en.py`)
* **Hardware-Timed 125 MHz PIO Stepper Engine:** Generates precise `1.00 µs` HIGH step pulses up to **500 kHz** per axis with synchronized `IRQ` start triggers across X, Y, and Z.
* **Zero-CPU-Overhead DMA Streaming:** Transfers pre-calculated 32-bit `(step_count, delay)` motion slices directly from RAM to PIO TX FIFOs.
* **Selectable Acceleration Profiles:** Switch between **S-Curve (`"scurve"`)** and **Trapezoidal (`"trapez"`)** velocity profiles via a single configuration parameter (`MOTION_PROFILE`).
* **Non-Blocking USB Serial Ring Buffer:** Continuously receives and acknowledges (`ok`) incoming G-code lines over USB while motors are in motion.
* **Spindle / Laser PWM Control:** Supports `M3`/`M4` (on), `M5` (off), and `S0`–`S1000` power scaling.
* **Hardware Safety & Position Recovery:**
  * Dedicated **Emergency Stop (`E-Stop`)** interrupt that immediately disables drivers, halts PWM, aborts DMA, and calculates the exact stopping coordinates from remaining DMA/FIFO/PIO registers before resetting.
  * Hardware **Pause / Resume** toggle that freezes step pulses while maintaining motor holding torque.
  * Two-stage **Homing (`G28`)** routine (fast approach, pull-off, slow precision latch).

### 2. PC-Side Graphical Control Panel (`cnc_gui_sender.py`)
* **Auto-Port Detection:** Automatically detects connected Raspberry Pi Pico boards (`VID: 0x2E8A`).
* **Live Digital Readout (DRO):** Displays real-time machine coordinates (`X`, `Y`, `Z`), controller state (`RUN`, `HOLD`, `ALARM`), and ring buffer usage (`Buf`).
* **Manual Jogging & Homing:** Interactive XY/Z jog buttons with selectable step increments (`0.1`, `1.0`, `10.0`, `50.0 mm`) and feedrate control.
* **Spindle / Laser Control:** Quick PWM power setting (`S0–S1000`) and ON/OFF buttons.
* **Flow-Controlled File Streaming:** Streams `.gcode` files with sliding-window acknowledgment tracking (`MAX_IN_FLIGHT_LINES`) and a live progress bar.
* **Manual Data Input (MDI):** Send single G-code commands directly and monitor console responses.

---

## Default Hardware Pinout (Raspberry Pi Pico)

| Function | GPIO Pin | Physical Pin | Notes |
| :--- | :--- | :--- | :--- |
| **X STEP** | `GP2` | Pin 4 | Output to Stepper Driver |
| **X DIR** | `GP3` | Pin 5 | Output to Stepper Driver |
| **Y STEP** | `GP4` | Pin 6 | Output to Stepper Driver |
| **Y DIR** | `GP5` | Pin 7 | Output to Stepper Driver |
| **Z STEP** | `GP6` | Pin 9 | Output to Stepper Driver |
| **Z DIR** | `GP7` | Pin 10 | Output to Stepper Driver |
| **ENABLE** | `GP8` | Pin 11 | Active LOW (`0` = Enabled, `1` = Disabled) |
| **PWM Output** | `GP9` | Pin 12 | Laser TTL / Spindle PWM (`0–3.3V`) |
| **X Limit Switch** | `GP10` | Pin 14 | Active LOW (`PULL_UP`, connects to GND) |
| **Y Limit Switch** | `GP11` | Pin 15 | Active LOW (`PULL_UP`, connects to GND) |
| **Z Limit Switch** | `GP12` | Pin 16 | Active LOW (`PULL_UP`, connects to GND) |
| **E-Stop Button** | `GP14` | Pin 19 | Active LOW (`PULL_UP`, connects to GND) |
| **Pause Button** | `GP15` | Pin 20 | Active LOW (`PULL_UP`, connects to GND) |

*(Note: Default mechanical calibration is configured for a **GT2 belt (2 mm pitch) + 20-tooth pulley + 1/16 microstepping = 80.0 steps/mm** on X/Y, and **400.0 steps/mm** on Z.)*

---

## Supported G-Code & Real-Time Commands

* **Motion:** `G0` / `G00` (Rapid positioning), `G1` / `G01` (Linear interpolation with `F` feedrate in mm/min)
* **Coordinate Modes:** `G90` (Absolute positioning), `G91` (Relative / Incremental positioning)
* **Homing:** `G28` (Home all axes: Z first, then X and Y)
* **Spindle / Laser:** `M3` / `M4` (Enable PWM), `M5` (Disable PWM), `S<0-1000>` (Set PWM duty cycle)
* **Real-Time Commands:**
  * `?` — Request live machine status and position report
  * `!` — Immediate Emergency Stop
  * `~` — Resume from Pause state
  * `$X` — Unlock E-Stop alarm state

---

## Quick Start Guide

### Step 1: Flash the Raspberry Pi Pico
1. Install **MicroPython (v1.22 or newer)** on your Raspberry Pi Pico.
2. Upload `cnc_controller_3axis_usb_en.py` to the Pico and rename it to **`main.py`** so it starts automatically on boot.

### Step 2: Run the PC GUI
1. Ensure Python 3 is installed on your computer, then install `pyserial`:
   ```bash
   pip install pyserial
   ```
2. Launch the graphical controller:
   ```bash
   python cnc_gui_sender.py
   ```
3. Select the Pico's serial port, click **Connect**, run **HOME (`G28`)** (or unlock with `$X` if testing without limit switches), and load your `.gcode` file.

---

## MIT License

Copyright (c) 2026 Open Source Contributors

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
