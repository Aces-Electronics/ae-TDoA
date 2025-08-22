

<h1 align="center">
  <a href="http://aceselectronics.com.au"><img src=".repo_files/ae_red_320_nobg.png" alt="Ace's Electronics" width="200"></a>  

  Ace's Electronics Pty Ltd  
</h1>

# ESP32 Drone Sound TDoA Network (with Goertzel/Band‑Pass, Gauss‑Newton, w/Temp/Humidity Correction)

## Overview
This project implements a distributed network of ESP32 nodes to detect, timestamp, and locate drone motor sounds using Time‑Difference‑of‑Arrival (TDoA) and GPS‑synchronised timing. Nodes are equipped with I²S microphones, GPS modules with PPS output, optional temperature/humidity sensors, and communicate via ESP‑NOW in a broadcast topology.

Roles:
- **SENSOR** — Detects drone sounds (band‑pass+envelope *or* Goertzel), captures GPS position and PPS‑synced timestamp, broadcasts the event.
- **COORDINATOR** — Receives events, clusters them, and estimates 2D source position using a **Gauss‑Newton** nonlinear least‑squares TDoA solver (faster and more accurate than coarse grid search).

## Key Features
- GPS PPS synchronisation for microsecond‑level time alignment.
- **Two detectors** (choose at compile time):
  - **Band‑pass + envelope** (configurable center/Q) for broadband prop noise.
  - **Goertzel** bins targeting harmonic lines (e.g., 200/400/600/800 Hz). 
- **Gauss‑Newton** TDoA solver with robustification and convergence checks.
- **Speed‑of‑sound compensation** using temperature/humidity (BME280/SHT31 optional). If no sensor, falls back to 343 m/s.
- ESP‑NOW broadcast of timestamped events.

## Hardware
**Per SENSOR node**
- ESP32‑WROOM module
- I²S MEMS microphone (e.g., INMP441)
- GPS receiver with PPS (e.g., u‑blox NEO‑M8N)
- (Optional) BME280 or SHT31 for ambient T/RH
- Power source

**COORDINATOR**
- ESP32‑WROOM
- (Optional) GPS (to establish ENU origin quickly)
- Power source

### Pinout (defaults — change in CONFIG)
**I²S mic**  
WS/LRCL→GPIO 25, BCLK→GPIO 26, DOUT→GPIO 34  
**GPS UART**  
GPS TX→ESP32 RX GPIO 16, GPS RX→ESP32 TX GPIO 17, PPS→GPIO 4 (interrupt)  
**I²C (temp/RH)**  
SDA→GPIO 21, SCL→GPIO 22

## Software Setup
- Arduino core for ESP32 (>= 2.0.11)
- Libraries:
  - `TinyGPSPlus`
  - *(optional)* `Adafruit_BME280` **or** `Adafruit_SHT31`
- Open this file, choose role & detector, set unique `NODE_ID`, build & flash.

## Operation
1. Deploy ≥3 SENSOR nodes with GPS sky view (the more the better). Space them widely (e.g., 30–150 m baselines).  
2. Start nodes; ensure PPS is ticking on each (Serial shows PPS seen).  
3. When the drone is audible, sensors trigger and broadcast a single event packet.  
4. COORDINATOR clusters arrivals within a small time window and runs Gauss‑Newton to estimate the source ENU (printed to Serial).  

## Constraints / Field Tips
- **Timing**: PPS sync is critical. Re‑sync frequently; clocks still drift between PPS pulses.
- **Environment**: Wind/terrain cause multipath; detector helps reject non‑drone energy.
- **Calibration**: Per‑node fixed latency (mic/ADC/ISR) can be measured and subtracted (`PER_NODE_US_OFFSET`).
- **Speed of sound**: Use the sensor. Otherwise set a reasonable site temperature for better accuracy.
