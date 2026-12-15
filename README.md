# WIFI_SPATIAL_TELEMETRY_PROBE
# ESP32-Based Wi-Fi Spatial Telemetry Probe

**A portable, embedded Wi-Fi site-surveying system for real-time 2.4 GHz RSSI measurement, spatial coverage mapping, orientation monitoring, and browser-based visualisation.**

## Overview

The **Wi-Fi Spatial Telemetry Probe** is an ESP32-based portable wireless measurement system developed to investigate indoor Wi-Fi signal strength across configurable spatial positions and measurement heights.

The system combines real-time Received Signal Strength Indicator (RSSI) acquisition with inertial sensing, ultrasonic height measurement, digital signal processing, and spatial data analysis.

Built around a dual-core ESP32, the probe integrates an MPU6050 IMU, BMP180 temperature and pressure sensor, SSD1306 OLED display, and HC-SR04 ultrasonic sensor into a battery-powered hardware prototype.

The ESP32 also hosts a browser-based web application that provides live sensor monitoring, Wi-Fi signal heat maps, 3D grid visualisation, directional RSSI analysis, measurement statistics, system diagnostics, and CSV data exports.

The dashboard is accessible through a web browser on a phone or computer connected to the same Wi-Fi network, without requiring a separate cloud server or dedicated desktop application.

## Key Features

- **Real-Time Wi-Fi RSSI Monitoring:** Acquires the associated 2.4 GHz access point's RSSI at a nominal sampling rate of 4 Hz.
- **Digital Signal Processing:** Implements a five-sample median filter followed by an Exponential Moving Average (EMA) filter with α = 0.2.
- **Orientation Monitoring:** Uses the MPU6050 to estimate roll, pitch, and relative yaw.
- **Ultrasonic Height Measurement:** Uses HC-SR04 time-of-flight ranging with temperature compensation and tilt correction.
- **Environmental Monitoring:** Measures temperature and atmospheric pressure using the BMP180.
- **Configurable Spatial Grid:** Supports 1–10 columns and 1–10 rows, with 1 m × 1 m cells and two measurement levels (1.00 m and 1.50 m).
- **RSSI Statistical Analysis:** Calculates mean RSSI, power-averaged RSSI, standard deviation, confidence intervals, and measurement-quality indicators.
- **Signal Strength Ranking:** Automatically identifies the three strongest and three weakest eligible measured positions.
- **Wi-Fi Heat Map:** Visualises the spatial distribution of measured RSSI values using interpolation between measured positions.
- **3D Spatial Visualisation:** Displays measured positions and the configured survey grid.
- **Directional RSSI Analysis:** Provides a manual 360° directional sweep divided into 36 angular bins of 10° each.
- **Embedded Web Dashboard:** Provides real-time monitoring and survey control through HTTP and WebSocket communication.
- **CSV Data Export:** Supports Full Report, Grid Points, Polar Pattern, and Live Log exports.
- **Portable Operation:** Uses a rechargeable 3.7 V lithium-ion battery.

## Hardware Components

| Component | Function |
|---|---|
| ESP32-WROOM-32 development board | Main controller and Wi-Fi communication |
| MPU6050 | Three-axis accelerometer and gyroscope for orientation estimation |
| BMP180 | Temperature and atmospheric pressure measurement |
| SSD1306 OLED (128 × 64) | Local system information display |
| HC-SR04 | Ultrasonic height measurement |
| 18650 Li-ion battery (3.7 V, 2000 mAh labelled capacity) | Portable power supply |
| Veroboard and wiring | Hardware integration and prototyping |

## System Architecture

The system consists of three main functional layers:

1. **Hardware Layer:** ESP32, sensing modules, OLED display, battery, and physical assembly.
2. **Firmware Layer:** Sensor acquisition, Wi-Fi RSSI processing, orientation estimation, ultrasonic ranging, statistical calculations, and measurement management.
3. **Web Application Layer:** Live monitoring, spatial grid configuration, heat maps, 3D visualisation, directional analysis, diagnostics, and data export.

### Embedded Processing Architecture

The firmware uses FreeRTOS tasks distributed across the ESP32's two processing cores:

| Task | Core | Function |
|---|---|---|
| sensorTask | Core 1 | MPU6050 acquisition and orientation estimation at a nominal 200 Hz |
| rssiTask | Core 0 | RSSI acquisition, filtering, and ultrasonic measurement at 4 Hz |
| uiTask | Core 0 | OLED updates, measurement management, statistics, HTTP server, and WebSocket communication |

The application uses HTTP on port 80 to serve the dashboard and WebSocket communication on port 81 for live updates and browser-issued commands.

## Hardware Connections

The MPU6050, BMP180, and SSD1306 OLED share the ESP32 I²C interface.

| Connection | ESP32 GPIO | Module |
|---|---|---|
| SDA | GPIO 21 | MPU6050, BMP180, SSD1306 |
| SCL | GPIO 22 | MPU6050, BMP180, SSD1306 |
| Ultrasonic Trigger | GPIO 25 | HC-SR04 |
| Ultrasonic Echo | GPIO 26 | HC-SR04 |

**Important:** The HC-SR04 Echo output may operate at 5 V. Use a suitable resistor voltage divider to ensure that the signal entering the ESP32 GPIO is within its 3.3 V logic limit. The original firmware wiring note specifies a 1 kΩ and 2 kΩ divider.

The power supply uses a rechargeable 3.7 V nominal 18650 lithium-ion cell, with the ESP32 development board's onboard regulator providing the required regulated logic supply. Follow the power-input requirements of the actual development board.

## Software Requirements

- Arduino IDE
- ESP32 Arduino Board Package
- Adafruit BMP085 Library
- Adafruit GFX Library
- Adafruit SSD1306 Library
- WebSockets Library (providing `WebSocketsServer.h`)

The Wire, WiFi, WebServer, ESPmDNS, and Preferences interfaces are provided by the Arduino-ESP32 environment.

## Installation and Setup

### 1. Clone or Download the Repository

Download this repository to your computer or clone it using Git:

```bash
https://github.com/daniyalkhalid3919-spec/WIFI_SPATIAL_TELEMETRY_PROBE.git
```

### 2. Install Required Libraries

Open Arduino IDE and install the required libraries through the Library Manager:

- Adafruit BMP085 Library
- Adafruit GFX Library
- Adafruit SSD1306
- WebSockets

### 3. Configure Wi-Fi Credentials

Open the main `.ino` firmware file and locate the Wi-Fi configuration:

```cpp
const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
```

Replace the placeholders with the credentials of your own 2.4 GHz Wi-Fi network.

**Security Note:** Do not commit personal Wi-Fi credentials to a public repository.

### 4. Select the ESP32 Board

In Arduino IDE:

1. Select the appropriate ESP32 development board, such as ESP32 Dev Module.
2. Select the connected COM port.
3. Verify that the required libraries are installed.
4. Compile and upload the firmware.

### 5. Access the Web Dashboard

After uploading:

1. Open the Arduino IDE Serial Monitor.
2. Set the baud rate to 115200.
3. Connect the ESP32 to the configured Wi-Fi network.
4. Obtain the ESP32 IP address printed in the Serial Monitor.
5. Open that IP address in a web browser on another device connected to the same Wi-Fi network.

Example:

```text
http://192.168.x.x
```

Use the actual IP address displayed by your ESP32.

## Operating Instructions

### Spatial Grid Configuration

- Enter the required number of columns and rows through the web dashboard.
- Each horizontal cell represents 1 m × 1 m.
- Each cell has two measurement levels: 1.00 m and 1.50 m.
- Select the desired grid coordinate and measurement level.

### Measurement Procedure

1. Select the required grid position.
2. Select the measurement height.
3. Position the probe at the required height and keep it level and stationary.
4. Start the measurement through the web dashboard.
5. Allow the firmware to collect 40 RSSI samples.
6. Review the resulting statistics and spatial visualisation.
7. Repeat the process for other grid positions.

Each measurement run takes approximately 10 seconds at the nominal 4 Hz sampling rate.

### Physical BOOT Button Controls

| Button Action | Function |
|---|---|
| Single click | Switch measurement height level |
| Double click | Advance to the next grid cell |
| Hold for 1.5 seconds | Start or stop measurement |

### Directional RSSI Sweep

The Polar section provides a manual directional RSSI measurement mode. The operator rotates the probe slowly through 360°, while the firmware records RSSI values in 36 angular bins.

The application calculates directional signal metrics when sufficient angular data has been collected.

## Experimental Results

The documented experimental configuration used a 3 × 4 spatial grid, providing 24 possible measurement positions across two height levels.

The captured experimental dataset includes:

| Parameter | Recorded Value |
|---|---|
| Grid configuration | 3 × 4 |
| Horizontal cell dimensions | 1 m × 1 m |
| Available measurement positions | 24 |
| Measured positions | 7 |
| Measurement level represented | 1.00 m |
| Total measurement runs | 8 |
| Total RSSI samples | 320 |
| Power-averaged RSSI range | −42.9 to −27.7 dBm |
| Displayed standard deviation range | 1.6–3.8 dB |

The strongest measured position recorded −27.7 dBm, while the weakest measured position recorded −42.9 dBm.

The dashboard identifies these positions and visualises their spatial distribution using heat maps and 3D representations.

**Note:** These results represent the captured experimental session, not a complete measurement of all 24 available positions.

## Limitations and Measurement Considerations

- RSSI values are chipset-reported measurements and are not calibrated RF power measurements.
- Horizontal grid positions are selected manually by the operator rather than detected automatically.
- Vertical height is estimated using ultrasonic ranging.
- MPU6050 yaw is obtained through gyroscope integration and may drift because the sensor does not include a magnetometer.
- Interpolated heat-map colours between unmeasured positions are visual representations, not additional measured data.
- Directional polar analysis represents the received RSSI response in the indoor measurement environment; it is not a calibrated far-field antenna radiation pattern.
- Measurement-quality flags identify movement, probe tilt, and height deviations. Flagged RSSI samples remain included in the recorded statistics.

## Academic Context

**Project:** ESP32-Based Mobile Spatial Telemetry Probe for Real-Time Wi-Fi Site Surveying and Antenna Radiation Pattern Mapping

**Course:** Communication Systems (TC-307) – Open-Ended Lab Project

**Department:** Telecommunications Engineering

**University:** NED University of Engineering and Technology

**Project Lead and Primary Technical Developer:** Daniyal Khalid

The project demonstrates the practical integration of wireless communication, embedded systems, sensor fusion, digital signal processing, spatial measurement, and web-based data visualisation.

---

**Developed as an undergraduate engineering project at NED University of Engineering and Technology.**
