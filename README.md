<img width="1640" height="924" alt="1" src="https://github.com/user-attachments/assets/9edae952-b7ce-47f4-b53e-380a8e9debef" />

# ESP32 Water Flow Meter & Gas Leak Safety System

![Platform](https://img.shields.io/badge/Platform-ESP32-blue?logo=espressif&logoColor=white)
![Framework](https://img.shields.io/badge/Framework-Arduino%20IDE-00979D?logo=arduino&logoColor=white)
![Interface](https://img.shields.io/badge/Dashboard-Local%20Wi--Fi%20Web%20UI-10b981)
![License](https://img.shields.io/badge/License-MIT-lightgrey)

An IoT-enabled **Water Flow Monitoring and Gas Leakage Auto-Cutoff Safety System** built on the **ESP32**. The system measures real-time liquid flow (L/min, mL/s, and Hall-effect pulse frequency in Hz), continuously monitors ambient gas levels with an MQ-series sensor, displays status locally on a **16×2 I2C LCD**, and automatically shuts off a **12V solenoid valve** via a relay when a gas leak is detected.

When a high-gas trip occurs, the firmware **latches the fault state**—keeping the valve closed and the LCD/buzzer alert active until an operator manually clears and unlocks the system from the live local Wi-Fi web dashboard.

---

## Project Preview

<!-- Replace the filenames below with your actual uploaded image paths inside an /images folder -->
<!-- ![Hardware Setup](images/hardware-setup.jpg) -->
<!-- ![Live Web Dashboard](images/web-dashboard.jpg) -->

> **Watch the full build tutorial on YouTube:** [Just Do Electronics](https://www.youtube.com/@JustDoElectronics)  
> **Full written guide & schematics:** [justdoelectronics.com](https://www.justdoelectronics.com)

---

## Key Features

- **Real-Time Water Flow Telemetry:** Tracks inlet flow status, Hall-effect sensor frequency (`Hz`), outlet flow rate (`L/min`), and flow velocity (`mL/s`) using an interrupt-driven YF-S201 sensor.
- **Continuous Gas Leak Detection:** Samples an MQ-series gas sensor on an ESP32 ADC1 channel (fully compatible with active Wi-Fi).
- **Automatic Solenoid Valve Shut-Off:** Cuts power to the 12V solenoid valve through a 5V relay module immediately when gas exceeds the safety threshold.
- **Safety Fault Latching & Manual Unlock:** Prevents the valve from re-opening automatically during an intermittent leak; remains locked until the user clicks **Clear Fault & Unlock** on the web dashboard.
- **Auto-Cutoff Mode Toggle:** Enable or disable automatic cutoff protection directly from the browser interface.
- **Local Status & Audible Alerts:** 16×2 I2C LCD displays live readings and `FAULT: HIGH GAS!` warnings alongside onboard indicator LEDs and a piezo buzzer.
- **Zero-Cloud Local Web Dashboard:** Served directly by the ESP32 over local Wi-Fi—accessible from any phone or laptop browser on the same 2.4 GHz network.

---

## Hardware Components

| Component | Specification / Model | Qty | Function |
| :--- | :--- | :---: | :--- |
| **Microcontroller** | ESP32 DevKit V1 (ESP32-WROOM-32) | 1 | Main controller, interrupt counting, ADC, I2C, and local WebServer |
| **Water Flow Sensor** | YF-S201 (Hall-Effect, 5V) | 1 | Generates digital pulses proportional to liquid flow rate |
| **Gas Sensor** | MQ-Series Module (MQ-2 / MQ-5 / MQ-6 / MQ-135) | 1 | Detects combustible or hazardous gas leakage |
| **Solenoid Valve** | 12V DC Normally Closed (NC) Valve | 1 | Physically blocks flow when de-energized by the relay |
| **Relay Module** | 1-Channel 5V Optocoupled Relay | 1 | Switches the 12V solenoid valve load safely |
| **Display** | 16×2 Character LCD with I2C Backpack | 1 | Local telemetry and latched fault readout |
| **Audible & Visual Alerts** | Active Piezo Buzzer + Red/Yellow LEDs | 1 Set | On-board alarm and system state indicators |
| **Power Supply** | 12V DC Adapter + Barrel Jack Terminal | 1 | Powers the 12V solenoid valve (and 5V rail via regulator/USB) |

---

## Pin Configuration

> **Note:** Update the GPIO numbers below if your `.ino` firmware uses different `#define` assignments.

| Peripheral | Module Pin | Recommended ESP32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **16×2 I2C LCD** | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | Default ESP32 hardware I2C bus (`0x27` or `0x3F`) |
| **MQ Gas Sensor** | `AO` (Analog Out) | `GPIO 34` (`ADC1`) | Must stay on an **ADC1** pin (`GPIO 32–39`) while Wi-Fi is active |
| **YF-S201 Flow Sensor** | `Signal` (Yellow) | `GPIO 27` *(update to match code)* | Interrupt-capable digital input |
| **Relay Module** | `IN` | `GPIO 25` *(update to match code)* | Controls 12V solenoid valve (`COM` & `NO` terminals) |
| **Piezo Buzzer** | `+` | `GPIO 26` *(update to match code)* | Active HIGH alarm output |
| **Common Ground** | `GND` | `GND` | Tie ESP32, sensors, LCD, and relay grounds together |

---

## How the Safety & Fault-Latch Logic Works

1. **Normal Operation:** The ESP32 counts falling/rising pulses from the YF-S201 Hall sensor every second to compute `Hz`, `L/min`, and `mL/s`, while continuously reading the MQ gas sensor.
2. **Gas Leak Trip:** When **Auto-Cutoff Mode** is enabled and the gas reading crosses the threshold:
   - The relay switches OFF to close the **12V solenoid valve**.
   - The 16×2 LCD latches the `FAULT: HIGH GAS!` warning and activates the buzzer/fault LED.
   - The web dashboard displays the red **FAULT LATCHED: HIGH GAS TRIP** banner.
3. **Manual Reset:** After the area is ventilated and gas levels return to safe limits, click **Clear Fault & Unlock** on the web dashboard to reset the latch and restore normal operation.

---

## Getting Started

### 1. Required Arduino Libraries
Install the following in **Arduino IDE → Tools → Manage Libraries**:
- **ESP32 Board Package** by Espressif Systems (via Boards Manager)
- **LiquidCrystal_I2C** by Frank de Brabander
- Built-in ESP32 libraries: `WiFi.h`, `WebServer.h`, `Wire.h`

### 2. Configure Wi-Fi Credentials
Open the `.ino` sketch and update your **2.4 GHz** Wi-Fi or mobile hotspot credentials (ESP32 does not support 5 GHz networks):

```cpp
const char* ssid     = "YOUR_2.4GHZ_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";
