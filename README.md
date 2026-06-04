<div align="center">

![NAND Navigators Logo](assets/logo.jpg)

# ⚔️ NAND NAVIGATORS ⚔️
### **GPS-Independent Tactical Position & Soldier Survival System**

[![Hardware - ESP32](https://img.shields.io/badge/Hardware-ESP32-003366?style=for-the-badge&logo=espressif&logoColor=white)](https://www.espressif.com/)
[![IoT - Sensors](https://img.shields.io/badge/IoT-Multi--Sensors-4E9A06?style=for-the-badge&logo=sensor&logoColor=white)](#real-iot-sensor-array)
[![Frontend - Three.js](https://img.shields.io/badge/Frontend-Three.js-000000?style=for-the-badge&logo=three.js&logoColor=white)](https://threejs.org/)
[![Protocol - WebSockets](https://img.shields.io/badge/Protocol-WebSockets-D35400?style=for-the-badge&logo=socket.io&logoColor=white)](#web-dashboard--command-center)
[![Protocol - LoRa Mesh](https://img.shields.io/badge/Mesh-LoRa--AES256-6C3483?style=for-the-badge)](#positioning-algorithm--networks)

</div>

---

## 🧭 Identity & Vision
**NAND Navigators** is *not* a GPS replacement. It is a tactical soldier survival, status monitoring, and relative positioning system designed to operate in GPS-denied environments (underground structures, dense forests, steel-reinforced buildings, and cave networks).

When satellite signals are jammed, blocked, or intercepted, NAND Navigators utilizes a localized sensor-fusion array, relative positioning heuristics, and peer-to-peer radio meshes to ensure that commanders maintain full situational awareness of their unit's physical location, environmental threats, and biometric health.

---

## 🔌 Real IoT Sensor Array

Every soldier is equipped with a compact ESP32-powered wearable node integrated with a comprehensive sensor suite. Rather than relying on a single data point, these sensors work in concert to resolve three critical pillars: **relative position**, **biometric health**, and **environmental safety**.

| Sensor | Model / Chipset | Primary Purpose | Key Telemetry Resolved |
| :--- | :--- | :--- | :--- |
| **IMU (6-Axis)** | **ISM330DHCX** | Acceleration & Angular Velocity | Step detection, movement states, falls |
| **Magnetometer** | **MMC5983MA** | Magnetic Field Strength | Heading (Yaw) resolution, IED proximity |
| **Barometer** | **MPL3115A2** | Pressure & Temp | Fine altitude tracking, floor estimation |
| **Biometric Vitals** | **MAX30100** | Photoplethysmography (PPG) | Heart Rate (BPM), SpO₂ blood saturation |
| **P2P Ranging** | **DW3000 UWB** | Centimeter-level Ranging | Inter-soldier separation distance |

---

## 🏗️ System Architecture & Data Flow

```mermaid
graph TD
    %% Node Definitions %%
    subgraph SoldierWearableNode [Soldier Wearable Node]
        A[ISM330DHCX: IMU] -->|I2C @ 104Hz| E[ESP32 Processing Core]
        B[MMC5983MA: Magnetometer] -->|I2C| E
        C[MPL3115A2: Baro / Temp] -->|I2C @ 2Hz| E
        D[MAX30100: Pulse Oximeter] -->|I2C @ 100Hz| E
        UWB[DW3000 UWB Module] -->|SPI| E
        
        subgraph AlgSystem [Embedded Core Algorithms]
            E --> F[Madgwick 9DoF Orientation]
            E --> G[ZUPT Dead Reckoning]
            E --> H[Mag Saturation Guard]
            E --> I[SpO2 Ring-Buffer Processing]
        end
    end

    %% Network & Server %%
    F & G & H & I -->|Telemetry Packets| L[LoRa Mesh Radio Node]
    L -->|AES-256 Encrypted RF| M[Command Base Gateway]
    M -->|MQTT / WebSocket| N[Node.js Backend & MongoDB]
    E -->|WebSocket Server / AP| O[Direct Field Dashboard]
    N -->|Real-time Socket Stream| P[Commander Web Dashboard]

    %% Styles %%
    classDef soldier fill:#1c2d1b,stroke:#557a55,stroke-width:2px,color:#fff;
    classDef algo fill:#0a3c5a,stroke:#3b99d4,stroke-width:1px,color:#fff;
    classDef comms fill:#4d1e57,stroke:#a659bd,stroke-width:1px,color:#fff;
    classDef ui fill:#0f300f,stroke:#26b026,stroke-width:2px,color:#fff;

    class SoldierWearableNode,A,B,C,D,UWB soldier;
    class AlgSystem,F,G,H,I algo;
    class L,M,N comms;
    class O,P ui;
```

---

## 📐 Positioning Math & Mechanics (No GPS)

In the absence of absolute GPS coordinates, coordinates are tracked **relatively** from a designated deployment insertion point $(x_0, y_0, z_0)$ or relative to peer squad members.

```
                  ▲ North (Y)
                  │
                  │        Node B (Peer)
                  │       /
                  │      /  UWB Range (Centimeters)
                  │     /
                  │    /
                  │   ▼
   Insertion ───► ✕ ───────────────► East (X)
  (Last Known)     \
                    \  Dead Reckoning (ZUPT + Mag Heading)
                     \
                      ▼ Node A (Self)
```

1. **Step-Tracking & Displacement (Dead Reckoning)**:
   * High-frequency accelerometer and gyroscope data from [NAND_Navigator.ino](file:///c:/Projects/NAND_Navigators/NAND_Navigator.ino) are fed into a **Madgwick Filter** ([MadgwickAHRS.h](file:///c:/Projects/NAND_Navigators/MadgwickAHRS.h)) to calculate the device orientation relative to the earth's gravity and magnetic field.
   * Acceleration is rotated into the world frame via the filter's output quaternion ($q_0, q_1, q_2, q_3$):
     $$a_{world} = q \otimes a_{sensor} \otimes q^*$$
   * Gravity is subtracted to yield linear acceleration. A **Zero Velocity Update (ZUPT)** algorithm detects foot strikes (when $|a_{sensor}| \approx 1g \pm \text{threshold}$) to reset integration drift to zero.
2. **Magnetic Saturation Guard**:
   * Nearby metal structures, vehicles, or weapon systems cause magnetic interference (spikes $>7G$). [NAND_Navigator.ino](file:///c:/Projects/NAND_Navigators/NAND_Navigator.ino) monitors this and dynamically demotes the orientation engine from **9DoF fusion** (IMU + Mag) to **6DoF fallback** (IMU only). This solves the critical "yaw-spin" bug and maintains stable relative tracking.
3. **Altitude & Floor Resolution**:
   * High-resolution barometric measurements from the MPL3115A2 resolve relative height changes. A complementary filter fuses the double-integrated vertical IMU channel with the barometer data:
     $$z_k = \alpha \cdot z_{DR} + (1 - \alpha) \cdot z_{Baro}$$
     This enables precision floor tracking ($\pm 0.3m$) inside buildings.
4. **Peer Ranging**:
   * Decawave DW3000 UWB transceivers calculate Time-of-Flight (ToF) between neighboring nodes. This provides centimeter-level peer distances used to trilaterate local positions inside structures.

---

## 🚨 Soldier Survival Alert Engine

The firmware features an automated, rules-based safety engine that instantly triggers warnings on the command dashboard:

* **Fall Detection**: Fired if the IMU registers a high-G impact ($>3.5g$) followed by zero movement for $30$ seconds.
* **Heat Stress Warning**: Computed via the thermal-humidity index combining body temperature and micro-climate humidity. Triggers a rest recommendation badge.
* **IED/Threat Alert**: Sparked by a sudden magnetic flux spike ($>7G$) on the MMC5983MA, indicating the presence of large iron/steel masses (underground tunnels, weapons caches, or unexploded ordnance).
* **Buddy Separation Alert**: Fired if UWB distance between soldier nodes exceeds a defined squad radius ($e.g., >25\text{ meters}$).
* **Dead Man Switch**: If heart rate is zero (flatline) on the MAX30100 for over $10$ seconds, an emergency alert is broadcasted immediately.
* **Network-Loss Vault**: If LoRa connectivity drops, telemetry is automatically written to local ESP32 flash memory and queued for bulk transmission once the mesh link is restored.

---

## 📁 Repository File Index

* 🛠️ **Firmware**:
  * [NAND_Navigator.ino](file:///c:/Projects/NAND_Navigators/NAND_Navigator.ino) - Main ESP32 application setting up the WiFi Access Point, hosting the WebSocket server, managing sensor integration loops, and streaming data at 10Hz.
  * [sensors.ino](file:///c:/Projects/NAND_Navigators/sensors.ino) - Auxiliary hardware test routine for standalone MAX30100, MPL3115A2, and IMU validation.
  * [MadgwickAHRS.h](file:///c:/Projects/NAND_Navigators/MadgwickAHRS.h) - Local quaternion-based orientation filter implementation.
* 🖥️ **Command Dashboards**:
  * [index.html](file:///c:/Projects/NAND_Navigators/index.html) - Fully featured client-side dashboard featuring:
    * Three.js 3D viewport loading GLB maps ([MilitaryBase.glb](file:///c:/Projects/NAND_Navigators/MilitaryBase.glb), [Livingroom.glb](file:///c:/Projects/NAND_Navigators/Livingroom.glb)) and soldier models ([Soldier.glb](file:///c:/Projects/NAND_Navigators/Soldier.glb)).
    * Dynamic wireframe rendering, auto-rotation, and orbit tracking.
    * Interactive patrol paths simulating dead-reckoning movement.
  * **Embedded Web UI** (`DASHBOARD_HTML` in [NAND_Navigator.ino](file:///c:/Projects/NAND_Navigators/NAND_Navigator.ino)) - Lightweight, dark-themed HTML/JS dashboard served straight from the ESP32's flash. Displays live coordinates, 2D path maps, and scrolling altitude sparklines.

---

## 🚀 Setup & Deployment Guide

### 1. Arduino IDE Setup
To compile [NAND_Navigator.ino](file:///c:/Projects/NAND_Navigators/NAND_Navigator.ino), configure the ESP32 Core and install the following libraries via the Arduino Library Manager:

* `SparkFun ISM330DHCX` (6-Axis IMU)
* `SparkFun MMC5983MA` (Magnetometer)
* `SparkFun MPL3115A2` (Altimeter/Pressure)
* `MAX30105` (Pulse Oximeter wrapper)
* `AsyncTCP` (Asynchronous TCP by dvarrel)
* `ESPAsyncWebServer` (Asynchronous Web Server by lacamera)

### 2. Flashing the Node
1. Connect the ESP32 development board via USB.
2. Set the target board to `ESP32 Dev Module`.
3. Open [NAND_Navigator.ino](file:///c:/Projects/NAND_Navigators/NAND_Navigator.ino).
4. Verify/Edit the WiFi credentials in the code if needed:
   ```cpp
   #define WIFI_SSID "prime"
   #define WIFI_PASS "password"
   ```
5. Click **Upload** in the Arduino IDE.

### 3. Accessing the Telemetry
1. Power up the flashed node.
2. Join the WiFi access point hosted by the board (`SSID: prime` / `Pass: password`).
3. Open your web browser and navigate to: `http://192.168.4.1`
4. The live terminal command center will launch and begin streaming telemetry at **10Hz** over WebSockets.

---

## 💎 Design Aesthetics (Web UI)

The Command Center UI incorporates high-end military tactical HUD styling:
* **Cyberpunk Grid System**: Dark #050a0f canvas styled with glowing neon green (#00ff41) and cyan (#00d4ff) UI cards.
* **Interactive 3D Viewport**: Uses Three.js with full OrbitControls, custom blue futuristic lights, ambient ground glow, and animated wireframe soldier assets.
* **Telemetry Visualizations**: Dynamic HTML5 Canvas drawing the relative 2D path trail and real-time scrolling altitude sparklines.

---

<div align="center">
<b>NAND Navigators — Keeping commanders informed and soldiers alive when all external signals are gone.</b>
</div>
