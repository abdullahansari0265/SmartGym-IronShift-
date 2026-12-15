# 🏋️ SmartGym — IRONSHIFT
**AI-Powered Automated Weight Stack Selector & Velocity-Based Training (VBT) Ecosystem**

[![Hardware](https://img.shields.io/badge/MCU-ESP32--C3%20SuperMini-crimson?style=flat-square)](./IronShift.ino)
[![Sensors](https://img.shields.io/badge/Sensors-VL53L0X%20ToF%20%2B%20MPU6050%20%2B%20IR-rose?style=flat-square)](./IronShift.ino)
[![Cloud](https://img.shields.io/badge/Backend-Firebase%20RTDB-amber?style=flat-square)](./SmartGym_WebApp.html)
[![CAD](https://img.shields.io/badge/CAD-Fusion%20360%20%2F%203MF%20Prototypes%201--4-zinc?style=flat-square)](#repository-structure)

**SmartGym (powered by the IRONSHIFT hardware unit)** is a low-cost, retrofit mechatronic attachment and cloud ecosystem designed to upgrade conventional selectorized weight-stack gym machines without replacing existing frames, cables, or weight plates. It automates resistance changes during drop sets and reverse drop sets, tracks real-time Velocity-Based Training (VBT) metrics, and supports both shared **Gym Environment Mode** and offline-capable **Personal Use Mode**.

---

## 📁 Repository Structure

| File | Description |
| :--- | :--- |
| **`IronShift.ino`** | ESP32-C3 SuperMini firmware implementing 100 Hz `MPU6050` + `VL53L0X` ToF sensor fusion, safety-gated pin actuation (`DRV8833`), rep counting, real-time VBT calculations, and 1-second Firebase RTDB telemetry. |
| **`SmartGym_WebApp.html`** | Mobile-first progressive web app featuring 5 tabs (**Home**, **Split**, **AI Coach**, **Profile**, and **Demo**) with a 1-second Realtime Update panel and VBT analytics dashboard. |
| **`Prototype_1.f3z`** | **Prototype 1 (Fusion 360):** Initial servo-driven rack-and-pulley selector concept. |
| **`Prototype_2.3mf`** | **Prototype 2 (3MF):** Lightweight N20 motor string-pulling selector assembly. |
| **`Prototype_3.3mf`** | **Prototype 3 (3MF):** Belt-and-pulley selector mechanism designed to reduce internal friction. |
| **`Prototype_4.3mf`** | **Prototype 4 (3MF — Final):** Compact integrated **N20 rack-and-pinion** selector with a fixed upper load-bearing pin, magnetic coupling, and motorized lower selector pins. |
| **`SmartGym report (2).pdf`** | Complete 18-page technical project report covering mechanical evolution, electronics, VBT mathematics, calibration, social impact, government alignment, and market research. |

---

## ⚙️ How It Works (Sense → Think → Act)

### 1. Multi-Sensor Fusion (`VL53L0X` ToF + `MPU6050` IMU + Optical IR)
* **False-Rep Rejection:** Combines downward-facing Time-of-Flight height tracking (`VL53L0X`) with 6-axis inertial motion (`MPU6050`) so nearby dumbbell drops or frame vibrations never trigger false repetitions.
* **Unloaded Plate-Settlement Interlock:** Before moving any selector pin, the controller verifies that the stack has returned below `< 3.0 cm` **and** that dynamic acceleration (`||A| - 1g| <= 0.04g`) and angular velocity (`<= 8 deg/s`) have settled continuously for `350 ms`.
* **Pin Travel Verification:** A reflective IR sensor monitors the `0-1-0-1` rotation pattern of the pinion gear (~3 full rotations per complete linear pin stroke).

### 2. Built-In Velocity-Based Training (VBT)
Computes concentric **Mean Velocity**, **Peak Velocity**, **Eccentric Velocity**, **Velocity Loss (%)**, **Range of Motion (ROM)**, **Rep Duration**, **Estimated Power (W)**, **Time Under Tension (TUT)**, and **Fatigue Indicator** directly on the ESP32-C3 and pushes set summaries to Firebase `/workouts`.

### 3. Dual Operating Modes
* **Gym Environment Mode:** Gym admins register machines with unique NFC/QR codes and approve member signups. Members scan a machine's NFC/QR tag to lock it (**Free → Occupied**, no queue) and auto-load their split weights. If a member rests for more than **5 minutes**, their completed sets are saved and the machine automatically unpairs when the next member scans it.
* **Personal Use Mode:** Links a selector device exclusively to one lifter and caches their weekly split locally for internet-free workouts using the onboard configuration buttons.

---

## 🔌 Hardware Bill of Materials (BOM)

* **Microcontroller:** ESP32-C3 SuperMini (`SDA = GPIO 6`, `SCL = GPIO 7`)
* **Distance Sensor:** VL53L0X V2 Time-of-Flight Laser Sensor (`0x29`)
* **Motion Sensor:** MPU6050 6-Axis Accelerometer & Gyroscope (`0x68`)
* **Pin Position Sensor:** Short-range Reflective Optical IR Sensor
* **Motor Driver & Actuator:** DRV8833 Dual H-Bridge (`IN1 = GPIO 4`, `IN2 = GPIO 5`) + N20 Geared DC Motor
* **Power & UI:** 3.7 V 500 mAh LiPo Battery, Active Buzzer, and 4 Tactile Configuration Buttons

---

## 🚀 Quick Start

### 1. Flash ESP32-C3 Firmware
1. Open **`IronShift.ino`** in Arduino IDE (with ESP32 board support and Pololu `VL53L0X` library installed).
2. Update `WIFI_SSID`, `WIFI_PASSWORD`, and `FIREBASE_URL` at the top of the sketch.
3. Select **ESP32C3 Dev Module** (enable *USB CDC On Boot*) and upload.

### 2. Launch the Web App
* Open **`SmartGym_WebApp.html`** directly in any mobile or desktop browser—or enable **GitHub Pages** in repository settings (rename `SmartGym_WebApp.html` to `index.html` for an instant live URL).
* Navigate to the **Demo** tab to view the **1-second Realtime Update** telemetry (`No. of Reps`, `Task Queue`, `Status of Pin`) and live **VBT Processing Output**.

---

## 🌍 Social Impact & Alignment
* **Accessibility:** Enables differently-abled lifters and wheelchair users to adjust weight stacks independently without leaving their seat or needing a spotter.
* **Injury Prevention:** Sensor-fused unload verification and automated fatigue drop-sets prevent pinched fingers, dropped plates, and overexertion injuries.
* **Affordable Retrofit:** Upgrades existing community, college, and government sports-academy machines (aligned with **Fit India**, **Khelo India**, and **SAI** VBT initiatives) at a fraction of OEM smart-machine costs.
