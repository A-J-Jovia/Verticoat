# 🎨 Verticoat: Autonomous Robot for Interior Wall Painting Using Boustrophedon Coverage Path Planning

> **Low-cost, lightweight (`1.72 kg`) autonomous interior wall-painting robot powered by an ESP32 deterministic Finite State Machine (FSM), limit-switch-synchronized MOSFET PWM spraying, and a zero-app Wi-Fi Web Dashboard.**

---

## 📖 Project Overview

Manual interior wall painting exposes workers to toxic Volatile Organic Compounds (VOCs) and fine paint mist, requires hazardous ladders or scaffolding, and often produces inconsistent finishes with drips, lap marks, and thin patches. Existing industrial painting robots are bulky, heavy, and cost tens of thousands of dollars—making them impractical for ordinary residential and commercial rooms.

**Verticoat** solves these challenges through a **three-axis decoupled architecture** built from off-the-shelf components (total prototype hardware cost: **₹9,213**):

1. **Horizontal Floor Rover (X-Axis):** A 4-wheel differential-drive mobile base powered by dual 12V metal-geared DC motors that advances laterally along the wall (`5 cm` discrete steps at `0.10 m/s`) between vertical passes.
2. **Vertical Guided Rail Carriage (Y-Axis):** A rigid `1 m` `2020` V-Slot aluminium extrusion with a 4-wheel sliding carriage driven by a 12V DC motor and GT2 timing belt (`0.14 m/s` sweep speed), avoiding failure-prone wall-suction mechanisms on porous plaster/concrete.
3. **Depth / Standoff Nozzle Axis (Z-Axis):** A fixed-standoff (`12–15 cm`) fine-mist brass spray nozzle mounted on the carriage, fed via flexible tubing from a base-mounted ~500 mL paint reservoir and a 12V self-priming diaphragm pump.

---

## ✨ Key Features

- **🔄 Boustrophedon (Raster Scan) Coverage Path Planning:** Covers flat interior walls in straight, constant-speed vertical zigzags with a `12 cm` spray fan and `5 cm` horizontal step—achieving a **58.33% overlap (`7 cm`)** and **98.4% surface coverage** without corner paint pooling.
- **🧠 Deterministic ESP32 Finite State Machine (FSM):** Executes a predictable four-state control loop (`IDLE` → `VERTICAL_MOVE` → `CHASSIS_SHIFT` → `SAFETY_STOP`) with **100% FSM transition accuracy** and `18.2 ms` average response time.
- **💧 Limit-Switch-Synchronized MOSFET PWM Pump Control:** Mechanical roller limit switches (`GPIO 34` & `GPIO 35`) detect top and bottom rail boundaries (`99.84%` repeatability) and immediately cut the IRF520 MOSFET PWM pump (`65%` optimal duty cycle, `165/255`) during turnarounds and lateral shifts, reducing drips by **> 85%**.
- **📱 Zero-App Soft-AP Wi-Fi Web Dashboard (`192.168.4.1`):** The ESP32 hosts its own Wi-Fi access point (`VertiCoat_Control`) and embedded HTML5/CSS/JS interface—no mobile app, internet connection, or external router required.
- **🛑 Dual-Layer Emergency STOP:** Instant software halt via the Web UI (`< 20 ms` shutdown of all PWM/digital pins) paired with a physical master rocker power switch on the `12V` battery bus.

---

## 🏗️ System Architecture

### Control & Actuation Pipeline

```mermaid
flowchart LR
    UI["Wi-Fi Web UI (192.168.4.1)"] -->|"HTTP /start /stop /set /manual /override"| FSM["ESP32 Deterministic FSM (240 MHz)"]
    LS["Top & Bottom Limit Switches (GPIO 34, 35)"] -->|"Active-LOW Boundary Feedback"| FSM
    FSM -->|"PWM & DIR (GPIO 2, 4, 16-19)"| D1["L298N Driver #1 (Rover Base)"]
    FSM -->|"PWM & DIR (GPIO 25-27)"| D2["L298N Driver #2 (Vertical Rail)"]
    FSM -->|"PWM Gate Signal (GPIO 33)"| MOSFET["IRF520 MOSFET (65% Duty)"]
    D1 --> ROVER["4WD Rover Motors (5 cm Lateral Step)"]
    D2 --> RAIL["GT2 Belt + V-Slot Carriage (0.14 m/s)"]
    MOSFET --> PUMP["12V Diaphragm Pump + Mist Nozzle"]
```

### Boustrophedon Raster Scan Path

```text
  Top Limit (GPIO 34 = LOW) ──► Pump OFF, Shift 5 cm (0.5 s)
     ┌───►──┐       ┌───►──┐       ┌───►──┐
     │      │       │      │       │      │
  UP │      ▼ DOWN  │      ▼       │      ▼
 (ON)│     (ON)     │     (ON)     │     (ON)
     │      │       │      │       │      │
     │      └───►───┘      └───►───┘      └───► ...
  Bottom Limit (GPIO 35 = LOW) ──► Pump OFF, Shift 5 cm (0.5 s)

  Spray Fan Width (W_fan) = 12 cm | Lateral Step (d_step) = 5 cm | Overlap = 58.33%
```

---

## 🛠️ Tech Stack

| Layer | Technologies |
| :--- | :--- |
| **Embedded Firmware** | Embedded C++ (Arduino IDE / PlatformIO), ESP32 Arduino Core (`WiFi.h`, `WebServer.h`) |
| **Web Interface** | Embedded HTML5, CSS3, Vanilla JavaScript (stored in Flash via `PROGMEM`) |
| **Robotics & Simulation** | ROS 2 Humble Hawksbill, Gazebo, Webots, URDF, micro-ROS *(simulation package uploaded separately)* |
| **Hardware & Power** | ESP32 DevKit, Dual L298N H-Bridge Drivers, IRF520 MOSFET, LM2596 Buck Converter (`12V → 5V`), `12V` Li-Ion Battery |

---

## 📊 Experimental Performance Summary

Tested on a `2.0 m × 2.5 m` (`5.0 m²`) flat interior wall (`40` sweeps across width):

| Metric | Measured Result |
| :--- | :--- |
| **Total Surface Coverage** | `98.4%` |
| **Coating Time (`5.0 m²`)** | `6.2 minutes` (~40% faster than manual roller) |
| **Paint Drip Reduction** | `> 85%` (with 65% pump PWM & turnaround pause) |
| **Dry Film Thickness (DFT) Variation** | `±10%` |
| **Limit Switch Repeatability** | `99.84%` (`1.6 mm` mean error, `4.2 ms` response) |
| **Total Prototype Weight** | `1.72 kg` |
| **Battery Runtime** | `≥ 45 minutes` per charge (`12V` pack) |
| **Prototype Hardware Cost** | `₹9,213.00` (see [`hardware/bom.csv`](hardware/bom.csv)) |

---

## 📂 Project Structure & Hardware Pinout

```text
Verticoat/
├── firmware/
│   └── verticoat_esp32.ino        # Complete ESP32 C++ FSM firmware & Soft-AP Web Dashboard
├── hardware/
│   ├── pinout_table.md            # Detailed GPIO mapping & power distribution diagram
│   └── bom.csv                    # Itemized Bill of Materials (₹9,213 total)
├── assets/
│   └── .gitkeep                   # Prototype photos, Gazebo screenshots, and demo GIFs
├── .gitignore                     # C++/Arduino, ROS 2, Python, and OS ignore rules
└── README.md                      # Project documentation
```

> **Note:** The `simulation/` directory containing the ROS 2 Humble URDF, launch files, and Gazebo/Webots world models is maintained separately and will be uploaded directly to this repository.

### Quick Hardware Pinout Reference

Full wiring notes and power rail specifications are in [`hardware/pinout_table.md`](hardware/pinout_table.md).

| Subsystem | Module / Signal | ESP32 GPIO | Mode |
| :--- | :--- | :---: | :--- |
| **Rover Base** | L298N #1 `ENA` / `ENB` (Left / Right PWM) | `4`, `2` | PWM Output |
| **Rover Base** | L298N #1 `IN1`–`IN4` (Left / Right Direction) | `16`, `17`, `18`, `19` | Digital Output |
| **Vertical Rail** | L298N #2 `ENA` (Carriage PWM Speed) | `27` | PWM Output |
| **Vertical Rail** | L298N #2 `IN1`, `IN2` (Up / Down Direction) | `25`, `26` | Digital Output |
| **Paint Pump** | IRF520 MOSFET `SIG` (Pump PWM Flow) | `33` | PWM Output |
| **Boundary Sensors** | Top / Bottom Roller Limit Switches | `34`, `35` | Input (Active-LOW, external pull-up) |

---

## 🚀 Getting Started

### 1. Flashing the ESP32 Firmware (`firmware/verticoat_esp32.ino`)

#### Option A: Arduino IDE
1. Install **Arduino IDE 2.x** and add the **ESP32 Board Package** (Espressif Systems, core `2.0.14+` or `3.x`) via *Boards Manager*.
2. Open [`firmware/verticoat_esp32.ino`](firmware/verticoat_esp32.ino).
3. Select **Board:** `ESP32 Dev Module` and choose the appropriate COM port.
4. Click **Upload** to flash the firmware onto the ESP32.

#### Option B: PlatformIO
1. Create or open an ESP32 Arduino project targeting `esp32dev` (`framework = arduino`).
2. Copy [`firmware/verticoat_esp32.ino`](firmware/verticoat_esp32.ino) as `src/main.cpp` and run:
   ```bash
   pio run --target upload
   ```

### 2. Operating the Robot via Wi-Fi Dashboard
1. Power on the `12V` battery pack using the master rocker switch.
2. On your phone, tablet, or laptop, connect to the Wi-Fi network:
   - **SSID:** `VertiCoat_Control`
   - **Password:** `verticoat123`
3. Open any browser and navigate to **`http://192.168.4.1`**.
4. Tune **Base Drive**, **Vertical Lift**, **Spray Pump (`165` = 65%)**, and **Shift Time (`0.5 s`)**, then press **START AUTONOMOUS ROUTINE** (or **HALT ALL MOTORS** at any time for an immediate stop).

### 3. ROS 2 Humble & Gazebo Simulation *(Upcoming)*
Once the `simulation/` package is added to the workspace, build and launch the virtual `2.5 m × 3.0 m` interior wall test environment on **Ubuntu 22.04 + ROS 2 Humble**:
```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch verticoat_sim display.launch.py
```

---

## 👥 Team & Affiliation

Developed by **BroadBeat Labs** at the **Department of Computer Science and Engineering (Artificial Intelligence & Machine Learning)**, **Sri Eshwar College of Engineering** (Autonomous), Coimbatore, Tamil Nadu.

| Team Member | Register Number |
| :--- | :--- |
| **Fazmina S** | `722824148025` |
| **Jovia A J** | `722824148040` |
| **Kamalashrinithi P** | `722824148041` |
| **Karthik Balaji S V** | `722824148045` |
| **Mathivathani M** | `722824148059` |

- **Project Guide / Mentor:** **Mr. R. Vikkram**, M.Tech., (Ph.D)., Assistant Professor, Department of CSE (AI&ML)
- **Technology Readiness Level:** TRL 4 (Validated in Laboratory Environment)
- **SDG Alignment:** SDG 9 (Industry, Innovation & Infrastructure) & SDG 3 (Good Health & Well-being)
- **Research Submission:** *9th International Conference on Recent Trends in Advanced Computing (ICRTAC'26)* — Paper ID `872`
