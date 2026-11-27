# VertiCoat Hardware Pinout & Power Wiring Reference

All GPIO assignments and power connections below are derived directly from the official project report (`Table 7`, `Figure 9`, `Figure 17`, and `Annexure VII`).

## 1. ESP32 GPIO Pin Mapping

| Subsystem | Module / Function | Signal Name | ESP32 GPIO | Direction / Type | Notes |
| :--- | :--- | :--- | :---: | :--- | :--- |
| **Rover Base** | L298N Driver #1 (`ENA`) | `ENA_BASE` | `GPIO 4` | Output (PWM) | Left rover wheels speed (default `180/255`, ~0.10 m/s) |
| **Rover Base** | L298N Driver #1 (`IN1`) | `IN1_BASE` | `GPIO 16` | Output (Digital) | Left wheels forward |
| **Rover Base** | L298N Driver #1 (`IN2`) | `IN2_BASE` | `GPIO 17` | Output (Digital) | Left wheels reverse |
| **Rover Base** | L298N Driver #1 (`IN3`) | `IN3_BASE` | `GPIO 18` | Output (Digital) | Right wheels forward |
| **Rover Base** | L298N Driver #1 (`IN4`) | `IN4_BASE` | `GPIO 19` | Output (Digital) | Right wheels reverse |
| **Rover Base** | L298N Driver #1 (`ENB`) | `ENB_BASE` | `GPIO 2` | Output (PWM) | Right rover wheels speed (default `180/255`, ~0.10 m/s) |
| **Vertical Rail** | L298N Driver #2 (`ENA`) | `ENA_RAIL` | `GPIO 27` | Output (PWM) | Vertical carriage speed (default `200/255`, ~0.14 m/s) |
| **Vertical Rail** | L298N Driver #2 (`IN1`) | `IN1_RAIL` | `GPIO 25` | Output (Digital) | Vertical carriage UP |
| **Vertical Rail** | L298N Driver #2 (`IN2`) | `IN2_RAIL` | `GPIO 26` | Output (Digital) | Vertical carriage DOWN |
| **Spray System** | IRF520 MOSFET (`SIG`) | `PUMP_PWM_PIN` | `GPIO 33` | Output (PWM) | 12V diaphragm pump flow control (default `165/255` = 65% duty) |
| **Boundary Sensing** | Top Mechanical Limit Switch | `LIMIT_TOP_PIN` | `GPIO 34` | Input (Digital) | Active-LOW; **requires external pull-up resistor** (input-only pin) |
| **Boundary Sensing** | Bottom Mechanical Limit Switch | `LIMIT_BOT_PIN` | `GPIO 35` | Input (Digital) | Active-LOW; **requires external pull-up resistor** (input-only pin) |

> **Important Hardware Note:** On the ESP32, `GPIO 34` and `GPIO 35` are input-only GPIOs without internal pull-up or pull-down resistors (`INPUT_PULLUP` has no effect). Wire external `10 kΩ` pull-up resistors to `3.3V` (with switch contact pulling the pin to `GND` when depressed).

---

## 2. Power Distribution Architecture

```text
[12V Li-Ion Battery Pack]
        │
     (XT60 Plug)
        │
  [Master Rocker Switch] ──► [12V Main Power Bus]
                                  │
          ┌───────────────────────┼───────────────────────┬───────────────────────┐
          ▼                       ▼                       ▼                       ▼
   [LM2596 Buck]          [L298N Driver #1]       [L298N Driver #2]       [IRF520 MOSFET]
   (12V ──► 5V)           (Rover Base 12V)       (Vertical Rail 12V)     (Pump Switch 12V)
          │                       │                       │                       │
          ▼                       ▼                       ▼                       ▼
   [ESP32 5V/VIN]        [Left & Right 12V       [12V Vertical DC         [12V Diaphragm
   (Logic & Wi-Fi)        Geared Motors]          Motor + GT2 Belt]       Pump + Nozzle]
```

### Common Grounding
All subsystems—including the 12V battery negative terminal, LM2596 buck converter `GND`, ESP32 `GND`, both L298N `GND` pins, the IRF520 MOSFET `GND`, and both limit switch return lines—**must share a common ground (GND)** reference.
