# Automatic Sliding Door

The goal of this project is to transform my manual heavy sliding door (~60 kg) into a motorized, automated system.

## How It Works

When the IR obstacle sensor detects a hand wave, an **ESP32-WROOM-32** drives a **NEMA 23** stepper motor through a **DM542** driver and a **GT2 6 mm** belt transmission to open or close the door smoothly.

To handle the door's inertia safely and avoid hard collisions, I designed a simple location tracking mechanism:
- Two magnets are mounted on the door (±15 cm from center) at two different heights (`6 cm` and `9 cm` below the top of the aluminum rail).
- A stationary 3D-printed Hall-effect reader (`designed for 2× A3144`) sits in the center of the track and detects each magnet independently without cross-triggering.
- On power-up, the door runs a half-speed homing routine until it hits a Hall sensor (position sync) and next the closed limit switch.
- During normal operation, the Hall sensors verify position mid-travel and correct minor drift on the fly, while **2× NC (Normally Closed)** endstops provide fail-safe hard stops at both ends of the rail.

## Hardware & Wiring

Full parts list: [BOM_EN.xlsx](BOM_EN.xlsx)  
Wiring diagram: [wiring-schematic.svg](wiring-schematic.svg)

| ESP32 Pin | Function | Notes |
| :--- | :--- | :--- |
| `GPIO 25` | `STEP` (`PUL-`) | Via `BC547` + `1 kΩ` base resistor |
| `GPIO 26` | `DIR` (`DIR-`) | Via `BC547` + `1 kΩ` base resistor |
| `GPIO 27` | `ENA` (`ENA-`) | Via `BC547` + `1 kΩ` (`LOW` = motor enabled) |
| `GPIO 32` | `HALL_1` (`Z1 = 6 cm`) | `A3144` + `10 kΩ` pull-up to `3V3` |
| `GPIO 33` | `HALL_2` (`Z2 = 9 cm`) | `A3144` + `10 kΩ` pull-up to `3V3` |
| `GPIO 23` | IR Wave Sensor (`FC-51`) | Powered from `3V3`, active `LOW` |
| `GPIO 18` | `ENDSTOP_CLOSED` | `NC` switch to `GND` (fail-safe) |
| `GPIO 19` | `ENDSTOP_OPEN` | `NC` switch to `GND` (fail-safe) |
| `GPIO 22` | Manual Button | `NO` switch to `GND` (2 s hold = fault reset) |
| `GPIO 21` | Safety Break-Beam *(opt.)* | `NC` to `GND` (`USE_SAFETY_BEAM = false` by default) |

**Power & Driver Settings:**
- **Motor PSU:** `Mean Well ELG-150-36A` (`36 V / 4.17 A`) -> `5 A` fuse -> `DM542 (+Vdc / GND)` with a `2200 µF / 50 V` buffer capacitor across the driver power terminals.
- **DM542 DIP switches:** `~3.0 A` peak current, `1/8` microstepping (`1600 steps/rev` -> `40 steps/mm` with GT2 20T pulley), Half-Current `ON` (`SW4 = OFF`).

## Mechanical Design (3D Printed Parts)

All four brackets are designed parametrically in Python (`build123d`) to print in **PETG** (`5–6` perimeters, `40–50%` infill, **0 supports**):

1. `Nema-23 holder.stl` — Left-end NEMA 23 motor mount clamped to the aluminum rail.
2. `Idler-holder.stl` — Right-end snap-on T-rail bracket with `3 mm` end-stop face, `12 mm` GT2 20T idler fork, belt tensioning slot, and full clearance underneath for the door slider.
3. `Door-spacer.stl` — Flat spacer aligning the `40 × 9 mm` aluminum GT2 belt clamp with the belt plane.
4. `Hall-holder.stl` — Slim S-curve T-groove clip holding `2× A3144` Hall sensors at `6.0 cm` and `9.0 cm` below the rail top.

![Assembly Overview](vizualizacia_kompletna.png)

## Firmware

Available in both **PlatformIO** (`firmware-github/`) and **Arduino IDE** (`firmware-arduino/AutomaticSlidingDoor/`):

- Library: `gin66/FastAccelStepper`
- Edit mechanical/speed parameters in `config.h`:
  - Keep `#define DRIVE_PROFILE PROFILE_TEST` for initial bench testing, then switch to `PROFILE_36V`.
  - Measure and update `DOOR_STROKE_MM`, `POS_HALL_CLOSED_MM`, and `POS_HALL_OPEN_MM` after mounting.
  - If the door homes away from the closed endstop, flip `INVERT_MOTOR_DIR` to `true`.
