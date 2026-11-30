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
# Bill of Materials (BOM) – Automatic Sliding Door

| # | Category | Component | Specification / Included Items | Qty | Est. Total (€) | Notes |
| :-: | :--- | :--- | :--- | :-: | :-: | :--- |
| 1 | Power | **Mean Well ELG-150-36A PSU** | 36 V DC / 4.17 A (150 W, IP65, fanless) | 1 pcs | 38.00 | Motor power rail (DM542) |
| 2 | Actuation | **NEMA 23 Stepper Motor** | HLTNC 57HS56-3004 (1.26 Nm, 3.0 A, Ø8 mm D-shaft) | 1 pcs | 22.00 | Main door drive |
| 3 | Electronics | **DM542 Stepper Driver** | 20–50 V DC, max 4.2 A, 1/8 microstepping | 1 pcs | 18.00 | DIP: ~3.0 A, half-current ON |
| 4 | Mechanics | **GT2 6 mm Belt Drive Kit** | 3 m open belt, 20T Ø8 mm pulley, 20T Ø5 mm idler, 40×9 mm clamp | 1 set | 16.50 | Linear transmission |
| 5 | Electronics | **ESP32-WROOM-32 DevKitC** | 38-pin DevBoard, 3.3 V GPIO logic | 1 pcs | 5.00 | Main controller |
| 6 | Power | **5 V / 2 A USB Power Adapter** | Standard phone charger | 1 pcs | 5.00 | Isolated logic supply |
| 7 | 3D Printing | **3D Printed Brackets (4 STL parts)** | PETG (~158 g): Nema-23, Idler, Door-spacer, Hall-holder | 1 set | 4.00 | 0 supports, 40–50% infill |
| 8 | Sensors | **NC Limit Switches (Endstops)** | Microswitches with lever/roller (Normally Closed) | 2 pcs | 2.00 | Fail-safe 0 mm & open stop |
| 9 | Sensors | **Hall Position Tracking Kit** | 2× A3144 TO-92 sensors + 2× Ø8×3 mm neodymium magnets | 1 set | 1.80 | Dual-height reader (6 & 9 cm) |
| 10 | Sensors | **IR Hand-Wave Sensor** | FC-51 / HW-201 obstacle module (3.3 V, active LOW) | 1 pcs | 1.50 | Contactless open/close |
| 11 | Electronics | **Discrete Driver & Protection Kit** | 3× BC547, 3× 1 kΩ, 2× 10 kΩ, 2× 10 nF, 2200 µF/50 V, T5A fuse, button | 1 set | 3.00 | Common-anode stage & braking spikes |
| 12 | Wiring | **Wires & Connectors** | 1.5 mm² power, 0.5 mm² motor, 0.25 mm² signal, WAGO, heatshrink | 1 set | 5.00 | Twisted pairs for motor |
| 13 | Hardware | **Fasteners Assortment** | M4/M5/M6 bolts, nuts, Nyloc, washers, Ø4.5×30 mm wood screws | 1 set | 2.50 | Bracket & motor mounting |


**Power & Driver Settings:**
- **PSU:** `Mean Well ELG-150-36A` (`36 V / 4.17 A`) -> `5 A` fuse -> `DM542 (+Vdc / GND)` with a `2200 µF / 50 V` capacitor across the driver power terminals.
- **DM542 DIP switches:** `~3.0 A` peak current, `1/8` microstepping (`40 steps/mm` with GT2 20T pulley).

## Mechanical Design (3D Printed Parts)

All four brackets are designed parametrically in Python (`build123d`) to print in **PETG** (`5–6` perimeters, `40–50%` infill, **0 supports**):

## Firmware
For **Arduino IDE**

- Library: `gin66/FastAccelStepper`
- Edit mechanical/speed parameters in `config.h`:
  - Keep `#define DRIVE_PROFILE PROFILE_TEST` for initial bench testing, then switch to `PROFILE_36V`.
  - Measure and update `DOOR_STROKE_MM`, `POS_HALL_CLOSED_MM`, and `POS_HALL_OPEN_MM` after mounting.
  - If the door homes away from the closed endstop, flip `INVERT_MOTOR_DIR` to `true`.
