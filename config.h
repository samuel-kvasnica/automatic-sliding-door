#pragma once
#include <Arduino.h>

// DM542 outputs (via 3x BC547 common-anode stage, PUL+/DIR+/ENA+ tied to +5V)
constexpr uint8_t PIN_STEP = 25;
constexpr uint8_t PIN_DIR  = 26;
constexpr uint8_t PIN_ENA  = 27;
constexpr bool ENA_LOW_ENABLES_MOTOR = true; // LOW = Q3 off = optocoupler dark = motor enabled

// NC fail-safe endstops wired to GND (open circuit / wire break -> HIGH)
constexpr uint8_t PIN_ENDSTOP_CLOSED      = 18;
constexpr uint8_t PIN_ENDSTOP_OPEN        = 19;
constexpr uint8_t ENDSTOP_TRIGGERED_LEVEL = HIGH;

// Dual-height central Hall reader (A3144, open-collector with 10k pull-up to 3.3V)
constexpr uint8_t PIN_HALL_CLOSED = 32; // Z1 = 6 cm from rail top
constexpr uint8_t PIN_HALL_OPEN   = 33; // Z2 = 9 cm from rail top

// Hand-wave IR obstacle sensor (FC-51 / HW-201 powered from 3.3V)
constexpr uint8_t PIN_WAVE_SENSOR   = 23;
constexpr uint8_t WAVE_ACTIVE_LEVEL = LOW;

// Optional doorway safety break-beam (NC -> GND)
constexpr bool    USE_SAFETY_BEAM             = false;
constexpr uint8_t PIN_SAFETY_BEAM             = 21;
constexpr uint8_t SAFETY_BEAM_TRIGGERED_LEVEL = HIGH;

constexpr uint8_t PIN_BUTTON     = 22; // NO -> GND (2 s hold resets FAULT)
constexpr uint8_t PIN_STATUS_LED = 2;

// Mechanics: NEMA 23 (200 steps/rev), DM542 1/8 microstep, GT2 20T pulley -> 40 steps/mm
constexpr float MOTOR_STEPS_PER_REV = 200.0f;
constexpr float MICROSTEPS          = 8.0f;
constexpr float PULLEY_TEETH        = 20.0f;
constexpr float BELT_PITCH_MM       = 2.0f;
constexpr float STEPS_PER_MM        = (MOTOR_STEPS_PER_REV * MICROSTEPS) / (PULLEY_TEETH * BELT_PITCH_MM);

constexpr float   DOOR_STROKE_MM    = 700.0f; // TODO: adjust to measured travel (e.g. 670.0f)
constexpr int32_t DOOR_STROKE_STEPS = static_cast<int32_t>(DOOR_STROKE_MM * STEPS_PER_MM + 0.5f);
constexpr bool    INVERT_MOTOR_DIR  = false;

// Hall trigger positions from closed endstop (TODO: measure after installation)
constexpr float   POS_HALL_CLOSED_MM     = 200.0f;
constexpr float   POS_HALL_OPEN_MM       = 500.0f;
constexpr int64_t HALL_DEBOUNCE_US       = 50000LL;
constexpr float   HALL_MAX_CORRECTION_MM = 60.0f;
constexpr float   CREEP_EXTRA_MM         = 30.0f;

// Drive profiles
#define PROFILE_TEST 1  // Slow commissioning (~5.5 s)
#define PROFILE_36V  2  // 36V PSU / ELG-150-36A (~2.0 s)
#define PROFILE_48V  3  // 48V PSU trimmed to ~45V (~1.8 s)

#define DRIVE_PROFILE PROFILE_TEST

#if DRIVE_PROFILE == PROFILE_TEST
  constexpr float MAX_SPEED_MM_S = 150.0f;
  constexpr float ACCEL_MM_S2    = 200.0f;
#elif DRIVE_PROFILE == PROFILE_36V
  constexpr float MAX_SPEED_MM_S = 525.0f;
  constexpr float ACCEL_MM_S2    = 790.0f;
#elif DRIVE_PROFILE == PROFILE_48V
  constexpr float MAX_SPEED_MM_S = 583.0f;
  constexpr float ACCEL_MM_S2    = 970.0f;
#else
  #error "Invalid DRIVE_PROFILE"
#endif

constexpr float HOMING_SPEED_MM_S  = 0.5f * MAX_SPEED_MM_S;
constexpr float HOMING_ACCEL_MM_S2 = 120.0f; // Gentle ramp in blind zones near endstops
constexpr float CREEP_SPEED_MM_S   = 35.0f;

// Timing (ms)
constexpr bool          AUTO_CLOSE_ENABLED    = false;
constexpr unsigned long OPEN_HOLD_TIME_MS     = 10000UL;
constexpr unsigned long WAVE_DEBOUNCE_MS      = 40UL;
constexpr unsigned long WAVE_COOLDOWN_MS      = 800UL;
constexpr unsigned long AUTO_DISABLE_MOTOR_MS = 1500UL;
constexpr unsigned long MOVE_TIMEOUT_MS       = 15000UL;
constexpr unsigned long ENDSTOP_DEBOUNCE_MS   = 15UL;
constexpr unsigned long BUTTON_DEBOUNCE_MS    = 50UL;
constexpr unsigned long FAULT_RESET_HOLD_MS   = 2000UL;

enum DoorState {
  STATE_HOMING,
  STATE_CLOSED,
  STATE_OPENING,
  STATE_OPEN,
  STATE_CLOSING,
  STATE_FAULT
};

