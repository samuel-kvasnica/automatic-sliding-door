#include <Arduino.h>
#include <FastAccelStepper.h>
#include <esp_timer.h>
#include <math.h>
#include "config.h"

FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper* stepper = nullptr;

DoorState currentState = STATE_HOMING;
bool positionKnown     = false;
int32_t posOffsetSteps = 0; // Applied instead of setCurrentPosition() while stepper is running
bool homingHallSynced  = false;
bool cycleHallSynced   = false;
bool creepStage        = false;
bool motorEnabled      = false;

unsigned long stateEnteredMs   = 0;
unsigned long openTimerStartMs = 0;
unsigned long idleSinceMs      = 0;

volatile bool hallClosedFlag      = false;
volatile bool hallOpenFlag        = false;
volatile int64_t lastHallClosedUs = 0;
volatile int64_t lastHallOpenUs   = 0;

void IRAM_ATTR onHallClosedISR() {
  int64_t nowUs = esp_timer_get_time();
  if ((nowUs - lastHallClosedUs) > HALL_DEBOUNCE_US) {
    lastHallClosedUs = nowUs;
    hallClosedFlag = true;
  }
}

void IRAM_ATTR onHallOpenISR() {
  int64_t nowUs = esp_timer_get_time();
  if ((nowUs - lastHallOpenUs) > HALL_DEBOUNCE_US) {
    lastHallOpenUs = nowUs;
    hallOpenFlag = true;
  }
}

struct DebouncedPin {
  uint8_t pin;
  uint8_t activeLevel;
  unsigned long debounceMs;
  bool stableActive;
  bool lastRawActive;
  unsigned long lastChangeMs;

  void init(uint8_t pinNum, uint8_t actLvl, unsigned long debMs) {
    pin = pinNum;
    activeLevel = actLvl;
    debounceMs = debMs;
    bool raw = (digitalRead(pin) == activeLevel);
    stableActive = raw;
    lastRawActive = raw;
    lastChangeMs = millis();
  }

  void update() {
    bool raw = (digitalRead(pin) == activeLevel);
    unsigned long now = millis();
    if (raw != lastRawActive) {
      lastRawActive = raw;
      lastChangeMs = now;
    } else if ((now - lastChangeMs) >= debounceMs) {
      stableActive = raw;
    }
  }
};

DebouncedPin endstopClosedPin;
DebouncedPin endstopOpenPin;
DebouncedPin waveSensorPin;
DebouncedPin buttonPin;

bool prevWaveActive              = false;
unsigned long lastWaveTriggerMs  = 0;
bool prevButtonStable            = false;
unsigned long buttonPressedSinceMs = 0;
bool buttonHoldHandled           = false;

static int32_t mmToSteps(float mm) {
  return static_cast<int32_t>(lroundf(mm * STEPS_PER_MM));
}

static float stepsToMm(int32_t steps) {
  return static_cast<float>(steps) / STEPS_PER_MM;
}

static int32_t getRealPositionSteps() {
  return stepper->getCurrentPosition() + posOffsetSteps;
}

static void moveToRealSteps(int32_t realTargetSteps) {
  stepper->moveTo(realTargetSteps - posOffsetSteps);
}

static bool isEndstopClosed() { return endstopClosedPin.stableActive; }
static bool isEndstopOpen()   { return endstopOpenPin.stableActive; }
static bool isHandPresent()   { return waveSensorPin.stableActive; }

static bool isSafetyBeamBlocked() {
  if (!USE_SAFETY_BEAM) return false;
  return (digitalRead(PIN_SAFETY_BEAM) == SAFETY_BEAM_TRIGGERED_LEVEL);
}

static const char* stateName(DoorState st) {
  switch (st) {
    case STATE_HOMING:  return "HOMING";
    case STATE_CLOSED:  return "CLOSED";
    case STATE_OPENING: return "OPENING";
    case STATE_OPEN:    return "OPEN";
    case STATE_CLOSING: return "CLOSING";
    case STATE_FAULT:   return "FAULT";
    default:            return "UNKNOWN";
  }
}

static void enableMotor() {
  if (!motorEnabled) {
    stepper->enableOutputs();
    motorEnabled = true;
  }
}

static void disableMotor() {
  if (motorEnabled) {
    stepper->disableOutputs();
    motorEnabled = false;
  }
}

static void setState(DoorState newState) {
  currentState = newState;
  stateEnteredMs = millis();
  Serial.printf("[STATE] %s (pos=%.1f mm, known=%d)\n",
                stateName(newState),
                stepsToMm(getRealPositionSteps()),
                positionKnown ? 1 : 0);
}

static void enterFault(const char* reason) {
  stepper->forceStop();
  disableMotor();
  positionKnown = false;
  setState(STATE_FAULT);
  Serial.printf("[FAULT] %s (hold button 2s to reset)\n", reason);
}

static void startHoming() {
  if (isEndstopClosed()) {
    stepper->forceStopAndNewPosition(0);
    posOffsetSteps = 0;
    positionKnown = true;
    idleSinceMs = millis();
    setState(STATE_CLOSED);
    return;
  }

  positionKnown = false;
  homingHallSynced = false;
  creepStage = false;
  enableMotor();

  stepper->setCurrentPosition(0);
  posOffsetSteps = 0;
  stepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM_S));
  stepper->setAcceleration(mmToSteps(HOMING_ACCEL_MM_S2));
  stepper->move(-mmToSteps(DOOR_STROKE_MM + 120.0f));
  setState(STATE_HOMING);
}

static void startOpening() {
  if (isEndstopOpen()) {
    stepper->forceStopAndNewPosition(DOOR_STROKE_STEPS);
    posOffsetSteps = 0;
    positionKnown = true;
    openTimerStartMs = millis();
    idleSinceMs = millis();
    setState(STATE_OPEN);
    return;
  }

  cycleHallSynced = false;
  creepStage = false;
  enableMotor();

  if (positionKnown) {
    stepper->setSpeedInHz(mmToSteps(MAX_SPEED_MM_S));
    stepper->setAcceleration(mmToSteps(ACCEL_MM_S2));
    moveToRealSteps(DOOR_STROKE_STEPS);
  } else {
    stepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM_S));
    stepper->setAcceleration(mmToSteps(HOMING_ACCEL_MM_S2));
    stepper->moveTo(stepper->getCurrentPosition() + mmToSteps(DOOR_STROKE_MM + 120.0f));
  }
  setState(STATE_OPENING);
}

static void startClosing() {
  if (isSafetyBeamBlocked()) {
    openTimerStartMs = millis();
    return;
  }

  if (isEndstopClosed()) {
    stepper->forceStopAndNewPosition(0);
    posOffsetSteps = 0;
    positionKnown = true;
    idleSinceMs = millis();
    setState(STATE_CLOSED);
    return;
  }

  cycleHallSynced = false;
  creepStage = false;
  enableMotor();

  if (positionKnown) {
    stepper->setSpeedInHz(mmToSteps(MAX_SPEED_MM_S));
    stepper->setAcceleration(mmToSteps(ACCEL_MM_S2));
    moveToRealSteps(0);
  } else {
    stepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM_S));
    stepper->setAcceleration(mmToSteps(HOMING_ACCEL_MM_S2));
    stepper->moveTo(stepper->getCurrentPosition() - mmToSteps(DOOR_STROKE_MM + 120.0f));
  }
  setState(STATE_CLOSING);
}

static void handleHallEvents() {
  noInterrupts();
  bool hallClosedEvt = hallClosedFlag;
  hallClosedFlag = false;
  bool hallOpenEvt = hallOpenFlag;
  hallOpenFlag = false;
  interrupts();

  if (hallClosedEvt) {
    int32_t cur = stepper->getCurrentPosition();
    int32_t expected = mmToSteps(POS_HALL_CLOSED_MM);

    if (currentState == STATE_HOMING && !homingHallSynced) {
      homingHallSynced = true;
      posOffsetSteps = expected - cur;
      positionKnown = true;
      moveToRealSteps(0);
      Serial.printf("[HALL1] homing synced at %.1f mm\n", POS_HALL_CLOSED_MM);
    } else if (currentState == STATE_OPENING && !positionKnown) {
      posOffsetSteps = expected - cur;
      positionKnown = true;
      moveToRealSteps(DOOR_STROKE_STEPS);
      Serial.printf("[HALL1] position synced at %.1f mm\n", POS_HALL_CLOSED_MM);
    } else if (currentState == STATE_CLOSING && !cycleHallSynced) {
      cycleHallSynced = true;
      if (!positionKnown) {
        posOffsetSteps = expected - cur;
        positionKnown = true;
        moveToRealSteps(0);
      } else {
        float errMm = stepsToMm((cur + posOffsetSteps) - expected);
        posOffsetSteps = expected - cur;
        if (fabsf(errMm) <= HALL_MAX_CORRECTION_MM) {
          moveToRealSteps(0);
          Serial.printf("[HALL1] drift %.1f mm corrected\n", errMm);
        } else {
          Serial.printf("[HALL1] excessive drift %.1f mm -> slowing down\n", errMm);
          stepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM_S));
          stepper->setAcceleration(mmToSteps(HOMING_ACCEL_MM_S2));
          moveToRealSteps(0);
        }
      }
    }
  }

  if (hallOpenEvt) {
    int32_t cur = stepper->getCurrentPosition();
    int32_t expected = mmToSteps(POS_HALL_OPEN_MM);

    if ((currentState == STATE_HOMING || currentState == STATE_CLOSING) && !positionKnown) {
      posOffsetSteps = expected - cur;
      positionKnown = true;
      moveToRealSteps(0);
      Serial.printf("[HALL2] position synced at %.1f mm\n", POS_HALL_OPEN_MM);
    } else if (currentState == STATE_OPENING && !cycleHallSynced) {
      cycleHallSynced = true;
      if (!positionKnown) {
        posOffsetSteps = expected - cur;
        positionKnown = true;
        moveToRealSteps(DOOR_STROKE_STEPS);
      } else {
        float errMm = stepsToMm((cur + posOffsetSteps) - expected);
        posOffsetSteps = expected - cur;
        if (fabsf(errMm) <= HALL_MAX_CORRECTION_MM) {
          moveToRealSteps(DOOR_STROKE_STEPS);
          Serial.printf("[HALL2] drift %.1f mm corrected\n", errMm);
        } else {
          Serial.printf("[HALL2] excessive drift %.1f mm -> slowing down\n", errMm);
          stepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM_S));
          stepper->setAcceleration(mmToSteps(HOMING_ACCEL_MM_S2));
          moveToRealSteps(DOOR_STROKE_STEPS);
        }
      }
    }
  }
}

static void handleWaveSensor() {
  bool activeNow = waveSensorPin.stableActive;
  bool risingEdge = (activeNow && !prevWaveActive);
  prevWaveActive = activeNow;
  if (!risingEdge) return;

  unsigned long now = millis();
  if ((now - lastWaveTriggerMs) < WAVE_COOLDOWN_MS) return;
  lastWaveTriggerMs = now;

  if (currentState == STATE_CLOSED) {
    startOpening();
  } else if (currentState == STATE_OPEN) {
    startClosing();
  } else if (currentState == STATE_CLOSING) {
    startOpening();
  } else if (currentState == STATE_OPENING && ((now - stateEnteredMs) >= WAVE_COOLDOWN_MS)) {
    startClosing();
  }
}

static void handleButton() {
  bool pressed = buttonPin.stableActive;

  if (pressed && !prevButtonStable) {
    buttonPressedSinceMs = millis();
    buttonHoldHandled = false;

    if (currentState == STATE_CLOSED || currentState == STATE_CLOSING) {
      startOpening();
    } else if (currentState == STATE_OPEN) {
      startClosing();
    }
  }

  if (pressed && !buttonHoldHandled && currentState == STATE_FAULT) {
    if ((millis() - buttonPressedSinceMs) >= FAULT_RESET_HOLD_MS) {
      buttonHoldHandled = true;
      if (isEndstopClosed() && isEndstopOpen()) {
        Serial.println("[FAULT] both endstops still triggered");
      } else {
        startHoming();
      }
    }
  }

  prevButtonStable = pressed;
}

static void updateStatusLed() {
  unsigned long now = millis();
  switch (currentState) {
    case STATE_CLOSED:
      digitalWrite(PIN_STATUS_LED, LOW);
      break;
    case STATE_OPEN:
      digitalWrite(PIN_STATUS_LED, HIGH);
      break;
    case STATE_HOMING:
    case STATE_OPENING:
    case STATE_CLOSING:
      digitalWrite(PIN_STATUS_LED, ((now / 400UL) % 2) == 0 ? HIGH : LOW);
      break;
    case STATE_FAULT:
      digitalWrite(PIN_STATUS_LED, ((now / 150UL) % 2) == 0 ? HIGH : LOW);
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  pinMode(PIN_ENDSTOP_CLOSED, INPUT_PULLUP);
  pinMode(PIN_ENDSTOP_OPEN,   INPUT_PULLUP);
  pinMode(PIN_HALL_CLOSED,    INPUT_PULLUP);
  pinMode(PIN_HALL_OPEN,      INPUT_PULLUP);
  pinMode(PIN_WAVE_SENSOR,    INPUT_PULLUP);
  pinMode(PIN_SAFETY_BEAM,    INPUT_PULLUP);
  pinMode(PIN_BUTTON,         INPUT_PULLUP);
  delay(5);

  endstopClosedPin.init(PIN_ENDSTOP_CLOSED, ENDSTOP_TRIGGERED_LEVEL, ENDSTOP_DEBOUNCE_MS);
  endstopOpenPin.init(PIN_ENDSTOP_OPEN,     ENDSTOP_TRIGGERED_LEVEL, ENDSTOP_DEBOUNCE_MS);
  waveSensorPin.init(PIN_WAVE_SENSOR,       WAVE_ACTIVE_LEVEL,       WAVE_DEBOUNCE_MS);
  buttonPin.init(PIN_BUTTON,                LOW,                     BUTTON_DEBOUNCE_MS);
  prevWaveActive = waveSensorPin.stableActive;

  attachInterrupt(digitalPinToInterrupt(PIN_HALL_CLOSED), onHallClosedISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL_OPEN),   onHallOpenISR,   FALLING);

  engine.init();
  stepper = engine.stepperConnectToPin(PIN_STEP);
  if (!stepper) {
    Serial.println("[FATAL] FastAccelStepper init failed");
    while (true) {
      digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
      delay(150);
    }
  }

  stepper->setDirectionPin(PIN_DIR, !INVERT_MOTOR_DIR, 10);
  stepper->setEnablePin(PIN_ENA, ENA_LOW_ENABLES_MOTOR);
  stepper->setAutoEnable(false);
  stepper->disableOutputs();
  motorEnabled = false;

  if (isEndstopClosed() && isEndstopOpen()) {
    enterFault("both NC endstops triggered at boot");
  } else {
    startHoming();
  }
}

void loop() {
  endstopClosedPin.update();
  endstopOpenPin.update();
  waveSensorPin.update();
  buttonPin.update();

  if (currentState != STATE_FAULT && isEndstopClosed() && isEndstopOpen()) {
    enterFault("both NC endstops triggered");
  }

  handleHallEvents();
  handleWaveSensor();
  handleButton();

  switch (currentState) {
    case STATE_HOMING:
      if (isEndstopClosed()) {
        stepper->forceStopAndNewPosition(0);
        posOffsetSteps = 0;
        positionKnown = true;
        idleSinceMs = millis();
        setState(STATE_CLOSED);
      } else if (!stepper->isRunning()) {
        if (!creepStage) {
          creepStage = true;
          stepper->setSpeedInHz(mmToSteps(CREEP_SPEED_MM_S));
          stepper->setAcceleration(mmToSteps(HOMING_ACCEL_MM_S2));
          stepper->move(-mmToSteps(CREEP_EXTRA_MM));
        } else {
          enterFault("homing missed closed endstop");
        }
      } else if ((millis() - stateEnteredMs) > MOVE_TIMEOUT_MS) {
        enterFault("homing timeout");
      }
      break;

    case STATE_CLOSED:
      if (motorEnabled && !stepper->isRunning() && ((millis() - idleSinceMs) >= AUTO_DISABLE_MOTOR_MS)) {
        disableMotor();
      }
      if (positionKnown && !isEndstopClosed()) {
        positionKnown = false;
      }
      break;

    case STATE_OPENING:
      if (isEndstopOpen()) {
        stepper->forceStopAndNewPosition(DOOR_STROKE_STEPS);
        posOffsetSteps = 0;
        positionKnown = true;
        openTimerStartMs = millis();
        idleSinceMs = millis();
        setState(STATE_OPEN);
      } else if (!stepper->isRunning()) {
        if (!creepStage) {
          creepStage = true;
          stepper->setSpeedInHz(mmToSteps(CREEP_SPEED_MM_S));
          stepper->setAcceleration(mmToSteps(HOMING_ACCEL_MM_S2));
          stepper->move(mmToSteps(CREEP_EXTRA_MM));
        } else {
          enterFault("opening missed open endstop");
        }
      } else if ((millis() - stateEnteredMs) > MOVE_TIMEOUT_MS) {
        enterFault("opening timeout");
      }
      break;

    case STATE_OPEN:
      if (motorEnabled && !stepper->isRunning() && ((millis() - idleSinceMs) >= AUTO_DISABLE_MOTOR_MS)) {
        disableMotor();
      }
      if (positionKnown && !isEndstopOpen()) {
        positionKnown = false;
      }
      if (AUTO_CLOSE_ENABLED) {
        if (isSafetyBeamBlocked() || isHandPresent()) {
          openTimerStartMs = millis();
        } else if ((millis() - openTimerStartMs) >= OPEN_HOLD_TIME_MS) {
          startClosing();
        }
      }
      break;

    case STATE_CLOSING:
      if (isSafetyBeamBlocked()) {
        startOpening();
        break;
      }
      if (isEndstopClosed()) {
        stepper->forceStopAndNewPosition(0);
        posOffsetSteps = 0;
        positionKnown = true;
        idleSinceMs = millis();
        setState(STATE_CLOSED);
      } else if (!stepper->isRunning()) {
        if (!creepStage) {
          creepStage = true;
          stepper->setSpeedInHz(mmToSteps(CREEP_SPEED_MM_S));
          stepper->setAcceleration(mmToSteps(HOMING_ACCEL_MM_S2));
          stepper->move(-mmToSteps(CREEP_EXTRA_MM));
        } else {
          enterFault("closing missed closed endstop");
        }
      } else if ((millis() - stateEnteredMs) > MOVE_TIMEOUT_MS) {
        enterFault("closing timeout");
      }
      break;

    case STATE_FAULT:
      if (motorEnabled) {
        disableMotor();
      }
      break;
  }

  updateStatusLed();
}

