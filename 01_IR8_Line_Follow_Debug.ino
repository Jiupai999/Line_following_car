/*
  Experiment 7: IR8 line follower for Arduino Mega2560.

  Hardware:
  - IR sensor L1-L8 -> A0-A7
  - L298N left direction  -> D6
  - L298N right direction -> D7
  - L298N left PWM        -> D11
  - L298N right PWM       -> D12

  Control:
  - CRUISE state: weighted 8-channel IR error + PD differential steering.
  - RIGHT_ANGLE state: slow large differential turn for left/right right-angle corners.
  - LOST state: biased forward recovery first, then search toward the last known line direction, then stop.
*/

#include "IR8_Line_Follow_Core.h"

const unsigned long SERIAL_BAUD = 9600;
const bool AUTO_RUN_ON_BOOT = true;
const bool SERIAL_STATUS_ENABLED = false;
const unsigned long AUTO_START_DELAY_MS = 2000;
const unsigned long CONTROL_PERIOD_MS = 10;
const unsigned long PRINT_PERIOD_MS = 200;

const uint8_t IR_PINS[IR8_COUNT] = {A0, A1, A2, A3, A4, A5, A6, A7};

const uint8_t PIN_DIR_LEFT = 6;
const uint8_t PIN_DIR_RIGHT = 7;
const uint8_t PIN_PWM_LEFT = 11;
const uint8_t PIN_PWM_RIGHT = 12;

bool blackIsLow = false;          // Confirmed hardware: black line reads HIGH.
bool reverseSensorOrder = false;  // Set true if physical A0-A7 are mounted right-to-left.

bool leftForwardLevel = HIGH;
bool rightForwardLevel = LOW;

bool runEnabled = false;
bool monitorOnly = true;

ControlConfig config;
ControlMemory controlMemory;
SensorFrame sensorFrame;
MotionCommand lastCommand = {MODE_STOPPED, 0, 0, 0};

uint8_t rawValues[IR8_COUNT];
uint8_t blackValues[IR8_COUNT];

unsigned long lastControlMs = 0;
unsigned long lastPrintMs = 0;

bool isBlack(uint8_t rawValue) {
  return blackIsLow ? (rawValue == LOW) : (rawValue == HIGH);
}

void stopMotors() {
  analogWrite(PIN_PWM_LEFT, 0);
  analogWrite(PIN_PWM_RIGHT, 0);
}

void driveMotor(uint8_t pwmPin, uint8_t dirPin, int speedValue, bool forwardLevel, int speedLimit) {
  int speed = clampSpeed(speedValue, speedLimit);

  if (speed == 0) {
    analogWrite(pwmPin, 0);
    return;
  }

  bool forward = speed > 0;
  digitalWrite(dirPin, forward ? forwardLevel : !forwardLevel);
  analogWrite(pwmPin, abs(speed));
}

void drive(int leftSpeed, int rightSpeed, int speedLimit) {
  driveMotor(PIN_PWM_LEFT, PIN_DIR_LEFT, leftSpeed, leftForwardLevel, speedLimit);
  driveMotor(PIN_PWM_RIGHT, PIN_DIR_RIGHT, rightSpeed, rightForwardLevel, speedLimit);
}

void readSensors() {
  uint8_t mask = 0;

  for (uint8_t logicalIndex = 0; logicalIndex < IR8_COUNT; logicalIndex++) {
    uint8_t physicalIndex = reverseSensorOrder ? (IR8_COUNT - 1 - logicalIndex) : logicalIndex;
    uint8_t rawValue = digitalRead(IR_PINS[physicalIndex]);
    uint8_t blackValue = isBlack(rawValue) ? 1 : 0;

    rawValues[logicalIndex] = rawValue;
    blackValues[logicalIndex] = blackValue;

    if (blackValue) {
      mask |= (1 << logicalIndex);
    }
  }

  updateSensorFrameFromMask(sensorFrame, mask);
  if (sensorFrame.blackCount == 0) {
    sensorFrame.error = controlMemory.lastError;
  }
}

void resetControlMemory() {
  controlMemory = ControlMemory();
  lastCommand.mode = MODE_STOPPED;
  lastCommand.leftSpeed = 0;
  lastCommand.rightSpeed = 0;
  lastCommand.speedLimit = 0;
}

void runLineFollower() {
  readSensors();
  lastCommand = chooseLineFollowMotion(sensorFrame, controlMemory, config, millis());

  if (lastCommand.mode == MODE_STOPPED) {
    stopMotors();
  } else {
    drive(lastCommand.leftSpeed, lastCommand.rightSpeed, lastCommand.speedLimit);
  }
}

int parseNumberAfterFirstChar(const String &cmd, int fallback) {
  if (cmd.length() < 2) return fallback;
  return cmd.substring(1).toInt();
}

void printHelp() {
  Serial.println();
  Serial.println("IR8 state + PD line follower");
  Serial.println("Commands:");
  Serial.println("  h/?      help");
  Serial.println("  r        run line following");
  Serial.println("  s        stop motors");
  Serial.println("  m        monitor only, motors stopped");
  Serial.println("  vNN      set cruise speed, example v30");
  Serial.println("  aNN      set cruise max PWM, example a105");
  Serial.println("  pNN      set cruise PD proportional gain, example p80");
  Serial.println("  dNN      set cruise PD derivative gain, example d12");
  Serial.println("  fNN      set right-angle outer wheel speed, example f50");
  Serial.println("  bNN      set right-angle inner reverse speed, example b65");
  Serial.println("  nNN      set right-angle max PWM, example n105");
  Serial.println("  wNN      set lost-line forward recovery speed, example w30");
  Serial.println("  uNN      set lost-line search turn speed, example u25");
  Serial.println("  zNN      set lost-line search max PWM, example z90");
  Serial.println("  qNNN     set lost-line repeat-last-motion time ms, example q120");
  Serial.println("  gNNN     set lost-line grace time ms, example g150");
  Serial.println("  tNNN     set lost-line stop time ms, example t3000");
  Serial.println("  xl/xr    invert left/right motor forward direction");
  Serial.println("  xb       invert black/white sensor polarity");
  Serial.println("  xs       reverse L1-L8 sensor order");
  Serial.println("BLACK=1 means that logical sensor sees the black line.");
  Serial.println();
}

void printStatus() {
  Serial.print("RAW=");
  for (uint8_t i = 0; i < IR8_COUNT; i++) {
    Serial.print(rawValues[i]);
  }

  Serial.print(" BLACK=");
  for (uint8_t i = 0; i < IR8_COUNT; i++) {
    Serial.print(blackValues[i]);
  }

  Serial.print(" mask=0x");
  if (sensorFrame.blackMask < 16) Serial.print('0');
  Serial.print(sensorFrame.blackMask, HEX);

  Serial.print(" count=");
  Serial.print(sensorFrame.blackCount);
  Serial.print(" err=");
  Serial.print(sensorFrame.error);
  Serial.print(" mode=");
  Serial.print(modeName(lastCommand.mode));
  Serial.print(" L=");
  Serial.print(lastCommand.leftSpeed);
  Serial.print(" R=");
  Serial.print(lastCommand.rightSpeed);
  Serial.print(" limit=");
  Serial.print(lastCommand.speedLimit);
  Serial.print(" run=");
  Serial.print(runEnabled ? 1 : 0);
  Serial.print(" cruise=");
  Serial.print(config.cruiseSpeed);
  Serial.print(" cmax=");
  Serial.print(config.cruiseMaxSpeed);
  Serial.print(" kp=");
  Serial.print(config.cruiseKp);
  Serial.print(" kd=");
  Serial.print(config.cruiseKd);
  Serial.print(" turnF=");
  Serial.print(config.turnForwardSpeed);
  Serial.print(" turnR=");
  Serial.print(config.turnReverseSpeed);
  Serial.print(" tmax=");
  Serial.print(config.turnMaxSpeed);
  Serial.print(" sFwd=");
  Serial.print(config.searchForwardSpeed);
  Serial.print(" sTurn=");
  Serial.print(config.searchTurnSpeed);
  Serial.print(" sMax=");
  Serial.print(config.searchMaxSpeed);
  Serial.print(" repeat=");
  Serial.print(config.lostRepeatMs);
  Serial.print(" grace=");
  Serial.print(config.lostGraceMs);
  Serial.print(" stopMs=");
  Serial.print(config.lostStopMs);
  Serial.print(" blackLow=");
  Serial.print(blackIsLow ? 1 : 0);
  Serial.print(" rev=");
  Serial.println(reverseSensorOrder ? 1 : 0);
}

void handleCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "h" || cmd == "?") {
    printHelp();
  } else if (cmd == "r") {
    resetControlMemory();
    monitorOnly = false;
    runEnabled = true;
    Serial.println("Line following enabled.");
  } else if (cmd == "s") {
    runEnabled = false;
    monitorOnly = true;
    stopMotors();
    Serial.println("Stopped.");
  } else if (cmd == "m") {
    runEnabled = false;
    monitorOnly = true;
    stopMotors();
    Serial.println("Monitor mode. Motors stopped.");
  } else if (cmd == "xl") {
    leftForwardLevel = !leftForwardLevel;
    Serial.print("leftForwardLevel=");
    Serial.println(leftForwardLevel ? 1 : 0);
  } else if (cmd == "xr") {
    rightForwardLevel = !rightForwardLevel;
    Serial.print("rightForwardLevel=");
    Serial.println(rightForwardLevel ? 1 : 0);
  } else if (cmd == "xb") {
    blackIsLow = !blackIsLow;
    Serial.print("blackIsLow=");
    Serial.println(blackIsLow ? 1 : 0);
  } else if (cmd == "xs") {
    reverseSensorOrder = !reverseSensorOrder;
    Serial.print("reverseSensorOrder=");
    Serial.println(reverseSensorOrder ? 1 : 0);
  } else if (cmd[0] == 'v') {
    config.cruiseSpeed = constrain(parseNumberAfterFirstChar(cmd, config.cruiseSpeed), 0, 180);
    Serial.print("cruiseSpeed=");
    Serial.println(config.cruiseSpeed);
  } else if (cmd[0] == 'a') {
    config.cruiseMaxSpeed = constrain(parseNumberAfterFirstChar(cmd, config.cruiseMaxSpeed), 0, 180);
    Serial.print("cruiseMaxSpeed=");
    Serial.println(config.cruiseMaxSpeed);
  } else if (cmd[0] == 'p') {
    config.cruiseKp = constrain(parseNumberAfterFirstChar(cmd, config.cruiseKp), 0, 200);
    Serial.print("cruiseKp=");
    Serial.println(config.cruiseKp);
  } else if (cmd[0] == 'd') {
    config.cruiseKd = constrain(parseNumberAfterFirstChar(cmd, config.cruiseKd), 0, 200);
    Serial.print("cruiseKd=");
    Serial.println(config.cruiseKd);
  } else if (cmd[0] == 'f') {
    config.turnForwardSpeed = constrain(parseNumberAfterFirstChar(cmd, config.turnForwardSpeed), 0, 180);
    Serial.print("turnForwardSpeed=");
    Serial.println(config.turnForwardSpeed);
  } else if (cmd[0] == 'b') {
    config.turnReverseSpeed = constrain(parseNumberAfterFirstChar(cmd, config.turnReverseSpeed), 0, 180);
    Serial.print("turnReverseSpeed=");
    Serial.println(config.turnReverseSpeed);
  } else if (cmd[0] == 'n') {
    config.turnMaxSpeed = constrain(parseNumberAfterFirstChar(cmd, config.turnMaxSpeed), 0, 180);
    Serial.print("turnMaxSpeed=");
    Serial.println(config.turnMaxSpeed);
  } else if (cmd[0] == 'w') {
    config.searchForwardSpeed = constrain(parseNumberAfterFirstChar(cmd, config.searchForwardSpeed), 0, 180);
    Serial.print("searchForwardSpeed=");
    Serial.println(config.searchForwardSpeed);
  } else if (cmd[0] == 'u') {
    config.searchTurnSpeed = constrain(parseNumberAfterFirstChar(cmd, config.searchTurnSpeed), 0, 180);
    Serial.print("searchTurnSpeed=");
    Serial.println(config.searchTurnSpeed);
  } else if (cmd[0] == 'z') {
    config.searchMaxSpeed = constrain(parseNumberAfterFirstChar(cmd, config.searchMaxSpeed), 0, 180);
    Serial.print("searchMaxSpeed=");
    Serial.println(config.searchMaxSpeed);
  } else if (cmd[0] == 'q') {
    config.lostRepeatMs = constrain(parseNumberAfterFirstChar(cmd, (int)config.lostRepeatMs), 0, 10000);
    Serial.print("lostRepeatMs=");
    Serial.println(config.lostRepeatMs);
  } else if (cmd[0] == 'g') {
    config.lostGraceMs = constrain(parseNumberAfterFirstChar(cmd, (int)config.lostGraceMs), 0, 10000);
    Serial.print("lostGraceMs=");
    Serial.println(config.lostGraceMs);
  } else if (cmd[0] == 't') {
    config.lostStopMs = constrain(parseNumberAfterFirstChar(cmd, (int)config.lostStopMs), 0, 30000);
    Serial.print("lostStopMs=");
    Serial.println(config.lostStopMs);
  } else {
    Serial.print("Unknown command: ");
    Serial.println(cmd);
    printHelp();
  }
}

void pollSerial() {
  static String command;

  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      handleCommand(command);
      command = "";
    } else if (command.length() < 24) {
      command += ch;
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);

  for (uint8_t i = 0; i < IR8_COUNT; i++) {
    pinMode(IR_PINS[i], INPUT_PULLUP);
  }

  pinMode(PIN_DIR_LEFT, OUTPUT);
  pinMode(PIN_DIR_RIGHT, OUTPUT);
  pinMode(PIN_PWM_LEFT, OUTPUT);
  pinMode(PIN_PWM_RIGHT, OUTPUT);

  stopMotors();
  delay(AUTO_START_DELAY_MS);
  resetControlMemory();

  runEnabled = AUTO_RUN_ON_BOOT;
  monitorOnly = !AUTO_RUN_ON_BOOT;

  if (SERIAL_STATUS_ENABLED) {
    printHelp();
    Serial.println(AUTO_RUN_ON_BOOT ? "Auto line following enabled." : "Monitor mode.");
  }
}

void loop() {
  pollSerial();

  unsigned long now = millis();
  if (runEnabled && now - lastControlMs >= CONTROL_PERIOD_MS) {
    lastControlMs = now;
    runLineFollower();
  } else if (monitorOnly) {
    readSensors();
    stopMotors();
  }

  if (SERIAL_STATUS_ENABLED && now - lastPrintMs >= PRINT_PERIOD_MS) {
    lastPrintMs = now;
    printStatus();
  }
}
