/*
  IR8 state-machine line follower for Arduino Mega2560.

  Hardware follows the existing debug sketch:
  - IR sensor connector L1-L8 -> A0-A7
  - D6  -> left motor direction
  - D7  -> right motor direction
  - D11 -> left motor PWM
  - D12 -> right motor PWM

  Logical sensor order is left-to-right. The test car wiring is physically
  right-to-left, so reverseSensorOrder defaults to true.
*/

#include "IR8_State_Line_Follow_Core.h"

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

bool blackIsLow = false;
bool reverseSensorOrder = true;
bool leftForwardLevel = HIGH;
bool rightForwardLevel = LOW;

bool runEnabled = false;
bool monitorOnly = true;

ControlConfig config;
ControlMemory controlMemory;
SensorFrame sensorFrame;
MotionCommand lastCommand = {MODE_STOPPED, 0, 0};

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

void driveMotor(uint8_t pwmPin, uint8_t dirPin, int speedValue, bool forwardLevel) {
  int speed = clampSpeed(speedValue, config.maxSpeed);

  if (speed == 0) {
    analogWrite(pwmPin, 0);
    return;
  }

  bool forward = speed > 0;
  digitalWrite(dirPin, forward ? forwardLevel : !forwardLevel);
  analogWrite(pwmPin, abs(speed));
}

void drive(int leftSpeed, int rightSpeed) {
  driveMotor(PIN_PWM_LEFT, PIN_DIR_LEFT, leftSpeed, leftForwardLevel);
  driveMotor(PIN_PWM_RIGHT, PIN_DIR_RIGHT, rightSpeed, rightForwardLevel);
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

void runLineFollower() {
  readSensors();
  lastCommand = chooseLineFollowMotion(sensorFrame, controlMemory, config, millis());

  if (lastCommand.mode == MODE_STOPPED) {
    stopMotors();
  } else {
    drive(lastCommand.leftSpeed, lastCommand.rightSpeed);
  }
}

void printHelp() {
  Serial.println();
  Serial.println("IR8 state line follower");
  Serial.println("Commands:");
  Serial.println("  h/?      help");
  Serial.println("  r        run line following");
  Serial.println("  s        stop motors");
  Serial.println("  m        monitor only, motors stopped");
  Serial.println("  vNN      set cruise speed, example v78");
  Serial.println("  aNN      set max PWM, example a125");
  Serial.println("  pNN      set cruise proportional gain, example p22");
  Serial.println("  dNN      set cruise derivative gain, example d8");
  Serial.println("  fNN      set right-angle forward speed, example f54");
  Serial.println("  bNN      set right-angle reverse speed, example b38");
  Serial.println("  uNN      set lost-line search turn speed, example u34");
  Serial.println("  xl/xr    invert left/right motor forward level");
  Serial.println("  xb       invert black/white sensor polarity");
  Serial.println("  xs       reverse L1-L8 sensor order");
  Serial.println("BLACK=1 means the logical sensor sees the black line.");
  Serial.println();
}

int parseNumberAfterFirstChar(const String &cmd, int fallback) {
  if (cmd.length() < 2) return fallback;
  return cmd.substring(1).toInt();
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
  Serial.print(" run=");
  Serial.print(runEnabled ? 1 : 0);
  Serial.print(" cruise=");
  Serial.print(config.cruiseSpeed);
  Serial.print(" max=");
  Serial.print(config.maxSpeed);
  Serial.print(" kp=");
  Serial.print(config.kp);
  Serial.print(" kd=");
  Serial.print(config.kd);
  Serial.print(" turnF=");
  Serial.print(config.turnForwardSpeed);
  Serial.print(" turnR=");
  Serial.print(config.turnReverseSpeed);
  Serial.print(" blackLow=");
  Serial.print(blackIsLow ? 1 : 0);
  Serial.print(" rev=");
  Serial.println(reverseSensorOrder ? 1 : 0);
}

void resetControlMemory() {
  controlMemory = ControlMemory();
  lastCommand.mode = MODE_STOPPED;
  lastCommand.leftSpeed = 0;
  lastCommand.rightSpeed = 0;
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
    config.maxSpeed = constrain(parseNumberAfterFirstChar(cmd, config.maxSpeed), 0, 180);
    Serial.print("maxSpeed=");
    Serial.println(config.maxSpeed);
  } else if (cmd[0] == 'p') {
    config.kp = constrain(parseNumberAfterFirstChar(cmd, config.kp), 0, 150);
    Serial.print("kp=");
    Serial.println(config.kp);
  } else if (cmd[0] == 'd') {
    config.kd = constrain(parseNumberAfterFirstChar(cmd, config.kd), 0, 150);
    Serial.print("kd=");
    Serial.println(config.kd);
  } else if (cmd[0] == 'f') {
    config.turnForwardSpeed = constrain(parseNumberAfterFirstChar(cmd, config.turnForwardSpeed), 0, 180);
    Serial.print("turnForwardSpeed=");
    Serial.println(config.turnForwardSpeed);
  } else if (cmd[0] == 'b') {
    config.turnReverseSpeed = constrain(parseNumberAfterFirstChar(cmd, config.turnReverseSpeed), 0, 180);
    Serial.print("turnReverseSpeed=");
    Serial.println(config.turnReverseSpeed);
  } else if (cmd[0] == 'u') {
    config.searchTurnSpeed = constrain(parseNumberAfterFirstChar(cmd, config.searchTurnSpeed), 0, 180);
    Serial.print("searchTurnSpeed=");
    Serial.println(config.searchTurnSpeed);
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

  runEnabled = AUTO_RUN_ON_BOOT;
  monitorOnly = !AUTO_RUN_ON_BOOT;
  resetControlMemory();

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
