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

#include <Servo.h>

#include "IR8_Line_Follow_Core.h"
#include "Arm_Line_Follow_Task_Core.h"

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

const uint8_t SERVO_PIN_1 = 8;
const uint8_t SERVO_PIN_2 = 9;
const uint8_t SERVO_PIN_3 = 10;

bool blackIsLow = false;          // Confirmed hardware: black line reads HIGH.
bool reverseSensorOrder = false;  // Set true if physical A0-A7 are mounted right-to-left.

bool leftForwardLevel = HIGH;
bool rightForwardLevel = LOW;

bool runEnabled = false;
bool monitorOnly = true;

ControlConfig config;
ControlMemory controlMemory;
TaskConfig taskConfig;
TaskMemory taskMemory;
SensorFrame sensorFrame;
MotionCommand lastCommand = {MODE_STOPPED, 0, 0, 0};

Servo armServo1;
Servo armServo2;
Servo clawServo;

int servo1Angle = 90;
int servo2Angle = 90;
int clawAngle = 90;
int servo1TargetAngle = 90;
int servo2TargetAngle = 90;
int clawTargetAngle = 90;

uint8_t rawValues[IR8_COUNT];
uint8_t blackValues[IR8_COUNT];

unsigned long lastControlMs = 0;
unsigned long lastPrintMs = 0;
unsigned long lastServoStepMs = 0;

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

int clampServoAngle(int angle) {
  return constrain(angle, 0, 180);
}

void setServoTargets(int servo1, int servo2, int claw) {
  servo1TargetAngle = clampServoAngle(servo1);
  servo2TargetAngle = clampServoAngle(servo2);
  clawTargetAngle = clampServoAngle(claw);
}

void setArmGrabbingPoseTarget() {
  setServoTargets(taskConfig.armGrabServo1Angle, taskConfig.armGrabServo2Angle, clawAngle);
}

void setArmHoldingPoseTarget() {
  setServoTargets(taskConfig.armHoldServo1Angle, taskConfig.armHoldServo2Angle, taskConfig.clawClosedAngle);
}

void setClawOpenTarget() {
  clawTargetAngle = clampServoAngle(taskConfig.clawOpenAngle);
}

void setClawClosedTarget() {
  clawTargetAngle = clampServoAngle(taskConfig.clawClosedAngle);
}

bool stepOneServo(Servo &servo, int &currentAngle, int targetAngle) {
  if (currentAngle == targetAngle) {
    return false;
  }

  currentAngle += (currentAngle < targetAngle) ? 1 : -1;
  servo.write(currentAngle);
  return true;
}

void updateServos(unsigned long now) {
  if (now - lastServoStepMs < taskConfig.servoStepDelayMs) {
    return;
  }

  lastServoStepMs = now;
  stepOneServo(armServo1, servo1Angle, servo1TargetAngle);
  stepOneServo(armServo2, servo2Angle, servo2TargetAngle);
  stepOneServo(clawServo, clawAngle, clawTargetAngle);
}

bool servosAtTarget() {
  return servo1Angle == servo1TargetAngle &&
         servo2Angle == servo2TargetAngle &&
         clawAngle == clawTargetAngle;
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

void enterTask(TaskState state, unsigned long now) {
  enterTaskState(taskMemory, state, now);

  if (state == TASK_INIT_GRABBING_POSE || state == TASK_MOVE_TO_RELEASE_POSE) {
    setArmGrabbingPoseTarget();
  } else if (state == TASK_CLOSE_CLAW) {
    setClawClosedTarget();
  } else if (state == TASK_MOVE_TO_HOLDING) {
    setArmHoldingPoseTarget();
  } else if (state == TASK_OPEN_CLAW) {
    setClawOpenTarget();
  }
}

void resetTask(unsigned long now) {
  taskMemory = TaskMemory();
  resetControlMemory();
  setServoTargets(taskConfig.armGrabServo1Angle, taskConfig.armGrabServo2Angle, taskConfig.clawOpenAngle);
  enterTask(TASK_INIT_GRABBING_POSE, now);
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

void runFinishForward(unsigned long now) {
  if (isTaskStateElapsed(taskMemory, taskConfig.finishMovementMs, now)) {
    stopMotors();
    enterTask(TASK_MOVE_TO_RELEASE_POSE, now);
    return;
  }

  drive(taskConfig.finishForwardSpeed, taskConfig.finishForwardSpeed, abs(taskConfig.finishForwardSpeed));
}

void runTaskStateMachine(unsigned long now) {
  updateServos(now);

  switch (taskMemory.state) {
    case TASK_INIT_GRABBING_POSE:
      stopMotors();
      if (servosAtTarget()) {
        enterTask(TASK_CLOSE_CLAW, now);
      }
      break;

    case TASK_CLOSE_CLAW:
      stopMotors();
      if (servosAtTarget()) {
        enterTask(TASK_WAIT_AFTER_GRAB, now);
      }
      break;

    case TASK_WAIT_AFTER_GRAB:
      stopMotors();
      if (isTaskStateElapsed(taskMemory, taskConfig.timeGrabbingMs, now)) {
        enterTask(TASK_MOVE_TO_HOLDING, now);
      }
      break;

    case TASK_MOVE_TO_HOLDING:
      stopMotors();
      if (servosAtTarget()) {
        enterTask(TASK_REST_BEFORE_RUN, now);
      }
      break;

    case TASK_REST_BEFORE_RUN:
      stopMotors();
      if (isTaskStateElapsed(taskMemory, taskConfig.timeRestBeforeRunMs, now)) {
        resetControlMemory();
        taskMemory.finishBlackFrameCount = 0;
        enterTask(TASK_LINE_FOLLOW, now);
      }
      break;

    case TASK_LINE_FOLLOW:
      if (now - lastControlMs >= CONTROL_PERIOD_MS) {
        lastControlMs = now;
        runLineFollower();
        if (updateFinishDetection(taskMemory, taskConfig, sensorFrame.blackMask)) {
          stopMotors();
          enterTask(TASK_FINISH_FORWARD, now);
        }
      }
      break;

    case TASK_FINISH_FORWARD:
      runFinishForward(now);
      break;

    case TASK_MOVE_TO_RELEASE_POSE:
      stopMotors();
      if (servosAtTarget()) {
        enterTask(TASK_OPEN_CLAW, now);
      }
      break;

    case TASK_OPEN_CLAW:
      stopMotors();
      if (servosAtTarget()) {
        enterTask(TASK_DONE, now);
      }
      break;

    case TASK_DONE:
      stopMotors();
      break;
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
  Serial.println("  sg1 NN   set grabbing servo1 angle, example sg1 45");
  Serial.println("  sg2 NN   set grabbing servo2 angle, example sg2 130");
  Serial.println("  sh1 NN   set holding servo1 angle, example sh1 90");
  Serial.println("  sh2 NN   set holding servo2 angle, example sh2 30");
  Serial.println("  open NN  set claw open angle, example open 140");
  Serial.println("  close NN set claw closed angle, example close 180");
  Serial.println("  ss NN    set servo step delay ms, example ss 15");
  Serial.println("  tg NNN   set grab wait time ms, example tg 1000");
  Serial.println("  tr NNN   set rest-before-run time ms, example tr 1000");
  Serial.println("  fb NN    set finish full-black frame threshold, example fb 3");
  Serial.println("  fm NNN   set finish forward movement ms, example fm 500");
  Serial.println("  fv NN    set finish forward speed, example fv 35");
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
  Serial.print(reverseSensorOrder ? 1 : 0);
  Serial.print(" task=");
  Serial.print(taskStateName(taskMemory.state));
  Serial.print(" s1=");
  Serial.print(servo1Angle);
  Serial.print("/");
  Serial.print(servo1TargetAngle);
  Serial.print(" s2=");
  Serial.print(servo2Angle);
  Serial.print("/");
  Serial.print(servo2TargetAngle);
  Serial.print(" claw=");
  Serial.print(clawAngle);
  Serial.print("/");
  Serial.print(clawTargetAngle);
  Serial.print(" finishFrames=");
  Serial.print(taskMemory.finishBlackFrameCount);
  Serial.print("/");
  Serial.println(taskConfig.finishBlackFrameThreshold);
}

bool parseTwoPartCommand(const String &cmd, const char *prefix, int &value) {
  String key(prefix);
  if (!cmd.startsWith(key)) {
    return false;
  }

  String rest = cmd.substring(key.length());
  rest.trim();
  if (rest.length() == 0) {
    return false;
  }

  value = rest.toInt();
  return true;
}

void handleCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "h" || cmd == "?") {
    printHelp();
  } else if (cmd.startsWith("sg1")) {
    int value;
    if (parseTwoPartCommand(cmd, "sg1", value)) {
      taskConfig.armGrabServo1Angle = constrain(value, 0, 180);
      Serial.print("armGrabServo1Angle=");
      Serial.println(taskConfig.armGrabServo1Angle);
    }
  } else if (cmd.startsWith("sg2")) {
    int value;
    if (parseTwoPartCommand(cmd, "sg2", value)) {
      taskConfig.armGrabServo2Angle = constrain(value, 0, 180);
      Serial.print("armGrabServo2Angle=");
      Serial.println(taskConfig.armGrabServo2Angle);
    }
  } else if (cmd.startsWith("sh1")) {
    int value;
    if (parseTwoPartCommand(cmd, "sh1", value)) {
      taskConfig.armHoldServo1Angle = constrain(value, 0, 180);
      Serial.print("armHoldServo1Angle=");
      Serial.println(taskConfig.armHoldServo1Angle);
    }
  } else if (cmd.startsWith("sh2")) {
    int value;
    if (parseTwoPartCommand(cmd, "sh2", value)) {
      taskConfig.armHoldServo2Angle = constrain(value, 0, 180);
      Serial.print("armHoldServo2Angle=");
      Serial.println(taskConfig.armHoldServo2Angle);
    }
  } else if (cmd.startsWith("open")) {
    int value;
    if (parseTwoPartCommand(cmd, "open", value)) {
      taskConfig.clawOpenAngle = constrain(value, 0, 180);
      Serial.print("clawOpenAngle=");
      Serial.println(taskConfig.clawOpenAngle);
    }
  } else if (cmd.startsWith("close")) {
    int value;
    if (parseTwoPartCommand(cmd, "close", value)) {
      taskConfig.clawClosedAngle = constrain(value, 0, 180);
      Serial.print("clawClosedAngle=");
      Serial.println(taskConfig.clawClosedAngle);
    }
  } else if (cmd.startsWith("ss")) {
    int value;
    if (parseTwoPartCommand(cmd, "ss", value)) {
      taskConfig.servoStepDelayMs = constrain(value, 1, 1000);
      Serial.print("servoStepDelayMs=");
      Serial.println(taskConfig.servoStepDelayMs);
    }
  } else if (cmd.startsWith("tg")) {
    int value;
    if (parseTwoPartCommand(cmd, "tg", value)) {
      taskConfig.timeGrabbingMs = constrain(value, 0, 30000);
      Serial.print("timeGrabbingMs=");
      Serial.println(taskConfig.timeGrabbingMs);
    }
  } else if (cmd.startsWith("tr")) {
    int value;
    if (parseTwoPartCommand(cmd, "tr", value)) {
      taskConfig.timeRestBeforeRunMs = constrain(value, 0, 30000);
      Serial.print("timeRestBeforeRunMs=");
      Serial.println(taskConfig.timeRestBeforeRunMs);
    }
  } else if (cmd.startsWith("fb")) {
    int value;
    if (parseTwoPartCommand(cmd, "fb", value)) {
      taskConfig.finishBlackFrameThreshold = constrain(value, 1, 20);
      Serial.print("finishBlackFrameThreshold=");
      Serial.println(taskConfig.finishBlackFrameThreshold);
    }
  } else if (cmd.startsWith("fm")) {
    int value;
    if (parseTwoPartCommand(cmd, "fm", value)) {
      taskConfig.finishMovementMs = constrain(value, 0, 10000);
      Serial.print("finishMovementMs=");
      Serial.println(taskConfig.finishMovementMs);
    }
  } else if (cmd.startsWith("fv")) {
    int value;
    if (parseTwoPartCommand(cmd, "fv", value)) {
      taskConfig.finishForwardSpeed = constrain(value, -180, 180);
      Serial.print("finishForwardSpeed=");
      Serial.println(taskConfig.finishForwardSpeed);
    }
  } else if (cmd == "r") {
    resetTask(millis());
    monitorOnly = false;
    runEnabled = true;
    Serial.println("Full task enabled.");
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

  armServo1.attach(SERVO_PIN_1);
  armServo2.attach(SERVO_PIN_2);
  clawServo.attach(SERVO_PIN_3);

  servo1Angle = taskConfig.armGrabServo1Angle;
  servo2Angle = taskConfig.armGrabServo2Angle;
  clawAngle = taskConfig.clawOpenAngle;
  setServoTargets(servo1Angle, servo2Angle, clawAngle);
  armServo1.write(servo1Angle);
  armServo2.write(servo2Angle);
  clawServo.write(clawAngle);

  stopMotors();
  delay(AUTO_START_DELAY_MS);
  resetTask(millis());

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
  if (runEnabled) {
    runTaskStateMachine(now);
  } else if (monitorOnly) {
    updateServos(now);
    readSensors();
    stopMotors();
  }

  if (SERIAL_STATUS_ENABLED && now - lastPrintMs >= PRINT_PERIOD_MS) {
    lastPrintMs = now;
    printStatus();
  }
}
