#ifndef IR8_LINE_FOLLOW_CORE_H
#define IR8_LINE_FOLLOW_CORE_H

#include <stdint.h>

const uint8_t IR8_COUNT = 8;

enum DriveMode {
  MODE_CRUISE,
  MODE_RIGHT_ANGLE_LEFT,
  MODE_RIGHT_ANGLE_RIGHT,
  MODE_LOST_REPEAT,
  MODE_LOST_FORWARD,
  MODE_LOST_LEFT,
  MODE_LOST_RIGHT,
  MODE_STOPPED
};

struct SensorFrame {
  uint8_t blackMask;
  uint8_t blackCount;
  int error;
};

struct ControlConfig {
  int cruiseSpeed;
  int cruiseMaxSpeed;
  int cruiseKp;
  int cruiseKd;
  int turnForwardSpeed;
  int turnReverseSpeed;
  int turnMaxSpeed;
  int searchForwardSpeed;
  int searchTurnSpeed;
  int searchMaxSpeed;
  unsigned long lostRepeatMs;
  unsigned long lostGraceMs;
  unsigned long lostStopMs;

  ControlConfig()
      : cruiseSpeed(55),
        cruiseMaxSpeed(95),
        cruiseKp(140),
        cruiseKd(80),
        turnForwardSpeed(60),
        turnReverseSpeed(70),
        turnMaxSpeed(90),
        searchForwardSpeed(30),
        searchTurnSpeed(25),
        searchMaxSpeed(90),
        lostRepeatMs(2000),
        lostGraceMs(150),
        lostStopMs(5000) {}
};

struct ControlMemory {
  int lastError;
  int lastSearchError;
  int lastValidLeftSpeed;
  int lastValidRightSpeed;
  int lastValidSpeedLimit;
  bool lineSeenOnce;
  unsigned long lastSeenLineMs;
  uint8_t consecutiveLostFrames;

  ControlMemory()
      : lastError(0),
        lastSearchError(0),
        lastValidLeftSpeed(0),
        lastValidRightSpeed(0),
        lastValidSpeedLimit(0),
        lineSeenOnce(false),
        lastSeenLineMs(0),
        consecutiveLostFrames(0) {}
};

struct MotionCommand {
  DriveMode mode;
  int leftSpeed;
  int rightSpeed;
  int speedLimit;
};

static const int IR8_WEIGHTS[IR8_COUNT] = {-350, -250, -150, -50, 50, 150, 250, 350};

inline int clampSpeed(int value, int limit) {
  if (value > limit) return limit;
  if (value < -limit) return -limit;
  return value;
}

inline int countBitsInRange(uint8_t mask, uint8_t first, uint8_t last) {
  int count = 0;
  for (uint8_t i = first; i <= last; i++) {
    if (mask & (1 << i)) {
      count++;
    }
  }
  return count;
}

inline void updateSensorFrameFromMask(SensorFrame &frame, uint8_t blackMask) {
  long weightedSum = 0;
  frame.blackMask = blackMask;
  frame.blackCount = 0;

  for (uint8_t i = 0; i < IR8_COUNT; i++) {
    if (blackMask & (1 << i)) {
      frame.blackCount++;
      weightedSum += IR8_WEIGHTS[i];
    }
  }

  frame.error = frame.blackCount > 0 ? (int)(weightedSum / frame.blackCount) : 0;
}

inline bool isLeftRightAngle(const SensorFrame &frame) {
  int leftCount = countBitsInRange(frame.blackMask, 0, 3);
  int rightCount = countBitsInRange(frame.blackMask, 4, 7);
  return leftCount >= 3 && leftCount > rightCount;
}

inline bool isRightRightAngle(const SensorFrame &frame) {
  int leftCount = countBitsInRange(frame.blackMask, 0, 3);
  int rightCount = countBitsInRange(frame.blackMask, 4, 7);
  return rightCount >= 3 && rightCount > leftCount;
}

inline MotionCommand makeCommand(DriveMode mode, int leftSpeed, int rightSpeed, int maxSpeed) {
  MotionCommand cmd;
  cmd.mode = mode;
  cmd.leftSpeed = clampSpeed(leftSpeed, maxSpeed);
  cmd.rightSpeed = clampSpeed(rightSpeed, maxSpeed);
  cmd.speedLimit = maxSpeed;
  return cmd;
}

inline MotionCommand makeBiasedForwardRecovery(const ControlConfig &config, int lastSearchError) {
  int bias = config.searchTurnSpeed / 2;
  if (bias < 1) bias = 1;

  if (lastSearchError < 0) {
    return makeCommand(
        MODE_LOST_FORWARD,
        config.searchForwardSpeed - bias,
        config.searchForwardSpeed + bias,
        config.searchMaxSpeed);
  }

  if (lastSearchError > 0) {
    return makeCommand(
        MODE_LOST_FORWARD,
        config.searchForwardSpeed + bias,
        config.searchForwardSpeed - bias,
        config.searchMaxSpeed);
  }

  return makeCommand(
      MODE_LOST_FORWARD,
      config.searchForwardSpeed,
      config.searchForwardSpeed,
      config.searchMaxSpeed);
}

inline MotionCommand makeRepeatLastValidMotion(const ControlMemory &memory) {
  return makeCommand(
      MODE_LOST_REPEAT,
      memory.lastValidLeftSpeed,
      memory.lastValidRightSpeed,
      memory.lastValidSpeedLimit);
}

inline MotionCommand rememberValidMotion(ControlMemory &memory, const MotionCommand &cmd) {
  memory.lastValidLeftSpeed = cmd.leftSpeed;
  memory.lastValidRightSpeed = cmd.rightSpeed;
  memory.lastValidSpeedLimit = cmd.speedLimit;
  return cmd;
}

inline MotionCommand chooseLineFollowMotion(
    const SensorFrame &frame,
    ControlMemory &memory,
    const ControlConfig &config,
    unsigned long nowMs) {
      //丢线
  if (frame.blackCount == 0) {
    memory.consecutiveLostFrames++;

    if (!memory.lineSeenOnce) {
      return makeCommand(
          MODE_LOST_FORWARD,
          config.searchForwardSpeed,
          config.searchForwardSpeed,
          config.searchMaxSpeed);
    }
    //累计丢线时间
    unsigned long lostElapsedMs = nowMs - memory.lastSeenLineMs;
    //重复动作
    if (lostElapsedMs <= config.lostRepeatMs) {
      return makeRepeatLastValidMotion(memory);
    }

    if (lostElapsedMs <= config.lostRepeatMs + config.lostGraceMs) {
      return makeBiasedForwardRecovery(config, memory.lastSearchError);
    }

    if (lostElapsedMs <= config.lostStopMs) {
      if (memory.lastSearchError < 0) {
        return makeCommand(
            MODE_LOST_LEFT,
            -config.searchTurnSpeed,
            config.searchTurnSpeed,
            config.searchMaxSpeed);
      }
      return makeCommand(
          MODE_LOST_RIGHT,
          config.searchTurnSpeed,
          -config.searchTurnSpeed,
          config.searchMaxSpeed);
    }

    return makeCommand(MODE_STOPPED, 0, 0, config.searchMaxSpeed);
  }
  //丢线处理结束
  //看到线了
  memory.lineSeenOnce = true;
  memory.lastSeenLineMs = nowMs;
  memory.consecutiveLostFrames = 0;

  //直角弯处理
  if (isLeftRightAngle(frame)) {
    memory.lastError = frame.error;
    if (frame.error != 0) {
      memory.lastSearchError = frame.error;
    }
    return rememberValidMotion(memory, makeCommand(
        MODE_RIGHT_ANGLE_LEFT,
        -config.turnReverseSpeed,
        config.turnForwardSpeed,
        config.turnMaxSpeed));
  }

  if (isRightRightAngle(frame)) {
    memory.lastError = frame.error;
    if (frame.error != 0) {
      memory.lastSearchError = frame.error;
    }
    return rememberValidMotion(memory, makeCommand(
        MODE_RIGHT_ANGLE_RIGHT,
        config.turnForwardSpeed,
        -config.turnReverseSpeed,
        config.turnMaxSpeed));
  }
  //离散形式微分
  int derivative = frame.error - memory.lastError;
  //
  int correction = frame.error * config.cruiseKp / 100 + derivative * config.cruiseKd / 100;
  int leftSpeed = config.cruiseSpeed + correction;
  int rightSpeed = config.cruiseSpeed - correction;

  memory.lastError = frame.error;
  if (frame.error != 0) {
    memory.lastSearchError = frame.error;
  }
  return rememberValidMotion(memory, makeCommand(MODE_CRUISE, leftSpeed, rightSpeed, config.cruiseMaxSpeed));
}

inline const char *modeName(DriveMode mode) {
  switch (mode) {
    case MODE_CRUISE:
      return "CRUISE";
    case MODE_RIGHT_ANGLE_LEFT:
      return "RIGHT_ANGLE_LEFT";
    case MODE_RIGHT_ANGLE_RIGHT:
      return "RIGHT_ANGLE_RIGHT";
    case MODE_LOST_REPEAT:
      return "LOST_REPEAT";
    case MODE_LOST_FORWARD:
      return "LOST_FORWARD";
    case MODE_LOST_LEFT:
      return "LOST_LEFT";
    case MODE_LOST_RIGHT:
      return "LOST_RIGHT";
    case MODE_STOPPED:
      return "STOPPED";
  }
  return "UNKNOWN";
}

#endif
