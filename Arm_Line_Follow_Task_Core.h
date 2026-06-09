#ifndef ARM_LINE_FOLLOW_TASK_CORE_H
#define ARM_LINE_FOLLOW_TASK_CORE_H

#include <stdint.h>

enum TaskState {
  TASK_INIT_GRABBING_POSE,
  TASK_CLOSE_CLAW,
  TASK_WAIT_AFTER_GRAB,
  TASK_MOVE_TO_HOLDING,
  TASK_REST_BEFORE_RUN,
  TASK_LINE_FOLLOW,
  TASK_FINISH_FORWARD,
  TASK_MOVE_TO_RELEASE_POSE,
  TASK_OPEN_CLAW,
  TASK_DONE
};

struct TaskConfig {
  int armGrabServo1Angle;
  int armGrabServo2Angle;
  int armHoldServo1Angle;
  int armHoldServo2Angle;
  int clawOpenAngle;
  int clawClosedAngle;
  unsigned long servoStepDelayMs;
  unsigned long timeGrabbingMs;
  unsigned long timeRestBeforeRunMs;
  uint8_t finishBlackFrameThreshold;
  unsigned long finishMovementMs;
  int finishForwardSpeed;

  TaskConfig()
      : armGrabServo1Angle(45),
        armGrabServo2Angle(130),
        armHoldServo1Angle(90),
        armHoldServo2Angle(30),
        clawOpenAngle(140),
        clawClosedAngle(180),
        servoStepDelayMs(15),
        timeGrabbingMs(1000),
        timeRestBeforeRunMs(1000),
        finishBlackFrameThreshold(3),
        finishMovementMs(500),
        finishForwardSpeed(35) {}
};

struct TaskMemory {
  TaskState state;
  unsigned long stateStartedMs;
  uint8_t finishBlackFrameCount;

  TaskMemory()
      : state(TASK_INIT_GRABBING_POSE),
        stateStartedMs(0),
        finishBlackFrameCount(0) {}
};

inline void enterTaskState(TaskMemory &memory, TaskState state, unsigned long nowMs) {
  memory.state = state;
  memory.stateStartedMs = nowMs;
}

inline bool isTaskStateElapsed(const TaskMemory &memory, unsigned long durationMs, unsigned long nowMs) {
  return nowMs - memory.stateStartedMs >= durationMs;
}

inline bool updateFinishDetection(TaskMemory &memory, const TaskConfig &config, uint8_t blackMask) {
  if (blackMask == 0xff) {
    if (memory.finishBlackFrameCount < 255) {
      memory.finishBlackFrameCount++;
    }
  } else {
    memory.finishBlackFrameCount = 0;
  }

  return memory.finishBlackFrameCount >= config.finishBlackFrameThreshold;
}

inline const char *taskStateName(TaskState state) {
  switch (state) {
    case TASK_INIT_GRABBING_POSE:
      return "INIT_GRABBING_POSE";
    case TASK_CLOSE_CLAW:
      return "CLOSE_CLAW";
    case TASK_WAIT_AFTER_GRAB:
      return "WAIT_AFTER_GRAB";
    case TASK_MOVE_TO_HOLDING:
      return "MOVE_TO_HOLDING";
    case TASK_REST_BEFORE_RUN:
      return "REST_BEFORE_RUN";
    case TASK_LINE_FOLLOW:
      return "LINE_FOLLOW";
    case TASK_FINISH_FORWARD:
      return "FINISH_FORWARD";
    case TASK_MOVE_TO_RELEASE_POSE:
      return "MOVE_TO_RELEASE_POSE";
    case TASK_OPEN_CLAW:
      return "OPEN_CLAW";
    case TASK_DONE:
      return "DONE";
  }
  return "UNKNOWN";
}

#endif
