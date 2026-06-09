# Arm Line Follow Task Design

**Goal:** Integrate a 3-servo mechanical arm into the existing IR8 line-following car so the car can grab an object, carry it while following the line, detect the finish, move forward briefly, release the object, and stop.

**Hardware**

- Servo 1: D8
- Servo 2: D9
- Servo 3 claw: D10
- No Servo 4 / D13 integration.
- Existing line-follow hardware remains unchanged:
  - IR sensors A0-A7
  - Motor direction D6/D7
  - Motor PWM D11/D12

**Task Flow**

1. Move arm to `status_for_grabbing`.
2. Close claw to grab object.
3. Wait `time_grabbing`.
4. Move arm to `status_for_holding`.
5. Wait `time_rest_before_run`.
6. Run line following with arm held in `status_for_holding`.
7. Confirm finish after `finishBlackFrameThreshold` consecutive `BLACK=11111111` frames.
8. Drive forward for `finish_movement` milliseconds at `finishForwardSpeed`.
9. Stop motors.
10. Move arm to `status_for_grabbing`.
11. Open claw to release object.
12. Enter done state.

**Tunable Parameters**

- Arm pose angles:
  - `armGrabServo1Angle`
  - `armGrabServo2Angle`
  - `armHoldServo1Angle`
  - `armHoldServo2Angle`
  - `clawOpenAngle`
  - `clawClosedAngle`
- Arm movement:
  - `servoStepDelayMs`
  - `time_grabbing`
  - `time_rest_before_run`
- Finish:
  - `finishBlackFrameThreshold`
  - `finish_movement`
  - `finishForwardSpeed`

**Serial Commands**

- `sg1 NN`, `sg2 NN`
- `sh1 NN`, `sh2 NN`
- `open NN`
- `close NN`
- `ss NN`
- `tg NNN`
- `tr NNN`
- `fb NN`
- `fm NNN`
- `fv NN`

**Implementation Approach**

Use an outer task state machine around the existing line follower. Avoid blocking task-level `delay()` calls. Servo movement should be incremental and driven from `millis()` so serial commands and line-follow timing remain responsive.
