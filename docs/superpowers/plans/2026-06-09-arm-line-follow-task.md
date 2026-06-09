# Arm Line Follow Task Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a parameterized 3-servo mechanical arm task sequence to the existing IR8 line-following car.

**Architecture:** Keep the pure line-following control in `IR8_Line_Follow_Core.h`. Add a small testable task-core header for mission sequencing and finish detection, then wire Servo-based arm movement and serial tuning into `01_IR8_Line_Follow_Debug.ino`.

**Tech Stack:** Arduino C++, built-in Servo library, local `g++` tests for pure task/line-follow logic.

---

### Task 1: Add Pure Mission Task Core

**Files:**
- Create: `Arm_Line_Follow_Task_Core.h`
- Create: `tests/test_arm_line_follow_task_core.cpp`

- [ ] Add task enum, config, memory, and transition helper for the high-level mission.
- [ ] Test finish confirmation after configurable full-black frame threshold.
- [ ] Test finish forward transition after configurable movement time.

### Task 2: Integrate Servo Arm in Arduino Sketch

**Files:**
- Modify: `01_IR8_Line_Follow_Debug.ino`

- [ ] Include Servo library and attach D8/D9/D10.
- [ ] Add tunable arm angles and timing parameters.
- [ ] Add non-blocking smooth servo stepping helpers.
- [ ] Wrap existing line-follow call in the outer task state machine.
- [ ] Add finish detection and finish forward movement.

### Task 3: Add Serial Tuning

**Files:**
- Modify: `01_IR8_Line_Follow_Debug.ino`

- [ ] Add commands for arm pose angles.
- [ ] Add commands for servo step delay and task timing.
- [ ] Add commands for finish threshold/time/speed.
- [ ] Add task status output.

### Task 4: Documentation and Verification

**Files:**
- Modify: `调参手册.md`
- Test: `tests/test_ir8_line_follow_core.cpp`
- Test: `tests/test_arm_line_follow_task_core.cpp`

- [ ] Document the full mission flow.
- [ ] Document new serial commands.
- [ ] Run both C++ tests and remove generated executables.
