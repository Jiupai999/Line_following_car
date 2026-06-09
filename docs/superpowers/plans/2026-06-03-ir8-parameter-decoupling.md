# IR8 Parameter Decoupling Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Decouple cruise, right-angle, and lost-line tuning parameters and improve lost-line recovery so the car can be tuned per mode without cross-coupling.

**Architecture:** Keep the existing state machine structure, but move shared speed caps and PD values into mode-specific config fields. Strengthen lost-line recovery in the pure core header first, then wire the new parameters and serial commands through the Arduino sketch and documentation.

**Tech Stack:** Arduino C++, header-only control core, local `g++` test binary

---

### Task 1: Lock behavior with failing core tests

**Files:**
- Modify: `C:\Users\RYQ\OneDrive\Documents\Arduino\01_IR8_Line_Follow_Debug\tests\test_ir8_line_follow_core.cpp`
- Test: `C:\Users\RYQ\OneDrive\Documents\Arduino\01_IR8_Line_Follow_Debug\tests\test_ir8_line_follow_core.cpp`

- [ ] **Step 1: Add failing tests for decoupled mode parameters and stronger lost-line recovery**
- [ ] **Step 2: Run `g++ -std=c++14 -Wall -Wextra -pedantic tests\test_ir8_line_follow_core.cpp -o tests\test_ir8_line_follow_core.exe` and confirm failure**
- [ ] **Step 3: Implement the minimal core changes in `IR8_Line_Follow_Core.h`**
- [ ] **Step 4: Re-run the same test command and confirm pass**

### Task 2: Wire new config fields into the Arduino sketch

**Files:**
- Modify: `C:\Users\RYQ\OneDrive\Documents\Arduino\01_IR8_Line_Follow_Debug\01_IR8_Line_Follow_Debug.ino`

- [ ] **Step 1: Update status output to print decoupled parameters**
- [ ] **Step 2: Replace shared motor limiting with mode-aware limits**
- [ ] **Step 3: Add serial commands for new tuning fields, including lost-line stop time**
- [ ] **Step 4: Check help text and defaults for consistency**

### Task 3: Update tuning documentation

**Files:**
- Modify: `C:\Users\RYQ\OneDrive\Documents\Arduino\01_IR8_Line_Follow_Debug\调参手册.md`

- [ ] **Step 1: Rewrite parameter tables around cruise/right-angle/lost-line groups**
- [ ] **Step 2: Add the new serial tuning commands**
- [ ] **Step 3: Document the stronger lost-line recovery behavior**

### Task 4: Final verification

**Files:**
- Test: `C:\Users\RYQ\OneDrive\Documents\Arduino\01_IR8_Line_Follow_Debug\tests\test_ir8_line_follow_core.cpp`

- [ ] **Step 1: Run `g++ -std=c++14 -Wall -Wextra -pedantic tests\test_ir8_line_follow_core.cpp -o tests\test_ir8_line_follow_core.exe`**
- [ ] **Step 2: Run `.\tests\test_ir8_line_follow_core.exe` and confirm exit code 0**
- [ ] **Step 3: Remove the generated `tests\test_ir8_line_follow_core.exe`**
