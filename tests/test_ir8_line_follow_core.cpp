#include <assert.h>
#include <stdint.h>

#include "../IR8_Line_Follow_Core.h"

static SensorFrame frameFromMask(uint8_t mask) {
  SensorFrame frame;
  updateSensorFrameFromMask(frame, mask);
  return frame;
}

static void test_center_line_has_zero_error() {
  SensorFrame frame = frameFromMask(0b00011000);

  assert(frame.blackMask == 0b00011000);
  assert(frame.blackCount == 2);
  assert(frame.error == 0);
}

static void test_left_line_has_negative_error() {
  SensorFrame frame = frameFromMask(0b00000100);

  assert(frame.blackCount == 1);
  assert(frame.error < 0);
}

static void test_cruise_uses_pd_correction() {
  ControlConfig cfg;
  ControlMemory mem;
  SensorFrame frame = frameFromMask(0b00000100);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_CRUISE);
  assert(cmd.leftSpeed < cfg.cruiseSpeed);
  assert(cmd.rightSpeed > cfg.cruiseSpeed);
  assert(mem.lastError == frame.error);
}

static void test_cruise_uses_cruise_max_speed_only() {
  ControlConfig cfg;
  ControlMemory mem;
  cfg.cruiseSpeed = 90;
  cfg.cruiseMaxSpeed = 40;
  cfg.cruiseKp = 0;
  cfg.cruiseKd = 0;
  SensorFrame frame = frameFromMask(0b00011000);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_CRUISE);
  assert(cmd.leftSpeed == 40);
  assert(cmd.rightSpeed == 40);
  assert(cmd.speedLimit == cfg.cruiseMaxSpeed);
}

static void test_left_right_angle_is_slow_large_differential() {
  ControlConfig cfg;
  ControlMemory mem;
  SensorFrame frame = frameFromMask(0b00001111);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_RIGHT_ANGLE_LEFT);
  assert(cmd.leftSpeed < 0);
  assert(cmd.rightSpeed > 0);
}

static void test_right_angle_uses_turn_max_speed_only() {
  ControlConfig cfg;
  ControlMemory mem;
  cfg.turnForwardSpeed = 80;
  cfg.turnReverseSpeed = 80;
  cfg.turnMaxSpeed = 35;
  SensorFrame frame = frameFromMask(0b11110000);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_RIGHT_ANGLE_RIGHT);
  assert(cmd.leftSpeed == 35);
  assert(cmd.rightSpeed == -35);
  assert(cmd.speedLimit == cfg.turnMaxSpeed);
}

static void test_right_right_angle_is_slow_large_differential() {
  ControlConfig cfg;
  ControlMemory mem;
  SensorFrame frame = frameFromMask(0b11110000);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_RIGHT_ANGLE_RIGHT);
  assert(cmd.leftSpeed > 0);
  assert(cmd.rightSpeed < 0);
}

static void test_brief_lost_line_uses_biased_forward_recovery() {
  ControlConfig cfg;
  ControlMemory mem;
  cfg.lostRepeatMs = 120;
  cfg.lostGraceMs = 150;
  SensorFrame rightFrame = frameFromMask(0b00100000);
  chooseLineFollowMotion(rightFrame, mem, cfg, 1000);

  SensorFrame lostFrame = frameFromMask(0);
  MotionCommand grace = chooseLineFollowMotion(lostFrame, mem, cfg, 1130);

  assert(grace.mode == MODE_LOST_FORWARD);
  assert(grace.leftSpeed > 0);
  assert(grace.rightSpeed > 0);
  assert(grace.leftSpeed > grace.rightSpeed);
  assert(grace.speedLimit == cfg.searchMaxSpeed);
}

static void test_lost_line_repeats_last_valid_motion_before_recovery() {
  ControlConfig cfg;
  ControlMemory mem;
  cfg.lostRepeatMs = 120;
  cfg.lostGraceMs = 150;

  SensorFrame edgeFrame = frameFromMask(0b00000100);
  MotionCommand lastValid = chooseLineFollowMotion(edgeFrame, mem, cfg, 1000);

  SensorFrame lostFrame = frameFromMask(0);
  MotionCommand repeat = chooseLineFollowMotion(lostFrame, mem, cfg, 1080);

  assert(repeat.mode == MODE_LOST_REPEAT);
  assert(repeat.leftSpeed == lastValid.leftSpeed);
  assert(repeat.rightSpeed == lastValid.rightSpeed);
  assert(repeat.speedLimit == lastValid.speedLimit);
}

static void test_lost_line_enters_forward_recovery_after_repeat_window() {
  ControlConfig cfg;
  ControlMemory mem;
  cfg.lostRepeatMs = 120;
  cfg.lostGraceMs = 250;
  SensorFrame rightFrame = frameFromMask(0b00100000);
  chooseLineFollowMotion(rightFrame, mem, cfg, 1000);

  SensorFrame lostFrame = frameFromMask(0);
  MotionCommand recovery = chooseLineFollowMotion(lostFrame, mem, cfg, 1140);

  assert(recovery.mode == MODE_LOST_FORWARD);
  assert(recovery.leftSpeed > recovery.rightSpeed);
  assert(recovery.speedLimit == cfg.searchMaxSpeed);
}

static void test_lost_line_searches_by_last_error_then_stops() {
  ControlConfig cfg;
  ControlMemory mem;
  cfg.lostRepeatMs = 120;
  cfg.lostStopMs = 3000;
  SensorFrame rightFrame = frameFromMask(0b00100000);
  chooseLineFollowMotion(rightFrame, mem, cfg, 1000);

  SensorFrame lostFrame = frameFromMask(0);
  MotionCommand searching = chooseLineFollowMotion(lostFrame, mem, cfg, 1000 + cfg.lostRepeatMs + cfg.lostGraceMs + 20);
  assert(searching.mode == MODE_LOST_RIGHT);
  assert(searching.leftSpeed > 0);
  assert(searching.rightSpeed < 0);
  assert(searching.speedLimit == cfg.searchMaxSpeed);

  MotionCommand stopped = chooseLineFollowMotion(lostFrame, mem, cfg, 1000 + cfg.lostStopMs + 20);
  assert(stopped.mode == MODE_STOPPED);
  assert(stopped.leftSpeed == 0);
  assert(stopped.rightSpeed == 0);
}

int main() {
  test_center_line_has_zero_error();
  test_left_line_has_negative_error();
  test_cruise_uses_pd_correction();
  test_cruise_uses_cruise_max_speed_only();
  test_left_right_angle_is_slow_large_differential();
  test_right_angle_uses_turn_max_speed_only();
  test_right_right_angle_is_slow_large_differential();
  test_brief_lost_line_uses_biased_forward_recovery();
  test_lost_line_repeats_last_valid_motion_before_recovery();
  test_lost_line_enters_forward_recovery_after_repeat_window();
  test_lost_line_searches_by_last_error_then_stops();
  return 0;
}
