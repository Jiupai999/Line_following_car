#include <assert.h>
#include <stdint.h>

#include "../02_IR8_State_Line_Follow/IR8_State_Line_Follow_Core.h"

static SensorFrame frameFromMask(uint8_t mask) {
  SensorFrame frame;
  updateSensorFrameFromMask(frame, mask);
  return frame;
}

static void test_center_line_uses_cruise_speed() {
  ControlConfig cfg;
  ControlMemory mem;
  SensorFrame frame = frameFromMask(0b00011000);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_CRUISE);
  assert(cmd.leftSpeed == cfg.cruiseSpeed);
  assert(cmd.rightSpeed == cfg.cruiseSpeed);
  assert(mem.lineSeenOnce == true);
}

static void test_gentle_left_is_cruise_with_right_wheel_faster() {
  ControlConfig cfg;
  ControlMemory mem;
  SensorFrame frame = frameFromMask(0b00000100);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_CRUISE);
  assert(cmd.leftSpeed < cmd.rightSpeed);
  assert(cmd.rightSpeed <= cfg.maxSpeed);
}

static void test_left_right_angle_uses_low_speed_large_differential() {
  ControlConfig cfg;
  ControlMemory mem;
  SensorFrame frame = frameFromMask(0b00001111);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_RIGHT_ANGLE_LEFT);
  assert(cmd.leftSpeed < 0);
  assert(cmd.rightSpeed > 0);
  assert(cmd.rightSpeed <= cfg.maxSpeed);
  assert(cmd.rightSpeed < cfg.cruiseSpeed);
}

static void test_right_right_angle_uses_low_speed_large_differential() {
  ControlConfig cfg;
  ControlMemory mem;
  SensorFrame frame = frameFromMask(0b11110000);

  MotionCommand cmd = chooseLineFollowMotion(frame, mem, cfg, 1000);

  assert(cmd.mode == MODE_RIGHT_ANGLE_RIGHT);
  assert(cmd.leftSpeed > 0);
  assert(cmd.rightSpeed < 0);
  assert(cmd.leftSpeed <= cfg.maxSpeed);
  assert(cmd.leftSpeed < cfg.cruiseSpeed);
}

static void test_lost_line_searches_last_left_direction_then_stops() {
  ControlConfig cfg;
  ControlMemory mem;
  SensorFrame leftFrame = frameFromMask(0b00000100);
  chooseLineFollowMotion(leftFrame, mem, cfg, 1000);

  SensorFrame lostFrame = frameFromMask(0);
  MotionCommand searching = chooseLineFollowMotion(lostFrame, mem, cfg, 1000 + cfg.lostGraceMs + 20);
  assert(searching.mode == MODE_LOST_LEFT);
  assert(searching.leftSpeed < searching.rightSpeed);

  MotionCommand stopped = chooseLineFollowMotion(lostFrame, mem, cfg, 1000 + cfg.lostStopMs + 20);
  assert(stopped.mode == MODE_STOPPED);
  assert(stopped.leftSpeed == 0);
  assert(stopped.rightSpeed == 0);
}

int main() {
  test_center_line_uses_cruise_speed();
  test_gentle_left_is_cruise_with_right_wheel_faster();
  test_left_right_angle_uses_low_speed_large_differential();
  test_right_right_angle_uses_low_speed_large_differential();
  test_lost_line_searches_last_left_direction_then_stops();
  return 0;
}
