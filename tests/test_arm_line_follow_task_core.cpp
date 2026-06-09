#include <assert.h>
#include <stdint.h>

#include "../Arm_Line_Follow_Task_Core.h"

static void test_finish_requires_consecutive_full_black_frames() {
  TaskConfig cfg;
  TaskMemory mem;
  cfg.finishBlackFrameThreshold = 3;

  assert(updateFinishDetection(mem, cfg, 0xff) == false);
  assert(updateFinishDetection(mem, cfg, 0x7f) == false);
  assert(mem.finishBlackFrameCount == 0);
  assert(updateFinishDetection(mem, cfg, 0xff) == false);
  assert(updateFinishDetection(mem, cfg, 0xff) == false);
  assert(updateFinishDetection(mem, cfg, 0xff) == true);
}

static void test_finish_forward_waits_for_configured_time() {
  TaskConfig cfg;
  TaskMemory mem;
  cfg.finishMovementMs = 500;
  enterTaskState(mem, TASK_FINISH_FORWARD, 1000);

  assert(isTaskStateElapsed(mem, cfg.finishMovementMs, 1499) == false);
  assert(isTaskStateElapsed(mem, cfg.finishMovementMs, 1500) == true);
}

int main() {
  test_finish_requires_consecutive_full_black_frames();
  test_finish_forward_waits_for_configured_time();
  return 0;
}
