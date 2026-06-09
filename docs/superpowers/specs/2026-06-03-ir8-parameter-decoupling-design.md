# IR8 Parameter Decoupling Design

**Goal**

Decouple cruise, right-angle, and lost-line tuning parameters in the 8-channel IR line follower so each mode can be tuned independently, and harden lost-line recovery against brief edge-triggered misreads.

**Current Problems**

- `maxSpeed` is shared across cruise, right-angle, and lost-line modes, so tuning one mode changes the others.
- `kp` and `kd` are already cruise-only, but that boundary is not obvious in naming or serial output.
- Lost-line detection is too sensitive to brief edge cases where the car only clips the black line boundary, producing unstable stop/search behavior.
- `lostStopMs` exists but is not surfaced as a normal tuning parameter in the user workflow.

**Approved Design**

1. Split the control config into mode-specific tuning groups:
   - Cruise: `cruiseSpeed`, `cruiseMaxSpeed`, `cruiseKp`, `cruiseKd`
   - Right-angle: `turnForwardSpeed`, `turnReverseSpeed`, `turnMaxSpeed`
   - Lost-line: `searchForwardSpeed`, `searchTurnSpeed`, `searchMaxSpeed`, `lostGraceMs`, `lostStopMs`
2. Keep the overall state machine unchanged at a high level:
   - `CRUISE`
   - `RIGHT_ANGLE_LEFT` / `RIGHT_ANGLE_RIGHT`
   - `LOST_FORWARD` / `LOST_LEFT` / `LOST_RIGHT` / `STOPPED`
3. Harden lost-line behavior:
   - Treat momentary empty reads less aggressively.
   - Add brief memory of the last meaningful line side.
   - Extend default `lostStopMs`.
   - Make `lostStopMs` directly user-tunable from `ControlConfig` and serial commands.
4. Keep changes scoped to the root formal program:
   - `IR8_Line_Follow_Core.h`
   - `01_IR8_Line_Follow_Debug.ino`
   - tests and tuning documentation

**Behavior Expectations**

- Cruise tuning changes should not alter right-angle turn outputs.
- Right-angle tuning changes should not alter cruise PD behavior.
- Lost-line tuning changes should not alter cruise or right-angle speed limits.
- Brief edge-triggered sensor dropouts should prefer recovery over immediate stop.

**Verification**

- Update and run local C++ tests for core motion selection.
- Add tests for mode-specific max speed limits and stronger lost-line recovery behavior.
- Update the tuning manual to match the new parameter layout and serial commands.
