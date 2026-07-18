# Gimbal Get Final Pitch Descent Design

## Goal

Lower the pitch axis to `PIT_Under` after yaw returns to `yaw_in`, and open the clip only after the pitch motor reports arrival.

## State Sequence

```text
Pitch rises to PIT_Zero
-> wait for pitch arrival
-> Yaw turns to yaw_in
-> wait for yaw arrival
-> Pitch lowers to PIT_Under
-> wait for a new pitch arrival
-> open clip
-> done
```

## Implementation

- Add `GIMBAL_STEP_WAIT_PIT_DOWN` between `GIMBAL_STEP_WAIT_YAW_RETURN` and `GIMBAL_STEP_DONE`.
- When yaw reaches `yaw_in`, reset old feedback, command pitch to `PIT_Under`, and enter the new state.
- In the new state, open the clip only when `pitch_in_pos == 1`, then enter `GIMBAL_STEP_DONE`.
- Preserve the existing lift-before-yaw safety ordering and all other gimbal states.

## Verification

- The clip is not opened immediately when yaw reaches `yaw_in`.
- Pitch receives a `PIT_Under` command after yaw arrival.
- The clip opens only after the subsequent pitch arrival feedback.
- The Keil target builds without errors.
