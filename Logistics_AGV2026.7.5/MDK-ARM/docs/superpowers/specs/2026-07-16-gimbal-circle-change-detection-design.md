# Gimbal Circle Change Detection Design

## Goal

Ensure the gimbal task sends a new yaw/pitch position command when either target circle value changes, even if speed and acceleration remain unchanged.

## Design

- Add file-local `double` caches for the last yaw and pitch circle targets in `gimbal_task.c`.
- Initialize both caches to a sentinel value so the first task iteration always sends the initial command.
- Include `Set_Yaw_Circle` and `Set_Pit_Circle` in the existing command-change condition using exact `!=` comparison.
- Update both circle caches inside the command-change branch before constructing and sending motor commands.
- Preserve the current receive polling, in-position flag reset, command order, and delays.

Exact comparison is appropriate because the circle targets are assigned command values and then copied unchanged; they are not accumulated through repeated floating-point calculations.

## Verification

- Changing only yaw circle triggers the command branch.
- Changing only pitch circle triggers the command branch.
- Repeating identical speed, acceleration, and circle values does not trigger another command.
- The Keil target builds without errors.
