# Visual Attachment Baseline v1

Frozen on: 2026-11-05 12:15 CST

## Scope

This baseline validates the combined UAV/manipulator geometry, vision-guided approach,
gripper closure animation, arm-only lift, and UAV hover while the arm moves. It uses a
visual-only payload attachment after alignment. The physical cube and support collisions
are disabled at attachment time, so this baseline does **not** validate contact forces,
payload mass dynamics, friction, or grasp retention under physical disturbance.

## Accepted result

- Status: `LIFT VALIDATION PASSED (visual attachment)`
- Entry gap: 40.0 mm
- Arm-center lift: 123.0 mm
- Payload lift: 124 mm
- Horizontal drift: 1 mm
- UAV final position error: 12.1 mm
- UAV maximum position error: 32.1 mm
- Gripper joint after closure: 0.150 rad
- User acceptance: confirmed from the paused Isaac Sim view and screenshot

## Fixed mount calibration

- `dx = -0.020 m`
- `dy = 0.000 m`
- `dz = 0.035 m`
- `rx = -180.0 deg`
- `ry = 0.0 deg`
- `rz = 0.0 deg`

## SHA-256 identities

- `controller.py`: `3F236255B6AA39919FAF80D5E8FBB6FB41FA3DC11A22AA6EC86DC26EF9661CB2`
- `extension.py`: `E9B7DF2856877C70A35D5D382146859EAB018C54CB09DA202CCAC3312D4E75EA`
- `mounted_arl_so101_down.usd`: `4DB91606E88E6E5C9D76CF08A75FBDF9D8664164633C4424DFCBCDFF0FBEE6D5`
- `grasp_workbench.log`: `8FD54EB29763A921566829FDDE06AC4F383CA85A2EBD66C09DFD05F0577BD938`

## Included evidence

- `controller.py`, `extension.py`: exact accepted controller and UI code
- `arm_scan.py`, `lift_scan.py`: calibration and FK scan utilities
- `grasp_workbench.log`: accepted run metrics and checkpoints
- `acceptance.png`: user-confirmed final paused view

## Next comparison

All later controller changes must be compared against this baseline using identical arm
trajectories and report peak/RMS UAV position error, peak/RMS attitude error, settling
time, control saturation, and payload/gripper state. A lower peak position error alone is
not sufficient if oscillation, actuator demand, or contact robustness becomes worse.
