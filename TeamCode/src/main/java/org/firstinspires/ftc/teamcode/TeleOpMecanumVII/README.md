# Rocket League package

New code only. Nothing outside this folder was changed.

## TeleOp: "Mark VII - Rocket League" (gamepad1)

| Control | Action |
|---|---|
| RT | Gas (forward, analog) |
| LT | Brake / reverse (analog) |
| Left stick X | Steer (flips while reversing, like a car) |
| Right stick X | Extra steer / turn in place |
| B (hold) | Boost: top speed 1.0 instead of 0.7 |
| X (hold) | Powerslide: left stick X slides sideways (mecanum strafe) |
| Y | Ball Cam: lock heading on the Hive, hold position when not driving |
| A (hold) | Jump = Fire (turns shooter on, feeds once ready) |
| RB / LB (hold) | Intake / outtake |
| D-pad up | Shooter on/off |
| D-pad right / left | Shooter RPM trim + / - (right stick click clears) |
| D-pad down | Swap alliance (also in INIT) |
| Back | Reset pose to default start (10, 10, 0) |

## Autos (group "Rocket League")

- Park 1 - Red Near, Park 2 - Red Far, Park 3 - Blue Near, Park 4 - Blue Far
- Single Cycle - Red, Single Cycle - Blue: shoot preload, collect at the pickup corner, shoot again, park near.

All autos hand their end pose and alliance to the TeleOp, and preselect it.

## Where to tune

- `Auto/AutoPoses.java`: every field position (only red is written; blue is mirrored).
- `Auto/RocketAutoBase.java`: timeouts, feed and collect times, optional fixed auto RPM.
- `Mechanisms.java`: intake/transfer power signs, shooter ballistics and motor settings.
- `TeleOpRocketLeague.java`: speeds, steering, Ball Cam PD gains.
