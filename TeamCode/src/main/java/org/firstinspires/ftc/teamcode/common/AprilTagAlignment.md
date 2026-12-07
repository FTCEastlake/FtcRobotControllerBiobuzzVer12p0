# AprilTag alignment: Frankenstein vs. Ham

Both robots use the same shared code, `MecanumDrive`, `LimelightVision` and `AprilTagAligner`,
but they are built differently, so the same aligner code needs different settings on each
robot. This note explains those differences and how to set up the aligner for another robot.

## Summary

| | Frankenstein | Ham |
|---|---|---|
| Limelight mounting | Right side up | Upside down |
| Limelight input "Stream Orientation" | Normal | Upside-Down |
| Motor directions (LF, LR, RF, RR) | REVERSE, REVERSE, FORWARD, FORWARD | REVERSE, REVERSE, FORWARD, FORWARD |
| TeleOp stick mapping (forward, strafe, turn) | `-left_y`, `left_x`, `right_x` (normal) | `left_y`, `-left_x`, `-right_x` (all reversed) |
| Tag yaw when square to the tag | about 0° | about -180° |
| Sliding the robot left makes tag X | go up | go down (more negative) |
| `setDirections(forward, strafe, turn)` | not called (all `false`) | `true`, `false`, `true` |
| Example `alignToTag` targets (X in, Z in, yaw °) | `0.0, 65.0, 0.0` | `-4.3, 50.0, 165.0` |

## Drivetrain

Both robots pass the same motor directions to `MecanumDrive`, but Ham's drive moves differently:

- **Frankenstein** uses the normal mapping. Pushing the stick forward gives a positive
  `forward`, and pushing the right stick right gives a positive (clockwise) `turn`.
- **Ham** reverses all three inputs in `HamTeleOp`:
  - **Forward and strafe are reversed** because Ham's front, the intake side, is the back as
    `MecanumDrive` sees it.
  - **Turn is also reversed.** This means a positive `turn` on Ham turns the robot
    counter-clockwise, even though `MecanumDrive` documents it as clockwise. The motor names or
    directions in the robot configuration don't quite match the robot's real layout.

The TeleOp hides these differences because the driver's sticks are reversed. `AprilTagAligner`
sends its own commands directly to `driveRobotCentric`, so it has to be told about the
differences separately. That is what `setDirections` is for.

## Limelight orientation

`AprilTagAligner` reads the tag's position **relative to the camera**
(`getTargetPoseCameraSpace()`):

- **X**: sideways, positive to the camera's right
- **Z**: distance straight out from the lens
- **Yaw**: rotation of the tag around the vertical axis

**Frankenstein** (right side up): a tag directly ahead reads yaw ≈ 0°, and X goes up when the tag
is to the camera's right. This is what the aligner expects by default.

**Ham** (upside down): setting Stream Orientation to Upside-Down in the Limelight's Input
settings flips the video stream, but **it does not correct the 3D tag position**. Ham's
measurements show this:

- Square to the tag, yaw reads **-180°** instead of 0°.
- Sliding the robot left makes X go **down** instead of up, so X is mirrored.
- Turning the robot right moves yaw from -180° toward -160°.

The Upside-Down setting still matters for the camera stream, so leave it on, but the code has to
account for the upside-down 3D readings. Yaw near ±180° is not a problem by itself:
`AprilTagAligner` wraps the yaw error into the range -180° to 180°, so targets like `165.0` or
`-162.5` work. Measure the targets on the robot, as described below.

## How Ham's `setDirections` values were chosen

Each setting reverses one correction that `alignToTag` sends to the drive. Ham's values come from
the measurements above plus the TeleOp stick reversals:

| Setting | Ham | Reason |
|---|---|---|
| `ALIGN_REVERSE_FORWARD` | `true` | The camera is on the intake side, which is the drive's back, so moving toward the tag means a negative drive `forward`. **Not measured yet.** If Z doesn't go down as the robot drives toward the tag, set this to `false`. |
| `ALIGN_REVERSE_STRAFE` | `false` | Two reversals cancel out: the upside-down camera mirrors X, and Ham's drive strafe is also reversed. |
| `ALIGN_REVERSE_TURN` | `true` | Turning right makes yaw go up, so the robot should turn left when yaw is above the target. Without the reversal, the aligner commands a turn to the right, which moves the robot further away from the target. |

These constants are in `ham/HamRobot.java`.

## Setting up the aligner on another robot (e.g. Egg or Burrito)

1. **Check the camera readings.** Run the TeleOp without pressing an alignment button, and watch
   the "AprilTag position from camera" and "AprilTag yaw from camera" telemetry:
   - Put the robot square in front of the tag and note the yaw (about 0° or about ±180°).
   - Slide the robot left and note whether X goes up or down.
   - Turn the robot right and note whether yaw goes up or down.
   - Drive toward the tag and check that Z goes down.
2. **Check the drive directions.** Note which stick inputs that robot's TeleOp reverses.
3. **Test one direction at a time.** In the robot's `Init(...)` call, set the gains for all but
   one direction to 0. For example, set `alignPowerPerInch = 0` so only turning is active.
   Hold the alignment button. If the robot moves away from the target, set that direction's
   `ALIGN_REVERSE_*` constant to the opposite value. Repeat for forward and strafe, then put the
   gains back.
4. **Measure the targets.** Drive the robot to where it should end up, then copy the X, Z and
   yaw values from telemetry into the `alignToTag(...)` call.

## Tuning notes

- Both robots currently use very tight tolerances (0.5 in, 0.5°). With the default gains, power
  near the target drops to about 0.01–0.08, which may be too little to move the robot. If the
  robot stops just short and keeps showing "Aligning", try tolerances of about 1 in and 1.5°.
- `alignToTag` drives toward whichever tag the Limelight reports first. If more than one tag is
  in view, it may align to a different tag than you expect.
