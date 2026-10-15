# Limelight 4 setup

The robot is prepared for one camera named `limelight`. All vision settings are in
`Constants.VisionConstants`. Pose fusion starts disabled because the camera has not
been installed or measured yet.

## Install and configure

1. Install and wire the camera according to the Limelight 4 hardware instructions.
2. Open the Limelight web interface. Set the team number to **9999** and the device
   name to **limelight**. If you choose another name, update `limelightName` in code.
3. Select an AprilTag pipeline, enable 3D localization, and load the correct 2026
   field map. The map must match the field used by the robot code, currently
   `AprilTagFields.k2026RebuiltWelded`; verify this against the actual practice or
   competition field before use.
4. Measure the camera position and orientation relative to the robot's odometry
   origin (the center of the four module steering axes). Enter all six camera pose
   values in the Limelight UI: translation in meters and rotation in degrees.
   Follow the UI's axis labels and check the 3D preview. The robot code deliberately
   does not overwrite these measurements with guessed mounting values.
5. Verify the drivetrain gyro is connected. This implementation uses external
   gyro mode (`imuMode = 0`) and sends the estimated field heading and gyro yaw
   rate every robot loop. LL4's internal IMU assistance is a later tuning step;
   its seeding and mounting requirements must be handled before changing modes.

## Check before enabling fusion

1. Deploy the code and open AdvantageScope. Verify `Vision/Limelight/Connected`
   and `GyroConnected` are true. A connected camera can have no visible tags.
2. Put the robot at a known field position and heading. Set its starting pose
   through the autonomous routine or `Drive.setPose()`; MegaTag2 needs the correct
   field heading. Zero heading points toward the red alliance wall, with positive
   rotation counterclockwise. The current B button sets heading to zero, so only
   use it for that purpose while the robot physically faces that direction.
3. Check the logged pose observations and tag IDs against the robot's real
   position. With fusion disabled, observations appear under `RejectedPoses` with
   the reason `Camera setup incomplete`; this is expected during installation.
4. After the mounting pose, map, and heading are verified, set
   `poseFusionEnabled = true` in `Constants.VisionConstants`, build, and deploy.
5. Verify accepted measurements correct `Odometry/Robot` while stationary and
   driving slowly. Cover the camera: wheel/gyro odometry should continue, with
   new vision corrections resuming when tags return. Check both alliance settings.

## How the integration works

- Wheel encoders and the robot gyro continue to provide drivetrain odometry.
- New `botpose_orb_wpiblue` packets provide MegaTag2 position corrections. The same
  blue-origin coordinates are used for both alliances, without another flip.
- The measurement timestamp is the NetworkTables publish time minus camera
  latency, so the estimator corrects the historical pose rather than the present
  pose with an old image.
- Fusion rejects disconnected cameras/gyros, zero-tag results, stale or repeated
  samples, malformed values, implausible height, out-of-field poses, and yaw rates
  above 360 degrees per second.
- MegaTag2 depends on our heading, so vision corrects translation only. Logged
  inputs support AdvantageKit replay. Desktop simulation currently has no camera
  physics model and does not open a real camera connection.

## References

- [Limelight MegaTag2 and LL4 IMU modes](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)
- [Limelight NetworkTables API](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)
- [AdvantageKit vision template](https://docs.advantagekit.org/getting-started/template-projects/vision-template/)
