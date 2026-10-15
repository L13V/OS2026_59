# Shooter position input

The drivetrain owns the robot's estimated field pose. Wheel encoders and the Pigeon update
it, and accepted Limelight measurements can correct it after vision fusion is configured.
`RobotContainer` passes the live `drive::getPose` supplier into `Shooter`.

Each scheduler loop updates Drive, then Vision, then Shooter. `Shooter.periodic()` reads
the current pose, updates `DrumCalculator`, and publishes the shot parameters. The pose
uses meters for field X/Y and a `Rotation2d` for heading, with a blue-origin coordinate
system on both alliances. The calculator selects the alliance's hub; the drivetrain pose
must not be alliance-flipped before it is supplied to the shooter.

To inspect the values in AdvantageScope, use these outputs under `RealOutputs`:

| Output | Meaning |
| --- | --- |
| `Odometry/Robot` | Drivetrain's estimated field pose |
| `Shooter/RobotPose` | Pose used by the shooter in this loop |
| `DrumCalculator/DistanceMeters` | Calculated distance to the alliance hub |
| `DrumCalculator/TargetHeading` | Robot heading for its rear-mounted shooter to face the hub |
| `DrumCalculator/HeadingErrorDeg` | Difference between target and current heading |
| `DrumCalculator/DrumVelocityRps` | Calculated drum speed, in rotations per second |
| `DrumCalculator/IsValid` | Distance falls within the configured shot table |
| `DrumCalculator/ShootingAllowed` | Calculator's range, hood-zone, and heading checks pass |

Future shooting commands can read `shooter.getShotParameters()` or the existing
`DrumCalculator.getInstance().getLatest()` API. The existing shared pose API,
`frc.robot.util.RobotState.getInstance().getRobotPose()`, still uses the same drivetrain.

The shot-speed table contains placeholder values, and the drum exit offset and hub location
still need verification. `ShootingAllowed` only describes the calculator's checks; it does
not verify shooter motor speed or replace mechanism tuning. This connection publishes
calculations and does not start the shooter motors or automatically turn the drivetrain.

Set the correct field starting pose before testing distance calculations. Use the starting
pose of an autonomous routine or a verified `Drive.setPose()` reset. Limelight pose fusion
remains disabled until the camera's mounting pose and pipeline have been checked.
