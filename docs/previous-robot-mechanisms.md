# Mechanism settings from the previous robot

Source project: `../2026_59`, package `org.ramtech.frc2026`.
These are the mechanism settings, separate from drivetrain configuration.

The copied intake voltage requests are active directly in `IntakeConstants`. Other copied
speed requests are under `PreviousRobot` within the corresponding groups in `Constants.java`.
They retain the original units, except flywheel RPS values converted to RPM.
Old gearbox ratios, position targets, and position PID settings have not been imported because
the new mechanisms use different gearing. Reference speed requests still need their new control
paths configured before they can drive the motors. Intake roller voltage control is connected
to the physical Talon FX controllers and the driver triggers.

| Mechanism | Previous robot settings | Status in this project |
| --- | --- | --- |
| Intake rollers | Intake 13 V, shooting 6 V, reverse -13 V; rise rate 10 V/s, fall rate 100,000,000 V/s | Active voltage requests and old magnitude-based ramp with a 0.1 s time-step cap; enabled idle is 6 V |
| Intake Kraken current limits | Supply 30 A, stator 70 A | Applied independently to both intake roller Talon FX controllers |
| Old indexer | Shooting 6 V, reverse -13 V; supply 60 A, stator 100 A | Baseline stored under belt-bed constants; mechanism mapping needs confirmation |
| Old tower | Shooting 13 V; supply 35 A, stator 70 A | Baseline stored under feeder constants; mechanism mapping needs confirmation |
| Flywheel voltage limits | +10 / -4 V | Retained as a reference for the new four-motor shooter |
| Flywheel speed | Conserve 30 RPS = 1800 RPM; system check 20 RPS = 1200 RPM; shot calculation bounds 30–80 RPS = 1800–4800 RPM | Converted to RPM in the reference constants; not assigned as new drum goals |

The intake rollers use open-loop voltage, matching the old commands. Thirteen volts is the
old requested voltage; actual output is limited by available supply voltage. It is not a
measured motor speed. The user's requested enabled idle is 6 V; left trigger selects 13 V,
right trigger selects -13 V, and the SHOOTING global state selects 6 V. Reverse takes priority
over shooting, then intake, then idle. Disabling or losing either controller stops both
rollers immediately. Roller voltage control no longer waits for velocity PID gains or RPM targets.

The old intake used one Talon FX pivot; the new intake has two unlinked Spark Max pivots.
Old position values were mechanism rotations after the 50.8:1 reduction. The new zero is
established physically at IN for each side, and goals use motor-shaft rotations. Its PID
output is duty cycle rather than volts. Copying the same numeric gains or targets into the
active configuration would give a different result.

The old robot also had no equivalent independently moving belt-bed pivot. Its UP/DOWN
travel and position PID need measurements on this mechanism. The Spark Max feeder,
hood, and shooter controllers likewise need settings for their actual motors and gearing.

Relevant source files:

- `RobotContainer.java`: intake, shooting, reverse, conserve, and raised-intake commands.
- `Constants.java`: flywheel voltage limits (gearing, position gains, and travel were not imported).
- `subsystems/intake/IntakeIOTalonFX.java`: intake roller current limits and voltage ramp.
- `subsystems/indexer/IndexerIOTalonFX.java`: indexer current limits.
- `subsystems/shooter/tower/TowerIOTalonFX.java`: tower current limits.
- `subsystems/shooter/ShotCalculator.java`: flywheel speed bounds.
