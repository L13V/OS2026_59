# Intake and belt-bed controls

## Behavior

- Each Spark Max intake deploy motor has its own position PID and encoder. The
  left motor is CAN 44 and the right motor is CAN 45; neither follows the other.
- Intake OUT maps to belt bed DOWN. Intake IN maps to belt bed UP.
- The command first moves both intake sides. Both must be within their individual
  position and velocity tolerances. It then waits 0.2 seconds before moving the
  bed. The delay and the three-second move timeouts are adjustable in `Constants`.
- An intake timeout, lost encoder reference, lost connection, or cancellation
  stops both intake pivots and the bed. The bed never starts if deployment fails.
- At autonomous start, the robot runs the OUT/DOWN sequence alongside the selected
  driving auto. Selecting an intake/bed diagnostic auto explicitly overrides that
  startup sequence. Failure of the pivot sequence does not cancel the drive auto.
- Intake rollers are Kraken motors with Talon FX controllers at CAN 46 and 47.
  Each has its own velocity PID. While enabled they default to idle RPM. Holding
  the driver's left trigger requests intake RPM; releasing it restores idle RPM.
  Roller speed selection does not cancel a pivot move. Disabled robots stop all
  roller output. Loss of either roller controller stops both rollers.

## While shooting

When `RobotState.GlobalStates.SHOOTING` is active, both intake pivots gradually
close from their measured starting positions to their separate IN targets. The
starting sweep time is three seconds, adjustable with
`IntakeConstants.shootingCloseDurationSeconds`. Each side still runs its own Spark
Max position PID. Continuing to shoot holds the closed position after the sweep.

The bed follows the actual intake movement after the configured short delay.
When closing, its progress is limited by the less-retracted intake side. When
opening, it waits for the less-extended side. Encoder signs and travel distances
are normalized separately for each side. A stalled side cannot let the bed target
advance past it.

Leaving the SHOOTING state requests both OUT targets, with the bed following back
DOWN. A second shooting burst starts its slow close from the positions measured
at that time. A timeout or lost reference stops all three pivots; it does not
automatically reverse after a fault. Disable or a new explicit intake/bed sequence
resets a shooting fault. Explicit deployment commands have priority, and a failed
deployment blocks automatic shooting motion until another deployment succeeds.

Shooter actuation is still a placeholder. The eventual shooting command must set
the global state to SHOOTING while actively shooting, then restore IDLE or
INTAKING when shooting stops. No shooter motor output or shoot button is inferred
from flywheel spin-up or the existing intake trigger. Logs are under
`Intake/Shooting`.

## Configuration still required

All motor settings are in `Constants.java`. The motors remain stopped until their
configuration and goals are filled in; no hardware gains or RPM values were guessed.

1. Fill in `IntakeConstants.leftDeployControl` and `rightDeployControl` separately.
   Each `PositionControlConfig` contains P/I/D, inversion, current limit, maximum
   duty-cycle output, travel limits in motor rotations, position tolerance in
   motor rotations, and velocity tolerance in RPM. Use measured settings for each
   side, since their signs and travel may differ. Spark position PID gains operate
   on native motor rotations and duty-cycle output.
2. Configure `BeltBedConstants.pivotControl` for the Spark Max bed pivot (CAN 48).
3. Set `leftOutRotations`, `rightOutRotations`, and `upRotations` from measurements.
   Intake IN is defined as zero on each side; bed DOWN is defined as zero.
4. Fill in `leftRollerControl` and `rightRollerControl` for the two Krakens. The
   `VelocityControlConfig` includes P/I/D, kS/kV/kA, inversion, supply and stator
   current limits, and maximum RPM. Phoenix velocity gains use volts and motor
   rotations per second. The code converts RPM goals to rotations per second.
5. Set `rollerIdleRpm` and `rollerIntakeRpm`. Both must be finite and within both
   controllers' configured speed limits. Verify each motor's inversion makes both
   rollers pull balls inward. Begin testing with low, measured speeds.

## Establish the motor encoder references

Motor encoders are relative: they do not know the physical mechanism position at
power-up. This code does not automatically drive into a hard stop to find zero.

1. Disable the robot and physically put BOTH intake sides at the fully IN reference.
2. Run the dashboard command `Mechanisms/Set intake IN reference (disabled)`.
3. Physically put the bed at its DOWN reference, then run
   `Mechanisms/Set bed DOWN reference (disabled)`.
4. Check `Intake/LeftDeploy/Ready`, `Intake/RightDeploy/Ready`, and
   `BeltBed/Pivot/Ready` in AdvantageScope before enabling a move.

These reference commands do not move the motors and refuse to run while enabled.
Reestablish references after power cycles, controller resets, or a connection
failure. Disabling clears pivot targets so a new position request is needed.
Successful enabled moves hold their positions until another request or disable.

Use the `Intake OUT / Bed DOWN` and `Intake IN / Bed UP` autonomous chooser options
to check the sequence. Watch individual measured positions, velocities, targets,
and the `IntakeBed/Stage` and `IntakeBed/Failure` logs. A failed side must not cause
the bed to move. This implementation has fake-IO tests but no mechanism physics
simulation or hardware validation yet.
