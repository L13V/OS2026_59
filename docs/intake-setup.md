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
  They use voltage commands: **6 V idle while enabled**, **13 V while the driver's
  left trigger is held**, and **6 V while the global state is SHOOTING**. Holding
  the right trigger requests **-13 V reverse**. Reverse takes priority over shooting;
  shooting takes priority over the intake trigger. Releasing a trigger restores the
  remaining request or idle. Roller requests do not cancel a pivot move.
  Both rollers share the old magnitude-based ramp: **10 V/s** when increasing output
  magnitude and **100,000,000 V/s** when decreasing it (effectively immediate).
  The limiter caps each elapsed-time step at **0.1 s**, matching the old robot.
  Disabled robots stop all
  roller output immediately and reset the ramp. A disconnected or unconfigured
  controller stops both rollers before either is given a new voltage request.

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

Rollers use the configured voltage requests as soon as the enabled robot has two healthy,
configured controllers. The Kraken roller current limits have been copied from the previous
robot: **30 A supply** and **70 A stator** per motor. Active intake voltage settings are
directly in `IntakeConstants`; other mechanism references remain in the `PreviousRobot` groups.
See [the transfer notes](previous-robot-mechanisms.md).

The two intake deploy Spark Maxes (CAN 44 and CAN 45) keep the PID, inversion, current limit,
and soft limits you flash in REV Hardware Client. Robot code does not write those settings on
startup. It sends each side a position goal in motor-shaft rotations, so leave the flashed
encoder conversion factor at 1. `leftDeployControl` and `rightDeployControl` only hold the
arrival tolerances (`deployPositionToleranceRotations` and `deployVelocityToleranceRpm`).

1. Flash CAN 44 and CAN 45 separately. They do not follow each other.
2. Set `leftOutRotations` and `rightOutRotations` from measurements. Intake IN is 0 on each
   side. Until those OUT values are real numbers, an OUT request is rejected.
3. Configure `BeltBedConstants.pivotControl` for the Spark Max bed pivot (CAN 48) when that
   mechanism is ready. Until then, an intake IN or OUT move still runs both deploy Spark
   Maxes and does not move the bed.
4. Set `upRotations` from measurement when the bed pivot is configured. Bed DOWN is 0.
5. Check `leftRollerControl` and `rightRollerControl` for the two Krakens. Each
   `VoltageControlConfig` contains inversion, supply/stator current limits, and the
   maximum requested voltage. Verify each motor's inversion makes both rollers pull
   balls inward. Voltage mode needs no velocity PID gains or RPM targets.
6. Adjust `rollerIdleVolts`, `rollerIntakeVolts`, `rollerShootingVolts`,
   `rollerReverseVolts`, `rollerRampVoltsPerSecond`, and `rollerRampDownVoltsPerSecond`
   during testing. `rollerRampMaxStepSeconds` caps the limiter's elapsed-time step.
   The 13 V values
   preserve the old requests; actual voltage is limited by available supply voltage.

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
