# MK4n swerve setup

All corners below are named while facing the robot's forward direction. Connect the devices
to the roboRIO CAN bus and assign these IDs in REV Hardware Client and Phoenix Tuner X:

| Corner | Drive Spark Max | Steering Spark Max | CANcoder | Log module |
| --- | --- | --- | --- | --- |
| Front left | 11 | 12 | **13** | `Drive/Module0` |
| Front right | 21 | 22 | **23** | `Drive/Module1` |
| Back left | 31 | 32 | **33** | `Drive/Module2` |
| Back right | 41 | 42 | **43** | `Drive/Module3` |

The Pigeon 2 remains **CAN 9**. CANcoder IDs are chosen in code; set the physical device
IDs in Tuner X to match. If several new devices share a factory ID, connect and assign
them one at a time.

## Configured hardware

- SDS MK4n, L1+ drive reduction **7.13:1**, steering reduction **18.75:1**.
- Two NEO 1.0 motors per module, each on a Spark Max.
- **4-inch** wheel diameter, with a **2-inch / 0.0508 m** starting radius.
- Steering center spacing: **23.78 inches left-right**, **22.25 inches front-back**.
- Module order is front left, front right, back left, back right.
- Initial maximum drive speed is **4.0 m/s**, to be refined after measuring on carpet.

CAN IDs, gearing, geometry, offsets, and motor settings are in `Constants.DriveConstants`.
The PathPlanner settings file contains matching geometry and drive parameters for the GUI.
Robot mass, moment of inertia, current limits, and feedback/feedforward gains still need
verification on the actual robot. The PathPlanner robot outline dimensions include bumpers;
they are separate from module spacing and have not been measured yet.

## Steering feedback and offsets

The CANcoder establishes the Spark Max motor encoder's absolute steering reference while
disabled. Steering uses the motor encoder and its 18.75:1 reduction for the on-controller
position loop. CANcoder magnet offsets are set to zero in code; the four calibrated
`...ZeroRotation` values in `Constants.java` provide the module offsets in radians.

A missing/stale CANcoder, bad magnet, failed steering configuration, or lost motor reference
keeps that module's drive and steering outputs stopped. A detected reset or feedback failure
requires disabling before the module can establish a new reference. Logs include
`TurnAbsoluteEncoderConnected`, `TurnEncoderSynchronized`, and `TurnAbsolutePosition`.

1. Assign all CAN IDs, power the robot, and leave it disabled.
2. Confirm all four CANcoders are connected, magnet placement is good, and all four steering
   encoders report synchronized. Verify counterclockwise physical steering increases the angle.
3. Align each wheel straight forward. Record `TurnAbsolutePosition` in radians for each corner
   and put those values into the corresponding `...ZeroRotation` constants.
4. Rebuild and restart robot code while disabled. Each forward-aligned module's `TurnPosition`
   should now be near zero. Do not also enter the same offset in Tuner X.
5. With the robot securely raised, test small commands and check steering and drive directions
   at every corner. Motor inversion and encoder direction must be verified before floor tests.
6. Start with slow floor tests, tune steering and drive control, then use the included drive
   feedforward and wheel-radius characterization routines on carpet. Keep PathPlanner's copy
   of the settings consistent with measured changes.

Sources: [SDS MK4n specifications](https://www.swervedrivespecialties.com/products/mk4n-swerve-module/)
and [AdvantageKit Spark swerve setup](https://docs.advantagekit.org/getting-started/template-projects/spark-swerve-template/).
