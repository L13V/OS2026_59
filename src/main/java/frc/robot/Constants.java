// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.util.Zones.Zone;
import frc.robot.util.Zones.zoneType;
import java.util.List;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants { // TODO: Make zones applicable for drum

  public static final class FieldConstants {
    public static final AprilTagFieldLayout aprilTagLayout =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
    public static final double fieldLength = aprilTagLayout.getFieldLength();
    public static final double fieldWidth = aprilTagLayout.getFieldWidth();

    public static final Double ourAllianceHoodLower = 4.645;

    public static final Zone ourLeftTrench =
        new Zone(
            4.228694,
            6.80339,
            4.028694 + 1.1938 - 0.3,
            8.069326,
            "Our Left Trench",
            zoneType.hoodUnsafe);
    public static final Zone ourRightTrench =
        new Zone(
            4.228694,
            0,
            4.028694 + 1.1938 - 0.3,
            1.265936,
            "Our Right Trench",
            zoneType.hoodUnsafe);
    public static final Zone opposingLeftTrench =
        new Zone(
            11.318496,
            0,
            11.318496 + 1.1938,
            1.265936,
            "Opposing Left Trench",
            zoneType.hoodUnsafe);
    public static final Zone opposingRightTrench =
        new Zone(
            11.318496,
            6.80339,
            11.318496 + 1.1938,
            8.069326,
            "Opposing Right Trench",
            zoneType.hoodUnsafe);
    public static final Zone ourAlliance =
        new Zone(0, 0, 5.222494, 8.069326, "Our Alliance", zoneType.scoring);

    public static final Zone centerPassLeft =
        new Zone(
            5.222494,
            (8.069326 / 2) + 0.1,
            11.318496,
            8.069326,
            "Left Center",
            zoneType.passingcloseleft);
    public static final Zone centerPassRight =
        new Zone(
            5.222494,
            0,
            11.318496,
            (8.069326 / 2) - 0.1,
            "Right Center",
            zoneType.passingcloseright);

    public static final Zone farPassLeft =
        new Zone(
            11.318496,
            (8.069326 / 2) + 0.1,
            16.540988,
            8.069326,
            "Opposing Alliance Left",
            zoneType.passingfarleft);

    public static final Zone farPassRight =
        new Zone(
            11.318496,
            0,
            16.540988,
            (8.069326 / 2) - 0.1,
            "Opposing Alliance Right",
            zoneType.passingfarright);

    public static final List<Zone> allZones =
        List.of(
            ourLeftTrench,
            ourRightTrench,
            opposingLeftTrench,
            opposingRightTrench,
            ourAlliance,
            centerPassLeft,
            centerPassRight,
            farPassLeft,
            farPassRight);
  }

  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
  public static final boolean disableFlipping = false;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
