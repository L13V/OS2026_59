package ramtech.os2026.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;
import ramtech.os2026.Constants.FieldConstants;

public class Zones { // TODO: Make not for turret

    public static enum zoneType {
        scoring, passingcloseleft, passingcloseright, passingfarleft, passingfarright, blockShooting, hoodUnsafe,
        nothing
    };

    // private static final double halfTurretLength = Units.inchesToMeters(30) / 2;
    // private static final double halfTurretWidth = Units.inchesToMeters(30) / 2;

    // 2. Define a clean inner record to hold zone coordinates
    public record Zone(double x1, double y1, double x2, double y2, String name, zoneType type) {
        public boolean containsPoint(Translation2d point) {
            return point.getX() >= x1 && point.getX() <= x2 && point.getY() >= y1 && point.getY() <= y2;
        }
    }

    // 3. List to hold all the areas where the hood needs to be down
    private final List<Zone> zones = new ArrayList<>();

    /** Adds a new unsafe rectangular area to the checker. */
    public void addZone(double x1, double y1, double x2, double y2, String name, zoneType type) {
        zones.add(new Zone(x1, y1, x2, y2, name, type));
    }

    public Zones() {
        zones.addAll(FieldConstants.allZones);
    }

    /** checks if the pose is inside a zone and returns it */
    public Zone getZoneFromPose(Pose2d pose) {
        // check for other zones
        for (Zone zone : zones) {
            if (zone.containsPoint(pose.getTranslation())) {
                return zone;
            }
        }
        return null;
    }
}
