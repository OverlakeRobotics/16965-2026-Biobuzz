package org.firstinspires.ftc.teamcode.code;

// Flywheel velocities at spots on the field, one table per shooter: where that shooter's exit was and the
// velocity that scored. Between spots the velocity is
// interpolated by position, so each shooter is set for wherever it is. Position matters, not just distance
// to the CELL: spots the same distance away needed different settings. The robot turns to aim both
// shooters at the CELL (helpers/AutoAimer), so there's no aim setting here.
//
// Only written for ONE quadrant: the blue half, LEFT CELL side (+X, +Y). The field is symmetric, so the
// same spots work in the other three quadrants: RIGHT side mirrors x, red rotates 180 degrees.
// toTableQuadrant does the conversion, so nothing here needs duplicating.
public class ShotTable {
    // TODO: every value here is an ESTIMATE for these shooters; tune each one with ShotTuner.
    // The first six spots are the ones tuned on the fixed (non-turret) shooters, moved to where pollen's exit
    // was for each shot. The rest fill in the drivers' shooting region (red field X -72 to -38, Y -72 to
    // 44.6, and its mirror images) from a fit of those six: velocity = 1294 + 6.2 ticks/s per inch from the
    // CELL. Those six were tuned with a hood, which the shooters don't have now. Nectar has the same
    // flywheel, so it started from the same values (now raised, see NECTAR).
    //
    // Copying from the ShotTuner screen: each shooter's "entry" line is a row for its table, in order
    // (already moved into this quadrant from either side of the HIVE).
    public static final ShotPoint[] POLLEN = {
            //            x      y      velocity
            new ShotPoint(57.6,  55.3,  1736),
            new ShotPoint(44.4,  37.4,  1547),
            new ShotPoint(50.8,  0.9,   1519),
            new ShotPoint(55.3,  -4.5,  1575),
            new ShotPoint(63.6,  -26.2, 1652),
            new ShotPoint(55.1,  -33.3, 1652),
            new ShotPoint(50.0,  30.0,  1542),
            new ShotPoint(40.0,  30.0,  1488),
            new ShotPoint(40.0,  50.0,  1575),
            new ShotPoint(52.0,  52.0,  1632),
            new ShotPoint(52.0,  -40.0, 1698),
            new ShotPoint(40.0,  -40.0, 1660),
            new ShotPoint(40.0,  -22.0, 1565),
            new ShotPoint(40.0,  -5.0,  1491),
    };

    // Each velocity here is the matching POLLEN one + 500 ticks/s: nectar needed a lot more speed on the
    // robot. Still estimates.
    public static final ShotPoint[] NECTAR = {
            //            x      y      velocity
            new ShotPoint(57.6,  55.3,  2236),
            new ShotPoint(44.4,  37.4,  2047),
            new ShotPoint(50.8,  0.9,   2019),
            new ShotPoint(55.3,  -4.5,  2075),
            new ShotPoint(63.6,  -26.2, 2152),
            new ShotPoint(55.1,  -33.3, 2152),
            new ShotPoint(50.0,  30.0,  2042),
            new ShotPoint(40.0,  30.0,  1988),
            new ShotPoint(40.0,  50.0,  2075),
            new ShotPoint(52.0,  52.0,  2132),
            new ShotPoint(52.0,  -40.0, 2198),
            new ShotPoint(40.0,  -40.0, 2160),
            new ShotPoint(40.0,  -22.0, 2065),
            new ShotPoint(40.0,  -5.0,  1991),
    };

    public static final class ShotPoint {
        public final double x, y;         // the shooter's exit, blue LEFT side quadrant (inches)
        public final double velocity;     // ticks/s

        public ShotPoint(double x, double y, double velocity) {
            this.x = x;
            this.y = y;
            this.velocity = velocity;
        }

        public FieldMap.Point position() {
            return new FieldMap.Point(x, y);
        }
    }

    // Flywheel velocity for a shooter at a field position, from that shooter's table: the inverse-distance-
    // squared average over the table's spots. Standing on a spot gives exactly its value, and in between
    // the closest spots count the most.
    public static double velocityAt(ShotPoint[] table, FieldMap.Point shooterPosition, boolean isRed) {
        FieldMap.Point p = toTableQuadrant(shooterPosition, isRed);
        double weightedSum = 0;
        double totalWeight = 0;
        for (ShotPoint spot : table) {
            double distance = spot.position().distanceTo(p);
            if (distance < 0.01) return spot.velocity;
            double weight = 1 / (distance * distance);
            weightedSum += weight * spot.velocity;
            totalWeight += weight;
        }
        return weightedSum / totalWeight;
    }

    // Field position -> the matching spot in the table's quadrant
    public static FieldMap.Point toTableQuadrant(FieldMap.Point fieldPoint, boolean isRed) {
        FieldMap.Point blue = FieldMap.forAlliance(fieldPoint, isRed);
        return new FieldMap.Point(Math.abs(blue.x), blue.y);
    }
}
