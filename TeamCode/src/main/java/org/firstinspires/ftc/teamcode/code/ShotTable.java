package org.firstinspires.ftc.teamcode.code;

import java.util.function.ToDoubleFunction;

// Shooter settings at spots on the field, one table per shooter: where that shooter's turret was, how far
// the turret was turned from straight at the CELL, the flywheel velocity and the hood angle. Between spots
// every setting is interpolated by position, so each shooter is set for wherever its turret is. Position
// matters, not just distance to the CELL: spots the same distance away needed different settings.
//
// Only written for ONE quadrant: the blue half, LEFT CELL side (+X, +Y). The field is symmetric, so the
// same spots work in the other three quadrants: RIGHT side mirrors x, red rotates 180 degrees.
// toTableQuadrant does the conversion, so nothing here needs duplicating.
public class ShotTable {
    // TODO: every value here is an ESTIMATE for the turret shooters; tune each one with ShotTuner.
    // The first six spots are the ones tuned on the fixed (non-turret) shooters, moved to where pollen's exit
    // was for each shot, with the robot heading that scored turned into a turret aim offset. The rest fill
    // in the drivers' shooting region (red field X -72 to -38, Y -72 to 44.6, and its mirror images) from a
    // fit of those six: velocity = 1294 + 6.2 ticks/s per inch from the CELL, hood 19.2 degrees out to 46 in
    // and 16.2 from 60 in (the two angles the tuned spots used), aim offset interpolated from the tuned spots.
    // Nectar has the same flywheel and hood, so it starts from the same values; its hood can't go below
    // 17.04 degrees (servo position 0).
    //
    // Copying from the ShotTuner screen: each shooter's "entry" line is a row for its table, in order
    // (already moved into this quadrant from either side of the HIVE).
    public static final ShotPoint[] POLLEN = {
            //            x      y      aim     velocity  hood
            new ShotPoint(57.6,  55.3,  11.0,   1736,     16.2),
            new ShotPoint(44.4,  37.4,  0.3,    1547,     19.2),
            new ShotPoint(50.8,  0.9,   -14.2,  1519,     19.2),
            new ShotPoint(55.3,  -4.5,  -4.1,   1575,     19.2),
            new ShotPoint(63.6,  -26.2, 2.7,    1652,     16.2),
            new ShotPoint(55.1,  -33.3, 10.2,   1652,     16.2),
            new ShotPoint(50.0,  30.0,  0.1,    1542,     19.2),
            new ShotPoint(40.0,  30.0,  0.1,    1488,     19.2),
            new ShotPoint(40.0,  50.0,  3.0,    1575,     19.2),
            new ShotPoint(52.0,  52.0,  9.1,    1632,     17.3),
            new ShotPoint(52.0,  -40.0, 8.0,    1698,     16.2),
            new ShotPoint(40.0,  -40.0, 4.9,    1660,     16.4),
            new ShotPoint(40.0,  -22.0, 0.7,    1565,     19.2),
            new ShotPoint(40.0,  -5.0,  -7.0,   1491,     19.2),
    };

    public static final ShotPoint[] NECTAR = {
            //            x      y      aim     velocity  hood
            new ShotPoint(57.6,  55.3,  11.0,   1736,     17.04),
            new ShotPoint(44.4,  37.4,  0.3,    1547,     19.2),
            new ShotPoint(50.8,  0.9,   -14.2,  1519,     19.2),
            new ShotPoint(55.3,  -4.5,  -4.1,   1575,     19.2),
            new ShotPoint(63.6,  -26.2, 2.7,    1652,     17.04),
            new ShotPoint(55.1,  -33.3, 10.2,   1652,     17.04),
            new ShotPoint(50.0,  30.0,  0.1,    1542,     19.2),
            new ShotPoint(40.0,  30.0,  0.1,    1488,     19.2),
            new ShotPoint(40.0,  50.0,  3.0,    1575,     19.2),
            new ShotPoint(52.0,  52.0,  9.1,    1632,     17.3),
            new ShotPoint(52.0,  -40.0, 8.0,    1698,     17.04),
            new ShotPoint(40.0,  -40.0, 4.9,    1660,     17.04),
            new ShotPoint(40.0,  -22.0, 0.7,    1565,     19.2),
            new ShotPoint(40.0,  -5.0,  -7.0,   1491,     19.2),
    };

    public static final class ShotPoint {
        public final double x, y;         // the turret's axis, blue LEFT side quadrant (inches)
        // How far the turret is turned from pointing straight at the CELL (degrees, counter-clockwise
        // positive). Same sign on the RIGHT side: like the old heading offset, it comes from the shooter
        // (how the ball leaves it), not the field.
        public final double aimOffset;
        public final double velocity;     // ticks/s
        public final double hoodAngle;    // degrees

        public ShotPoint(double x, double y, double aimOffset, double velocity, double hoodAngle) {
            this.x = x;
            this.y = y;
            this.aimOffset = aimOffset;
            this.velocity = velocity;
            this.hoodAngle = hoodAngle;
        }

        public FieldMap.Point position() {
            return new FieldMap.Point(x, y);
        }
    }

    // Settings for a turret at a field position, from that shooter's table
    public static ShotPoint at(ShotPoint[] table, FieldMap.Point turretPosition, boolean isRed) {
        FieldMap.Point p = toTableQuadrant(turretPosition, isRed);
        return new ShotPoint(p.x, p.y,
                interpolate(table, p, spot -> spot.aimOffset),
                interpolate(table, p, spot -> spot.velocity),
                interpolate(table, p, spot -> spot.hoodAngle));
    }

    // Inverse-distance-squared average of one setting over the table's spots: standing on a spot gives
    // exactly its value, and in between the closest spots count the most
    private static double interpolate(ShotPoint[] table, FieldMap.Point p, ToDoubleFunction<ShotPoint> setting) {
        double weightedSum = 0;
        double totalWeight = 0;
        for (ShotPoint spot : table) {
            double value = setting.applyAsDouble(spot);
            double distance = spot.position().distanceTo(p);
            if (distance < 0.01) return value;
            double weight = 1 / (distance * distance);
            weightedSum += weight * value;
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
