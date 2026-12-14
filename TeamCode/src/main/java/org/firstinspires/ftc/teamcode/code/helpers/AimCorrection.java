package org.firstinspires.ftc.teamcode.code.helpers;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.code.FieldMap;

import java.util.ArrayList;
import java.util.List;

// Aim changes the driver made by hand in TeleOp (degrees, counter-clockwise positive), each kept at the
// field spot where it was made and interpolated everywhere else the same way ShotTable interpolates
// velocities (inverse-distance-squared, exact on a spot). With one spot the change is the same everywhere,
// which is what a slipped turret belt needs; more spots fix aim that is off differently in different places.
// Field coordinates, not mirrored: a turned turret or robot is off the same way on every side of the field.
// Kept for one TeleOp run.
@Config
public class AimCorrection {
    // A change made closer than this (inches) to an earlier spot replaces that spot instead of adding one
    public static double spotRadius = 12;

    private final List<FieldMap.Point> spots = new ArrayList<>();
    private final List<Double> changes = new ArrayList<>();

    public double at(FieldMap.Point position) {
        double weightedSum = 0;
        double totalWeight = 0;
        for (int i = 0; i < spots.size(); i++) {
            double distance = spots.get(i).distanceTo(position);
            if (distance < 0.01) return changes.get(i);
            double weight = 1 / (distance * distance);
            weightedSum += weight * changes.get(i);
            totalWeight += weight;
        }
        return totalWeight == 0 ? 0 : weightedSum / totalWeight;
    }

    // Aim 'degrees' further than now at 'position': that spot then gets exactly what the driver sees plus
    // the step, and the rest of the field is interpolated around it
    public void nudge(FieldMap.Point position, double degrees) {
        double change = at(position) + degrees;
        int nearest = -1;
        for (int i = 0; i < spots.size(); i++) {
            double distance = spots.get(i).distanceTo(position);
            if (distance < spotRadius && (nearest < 0 || distance < spots.get(nearest).distanceTo(position))) {
                nearest = i;
            }
        }
        if (nearest >= 0) {
            spots.set(nearest, position);
            changes.set(nearest, change);
        } else {
            spots.add(position);
            changes.add(change);
        }
    }

    public int spotCount() {
        return spots.size();
    }
}
