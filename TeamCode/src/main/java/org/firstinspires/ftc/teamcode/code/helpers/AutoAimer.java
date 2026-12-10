package org.firstinspires.ftc.teamcode.code.helpers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.FieldMap;
import org.firstinspires.ftc.teamcode.code.RobotHardware;
import org.firstinspires.ftc.teamcode.code.ShotTable;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.code.parts.Turret;

import java.util.function.Supplier;

// Aiming math, shared by TeleOp and Auto: which CELL to shoot at, where to turn each turret, how fast to
// spin each flywheel and where to put each hood. Field positions come from FieldMap, shooter settings from
// ShotTable.
//
// Each shooter is on its own turret and aims on its own, from where its turret is on the field; both fire
// into the same CELL at the same time.
@Config
public class AutoAimer {
    // How far inside the turrets' reach getShootingHeading keeps the CELL (degrees). Covers the turrets
    // sitting a few inches off the robot center, so they see the CELL at a slightly different angle.
    public static double reachMargin = 10;

    private final RobotHardware robot;
    private final Supplier<Pose2D> pose;
    private boolean isRed;

    // pose: where the robot is right now (driveTrain::getPosition in TeleOp, the follower in Auto)
    public AutoAimer(RobotHardware robot, Supplier<Pose2D> pose, boolean isRed) {
        this.robot = robot;
        this.pose = pose;
        this.isRed = isRed;
    }

    public void setRed(boolean isRed) {
        this.isRed = isRed;
    }

    // ---- target ------------------------------------------------------------------------------

    // The CELL to shoot at: the one on the robot's half of the field (the other one can't be scored from here)
    public FieldMap.TargetSide getActiveSide() {
        return FieldMap.forAlliance(robotPoint(), isRed).x > 0 ? FieldMap.LEFT : FieldMap.RIGHT;
    }

    // Field heading (degrees) from 'from' to the active CELL's aim point
    private double bearingToCell(FieldMap.Point from) {
        FieldMap.Point aim = FieldMap.forAlliance(getActiveSide().aimPoint(), isRed);
        return Math.toDegrees(Math.atan2(aim.y - from.y, aim.x - from.x));
    }

    private FieldMap.Point robotPoint() {
        Pose2D current = pose.get();
        return new FieldMap.Point(current.getX(DistanceUnit.INCH), current.getY(DistanceUnit.INCH));
    }

    // ---- turrets -----------------------------------------------------------------------------

    // Where a turret's axis is on the field right now
    public FieldMap.Point turretPosition(Turret turret) {
        Pose2D current = pose.get();
        double heading = current.getHeading(AngleUnit.RADIANS);
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        return new FieldMap.Point(
                current.getX(DistanceUnit.INCH) + turret.forwardOffset * cos - turret.leftOffset * sin,
                current.getY(DistanceUnit.INCH) + turret.forwardOffset * sin + turret.leftOffset * cos);
    }

    // A turret's position as a ShotTable entry (blue, LEFT quadrant), from any side of the field
    public FieldMap.Point getTablePosition(Turret turret) {
        return ShotTable.toTableQuadrant(turretPosition(turret), isRed);
    }

    // Turns a turret straight at the CELL plus aimOffset (degrees, counter-clockwise). One control step:
    // call every loop.
    public void aimTurret(Turret turret, double aimOffset) {
        double straightAtCell = bearingToCell(turretPosition(turret)) - pose.get().getHeading(AngleUnit.DEGREES);
        turret.aimAt(normalize(straightAtCell + aimOffset));
    }

    // ShotTable settings for where a turret is now
    public ShotTable.ShotPoint getShot(Turret turret, ShotTable.ShotPoint[] table) {
        return ShotTable.at(table, turretPosition(turret), isRed);
    }

    // Turns both turrets at the CELL and sets both flywheels and hoods, each from its ShotTable for where its
    // turret is. Each flywheel's velocity is raised (or lowered) by an offset in ticks/s. Call every loop:
    // the turrets are steered here.
    public void aim(double pollenOffset, double nectarOffset) {
        aim(robot.pollenTurret, robot.pollen, ShotTable.POLLEN, pollenOffset);
        // NECTAR: aim(robot.nectarTurret, robot.nectar, ShotTable.NECTAR, nectarOffset);
    }

    private void aim(Turret turret, Shooter shooter, ShotTable.ShotPoint[] table, double velocityOffset) {
        ShotTable.ShotPoint shot = getShot(turret, table);
        aimTurret(turret, shot.aimOffset);
        shooter.setVelocity(shot.velocity + velocityOffset);
        shooter.setHoodAngle(shot.hoodAngle);
    }

    // ---- heading -----------------------------------------------------------------------------

    // Robot heading to shoot from here, starting from 'heading': the same heading if the CELL is within the
    // turrets' reach, otherwise turned just enough to bring it in (it was behind the robot)
    public double getShootingHeading(double heading) {
        double cellAngle = normalize(bearingToCell(robotPoint()) - heading);
        double reachable = Range.clip(cellAngle, Turret.minAngle + reachMargin, Turret.maxAngle - reachMargin);
        return normalize(heading + cellAngle - reachable);
    }

    public static double normalize(double degrees) {
        double a = degrees;
        while (a > 180) a -= 360;
        while (a <= -180) a += 360;
        return a;
    }
}
