package org.firstinspires.ftc.teamcode.code.helpers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.FieldMap;
import org.firstinspires.ftc.teamcode.code.RobotHardware;
import org.firstinspires.ftc.teamcode.code.ShotTable;
import org.firstinspires.ftc.teamcode.code.parts.Turret;

import java.util.function.Supplier;

// Aiming math, shared by TeleOp and Auto: which CELL to shoot at, where to turn each turret and how fast to
// spin each flywheel. Field positions come from FieldMap, flywheel velocities from ShotTable.
//
// Each shooter is on its own turret and aims on its own, straight at the CELL from where its turret's axis
// is on the field (RobotHardware has each axis's offset from the robot center); both fire into the same
// CELL at the same time.
@Config
public class AutoAimer {
    // How far from the ends of each turret's travel getShootingHeading keeps the CELL (degrees). Covers the
    // turrets sitting a few inches off the robot center, so they see the CELL at a slightly different angle,
    // and keeps the CELL off the ends, where a small move of the target means a full turn the other way.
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

    // Where on the field the turrets are aiming: the active CELL's aim point
    public FieldMap.Point getCellPoint() {
        return FieldMap.forAlliance(getActiveSide().aimPoint(), isRed);
    }

    // Field heading (degrees) from 'from' to the active CELL's aim point
    private double bearingToCell(FieldMap.Point from) {
        FieldMap.Point aim = getCellPoint();
        return Math.toDegrees(Math.atan2(aim.y - from.y, aim.x - from.x));
    }

    private FieldMap.Point robotPoint() {
        Pose2D current = pose.get();
        return new FieldMap.Point(current.getX(DistanceUnit.INCH), current.getY(DistanceUnit.INCH));
    }

    // Turret angle (the way it shoots: 0 = out the robot's left, counter-clockwise positive) that shoots
    // from 'from' straight at the CELL, with the robot at 'heading' (degrees)
    private double turretAngleToCell(FieldMap.Point from, double heading) {
        return normalize(bearingToCell(from) - heading - 90);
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

    // Turns each turret straight at the CELL from its own axis. One control step: call every loop.
    public void aimTurrets() {
        double heading = pose.get().getHeading(AngleUnit.DEGREES);
        robot.aimTurrets(turretAngleToCell(turretPosition(robot.pollenTurret), heading),
                turretAngleToCell(turretPosition(robot.nectarTurret), heading));
    }

    // The same line in TeleOp, Auto and ShotTuner: which CELL, and where the code has it on the field
    public void addTelemetry(Telemetry telemetry) {
        FieldMap.Point cell = getCellPoint();
        telemetry.addData("Target side", "%s, CELL at X %.1f, Y %.1f", getActiveSide().name, cell.x, cell.y);
    }

    // ShotTable velocity for where a turret is now
    public double getVelocity(Turret turret, ShotTable.ShotPoint[] table) {
        return ShotTable.velocityAt(table, turretPosition(turret), isRed);
    }

    // Turns both turrets at the CELL and sets both flywheels, each from its ShotTable for where its turret
    // is. Each flywheel's velocity is raised (or lowered) by an offset in ticks/s. Call every loop: the
    // turrets are steered here.
    public void aim(double pollenOffset, double nectarOffset) {
        aimTurrets();
        robot.setShooterVelocities(getVelocity(robot.pollenTurret, ShotTable.POLLEN) + pollenOffset,
                getVelocity(robot.nectarTurret, ShotTable.NECTAR) + nectarOffset);
    }

    // ---- heading -----------------------------------------------------------------------------

    // Robot heading to shoot from here, starting from 'heading': the same heading if the CELL is clear of
    // the ends of both turrets' travel (pollen's shoot out the robot's right, nectar's toward the back),
    // otherwise turned just enough to bring it clear
    public double getShootingHeading(double heading) {
        heading = awayFromEnds(robot.pollenTurret, heading);
        return normalize(awayFromEnds(robot.nectarTurret, heading));
    }

    private double awayFromEnds(Turret turret, double heading) {
        double cellAngle = turret.inTravel(turretAngleToCell(robotPoint(), heading));
        double reachable = Range.clip(cellAngle, turret.minAngle + reachMargin, turret.maxAngle - reachMargin);
        return heading + cellAngle - reachable;
    }

    public static double normalize(double degrees) {
        double a = degrees;
        while (a > 180) a -= 360;
        while (a <= -180) a += 360;
        return a;
    }
}
