package org.firstinspires.ftc.teamcode.code.helpers;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.FieldMap;
import org.firstinspires.ftc.teamcode.code.RobotHardware;
import org.firstinspires.ftc.teamcode.code.ShotTable;

import java.util.function.Supplier;

// Aiming math, shared by TeleOp and Auto: which CELL to shoot at, which way the robot faces and how fast to
// spin each flywheel. Field positions come from FieldMap, flywheel velocities from ShotTable.
//
// Both shooters are fixed, shooting straight out the robot's LEFT, so the robot turns to aim them. Both
// fire into the same CELL at the same time. In the turret TeleOps (robot.pollenTurret isn't null) pollen is
// on a turret that aims itself, and the robot turns to aim nectar alone.
@Config
public class AutoAimer {
    // How close the robot's heading has to be to the aim heading to shoot (degrees)
    public static double headingTolerance = 3;
    // The point on the robot that's aimed at the CELL, inches in front of the robot center: halfway
    // between the two exits. They shoot side by side, 8.4 in apart, so each lands 4.2 in to its own side
    // of the aim point. With pollen on its turret it's the nectar exit.
    private double aimForwardOffset() {
        if (robot.pollenTurret != null) return RobotHardware.NECTAR_FORWARD_OFFSET;
        return (RobotHardware.POLLEN_FORWARD_OFFSET + RobotHardware.NECTAR_FORWARD_OFFSET) / 2;
    }
    // How far the aim point moves toward -Y (inches) while the robot is on the -X half of the field. Seen
    // on the robot (red): shots from the +X half were fine, shots from the -X half landed too far toward
    // +Y (the blue HIVE). The CAD exits match the offsets above and the aiming math is the same on both
    // halves, so this isn't the shooter spacing: it's a correction for the robot, not geometry.
    // TODO: tune on the field, then find the cause (pod offsets, or the shooters not pointing straight left).
    // 3 is the most that keeps the outer NECTAR inside the CELL: the opening is 20 in wide, the shots land
    // 4.2 in each side of the aim point and a NECTAR is 3.6 in across, which leaves 4 in.
    public static double minusXSideAimShift = 3;

    // The driver's aim changes by hand (TeleOp D-pad; empty in Auto), keyed on where the robot center is:
    // added to the aim heading (the fixed shooters) and to the pollen turret's angle
    public final AimCorrection headingCorrection = new AimCorrection();
    public final AimCorrection pollenTurretCorrection = new AimCorrection();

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
        return FieldMap.forAlliance(robotCenter(), isRed).x > 0 ? FieldMap.LEFT : FieldMap.RIGHT;
    }

    // Where on the field the shooters are aiming: the active CELL's aim point, moved by minusXSideAimShift
    // on the -X half (field coordinates, the same half for both alliances)
    public FieldMap.Point getCellPoint() {
        FieldMap.Point cell = FieldMap.forAlliance(getActiveSide().aimPoint(), isRed);
        return cell.x < 0 ? new FieldMap.Point(cell.x, cell.y - minusXSideAimShift) : cell;
    }

    // Field heading (degrees) from 'from' to the active CELL's aim point
    private double bearingToCell(FieldMap.Point from) {
        FieldMap.Point aim = getCellPoint();
        return Math.toDegrees(Math.atan2(aim.y - from.y, aim.x - from.x));
    }

    // Where a point on the robot (inches forward and left of the robot center) is on the field right now
    private FieldMap.Point pointOnRobot(double forward, double left) {
        Pose2D current = pose.get();
        double heading = current.getHeading(AngleUnit.RADIANS);
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        return new FieldMap.Point(
                current.getX(DistanceUnit.INCH) + forward * cos - left * sin,
                current.getY(DistanceUnit.INCH) + forward * sin + left * cos);
    }

    public FieldMap.Point robotCenter() {
        return pointOnRobot(0, 0);
    }

    // Where each shooter's ball leaves the robot
    public FieldMap.Point pollenPosition() {
        return pointOnRobot(RobotHardware.POLLEN_FORWARD_OFFSET, 0);
    }

    public FieldMap.Point nectarPosition() {
        return pointOnRobot(RobotHardware.NECTAR_FORWARD_OFFSET, 0);
    }

    // A field position as a ShotTable entry (blue, LEFT quadrant), from any side of the field
    public FieldMap.Point getTablePosition(FieldMap.Point position) {
        return ShotTable.toTableQuadrant(position, isRed);
    }

    // ---- heading -----------------------------------------------------------------------------

    // Robot heading (degrees) that shoots at the CELL from where the robot is: the line straight out the
    // robot's left from the aim point (aimForwardOffset) passes through the CELL. With the aim point at
    // the robot center this would be the bearing to the CELL - 90. Since it sits in front of the center,
    // the robot turns a little further counter-clockwise. Plus the driver's change for this spot.
    public double getAimHeading() {
        FieldMap.Point center = robotCenter();
        double distance = Math.max(center.distanceTo(getCellPoint()), 1e-6);
        double ratio = Math.min(1, aimForwardOffset() / distance);
        return normalize(bearingToCell(center) - Math.toDegrees(Math.acos(ratio))
                + headingCorrection.at(center));
    }

    public double getHeadingError() {
        return normalize(getAimHeading() - pose.get().getHeading(AngleUnit.DEGREES));
    }

    public boolean isHeadingOnTarget() {
        return Math.abs(getHeadingError()) <= headingTolerance;
    }

    // ---- shot settings -----------------------------------------------------------------------

    // ShotTable velocity for where each shooter's exit is now
    public double getPollenVelocity() {
        return ShotTable.velocityAt(ShotTable.POLLEN, pollenPosition(), isRed);
    }

    public double getNectarVelocity() {
        return ShotTable.velocityAt(ShotTable.NECTAR, nectarPosition(), isRed);
    }

    // Sets both flywheels, each from its ShotTable for where its exit is. Call every loop: with pollen on
    // its turret, this also steers the turret straight at the CELL from its own axis, plus the driver's
    // change for this spot (Turret angles: 0 = shooting out the robot's left, counter-clockwise positive).
    public void aimShooters() {
        if (robot.pollenTurret != null) {
            double heading = pose.get().getHeading(AngleUnit.DEGREES);
            robot.pollenTurret.turnTo(bearingToCell(pollenPosition()) - heading - 90
                    + pollenTurretCorrection.at(robotCenter()));
        }
        robot.setShooterVelocities(getPollenVelocity(), getNectarVelocity());
    }

    // ---- ready -------------------------------------------------------------------------------

    // THE shooting rule. Both shooters fixed: the robot turned to the CELL and both flywheels at speed.
    // Pollen on its turret: the turret on the CELL and both flywheels at speed, whichever way the robot
    // faces, so pollen can score while nectar isn't lined up (the nectar fired then misses).
    public boolean readyToShoot() {
        return (robot.pollenTurret != null || isHeadingOnTarget()) && robot.shootersReady();
    }

    // The same lines in TeleOp, Auto and ShotTuner: which CELL and where the code has it on the field, how
    // far the robot is from the aim heading, and the same readiness the shooting code acts on
    public void addTelemetry(Telemetry telemetry) {
        FieldMap.Point cell = getCellPoint();
        telemetry.addData("Target side", "%s, CELL at X %.1f, Y %.1f", getActiveSide().name, cell.x, cell.y);
        telemetry.addData("Heading error", getHeadingError());
        telemetry.addData("Ready to shoot", readyToShoot());
        if (!isHeadingOnTarget()) {
            telemetry.addLine("ROBOT NOT TURNED TO THE CELL");
        }
    }

    public static double normalize(double degrees) {
        double a = degrees;
        while (a > 180) a -= 360;
        while (a <= -180) a += 360;
        return a;
    }
}
