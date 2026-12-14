package org.firstinspires.ftc.teamcode.code.helpers;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.FieldMap;
import org.firstinspires.ftc.teamcode.code.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.system.FollowerOdometryModule;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;
import org.firstinspires.ftc.teamcode.system.PedroPathBuilder;

import java.util.ArrayList;
import java.util.List;

// All competition TeleOp logic. The OpModes in opmodes/TeleOps only pick the alliance and whether pollen
// is on its turret. Driving is robot-centric.
//
// Controls (gamepad 1):
//   Sticks         drive
//   Y              turn so the robot's left (where both shooters shoot) faces the CELL and hold this spot;
//                  any stick cancels
//   Guide (center) drive back to the TeleOp start pose around the field elements, then hold there, so the
//                  OpMode can be stopped and re-inited from the same spot; any stick cancels
//   D-pad up/down  aim the robot (so nectar, and pollen when it's fixed) aimStep counter-clockwise /
//                  clockwise (seen from above) at this spot; turns now if Y is holding
//   D-pad L/R      aim the pollen turret aimStep counter-clockwise / clockwise at this spot (turret only)
//                  Each D-pad change is kept where it was made, and the rest of the field is interpolated
//                  around it (AimCorrection), so a slipped turret belt is fixed everywhere
//   Hold RT        shoot: the blocker opens and the intake feeds only while ready
//                  (AutoAimer.readyToShoot: robot turned to the CELL and flywheels at speed)
//   B              toggle intake + transfer
//   Hold A         reverse intake + transfer
//   X              toggle the flower mechanism open/closed (starts open)
// The flywheels are always set by the ShotTable for where each shooter is.
@Config
public abstract class BaseTeleOp extends OpMode {
    public static double driveVelocity = 2800;
    public static double positionP = 3;
    public static double stickDeadband = 0.05;
    public static double aimStep = 1;            // degrees per D-pad press
    // Used when TeleOp is started without running Auto first, and where the guide button drives back to:
    // field center, facing your own HIVE half (blue faces blue; red is rotated, so it faces red)
    public static double defaultStartX = 0;
    public static double defaultStartY = 0;
    public static double defaultStartHeading = 90;

    protected RobotHardware robot;
    protected OdometryHolonomicDrivetrain driveTrain;   // the sticks
    protected Follower follower;                        // the buttons (Pedro), and the Pinpoint
    protected AutoAimer autoAimer;
    // LIMELIGHT: protected BallCounter ballCounter;

    protected boolean routing = false;       // driving to / holding the start pose, or turned and holding to shoot
    protected boolean holdingAim = false;    // routing because Y turned the robot to shoot
    protected boolean intakeOn = false;
    protected boolean shooting = false;
    private final ElapsedTime loopTimer = new ElapsedTime();

    protected abstract boolean isRedAlliance();

    // Pollen on its turret, which aims itself, instead of fixed. The turret must be shooting out the
    // robot's front (toward the intake) at init.
    protected boolean pollenOnTurret() {
        return false;
    }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware(hardwareMap, pollenOnTurret());
        // The follower owns the Pinpoint and the drivetrain reads the follower's pose, so the sticks and
        // Pedro always agree on where the robot is
        follower = Constants.create(hardwareMap);
        driveTrain = robot.createDrivetrain(new FollowerOdometryModule(follower));
        driveTrain.setPositionP(positionP);
        // Building the drivetrain changed the motors' brake setting behind the follower's back; this makes
        // the follower send its own again
        follower.drivetrain.stop();
        autoAimer = new AutoAimer(robot, driveTrain::getPosition, isRedAlliance());
        // LIMELIGHT: ballCounter = new BallCounter(robot);
        // LIMELIGHT: The ball counts carry on from Auto
        // LIMELIGHT: if (BaseAuto.lastPose == null) BallCounter.reset();
    }

    @Override
    public void start() {
        driveTrain.setPosition(BaseAuto.lastPose != null ? BaseAuto.lastPose : getDefaultStartPose());
        // Use the Auto pose once; a second TeleOp run without Auto should fall back to the default
        BaseAuto.lastPose = null;
    }

    @Override
    public void loop() {
        double loopSeconds = loopTimer.seconds();
        loopTimer.reset();
        // While Pedro drives, the follower reads the Pinpoint and runs the motors. Otherwise only the
        // Pinpoint is read: an idle follower would zero the motors under the sticks every loop.
        if (routing) {
            follower.update(loopSeconds);
        } else {
            follower.localizer.update();
        }
        driveTrain.updatePosition();
        handleAiming();
        handleDrive();
        handleIntake();
        handleAimAdjust();
        handleShooting();
        // LIMELIGHT: ballCounter.update();
        if (!routing) driveTrain.drive();
        addTelemetry();
    }

    // Guide starts a route back to the start pose; Y turns the robot to shoot from where it is. Either way
    // the robot then keeps holding that spot and heading (pushing back if bumped) until any stick moves.
    protected void handleAiming() {
        if (gamepad1.guideWasPressed()) {
            routeTo(getDefaultStartPose());
        } else if (gamepad1.yWasPressed()) {
            alignToShot();
        }

        if (routing && sticksMoved()) {
            routing = false;
            holdingAim = false;
            // Zero power through the follower, so what it remembers sending matches the motors the next
            // time it drives; the drivetrain takes them back in handleDrive
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    // Pedro follows the route FieldMap picks: a straight path between each pair of waypoints, turning
    // evenly along it from one waypoint's heading to the next, and holds the last one.
    private void routeTo(Pose2D target) {
        List<Pose> poses = new ArrayList<>();
        poses.add(follower.pose());
        for (Pose2D waypoint : FieldMap.routeTo(driveTrain.getPosition(), target)) {
            Pose last = poses.get(poses.size() - 1);
            Pose next = new Pose(waypoint.getX(DistanceUnit.INCH), waypoint.getY(DistanceUnit.INCH),
                    waypoint.getHeading(AngleUnit.RADIANS));
            if (last.distance(next) < PedroPathBuilder.MIN_SEGMENT_LENGTH_IN) {
                // Too short to follow as a path: the same spot, so only its heading matters
                poses.set(poses.size() - 1, last.withHeading(next.heading()));
            } else {
                poses.add(next);
            }
        }

        if (poses.size() == 1) {
            follower.hold(poses.get(0));   // already there: just turn
        } else {
            Path[] legs = new Path[poses.size() - 1];
            for (int i = 0; i < legs.length; i++) {
                Pose from = poses.get(i);
                Pose to = poses.get(i + 1);
                legs[i] = Paths.line(from, to).linear(from.heading(), to.heading());
            }
            follower.follow(legs.length == 1 ? legs[0] : Paths.path(legs));
        }
        holdingAim = false;
        startRouting();
    }

    // Pedro was tuned driving the motors with plain power; the drivetrain's velocity and position modes
    // would turn that power into a speed target
    private void startRouting() {
        if (routing) return;   // the follower already has the motors
        driveTrain.releaseMotors();
        routing = true;
    }

    // Only turns: the robot stays where the driver put it, even next to a wall or the HIVE, so this
    // doesn't route (routing would first move it away from anything close)
    private void alignToShot() {
        follower.hold(follower.pose().withHeading(Math.toRadians(autoAimer.getAimHeading())));
        startRouting();
        holdingAim = true;
    }

    private Pose2D getDefaultStartPose() {
        return FieldMap.forAlliance(new Pose2D(DistanceUnit.INCH, defaultStartX, defaultStartY,
                AngleUnit.DEGREES, defaultStartHeading), isRedAlliance());
    }

    protected void handleDrive() {
        if (routing) return;   // Pedro is driving

        double forward = -gamepad1.left_stick_y * driveVelocity;
        double strafe = -gamepad1.left_stick_x * driveVelocity;
        double turn = -gamepad1.right_stick_x * driveVelocity;

        driveTrain.setVelocityDrive(forward, strafe, turn);
    }

    protected void handleIntake() {
        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
        }
        if (gamepad1.xWasPressed()) {
            robot.flower.toggle();
        }
    }

    // D-pad up/down changes the robot's aim heading, left/right the pollen turret's angle, both at the spot
    // the robot is on (see AimCorrection)
    protected void handleAimAdjust() {
        double headingChange = 0;
        if (gamepad1.dpadUpWasPressed()) headingChange += aimStep;
        if (gamepad1.dpadDownWasPressed()) headingChange -= aimStep;
        if (headingChange != 0) {
            autoAimer.headingCorrection.nudge(autoAimer.robotCenter(), headingChange);
            if (holdingAim) alignToShot();   // hold the new heading
        }

        if (robot.pollenTurret == null) return;
        double turretChange = 0;
        if (gamepad1.dpadLeftWasPressed()) turretChange += aimStep;
        if (gamepad1.dpadRightWasPressed()) turretChange -= aimStep;
        if (turretChange != 0) {
            autoAimer.pollenTurretCorrection.nudge(autoAimer.robotCenter(), turretChange);
        }
    }

    // Flywheels are always set by the ShotTable for where each shooter is. Holding RT shoots whenever
    // ready; otherwise the intake does what B/A set.
    protected void handleShooting() {
        autoAimer.aimShooters();

        shooting = gamepad1.right_trigger > 0.3;
        if (shooting) {
            if (autoAimer.readyToShoot()) {
                robot.blocker.open();
                robot.intake.in();
            } else {
                robot.blocker.close();
                robot.intake.stop();
            }
        } else {
            robot.blocker.close();
            if (gamepad1.a) {
                robot.intake.reverse();
            } else if (intakeOn) {
                robot.intake.in();
            } else {
                robot.intake.stop();
            }
        }
    }

    protected void addTelemetry() {
        Pose2D pose = driveTrain.getPosition();
        telemetry.addData("Runtime (s)", "%.1f", getRuntime());   // keeps counting while telemetry is live
        telemetry.addData("Position", "X: %.1f, Y: %.1f, H: %.1f",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Aim", !routing ? "MANUAL" : follower.following() ? "ROUTING" : "HOLDING");
        autoAimer.addTelemetry(telemetry);
        robot.addShooterTelemetry(telemetry);
        // LIMELIGHT: ballCounter.addTelemetry(telemetry);
        FieldMap.Point center = autoAimer.robotCenter();
        telemetry.addData("Robot aim change here", "%+.1f deg (%d spots)",
                autoAimer.headingCorrection.at(center), autoAimer.headingCorrection.spotCount());
        if (robot.pollenTurret != null) {
            telemetry.addData("Pollen turret aim change here", "%+.1f deg (%d spots)",
                    autoAimer.pollenTurretCorrection.at(center), autoAimer.pollenTurretCorrection.spotCount());
        }
        telemetry.addData("Intake", gamepad1.a ? "REVERSE" : intakeOn ? "IN" : "OFF");
        telemetry.addData("Flower", robot.flower.isOpen() ? "OPEN" : "CLOSED");
        telemetry.update();
    }

    private boolean sticksMoved() {
        return Math.abs(gamepad1.left_stick_x) > stickDeadband
                || Math.abs(gamepad1.left_stick_y) > stickDeadband
                || Math.abs(gamepad1.right_stick_x) > stickDeadband;
    }
}
