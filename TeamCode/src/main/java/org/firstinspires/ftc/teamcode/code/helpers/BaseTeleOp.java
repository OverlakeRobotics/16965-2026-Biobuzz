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
import org.firstinspires.ftc.teamcode.code.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.system.FollowerOdometryModule;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;
import org.firstinspires.ftc.teamcode.system.PedroPathBuilder;

import java.util.ArrayList;
import java.util.List;

// All competition TeleOp logic. The OpModes in opmodes/TeleOps only pick the alliance and whether
// driving is field-centric or robot-centric.
//
// Controls (gamepad 1):
//   Sticks         drive
//   Y              turn in place to the aim heading for where the robot is (the ShotTable's tuned heading,
//                  interpolated), then hold that spot and heading; any stick cancels
//   LB / RB        drive to the LEFT / RIGHT CELL's corner shot spot (ShotTable presets) around the field
//                  elements, turn to shoot, then hold there; any stick cancels
//   Guide (center) drive back to the TeleOp start pose around the field elements, then hold there, so the
//                  OpMode can be stopped and re-inited from the same spot; any stick cancels
//   D-pad up/down  pollen target speed +/- velocityStep (hold LT: nectar instead), on top of the ShotTable
//   Hold RT        shoot: blockers open while aimed at the CELL; the intake feeds except while a flywheel
//                  is low
//   B              toggle intake + transfer
//   Hold A         reverse intake + transfer
//   X              toggle the flower mechanism open/closed (starts open)
// The flywheels and hoods are always set by the ShotTable for where the robot is, plus the D-pad offsets.
@Config
public abstract class BaseTeleOp extends OpMode {
    public static double driveVelocity = 2800;
    public static double positionP = 3;
    public static double stickDeadband = 0.05;
    public static double velocityStep = 50;      // ticks/s per D-pad press
    // Field-centric "forward" for BLUE (degrees): stick up drives toward -Y and stick right toward -X.
    // Red is this + 180 (stick up toward +Y, stick right toward +X).
    public static double blueFieldCentricOffset = -90;
    // Used when TeleOp is started without running Auto first, and where the guide button drives back to:
    // field center, facing your own HIVE half (blue faces blue; red is rotated, so it faces red)
    public static double defaultStartX = 0;
    public static double defaultStartY = 0;
    public static double defaultStartHeading = 90;

    protected RobotHardware robot;
    protected OdometryHolonomicDrivetrain driveTrain;   // the sticks
    protected Follower follower;                        // the buttons (Pedro), and the Pinpoint
    protected AutoAimer autoAimer;

    protected boolean routing = false;       // driving to / holding a preset or the start pose, or turning to / holding the aim heading
    protected boolean intakeOn = false;
    protected boolean shooting = false;
    // D-pad changes to the ShotTable velocities (ticks/s), kept for the rest of this TeleOp run
    protected double pollenOffset = 0;
    protected double nectarOffset = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    protected abstract boolean isRedAlliance();

    protected abstract boolean isFieldCentric();

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware(hardwareMap);
        // The follower owns the Pinpoint and the drivetrain reads the follower's pose, so the sticks and
        // Pedro always agree on where the robot is
        follower = Constants.create(hardwareMap);
        driveTrain = robot.createDrivetrain(new FollowerOdometryModule(follower));
        driveTrain.setPositionP(positionP);
        // Building the drivetrain changed the motors' brake setting behind the follower's back; this makes
        // the follower send its own again
        follower.drivetrain.stop();
        autoAimer = new AutoAimer(robot, driveTrain::getPosition, isRedAlliance());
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
        handleSpeedAdjust();
        handleShooting();
        if (!routing) driveTrain.drive();
        addTelemetry();
    }

    // LB/RB start a route to that side's corner shot spot, guide a route back to the start pose; Y turns in
    // place to the aim heading. Either way the robot then keeps holding that spot and heading (pushing back
    // if bumped) until any stick moves.
    protected void handleAiming() {
        if (gamepad1.leftBumperWasPressed()) {
            routeTo(autoAimer.getPresetPose(FieldMap.LEFT, ShotTable.LEFT_PRESET));
        } else if (gamepad1.rightBumperWasPressed()) {
            routeTo(autoAimer.getPresetPose(FieldMap.RIGHT, ShotTable.RIGHT_PRESET));
        } else if (gamepad1.guideWasPressed()) {
            routeTo(getDefaultStartPose());
        } else if (gamepad1.yWasPressed()) {
            alignToShot();
        }

        if (routing && sticksMoved()) {
            routing = false;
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

        if (isFieldCentric()) {
            double offset = blueFieldCentricOffset + (isRedAlliance() ? 180 : 0);
            driveTrain.setVelocityDriveFieldCentric(forward, strafe, turn, offset);
        } else {
            driveTrain.setVelocityDrive(forward, strafe, turn);
        }
    }

    protected void handleIntake() {
        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
        }
        if (gamepad1.xWasPressed()) {
            robot.flower.toggle();
        }
    }

    // D-pad up/down changes pollen's target speed; with LT held it changes nectar's instead
    protected void handleSpeedAdjust() {
        double change = 0;
        if (gamepad1.dpadUpWasPressed()) change += velocityStep;
        if (gamepad1.dpadDownWasPressed()) change -= velocityStep;
        if (change == 0) return;
        if (gamepad1.left_trigger > 0.3) {
            nectarOffset += change;
        } else {
            pollenOffset += change;
        }
    }

    // Flywheels and hoods are always set by the ShotTable for where the robot is (plus the D-pad offsets).
    // Holding RT shoots whenever ready; otherwise the intake does what B/A set.
    protected void handleShooting() {
        autoAimer.aimShooters(pollenOffset, nectarOffset);

        shooting = gamepad1.right_trigger > 0.3;
        if (shooting) {
            // Blockers stay open while aimed; the intake pauses whenever a flywheel is low
            boolean aimed = autoAimer.isHeadingOnTarget();
            if (aimed) {
                robot.openBlockers();
            } else {
                robot.closeBlockers();
            }
            if (aimed && !robot.pollen.isBelowSpeed() && !robot.nectar.isBelowSpeed()) {
                robot.intake.in();
            } else {
                robot.intake.stop();
            }
        } else {
            robot.closeBlockers();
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
        telemetry.addData("Drive", isFieldCentric() ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        telemetry.addData("Aim", !routing ? "MANUAL" : follower.following() ? "ROUTING" : "HOLDING");
        telemetry.addData("Target side", autoAimer.getActiveSide().name);
        telemetry.addData("Heading error", autoAimer.getHeadingError());
        telemetry.addData("Ready to shoot", autoAimer.readyToShoot());
        robot.pollen.addTelemetry(telemetry, "Pollen");
        robot.nectar.addTelemetry(telemetry, "Nectar");
        telemetry.addData("Speed offset", "Pollen %+.0f, Nectar %+.0f", pollenOffset, nectarOffset);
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
