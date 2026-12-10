package org.firstinspires.ftc.teamcode.code.helpers;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.FieldMap;
import org.firstinspires.ftc.teamcode.code.RobotHardware;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

// All competition TeleOp logic. The OpModes in opmodes/TeleOps only pick the alliance and whether
// driving is field-centric or robot-centric.
//
// Controls (gamepad 1):
//   Sticks         drive
//   Y              hold this spot and heading (turning only if the CELL is behind the robot, out of the
//                  turrets' reach); any stick cancels
//   Start + Back   (pressed together once) drive back to the TeleOp start pose around the field elements, then hold
//                  there, so the OpMode can be stopped and re-inited from the same spot; any stick cancels
//   D-pad up/down  pollen target speed +/- velocityStep (hold LT: nectar instead), on top of the ShotTable
//   Hold RT        shoot: the blocker opens and the intake feeds only while ready (both turrets on the CELL,
//                  both flywheel speeds and both hood angles right for where each turret is)
//   B              toggle intake + transfer
//   Hold A         reverse intake + transfer
//   X              toggle the flower mechanism open/closed (starts open)
// The turrets always point at the CELL, and the flywheels and hoods are always set by the ShotTable for
// where each turret is, plus the D-pad offsets.
@Config
public abstract class BaseTeleOp extends OpMode {
    public static double driveVelocity = 2800;
    public static double routeVelocity = 2800;
    public static double routeTolerance = 4;     // inches; how close to a waypoint before moving to the next
    public static double positionP = 3;
    public static double stickDeadband = 0.05;
    public static double velocityStep = 50;      // ticks/s per D-pad press
    // Field-centric "forward" for BLUE (degrees): stick up drives toward -Y and stick right toward -X.
    // Red is this + 180 (stick up toward +Y, stick right toward +X).
    public static double blueFieldCentricOffset = -90;
    // Used when TeleOp is started without running Auto first, and where Start + Back drives back to:
    // field center, facing your own HIVE half (blue faces blue; red is rotated, so it faces red)
    public static double defaultStartX = 0;
    public static double defaultStartY = 0;
    public static double defaultStartHeading = 90;

    protected RobotHardware robot;
    protected OdometryHolonomicDrivetrain driveTrain;
    protected AutoAimer autoAimer;
    // LIMELIGHT: protected BallCounter ballCounter;

    protected boolean routing = false;       // driving to / holding the start pose, or holding the shooting spot
    protected boolean intakeOn = false;
    protected boolean shooting = false;
    // D-pad changes to the ShotTable velocities (ticks/s), kept for the rest of this TeleOp run
    protected double pollenOffset = 0;
    protected double nectarOffset = 0;

    protected abstract boolean isRedAlliance();

    protected abstract boolean isFieldCentric();

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware(hardwareMap);
        driveTrain = robot.createDrivetrain();
        driveTrain.setPositionP(positionP);
        autoAimer = new AutoAimer(robot, driveTrain::getPosition, isRedAlliance());
        // LIMELIGHT: ballCounter = new BallCounter(robot);
        // After Auto the turrets are wherever Auto left them, and the hub kept their encoder counts.
        // Otherwise they must be pointed straight forward now. The ball counts carry on from Auto the same way.
        if (BaseAuto.lastPose == null) {
            robot.zeroTurrets();
            // LIMELIGHT: BallCounter.reset();
        }
    }

    @Override
    public void start() {
        driveTrain.setPosition(BaseAuto.lastPose != null ? BaseAuto.lastPose : getDefaultStartPose());
        // Use the Auto pose once; a second TeleOp run without Auto should fall back to the default
        BaseAuto.lastPose = null;
    }

    @Override
    public void loop() {
        driveTrain.updatePosition();
        handleAiming();
        handleDrive();
        handleIntake();
        handleSpeedAdjust();
        handleShooting();
        // LIMELIGHT: ballCounter.update();
        driveTrain.drive();
        addTelemetry();
    }

    // Start + Back starts a route back to the start pose; Y holds the spot the robot is on. Either way the
    // robot then keeps holding that spot and heading (pushing back if bumped) until any stick moves.
    protected void handleAiming() {
        // Both press flags are read every loop so neither is left over from an earlier press. The route
        // starts once, on whichever button completes the pair, in either order, and keeps going after both
        // are let go (only a stick stops it); holding them doesn't restart it.
        boolean startPressed = gamepad1.startWasPressed();
        boolean backPressed = gamepad1.backWasPressed();
        if ((startPressed || backPressed) && gamepad1.start && gamepad1.back) {
            routeTo(getDefaultStartPose());
        } else if (gamepad1.yWasPressed()) {
            holdForShot();
        }

        if (routing && sticksMoved()) {
            routing = false;
        }
    }

    private void routeTo(Pose2D target) {
        driveTrain.setVelocity((int) routeVelocity);
        driveTrain.setTolerance(routeTolerance);
        driveTrain.setPositionDrive(FieldMap.routeTo(driveTrain.getPosition(), target));
        routing = true;
    }

    // The turrets do the aiming, so the robot only turns if the CELL is out of their reach. It stays where
    // the driver put it, even next to a wall or the HIVE, so this doesn't route (routing would first move
    // it away from anything close).
    private void holdForShot() {
        Pose2D current = driveTrain.getPosition();
        driveTrain.setVelocity((int) routeVelocity);
        driveTrain.setPositionDrive(new Pose2D(DistanceUnit.INCH, current.getX(DistanceUnit.INCH),
                current.getY(DistanceUnit.INCH), AngleUnit.DEGREES,
                autoAimer.getShootingHeading(current.getHeading(AngleUnit.DEGREES))));
        routing = true;
    }

    private Pose2D getDefaultStartPose() {
        return FieldMap.forAlliance(new Pose2D(DistanceUnit.INCH, defaultStartX, defaultStartY,
                AngleUnit.DEGREES, defaultStartHeading), isRedAlliance());
    }

    protected void handleDrive() {
        if (routing) return;   // the drivetrain is following the route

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
        // FLOWER: if (gamepad1.xWasPressed()) {
        // FLOWER:     robot.flower.toggle();
        // FLOWER: }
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

    // Turrets always aim, and flywheels and hoods are always set by the ShotTable for where each turret is
    // (plus the D-pad offsets). Holding RT shoots whenever ready; otherwise the intake does what B/A set.
    protected void handleShooting() {
        autoAimer.aim(pollenOffset, nectarOffset);

        shooting = gamepad1.right_trigger > 0.3;
        if (shooting) {
            if (robot.shootersReady()) {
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
        telemetry.addData("Drive", isFieldCentric() ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        telemetry.addData("Aim", !routing ? "MANUAL" : driveTrain.isDriving() ? "ROUTING" : "HOLDING");
        telemetry.addData("Target side", autoAimer.getActiveSide().name);
        telemetry.addData("Ready to shoot", robot.shootersReady());
        // LIMELIGHT: ballCounter.addTelemetry(telemetry);
        robot.pollenTurret.addTelemetry(telemetry, "Pollen");
        // NECTAR: robot.nectarTurret.addTelemetry(telemetry, "Nectar");
        robot.pollen.addTelemetry(telemetry, "Pollen");
        // NECTAR: robot.nectar.addTelemetry(telemetry, "Nectar");
        telemetry.addData("Speed offset", "Pollen %+.0f, Nectar %+.0f", pollenOffset, nectarOffset);
        telemetry.addData("Intake", gamepad1.a ? "REVERSE" : intakeOn ? "IN" : "OFF");
        // FLOWER: telemetry.addData("Flower", robot.flower.isOpen() ? "OPEN" : "CLOSED");
        telemetry.update();
    }

    private boolean sticksMoved() {
        return Math.abs(gamepad1.left_stick_x) > stickDeadband
                || Math.abs(gamepad1.left_stick_y) > stickDeadband
                || Math.abs(gamepad1.right_stick_x) > stickDeadband;
    }
}
