package org.firstinspires.ftc.teamcode.code.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.RobotHardware;
// LIMELIGHT: import org.firstinspires.ftc.teamcode.code.helpers.BallCounter;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

// Runs every part of the robot by hand to check it works: nothing automatic (no aiming, no ShotTable, no
// waiting for the shooters to be ready). Zeroes the turrets at init, so put both in their default position (shooting out the robot's left) first.
// The turrets are turned at a fixed power here, NOT through TurretPlanner, so nothing stops them hitting
// each other: turn one at a time and watch them. Driving is commented out ("DRIVE:") until the Pinpoint and
// drive motors are in the robot config.
//
// Telemetry shows how many balls the robot holds (BallCounter: in and out through the intake from the
// Limelight, out through a shooter from the flywheel current), starting from 0 at init, and what the
// camera sees under the intake right now.
//
// Controls (gamepad 1):
//   Sticks             drive (robot-centric)
//   D-pad left/right   hold to turn the pollen turret left (CCW) / right at turretPower
//   LB / RB            hold to turn the nectar turret left (CCW) / right at turretPower
//   D-pad up/down      both flywheels' speed +/- flywheelStep ticks/s (0 to Shooter.MAX_VELOCITY), starts at 0
//   Hold RT            open the blocker and feed (same as TeleOp, but without waiting until ready)
//   B                  toggle intake + transfer (same as TeleOp)
//   Hold A             reverse intake + transfer (same as TeleOp)
//   X                  toggle the flower open/closed (same as TeleOp)
@Config
@TeleOp(name = "Robot Tester", group = "TeleOp")
public class RobotTester extends OpMode {
    public static double driveVelocity = 2800;
    public static double turretPower = 0.3;
    public static double flywheelStep = 100;   // ticks/s per press

    private RobotHardware robot;
    // DRIVE: private OdometryHolonomicDrivetrain driveTrain;
    // LIMELIGHT: private BallCounter ballCounter;
    private boolean intakeOn = false;
    private double flywheelVelocity = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware(hardwareMap);
        // DRIVE: driveTrain = robot.createDrivetrain();
        // LIMELIGHT: ballCounter = new BallCounter(robot);
        // LIMELIGHT: BallCounter.reset();
        robot.zeroTurrets();
    }

    @Override
    public void loop() {
        // DRIVE: driveTrain.updatePosition();
        // DRIVE: driveTrain.setVelocityDrive(
        // DRIVE:         -gamepad1.left_stick_y * driveVelocity,
        // DRIVE:         -gamepad1.left_stick_x * driveVelocity,
        // DRIVE:         -gamepad1.right_stick_x * driveVelocity
        // DRIVE: );

        double pollenTurn = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
        double nectarTurn = (gamepad1.left_bumper ? 1 : 0) - (gamepad1.right_bumper ? 1 : 0);
        robot.pollenTurret.turn(pollenTurn * turretPower);
        robot.nectarTurret.turn(nectarTurn * turretPower);

        if (gamepad1.dpadUpWasPressed()) flywheelVelocity += flywheelStep;
        if (gamepad1.dpadDownWasPressed()) flywheelVelocity -= flywheelStep;
        flywheelVelocity = Range.clip(flywheelVelocity, 0, Shooter.MAX_VELOCITY);
        robot.setShooterVelocities(flywheelVelocity, flywheelVelocity);

        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
        }
        if (gamepad1.xWasPressed()) {
            robot.flower.toggle();
        }
        if (gamepad1.right_trigger > 0.3) {
            robot.blocker.open();
            robot.intake.in();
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

        // LIMELIGHT: ballCounter.update();
        // DRIVE: driveTrain.drive();
        addTelemetry();
    }

    private void addTelemetry() {
        // DRIVE: Pose2D pose = driveTrain.getPosition();
        telemetry.addData("Runtime (s)", "%.1f", getRuntime());   // keeps counting while telemetry is live
        // DRIVE: telemetry.addData("Position", "X: %.1f, Y: %.1f, H: %.1f",
        // DRIVE:         pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
        // Turning a turret left should make its angle go up (counter-clockwise). If it goes down, the servos
        // or the encoder are reversed (see the TODO in RobotHardware).
        telemetry.addData("Pollen turret (deg)", robot.pollenTurret.getAngle());
        telemetry.addData("Nectar turret (deg)", robot.nectarTurret.getAngle());
        robot.pollen.addTelemetry(telemetry, "Pollen");
        robot.nectar.addTelemetry(telemetry, "Nectar");
        telemetry.addData("Intake", robot.intake.getDirection() > 0 ? "IN" : robot.intake.getDirection() < 0 ? "REVERSE" : "OFF");
        telemetry.addData("Blocker", robot.blocker.isOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Flower", robot.flower.isOpen() ? "OPEN" : "CLOSED");
        // LIMELIGHT: ballCounter.addTelemetry(telemetry);
        telemetry.addLine("Sticks drive | D-pad L/R pollen turret, LB/RB nectar turret | D-pad U/D flywheels | RT feed | B intake, hold A reverse | X flower");
        telemetry.update();
    }
}
