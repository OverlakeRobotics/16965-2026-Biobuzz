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
// waiting for the shooters to be ready). Pollen shooter only, since nectar isn't built yet ("NECTAR:" in
// RobotHardware). Zeroes the turret at init, so point it straight forward first. Parts not on the robot yet
// are commented out with their RobotHardware markers; driving is too ("DRIVE:") until the Pinpoint and drive
// motors are in the robot config.
//
// Controls (gamepad 1):
//   Sticks             drive (robot-centric)
//   D-pad left/right   hold to turn the pollen turret left (CCW) / right at turretPower
//   D-pad up/down      pollen flywheel speed +/- flywheelStep ticks/s (0 to Shooter.MAX_VELOCITY), starts at 0
//   RB / LB            pollen hood angle up / down by hoodStep degrees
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
    public static double hoodStep = 1;         // degrees per press

    private RobotHardware robot;
    // DRIVE: private OdometryHolonomicDrivetrain driveTrain;
    // LIMELIGHT: private BallCounter ballCounter;
    private boolean intakeOn = false;
    private double flywheelVelocity = 0;
    private double hoodAngle;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware(hardwareMap);
        // DRIVE: driveTrain = robot.createDrivetrain();
        // LIMELIGHT: ballCounter = new BallCounter(robot);
        // LIMELIGHT: BallCounter.reset();
        robot.zeroTurrets();
        hoodAngle = robot.pollen.getHoodAngle();
    }

    @Override
    public void loop() {
        // DRIVE: driveTrain.updatePosition();
        // DRIVE: driveTrain.setVelocityDrive(
        // DRIVE:         -gamepad1.left_stick_y * driveVelocity,
        // DRIVE:         -gamepad1.left_stick_x * driveVelocity,
        // DRIVE:         -gamepad1.right_stick_x * driveVelocity
        // DRIVE: );

        double turn = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
        robot.pollenTurret.turn(turn * turretPower);

        if (gamepad1.dpadUpWasPressed()) flywheelVelocity += flywheelStep;
        if (gamepad1.dpadDownWasPressed()) flywheelVelocity -= flywheelStep;
        flywheelVelocity = Range.clip(flywheelVelocity, 0, Shooter.MAX_VELOCITY);
        // Sent every loop, so PIDF edits from the dashboard take effect immediately
        robot.pollen.setVelocity(flywheelVelocity);

        if (gamepad1.rightBumperWasPressed()) hoodAngle += hoodStep;
        if (gamepad1.leftBumperWasPressed()) hoodAngle -= hoodStep;
        robot.pollen.setHoodAngle(hoodAngle);
        hoodAngle = robot.pollen.getHoodAngle();   // kept within what the servo can reach

        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
        }
        // FLOWER: if (gamepad1.xWasPressed()) {
        // FLOWER:     robot.flower.toggle();
        // FLOWER: }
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
        // D-pad left should make this go up (counter-clockwise). If it goes down, the servos or the encoder
        // are reversed (see the TODO in RobotHardware).
        telemetry.addData("Pollen turret (deg)", robot.pollenTurret.getAngle());
        robot.pollen.addTelemetry(telemetry, "Pollen");
        telemetry.addData("Intake", robot.intake.getDirection() > 0 ? "IN" : robot.intake.getDirection() < 0 ? "REVERSE" : "OFF");
        telemetry.addData("Blocker", robot.blocker.isOpen() ? "OPEN" : "CLOSED");
        // FLOWER: telemetry.addData("Flower", robot.flower.isOpen() ? "OPEN" : "CLOSED");
        // LIMELIGHT: ballCounter.addTelemetry(telemetry);
        telemetry.addLine("Sticks drive | D-pad L/R turret, U/D flywheel | RB/LB hood | RT feed | B intake, hold A reverse | X flower");
        telemetry.update();
    }
}
