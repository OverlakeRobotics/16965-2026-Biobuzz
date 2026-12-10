package org.firstinspires.ftc.teamcode.code.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.code.parts.Intake;
import org.firstinspires.ftc.teamcode.system.BasicHolonomicDrivetrain;

// TEMPORARY: plain robot-centric drive plus the intake (B toggles, hold A reverses, same as the
// competition TeleOp) for a robot that only has the four drive motors and one "intake" motor
// configured (no transfer, Pinpoint, shooters or flower), so it doesn't go through RobotHardware
// or the two-motor Intake part. Delete when no longer needed.
@TeleOp(name = "Temp Drive", group = "Test")
public class TempDrive extends OpMode {
    private BasicHolonomicDrivetrain driveTrain;
    private DcMotorEx intake;
    private boolean intakeOn = false;

    @Override
    public void init() {
        driveTrain = new BasicHolonomicDrivetrain(
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight"),
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight")
        );
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        // Velocity targets (encoder ticks/s), relative to the robot
        driveTrain.setVelocityDrive(
                -gamepad1.left_stick_y * BasicHolonomicDrivetrain.MAX_VELOCITY,
                -gamepad1.left_stick_x * BasicHolonomicDrivetrain.MAX_VELOCITY,
                -gamepad1.right_stick_x * BasicHolonomicDrivetrain.MAX_VELOCITY
        );
        driveTrain.drive();

        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
        }
        if (gamepad1.a) {
            intake.setPower(-Intake.IN_POWER);
        } else if (intakeOn) {
            intake.setPower(Intake.IN_POWER);
        } else {
            intake.setPower(0);
        }

        telemetry.addData("Runtime (s)", "%.1f", getRuntime());
        telemetry.addData("Intake", gamepad1.a ? "REVERSE" : intakeOn ? "IN" : "OFF");
        telemetry.addData("Front left / right", "%d / %d",
                driveTrain.getFrontLeftPosition(), driveTrain.getFrontRightPosition());
        telemetry.addData("Back left / right", "%d / %d",
                driveTrain.getBackLeftPosition(), driveTrain.getBackRightPosition());
    }
}
