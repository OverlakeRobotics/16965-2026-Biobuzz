package org.firstinspires.ftc.teamcode.code.parts;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

// Intake and transfer motors. They always run together: with the blocker open, running both feeds
// balls into the shooters. Their encoder connectors are used by the turret encoders (see RobotHardware),
// so they run on plain power and never read their own encoders.
public class Intake {
    // Power that pulls balls in. Reverse (spit out) is the negative of this.
    public static final double IN_POWER = -1;

    private final DcMotorEx intakeMotor;
    private final DcMotorEx transferMotor;
    private double power = 0;

    public Intake(DcMotorEx intakeMotor, DcMotorEx transferMotor) {
        this.intakeMotor = intakeMotor;
        this.transferMotor = transferMotor;
        // Without this, a motor left in RUN_USING_ENCODER would try to hold a speed using the turret's encoder
        this.intakeMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        this.transferMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        this.intakeMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        this.transferMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
    }

    public void setPower(double power) {
        this.power = Range.clip(power, -1, 1);
        intakeMotor.setPower(this.power);
        transferMotor.setPower(this.power);
    }

    // +1 pulling balls in, -1 reversing, 0 stopped
    public int getDirection() {
        return (int) Math.signum(power * IN_POWER);
    }

    public void in() {
        setPower(IN_POWER);
    }

    public void reverse() {
        setPower(-IN_POWER);
    }

    public void stop() {
        setPower(0);
    }
}
