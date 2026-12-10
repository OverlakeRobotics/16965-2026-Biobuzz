package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// One flywheel + hood + blocker. The robot has two of these (pollen and nectar) that are built in
// RobotHardware; motor/servo directions are set there, so this class doesn't care which side it is.
@Config
public class Shooter {
    public static double MAX_VELOCITY = 2800; // ticks/s
    // Flywheel velocity PIDF, the same for both shooters. Sent to the motor once, when the OpMode inits,
    // so a change here needs a re-init. TODO: last season's values (a different flywheel), tune for this one.
    public static double velocityP = 500;
    public static double velocityI = 1.5;
    public static double velocityD = 5;
    public static double velocityF = 0;
    // How far the flywheel can be from its target and still count as "at speed" (ticks/s)
    public static double atSpeedTolerance = 100;
    public static double blockerOpenPos = 0.16;
    public static double blockerClosedPos = 0.0;
    // Hood angle (degrees) when the hood servo is at position 0, the same on both shooters
    public static final double HOOD_ZERO_ANGLE = 20;
    // Degrees the hood servo turns from position 0 to 1. TODO: confirm for the servo model used.
    public static double HOOD_SERVO_RANGE_DEGREES = 300;
    // The servo's 32T gear drives the hood's 24T gear, so the hood turns 32/24 = 4/3 degrees per servo degree
    public static final double HOOD_GEAR_RATIO = 32.0 / 24.0;

    private final DcMotorEx flywheel;
    private final Servo hood;
    private final Servo blocker;

    private double targetVelocity = 0;
    private double hoodPosition = 0;

    public Shooter(DcMotorEx flywheel, Servo hood, Servo blocker) {
        this.flywheel = flywheel;
        this.flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        this.flywheel.setVelocityPIDFCoefficients(velocityP, velocityI, velocityD, velocityF);
        this.hood = hood;
        this.blocker = blocker;
        setHoodPosition(0);
        close();
    }

    public void setVelocity(double velocity) {
        targetVelocity = Range.clip(velocity, 0, MAX_VELOCITY);
        flywheel.setVelocity(targetVelocity);
    }

    public double getVelocity() {
        return flywheel.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    // True when the flywheel is spinning and within atSpeedTolerance of its target
    public boolean isAtSpeed() {
        return targetVelocity > 0 && Math.abs(getVelocity() - targetVelocity) <= atSpeedTolerance;
    }

    public boolean isBelowSpeed() {
        return getVelocity() < targetVelocity - atSpeedTolerance;
    }

    // Raw servo position, 0 to 1
    public void setHoodPosition(double position) {
        hoodPosition = Range.clip(position, 0, 1);
        hood.setPosition(hoodPosition);
    }

    public double getHoodPosition() {
        return hoodPosition;
    }

    // Hood angle in degrees. Clipped to what the servo can reach (position 0 to 1).
    public void setHoodAngle(double degrees) {
        setHoodPosition(hoodPositionFor(degrees));
    }

    // The angle the hood was last told to go to (a servo can't report where it actually is)
    public double getHoodAngle() {
        return hoodAngleAt(hoodPosition);
    }

    // Servo position <-> hood angle (degrees). The position isn't clipped here.
    public double hoodPositionFor(double degrees) {
        return (degrees - HOOD_ZERO_ANGLE) / (HOOD_SERVO_RANGE_DEGREES * HOOD_GEAR_RATIO);
    }

    public double hoodAngleAt(double position) {
        return HOOD_ZERO_ANGLE + position * HOOD_SERVO_RANGE_DEGREES * HOOD_GEAR_RATIO;
    }

    public void open() {
        blocker.setPosition(blockerOpenPos);
    }

    public void close() {
        blocker.setPosition(blockerClosedPos);
    }

    // Numbers are added as plain values (not formatted strings) so FTC Dashboard can graph them.
    // Graph "<name> velocity" against "<name> target" to see spin-up and recovery between shots.
    public void addTelemetry(Telemetry telemetry, String name) {
        telemetry.addData(name + " target", targetVelocity);
        telemetry.addData(name + " velocity", getVelocity());
        telemetry.addData(name + " hood", hoodPosition);
        telemetry.addData(name + " hood angle", getHoodAngle());
        if (isBelowSpeed()) {
            telemetry.addLine(name.toUpperCase() + " FLYWHEEL LOW");
        }
    }
}
