package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

// One flywheel + hood. The robot has two of these (pollen and nectar) that are built in
// RobotHardware; motor/servo directions are set there, so this class doesn't care which side it is.
@Config
public class Shooter {
    public static double MAX_VELOCITY = 2800; // ticks/s
    // How far the flywheel can be from its target and still count as "at speed" (ticks/s)
    public static double atSpeedTolerance = 100;
    // Degrees the hood servo turns from position 0 to 1. TODO: confirm for the servo model used.
    public static double HOOD_SERVO_RANGE_DEGREES = 300;
    // The servo's 32T gear drives the hood's 24T gear, so the hood turns 32/24 = 4/3 degrees per servo degree
    public static final double HOOD_GEAR_RATIO = 32.0 / 24.0;
    // How fast the hood servo turns, to estimate when the hood has reached its angle (a servo can't report
    // where it is). TODO: measure; this is the goBILDA torque servo spec (0.25 s per 60 degrees).
    public static double hoodServoDegreesPerSecond = 240;
    // How close the estimated hood angle has to be to its target to count as there (hood degrees)
    public static double hoodAngleTolerance = 0.5;

    private final DcMotorEx flywheel;
    // HOOD: private final Servo hood;
    // Owned by RobotHardware so each shooter can be tuned separately from the dashboard
    private final PIDFCoefficients pidf;
    private final PIDFCoefficients appliedPidf = new PIDFCoefficients();
    // Hood angle (degrees) when the hood servo is at position 0
    private final double hoodZeroAngle;

    private double targetVelocity = 0;
    private double hoodPosition = 0;
    private double hoodEstimate = 0;   // where the hood servo probably is now (position, 0 to 1)
    private final ElapsedTime hoodTimer = new ElapsedTime();

    // HOOD: public Shooter(DcMotorEx flywheel, Servo hood, PIDFCoefficients pidf, double hoodZeroAngle) {
    public Shooter(DcMotorEx flywheel, PIDFCoefficients pidf, double hoodZeroAngle) {
        this.flywheel = flywheel;
        this.flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        // HOOD: this.hood = hood;
        this.pidf = pidf;
        this.hoodZeroAngle = hoodZeroAngle;
        // NaN means "not tuned yet": start from the motor's built-in coefficients so the dashboard
        // shows the real values
        if (Double.isNaN(pidf.p)) {
            PIDFCoefficients motorDefault = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            pidf.p = motorDefault.p;
            pidf.i = motorDefault.i;
            pidf.d = motorDefault.d;
            pidf.f = motorDefault.f;
        }
        applyPidf();
        setHoodPosition(0);
    }

    public void setVelocity(double velocity) {
        applyPidf();
        targetVelocity = Range.clip(velocity, 0, MAX_VELOCITY);
        flywheel.setVelocity(targetVelocity);
    }

    // Sends the PIDF to the motor only when it changed on the dashboard, since each send is a hub command
    private void applyPidf() {
        if (pidf.p == appliedPidf.p && pidf.i == appliedPidf.i && pidf.d == appliedPidf.d && pidf.f == appliedPidf.f) {
            return;
        }
        flywheel.setVelocityPIDFCoefficients(pidf.p, pidf.i, pidf.d, pidf.f);
        appliedPidf.p = pidf.p;
        appliedPidf.i = pidf.i;
        appliedPidf.d = pidf.d;
        appliedPidf.f = pidf.f;
    }

    public double getVelocity() {
        return flywheel.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    // Flywheel motor current in amps. Each call is a hub command, so read it once per loop.
    public double getCurrent() {
        return flywheel.getCurrent(CurrentUnit.AMPS);
    }

    // True when the flywheel is spinning and within atSpeedTolerance of its target
    public boolean isAtSpeed() {
        return targetVelocity > 0 && Math.abs(getVelocity() - targetVelocity) <= atSpeedTolerance;
    }

    // True when the hood has had time to reach the angle it was last told to go to
    public boolean isHoodAtAngle() {
        updateHoodEstimate();
        return Math.abs(hoodAngleAt(hoodEstimate) - getHoodAngle()) <= hoodAngleTolerance;
    }

    // Moves the estimate toward the target at the servo's speed for the time since the last update.
    // Called before every target change, so each stretch of time counts toward the target it was moving to.
    private void updateHoodEstimate() {
        double maxStep = hoodTimer.seconds() * hoodServoDegreesPerSecond / HOOD_SERVO_RANGE_DEGREES;
        hoodTimer.reset();
        hoodEstimate += Range.clip(hoodPosition - hoodEstimate, -maxStep, maxStep);
    }

    // Raw servo position, 0 to 1
    public void setHoodPosition(double position) {
        updateHoodEstimate();
        hoodPosition = Range.clip(position, 0, 1);
        // HOOD: hood.setPosition(hoodPosition);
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
        return (degrees - hoodZeroAngle) / (HOOD_SERVO_RANGE_DEGREES * HOOD_GEAR_RATIO);
    }

    public double hoodAngleAt(double position) {
        return hoodZeroAngle + position * HOOD_SERVO_RANGE_DEGREES * HOOD_GEAR_RATIO;
    }

    // Numbers are added as plain values (not formatted strings) so FTC Dashboard can graph them.
    // Graph "<name> velocity" against "<name> target" to see spin-up and recovery between shots.
    public void addTelemetry(Telemetry telemetry, String name) {
        telemetry.addData(name + " target", targetVelocity);
        telemetry.addData(name + " velocity", getVelocity());
        telemetry.addData(name + " hood", hoodPosition);
        telemetry.addData(name + " hood angle", getHoodAngle());
        if (!isAtSpeed()) {
            telemetry.addLine(name.toUpperCase() + " FLYWHEEL NOT AT SPEED");
        }
        if (!isHoodAtAngle()) {
            telemetry.addLine(name.toUpperCase() + " HOOD MOVING");
        }
    }
}
