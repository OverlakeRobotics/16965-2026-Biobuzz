package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import static org.firstinspires.ftc.teamcode.code.helpers.AutoAimer.normalize;

// One shooter's turret: two continuous rotation servos turning the turret through a GT2 belt, and a REV
// Through Bore encoder (quadrature) on a 24T pulley belted to the same turret ring. The robot has two
// (pollen and nectar), built in RobotHardware.
//
// Angles are degrees in the robot's frame: 0 = shooting straight forward (toward the intake), counter-
// clockwise positive (+90 = out the robot's left side). The turret has to be at 0 when zero() is called.
@Config
public class Turret {
    // REV Through Bore Encoder, quadrature counts per encoder turn
    public static final double ENCODER_TICKS_PER_REV = 8192;
    // How far the turret may turn from 0 each way before its wires wrap (degrees). The CELL is out of reach
    // between them, behind the robot. TODO: measure on the robot.
    public static double minAngle = -170;
    public static double maxAngle = 170;
    // Servo power = turretP * error + turretD * (change in error per second) + turretS toward the target.
    // turretS overcomes the belt's friction, so the turret still moves for small errors. TODO: tune.
    public static double turretP = 0.03;
    public static double turretD = 0.002;
    public static double turretS = 0.06;
    // How close the turret has to be to its target to shoot (degrees)
    public static double onTargetTolerance = 2;

    // The two servos that turn the turret, always at the same power
    private final CRServo servoA;
    private final CRServo servoB;
    // The motor whose encoder connector this turret's encoder is plugged into (that motor doesn't use it)
    private final DcMotorEx encoder;
    private final double ticksPerDegree;
    // Where the turret's axis sits on the robot, inches from the robot center (CAD). The ball leaves
    // through the axis, so aiming is from this point.
    public final double forwardOffset;
    public final double leftOffset;

    private double angle = 0;          // where the turret is, read once per update()
    private double wantedAngle = 0;    // where it should point (can be out of reach)
    private double targetAngle = 0;    // wantedAngle moved into [minAngle, maxAngle]
    private double lastError = Double.NaN;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // encoderTurnsPerTurret: turret ring teeth / encoder pulley teeth. encoderDirection: +1 if the encoder
    // counts up when the turret turns counter-clockwise, else -1 (set in RobotHardware: reversing the motor
    // would also reverse the motor it belongs to).
    public Turret(CRServo servoA, CRServo servoB, DcMotorEx encoder, double encoderTurnsPerTurret,
                  int encoderDirection, double forwardOffset, double leftOffset) {
        this.servoA = servoA;
        this.servoB = servoB;
        this.encoder = encoder;
        this.ticksPerDegree = encoderDirection * ENCODER_TICKS_PER_REV * encoderTurnsPerTurret / 360;
        this.forwardOffset = forwardOffset;
        this.leftOffset = leftOffset;
        setServoPower(0);
    }

    // Call with the turret pointed straight forward. The hub keeps the count between OpModes, so TeleOp
    // after Auto doesn't call this (the turret is wherever Auto left it).
    public void zero() {
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        angle = 0;
        lastError = Double.NaN;
    }

    // Turns toward 'wanted' (any angle; it's wrapped into the turret's reach), one control step. Call
    // every loop: the servo keeps whatever power it was last given.
    public void aimAt(double wanted) {
        readAngle();
        wantedAngle = wanted;
        targetAngle = reachableAngle(wanted, angle);

        double error = targetAngle - angle;
        double dt = loopTimer.seconds();
        loopTimer.reset();
        double errorRate = Double.isNaN(lastError) || dt <= 0 ? 0 : (error - lastError) / dt;
        lastError = error;

        double power = turretP * error + turretD * errorRate;
        if (Math.abs(error) > onTargetTolerance / 2) {
            power += Math.signum(error) * turretS;
        }
        setServoPower(power);
    }

    // Turns at a fixed power instead of aiming (positive = counter-clockwise), for testing by hand. Call
    // every loop, like aimAt: it also measures the angle.
    public void turn(double power) {
        readAngle();
        setServoPower(power);
    }

    private void readAngle() {
        angle = encoder.getCurrentPosition() / ticksPerDegree;
    }

    private void setServoPower(double power) {
        double clipped = Range.clip(power, -1, 1);
        servoA.setPower(clipped);
        servoB.setPower(clipped);
    }

    // 'wanted' as an angle in [minAngle, maxAngle] (the one closest to 'current' if more than one fits),
    // or the nearer limit if it's out of reach
    private static double reachableAngle(double wanted, double current) {
        double best = Double.NaN;
        for (double candidate = normalize(wanted) - 360; candidate <= maxAngle; candidate += 360) {
            if (candidate >= minAngle && (Double.isNaN(best) || Math.abs(candidate - current) < Math.abs(best - current))) {
                best = candidate;
            }
        }
        if (!Double.isNaN(best)) return best;
        return Math.abs(normalize(wanted - minAngle)) < Math.abs(normalize(wanted - maxAngle)) ? minAngle : maxAngle;
    }

    // Measured at the last aimAt or turn
    public double getAngle() {
        return angle;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    // Pointing where it was told to (false while the wanted angle is out of reach)
    public boolean isOnTarget() {
        return Math.abs(normalize(wantedAngle - angle)) <= onTargetTolerance;
    }

    public void addTelemetry(Telemetry telemetry, String name) {
        telemetry.addData(name + " turret", angle);
        telemetry.addData(name + " turret target", targetAngle);
        if (!isOnTarget()) {
            telemetry.addLine(name.toUpperCase() + (targetAngle == minAngle || targetAngle == maxAngle
                    ? " TURRET CAN'T REACH THE CELL" : " TURRET TURNING"));
        }
    }
}
