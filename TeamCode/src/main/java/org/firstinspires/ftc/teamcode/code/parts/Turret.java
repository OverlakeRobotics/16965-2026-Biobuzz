package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import static org.firstinspires.ftc.teamcode.code.helpers.AutoAimer.normalize;

// One shooter's turret: two torque servos in continuous rotation mode turning the turret together through
// a GT2 belt, and a REV Through Bore encoder (quadrature) on a 24T pulley belted to the same turret ring.
// The robot has two (pollen and nectar), built in RobotHardware. They can hit each other, so they aren't
// turned on their own: RobotHardware.aimTurrets steers both through TurretPlanner.
//
// Angles are degrees in the robot's frame, measured from the robot's LEFT side: 0 = shooting straight out
// the left, counter-clockwise positive (+90 = toward the back, -90 = toward the intake). The turret has to
// be at 0 (facing left) when zero() is called.
@Config
public class Turret {
    // REV Through Bore Encoder, quadrature counts per encoder turn
    public static final double ENCODER_TICKS_PER_REV = 8192;
    // How far the turret may turn from 0 (facing left) each way before its wires wrap (degrees): both ends
    // face the robot's right. Read at init (TurretPlanner builds its grid from them), so a change needs a
    // restart. TODO: measure on the robot; reduce if the turret can't reach the ends.
    public static double minAngle = -180;
    public static double maxAngle = 180;
    // Servo power = turretP * error - turretD * (how fast the turret is turning, degrees per second)
    // + turretS toward the target. turretS overcomes the belt's friction, so the turret still moves for
    // small errors. TODO: tune.
    public static double turretP = 0.03;
    public static double turretD = 0.002;
    public static double turretS = 0.06;
    // How close the turret has to be to its target to shoot (degrees)
    public static double onTargetTolerance = 2;

    // Both servos always get the same power; directions are set in RobotHardware
    private final CRServo servo1;
    private final CRServo servo2;
    // The motor whose encoder connector this turret's encoder is plugged into (that motor doesn't use it)
    private final DcMotorEx encoder;
    private final double ticksPerDegree;
    // Where the turret's axis sits on the robot, inches from the robot center (CAD). The ball leaves
    // through the axis, so aiming is from this point.
    public final double forwardOffset;
    public final double leftOffset;

    private double angle = 0;          // where the turret is, read once per loop by readAngle()
    private double wantedAngle = 0;    // where it should end up pointing (can be out of reach)
    private double stepAngle = 0;      // where it's turning to right now
    private double lastAngle = Double.NaN;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // encoderTurnsPerTurret: turret ring teeth / encoder pulley teeth. encoderDirection: +1 if the encoder
    // counts up when the turret turns counter-clockwise, else -1 (set in RobotHardware: reversing the motor
    // would also reverse the motor it belongs to).
    public Turret(CRServo servo1, CRServo servo2, DcMotorEx encoder, double encoderTurnsPerTurret,
                  int encoderDirection, double forwardOffset, double leftOffset) {
        this.servo1 = servo1;
        this.servo2 = servo2;
        this.encoder = encoder;
        this.ticksPerDegree = encoderDirection * ENCODER_TICKS_PER_REV * encoderTurnsPerTurret / 360;
        this.forwardOffset = forwardOffset;
        this.leftOffset = leftOffset;
        setPower(0);
    }

    // Call with the turret facing the robot's left. The hub keeps the count between OpModes, so TeleOp
    // after Auto doesn't call this (the turret is wherever Auto left it).
    public void zero() {
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        angle = 0;
        lastAngle = Double.NaN;
    }

    // Reads the encoder. Call once per loop, before turnTo.
    public double readAngle() {
        angle = encoder.getCurrentPosition() / ticksPerDegree;
        return angle;
    }

    // Sets where the turret should end up pointing (any angle) and returns it as an angle the turret can
    // turn to. Out of reach (only when the limits are reduced), that's the limit nearer to where the turret
    // is now, so it doesn't swing to the other end while the target is in the gap.
    public double setWanted(double wanted) {
        wantedAngle = normalize(wanted);
        if (wantedAngle >= minAngle && wantedAngle <= maxAngle) return wantedAngle;
        return Math.abs(angle - minAngle) < Math.abs(angle - maxAngle) ? minAngle : maxAngle;
    }

    // One control step toward 'step'. finalStep: 'step' is where the turret is meant to stop, not an angle
    // to pass through on the way around the other turret. Call every loop: the servos keep whatever power
    // they were last given.
    public void turnTo(double step, boolean finalStep) {
        stepAngle = step;
        double error = step - angle;
        double dt = loopTimer.seconds();
        loopTimer.reset();
        double turnRate = Double.isNaN(lastAngle) || dt <= 0 ? 0 : (angle - lastAngle) / dt;
        lastAngle = angle;

        double power = turretP * error - turretD * turnRate;
        // Left off only when settling where it stops, so it doesn't buzz there. On the way the steps can be
        // as short as a degree, and without the push the turret would stall on them.
        if (!finalStep || Math.abs(error) > onTargetTolerance / 2) {
            power += Math.signum(error) * turretS;
        }
        setPower(Range.clip(power, -1, 1));
    }

    // Turns at a fixed power instead of aiming (positive = counter-clockwise), for testing by hand. Nothing
    // here keeps it clear of the other turret. Call every loop: it also measures the angle.
    public void turn(double power) {
        readAngle();
        setPower(Range.clip(power, -1, 1));
    }

    private void setPower(double power) {
        servo1.setPower(power);
        servo2.setPower(power);
    }

    // Measured at the last readAngle or turn
    public double getAngle() {
        return angle;
    }

    // Pointing where it should end up (false while that's out of reach, or while the other turret is in the way)
    public boolean isOnTarget() {
        return Math.abs(normalize(wantedAngle - angle)) <= onTargetTolerance;
    }

    // Numbers are added as plain values (not formatted strings) so FTC Dashboard can graph them
    public void addTelemetry(Telemetry telemetry, String name) {
        telemetry.addData(name + " turret", angle);
        telemetry.addData(name + " turret step", stepAngle);
        telemetry.addData(name + " turret wanted", wantedAngle);
        if (!isOnTarget()) {
            telemetry.addLine(name.toUpperCase() + " TURRET NOT ON THE CELL");
        }
    }
}
