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
// The robot has two (pollen and nectar), built in RobotHardware, each aimed on its own
// (RobotHardware.aimTurrets). Nothing keeps the two clear of each other for now.
//
// Angles are the way the turret SHOOTS (the flywheel is on the opposite side, so shooting left its wheel
// faces right), in degrees in the robot's frame, measured from the robot's LEFT side: 0 = shooting straight
// out the left, counter-clockwise positive (+90 = toward the back, 180 = out the right, -90 = toward the
// intake). A turret's wires let it turn 'travel' each way from its own center direction (pollen's is
// shooting left, nectar's shooting toward the intake), so its angles run from center - travel to
// center + travel: the two ends face the same way, opposite the center, and the turret can't cross
// between them.
@Config
public class Turret {
    // REV Through Bore Encoder, quadrature counts per encoder turn
    public static final double ENCODER_TICKS_PER_REV = 8192;
    // How far each turret may turn from its center each way before its wires wrap (degrees). Read at
    // init, so a change needs a restart. TODO: measure on the robot; reduce it if a turret can't reach
    // its ends.
    public static double travel = 180;
    // Servo power = P * error - D * (how fast the turret is turning, degrees per second) + S toward the
    // target. S overcomes the belt's friction, so the turret still moves for small errors. Each turret has
    // its own three, because nectar's bigger ring takes more power to turn. If a turret stops short, raise
    // its S; if it swings past and back, lower its S, then its P. TODO: tune.
    // Pollen: these reached the target and settled on the robot (it oscillated at 0.03 / 0.002 / 0.06 and at
    // 0.008 / 0.0005 / 0.02, and didn't move at 0.002 / 0.0001 / 0.005).
    public static double pollenP = 0.003;
    public static double pollenD = 0.0003;
    public static double pollenS = 0.07;
    // Nectar: starts from pollen's values, untested. (It stalled with them once, but its servos were in
    // normal servo mode then, not continuous rotation.)
    public static double nectarP = 0.003;
    public static double nectarD = 0.0003;
    public static double nectarS = 0.07;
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
    // The middle of the turret's travel, and the ends of it (centerAngle -/+ travel)
    public final double centerAngle;
    public final double minAngle;
    public final double maxAngle;
    // The angle the turret is at when zero() is called
    private final double zeroAngle;
    // Which set of gains it's turned with (nectarP/D/S or pollenP/D/S)
    private final boolean nectarGains;

    private double angle;              // where the turret is, read once per loop by readAngle()
    private double wantedAngle;        // where it should end up pointing (can be out of reach)
    private double stepAngle;          // where it's turning to right now
    private double power = 0;          // what the servos were last given
    private double lastAngle = Double.NaN;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // encoderTurnsPerTurret: turret ring teeth / encoder pulley teeth. encoderDirection: +1 if the encoder
    // counts up when the turret turns counter-clockwise, else -1 (set in RobotHardware: reversing the motor
    // would also reverse the motor it belongs to). centerAngle: the middle of its travel. zeroAngle: where
    // it's pointing when zero() is called. nectarGains: turned with nectarP/D/S instead of pollenP/D/S.
    public Turret(CRServo servo1, CRServo servo2, DcMotorEx encoder, double encoderTurnsPerTurret,
                  int encoderDirection, double forwardOffset, double leftOffset, double centerAngle,
                  double zeroAngle, boolean nectarGains) {
        this.servo1 = servo1;
        this.servo2 = servo2;
        this.encoder = encoder;
        this.ticksPerDegree = encoderDirection * ENCODER_TICKS_PER_REV * encoderTurnsPerTurret / 360;
        this.forwardOffset = forwardOffset;
        this.leftOffset = leftOffset;
        this.centerAngle = centerAngle;
        this.minAngle = centerAngle - travel;
        this.maxAngle = centerAngle + travel;
        this.zeroAngle = zeroAngle;
        this.nectarGains = nectarGains;
        angle = wantedAngle = stepAngle = zeroAngle;
        setPower(0);
    }

    // Call with the turret shooting toward its zeroAngle (RobotHardware: out the robot's left, for both). The hub
    // keeps the count between OpModes, so TeleOp after Auto doesn't call this (the turret is wherever Auto
    // left it).
    public void zero() {
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        angle = zeroAngle;
        lastAngle = Double.NaN;
    }

    // Reads the encoder. Call once per loop, before turnTo.
    public double readAngle() {
        angle = zeroAngle + encoder.getCurrentPosition() / ticksPerDegree;
        return angle;
    }

    // 'direction' (any angle) as the angle within half a turn of this turret's center that points the same way
    public double inTravel(double direction) {
        return centerAngle + normalize(direction - centerAngle);
    }

    // Sets where the turret should end up pointing (any angle) and returns it as an angle the turret can
    // turn to. Out of reach (only when the travel is reduced), that's the limit nearer to where the turret
    // is now, so it doesn't swing to the other end while the target is in the gap.
    public double setWanted(double wanted) {
        wantedAngle = inTravel(wanted);
        if (wantedAngle >= minAngle && wantedAngle <= maxAngle) return wantedAngle;
        return Math.abs(angle - minAngle) < Math.abs(angle - maxAngle) ? minAngle : maxAngle;
    }

    // One control step toward 'step'. finalStep: 'step' is where the turret is meant to stop, not an angle
    // to pass through on the way around the other turret (TurretPlanner's steps; always true for now). Call every loop: the servos keep whatever power
    // they were last given.
    public void turnTo(double step, boolean finalStep) {
        stepAngle = step;
        double error = step - angle;
        double dt = loopTimer.seconds();
        loopTimer.reset();
        double turnRate = Double.isNaN(lastAngle) || dt <= 0 ? 0 : (angle - lastAngle) / dt;
        lastAngle = angle;

        // Read every loop, so edits on the dashboard apply live
        double p = nectarGains ? nectarP : pollenP;
        double d = nectarGains ? nectarD : pollenD;
        double s = nectarGains ? nectarS : pollenS;
        double power = p * error - d * turnRate;
        // Left off only when settling where it stops, so it doesn't buzz there. On the way the steps can be
        // as short as a degree, and without the push the turret would stall on them.
        if (!finalStep || Math.abs(error) > onTargetTolerance / 2) {
            power += Math.signum(error) * s;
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
        this.power = power;
        servo1.setPower(power);
        servo2.setPower(power);
    }

    // Measured at the last readAngle or turn
    public double getAngle() {
        return angle;
    }

    // Pointing where it should end up (false while that's out of reach)
    public boolean isOnTarget() {
        return Math.abs(normalize(wantedAngle - angle)) <= onTargetTolerance;
    }

    // Numbers are added as plain values (not formatted strings) so FTC Dashboard can graph them
    public void addTelemetry(Telemetry telemetry, String name) {
        telemetry.addData(name + " turret", angle);
        telemetry.addData(name + " turret step", stepAngle);
        telemetry.addData(name + " turret wanted", wantedAngle);
        telemetry.addData(name + " turret servo power", power);
        // Worked back from the angle, so it isn't a second hub read
        telemetry.addData(name + " turret encoder ticks", Math.round((angle - zeroAngle) * ticksPerDegree));
        if (!isOnTarget()) {
            telemetry.addLine(name.toUpperCase() + " TURRET NOT ON THE CELL");
        }
    }
}
