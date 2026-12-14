package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import static org.firstinspires.ftc.teamcode.code.helpers.AutoAimer.normalize;

// The pollen shooter's turret, only on the robot in the turret TeleOps (see RobotHardware): two torque
// servos in continuous rotation mode turning the turret together through a GT2 belt, and a REV Through Bore
// encoder (quadrature) on a 24T pulley belted to the same turret ring.
//
// Angles are the way the turret SHOOTS (the flywheel is on the opposite side), in degrees in the robot's
// frame, measured from the robot's LEFT side: 0 = shooting straight out the left, counter-clockwise
// positive (+90 = out the back, 180 = out the right, -90 = toward the intake). Its wires let it turn
// 'travel' each way from CENTER_ANGLE (shooting out the front, toward the intake), so its angles run from
// CENTER_ANGLE - travel to CENTER_ANGLE + travel: the two ends face the same way (out the back), and the
// turret can't cross between them.
@Config
public class Turret {
    // REV Through Bore Encoder, quadrature counts per encoder turn
    private static final double ENCODER_TICKS_PER_REV = 8192;
    // The middle of the turret's travel, and where it must be pointing when the OpMode inits (the encoder
    // is zeroed there): shooting out the robot's front, toward the intake
    public static final double CENTER_ANGLE = -90;
    // How far the turret may turn from its center each way before its wires wrap (degrees). TODO: measure
    // on the robot; reduce it if the turret can't reach its ends.
    public static double travel = 180;
    // Servo power = P * error - D * (how fast the turret is turning, degrees per second) + S toward the
    // target. S overcomes the belt's friction, so the turret still moves for small errors. If it stops
    // short, raise S; if it swings past and back, lower S, then P.
    // These reached the target and settled on the robot (it oscillated at 0.03 / 0.002 / 0.06 and at
    // 0.008 / 0.0005 / 0.02, and didn't move at 0.002 / 0.0001 / 0.005).
    public static double turnP = 0.003;
    public static double turnD = 0.0003;
    public static double turnS = 0.07;
    // How close the turret has to be to its target to shoot (degrees)
    public static double onTargetTolerance = 2;

    // Both servos always get the same power; directions are set in RobotHardware
    private final CRServo servo1;
    private final CRServo servo2;
    // The motor whose encoder connector the turret's encoder is plugged into (that motor doesn't use it)
    private final DcMotorEx encoder;
    private final double ticksPerDegree;

    private double angle = CENTER_ANGLE;         // where the turret is, read once per loop by turnTo
    private double wantedAngle = CENTER_ANGLE;   // where it should be pointing, as an angle in its travel
    private double power = 0;                    // what the servos were last given
    private double lastAngle = Double.NaN;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // Zeroes the encoder, so the turret must be shooting out the front now. encoderTurnsPerTurret: turret
    // ring teeth / encoder pulley teeth. encoderDirection: +1 if the encoder counts up when the turret
    // turns counter-clockwise, else -1 (reversing the motor would also reverse the motor it belongs to).
    public Turret(CRServo servo1, CRServo servo2, DcMotorEx encoder, double encoderTurnsPerTurret,
                  int encoderDirection) {
        this.servo1 = servo1;
        this.servo2 = servo2;
        this.encoder = encoder;
        this.ticksPerDegree = encoderDirection * ENCODER_TICKS_PER_REV * encoderTurnsPerTurret / 360;
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setPower(0);
    }

    // One control step toward shooting at 'wanted' (any angle). Call every loop: it reads the encoder, and
    // the servos keep whatever power they were last given.
    public void turnTo(double wanted) {
        angle = CENTER_ANGLE + encoder.getCurrentPosition() / ticksPerDegree;
        // The same direction as an angle within half a turn of the center, kept inside the travel
        wantedAngle = CENTER_ANGLE + Range.clip(normalize(wanted - CENTER_ANGLE), -travel, travel);
        double error = wantedAngle - angle;
        double dt = loopTimer.seconds();
        loopTimer.reset();
        double turnRate = Double.isNaN(lastAngle) || dt <= 0 ? 0 : (angle - lastAngle) / dt;
        lastAngle = angle;

        // The gains are read every loop, so edits on the dashboard apply live
        double power = turnP * error - turnD * turnRate;
        // Left off when settling on the target, so it doesn't buzz there
        if (Math.abs(error) > onTargetTolerance / 2) {
            power += Math.signum(error) * turnS;
        }
        setPower(Range.clip(power, -1, 1));
    }

    private void setPower(double power) {
        this.power = power;
        servo1.setPower(power);
        servo2.setPower(power);
    }

    public boolean isOnTarget() {
        return Math.abs(wantedAngle - angle) <= onTargetTolerance;
    }

    // Numbers are added as plain values (not formatted strings) so FTC Dashboard can graph them
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Pollen turret", angle);
        telemetry.addData("Pollen turret wanted", wantedAngle);
        telemetry.addData("Pollen turret servo power", power);
        if (!isOnTarget()) {
            telemetry.addLine("POLLEN TURRET NOT ON THE CELL");
        }
    }
}
