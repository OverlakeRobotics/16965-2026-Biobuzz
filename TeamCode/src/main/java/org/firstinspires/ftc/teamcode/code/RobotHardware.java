package org.firstinspires.ftc.teamcode.code;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
// LIMELIGHT: import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.code.parts.Blocker;
import org.firstinspires.ftc.teamcode.code.parts.Flower;
import org.firstinspires.ftc.teamcode.code.parts.Intake;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;
import org.firstinspires.ftc.teamcode.system.OdometryModule;



// The drivetrain is built separately (createDrivetrain) because in Auto the Pedro Follower owns the
// drive motors and Pinpoint instead (see pedro/Constants).
public class RobotHardware {
    // Where each shooter's exit sits on the robot: inches in front of the robot center (CAD), so pollen's
    // is behind it. Both shooters are fixed, shooting straight out the robot's left, so the robot turns to
    // aim them (helpers/AutoAimer).
    public static final double POLLEN_FORWARD_OFFSET = -3.508;
    public static final double NECTAR_FORWARD_OFFSET = 4.858;

    public final Shooter pollen;
    public final Shooter nectar;
    public final Blocker blocker;
    public final Intake intake;
    public final Flower flower;
    // Camera over the intake. It counts the balls going in and out (see helpers/BallCounter). Not used for
    // now: search for "LIMELIGHT:" and uncomment those lines (here, BallCounter, BaseTeleOp, BaseAuto,
    // RobotTester) to bring it back, and add "limelight" to the robot config.
    // LIMELIGHT: public final Limelight3A limelight;

    private final HardwareMap hardwareMap;

    public RobotHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        // Checked on the robot: forward spun the pollen flywheel the wrong way
        DcMotorEx flywheelP = hardwareMap.get(DcMotorEx.class, "flywheelP");
        flywheelP.setDirection(DcMotorSimple.Direction.REVERSE);
        pollen = new Shooter(flywheelP);

        DcMotorEx flywheelN = hardwareMap.get(DcMotorEx.class, "flywheelN");
        flywheelN.setDirection(DcMotorSimple.Direction.REVERSE);
        nectar = new Shooter(flywheelN);

        // TODO: check the direction on the robot (position going up from 0 should open the blockers)
        blocker = new Blocker(hardwareMap.get(Servo.class, "blocker"));

        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        intake = new Intake(intakeMotor, transferMotor);

        // Reversed: checked on the robot. TODO: check the open/closed positions (it used to be two servos)
        Servo flowerServo = hardwareMap.get(Servo.class, "flower");
        flowerServo.setDirection(Servo.Direction.REVERSE);
        flower = new Flower(flowerServo);

        // LIMELIGHT: limelight = hardwareMap.get(Limelight3A.class, "limelight");
    }

    // Odometry drivetrain for TeleOp. Pinpoint offsets come from pedro/Constants via
    // GoBildaPinpointOdometry.
    public OdometryHolonomicDrivetrain createDrivetrain() {
        GoBildaPinpointDriver pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointDriver.recalibrateIMU();
        return createDrivetrain(new GoBildaPinpointOdometry(pinpointDriver));
    }

    // The same drivetrain reading its position from 'odometry' instead (competition TeleOp passes the
    // Pedro follower's, since the follower owns the Pinpoint there).
    public OdometryHolonomicDrivetrain createDrivetrain(OdometryModule odometry) {
        return new OdometryHolonomicDrivetrain(
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight"),
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"),
                odometry
        );
    }

    // Both shooters together, since they always fire at the same time
    public void setShooterVelocities(double pollenVelocity, double nectarVelocity) {
        pollen.setVelocity(pollenVelocity);
        nectar.setVelocity(nectarVelocity);
    }

    // Both flywheels at their target speed. The shooters are aimed by the robot's heading, which
    // AutoAimer.readyToShoot adds to this.
    public boolean shootersReady() {
        return pollen.isAtSpeed() && nectar.isAtSpeed();
    }

    public void addShooterTelemetry(Telemetry telemetry) {
        pollen.addTelemetry(telemetry, "Pollen");
        nectar.addTelemetry(telemetry, "Nectar");
    }
}
