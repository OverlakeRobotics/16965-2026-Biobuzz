package org.firstinspires.ftc.teamcode.code;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
// LIMELIGHT: import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.code.parts.Blocker;
import org.firstinspires.ftc.teamcode.code.parts.Flower;
import org.firstinspires.ftc.teamcode.code.parts.Intake;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.code.parts.Turret;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;
import org.firstinspires.ftc.teamcode.system.OdometryModule;



// The drivetrain is built separately (createDrivetrain) because in Auto the Pedro Follower owns the
// drive motors and Pinpoint instead (see pedro/Constants).
public class RobotHardware {
    public final Shooter pollen;
    public final Shooter nectar;
    public final Turret pollenTurret;
    public final Turret nectarTurret;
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

        // Each turret has two servos. Turret encoders are plugged into the intake (pollen) and transfer
        // (nectar) motors' encoder connectors, which those motors don't use. Ratios are belt teeth from CAD:
        // each encoder has a 24T pulley, the pollen turret ring has 162T and the nectar ring 208T. Axis
        // offsets are from the robot center (CAD): nectar's turret is in front, pollen's behind.
        // Positive servo power and a rising angle both have to mean the turret turning counter-clockwise
        // (seen from above). Reverse a servo here if the two on a turret fight each other.
        // The last two numbers are Turret angles (the way the turret SHOOTS: 0 = out the robot's left,
        // counter-clockwise positive): the middle of the turret's travel, then where it shoots when it's
        // zeroed. Pollen can turn half a turn each way from shooting left (0), nectar from shooting toward
        // the intake (-90). Both are zeroed shooting left (0), their default position. (The flywheel is on
        // the opposite side from where the ball comes out: shooting left, the wheel faces right.)
        // Checked on the robot: pollen turned the mirror-image way (toward the back when it should go toward
        // the intake), so its servos and its encoder are both reversed. Nectar turned the right way.
        CRServo turretP1 = hardwareMap.get(CRServo.class, "turretP1");
        CRServo turretP2 = hardwareMap.get(CRServo.class, "turretP2");
        turretP1.setDirection(DcMotorSimple.Direction.REVERSE);
        turretP2.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenTurret = new Turret(turretP1, turretP2, intakeMotor, 162.0 / 24, -1, -3.508, 0.125, 0, 0, false);
        nectarTurret = new Turret(hardwareMap.get(CRServo.class, "turretN1"),
                hardwareMap.get(CRServo.class, "turretN2"), transferMotor, 208.0 / 24, 1, 4.858, 0, -90, 0, true);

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

    // Call with both turrets in their default position, shooting out the robot's left (Auto, or TeleOp
    // without Auto first)
    public void zeroTurrets() {
        pollenTurret.zero();
        nectarTurret.zero();
    }

    // Turns each turret toward its own angle (Turret angles, any value). Each one turns straight there:
    // nothing here keeps the two clear of each other (helpers/TurretPlanner, the route around each other,
    // isn't used for now). One control step: call every loop.
    public void aimTurrets(double pollenWanted, double nectarWanted) {
        pollenTurret.readAngle();
        nectarTurret.readAngle();
        pollenTurret.turnTo(pollenTurret.setWanted(pollenWanted), true);
        nectarTurret.turnTo(nectarTurret.setWanted(nectarWanted), true);
    }

    // Both turrets on the CELL and both flywheels at their target speed
    public boolean shootersReady() {
        return pollenTurret.isOnTarget() && nectarTurret.isOnTarget() && pollen.isAtSpeed() && nectar.isAtSpeed();
    }

    // The same readiness the shooting code acts on, then each turret and flywheel
    public void addShooterTelemetry(Telemetry telemetry) {
        telemetry.addData("Ready to shoot", shootersReady());
        pollenTurret.addTelemetry(telemetry, "Pollen");
        nectarTurret.addTelemetry(telemetry, "Nectar");
        pollen.addTelemetry(telemetry, "Pollen");
        nectar.addTelemetry(telemetry, "Nectar");
    }
}
