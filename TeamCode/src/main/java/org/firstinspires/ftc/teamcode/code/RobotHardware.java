package org.firstinspires.ftc.teamcode.code;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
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
import org.firstinspires.ftc.teamcode.code.parts.Turret;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;
import org.firstinspires.ftc.teamcode.system.OdometryModule;



// The drivetrain is built separately (createDrivetrain) because in Auto the Pedro Follower owns the
// drive motors and Pinpoint instead (see pedro/Constants).
public class RobotHardware {
    // Where each shooter's exit sits on the robot: inches in front of the robot center (CAD), so pollen's
    // is behind it. Both shooters are fixed, shooting straight out the robot's left, so the robot turns to
    // aim them (helpers/AutoAimer). In the turret TeleOps pollen is on a turret instead, and its offset is
    // the turret's axis.
    public static final double POLLEN_FORWARD_OFFSET = -3.508;
    public static final double NECTAR_FORWARD_OFFSET = 4.858;

    public final Shooter pollen;
    public final Shooter nectar;
    // Only in the turret TeleOps; null when pollen is fixed
    public final Turret pollenTurret;
    public final Blocker blocker;
    public final Intake intake;
    public final Flower flower;
    // Camera over the intake. It counts the balls going in and out (see helpers/BallCounter). Not used for
    // now: search for "LIMELIGHT:" and uncomment those lines (here, BallCounter, BaseTeleOp, BaseAuto,
    // RobotTester) to bring it back, and add "limelight" to the robot config.
    // LIMELIGHT: public final Limelight3A limelight;

    private final HardwareMap hardwareMap;

    // Both shooters fixed
    public RobotHardware(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    // pollenOnTurret: pollen is on its turret, which must be shooting out the robot's front now (its encoder
    // is zeroed here). The robot config then needs turretP1 and turretP2.
    public RobotHardware(HardwareMap hardwareMap, boolean pollenOnTurret) {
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

        if (pollenOnTurret) {
            // The turret's encoder is plugged into the intake motor's encoder connector, which that motor
            // doesn't use. The ratio is belt teeth from CAD: the encoder has a 24T pulley, the turret ring
            // 162T. Positive servo power and a rising angle both have to mean the turret turning
            // counter-clockwise (seen from above). Checked on the robot: it turned the mirror-image way, so
            // its servos and its encoder are both reversed.
            CRServo turretP1 = hardwareMap.get(CRServo.class, "turretP1");
            CRServo turretP2 = hardwareMap.get(CRServo.class, "turretP2");
            turretP1.setDirection(DcMotorSimple.Direction.REVERSE);
            turretP2.setDirection(DcMotorSimple.Direction.REVERSE);
            pollenTurret = new Turret(turretP1, turretP2, intakeMotor, 162.0 / 24, -1);
        } else {
            pollenTurret = null;
        }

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

    // Both flywheels at their target speed, and the pollen turret (if it's on) on the CELL. The fixed
    // shooters are aimed by the robot's heading, which AutoAimer.readyToShoot adds to this.
    public boolean shootersReady() {
        return pollen.isAtSpeed() && nectar.isAtSpeed() && (pollenTurret == null || pollenTurret.isOnTarget());
    }

    public void addShooterTelemetry(Telemetry telemetry) {
        if (pollenTurret != null) pollenTurret.addTelemetry(telemetry);
        pollen.addTelemetry(telemetry, "Pollen");
        nectar.addTelemetry(telemetry, "Nectar");
    }
}
