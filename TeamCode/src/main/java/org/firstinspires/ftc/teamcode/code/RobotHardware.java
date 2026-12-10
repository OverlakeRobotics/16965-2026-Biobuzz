package org.firstinspires.ftc.teamcode.code;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.code.parts.Blocker;
import org.firstinspires.ftc.teamcode.code.parts.Flower;
import org.firstinspires.ftc.teamcode.code.parts.Intake;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.code.parts.Turret;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;


// The drivetrain is built separately (createDrivetrain) because in Auto the Pedro Follower owns the
// drive motors and Pinpoint instead (see pedro/Constants).
@Config
public class RobotHardware {
    // Flywheel velocity PIDF, tunable live in FTC Dashboard. NaN = use the motor's defaults (filled in on init).
    public static PIDFCoefficients pollenPIDF = new PIDFCoefficients(Double.NaN, Double.NaN, Double.NaN, Double.NaN);
    // Parts not on the robot yet are commented out everywhere, each with its own marker: the nectar shooter
    // ("NECTAR:"), the pollen hood servo ("HOOD:"), the flower ("FLOWER:") and the limelight ("LIMELIGHT:").
    // Search for the marker and uncomment those lines once the part is on the robot and in the robot config.
    // NECTAR: public static PIDFCoefficients nectarPIDF = new PIDFCoefficients(Double.NaN, Double.NaN, Double.NaN, Double.NaN);

    public final Shooter pollen;
    // NECTAR: public final Shooter nectar;
    public final Blocker blocker;
    public final Turret pollenTurret;
    // NECTAR: public final Turret nectarTurret;
    public final Intake intake;
    // FLOWER: public final Flower flower;
    // Camera over the intake. It counts the balls going in and out (see helpers/BallCounter).
    // LIMELIGHT: public final Limelight3A limelight;

    private final HardwareMap hardwareMap;

    public RobotHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        pollen = new Shooter(
                hardwareMap.get(DcMotorEx.class, "flywheelP"),
                // HOOD: hardwareMap.get(Servo.class, "hoodP"),
                pollenPIDF,
                16.2   // hood angle at servo position 0 (CAD)
        );

        // NECTAR: DcMotorEx flywheelN = hardwareMap.get(DcMotorEx.class, "flywheelN");
        // NECTAR: flywheelN.setDirection(DcMotorSimple.Direction.REVERSE);
        // NECTAR: Servo hoodN = hardwareMap.get(Servo.class, "hoodN");
        // NECTAR: hoodN.setDirection(Servo.Direction.REVERSE);
        // NECTAR: nectar = new Shooter(flywheelN, hoodN, nectarPIDF, 17.04);   // hood angle at servo position 0 (CAD)

        // One blocker servo (pollen side), linked to the nectar side, so both shooters fire together
        blocker = new Blocker(hardwareMap.get(Servo.class, "blockerP"));

        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        intake = new Intake(intakeMotor, transferMotor);

        // Turret encoders are plugged into the intake (pollen) and transfer (nectar) motors' encoder
        // connectors, which those motors don't use. Ratios are belt teeth from CAD: each encoder has a 24T
        // pulley, the pollen turret ring has 162T and the nectar ring 208T. Axis offsets are from the robot
        // center (CAD): nectar's turret is in front, pollen's behind.
        // Two servos turn each turret. Pollen's sit on the robot's left and right of the turret ring (L and R),
        // both with the shaft pointing up and both driving the same belt from inside it (CAD), so the same
        // power turns them the same way: neither is reversed. (Nectar's servos aren't in the CAD yet.)
        // TODO: check the servo direction and encoder sign on the robot (CCW turn = angle going up).
        pollenTurret = new Turret(hardwareMap.get(CRServo.class, "turretPL"), hardwareMap.get(CRServo.class, "turretPR"),
                intakeMotor, 162.0 / 24, 1, -3.508, 0.125);
        // NECTAR: nectarTurret = new Turret(hardwareMap.get(CRServo.class, "turretNL"), hardwareMap.get(CRServo.class, "turretNR"),
        // NECTAR:         transferMotor, 208.0 / 24, 1, 4.858, 0);

        // flowerR is mounted mirrored, so reversing it lets both servos use the same positions
        // FLOWER: Servo flowerR = hardwareMap.get(Servo.class, "flowerR");
        // FLOWER: flowerR.setDirection(Servo.Direction.REVERSE);
        // FLOWER: flower = new Flower(hardwareMap.get(Servo.class, "flowerL"), flowerR);

        // LIMELIGHT: limelight = hardwareMap.get(Limelight3A.class, "limelight");
    }

    // Odometry drivetrain for TeleOp. Pinpoint offsets come from pedro/Constants via
    // GoBildaPinpointOdometry.
    public OdometryHolonomicDrivetrain createDrivetrain() {
        GoBildaPinpointDriver pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointDriver.recalibrateIMU();
        return new OdometryHolonomicDrivetrain(
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight"),
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"),
                new GoBildaPinpointOdometry(pinpointDriver)
        );
    }

    // Both shooters together, since they always fire at the same time
    public void setShooterVelocities(double pollenVelocity, double nectarVelocity) {
        pollen.setVelocity(pollenVelocity);
        // NECTAR: nectar.setVelocity(nectarVelocity);
    }

    // Call with both turrets pointed straight forward (Auto, or TeleOp without Auto first)
    public void zeroTurrets() {
        pollenTurret.zero();
        // NECTAR: nectarTurret.zero();
    }

    // Both turrets on their targets, both flywheels at their target speed and both hoods at their target angle
    public boolean shootersReady() {
        return pollenTurret.isOnTarget() && pollen.isAtSpeed() && pollen.isHoodAtAngle();
        // NECTAR: return pollenTurret.isOnTarget() && nectarTurret.isOnTarget()
        // NECTAR:         && pollen.isAtSpeed() && nectar.isAtSpeed() && pollen.isHoodAtAngle() && nectar.isHoodAtAngle();
    }
}
