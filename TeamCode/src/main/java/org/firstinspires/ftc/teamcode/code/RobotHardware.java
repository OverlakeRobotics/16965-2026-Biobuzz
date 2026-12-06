package org.firstinspires.ftc.teamcode.code;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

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
    public static PIDFCoefficients nectarPIDF = new PIDFCoefficients(Double.NaN, Double.NaN, Double.NaN, Double.NaN);

    public final Shooter pollen;
    public final Shooter nectar;
    public final Turret pollenTurret;
    public final Turret nectarTurret;
    public final Intake intake;
    public final Flower flower;

    private final HardwareMap hardwareMap;

    public RobotHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        pollen = new Shooter(
                hardwareMap.get(DcMotorEx.class, "flywheelP"),
                hardwareMap.get(Servo.class, "hoodP"),
                hardwareMap.get(Servo.class, "blockerP"),
                pollenPIDF,
                16.2   // hood angle at servo position 0 (CAD)
        );

        DcMotorEx flywheelN = hardwareMap.get(DcMotorEx.class, "flywheelN");
        flywheelN.setDirection(DcMotorSimple.Direction.REVERSE);
        Servo hoodN = hardwareMap.get(Servo.class, "hoodN");
        hoodN.setDirection(Servo.Direction.REVERSE);
        nectar = new Shooter(flywheelN, hoodN, hardwareMap.get(Servo.class, "blockerN"), nectarPIDF,
                17.04);   // hood angle at servo position 0 (CAD)

        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        intake = new Intake(intakeMotor, transferMotor);

        // Turret encoders are plugged into the intake (pollen) and transfer (nectar) motors' encoder
        // connectors, which those motors don't use. Ratios are belt teeth from CAD: each encoder has a 24T
        // pulley, the pollen turret ring has 162T and the nectar ring 208T. Axis offsets are from the robot
        // center (CAD): nectar's turret is in front, pollen's behind.
        // TODO: check each servo direction and encoder sign on the robot (CCW turn = angle going up).
        pollenTurret = new Turret(hardwareMap.get(CRServo.class, "turretP"), intakeMotor,
                162.0 / 24, 1, -3.508, 0.125);
        nectarTurret = new Turret(hardwareMap.get(CRServo.class, "turretN"), transferMotor,
                208.0 / 24, 1, 4.858, 0);

        // flowerR is mounted mirrored, so reversing it lets both servos use the same positions
        Servo flowerR = hardwareMap.get(Servo.class, "flowerR");
        flowerR.setDirection(Servo.Direction.REVERSE);
        flower = new Flower(hardwareMap.get(Servo.class, "flowerL"), flowerR);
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

    // Shooters and both blockers together, since both shooters always fire at the same time
    public void setShooterVelocities(double pollenVelocity, double nectarVelocity) {
        pollen.setVelocity(pollenVelocity);
        nectar.setVelocity(nectarVelocity);
    }

    public void openBlockers() {
        pollen.open();
        nectar.open();
    }

    public void closeBlockers() {
        pollen.close();
        nectar.close();
    }

    // Call with both turrets pointed straight forward (Auto, or TeleOp without Auto first)
    public void zeroTurrets() {
        pollenTurret.zero();
        nectarTurret.zero();
    }

    // Both turrets on their targets, both flywheels at their target speed and both hoods at their target angle
    public boolean shootersReady() {
        return pollenTurret.isOnTarget() && nectarTurret.isOnTarget()
                && pollen.isAtSpeed() && nectar.isAtSpeed() && pollen.isHoodAtAngle() && nectar.isHoodAtAngle();
    }
}
