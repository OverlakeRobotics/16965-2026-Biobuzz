package org.firstinspires.ftc.teamcode.code;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.code.helpers.TurretPlanner;
import org.firstinspires.ftc.teamcode.code.parts.Blocker;
import org.firstinspires.ftc.teamcode.code.parts.Flower;
import org.firstinspires.ftc.teamcode.code.parts.Intake;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.code.parts.Turret;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;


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
    public final Blocker blocker;
    public final Intake intake;
    public final Flower flower;

    private final HardwareMap hardwareMap;
    private final TurretPlanner turretPlanner;

    public RobotHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        pollen = new Shooter(hardwareMap.get(DcMotorEx.class, "flywheelP"), pollenPIDF);

        DcMotorEx flywheelN = hardwareMap.get(DcMotorEx.class, "flywheelN");
        flywheelN.setDirection(DcMotorSimple.Direction.REVERSE);
        nectar = new Shooter(flywheelN, nectarPIDF);

        // TODO: check the direction on the robot (position going up from 0 should open the blockers)
        blocker = new Blocker(hardwareMap.get(Servo.class, "blocker"));

        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        intake = new Intake(intakeMotor, transferMotor);

        // Each turret has two servos. Turret encoders are plugged into the intake (pollen) and transfer
        // (nectar) motors' encoder connectors, which those motors don't use. Ratios are belt teeth from CAD:
        // each encoder has a 24T pulley, the pollen turret ring has 162T and the nectar ring 208T. Axis
        // offsets are from the robot center (CAD): nectar's turret is in front, pollen's behind.
        // TODO: check each servo's direction and each encoder's sign on the robot (positive power and a
        // rising angle both = the turret turning counter-clockwise). Reverse a servo here if the two on a
        // turret fight each other.
        pollenTurret = new Turret(hardwareMap.get(CRServo.class, "turretP1"),
                hardwareMap.get(CRServo.class, "turretP2"), intakeMotor, 162.0 / 24, 1, -3.508, 0.125);
        nectarTurret = new Turret(hardwareMap.get(CRServo.class, "turretN1"),
                hardwareMap.get(CRServo.class, "turretN2"), transferMotor, 208.0 / 24, 1, 4.858, 0);
        turretPlanner = new TurretPlanner(readAsset("turretClearance.bin"));

        // flowerR is mounted mirrored, so reversing it lets both servos use the same positions
        Servo flowerR = hardwareMap.get(Servo.class, "flowerR");
        flowerR.setDirection(Servo.Direction.REVERSE);
        flower = new Flower(hardwareMap.get(Servo.class, "flowerL"), flowerR);
    }

    private byte[] readAsset(String name) {
        try (InputStream in = hardwareMap.appContext.getAssets().open(name)) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] chunk = new byte[4096];
            for (int read = in.read(chunk); read > 0; read = in.read(chunk)) {
                bytes.write(chunk, 0, read);
            }
            return bytes.toByteArray();
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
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
        nectar.setVelocity(nectarVelocity);
    }

    // Call with both turrets facing the robot's left (Auto, or TeleOp without Auto first)
    public void zeroTurrets() {
        pollenTurret.zero();
        nectarTurret.zero();
    }

    // Turns both turrets toward the angles they should point at (Turret angles, any value), by the route
    // TurretPlanner picks so they don't hit each other. One control step: call every loop.
    public void aimTurrets(double pollenWanted, double nectarWanted) {
        double pollenAngle = pollenTurret.readAngle();
        double nectarAngle = nectarTurret.readAngle();
        turretPlanner.plan(pollenAngle, nectarAngle,
                pollenTurret.setWanted(pollenWanted), nectarTurret.setWanted(nectarWanted));
        pollenTurret.turnTo(turretPlanner.pollenStep, turretPlanner.finalStep);
        nectarTurret.turnTo(turretPlanner.nectarStep, turretPlanner.finalStep);
    }

    // Nectar's turret can't point at the CELL without hitting pollen's, so only pollen is aimed
    public boolean isNectarYielding() {
        return turretPlanner.nectarYielding;
    }

    // Pollen's turret on the CELL and its flywheel at speed, and the same for nectar unless it's yielding
    // to pollen (then pollen shoots without it)
    public boolean shootersReady() {
        return pollenTurret.isOnTarget() && pollen.isAtSpeed()
                && (isNectarYielding() || (nectarTurret.isOnTarget() && nectar.isAtSpeed()));
    }

    // The same readiness the shooting code acts on, then each turret and flywheel
    public void addShooterTelemetry(Telemetry telemetry) {
        telemetry.addData("Ready to shoot", shootersReady());
        if (isNectarYielding()) {
            telemetry.addLine("NECTAR TURRET YIELDING TO POLLEN");
        }
        pollenTurret.addTelemetry(telemetry, "Pollen");
        nectarTurret.addTelemetry(telemetry, "Nectar");
        pollen.addTelemetry(telemetry, "Pollen");
        nectar.addTelemetry(telemetry, "Nectar");
    }
}
