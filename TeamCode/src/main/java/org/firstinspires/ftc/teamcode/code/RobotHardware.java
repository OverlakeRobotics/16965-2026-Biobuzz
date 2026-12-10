package org.firstinspires.ftc.teamcode.code;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.code.parts.Flower;
import org.firstinspires.ftc.teamcode.code.parts.Intake;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;
import org.firstinspires.ftc.teamcode.system.OdometryModule;


// The drivetrain is built separately (createDrivetrain) because in Auto the Pedro Follower owns the
// drive motors and Pinpoint instead (see pedro/Constants).
public class RobotHardware {
    public final Shooter pollen;
    public final Shooter nectar;
    public final Intake intake;
    public final Flower flower;

    private final HardwareMap hardwareMap;

    public RobotHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        pollen = new Shooter(
                hardwareMap.get(DcMotorEx.class, "flywheelP"),
                hardwareMap.get(Servo.class, "hoodP"),
                hardwareMap.get(Servo.class, "blockerP")
        );

        DcMotorEx flywheelN = hardwareMap.get(DcMotorEx.class, "flywheelN");
        flywheelN.setDirection(DcMotorSimple.Direction.REVERSE);
        Servo hoodN = hardwareMap.get(Servo.class, "hoodN");
        hoodN.setDirection(Servo.Direction.REVERSE);
        nectar = new Shooter(flywheelN, hoodN, hardwareMap.get(Servo.class, "blockerN"));

        intake = new Intake(
                hardwareMap.get(DcMotorEx.class, "intake"),
                hardwareMap.get(DcMotorEx.class, "transfer")
        );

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

    public boolean shootersAtSpeed() {
        return pollen.isAtSpeed() && nectar.isAtSpeed();
    }
}
