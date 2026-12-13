package org.firstinspires.ftc.teamcode.code.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.parts.Blocker;
import org.firstinspires.ftc.teamcode.code.parts.Flower;
import org.firstinspires.ftc.teamcode.code.parts.Intake;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

// Runs each subsystem by hand to check it works: drive, intake + transfer and both flywheels. Nothing
// automatic (no aiming, no ShotTable). It does NOT go through RobotHardware, which
// would move the blocker and flower at init. Here both servos are sent to position 0 at init, so they can
// be put on at their zero, and after that only move when their button is pressed.
//
// Controls (gamepad 1):
//   Sticks               drive (robot-centric)
//   B                    intake + transfer together: off -> in -> reverse -> off
//   D-pad up / down      pollen flywheel speed +/- FLYWHEEL_STEP ticks/s (hold LT: nectar's instead)
//   Y                    stop both flywheels
//   Start                blocker: closed (0) <-> open (Blocker.openPos, 60 degrees)
//   Back                 flower: down (Flower.closedPos, 10 degrees) <-> up (Flower.openPos, 145 degrees)
@TeleOp(name = "Subsystem Tester", group = "TeleOp")
public class SubsystemTester extends OpMode {
    private static final double DRIVE_VELOCITY = 2800;
    private static final double FLYWHEEL_STEP = 20;    // ticks/s per press

    private OdometryHolonomicDrivetrain driveTrain;
    private Intake intake;
    private DcMotorEx pollenMotor;
    private DcMotorEx nectarMotor;
    private Shooter pollen;
    private Shooter nectar;
    private Servo blocker;
    private Servo flower;
    // What each was last told. The blocker's 0 is closed; the flower is "AT 0" until its button is first pressed.
    private String blockerState = "CLOSED";
    private String flowerState = "AT 0";
    // The velocity PIDF each flywheel motor is using, read from the hub once at init
    private PIDFCoefficients pollenPidf;
    private PIDFCoefficients nectarPidf;

    // 0 = off, 1 = in, 2 = reverse
    private int intakeState = 0;
    private double pollenVelocity = 0;
    private double nectarVelocity = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.recalibrateIMU();
        driveTrain = new OdometryHolonomicDrivetrain(
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight"),
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"),
                new GoBildaPinpointOdometry(pinpoint)
        );

        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        intake = new Intake(intakeMotor, transferMotor);

        // Both reversed, as in RobotHardware
        pollenMotor = hardwareMap.get(DcMotorEx.class, "flywheelP");
        pollenMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        nectarMotor = hardwareMap.get(DcMotorEx.class, "flywheelN");
        nectarMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        pollen = new Shooter(pollenMotor);
        nectar = new Shooter(nectarMotor);
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(0);
        flower = hardwareMap.get(Servo.class, "flower");
        flower.setDirection(Servo.Direction.REVERSE);   // same as RobotHardware
        flower.setPosition(0);

        pollenPidf = pollenMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarPidf = nectarMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void start() {
        driveTrain.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
    }

    @Override
    public void loop() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        driveTrain.updatePosition();
        driveTrain.setVelocityDrive(
                -gamepad1.left_stick_y * DRIVE_VELOCITY,
                -gamepad1.left_stick_x * DRIVE_VELOCITY,
                -gamepad1.right_stick_x * DRIVE_VELOCITY
        );
        driveTrain.drive();

        if (gamepad1.bWasPressed()) intakeState = (intakeState + 1) % 3;
        if (intakeState == 1) intake.in();
        else if (intakeState == 2) intake.reverse();
        else intake.stop();

        double flywheelChange = 0;
        if (gamepad1.dpadUpWasPressed()) flywheelChange += FLYWHEEL_STEP;
        if (gamepad1.dpadDownWasPressed()) flywheelChange -= FLYWHEEL_STEP;
        if (gamepad1.left_trigger > 0.3) nectarVelocity += flywheelChange;
        else pollenVelocity += flywheelChange;
        if (gamepad1.yWasPressed()) {
            pollenVelocity = 0;
            nectarVelocity = 0;
        }
        pollenVelocity = Range.clip(pollenVelocity, 0, Shooter.MAX_VELOCITY);
        nectarVelocity = Range.clip(nectarVelocity, 0, Shooter.MAX_VELOCITY);
        pollen.setVelocity(pollenVelocity);
        nectar.setVelocity(nectarVelocity);

        if (gamepad1.startWasPressed()) {
            boolean close = !blockerState.equals("CLOSED");
            blocker.setPosition(close ? Blocker.closedPos : Blocker.openPos);
            blockerState = close ? "CLOSED" : "OPEN";
        }
        if (gamepad1.backWasPressed()) {
            boolean down = !flowerState.equals("DOWN");
            flower.setPosition(down ? Flower.closedPos : Flower.openPos);
            flowerState = down ? "DOWN" : "UP";
        }

        addTelemetry(loopMs);
    }

    private void addTelemetry(double loopMs) {
        Pose2D pose = driveTrain.getPosition();
        telemetry.addData("Runtime (s)", "%.1f", getRuntime());   // keeps counting while telemetry is live
        telemetry.addData("Loop time (ms)", "%.0f", loopMs);
        telemetry.addData("Battery (V)", "%.2f", hardwareMap.voltageSensor.iterator().next().getVoltage());
        telemetry.addData("Position (Pinpoint)", "X %.1f in, Y %.1f in, heading %.1f deg",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Sticks", "forward %.2f, strafe %.2f, turn %.2f",
                -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        telemetry.addData("Intake + transfer", intakeState == 1 ? "IN" : intakeState == 2 ? "REVERSE" : "OFF");
        addFlywheelTelemetry("Pollen flywheel", pollen, pollenVelocity, pollenPidf);
        addFlywheelTelemetry("Nectar flywheel", nectar, nectarVelocity, nectarPidf);
        telemetry.addData("Blocker", "%s (servo %.3f)", blockerState, blocker.getPosition());
        telemetry.addData("Flower", "%s (servo %.3f)", flowerState, flower.getPosition());
        telemetry.addLine("Sticks drive | B intake | D-pad U/D flywheel (LT: nectar), Y stop | Start blocker, Back flower");
        telemetry.update();
    }

    private void addFlywheelTelemetry(String name, Shooter shooter, double target, PIDFCoefficients pidf) {
        telemetry.addData(name, "target %.0f, measured %.0f ticks/s, %.2f A",
                target, shooter.getVelocity(), shooter.getCurrent());
        telemetry.addData(name + " PIDF (at init)", "P %.2f, I %.2f, D %.2f, F %.2f", pidf.p, pidf.i, pidf.d, pidf.f);
    }

    @Override
    public void stop() {
        pollen.setVelocity(0);
        nectar.setVelocity(0);
        intake.stop();
    }
}
