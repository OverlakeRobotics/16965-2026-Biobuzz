package org.firstinspires.ftc.teamcode.code.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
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
import org.firstinspires.ftc.teamcode.code.parts.Turret;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

// Runs each subsystem by hand to check it works: drive, intake + transfer, both turrets and both flywheels.
// Nothing automatic (no aiming, no ShotTable, no TurretPlanner). It does NOT go through RobotHardware, which
// would move the blocker and flower at init. Here both servos are sent to position 0 at init, so they can
// be put on at their zero, and after that only move when their button is pressed.
//
// Before init: put each turret in the middle of its travel. POLLEN: shooting out the robot's LEFT (its
// flywheel on the right), which is also the main code's default position. NECTAR: shooting toward the
// INTAKE (its flywheel toward the back), NOT the main code's default, which is shooting left for both.
// Each can turn 180 degrees either way from there, and init zeroes both encoders there. A turret is stopped when
// it gets STOP_ANGLE from its zero and is still moving away; nothing keeps the two turrets clear of each
// other, so turn one at a time and watch them.
//
// Controls (gamepad 1):
//   Sticks               drive (robot-centric)
//   B                    intake + transfer together: off -> in -> reverse -> off
//   D-pad left / right   pollen turret power +0.1 / -0.1 per press (positive = left, counter-clockwise)
//   LB / RB              nectar turret power +0.1 / -0.1 per press (LB = left, counter-clockwise)
//   A                    stop both turrets
//   X                    zero both turret encoders (turrets facing as above)
//   D-pad up / down      pollen flywheel speed +/- FLYWHEEL_STEP ticks/s (hold LT: nectar's instead)
//   Y                    stop both flywheels
//   Start                blocker: closed (0) <-> open (Blocker.openPos, 60 degrees)
//   Back                 flower: down (Flower.closedPos, 10 degrees) <-> up (Flower.openPos, 145 degrees)
@TeleOp(name = "Subsystem Tester", group = "TeleOp")
public class SubsystemTester extends OpMode {
    private static final double DRIVE_VELOCITY = 2800;
    private static final double TURRET_POWER_STEP = 0.1;
    private static final double FLYWHEEL_STEP = 20;    // ticks/s per press
    // Where a turret is stopped, degrees from its zero. Short of the 180 it can travel, to leave room to coast.
    private static final double STOP_ANGLE = 170;

    private OdometryHolonomicDrivetrain driveTrain;
    private Intake intake;
    private TestTurret pollenTurret;
    private TestTurret nectarTurret;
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

        // Same servos, encoder connectors and belt teeth as RobotHardware: pollen's encoder is on the intake
        // motor's connector, nectar's on the transfer motor's
        pollenTurret = new TestTurret(hardwareMap.get(CRServo.class, "turretP1"),
                hardwareMap.get(CRServo.class, "turretP2"), intakeMotor, 162.0 / 24);
        nectarTurret = new TestTurret(hardwareMap.get(CRServo.class, "turretN1"),
                hardwareMap.get(CRServo.class, "turretN2"), transferMotor, 208.0 / 24);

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

        if (gamepad1.dpadLeftWasPressed()) pollenTurret.changePower(TURRET_POWER_STEP);
        if (gamepad1.dpadRightWasPressed()) pollenTurret.changePower(-TURRET_POWER_STEP);
        if (gamepad1.leftBumperWasPressed()) nectarTurret.changePower(TURRET_POWER_STEP);
        if (gamepad1.rightBumperWasPressed()) nectarTurret.changePower(-TURRET_POWER_STEP);
        if (gamepad1.aWasPressed()) {
            pollenTurret.power = 0;
            nectarTurret.power = 0;
        }
        if (gamepad1.xWasPressed()) {
            pollenTurret.zero();
            nectarTurret.zero();
        }
        pollenTurret.update();
        nectarTurret.update();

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
        // Turning a turret left should make its angle go up. If it goes down, its servos or encoder are
        // reversed for the main code (see the TODO in RobotHardware).
        pollenTurret.addTelemetry("Pollen turret (0 = shooting left)");
        nectarTurret.addTelemetry("Nectar turret (0 = shooting front)");
        addFlywheelTelemetry("Pollen flywheel", pollen, pollenVelocity, pollenPidf);
        addFlywheelTelemetry("Nectar flywheel", nectar, nectarVelocity, nectarPidf);
        telemetry.addData("Blocker", "%s (servo %.3f)", blockerState, blocker.getPosition());
        telemetry.addData("Flower", "%s (servo %.3f)", flowerState, flower.getPosition());
        telemetry.addLine("Sticks drive | B intake | D-pad L/R pollen turret, LB/RB nectar turret, A stop, X zero | D-pad U/D flywheel (LT: nectar), Y stop | Start blocker, Back flower");
        telemetry.update();
    }

    private void addFlywheelTelemetry(String name, Shooter shooter, double target, PIDFCoefficients pidf) {
        telemetry.addData(name, "target %.0f, measured %.0f ticks/s, %.2f A",
                target, shooter.getVelocity(), shooter.getCurrent());
        telemetry.addData(name + " PIDF (at init)", "P %.2f, I %.2f, D %.2f, F %.2f", pidf.p, pidf.i, pidf.d, pidf.f);
    }

    @Override
    public void stop() {
        pollenTurret.setPower(0);
        nectarTurret.setPower(0);
        pollen.setVelocity(0);
        nectar.setVelocity(0);
        intake.stop();
    }

    // One turret's two servos and its encoder, turned at a set power
    private class TestTurret {
        private final CRServo servo1;
        private final CRServo servo2;
        // The motor whose encoder connector the turret's encoder is plugged into
        private final DcMotorEx encoder;
        private final double ticksPerDegree;
        double power = 0;
        private int ticks = 0;
        private double angle = 0;
        private boolean stoppedAtLimit = false;

        // encoderTurnsPerTurret: turret ring teeth / encoder pulley teeth
        TestTurret(CRServo servo1, CRServo servo2, DcMotorEx encoder, double encoderTurnsPerTurret) {
            this.servo1 = servo1;
            this.servo2 = servo2;
            this.encoder = encoder;
            this.ticksPerDegree = Turret.ENCODER_TICKS_PER_REV * encoderTurnsPerTurret / 360;
            zero();
        }

        void zero() {
            encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            angle = 0;
        }

        void changePower(double change) {
            // Rounded so ten presses one way and ten back land on exactly 0
            power = Range.clip(Math.round((power + change) * 10) / 10.0, -1, 1);
        }

        // Reads the encoder and sends the power. Past STOP_ANGLE and still getting further from zero, the
        // power is cut; it works whichever way the servos and encoder are wired. Power back the other way
        // (toward zero) still goes through.
        void update() {
            ticks = encoder.getCurrentPosition();
            double newAngle = ticks / ticksPerDegree;
            stoppedAtLimit = Math.abs(newAngle) >= STOP_ANGLE && Math.abs(newAngle) > Math.abs(angle);
            if (stoppedAtLimit) power = 0;
            angle = newAngle;
            setPower(power);
        }

        void setPower(double power) {
            servo1.setPower(power);
            servo2.setPower(power);
        }

        void addTelemetry(String name) {
            telemetry.addData(name, "power %.1f, %d ticks, %.1f deg%s", power, ticks, angle,
                    stoppedAtLimit ? "  STOPPED AT LIMIT" : "");
        }
    }
}
