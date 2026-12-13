package org.firstinspires.ftc.teamcode.code.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.FieldMap;
import org.firstinspires.ftc.teamcode.code.RobotHardware;
import org.firstinspires.ftc.teamcode.code.ShotTable;
import org.firstinspires.ftc.teamcode.code.helpers.AutoAimer;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.code.parts.Turret;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

// Drive anywhere and set the flywheels by hand, to find ShotTable values and to test the shooters, turrets
// and intake. Drives exactly like the old Manual Test TeleOp: plain robot-centric velocity drive, nothing from
// BaseTeleOp (which also changes how the robot brakes). Red alliance (shoots into the red HIVE's CELLs).
// Starts on the field center, facing red (-90 degrees), with both turrets in their default position
// (shooting out the robot's left).
//
// Controls (gamepad 1):
//   Sticks             drive (robot-centric)
//   A                  switch the D-pad between POLLEN and NECTAR
//   D-pad up/down      flywheel velocity +/- tuneVelocityStep ticks/s, 0 to Shooter.MAX_VELOCITY (hold to repeat)
//   B                  toggle intake + transfer (starts off)
//   Hold X             reverse intake + transfer
// The turrets always point straight at the CELL. The flywheels stay at the velocities set here wherever the
// robot drives; they start at the ShotTable values for where each turret starts. The blocker is always open,
// so the intake is what starts and stops shooting. Each shooter's "entry" line is a row for its ShotTable
// (POLLEN or NECTAR), with the turret's position already converted to the table's quadrant, so a shot tuned
// on either side of the HIVE can be copied straight in.
@Config
@TeleOp(name = "Shot Tuner", group = "TeleOp")
public class ShotTuner extends OpMode {
    public static double driveVelocity = 2800;
    public static double tuneVelocityStep = 28;   // ticks/s per step, 1% of Shooter.MAX_VELOCITY
    public static double repeatDelay = 0.3;       // seconds a D-pad button is held before it starts repeating
    public static double repeatInterval = 0.08;   // seconds between repeated steps

    private RobotHardware robot;
    private OdometryHolonomicDrivetrain driveTrain;
    private AutoAimer autoAimer;
    private boolean intakeOn = false;
    private boolean nectarSelected = false;

    // The velocities being tuned (ticks/s)
    private double pollenVelocity, nectarVelocity;
    private final Stepper velocityStepper = new Stepper();

    @Override
    public void init() {
        // Sends telemetry to the Driver Station and the dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware(hardwareMap);
        driveTrain = robot.createDrivetrain();
        autoAimer = new AutoAimer(robot, driveTrain::getPosition, true);
        robot.zeroTurrets();
    }

    @Override
    public void start() {
        // Start on the field center, facing the red side of the HIVE (-Y in FieldMap)
        driveTrain.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, -90));
        pollenVelocity = Range.clip(autoAimer.getVelocity(robot.pollenTurret, ShotTable.POLLEN), 0, Shooter.MAX_VELOCITY);
        nectarVelocity = Range.clip(autoAimer.getVelocity(robot.nectarTurret, ShotTable.NECTAR), 0, Shooter.MAX_VELOCITY);
    }

    @Override
    public void loop() {
        driveTrain.updatePosition();
        driveTrain.setVelocityDrive(
                -gamepad1.left_stick_y * driveVelocity,
                -gamepad1.left_stick_x * driveVelocity,
                -gamepad1.right_stick_x * driveVelocity
        );

        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
        }
        if (gamepad1.x) {
            robot.intake.reverse();
        } else if (intakeOn) {
            robot.intake.in();
        } else {
            robot.intake.stop();
        }

        adjustShooters();
        robot.setShooterVelocities(pollenVelocity, nectarVelocity);
        autoAimer.aimTurrets();
        robot.blocker.open();

        driveTrain.drive();
        addTelemetry();
    }

    private void adjustShooters() {
        if (gamepad1.aWasPressed()) {
            nectarSelected = !nectarSelected;
        }
        double change = velocityStepper.step(gamepad1.dpad_up, gamepad1.dpad_down) * tuneVelocityStep;
        if (nectarSelected) {
            nectarVelocity = Range.clip(nectarVelocity + change, 0, Shooter.MAX_VELOCITY);
        } else {
            pollenVelocity = Range.clip(pollenVelocity + change, 0, Shooter.MAX_VELOCITY);
        }
    }

    // Only what's needed while tuning: where the robot is, which CELL, which shooter the D-pad changes, and
    // for each shooter its ShotTable entry and measured velocity and turret angle
    private void addTelemetry() {
        Pose2D pose = driveTrain.getPosition();
        telemetry.addData("Runtime (s)", "%.1f", getRuntime());   // keeps counting while telemetry is live
        telemetry.addData("Position (Pinpoint)", "X %.1f in, Y %.1f in, heading %.1f deg",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
        autoAimer.addTelemetry(telemetry);
        telemetry.addData("D-pad controls", nectarSelected ? "NECTAR" : "POLLEN");
        addShooterLines("Pollen", robot.pollen, robot.pollenTurret);
        addShooterLines("Nectar", robot.nectar, robot.nectarTurret);
        telemetry.addLine("Sticks drive | A pollen/nectar | D-pad up/down velocity | B intake, hold X reverse");
        telemetry.update();
    }

    // The entry in ShotPoint order (x, y, velocity), then what the shooter is doing
    private void addShooterLines(String name, Shooter shooter, Turret turret) {
        FieldMap.Point table = autoAimer.getTablePosition(turret);
        telemetry.addData(name + " entry", "%.1f, %.1f, %.0f", table.x, table.y, shooter.getTargetVelocity());
        telemetry.addData(name, "current %.0f ticks/s", shooter.getVelocity());
        // Where the turret is, where it's turning to and where it should end up (0 = shooting out the left)
        turret.addTelemetry(telemetry, name);
    }

    // Two buttons that step a value up/down: one step when pressed, then repeating while held
    private static class Stepper {
        private final ElapsedTime heldTimer = new ElapsedTime();
        private int direction = 0;
        private double nextStepTime = 0;

        // +1 / -1 on the loops that should take a step, else 0
        int step(boolean plus, boolean minus) {
            int newDirection = plus == minus ? 0 : plus ? 1 : -1;
            if (newDirection != direction) {
                direction = newDirection;
                heldTimer.reset();
                nextStepTime = 0;
            }
            if (direction == 0 || heldTimer.seconds() < nextStepTime) return 0;
            nextStepTime = nextStepTime == 0 ? repeatDelay : nextStepTime + repeatInterval;
            return direction;
        }
    }
}
