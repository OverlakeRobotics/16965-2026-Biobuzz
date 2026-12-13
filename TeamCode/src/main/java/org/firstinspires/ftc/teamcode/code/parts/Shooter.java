package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

// One flywheel. The robot has two of these (pollen and nectar) that are built in RobotHardware; the motor
// direction is set there, so this class doesn't care which side it is. There's no hood for now, and the
// blocker is shared by both shooters (see Blocker).
@Config
public class Shooter {
    public static double MAX_VELOCITY = 2800; // ticks/s
    // Flywheel velocity PIDF, the same for both shooters. Commented out for now, so the flywheels run on the
    // motor's built-in (default) PIDF. These were last season's values, from a different flywheel. To tune:
    // uncomment these and the line in the constructor. They're sent to the motor once, when the OpMode
    // inits, so a change needs a re-init.
    // public static double velocityP = 500;
    // public static double velocityI = 1.5;
    // public static double velocityD = 5;
    // public static double velocityF = 0;
    // How far the flywheel can be from its target and still count as "at speed" (ticks/s)
    public static double atSpeedTolerance = 100;

    private final DcMotorEx flywheel;

    private double targetVelocity = 0;

    public Shooter(DcMotorEx flywheel) {
        this.flywheel = flywheel;
        this.flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        // this.flywheel.setVelocityPIDFCoefficients(velocityP, velocityI, velocityD, velocityF);
    }

    public void setVelocity(double velocity) {
        targetVelocity = Range.clip(velocity, 0, MAX_VELOCITY);
        flywheel.setVelocity(targetVelocity);
    }

    public double getVelocity() {
        return flywheel.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    // Flywheel motor current in amps. Each call is a hub command, so read it once per loop.
    public double getCurrent() {
        return flywheel.getCurrent(CurrentUnit.AMPS);
    }

    // True when the flywheel is spinning and within atSpeedTolerance of its target
    public boolean isAtSpeed() {
        return targetVelocity > 0 && Math.abs(getVelocity() - targetVelocity) <= atSpeedTolerance;
    }

    // Numbers are added as plain values (not formatted strings) so FTC Dashboard can graph them.
    // Graph "<name> velocity" against "<name> target" to see spin-up and recovery between shots.
    public void addTelemetry(Telemetry telemetry, String name) {
        telemetry.addData(name + " target", targetVelocity);
        telemetry.addData(name + " velocity", getVelocity());
        if (!isAtSpeed()) {
            telemetry.addLine(name.toUpperCase() + " FLYWHEEL NOT AT SPEED");
        }
    }
}
