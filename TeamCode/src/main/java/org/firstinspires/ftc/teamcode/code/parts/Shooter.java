package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// One flywheel. The robot has two of these (pollen and nectar) that are built in RobotHardware; the motor
// direction is set there, so this class doesn't care which side it is. There's no hood for now, and the
// blocker is shared by both shooters (see Blocker).
@Config
public class Shooter {
    public static double MAX_VELOCITY = 2800; // ticks/s
    // How far the flywheel can be from its target and still count as "at speed" (ticks/s)
    public static double atSpeedTolerance = 100;

    private final DcMotorEx flywheel;
    // Owned by RobotHardware so each shooter can be tuned separately from the dashboard
    private final PIDFCoefficients pidf;
    private final PIDFCoefficients appliedPidf = new PIDFCoefficients();

    private double targetVelocity = 0;

    public Shooter(DcMotorEx flywheel, PIDFCoefficients pidf) {
        this.flywheel = flywheel;
        this.flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        this.pidf = pidf;
        // NaN means "not tuned yet": start from the motor's built-in coefficients so the dashboard
        // shows the real values
        if (Double.isNaN(pidf.p)) {
            PIDFCoefficients motorDefault = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            pidf.p = motorDefault.p;
            pidf.i = motorDefault.i;
            pidf.d = motorDefault.d;
            pidf.f = motorDefault.f;
        }
        applyPidf();
    }

    public void setVelocity(double velocity) {
        applyPidf();
        targetVelocity = Range.clip(velocity, 0, MAX_VELOCITY);
        flywheel.setVelocity(targetVelocity);
    }

    // Sends the PIDF to the motor only when it changed on the dashboard, since each send is a hub command
    private void applyPidf() {
        if (pidf.p == appliedPidf.p && pidf.i == appliedPidf.i && pidf.d == appliedPidf.d && pidf.f == appliedPidf.f) {
            return;
        }
        flywheel.setVelocityPIDFCoefficients(pidf.p, pidf.i, pidf.d, pidf.f);
        appliedPidf.p = pidf.p;
        appliedPidf.i = pidf.i;
        appliedPidf.d = pidf.d;
        appliedPidf.f = pidf.f;
    }

    public double getVelocity() {
        return flywheel.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocity;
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
