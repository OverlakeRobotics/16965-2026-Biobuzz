package org.firstinspires.ftc.teamcode.code.helpers;

// LIMELIGHT: the whole class is commented out while the limelight isn't used (see RobotHardware).
/* LIMELIGHT:

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.code.RobotHardware;

// How many balls the robot is holding: POLLEN (yellow) and NECTAR (red or blue, counted together because
// both leave through the nectar shooter).
//
// Balls coming in and going back out through the intake are counted by the Limelight over the intake. The
// counting runs on the camera, in the Python script in pipeline 0 (ball_counter_snapscript.py), so no ball
// is missed between robot loops. The camera sends running totals and this class adds the changes.
//
// Balls leaving through a shooter are counted here, from that flywheel's motor current: a shot shows up as
// a sudden change from the current the flywheel was drawing just before.
//
// update() must run every loop, after the blocker and intake have been set for that loop.
@Config
public class BallCounter {
    // How far a flywheel's current moves from its steady value when a ball goes through, in amps.
    // Negative = the current drops, positive = it jumps up.
    // TODO: sample value, not calibrated. Graph "Pollen current" / "Nectar current" while shooting.
    public static double shotCurrentChange = -1.0;
    // A ball that got past the blocker just before it closed still reaches the flywheel, so shots keep
    // counting for this long after the blocker closes (seconds). TODO: sample value, not calibrated.
    public static double shotWindowSeconds = 0.5;
    // How quickly the steady current follows the measured one (fraction of the difference per loop)
    public static double steadyCurrentGain = 0.1;

    // Where the camera script puts things in llpython
    private static final int FRAME = 0;
    private static final int POLLEN_IN = 1, POLLEN_OUT = 2, RED_IN = 3, RED_OUT = 4, BLUE_IN = 5, BLUE_OUT = 6;
    private static final int POLLEN_SEEN = 7, RED_SEEN = 8, BLUE_SEEN = 9;

    // Static so TeleOp carries on from the counts Auto ended with (like BaseAuto.lastPose)
    private static int pollen = 0;
    private static int nectar = 0;

    private final RobotHardware robot;
    private final Limelight3A limelight;
    private final ShotDetector pollenShots = new ShotDetector();
    private final ShotDetector nectarShots = new ShotDetector();
    private final ElapsedTime timer = new ElapsedTime();
    private double blockerLastOpen = Double.NEGATIVE_INFINITY;   // timer seconds

    // The camera's totals the last time they were read. Null until the first reading, so whatever the
    // camera counted before this OpMode isn't added.
    private double[] lastTotals = null;
    private int sentIntakeDirection = 0;
    private double pollenCurrent = 0;
    private double nectarCurrent = 0;

    public BallCounter(RobotHardware robot) {
        this.robot = robot;
        limelight = robot.limelight;
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    // For the start of a match. TODO: balls preloaded before Auto aren't seen by the camera.
    public static void reset() {
        pollen = 0;
        nectar = 0;
    }

    public int getPollen() {
        return pollen;
    }

    public int getNectar() {
        return nectar;
    }

    public void update() {
        updateFromCamera();
        updateFromShooters();
    }

    private void updateFromCamera() {
        // Not connected means the result is old (or the made-up empty one the SDK gives before the first
        // real one). The totals keep running on the camera, so nothing is lost by waiting.
        if (!limelight.isConnected()) return;

        // The script uses the intake direction to settle balls that hide behind the outer wheels. Sending
        // it is a web request that holds up the loop, so it's only sent when it changes.
        int intakeDirection = robot.intake.getDirection();
        if (intakeDirection != sentIntakeDirection) {
            limelight.updatePythonInputs(intakeDirection, 0, 0, 0, 0, 0, 0, 0);
            sentIntakeDirection = intakeDirection;
        }

        double[] totals = limelight.getLatestResult().getPythonOutput();
        if (lastTotals != null) {
            if (startedAgain(totals)) {
                lastTotals = new double[totals.length];
            }
            pollen += added(totals, POLLEN_IN) - added(totals, POLLEN_OUT);
            nectar += added(totals, RED_IN) + added(totals, BLUE_IN) - added(totals, RED_OUT) - added(totals, BLUE_OUT);
        }
        lastTotals = totals;
        pollen = Math.max(pollen, 0);
        nectar = Math.max(nectar, 0);
    }

    // The script restarted or its totals were reset, so they are counting up from 0 again: the frame
    // number or one of the totals went backwards.
    private boolean startedAgain(double[] totals) {
        for (int i = FRAME; i <= BLUE_OUT; i++) {
            if (totals[i] < lastTotals[i]) return true;
        }
        return false;
    }

    private int added(double[] totals, int index) {
        return (int) Math.round(totals[index] - lastTotals[index]);
    }

    private void updateFromShooters() {
        if (robot.blocker.isOpen()) {
            blockerLastOpen = timer.seconds();
        }
        // Balls can only reach the flywheels through the open blocker. Without this, the current changing
        // because the target speed changed would count as shots.
        boolean feeding = timer.seconds() - blockerLastOpen <= shotWindowSeconds;

        pollenCurrent = robot.pollen.getCurrent();
        nectarCurrent = robot.nectar.getCurrent();
        if (pollenShots.update(pollenCurrent, feeding)) {
            pollen = Math.max(pollen - 1, 0);
        }
        if (nectarShots.update(nectarCurrent, feeding)) {
            nectar = Math.max(nectar - 1, 0);
        }
    }

    // Numbers are added as plain values (not formatted strings) so FTC Dashboard can graph them
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Balls", "Pollen %d, Nectar %d", pollen, nectar);
        boolean cameraLive = limelight.isConnected() && lastTotals != null;
        // The frame number keeps going up while the camera script is running
        telemetry.addData("Ball camera", cameraLive ? "frame " + (long) lastTotals[FRAME] : "NOT CONNECTED");
        if (cameraLive) {
            // The balls under the intake right now, to check the camera finds a ball before it's counted
            telemetry.addData("Camera sees", "Pollen %d, Red %d, Blue %d",
                    (int) lastTotals[POLLEN_SEEN], (int) lastTotals[RED_SEEN], (int) lastTotals[BLUE_SEEN]);
        }
        telemetry.addData("Pollen current", pollenCurrent);
        telemetry.addData("Nectar current", nectarCurrent);
    }

    // Watches one flywheel's current for shots
    private static class ShotDetector {
        private double steadyCurrent = Double.NaN;
        private boolean inShot = false;

        // True once per shot: on the loop the current gets shotCurrentChange away from its steady value
        boolean update(double current, boolean feeding) {
            if (Double.isNaN(steadyCurrent)) {
                steadyCurrent = current;
            }
            // How far the current has moved in the direction a shot moves it, as a fraction of a full shot
            double shotFraction = (current - steadyCurrent) / shotCurrentChange;
            if (!feeding) {
                inShot = false;
            } else if (inShot) {
                // Still the same ball until the current is most of the way back. The steady value waits.
                inShot = shotFraction > 0.5;
                return false;
            } else if (shotFraction >= 1) {
                inShot = true;
                return true;
            }
            steadyCurrent += steadyCurrentGain * (current - steadyCurrent);
            return false;
        }
    }
}
*/
