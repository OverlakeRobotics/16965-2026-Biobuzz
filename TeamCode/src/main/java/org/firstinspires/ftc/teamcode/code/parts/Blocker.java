package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Servo;

// Blocker that holds the balls back from both shooters. It's one servo, chained to both shooters'
// blockers, so opening it lets both shooters fire. Starts closed.
@Config
public class Blocker {
    // Closed (balls blocked) is where the servo is zeroed (position 0); open is 60 degrees from there.
    // Checked on the robot: the other way round let the balls through at init. Positions assume the servo
    // turns 300 degrees from position 0 to 1 (60 / 300 = 0.2). TODO: confirm for the servo used.
    public static double openPos = 0.2;
    public static double closedPos = 0.0;

    private final Servo servo;
    private boolean open;

    public Blocker(Servo servo) {
        this.servo = servo;
        close();
    }

    public void open() {
        servo.setPosition(openPos);
        open = true;
    }

    public void close() {
        servo.setPosition(closedPos);
        open = false;
    }

    // What the blocker was last told to do (a servo can't report where it actually is)
    public boolean isOpen() {
        return open;
    }
}
