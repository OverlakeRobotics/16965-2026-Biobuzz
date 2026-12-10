package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Servo;

// Blocker that holds the balls back from both shooters. It's one servo, chained to both shooters'
// blockers, so opening it lets both shooters fire. Starts closed.
@Config
public class Blocker {
    // Closed is the servo's position 0, and the blockers turn clockwise to close.
    // TODO: measure the open position with the chain on; 0.16 is what each blocker used before it.
    public static double openPos = 0.16;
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
