package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Servo;

// The blocker: one servo that opens and closes both shooters' blockers together (they're chained to each
// other). Closed keeps balls away from the flywheels. Starts closed.
@Config
public class Blocker {
    // Closed is the servo's position 0, and the blockers turn clockwise to close.
    // TODO: measure the open position with the chain on; 0.16 is what each blocker used before it.
    public static double openPos = 0.16;
    public static double closedPos = 0.0;

    private final Servo servo;

    public Blocker(Servo servo) {
        this.servo = servo;
        close();
    }

    public void open() {
        servo.setPosition(openPos);
    }

    public void close() {
        servo.setPosition(closedPos);
    }
}
