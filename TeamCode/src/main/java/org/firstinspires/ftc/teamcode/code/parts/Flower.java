package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Servo;

// Flower mechanism (picks up from the flower): one servo. Starts open (up).
@Config
public class Flower {
    // Degrees from where the servo is zeroed (position 0): up (open) is 145, down (closed, collecting) is 10.
    // Positions assume the servo turns 300 degrees from position 0 to 1 (145 / 300 and 10 / 300).
    // TODO: confirm for the servo used.
    public static double openPos = 0.4833;
    public static double closedPos = 0.0333;

    private final Servo servo;
    private boolean open;

    public Flower(Servo servo) {
        this.servo = servo;
        open();
    }

    public void open() {
        open = true;
        servo.setPosition(openPos);
    }

    public void close() {
        open = false;
        servo.setPosition(closedPos);
    }

    public void toggle() {
        if (open) close();
        else open();
    }

    public boolean isOpen() {
        return open;
    }
}
