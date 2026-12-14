package org.firstinspires.ftc.teamcode.code.opmodes.TeleOps;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Blue TeleOp with pollen on its turret. Put the turret shooting out the robot's front
// (toward the intake) before init.
@TeleOp(name = "Blue TeleOp (Pollen Turret)", group = "TeleOp")
public class BlueTurretTeleOp extends BlueTeleOp {
    @Override
    protected boolean pollenOnTurret() {
        return true;
    }
}
