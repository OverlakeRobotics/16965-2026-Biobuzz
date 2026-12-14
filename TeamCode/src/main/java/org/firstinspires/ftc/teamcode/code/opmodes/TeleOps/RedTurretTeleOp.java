package org.firstinspires.ftc.teamcode.code.opmodes.TeleOps;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Red TeleOp with pollen on its turret. Put the turret shooting out the robot's front
// (toward the intake) before init.
@TeleOp(name = "Red TeleOp (Pollen Turret)", group = "TeleOp")
public class RedTurretTeleOp extends RedTeleOp {
    @Override
    protected boolean pollenOnTurret() {
        return true;
    }
}
