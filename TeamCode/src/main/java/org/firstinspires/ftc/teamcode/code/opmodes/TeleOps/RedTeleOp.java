package org.firstinspires.ftc.teamcode.code.opmodes.TeleOps;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.code.helpers.BaseTeleOp;

@TeleOp(name = "Red TeleOp", group = "TeleOp")
public class RedTeleOp extends BaseTeleOp {
    @Override
    protected boolean isRedAlliance() {
        return true;
    }
}
