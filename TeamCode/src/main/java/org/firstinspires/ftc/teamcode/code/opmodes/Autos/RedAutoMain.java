package org.firstinspires.ftc.teamcode.code.opmodes.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.code.helpers.BaseAuto;

// RED: shoots the RIGHT CELL from the corner, picks up the GARDEN and shoots it again, then twice picks up
// from a FLOWER and shoots the LEFT CELL from its corner, and parks
@Autonomous(name = "Red Auto Main", group = "Autonomous")
public class RedAutoMain extends BaseAuto {
    @Override
    public void init() {
        super.readJson = true;
        super.jsonFilename = "pathJsons/biobuzz/MainRed.json";
        super.init();
    }
}
