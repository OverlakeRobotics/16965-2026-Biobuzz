package org.firstinspires.ftc.teamcode.code.opmodes.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.code.helpers.BaseAuto;

// RED: shoots the RIGHT CELL from the corner, picks up the GARDEN, shoots it from the same corner spot,
// and parks
@Autonomous(name = "Red Auto Main", group = "Autonomous")
public class RedAutoMain extends BaseAuto {
    @Override
    public void init() {
        super.readJson = true;
        super.jsonFilename = "pathJsons/biobuzz/MainRed.json";
        super.init();
    }
}
