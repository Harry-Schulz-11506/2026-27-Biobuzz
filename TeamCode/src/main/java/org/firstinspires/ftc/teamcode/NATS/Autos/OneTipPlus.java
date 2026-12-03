package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Arrays;
import java.util.List;

/**
 * 1 Tip Plus, built from OneTipPlus.pp.json. What each path does is in its NAME (see NamedPathAuto):
 *   1-2. shoot the preload, intake along the wall, then back to the start spot and shoot
 *   3-7. flower down, then the intake lines at the red flower (0.5 s wait at the end of the pushes)
 *   8.   flower up, drive to the top and shoot
 *   9.   flower up and turret home. If the 30 s timer ends on this path, the drive motors are cut and float.
 */
@Autonomous(name = "1 Tip Plus", group = "Autonomous")
public class OneTipPlus extends NamedPathAuto {

    @Override protected double startX() { return 56; }
    @Override protected double startY() { return 8; }
    @Override protected double startHeadingDeg() { return 180; }

    @Override
    protected List<Step> steps() {
        return Arrays.asList(
                new Step("Shoot at start and intake while moving (0.7)", 6.7826, 7.8295).heading(180, 180),
                new Step("Intake Shoot at end", 55.7837, 8.7034).tangentReverse(),
                new Step("Flower Down", 21.8581, 47.2133).heading(180, 180),
                new Step("Intake wait 0.5sec at end flower down", 9.8347, 47.0780).heading(180, 180),
                new Step("Intake flower down", 18.2727, 47.1868).tangentReverse(),
                new Step("Intake wait 0.5sec at end flower down", 10.0949, 46.4757).heading(180, 180),
                new Step("Intake flower down", 20.9712, 47.6375).heading(180, 180),
                new Step("Flower Up shoot at end ", 30.6425, 133.5055).heading(180, 180),
                new Step("Flower up home turret", 10.1317, 118.0296).tangentReverse()
        );
    }
}