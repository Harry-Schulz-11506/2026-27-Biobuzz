package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Arrays;
import java.util.List;

/** Red 1 Tip, built from Red_1_Tip.pp.json. What each path does is in its NAME (see NamedPathAuto). */
@Autonomous(name = "Red1Tip", group = "Autonomous")
public class Red1Tip extends NamedPathAuto {

    @Override protected double startX() { return 56; }
    @Override protected double startY() { return 8; }
    @Override protected double startHeadingDeg() { return 180; }

    @Override
    protected List<Step> steps() {
        return Arrays.asList(
                new Step("Shoot at start and intake while moving (0.7)", 6.7826, 7.8295).heading(180, 180),
                new Step("Shoot at end (1)", 56.8122, 9.5746).tangentReverse(),
                new Step("Turret homed at end (1)", 11.3837, 92.2454).via(15.2880, 40.2814).heading(180, 180)
        );
    }
}