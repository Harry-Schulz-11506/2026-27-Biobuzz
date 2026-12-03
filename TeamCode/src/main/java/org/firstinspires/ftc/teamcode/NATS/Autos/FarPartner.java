package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Arrays;
import java.util.List;

/**
 * Far Partner, built from Far_Partner.pp.json. What each path does is in its NAME (see NamedPathAuto):
 *   1. shoot the preload at the start, curve to the top flower (flower intake goes down half way)
 *   2-4. intake lines at the top flower (flower down, 0.5 s waits)
 *   5. curve back (flower intake goes up half way) and shoot at the end
 *   6. home the turret
 */
@Autonomous(name = "Far Partner", group = "Autonomous")
public class FarPartner extends NamedPathAuto {

    @Override protected double startX() { return 30.7284; }
    @Override protected double startY() { return 133.1048; }
    @Override protected double startHeadingDeg() { return 180; }

    /** Turret aim offset for this auto: -10 deg on top of RobotConfig.TURRET_AIM_OFFSET_DEG. */
    @Override protected double turretOffsetDeg() { return -10; }

    @Override
    protected List<Step> steps() {
        return Arrays.asList(
                new Step("Shoot at start Flower Down midway", 46.8103, 113.4856).via(23.0040, 106.1469).heading(180, 90),
                new Step("Intake FLower down wait 0.5s at end ", 46.8973, 130.7867).heading(90, 90),
                new Step("Intake FLower down", 46.6952, 118.4332).heading(90, 90),
                new Step("Intake FLower down wait 0.5s at end ", 47.2212, 131.0839).heading(90, 90),
                new Step("Flower up midway shoot at end", 32.1641, 130.5260).via(48.6880, 89.3780).via(16.9870, 116.4822).heading(90, 180),
                new Step("Home turret", 14.7921, 119.3132).heading(90, 180)
        );
    }
}