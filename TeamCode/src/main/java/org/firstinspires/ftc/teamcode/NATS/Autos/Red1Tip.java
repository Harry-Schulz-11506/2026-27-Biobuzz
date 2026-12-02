package org.firstinspires.ftc.teamcode.NATS.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.NamedPathAuto;

import java.util.Arrays;
import java.util.List;

/**
 * Red 1 Tip, built from Red 1 Tip.pp.json.
 * What each path does is in its NAME (see NamedPathAuto); the points below are the path file's points.
 */
@Autonomous(name = "Red1Tip", group = "Autonomous")
public class Red1Tip extends NamedPathAuto {

    @Override protected double startX() { return 56; }
    @Override protected double startY() { return 8; }
    @Override protected double startHeadingDeg() { return 90; } // startPoint.headingDeg in the path file

    @Override
    protected List<Step> steps() {
        return Arrays.asList(
                // Preload: shoot where we stand, then drive the pollen line intaking (0.7 = max speed)
                new Step("Shoot at start and intake while moving (0.7)", 6.7826, 7.8295).heading(180, 180),
                // Back across the field, shoot at the end of the line
                new Step("Shoot at end (1)", 56.8122, 8.5746).tangentReverse(),
                // Up the side to the scoring side, turret back to 0 deg at the end
                new Step("Turret homed at end (1)", 11.3837, 92.2454).via(15.2880, 40.2814).heading(180, 180)
        );
    }
}