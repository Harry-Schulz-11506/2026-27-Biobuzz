package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Arrays;
import java.util.List;

/**
 * Red 2 Tip, built from Red 2 Tip.pp (3).json.
 * What each path does is in its NAME (see NamedPathAuto); the points below are the path file's points.
 */
@Autonomous(name = "Red2Tip", group = "Autonomous")
public class Red2Tip extends NamedPathAuto {

    @Override protected double startX() { return 56; }
    @Override protected double startY() { return 8; }
    @Override protected double startHeadingDeg() { return 180; }

    @Override
    protected List<Step> steps() {
        return Arrays.asList(
                // Preload: shoot where we stand, then drive the pollen line intaking (0.7 = max speed)
                new Step("Shoot at start and intake while driving (0.7)", 8.4016, 8.1533).heading(180, 180),
                // Up to the scoring side, shoot at the end of the line
                new Step("Shoot at End", 61.3805, 128.0230)
                        .via(47.5495, 85.2841).via(4.8415, 113.5495).heading(180, 180),
                // Down to the pollen at the bottom of the field
                new Step("Flower Down (1)", 18.4090, 46.8681).via(23.1097, 103.2072).heading(180, 180),
                new Step("Intake while driving (0.5)", 11.9017, 46.7191).heading(180, 180),
                new Step("Intake while driving (0.5)", 11.8042, 46.8645).heading(180, 180),
                new Step("Drive", 15.5557, 46.9437).tangentReverse(),
                // Back up to the hive, flower up and shoot at the end
                new Step("Flower up shoot at end(1)", 61.3517, 128.6986).via(15.8382, 102.1967).heading(180, 90),
                // Second pollen stop on the scoring side
                new Step("Flower down (1)", 47.5946, 121.2692).heading(90, 90),
                new Step("Intake (0.5)", 47.2021, 130.2653).heading(90, 90),
                new Step("Intake (0.5)", 47.3645, 130.8492).heading(90, 90),
                new Step("Intake", 47.2829, 124.9679).tangentReverse(),
                // Up to the hive, flower up and shoot at the end
                new Step("Flower up and shoot at end (1)", 61.4810, 128.2186).heading(90, 90),
                // Turret back to 0 deg
                new Step("Home Turret (1)", 13.9032, 121.9105).heading(90, 90)
        );
    }
}