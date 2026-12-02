package org.firstinspires.ftc.teamcode.NATS.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Arrays;
import java.util.List;

/** Red 2 Tip, built from Red_2_Tip.pp.json. What each path does is in its NAME (see NamedPathAuto). */
@Autonomous(name = "Red2Tip", group = "Autonomous")
public class Red2Tip extends NamedPathAuto {

    /** Inches the two shots move directly away from their goal (shoot from farther back). */
    public static double SHOT_BACK_IN = 6;

    /** The flower intake lines are this many inches shorter than the path file. */
    public static double INTAKE_SHORTEN_IN = 2;

    /** Wait at the end of each of the six flower intake lines (intake keeps running). */
    public static long INTAKE_END_DELAY_MS = 1000;

    @Override protected double startX() { return 56; }
    @Override protected double startY() { return 8; }
    @Override protected double startHeadingDeg() { return 180; }

    @Override
    protected List<Step> steps() {
        return Arrays.asList(
                new Step("Shoot at start and intake while driving (0.7)", 8.4016, 8.1533).heading(180, 180),
                new Step("Shoot at end (1)", 56.2591, 7.8866).heading(180, 180).back(SHOT_BACK_IN),
                new Step("Flower Down (1)", 18.4090, 46.8681).heading(180, 180),
                new Step("Intake while driving (0.5)", 9.6586, 46.7191).heading(180, 180).shorten(INTAKE_SHORTEN_IN).hold(INTAKE_END_DELAY_MS),
                new Step("Intake while driving (0.5)", 13.3965, 46.7076).heading(180, 180).shorten(INTAKE_SHORTEN_IN).hold(INTAKE_END_DELAY_MS),
                new Step("Intake while driving (0.5)", 9.9350, 46.8645).heading(180, 180).shorten(INTAKE_SHORTEN_IN).hold(INTAKE_END_DELAY_MS),
                new Step("Drive (1)", 18.2055, 47.5179).heading(180, 180),
                new Step("Flower up (1)", 59.4825, 124.3994).via(15.8382, 102.1967).heading(180, 90),
                new Step("Flower down (1)", 47.5946, 121.2692).heading(90, 90),
                new Step("Intake (0.5)", 47.2021, 131.9476).heading(90, 90).shorten(INTAKE_SHORTEN_IN).hold(INTAKE_END_DELAY_MS),
                new Step("Intake (0.5)", 47.2899, 125.2708).heading(90, 90).shorten(INTAKE_SHORTEN_IN).hold(INTAKE_END_DELAY_MS),
                new Step("Intake (0.5)", 46.9907, 132.9054).heading(90, 90).shorten(INTAKE_SHORTEN_IN).hold(INTAKE_END_DELAY_MS),
                new Step("Drive Only (1)", 46.5663, 124.1731).tangentReverse(),
                new Step("Flower up and shoot at end (1)", 58.4902, 123.9193).heading(90, 90).back(SHOT_BACK_IN),
                new Step("Home Turret (1)", 13.9032, 121.9105).heading(90, 90)
        );
    }
}