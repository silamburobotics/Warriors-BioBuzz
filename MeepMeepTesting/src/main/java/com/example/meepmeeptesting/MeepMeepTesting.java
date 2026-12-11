package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.IOException;
import java.io.InputStream;
import javax.imageio.ImageIO;

/**
 * Visualizes TeamCode FirstRunSpline.java.
 *
 * Each drive step in FirstRunSpline creates its own actionBuilder(currentPose), so every
 * segment starts with its tangent equal to the robot heading. This file mirrors that by
 * building one action per step (instead of one chained builder) and assumes the robot
 * ends each step exactly at the planned pose.
 */
public class MeepMeepTesting {

    // --- Parameters copied from FirstRunSpline.java (keep in sync) ---
    static double REARWARD_INIT_IN = 3.0;
    static double SPINUP_WAIT_SEC = 2.0;
    static double SHOOT_WAIT_SEC = 3.0;
    static double SHOOT_WAIT_SEC_2 = 3.0;
    static double PICKUP_WAIT_SEC = 1.0;
    static double INTAKE_AFTER_THIRD_SEC = 1.0;

    static double SPLINE_REARWARD_IN = 13.0;
    static double SPLINE_RIGHT_IN = 48.0;
    static double SPLINE_FORWARD_IN = 15.0;

    static double SECOND_SPLINE_REARWARD_IN = 12.0;
    static double SECOND_SPLINE_LEFT_IN = 12.0;
    static double SECOND_SPLINE_TURN_DEG = -45.0;

    static double THIRD_SPLINE_TURN_DEG = -45.0;
    static double THIRD_INTAKE_X = 30.0, THIRD_INTAKE_Y = -30.0; // field
    static double THIRD_END_X = 24.0, THIRD_END_Y = -52.0;       // field

    static double FOURTH_SPLINE_REARWARD_IN = 12.0;
    static double FOURTH_SPLINE_RIGHT_IN = 45.0;
    static double FOURTH_SPLINE_FORWARD_IN = 12.0;

    /** Rotates a robot-relative (forward, left) offset into the field frame. */
    static Vector2d rotate(double fwd, double left, double heading) {
        return new Vector2d(
                fwd * Math.cos(heading) - left * Math.sin(heading),
                fwd * Math.sin(heading) + left * Math.cos(heading));
    }

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        // Start: x=60", y=-16", facing right (+X, 0 deg)
        Pose2d pose = new Pose2d(60, -16, Math.toRadians(0));

        // STEP 1: moveAlongHeading(-REARWARD_INIT_IN)
        double h = pose.heading.toDouble();
        Vector2d p1 = new Vector2d(
                pose.position.x - REARWARD_INIT_IN * Math.cos(h),
                pose.position.y - REARWARD_INIT_IN * Math.sin(h));
        Action step1 = myBot.getDrive().actionBuilder(pose)
                .strafeTo(p1)
                .build();
        pose = new Pose2d(p1, h);

        // STEP 2: shootFourBalls() -> spin-up + shoot
        Action step2 = new SleepAction(SPINUP_WAIT_SEC + SHOOT_WAIT_SEC);

        // STEP 3: executeSplineTrajectory()
        // FirstRunSpline uses un-rotated offsets because its localizer starts at heading 0.
        // Here the bot starts at a field heading, so rotate those offsets/tangents by it to
        // draw the same robot-relative path.
        h = pose.heading.toDouble();
        Vector2d waypoint = pose.position.plus(rotate(-SPLINE_REARWARD_IN, -SPLINE_RIGHT_IN * 0.5, h));
        Vector2d t1Target = pose.position.plus(rotate(-SPLINE_REARWARD_IN + SPLINE_FORWARD_IN, -SPLINE_RIGHT_IN, h));
        Action step3 = myBot.getDrive().actionBuilder(pose)
                .setTangent(h + Math.toRadians(180.0)) // start moving rearward, not forward
                .splineToConstantHeading(waypoint, h + Math.toRadians(-90.0))
                .splineToConstantHeading(t1Target, h + Math.toRadians(0.0))
                .build();
        pose = new Pose2d(t1Target, pose.heading.toDouble());

        // STEP 4: lowerAndStartIntake() + wait to pick balls
        Action step4 = new SleepAction(PICKUP_WAIT_SEC);

        // STEP 5: executeSecondSplineTrajectory()
        h = pose.heading.toDouble();
        double dx2 = -SECOND_SPLINE_REARWARD_IN * Math.cos(h) - SECOND_SPLINE_LEFT_IN * Math.sin(h);
        double dy2 = -SECOND_SPLINE_REARWARD_IN * Math.sin(h) + SECOND_SPLINE_LEFT_IN * Math.cos(h);
        Pose2d t2Target = new Pose2d(
                new Vector2d(pose.position.x + dx2, pose.position.y + dy2),
                h + Math.toRadians(SECOND_SPLINE_TURN_DEG));
        Action step5 = myBot.getDrive().actionBuilder(pose)
                .setTangent(h + Math.toRadians(180.0)) // start moving rearward
                .splineToSplineHeading(t2Target, Math.atan2(dy2, dx2))
                .build();
        pose = t2Target;

        // STEP 6: shootAfterSecondTrajectory()
        Action step6 = new SleepAction(SHOOT_WAIT_SEC_2);

        // STEP 7: executeThirdSplineTrajectory() - rearward arc to intake point, then to end point
        h = pose.heading.toDouble();
        double endHeading = h + Math.toRadians(THIRD_SPLINE_TURN_DEG);
        Vector2d intakePos = new Vector2d(THIRD_INTAKE_X, THIRD_INTAKE_Y);
        Vector2d endPos = new Vector2d(THIRD_END_X, THIRD_END_Y);
        double returnTangent = Math.atan2(endPos.y - intakePos.y, endPos.x - intakePos.x);
        Action step7 = myBot.getDrive().actionBuilder(pose)
                .setTangent(h + Math.toRadians(180.0)) // start moving rearward
                .splineToLinearHeading(new Pose2d(intakePos, endHeading), endHeading + Math.PI)
                .setTangent(returnTangent) // reverse: stop at intake point, then to end point
                .splineToConstantHeading(endPos, returnTangent)
                .build();

        pose = new Pose2d(endPos, endHeading);

        // Keep intake running after trajectory 3
        Action step7b = new SleepAction(INTAKE_AFTER_THIRD_SEC);

        // STEP 8: executeFourthSplineTrajectory() (12" rearward, 45" right, 12" forward)
        h = pose.heading.toDouble();
        Vector2d wp4 = pose.position.plus(rotate(-FOURTH_SPLINE_REARWARD_IN, -FOURTH_SPLINE_RIGHT_IN * 0.5, h));
        Vector2d t4Target = pose.position.plus(
                rotate(-FOURTH_SPLINE_REARWARD_IN + FOURTH_SPLINE_FORWARD_IN, -FOURTH_SPLINE_RIGHT_IN, h));
        Action step8 = myBot.getDrive().actionBuilder(pose)
                .setTangent(h + Math.toRadians(180.0)) // start moving rearward
                .splineToConstantHeading(wp4, h + Math.toRadians(-90.0))
                .splineToConstantHeading(t4Target, h + Math.toRadians(0.0))
                .build();
        System.out.printf("Traj4 waypoint (%.1f, %.1f) -> end (%.1f, %.1f) @ %.0f deg%n",
                wp4.x, wp4.y, t4Target.x, t4Target.y, Math.toDegrees(h));

        // STEP 9: stopEverything() -> no motion

        myBot.runAction(new SequentialAction(step1, step2, step3, step4, step5, step6, step7, step7b, step8));

        // BioBuzz field: put a square, top-down field image (+Y up, +X right, 144" x 144")
        // at MeepMeepTesting/src/main/resources/biobuzz_field.png. Falls back to DECODE if missing.
        Image biobuzzField = loadImage("/biobuzz_field.png");
        if (biobuzzField != null) {
            meepMeep.setBackground(biobuzzField);
        } else {
            System.err.println("biobuzz_field.png not found in resources; using DECODE field.");
            meepMeep.setBackground(MeepMeep.Background.FIELD_DECODE_JUICE_DARK);
        }

        meepMeep.setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }

    /** Loads an image from the classpath, or returns null if it is missing/unreadable. */
    static Image loadImage(String resourcePath) {
        try (InputStream in = MeepMeepTesting.class.getResourceAsStream(resourcePath)) {
            return in == null ? null : ImageIO.read(in);
        } catch (IOException e) {
            return null;
        }
    }
}
