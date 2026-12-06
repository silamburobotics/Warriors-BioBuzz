package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * FTC BioBuzz Autonomous Program: FirstRunSpline
 *
 * Sequence:
 * 1. Move 3 inches rearward
 * 2. Shoot 4 balls at FLYWHEEL_RPM (3050)
 * 3. Trajectory with Spline heading towards the right (13" rearward, 48" right, 15" forward);
 *    flower intake lowers + intake motor starts at the middle (waypoint)
 * 4. Wait 1 s to pick balls
 * 5. Second Spline Trajectory (12" rearward, 12" left with -45 degree turn)
 * 6. Shoot second batch of balls at FLYWHEEL_RPM_2 (3150)
 * 7. Third Spline Trajectory with intake ON (rearward arc to field (30, -30) turning -45 deg, then to (24, -52));
 *    keep intake motor running 1 s after
 * 8. Fourth Spline Trajectory to finish (12" rearward, 45" right, 12" forward);
 *    flower intake lifts UP at the middle (waypoint)
 * 9. Stop all mechanisms
 */
@Config
@Autonomous(name = "FirstRunSpline", group = "Auto")
public class FirstRunSpline extends LinearOpMode {

    // --- Config Parameters ---
    public static double FLYWHEEL_RPM = 3000.0;       // Target RPM for first shot
    public static double FLYWHEEL_RPM_2 = 3090.0;     // Target RPM for second shot
    public static double REARWARD_INIT_IN = 3.0;      // Move 3 inches rearward before shooting
    public static double SPINUP_WAIT_SEC = 2.0;       // Flywheel spin-up wait time
    public static double SHOOT_WAIT_SEC = 3.0;        // Intake ON + Gate OPEN duration for 4 balls
    public static double SHOOT_WAIT_SEC_2 = 3.0;      // Duration for second shot after trajectory 2
    public static double PICKUP_WAIT_SEC = 1.0;       // Intake wait after trajectory 1 to pick balls
    public static double INTAKE_AFTER_THIRD_SEC = 1.0; // Keep intake running after trajectory 3

    // First Spline Trajectory Offsets (13 in rearward, 48 in right, 15 in forward)
    public static double SPLINE_REARWARD_IN = 13.0;   // 13 in rearward (+2)
    public static double SPLINE_RIGHT_IN = 48.0;      // 48 in right (-Y in RoadRunner)
    public static double SPLINE_FORWARD_IN = 13.0;    // 15 in forward (+2 to compensate, same end X)

    // Second Spline Trajectory Offsets (12 in rearward, 12 in left, 45 degree turn)
    public static double SECOND_SPLINE_REARWARD_IN = 12.0; // 12 in rearward
    public static double SECOND_SPLINE_LEFT_IN = 12.0;     // 12 in left (+Y in RoadRunner)
    public static double SECOND_SPLINE_TURN_DEG = -45.0;   // 45 degree right turn (CW = negative)

    // Robot start pose on the field (must match where the robot is placed; same as MeepMeep)
    public static double START_X = 60.0;
    public static double START_Y = -16.0;
    public static double START_HEADING_DEG = 0.0;

    // Third Spline Trajectory (field coordinates): rearward arc to intake point, then to end point
    public static double THIRD_SPLINE_TURN_DEG = -45.0;    // 45 degree right turn during the arc (CW = negative)
    public static double THIRD_INTAKE_X = 30.0;            // intake point (field)
    public static double THIRD_INTAKE_Y = -30.0;
    public static double THIRD_END_X = 24.0;               // end point (field)
    public static double THIRD_END_Y = -52.0;

    // Fourth Spline Trajectory Offsets (12 in rearward, 45 in right, 12 in forward), robot-relative
    public static double FOURTH_SPLINE_REARWARD_IN = 12.0;
    public static double FOURTH_SPLINE_RIGHT_IN = 45.0;
    public static double FOURTH_SPLINE_FORWARD_IN = 12.0;

    // --- Hardware Subsystem References ---
    private MecanumDrive drive;
    private DcMotorEx intake;
    private Servo gate;
    private Servo shifter;
    private Servo intakeLiftLeft;
    private Servo intakeLiftRight;
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private double smoothedTargetRPM = 0.0;
    private double activeTargetRPM = 0.0;   // RPM the flywheel holds while driving

    @Override
    public void runOpMode() {
        // 1. Hardware Initialization
        initializeHardware();

        telemetry.addData("Status", "Ready - FirstRunSpline (%.0f / %.0f RPM)", FLYWHEEL_RPM, FLYWHEEL_RPM_2);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        activeTargetRPM = FLYWHEEL_RPM;

        // STEP 1: Move 3 inches rearward
        moveAlongHeading(-REARWARD_INIT_IN);

        // STEP 2: Shoot 4 balls at FLYWHEEL_RPM, then spin toward FLYWHEEL_RPM_2 for the next shot
        shootFourBalls();
        activeTargetRPM = FLYWHEEL_RPM_2;

        // STEP 3: Spline Trajectory towards right (13" rearward, 48" right, 15" forward)
        executeSplineTrajectory();

        // STEP 4: Wait to pick balls (intake was lowered + started mid trajectory 1)
        holdFlywheel(activeTargetRPM, PICKUP_WAIT_SEC, "Picking balls");

        // STEP 5: Second Spline Trajectory (12" rearward, 12" left, with 45 degree turn)
        executeSecondSplineTrajectory();

        // STEP 6: Shoot second batch of balls
        shootAfterSecondTrajectory();

        // STEP 7: Third Spline Trajectory with intake ON, then keep intaking 1 s
        intake.setPower(WarriorsConfig.INTAKE_POWER); // gate stays closed to hold balls
        executeThirdSplineTrajectory();
        holdFlywheel(activeTargetRPM, INTAKE_AFTER_THIRD_SEC, "Intake after trajectory 3");
        intake.setPower(0.0);

        // STEP 8: Fourth Spline Trajectory to finish (12" rearward, 45" right, 12" forward)
        executeFourthSplineTrajectory();

        // STEP 9: Stop all mechanisms
        stopEverything();
    }

    // =========================================================================
    // INITIALIZATION HELPER FUNCTIONS
    // =========================================================================

    /** Initializes all hardware subsystems cleanly in separate functions. */
    private void initializeHardware() {
        initDrive();
        initIntakeAndServos();
        initFlywheels();
    }

    /** 1. Initialize Mecanum Drive & Localizer */
    private void initDrive() {
        drive = new MecanumDrive(hardwareMap,
                new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
    }

    /** 2. Initialize Intake Motor, Gate, Hood Shifter, and Dual Lift Servos */
    private void initIntakeAndServos() {
        intake = hardwareMap.get(DcMotorEx.class, WarriorsConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gate = hardwareMap.get(Servo.class, WarriorsConfig.GATE_SERVO);
        shifter = hardwareMap.get(Servo.class, WarriorsConfig.SHIFTER_SERVO);

        gate.setPosition(WarriorsConfig.OPEN_POSITION); // Gate starts OPEN
        shifter.setPosition(WarriorsConfig.SHIFTER_CLOSED_POSITION); // Pollen mode

        try {
            intakeLiftLeft = hardwareMap.get(Servo.class, WarriorsConfig.INTAKE_LIFT_LEFT_NAME);
        } catch (Exception ignored) {
            intakeLiftLeft = null;
        }

        try {
            intakeLiftRight = hardwareMap.get(Servo.class, WarriorsConfig.INTAKE_LIFT_RIGHT_NAME);
            if (intakeLiftRight != null) {
                intakeLiftRight.setDirection(WarriorsConfig.INTAKE_LIFT_RIGHT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            }
        } catch (Exception ignored) {
            intakeLiftRight = null;
        }

        liftUp(); // Start intake lift in UP position
    }

    /** 3. Initialize Flywheel Shooter Motors */
    private void initFlywheels() {
        shooter1 = hardwareMap.get(DcMotorEx.class, WarriorsConfig.MOTOR_1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, WarriorsConfig.MOTOR_2_NAME);

        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooter1.setDirection(WarriorsConfig.MOTOR_1_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(WarriorsConfig.MOTOR_2_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    // =========================================================================
    // INTAKE LIFT SERVO FUNCTIONS
    // =========================================================================

    /** Lowers the intake lift arms to DOWN position. */
    public void liftDown() {
        if (opModeIsActive()) {
            if (intakeLiftLeft != null) intakeLiftLeft.setPosition(WarriorsConfig.INTAKE_LIFT_DOWN_POS);
            if (intakeLiftRight != null) intakeLiftRight.setPosition(WarriorsConfig.INTAKE_LIFT_DOWN_POS);
        }
    }

    /** Raises the intake lift arms to UP position. */
    public void liftUp() {
        if (intakeLiftLeft != null) intakeLiftLeft.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);
        if (intakeLiftRight != null) intakeLiftRight.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);
    }

    // =========================================================================
    // AUTONOMOUS ACTION SEQUENCE STEPS
    // =========================================================================

    /** Step 2: Spin up flywheels, run intake to shoot 4 balls, and close gate. */
    private void shootFourBalls() {
        updateFlywheel(FLYWHEEL_RPM);
        holdFlywheel(FLYWHEEL_RPM, SPINUP_WAIT_SEC, "Spinup");

        intake.setPower(WarriorsConfig.INTAKE_POWER);
        holdFlywheel(FLYWHEEL_RPM, SHOOT_WAIT_SEC, "Shooting 4 balls");

        gate.setPosition(WarriorsConfig.CLOSED_POSITION);
        intake.setPower(0.0);
    }

    /** Step 3: Curve along spline towards right (13" rearward, 48" right, 15" forward). */
    private void executeSplineTrajectory() {
        Pose2d currentPose = drive.localizer.getPose();
        double h = currentPose.heading.toDouble();

        // Offsets are robot-relative (forward, left), rotated by the current heading (matches MeepMeep)
        Vector2d waypoint = currentPose.position.plus(
                rotate(-SPLINE_REARWARD_IN, -SPLINE_RIGHT_IN * 0.5, h));
        Vector2d targetPos = currentPose.position.plus(
                rotate(-SPLINE_REARWARD_IN + SPLINE_FORWARD_IN, -SPLINE_RIGHT_IN, h));

        runWithFlywheel(
                drive.actionBuilder(currentPose)
                        .setTangent(h + Math.toRadians(180.0)) // start moving rearward, not forward
                        .splineToConstantHeading(waypoint, h + Math.toRadians(-90.0))
                        // Waypoint is the middle of this trajectory: lower flower intake + start intake
                        // motor here (runs in parallel, robot does not stop)
                        .afterDisp(0.0, this::lowerAndStartIntake)
                        .splineToConstantHeading(targetPos, h + Math.toRadians(0.0))
                        .build()
        );
    }

    /** Step 8: Fourth Spline Trajectory (12" rearward, 45" right, 12" forward), robot-relative. */
    private void executeFourthSplineTrajectory() {
        Pose2d currentPose = drive.localizer.getPose();
        double h = currentPose.heading.toDouble();

        Vector2d waypoint = currentPose.position.plus(
                rotate(-FOURTH_SPLINE_REARWARD_IN, -FOURTH_SPLINE_RIGHT_IN * 0.5, h));
        Vector2d targetPos = currentPose.position.plus(
                rotate(-FOURTH_SPLINE_REARWARD_IN + FOURTH_SPLINE_FORWARD_IN, -FOURTH_SPLINE_RIGHT_IN, h));

        runWithFlywheel(
                drive.actionBuilder(currentPose)
                        .setTangent(h + Math.toRadians(180.0)) // start moving rearward
                        .splineToConstantHeading(waypoint, h + Math.toRadians(-90.0))
                        // LIFT UP FLOWER INTAKE: waypoint is the middle of this trajectory;
                        // runs in parallel, robot does not stop
                        .afterDisp(0.0, this::liftUp)
                        .splineToConstantHeading(targetPos, h + Math.toRadians(0.0))
                        .build()
        );
    }

    /** Rotates a robot-relative (forward, left) offset into the field frame. */
    private static Vector2d rotate(double fwd, double left, double heading) {
        return new Vector2d(
                fwd * Math.cos(heading) - left * Math.sin(heading),
                fwd * Math.sin(heading) + left * Math.cos(heading));
    }

    /** Lower flower intake and start intake motor (called mid trajectory 1). */
    private void lowerAndStartIntake() {
        liftDown();
        intake.setPower(WarriorsConfig.INTAKE_POWER);
    }

    /** Step 5: Second Spline Trajectory (12" rearward, 12" left, with 45 degree turn). */
    private void executeSecondSplineTrajectory() {
        Pose2d currentPose = drive.localizer.getPose();
        double startX = currentPose.position.x;
        double startY = currentPose.position.y;
        double startHeading = currentPose.heading.toDouble();

        double dx = -SECOND_SPLINE_REARWARD_IN * Math.cos(startHeading) - SECOND_SPLINE_LEFT_IN * Math.sin(startHeading);
        double dy = -SECOND_SPLINE_REARWARD_IN * Math.sin(startHeading) + SECOND_SPLINE_LEFT_IN * Math.cos(startHeading);

        Vector2d targetPos = new Vector2d(startX + dx, startY + dy);
        double targetHeading = startHeading + Math.toRadians(SECOND_SPLINE_TURN_DEG);
        double tangentAngle = Math.atan2(dy, dx);

        runWithFlywheel(
                drive.actionBuilder(currentPose)
                        .setTangent(startHeading + Math.toRadians(180.0)) // start moving rearward
                        .splineToSplineHeading(new Pose2d(targetPos, targetHeading), tangentAngle)
                        .build()
        );
    }

    /** Step 6: Open gate and shoot second batch of balls while intake runs. */
    private void shootAfterSecondTrajectory() {
        gate.setPosition(WarriorsConfig.OPEN_POSITION);
        intake.setPower(WarriorsConfig.INTAKE_POWER);
        holdFlywheel(FLYWHEEL_RPM_2, SHOOT_WAIT_SEC_2, "Shooting second batch");

        gate.setPosition(WarriorsConfig.CLOSED_POSITION);
        intake.setPower(0.0);
    }

    /**
     * Step 7: Third Spline Trajectory (field coordinates):
     * smooth arc moving rearward to the intake point while turning THIRD_SPLINE_TURN_DEG at a
     * steady rate, arriving moving straight rearward; then reverse and drive straight to the end point.
     */
    private void executeThirdSplineTrajectory() {
        Pose2d currentPose = drive.localizer.getPose();
        double startHeading = currentPose.heading.toDouble();
        double endHeading = startHeading + Math.toRadians(THIRD_SPLINE_TURN_DEG);

        Vector2d intakePos = new Vector2d(THIRD_INTAKE_X, THIRD_INTAKE_Y);
        Vector2d endPos = new Vector2d(THIRD_END_X, THIRD_END_Y);
        double returnTangent = Math.atan2(endPos.y - intakePos.y, endPos.x - intakePos.x);

        runWithFlywheel(
                drive.actionBuilder(currentPose)
                        .setTangent(startHeading + Math.toRadians(180.0)) // start moving rearward
                        // Linear heading = steady turn, no overshoot; arrive moving straight rearward
                        .splineToLinearHeading(new Pose2d(intakePos, endHeading), endHeading + Math.PI)
                        // Reverse: stop at the intake point, then drive straight to the end point
                        .setTangent(returnTangent)
                        .splineToConstantHeading(endPos, returnTangent)
                        .build()
        );
    }

    // =========================================================================
    // MECHANISM CONTROL & DRIVE UTILITIES
    // =========================================================================

    /** Moves along heading: positive = forward, negative = back. */
    private void moveAlongHeading(double inches) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(
                drive.actionBuilder(here)
                        .strafeTo(new Vector2d(here.position.x + inches * Math.cos(heading), here.position.y + inches * Math.sin(heading)))
                        .build());
    }

    /** Slew-rate controlled flywheel RPM updater (consistent with repository standards). */
    private double updateFlywheel(double targetRPM) {
        double maxRPMChangePerLoop = 60.0;
        smoothedTargetRPM += Range.clip(targetRPM - smoothedTargetRPM,
                -maxRPMChangePerLoop, maxRPMChangePerLoop);

        double actualRPM1 = (shooter1.getVelocity() * 60.0) / WarriorsConfig.TICKS_PER_REV;
        double power = 0.0;
        if (smoothedTargetRPM > 50.0) {
            double basePower = smoothedTargetRPM / 6000.0;
            double errorRPM = smoothedTargetRPM - actualRPM1;
            double kP = 0.00018;
            power = Range.clip(basePower + (errorRPM * kP), 0.0, 1.0);
        }
        shooter1.setPower(power);
        shooter2.setPower(power);
        return actualRPM1;
    }

    private void runWithFlywheel(Action action) {
        boolean running = true;
        while (opModeIsActive() && running) {
            updateFlywheel(activeTargetRPM);
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }

    private void holdFlywheel(double targetRPM, double seconds, String label) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            double measuredRPM = updateFlywheel(targetRPM);
            telemetry.addData("Step", label);
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.addData("Flywheel RPM", "Target: %.0f | Measured: %.0f", targetRPM, measuredRPM);
            telemetry.update();
            sleep(20);
        }
    }

    /** Step 9: Stop all drive motors, intake, and flywheels. */
    private void stopEverything() {
        smoothedTargetRPM = 0.0;
        shooter1.setPower(0.0);
        shooter2.setPower(0.0);
        intake.setPower(0.0);
        gate.setPosition(WarriorsConfig.CLOSED_POSITION);
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        telemetry.addData("Status", "Done - FirstRunSpline Complete");
        telemetry.update();
    }
}
