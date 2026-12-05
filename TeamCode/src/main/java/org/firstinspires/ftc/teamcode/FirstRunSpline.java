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
 * 2. Shoot 4 balls with CONSTANT 2900 RPM
 * 3. Trajectory with Spline heading towards the right (11" rearward, 50" right, 13" forward)
 * 4. Stop all mechanisms
 */
@Config
@Autonomous(name = "FirstRunSpline", group = "Auto")
public class FirstRunSpline extends LinearOpMode {

    // --- Config Parameters ---
    public static double FLYWHEEL_RPM = 2900.0;       // Target RPM (default 2900)
    public static double REARWARD_INIT_IN = 3.0;      // Move 3 inches rearward before shooting
    public static double SPINUP_WAIT_SEC = 2.0;       // Flywheel spin-up wait time
    public static double SHOOT_WAIT_SEC = 3.0;        // Intake ON + Gate OPEN duration for 4 balls

    // Trajectory Offsets (11 in rearward, 50 in right, 13 in forward)
    public static double SPLINE_REARWARD_IN = 11.0;   // 11 in rearward
    public static double SPLINE_RIGHT_IN = 50.0;      // 50 in right (-Y in RoadRunner)
    public static double SPLINE_FORWARD_IN = 13.0;    // 13 in forward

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

    @Override
    public void runOpMode() {
        // 1. Hardware Initialization
        initializeHardware();

        telemetry.addData("Status", "Ready - FirstRunSpline (Constant %.0f RPM)", FLYWHEEL_RPM);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // STEP 1: Move 3 inches rearward
        moveAlongHeading(-REARWARD_INIT_IN);

        // STEP 2: Shoot 4 balls with constant RPM
        shootFourBalls();

        // STEP 3: Spline Trajectory towards right (11" rearward, 50" right, 13" forward)
        executeSplineTrajectory();

        // STEP 4: Stop all mechanisms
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
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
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

    /** Step 3: Curve along spline towards right (11" rearward, 50" right, 13" forward). */
    private void executeSplineTrajectory() {
        Pose2d currentPose = drive.localizer.getPose();
        double startX = currentPose.position.x;
        double startY = currentPose.position.y;

        Vector2d waypoint = new Vector2d(startX - SPLINE_REARWARD_IN, startY - (SPLINE_RIGHT_IN * 0.5));
        Vector2d targetPos = new Vector2d(startX - SPLINE_REARWARD_IN + SPLINE_FORWARD_IN, startY - SPLINE_RIGHT_IN);

        runWithFlywheel(
                drive.actionBuilder(currentPose)
                        .splineToConstantHeading(waypoint, Math.toRadians(-90.0))
                        .splineToConstantHeading(targetPos, Math.toRadians(0.0))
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
            updateFlywheel(FLYWHEEL_RPM);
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

    /** Step 4: Stop all drive motors, intake, and flywheels. */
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
