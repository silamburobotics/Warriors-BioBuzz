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
 * Start 2 corner: move right, wait until 12 s have passed since the start of the move, shoot, then move away.
 * No camera and no AprilTag check; the 12 s is a fixed time.
 *
 * Move right 20 -> stay still until 12 s since the start of the move -> turret 35 deg left -> flywheel on at 3050 (gate open, intake off), wait 6 s
 *   -> intake on, wait 3 s (shot) -> gate closed -> turret starts back to its start angle -> left 20 -> back 10 -> wait until the turret is back -> stop everything.
 * Flywheel RPM is fixed at 3050 in this file (not from the battery). The turret must be at its CENTER (0 deg) home position when the auto starts.
 */
@Config
@Autonomous(name = "2Corner", group = "Auto")
public class Auto2Corner extends LinearOpMode {

    public static double WAIT_TOTAL_SEC = 12.0;   // the robot waits until this many seconds have passed since the start of the first move
    public static double FLYWHEEL_RPM = 3050.0;   // fixed flywheel speed for this auto only (not from the battery)
    private double flywheelTargetRPM = FLYWHEEL_RPM;
    public static double SPINUP_WAIT_SEC = 6.0;   // flywheel on, gate already open, intake off
    public static double SHOOT_WAIT_SEC = 3.0;    // intake on, gate open: shooting
    public static double MOVE_RIGHT_IN = 20.0;    // first move: right
    public static double TURRET_LEFT_DEG = 35.0;  // turret MOTOR turns this far LEFT (+ = left) from the 0 deg home. If it turns the wrong way, make it negative
    public static double MOVE_LEFT_IN = 20.0;     // after the shot: move left
    public static double MOVE_BACK_IN = 10.0;     // after the shot: move back

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx turret;                            // null if the turret is not in the robot configuration
    private double smoothedTargetRPM = 0.0;
    private int turretTargetTicks = 0;                    // where the turret should be; re-sent to the motor on EVERY loop (like 1RedCamera)
    private boolean turretControl = false;               // true once the turret has been given a target by this auto
    private boolean flywheelOn = false;                  // the flywheel stays OFF until the flywheel step

    @Override
    public void runOpMode() {
        // Flywheel speed is fixed (FLYWHEEL_RPM), not read from the battery.
        flywheelTargetRPM = FLYWHEEL_RPM;
        // Drive (Road Runner + Pinpoint)
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        // Intake
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, WarriorsConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Gate starts OPEN. Shifter starts closed, same as teleop.
        Servo gate = hardwareMap.get(Servo.class, WarriorsConfig.GATE_SERVO);
        Servo shifter = hardwareMap.get(Servo.class, WarriorsConfig.SHIFTER_SERVO);
        gate.setPosition(WarriorsConfig.OPEN_POSITION);
        shifter.setPosition(WarriorsConfig.SHIFTER_CLOSED_POSITION);

        // Right intake lift servo: UP at INIT and stays UP for the whole auto. (skipped if it is not in the robot configuration)
        try {
            Servo intakeLiftRight = hardwareMap.get(Servo.class, WarriorsConfig.INTAKE_LIFT_RIGHT_NAME);
            intakeLiftRight.setDirection(Servo.Direction.REVERSE);
            intakeLiftRight.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);
        } catch (Exception ignored) {
            // no right lift servo configured
        }

        // Flywheels
        shooter1 = hardwareMap.get(DcMotorEx.class, WarriorsConfig.MOTOR_1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, WarriorsConfig.MOTOR_2_NAME);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(WarriorsConfig.MOTOR_2_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // Turret, same setup as teleop. The turret must be at its CENTER home position when the auto starts.
        try {
            turret = hardwareMap.get(DcMotorEx.class, WarriorsConfig.TURRET_NAME);
            turret.setDirection(WarriorsConfig.TURRET_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(0);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(WarriorsConfig.TURRET_MAX_POWER);
        } catch (Exception e) {
            turret = null;
        }

        telemetry.addData("Status", "Ready - 2 corner (fixed %.0f RPM, no camera)", FLYWHEEL_RPM);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        double flywheelRPM = flywheelTargetRPM;

        // 1. Move right 20 in (the timer starts now).
        ElapsedTime waitTimer = new ElapsedTime();
        shiftSideways(drive, -MOVE_RIGHT_IN);

        // 2. Stay still until WAIT_TOTAL_SEC (15 s) has passed since the start of the move. No tag check, time only.
        while (opModeIsActive() && waitTimer.seconds() < WAIT_TOTAL_SEC) {
            telemetry.addData("Waiting", "%.1f / %.1f s", waitTimer.seconds(), WAIT_TOTAL_SEC);
            telemetry.update();
            sleep(20);
        }
        if (!opModeIsActive()) return;

        // 3. Turret MOTOR turns TURRET_LEFT_DEG to the left from where it is now. That starting angle is remembered, so the end can put it back exactly there.
        int originalTurretTicks = (turret != null) ? turret.getCurrentPosition() : 0;
        if (turret != null) {
            double ticksPerDeg = (WarriorsConfig.TURRET_TICKS_PER_REV * WarriorsConfig.TURRET_GEAR_RATIO) / 360.0;
            turretTargetTicks = originalTurretTicks + (int) Math.round(TURRET_LEFT_DEG * ticksPerDeg);
            turretControl = true; // updateFlywheel() now sends this target to the turret on every loop
        }

        // 4-6. Flywheel on (gate open, intake off), wait 6 s -> intake on, wait 3 s (shot) -> gate closed.
        flywheelOn = true;
        runOpeningSteps(intake, gate, flywheelRPM);

        // 6b. Turret MOTOR starts going back to the angle it had BEFORE the left turn (the original start position) right after the shot,
        //     so it travels while the robot makes the next two moves (same idea as 1RedCamera: the target is re-sent every loop).
        turretTargetTicks = originalTurretTicks;

        shiftSideways(drive, MOVE_LEFT_IN);        // 7. move left 20
        moveAlongHeading(drive, -MOVE_BACK_IN);    // 8. move back 10

        // 9. Make sure the turret has arrived back at its original angle before everything is stopped (waits up to 3 s).
        if (turret != null) {
            ElapsedTime turretTimer = new ElapsedTime();
            while (opModeIsActive() && Math.abs(turret.getCurrentPosition() - originalTurretTicks) > 8 && turretTimer.seconds() < 3.0) {
                updateFlywheel(flywheelTargetRPM); // also re-sends the turret target
                telemetry.addData("Turret", "returning: %d -> %d ticks", turret.getCurrentPosition(), originalTurretTicks);
                telemetry.update();
                sleep(20);
            }
        }

        // 10. stop everything

        stopEverything(drive, intake, gate);
    }

    /** Shared opening: shooter on (gate already open, intake off) -> wait -> intake on, wait (shooting) -> gate closed. */
    private void runOpeningSteps(DcMotorEx intake, Servo gate, double flywheelRPM) {
        // Shooter on. The gate is already open and the intake is off.
        updateFlywheel(flywheelRPM);

        // Wait for the flywheel to spin up.
        holdFlywheel(flywheelRPM, SPINUP_WAIT_SEC, "Spinning up");

        // Intake on, then wait (gate is already open, so this is the shooting time).
        intake.setPower(WarriorsConfig.INTAKE_POWER);
        holdFlywheel(flywheelRPM, SHOOT_WAIT_SEC, "Shooting (gate already open)");

        // Gate closed.
        gate.setPosition(WarriorsConfig.CLOSED_POSITION);
    }

    /** Moves along the robot's current heading: positive = forward, negative = back. */
    private void moveAlongHeading(MecanumDrive drive, double inches) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(
                drive.actionBuilder(here)
                        .strafeTo(new Vector2d(
                                here.position.x + inches * Math.cos(heading),
                                here.position.y + inches * Math.sin(heading)))
                        .build());
    }

    /** Sideways move with the heading held: positive = LEFT, negative = RIGHT. Left of the heading is (-sin, cos). */
    private void shiftSideways(MecanumDrive drive, double leftInches) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(
                drive.actionBuilder(here)
                        .strafeTo(new Vector2d(
                                here.position.x - leftInches * Math.sin(heading),
                                here.position.y + leftInches * Math.cos(heading)))
                        .build());
    }

    /** Stop everything: intake, flywheel, drive and gate. */
    private void stopEverything(MecanumDrive drive, DcMotorEx intake, Servo gate) {
        smoothedTargetRPM = 0.0;
        shooter1.setPower(0.0);
        shooter2.setPower(0.0);
        intake.setPower(0.0);
        // (the turret has already been sent back to its start angle in step 9)
        gate.setPosition(WarriorsConfig.CLOSED_POSITION);
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        telemetry.addData("Status", "Done - everything stopped");
        telemetry.update();
    }

    /** Like Actions.runBlocking, but keeps the flywheel control loop running while the action runs. */
    private void runWithFlywheel(Action action) {
        boolean running = true;
        while (opModeIsActive() && running) {
            updateFlywheel(flywheelOn ? flywheelTargetRPM : 0.0); // flywheel stays off during the first move
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }

    /** Runs the flywheel at targetRPM for the given time, using the same control as teleop. */
    private void holdFlywheel(double targetRPM, double seconds, String label) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            double rpm1 = updateFlywheel(targetRPM);
            telemetry.addData("Step", label);
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", targetRPM, rpm1);
            telemetry.update();
            sleep(20);
        }
    }

    /** One control step, same slew limit and proportional correction as WarriorsConfig. */
    private double updateFlywheel(double targetRPM) {
        // Re-send the turret target on every loop (moves, waits and the final wait), so it keeps driving to it. 0.25 power, RUN_TO_POSITION.
        if (turret != null && turretControl) {
            turret.setTargetPosition(turretTargetTicks);
            turret.setPower(WarriorsConfig.TURRET_MAX_POWER);
        }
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
}
