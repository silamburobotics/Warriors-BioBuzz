package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * RED alliance, Start 1: shoot, move, then run the path. NO camera and NO AprilTag check (use when the camera is not working).
 *
 * Opening: flywheel on (gate open) -> wait 1 -> intake on, wait 1 -> gate closed -> back 10 -> shift right 50
 *   -> lift DOWN -> forward 24.5 (compensated for 12" rear exit) -> wait 1 -> move 12" rear, 12" left, 45 deg turn -> start intake.
 * Then: gate open (+100 RPM), wait 1 -> shift right 34 -> gate closed -> back 30 -> turn cw 90 -> forward 12
 *   -> wait 2 -> back 12 -> shift right 50 -> forward 16.
 * Intake and flywheel run to the end. Intake arms remain DOWN once lowered.
 */
@Config

@Autonomous(name = "1Red", group = "Auto")
public class Auto1Red extends LinearOpMode {

    public static double FLYWHEEL_RPM = 2270.0;               // Real shooter RPM (tuned in TuningFirstShot)
    private double flywheelTargetRPM = FLYWHEEL_RPM;

    // Wait-until-at-speed before shooting
    public static double READY_TOLERANCE_RPM = 25.0;          // measured RPM must be within +/- this of target...
    public static double READY_HOLD_MS = 200.0;               // ...continuously for this long
    public static double SPINUP_TIMEOUT_SEC = 2.5;            // max wait for the first spin-up from 0
    public static double READY_TIMEOUT_SEC = 1.5;             // max wait before later shots (never get stuck)

    // Flywheel custom control (same as TuningFirstShot, values copied from tuning)
    public static double KV = 0.00025;                        // power per RPM at 12 V (the "base" power)
    public static double KS = 0.0;                            // small constant power to overcome friction
    public static double KP = 0.001;                          // extra power per RPM of error (100 RPM low -> +0.10 power)
    public static double KI = 0.0005;                         // removes the last bit of steady error
    public static double I_ZONE_RPM = 150.0;                  // only build up KI when within this many RPM of target


    // Opening
    public static double INITIAL_BACK_IN = 2.0;                // move back during spin-up before initial shooting
    public static double SPINUP_WAIT_SEC = 1.0;
    public static double SHOOT_WAIT_SEC = 1.0;
    public static double OPEN_BACK_IN = 12.0;
    public static double OPEN_SHIFT_RIGHT_IN = 50;
    public static double OPEN_FORWARD_IN = 22.5;               // garden intake forward (was 23.5, reduced 1")
    public static double OPEN_WAIT_SEC = 1.0;

    // Turn sign ON THIS ROBOT: - = LEFT (anticlockwise), + = RIGHT (clockwise)
    public static double SHOT2_TURN_DEG = -45.0;       // turn LEFT 45 during the exit move, before the 2nd shot
    public static double EXIT_BACK_IN = 10.0;          // exit move back (was 11; 1" less because garden forward is 1" less,
                                                       // so the 2nd shot front/back position stays the same)
    public static double EXIT_LEFT_IN = 13.0;          // exit move left (was 12: 2nd shot 1" further left)

    // Path
    public static double F_GATE_WAIT_SEC = 1.0;
    public static double F_SHIFT_LEFT_1_IN = 3.0;      // after turning back straight. Old path was left 44 then right 28
                                                       // = net 16" left of the garden column; exit move gives 13, +3 = 16
    public static double F_BACK_1_IN = 32.0;
    public static double F_TURN_1_DEG = -90.0;         // LEFT 90 (anticlockwise)
    public static double F_FORWARD_1_IN = 6.0;         // flower intake forward (was 8, reduced 2")
    public static double F_WAIT_1_SEC = 2.0;
    public static double F_BACK_2_IN = 2.0;            // back after flower intake (was 15)
    public static double F_SHIFT_RIGHT_2_IN = 36.0;    // final shift right (was 42, reduced 6"). Intake arms lift UP halfway


    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx turret;                                 // null if not in the robot configuration
    private double smoothedTargetRPM = 0.0;
    private VoltageSensor battery;
    private double integral = 0.0, volts = 12.0, lastPower = 0.0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // Fixed constant shooter RPM
        flywheelTargetRPM = FLYWHEEL_RPM;

        // Drive (Road Runner + Pinpoint)
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        // Intake
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, WarriorsConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Gate starts CLOSED (opened only once the flywheel is at speed). Shifter starts closed, same as teleop.
        Servo gate = hardwareMap.get(Servo.class, WarriorsConfig.GATE_SERVO);
        Servo shifter = hardwareMap.get(Servo.class, WarriorsConfig.SHIFTER_SERVO);
        gate.setPosition(WarriorsConfig.CLOSED_POSITION);
        shifter.setPosition(WarriorsConfig.SHIFTER_CLOSED_POSITION);

        // Dual Synchronized Intake Lift Servos (Left & Right), same as teleop: start UP.
        Servo intakeLiftLeft, intakeLiftRight;
        try {
            intakeLiftLeft = hardwareMap.get(Servo.class, WarriorsConfig.INTAKE_LIFT_LEFT_NAME);
        } catch (Exception e) {
            intakeLiftLeft = null;
        }
        try {
            intakeLiftRight = hardwareMap.get(Servo.class, WarriorsConfig.INTAKE_LIFT_RIGHT_NAME);
            if (intakeLiftRight != null) {
                intakeLiftRight.setDirection(WarriorsConfig.INTAKE_LIFT_RIGHT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            }
        } catch (Exception e) {
            intakeLiftRight = null;
        }
        if (intakeLiftLeft != null) intakeLiftLeft.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);
        if (intakeLiftRight != null) intakeLiftRight.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);

        // Flywheels (custom control: same power to both motors; M1's encoder still counts for RPM)
        shooter1 = hardwareMap.get(DcMotorEx.class, WarriorsConfig.MOTOR_1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, WarriorsConfig.MOTOR_2_NAME);
        battery = hardwareMap.voltageSensor.iterator().next();
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(WarriorsConfig.MOTOR_2_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // Turret: same setup as teleop. Encoder reset here, so wherever it is now becomes 0 (center), and it is held there.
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

        telemetry.addData("Status", "Ready - RED Start 1 shoot garden shoot flower shoot park");
        telemetry.addData("Turret", turret != null ? "holding at center (0 ticks)" : "NOT FOUND - not held");
        telemetry.addData("Flywheel Target RPM", "%.0f", flywheelTargetRPM);
        telemetry.update();
        double rpm = FLYWHEEL_RPM;

        waitForStart();
        if (isStopRequested()) return;
        loopTimer.reset();


        // ---------- Opening ----------
        updateFlywheel(rpm);                                                  // 1. flywheel on, gate closed
        moveAlongHeading(drive, -INITIAL_BACK_IN);                            // 2. move back WHILE flywheel spins up
        waitForFlywheelReady(rpm, SPINUP_TIMEOUT_SEC, "Spinning up");         // 3. wait until actually at speed
        gate.setPosition(WarriorsConfig.OPEN_POSITION);                       //    gate open
        intake.setPower(WarriorsConfig.INTAKE_POWER);                         //    intake on
        holdFlywheel(rpm, SHOOT_WAIT_SEC, "Shooting");                        //    wait while shooting
        gate.setPosition(WarriorsConfig.CLOSED_POSITION);                     // 4. gate closed
        moveAlongHeading(drive, -OPEN_BACK_IN);                               // 5. back
        shiftSideways(drive, -OPEN_SHIFT_RIGHT_IN);                           // 6. shift right
        liftDown(intakeLiftLeft, intakeLiftRight);                             // 7. lift DOWN (arms stay down permanently)
        moveAlongHeading(drive, OPEN_FORWARD_IN);                             // 8. forward (garden intake)
        holdFlywheel(rpm, OPEN_WAIT_SEC, "Waiting");                          // 9. wait
        intake.setPower(0.0);                                                 //     stop intake
        moveRearLeftTurn(drive, EXIT_BACK_IN, EXIT_LEFT_IN, SHOT2_TURN_DEG, rpm + 100.0); // 11. back + left + turn LEFT 45
        if (opModeIsActive()) intake.setPower(WarriorsConfig.INTAKE_POWER);  // 12. start intake

        // ---------- Path (Second Shot with +100 RPM) ----------
        waitForFlywheelReady(rpm + 100.0, READY_TIMEOUT_SEC, "Recovering speed (+100 RPM)"); // let RPM recover after driving
        gate.setPosition(WarriorsConfig.OPEN_POSITION);
        holdFlywheel(rpm + 100.0, F_GATE_WAIT_SEC, "Gate open (+100 RPM)");
        gate.setPosition(WarriorsConfig.CLOSED_POSITION);                     // close BEFORE turning (no shots while turning)
        turnDegrees(drive, -SHOT2_TURN_DEG);                                  // turn back straight (undo the 45)
        shiftSideways(drive, F_SHIFT_LEFT_1_IN);                              // same spot as the old path -> flower unchanged
        // liftDown already called, intake arms remain down
        moveAlongHeading(drive, -F_BACK_1_IN);
        turnDegrees(drive, F_TURN_1_DEG);
        moveAlongHeading(drive, F_FORWARD_1_IN);
        holdFlywheel(rpm, F_WAIT_1_SEC, "Waiting");
        moveAlongHeading(drive, -F_BACK_2_IN);
        shiftRightLiftingMidway(drive, F_SHIFT_RIGHT_2_IN,
                intakeLiftLeft, intakeLiftRight);                             // last move: arms lift UP halfway through

        // Intake and flywheel keep running until the period ends.
        while (opModeIsActive()) {
            double rpm1 = updateFlywheel(rpm);
            telemetry.addData("Status", "Done - intake and flywheel running");
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", rpm, rpm1);
            telemetry.update();
            sleep(20);
        }
    }

    private void liftUp(Servo liftLeft, Servo liftRight) {
        if (liftLeft != null && opModeIsActive()) liftLeft.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);
        if (liftRight != null && opModeIsActive()) liftRight.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);
    }

    /** One smooth strafe RIGHT; the intake arms lift UP when half the distance is done (no stop in the middle). */
    private void shiftRightLiftingMidway(MecanumDrive drive, double rightInches, Servo liftLeft, Servo liftRight) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(
                drive.actionBuilder(here)
                        .afterDisp(rightInches / 2.0, new InstantAction(() -> liftUp(liftLeft, liftRight)))
                        .strafeTo(new Vector2d(
                                here.position.x + rightInches * Math.sin(heading),
                                here.position.y - rightInches * Math.cos(heading)))
                        .build());
    }

    private void liftDown(Servo liftLeft, Servo liftRight) {
        if (liftLeft != null && opModeIsActive()) liftLeft.setPosition(WarriorsConfig.INTAKE_LIFT_DOWN_POS);
        if (liftRight != null && opModeIsActive()) liftRight.setPosition(WarriorsConfig.INTAKE_LIFT_DOWN_POS);
    }

    /** Moves the robot along its current heading: positive = forward, negative = back. */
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

    /** Straight-line move back + left while turning smoothly to turnDeg (linear heading: no wrong-way wiggle). */
    private void moveRearLeftTurn(MecanumDrive drive, double rearInches, double leftInches, double turnDeg, double targetRPM) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double h = here.heading.toDouble();
        double dx = -rearInches * Math.cos(h) - leftInches * Math.sin(h);
        double dy = -rearInches * Math.sin(h) + leftInches * Math.cos(h);
        Vector2d targetPos = new Vector2d(here.position.x + dx, here.position.y + dy);
        double targetHeading = h + Math.toRadians(turnDeg);
        runWithFlywheel(
                drive.actionBuilder(here)
                        .strafeToLinearHeading(targetPos, targetHeading)
                        .build(),
                targetRPM
        );
    }

    /** Turn in place: positive = anticlockwise, negative = clockwise. */
    private void turnDegrees(MecanumDrive drive, double degrees) {
        if (!opModeIsActive()) return;
        runWithFlywheel(
                drive.actionBuilder(drive.localizer.getPose())
                        .turn(Math.toRadians(degrees))
                        .build());
    }

    /** Like Actions.runBlocking, but keeps the flywheel control loop running while the action runs. */
    private void runWithFlywheel(Action action, double targetRPM) {
        boolean running = true;
        while (opModeIsActive() && running) {
            updateFlywheel(targetRPM);
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }

    private void runWithFlywheel(Action action) {
        runWithFlywheel(action, FLYWHEEL_RPM);
    }

    /**
     * Keeps the flywheel loop running until the measured RPM stays within READY_TOLERANCE_RPM of the
     * target for READY_HOLD_MS, or until timeoutSec passes (so auto never gets stuck).
     */
    private void waitForFlywheelReady(double targetRPM, double timeoutSec, String label) {
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime inBand = new ElapsedTime();
        boolean wasInBand = false;
        while (opModeIsActive() && timer.seconds() < timeoutSec) {
            double rpm1 = updateFlywheel(targetRPM);
            boolean isInBand = smoothedTargetRPM >= targetRPM
                    && Math.abs(targetRPM - rpm1) <= READY_TOLERANCE_RPM;
            if (isInBand && !wasInBand) inBand.reset();
            wasInBand = isInBand;
            if (isInBand && inBand.milliseconds() >= READY_HOLD_MS) break;

            telemetry.addData("Step", label);
            telemetry.addData("Time", "%.1f / %.1f s (timeout)", timer.seconds(), timeoutSec);
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", targetRPM, rpm1);
            telemetry.update();
        }
        telemetry.addData("Ready RPM", "%.0f after %.2f s", currentRPM(), timer.seconds());
        telemetry.update();
    }

    /** Runs the flywheel at targetRPM for the given time. */
    private void holdFlywheel(double targetRPM, double seconds, String label) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            double rpm1 = updateFlywheel(targetRPM);
            telemetry.addData("Step", label);
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", targetRPM, rpm1);
            telemetry.update();
        }
    }

    /** One control step, same as TuningFirstShot custom control: ONE power, sent to BOTH motors. Also holds the turret. */
    private double updateFlywheel(double targetRPM) {
        if (turret != null) {
            turret.setTargetPosition(0);
            turret.setPower(WarriorsConfig.TURRET_MAX_POWER);
        }
        double maxRPMChangePerLoop = 60.0;
        smoothedTargetRPM += Range.clip(targetRPM - smoothedTargetRPM,
                -maxRPMChangePerLoop, maxRPMChangePerLoop);
        double rpm = currentRPM();

        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        if (voltTimer.milliseconds() > 250) {                 // battery read is slow: only 4x per second
            double v = battery.getVoltage();
            if (v > 6.0) volts = v;
            voltTimer.reset();
        }

        if (smoothedTargetRPM > 50.0) {
            double error = smoothedTargetRPM - rpm;
            if (Math.abs(error) < I_ZONE_RPM) integral += error * dt;
            if (KI > 0) integral = Range.clip(integral, -0.2 / KI, 0.2 / KI);   // KI part limited to +/-0.2 power
            double feedforward = (KS + KV * smoothedTargetRPM) * 12.0 / volts;
            lastPower = Range.clip(feedforward + KP * error + KI * integral, 0.0, 1.0);
        } else {
            integral = 0.0;
            lastPower = 0.0;
        }
        shooter1.setPower(lastPower);
        shooter2.setPower(lastPower);
        return rpm;
    }

    private double currentRPM() {
        return Math.abs((shooter1.getVelocity() * 60.0) / WarriorsConfig.TICKS_PER_REV);
    }
}
