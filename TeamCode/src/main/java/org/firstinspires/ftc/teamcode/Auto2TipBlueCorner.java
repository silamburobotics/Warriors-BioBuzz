package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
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
 * AUTO 2 TIP BLUE CORNER.
 * TRAVEL copied from the Strikers Auto1BlueCamera (moves, turret positions, lift/intake timing, tag search).
 * SHOOTING kept from Warriors Auto1Red (2270 RPM, custom flywheel control, wait-until-steady, gate closed during spin-up).
 * The ROBOT never turns 45 deg: only the TURRET turns (35 deg right) so the camera can see the tags.
 *
 * Opening: flywheel on (gate CLOSED) -> back 2 -> wait until steady -> gate open + intake, shoot 1 s -> gate closed
 *   -> back 8 -> shift right 50 (lifts go DOWN at the start of the shift) -> forward 7 -> lifts UP -> wait 1 -> stop intake
 *   -> turret 35 deg RIGHT -> forward 4 -> shift left 20 while looking for a BLUE tag (window TIP_CHECK_SEC from the
 *   start of the shift) -> intake on.
 * BLUE tag SEEN = hive NOT tipped:
 *   turret back to 0 -> shift left 28 -> wait until steady -> gate open (2270 RPM), 1 s -> gate closed -> shift right 26
 *   -> back 34 -> turn -90 -> lifts DOWN -> forward 10 -> wait 1 -> back 12 -> lifts UP -> shift right 50 -> forward 16.
 * BLUE tag NOT seen = hive TIPPED:
 *   turret back to 0 -> back 95 -> shift right 2 -> turn 90 + turn 90 -> turret N_TURRET_DEG (10 deg LEFT) -> lifts DOWN -> forward 12
 *   -> wait until steady -> gate open (+100 RPM), 1 s -> forward 6 -> wait 1 (gate still open) -> gate closed -> back 20
 *   -> lifts UP -> turret back to 0 -> turn -60 -> back 30.
 * Turn sign ON THIS ROBOT: - = LEFT (anticlockwise), + = RIGHT (clockwise). Turret: + = LEFT, - = RIGHT.
 * Turret must start CENTERED. Intake and flywheel run to the end.
 */
@Config
@Autonomous(name = "2TipBlueCorner", group = "Auto")
public class Auto2TipBlueCorner extends LinearOpMode {

    // ================= SHOOTING (Warriors, unchanged) =================
    public static double FLYWHEEL_RPM = 2270.0;               // Real shooter RPM (tuned in TuningFirstShot)
    public static double SECOND_SHOT_RPM_OFFSET = 0.0;        // 2nd shot (tag found) RPM = FLYWHEEL_RPM + this (was +100)
    public static double TIPPED_SHOT_RPM_OFFSET = 0.0;        // was 100. tipped shot RPM = FLYWHEEL_RPM + this

    // Wait-until-at-speed before shooting
    public static double READY_TOLERANCE_RPM = 25.0;          // measured RPM must be within +/- this of target...
    public static double READY_HOLD_MS = 200.0;               // ...continuously for this long
    public static double SPINUP_TIMEOUT_SEC = 2.5;            // max wait for the first spin-up from 0
    public static double READY_TIMEOUT_SEC = 1.5;             // max wait before later shots (never get stuck)

    // Flywheel custom control (same as TuningFirstShot / Auto1Red)
    public static double KV = 0.00025;                        // power per RPM at 12 V (the "base" power)
    public static double KS = 0.0;                            // small constant power to overcome friction
    public static double KP = 0.001;                          // extra power per RPM of error (100 RPM low -> +0.10 power)
    public static double KI = 0.0005;                         // removes the last bit of steady error
    public static double I_ZONE_RPM = 150.0;                  // only build up KI when within this many RPM of target

    public static double SHOOT_WAIT_SEC = 1.0;                // first shot: gate open this long
    public static double F_GATE_WAIT_SEC = 1.0;               // 2nd shot (tag found): gate open this long
    public static double TIPPED_SHOOT_SEC = 1.0;              // tipped shot: gate open this long

    // ================= TRAVEL (Strikers Auto1BlueCamera) =================
    // Opening
    public static double INITIAL_BACK_IN = 2.0;               // Warriors tuned first-shot spot (Strikers: 1)
    public static double OPEN_BACK_IN = 8.0;                  // Strikers: 9; 2 + 8 = same total 10" as Strikers' 1 + 9
    public static double OPEN_SHIFT_RIGHT_IN = 50.0;
    public static boolean LIFT_DOWN_WITH_SHIFT = true;        // true = lifts go DOWN at the START of the shift right
    public static double OPEN_FORWARD_IN = 7.0;
    public static double OPEN_WAIT_SEC = 1.0;
    public static double SEARCH_TURRET_DEG = -35.0;           // turret turns this far (- = RIGHT) so the camera sees the tags
    public static double OPEN_FORWARD_2_IN = 4.0;             // forward after lifts UP / intake stop, before the shift left
    public static double OPEN_SHIFT_LEFT_IN = 20.0;           // the tag search runs during this shift
    public static double TIP_CHECK_SEC = 2.0;                 // tag search window, from the START of the shift left

    // BLUE tag found (hive NOT tipped)
    public static double F_SHIFT_LEFT_0_IN = 28.0;
    public static double F_SHIFT_RIGHT_1_IN = 26.0;           // was 24
    public static double F_BACK_1_IN = 34.0;                  // back before the turn + flower pick (was 24)
    public static double F_TURN_1_DEG = -90.0;
    public static double F_FORWARD_1_IN = 10.0;               // flower pick forward (was 12)
    public static double F_WAIT_1_SEC = 1.0;
    public static double F_BACK_2_IN = 12.0;
    public static double F_SHIFT_RIGHT_2_IN = 50.0;
    public static double F_FORWARD_2_IN = 16.0;

    // BLUE tag NOT found (hive TIPPED)
    public static double N_BACK_IN = 95.0;
    public static double N_SHIFT_LEFT_1_IN = -2.0;            // - = RIGHT: shift 2" RIGHT (was +5 left)
    public static double N_TURN_DEG = 90.0;                   // done TWICE (2 x 90 = 180); was one 180 turn
    public static double N_TURRET_DEG = 30.0;                 // was 20. turret fixed at this angle for the tipped shot (+ = LEFT)
    public static double N_SHIFT_LEFT_2_IN = 30.0;            // shift LEFT before the forward move
    public static double N_FORWARD_1_IN = 20.0;
    public static double N_BACK_GATE_OPEN_IN = 35.0;          // move BACK with the gate still open, after the tipped shot
    public static double N_WAIT_SEC = 1.0;
    public static double N_BACK_2_IN = 20.0;
    public static double N_TURN_2_DEG = -60.0;
    public static double N_BACK_3_IN = 35.0;


    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx turret;                                 // null if not in the robot configuration
    private double turretHoldDeg = 0.0;                       // turret is held at this angle in every loop (0 = center)
    private LimelightShooterSubsystem vision;
    private boolean searchingTag = false;                     // true while the tag search window is open
    private boolean tagFound = false;                         // latched true when a BLUE tag is seen during the search
    private double smoothedTargetRPM = 0.0;
    private VoltageSensor battery;
    private double integral = 0.0, volts = 12.0, lastPower = 0.0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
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

        // Turret: same setup as teleop. Encoder reset here, so wherever it is now becomes 0 (center).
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

        // Limelight (only used for the tag search)
        vision = new LimelightShooterSubsystem(hardwareMap);

        telemetry.addData("Status", "Ready - 2 TIP BLUE CORNER (Strikers travel, Warriors shooting)");
        telemetry.addData("Camera", vision.getCameraName());
        telemetry.addData("Turret", turret != null ? "holding at center (0 ticks)" : "NOT FOUND - not held");
        telemetry.addData("Flywheel Target RPM", "%.0f", FLYWHEEL_RPM);
        telemetry.update();
        double rpm = FLYWHEEL_RPM;

        waitForStart();
        if (isStopRequested()) {
            vision.stop();
            return;
        }
        loopTimer.reset();

        // ---------- Opening (both outcomes) ----------
        updateFlywheel(rpm);                                                  // flywheel on, gate closed
        moveAlongHeading(drive, -INITIAL_BACK_IN);                            // back 2 while the flywheel spins up
        waitForFlywheelReady(rpm, SPINUP_TIMEOUT_SEC, "Spinning up");         // wait until actually at speed
        gate.setPosition(WarriorsConfig.OPEN_POSITION);                       // gate open
        intake.setPower(WarriorsConfig.INTAKE_POWER);                         // intake on
        holdFlywheel(rpm, SHOOT_WAIT_SEC, "Shooting");                        // first shot
        gate.setPosition(WarriorsConfig.CLOSED_POSITION);                     // gate closed (no shots while moving)
        moveAlongHeading(drive, -OPEN_BACK_IN);                               // back 8
        if (LIFT_DOWN_WITH_SHIFT) liftDown(intakeLiftLeft, intakeLiftRight);  // lifts DOWN at the start of the shift
        shiftSideways(drive, -OPEN_SHIFT_RIGHT_IN);                           // shift right 50
        if (!LIFT_DOWN_WITH_SHIFT) liftDown(intakeLiftLeft, intakeLiftRight);
        moveAlongHeading(drive, OPEN_FORWARD_IN);                             // forward 7 (garden pick)
        liftUp(intakeLiftLeft, intakeLiftRight);                              // lifts UP
        holdFlywheel(rpm, OPEN_WAIT_SEC, "Waiting");                          // wait 1
        intake.setPower(0.0);                                                 // stop intake
        turretHoldDeg = SEARCH_TURRET_DEG;                                    // TURRET 35 right (robot does NOT turn)
        moveAlongHeading(drive, OPEN_FORWARD_2_IN);                           // forward 4

        // Shift left 20, looking for a BLUE tag WHILE driving (window starts now)
        ElapsedTime searchTimer = new ElapsedTime();
        searchingTag = true;
        shiftSideways(drive, OPEN_SHIFT_LEFT_IN);
        if (opModeIsActive()) intake.setPower(WarriorsConfig.INTAKE_POWER);  // intake on
        while (opModeIsActive() && !tagFound && searchTimer.seconds() < TIP_CHECK_SEC) {
            updateFlywheel(rpm);                                              // also runs the tag search
            telemetry.addData("Step", "Tip check: looking for a BLUE tag");
            telemetry.addData("Time", "%.1f / %.1f s", searchTimer.seconds(), TIP_CHECK_SEC);
            telemetry.addData("Tags seen", vision.getTagsSeenSummary());
            telemetry.update();
        }
        searchingTag = false;
        boolean hiveTipped = !tagFound;                                       // BLUE tag seen = NOT tipped

        if (!hiveTipped) {
            // ---------- Tag FOUND: hive NOT tipped ----------
            double shotRPM = rpm + SECOND_SHOT_RPM_OFFSET;
            turretHoldDeg = 0.0;                                              // turret back to center (moves during the shift)
            shiftSideways(drive, F_SHIFT_LEFT_0_IN, shotRPM);                 // shift left 28
            waitForFlywheelReady(shotRPM, READY_TIMEOUT_SEC, "Recovering speed (2nd shot)");
            gate.setPosition(WarriorsConfig.OPEN_POSITION);
            holdFlywheel(shotRPM, F_GATE_WAIT_SEC, "Gate open (2nd shot)");
            gate.setPosition(WarriorsConfig.CLOSED_POSITION);                 // close BEFORE moving sideways
            shiftSideways(drive, -F_SHIFT_RIGHT_1_IN);                        // shift right 26
            moveAlongHeading(drive, -F_BACK_1_IN);                            // back 34
            turnDegrees(drive, F_TURN_1_DEG);                                 // turn -90
            liftDown(intakeLiftLeft, intakeLiftRight);
            moveAlongHeading(drive, F_FORWARD_1_IN);                          // forward 10 (flower pick)
            holdFlywheel(rpm, F_WAIT_1_SEC, "Waiting");
            moveAlongHeading(drive, -F_BACK_2_IN);                            // back 12
            liftUp(intakeLiftLeft, intakeLiftRight);
            shiftSideways(drive, -F_SHIFT_RIGHT_2_IN);                        // shift right 50
            moveAlongHeading(drive, F_FORWARD_2_IN);                          // forward 16
        } else {
            // ---------- Tag NOT found: hive TIPPED ----------
            double tippedRPM = rpm + TIPPED_SHOT_RPM_OFFSET;
            turretHoldDeg = 0.0;                                              // turret back to center
            moveAlongHeading(drive, -N_BACK_IN, tippedRPM);                   // back 95
            shiftSideways(drive, N_SHIFT_LEFT_1_IN, tippedRPM);               // shift -2 = 2" RIGHT
            turnDegrees(drive, N_TURN_DEG, tippedRPM);                        // turn 90 (1 of 2)
            turnDegrees(drive, N_TURN_DEG, tippedRPM);                        // turn 90 (2 of 2) = 180 total
            turretHoldDeg = N_TURRET_DEG;                                     // turret fixed at N_TURRET_DEG for this shot
            shiftSideways(drive, N_SHIFT_LEFT_2_IN, tippedRPM);               // shift left 30
            moveAlongHeading(drive, N_FORWARD_1_IN, tippedRPM);               // forward 20
            waitForFlywheelReady(tippedRPM, READY_TIMEOUT_SEC, "Tipped: recovering speed");
            gate.setPosition(WarriorsConfig.OPEN_POSITION);
            holdFlywheel(tippedRPM, TIPPED_SHOOT_SEC, "Tipped: shooting");
            moveAlongHeading(drive, -N_BACK_GATE_OPEN_IN, tippedRPM);         // back 35 (gate still open)
            holdFlywheel(tippedRPM, N_WAIT_SEC, "Tipped: waiting");
            gate.setPosition(WarriorsConfig.CLOSED_POSITION);
            moveAlongHeading(drive, -N_BACK_2_IN);                            // back 20
            liftUp(intakeLiftLeft, intakeLiftRight);
            turretHoldDeg = 0.0;                                              // turret back to center
            turnDegrees(drive, N_TURN_2_DEG);                                 // turn -60
            moveAlongHeading(drive, -N_BACK_3_IN);                            // back 35
        }
        vision.stop();

        // Intake and flywheel keep running until the period ends.
        while (opModeIsActive()) {
            double rpm1 = updateFlywheel(rpm);
            telemetry.addData("Status", "Done - intake and flywheel running");
            telemetry.addData("Hive", hiveTipped ? "TIPPED (no blue tag) - Strikers not-found path"
                    : "NOT tipped (blue tag seen) - Strikers found path");
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", rpm, rpm1);
            telemetry.update();
            sleep(20);
        }
    }

    // ------------------------------------------------------------------ lifts

    private void liftUp(Servo liftLeft, Servo liftRight) {
        if (liftLeft != null && opModeIsActive()) liftLeft.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);
        if (liftRight != null && opModeIsActive()) liftRight.setPosition(WarriorsConfig.INTAKE_LIFT_UP_POS);
    }

    private void liftDown(Servo liftLeft, Servo liftRight) {
        if (liftLeft != null && opModeIsActive()) liftLeft.setPosition(WarriorsConfig.INTAKE_LIFT_DOWN_POS);
        if (liftRight != null && opModeIsActive()) liftRight.setPosition(WarriorsConfig.INTAKE_LIFT_DOWN_POS);
    }

    // ------------------------------------------------------------------ drive (flywheel keeps running)

    /** Moves the robot along its current heading: positive = forward, negative = back. */
    private void moveAlongHeading(MecanumDrive drive, double inches) {
        moveAlongHeading(drive, inches, FLYWHEEL_RPM);
    }

    private void moveAlongHeading(MecanumDrive drive, double inches, double targetRPM) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(
                drive.actionBuilder(here)
                        .strafeTo(new Vector2d(
                                here.position.x + inches * Math.cos(heading),
                                here.position.y + inches * Math.sin(heading)))
                        .build(),
                targetRPM);
    }

    /** Sideways move with the heading held: positive = LEFT, negative = RIGHT. Left of the heading is (-sin, cos). */
    private void shiftSideways(MecanumDrive drive, double leftInches) {
        shiftSideways(drive, leftInches, FLYWHEEL_RPM);
    }

    private void shiftSideways(MecanumDrive drive, double leftInches, double targetRPM) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(
                drive.actionBuilder(here)
                        .strafeTo(new Vector2d(
                                here.position.x - leftInches * Math.sin(heading),
                                here.position.y + leftInches * Math.cos(heading)))
                        .build(),
                targetRPM);
    }

    /** Turn in place. On THIS robot: - = LEFT (anticlockwise), + = RIGHT (clockwise). */
    private void turnDegrees(MecanumDrive drive, double degrees) {
        turnDegrees(drive, degrees, FLYWHEEL_RPM);
    }

    private void turnDegrees(MecanumDrive drive, double degrees, double targetRPM) {
        if (!opModeIsActive()) return;
        runWithFlywheel(
                drive.actionBuilder(drive.localizer.getPose())
                        .turn(Math.toRadians(degrees))
                        .build(),
                targetRPM);
    }

    /** Like Actions.runBlocking, but keeps the flywheel (and turret hold / tag search) running while the action runs. */
    private void runWithFlywheel(Action action, double targetRPM) {
        boolean running = true;
        while (opModeIsActive() && running) {
            updateFlywheel(targetRPM);
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }

    // ------------------------------------------------------------------ shooting (Warriors)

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

    /**
     * One loop step: holds the turret at turretHoldDeg, runs the tag search (while open), and one flywheel control
     * step (custom control: ONE power, sent to BOTH motors). Returns measured RPM.
     */
    private double updateFlywheel(double targetRPM) {
        if (turret != null) {
            double ticksPerDeg = (WarriorsConfig.TURRET_TICKS_PER_REV * WarriorsConfig.TURRET_GEAR_RATIO) / 360.0;
            double deg = Range.clip(turretHoldDeg, -WarriorsConfig.TURRET_MAX_ANGLE_DEG, WarriorsConfig.TURRET_MAX_ANGLE_DEG);
            turret.setTargetPosition((int) Math.round(deg * ticksPerDeg));
            turret.setPower(WarriorsConfig.TURRET_MAX_POWER);
        }
        if (searchingTag && !tagFound && vision != null) {
            vision.update(false);                             // BLUE alliance tags only
            if (vision.isTargetVisible()) tagFound = true;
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
