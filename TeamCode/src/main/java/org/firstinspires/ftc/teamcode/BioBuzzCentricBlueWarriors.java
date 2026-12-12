package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Warriors Variant - Dedicated TeleOp OpMode for BLUE Alliance.
 * Filtered strictly to Blue Alliance AprilTags: Left (39, 40) | Right (43, 44).
 * All tunable parameters are loaded directly from WarriorsConfig.
 *
 * Flywheel uses the same CUSTOM control as Auto1Red / TuningFirstShot: ONE power computed in code and
 * sent to BOTH motors, battery-compensated:
 *     power = (KS + KV * rpm) * 12V / battery  +  KP * error  +  KI * integral(error)
 */
@Config
@TeleOp(name = "BioBuzz Centric BLUE Warriors", group = "TeleOp")
public class BioBuzzCentricBlueWarriors extends LinearOpMode {

    public enum IntakeMode {
        STOPPED,
        FORWARD,
        REVERSE
    }

    // Flywheel custom control (same values as Auto1Red, tuned with TuningFirstShot)
    public static double KV = 0.00025;                   // power per RPM at 12 V (the "base" power)
    public static double KS = 0.0;                       // small constant power to overcome friction
    public static double KP = 0.001;                     // extra power per RPM of error (100 RPM low -> +0.10 power)
    public static double KI = 0.0005;                    // removes the last bit of steady error
    public static double I_ZONE_RPM = 150.0;             // only build up KI when within this many RPM of target
    public static double READY_TOLERANCE_RPM = 25.0;     // telemetry shows READY when within +/- this of target
    public static boolean READY_RUMBLE = true;           // vibrate gamepad 2 when auto-aim is locked AND flywheel is at speed
    public static double READY_RUMBLE_HOLD_MS = 150.0;   // must stay ready this long before buzzing (ignores flicker)
    public static int READY_RUMBLE_BLIPS = 2;            // number of short buzzes

    private VoltageSensor battery;
    private double flywheelIntegral = 0.0, batteryVolts = 12.0, flywheelPower = 0.0;
    private final ElapsedTime flywheelLoopTimer = new ElapsedTime();
    private final ElapsedTime batteryTimer = new ElapsedTime();
    private final ElapsedTime readyHoldTimer = new ElapsedTime();
    private boolean wasReadyToShoot = false;            // ready (aimed + at speed + gate closed) last loop
    private boolean readyRumbleDone = false;            // already buzzed for this "ready" period

    // State variables
    private boolean isIntakeLiftUp = true;               // Default UP position
    private final ElapsedTime gateOpenTimer = new ElapsedTime();
    private boolean isGateOpen = false;                 // false = Closed, true = Open
    private boolean isShifterOpen = false;              // false = Closed, true = Open
    private double targetTurretAngle = 0.0;             // Target angle in degrees (-90.0 to +90.0)
    private double smoothedTargetRPM = 0.0;             // Slew-rate filtered target RPM
    private IntakeMode intakeMode = IntakeMode.STOPPED;

    // Hardcoded BLUE Alliance
    private final boolean isRedAlliance = false;
    private boolean autoAimActive = false; // OFF by default

    // Vision Subsystem
    private LimelightShooterSubsystem visionSubsystem;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 1. Mecanum Drive Motors
        DcMotorEx leftFront = hardwareMap.get(DcMotorEx.class, WarriorsConfig.LEFT_FRONT_NAME);
        DcMotorEx leftBack = hardwareMap.get(DcMotorEx.class, WarriorsConfig.LEFT_BACK_NAME);
        DcMotorEx rightFront = hardwareMap.get(DcMotorEx.class, WarriorsConfig.RIGHT_FRONT_NAME);
        DcMotorEx rightBack = hardwareMap.get(DcMotorEx.class, WarriorsConfig.RIGHT_BACK_NAME);

        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 2. Intake Motor & Dual Synchronized Intake Lift Servos
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, WarriorsConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Servo intakeLiftLeft;
        Servo intakeLiftRight;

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

        // Set initial intake lift position to UP by default
        isIntakeLiftUp = true;
        double initPos = WarriorsConfig.INTAKE_LIFT_UP_POS;
        if (intakeLiftLeft != null) intakeLiftLeft.setPosition(initPos);
        if (intakeLiftRight != null) intakeLiftRight.setPosition(initPos);

        // 3. Axon Gate & Shifter Servos
        Servo axonGateServo = hardwareMap.get(Servo.class, WarriorsConfig.GATE_SERVO);
        Servo shifterServo = hardwareMap.get(Servo.class, WarriorsConfig.SHIFTER_SERVO);

        isGateOpen = false;
        isShifterOpen = false;
        axonGateServo.setPosition(WarriorsConfig.CLOSED_POSITION);
        shifterServo.setPosition(WarriorsConfig.SHIFTER_CLOSED_POSITION);

        // 4. Shooter Motors (custom control: same power to both motors; M1's encoder still counts for RPM)
        DcMotorEx shooter1 = hardwareMap.get(DcMotorEx.class, WarriorsConfig.MOTOR_1_NAME);
        DcMotorEx shooter2 = hardwareMap.get(DcMotorEx.class, WarriorsConfig.MOTOR_2_NAME);
        battery = hardwareMap.voltageSensor.iterator().next();

        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // 5. Turret Motor
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, WarriorsConfig.TURRET_NAME);
        turret.setDirection(WarriorsConfig.TURRET_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(WarriorsConfig.TURRET_MAX_POWER);

        // 6. Initialize Limelight Shooter Subsystem
        visionSubsystem = new LimelightShooterSubsystem(hardwareMap);

        // Wait for Start
        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Status", "Initialized BLUE ALLIANCE WARRIORS Program!");
            telemetry.addData("Camera Hardware", visionSubsystem.getCameraName());
            telemetry.addData("Active Alliance", "BLUE ALLIANCE (Tags 39, 40, 43, 44)");
            telemetry.addData("Intake Lift State", "DEFAULT UP (%.2f)", WarriorsConfig.INTAKE_LIFT_UP_POS);
            telemetry.addData("Gate State", "CLOSED (%.2f)", WarriorsConfig.CLOSED_POSITION);
            telemetry.addData("Shifter State", "CLOSED (%.2f)", WarriorsConfig.SHIFTER_CLOSED_POSITION);
            telemetry.addData("Turret State", "CENTER HOME (0°)");
            telemetry.update();
            sleep(20);
        }

        boolean lastIntakeAState = false;
        boolean lastIntakeBState = false;
        boolean lastShifterAState = false;
        boolean lastShooterYState = false;
        boolean lastAutoAimRBState = false;
        double lastIntakePower = Double.NaN;
        flywheelLoopTimer.reset();

        while (opModeIsActive()) {

            // --- Auto-Aim Controls (Gamepad 2: Right Bumper / G2.RB = Toggle ON/OFF, Left Bumper / G2.LB = Hold-to-Aim) ---
            if (gamepad2.right_bumper && !lastAutoAimRBState) {
                autoAimActive = !autoAimActive;
                if (!autoAimActive) {
                    visionSubsystem.resetLock();
                }
            }
            lastAutoAimRBState = gamepad2.right_bumper;

            // Active if toggled ON via G2.RB OR held down via G2.LB
            boolean isAutoAimEngaged = autoAimActive || gamepad2.left_bumper;

            // Update Limelight Vision Subsystem: Camera stream & AprilTag processing ONLY run while auto-aim is engaged (saves CPU & battery)
            visionSubsystem.setCameraActive(isAutoAimEngaged);
            if (isAutoAimEngaged) {
                visionSubsystem.update(isRedAlliance);
            } else {
                visionSubsystem.resetLock();
            }

            // ==========================================
            // GAMEPAD 1: MECANUM DRIVE & INTAKE (Gamepad 1 ONLY)
            // ==========================================
            double y = WarriorsConfig.INVERT_DRIVE_Y ? gamepad1.left_stick_y : -gamepad1.left_stick_y;
            double x = WarriorsConfig.INVERT_STRAFE_X ? -gamepad1.left_stick_x : gamepad1.left_stick_x;
            double rx = WarriorsConfig.INVERT_TURN_JOYSTICK ? -gamepad1.right_stick_x : gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
            double leftFrontPower = ((y + x + rx) / denominator) * WarriorsConfig.DRIVE_POWER_SCALE;
            double leftBackPower = ((y - x + rx) / denominator) * WarriorsConfig.DRIVE_POWER_SCALE;
            double rightFrontPower = ((y - x - rx) / denominator) * WarriorsConfig.DRIVE_POWER_SCALE;
            double rightBackPower = ((y + x - rx) / denominator) * WarriorsConfig.DRIVE_POWER_SCALE;

            leftFront.setPower(leftFrontPower);
            leftBack.setPower(leftBackPower);
            rightFront.setPower(rightFrontPower);
            rightBack.setPower(rightBackPower);

            // --- Intake Motor Control (Gamepad 1 - Button A: Forward, Button B: Reverse) ---
            if (gamepad1.a && !lastIntakeAState) {
                intakeMode = (intakeMode == IntakeMode.FORWARD) ? IntakeMode.STOPPED : IntakeMode.FORWARD;
            }
            lastIntakeAState = gamepad1.a;

            if (gamepad1.b && !lastIntakeBState) {
                intakeMode = (intakeMode == IntakeMode.REVERSE) ? IntakeMode.STOPPED : IntakeMode.REVERSE;
            }
            lastIntakeBState = gamepad1.b;

            double intakePower = 0.0;
            if (intakeMode == IntakeMode.FORWARD) {
                intakePower = WarriorsConfig.INTAKE_POWER;
            } else if (intakeMode == IntakeMode.REVERSE) {
                intakePower = -WarriorsConfig.INTAKE_POWER;
            }

            if (intakePower != lastIntakePower) {
                intake.setPower(intakePower);
                lastIntakePower = intakePower;
            }

            // --- Synchronized Dual Intake Lift Servos Control (Gamepad 1 - Left Bumper: hold = DOWN, release = UP) ---
            isIntakeLiftUp = !gamepad1.left_bumper; // Hold left bumper = arms DOWN, release = arms UP

            double targetLeftLiftPos = isIntakeLiftUp ? WarriorsConfig.INTAKE_LIFT_UP_POS : WarriorsConfig.INTAKE_LIFT_DOWN_POS;
            double targetRightLiftPos = isIntakeLiftUp ? WarriorsConfig.INTAKE_LIFT_UP_POS : WarriorsConfig.INTAKE_LIFT_DOWN_POS;

            if (intakeLiftLeft != null) {
                intakeLiftLeft.setPosition(targetLeftLiftPos);
            }
            if (intakeLiftRight != null) {
                intakeLiftRight.setPosition(targetRightLiftPos);
            }

            // ==========================================
            // GAMEPAD 2: GATE, SHIFTER & SHOOTER
            // ==========================================

            // --- Axon Gate Servo (hold G2.B = Open, release = Close; G2.X does nothing) ---
            boolean wasGateOpen = isGateOpen;
            isGateOpen = gamepad2.b;
            if (isGateOpen && !wasGateOpen) {
                gateOpenTimer.reset(); // gate just started opening: begin the kick
            }
            double targetGatePos;
            if (!isGateOpen) {
                targetGatePos = WarriorsConfig.CLOSED_POSITION;
            } else if (gateOpenTimer.milliseconds() < WarriorsConfig.GATE_KICK_MS) {
                targetGatePos = WarriorsConfig.GATE_KICK_POSITION; // opens to the kick position first...
            } else {
                targetGatePos = WarriorsConfig.OPEN_POSITION;      // ...then comes back to the open position
            }
            axonGateServo.setPosition(targetGatePos);

            // --- Shifter Servo (Gamepad 2: Button A = Toggle Open / Closed) ---
            if (gamepad2.a && !lastShifterAState) {
                isShifterOpen = !isShifterOpen;
            }
            lastShifterAState = gamepad2.a;

            double targetShifterPos = isShifterOpen ? WarriorsConfig.SHIFTER_OPEN_POSITION : WarriorsConfig.SHIFTER_CLOSED_POSITION;
            shifterServo.setPosition(targetShifterPos);

            // --- Turret Auto-Aim to AprilTag when active, otherwise Center Home (0.0°) ---
            double ticksPerDegree = (WarriorsConfig.TURRET_TICKS_PER_REV * WarriorsConfig.TURRET_GEAR_RATIO) / 360.0;
            double currentTurretAngle = turret.getCurrentPosition() / ticksPerDegree;

            if (isAutoAimEngaged && visionSubsystem.isTargetVisible()) {
                if (Math.abs(visionSubsystem.getTxError()) > LimelightShooterSubsystem.AIM_DEADBAND_DEG) {
                    targetTurretAngle = visionSubsystem.getTurretTargetAngle(currentTurretAngle);
                }
            } else {
                targetTurretAngle = 0.0; // Center home position when target is not visible or auto-aim is OFF
            }
            targetTurretAngle = Range.clip(targetTurretAngle, -WarriorsConfig.TURRET_MAX_ANGLE_DEG, WarriorsConfig.TURRET_MAX_ANGLE_DEG);

            int targetTurretTicks = (int) Math.round(targetTurretAngle * ticksPerDegree);
            turret.setTargetPosition(targetTurretTicks);
            turret.setPower(WarriorsConfig.TURRET_MAX_POWER);

            // --- Shooter Flywheel Control (Gamepad 2: Y = Toggle ON/OFF) ---
            if (gamepad2.y && !lastShooterYState) {
                WarriorsConfig.FLYWHEEL_ENABLED = !WarriorsConfig.FLYWHEEL_ENABLED;
            }
            lastShooterYState = gamepad2.y;

            shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
            shooter2.setDirection(WarriorsConfig.MOTOR_2_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

            // Dynamic distance-based flywheel RPM calculation
            double manualBaseRPM = isShifterOpen ? WarriorsConfig.FLYWHEEL_OPEN_RPM : WarriorsConfig.FLYWHEEL_CLOSED_RPM;
            double currentTargetRPM;
            if (autoAimActive && visionSubsystem.isTargetVisible()) {
                currentTargetRPM = visionSubsystem.getFlywheelTargetRPM(isShifterOpen, manualBaseRPM);
            } else {
                currentTargetRPM = manualBaseRPM;
            }

            // Target RPM Slew Rate Limiter to eliminate momentum overshoot
            double desiredRPM = WarriorsConfig.FLYWHEEL_ENABLED ? currentTargetRPM : 0.0;
            double maxRPMChangePerLoop = 60.0;
            smoothedTargetRPM += Range.clip(desiredRPM - smoothedTargetRPM, -maxRPMChangePerLoop, maxRPMChangePerLoop);

            // Custom flywheel control (same as Auto1Red): ONE power, sent to BOTH motors
            double actualTPS1 = shooter1.getVelocity();
            double actualRPM1 = Math.abs((actualTPS1 * 60.0) / WarriorsConfig.TICKS_PER_REV);
            double dt = Math.min(flywheelLoopTimer.seconds(), 0.1);
            flywheelLoopTimer.reset();
            if (batteryTimer.milliseconds() > 250) {             // battery read is slow: only 4x per second
                double v = battery.getVoltage();
                if (v > 6.0) batteryVolts = v;
                batteryTimer.reset();
            }
            if (smoothedTargetRPM > 50.0) {
                double error = smoothedTargetRPM - actualRPM1;
                if (Math.abs(error) < I_ZONE_RPM) flywheelIntegral += error * dt;
                if (KI > 0) flywheelIntegral = Range.clip(flywheelIntegral, -0.2 / KI, 0.2 / KI); // KI part limited to +/-0.2 power
                double feedforward = (KS + KV * smoothedTargetRPM) * 12.0 / batteryVolts;
                flywheelPower = Range.clip(feedforward + KP * error + KI * flywheelIntegral, 0.0, 1.0);
            } else {
                flywheelIntegral = 0.0;
                flywheelPower = 0.0;
            }
            shooter1.setPower(flywheelPower);
            shooter2.setPower(flywheelPower);
            boolean shooterReady = WarriorsConfig.FLYWHEEL_ENABLED
                    && smoothedTargetRPM >= currentTargetRPM
                    && Math.abs(currentTargetRPM - actualRPM1) <= READY_TOLERANCE_RPM;

            // --- Ready-to-shoot alert (Gamepad 2 vibrates): auto-aim locked + flywheel at speed + gate still closed ---
            boolean readyToShoot = isAutoAimEngaged
                    && visionSubsystem.isTargetVisible()
                    && visionSubsystem.isAimed()
                    && shooterReady
                    && !gamepad2.b;
            if (readyToShoot && !wasReadyToShoot) {
                readyHoldTimer.reset();                      // just became ready: start the hold timer
                readyRumbleDone = false;
            }
            if (readyToShoot && !readyRumbleDone && readyHoldTimer.milliseconds() >= READY_RUMBLE_HOLD_MS) {
                if (READY_RUMBLE) gamepad2.rumbleBlips(READY_RUMBLE_BLIPS);   // buzz ONCE per ready period
                readyRumbleDone = true;
            }
            if (!readyToShoot && wasReadyToShoot) {
                gamepad2.stopRumble();                       // no longer ready (shot taken / lost aim / gate open)
            }
            wasReadyToShoot = readyToShoot;

            // ==========================================
            // TELEMETRY
            // ==========================================
            telemetry.addData("--- Alliance ---", "BLUE ALLIANCE WARRIORS (Tags 39, 40, 43, 44)");
            telemetry.addData("Mecanum Drive Powers", "LF:%.2f LB:%.2f RF:%.2f RB:%.2f",
                    leftFrontPower, leftBackPower, rightFrontPower, rightBackPower);
            telemetry.addData("Intake Motor (G1.A/B)", "%s (%.2f)", intakeMode.name(), intakePower);
            telemetry.addData("Intake Lift Arms (G1.LB)", isIntakeLiftUp ? "UP (L:%.2f | R:%.2f)" : "DOWN (L:%.2f | R:%.2f)",
                    targetLeftLiftPos, targetRightLiftPos);

            telemetry.addData("--- Vision & Shooter Status ---", "");
            telemetry.addData("AprilTags in View", visionSubsystem.getTagsSeenSummary());
            if (visionSubsystem.isTargetVisible()) {
                boolean isAimed = visionSubsystem.isAimed();
                telemetry.addData("Limelight Target", "%s Tag #%d | tx: %.1f° | ty: %.1f° | Dist: %.1fin",
                        isAimed ? "[LOCKED ON TARGET - READY TO SHOOT!]" : "[ALIGNING...]",
                        visionSubsystem.getDetectedTagId(), visionSubsystem.getTx(), visionSubsystem.getTy(), visionSubsystem.getCalculatedDistanceInches());
            } else {
                telemetry.addData("Limelight Target", "[SEARCHING] Looking for BLUE tags (39, 40, 43, 44)...");
            }

            telemetry.addData("Turret Auto-Aim", "G2.RB Toggle: %s | G2.LB Hold: %s (Status: %s)",
                    autoAimActive ? "ON" : "OFF",
                    gamepad2.left_bumper ? "HELD" : "RELEASED",
                    isAutoAimEngaged ? "ACTIVE" : "OFF (Center Home)");
            telemetry.addData("Turret Angle", "Target: %.1f° | Current: %.1f° (%d ticks)",
                    targetTurretAngle, currentTurretAngle, turret.getCurrentPosition());
            telemetry.addData("Shooter Flywheel (G2.Y)", WarriorsConfig.FLYWHEEL_ENABLED ? "RUNNING (Target: %.0f RPM)" : "STOPPED", currentTargetRPM);
            telemetry.addData("Shooter Measured", "%.0f RPM | power %.0f%% (both motors) | battery %.2f V",
                    actualRPM1, flywheelPower * 100.0, batteryVolts);
            telemetry.addData("SHOOTER", shooterReady ? ">>> READY - at speed <<<" : "not ready (spinning up / recovering)");
            telemetry.addData("OPEN GATE (G2 buzz)", readyToShoot ? ">>> AIMED + AT SPEED - OPEN GATE <<<" : "-");

            telemetry.update();
        }

        if (visionSubsystem != null) {
            visionSubsystem.stop();
        }
    }
}
