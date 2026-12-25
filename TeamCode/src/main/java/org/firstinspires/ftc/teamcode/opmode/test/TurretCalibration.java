package org.firstinspires.ftc.teamcode.opmode.test;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.cmd.TurretCommands;
import org.firstinspires.ftc.teamcode.opmode.BaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.Locale;

// Other coders, ignore this AI-generated calibration OpMode. It just works, even if we don't understand how :p
@TeleOp(name = "Turret Calibration", group = "Tests")
public class TurretCalibration extends BaseOpMode {
    private enum CalibrationStep {
        STEP_1_DIRECTION("1/4: DIRECTION & ZERO CHECK"),
        STEP_2_PID_TUNING("2/4: PID & WRAPAROUND TUNING"),
        STEP_3_AIMING_AND_DRIVE("3/4: CLOSEST GOAL & DRIVE TEST"),
        STEP_4_WIRE_CALIBRATION("4/4: WIRE FEEDFORWARD CALIBRATION");

        final String label;

        CalibrationStep(String label) {
            this.label = label;
        }
    }

    private CalibrationStep currentStep = CalibrationStep.STEP_1_DIRECTION;
    private double targetAngleDeg = 0.0;
    private double tunableKp = 0.0;
    private double tunableKs = 0.0;
    private Command pidTuneCommand;
    private Command closestGoalCommand;

    private static final double CALIBRATION_KP = 0.015;
    private static final double CALIBRATION_KS = 0.09;
    private static final double KW_ADJUSTMENT = 0.01;
    private static final double SETTLE_ERROR_DEG = 2.0;
    private static final double SETTLE_TIMEOUT_SECONDS = 2.0;
    private static final int REQUIRED_STABLE_CHECKS = 3;

    private final double[] calibratedKw = new double[37];

    private final ElapsedTime endpointTimer = new ElapsedTime();

    private int calibrationPass = 0;
    private boolean calibratingRight = true;
    private boolean rightPassed = false;
    private boolean leftPassed = false;
    private int stableChecks = 0;
    private boolean calibrationFinished = false;
    private String calibrationStatus = "Not started";

    private boolean prevX, prevY, prevLb, prevRb;
    private boolean prevUp, prevDown, prevLeft, prevRight;
    private boolean prevA, prevB, prevReset;
    private boolean prevLt, prevRt;

    @Override
    public void onInit() {
        robot.turret.resetEncoder();
        robot.turret.setPower(0);

        pidTuneCommand = infinite(() -> {
            double normalizedAngle = targetAngleDeg;
            while (normalizedAngle > 135) normalizedAngle -= 360;
            while (normalizedAngle < -225) normalizedAngle += 360;

            double error = normalizedAngle - robot.turret.getHeading();
            double staticPower = (Math.abs(error) < 0.5)
                    ? 0.0
                    : Math.signum(error) * tunableKs;

            double power = Range.clip(tunableKp * error + staticPower, -1, 1);
            robot.turret.setPower(power);
        })
                .setEnd(interrupted -> robot.turret.setPower(0))
                .requiring(robot.turret)
                .until(() -> currentStep != CalibrationStep.STEP_2_PID_TUNING);

        closestGoalCommand = TurretCommands.goalAimingMacro(robot.turret, robot.drivetrain.follower)
                .until(() -> currentStep != CalibrationStep.STEP_3_AIMING_AND_DRIVE);
    }

    @Override
    public void onLoop() {
        // Global: Reset Robot Pose to (70.75, 70.75, 0)
        if (gamepad1.right_stick_button && !prevReset) {
            robot.drivetrain.follower.setPose(new Pose(70.75, 70.75, 0));
        }

        // Global: Zero Turret Encoder
        if (gamepad2.y && !prevY
                && currentStep != CalibrationStep.STEP_4_WIRE_CALIBRATION) {
            robot.turret.resetEncoder();
            targetAngleDeg = 0.0;
        }

        // Global: Advance State Machine (G2 X: Step 1 -> Step 2 -> Step 3 -> Step 4 -> Step 1)
        if (gamepad2.x && !prevX) {
            switch (currentStep) {
                case STEP_1_DIRECTION:
                    currentStep = CalibrationStep.STEP_2_PID_TUNING;
                    targetAngleDeg = robot.turret.getHeading();
                    Scheduler.schedule(pidTuneCommand);
                    break;

                case STEP_2_PID_TUNING:
                    currentStep = CalibrationStep.STEP_3_AIMING_AND_DRIVE;
                    Scheduler.schedule(closestGoalCommand);
                    break;

                case STEP_3_AIMING_AND_DRIVE:
                    currentStep = CalibrationStep.STEP_4_WIRE_CALIBRATION;
                    startWireCalibration();
                    break;

                case STEP_4_WIRE_CALIBRATION:
                    currentStep = CalibrationStep.STEP_1_DIRECTION;
                    robot.turret.setPower(0);
                    break;
            }
        }

        switch (currentStep) {
            case STEP_1_DIRECTION:
                if (gamepad2.right_bumper && !prevRb) {
                    DcMotorSimple.Direction nextDir =
                            (robot.turret.turret.getDirection() == DcMotorSimple.Direction.FORWARD)
                                    ? DcMotorSimple.Direction.REVERSE
                                    : DcMotorSimple.Direction.FORWARD;
                    robot.turret.setDirection(nextDir);
                }

                // Push G2 left stick LEFT (-X) -> positive power -> must turn CCW
                robot.turret.setPower(-gamepad2.left_stick_x * 0.5);
                break;

            case STEP_2_PID_TUNING:
                if (gamepad2.left_bumper && !prevLb) {
                    targetAngleDeg = (targetAngleDeg >= 0) ? -225.0 : 135.0;
                }

                double angleAdj = 0;
                if (gamepad2.dpad_up && !prevUp) angleAdj += 5.0;
                if (gamepad2.dpad_down && !prevDown) angleAdj -= 5.0;
                if (gamepad2.a && !prevA) angleAdj += 45.0;
                if (gamepad2.b && !prevB) angleAdj -= 45.0;
                if (angleAdj != 0) {
                    targetAngleDeg += angleAdj;
                    while (targetAngleDeg > 135) targetAngleDeg -= 360;
                    while (targetAngleDeg < -225) targetAngleDeg += 360;
                }

                double kpAdj = 0;
                if (gamepad2.dpad_right && !prevRight) kpAdj += 0.001;
                if (gamepad2.dpad_left && !prevLeft) kpAdj -= 0.001;
                if (kpAdj != 0) {
                    tunableKp = Math.max(0.0, tunableKp + kpAdj);
                }

                if (gamepad2.right_trigger > 0.5 && !prevRt) {
                    tunableKs += 0.01;
                }
                if (gamepad2.left_trigger > 0.5 && !prevLt) {
                    tunableKs = Math.max(0.0, tunableKs - 0.01);
                }
                break;

            case STEP_3_AIMING_AND_DRIVE:
                robot.drivetrain.follower.manual(
                        ManualDrive.fieldCentric(
                                -gamepad1.left_stick_y,
                                -gamepad1.left_stick_x,
                                -gamepad1.right_stick_x,
                                robot.drivetrain.follower.pose().heading()
                        )
                );
                break;

            case STEP_4_WIRE_CALIBRATION:
                runWireCalibration();
                break;
        }

        prevX = gamepad2.x;
        prevY = gamepad2.y;
        prevLb = gamepad2.left_bumper;
        prevRb = gamepad2.right_bumper;
        prevUp = gamepad2.dpad_up;
        prevDown = gamepad2.dpad_down;
        prevLeft = gamepad2.dpad_left;
        prevRight = gamepad2.dpad_right;
        prevA = gamepad2.a;
        prevB = gamepad2.b;
        prevReset = gamepad1.right_stick_button;
        prevLt = gamepad2.left_trigger > 0.5;
        prevRt = gamepad2.right_trigger > 0.5;

        updateTelemetry();
    }

    private void startWireCalibration() {
        for (int i = 0; i < calibratedKw.length; i++) {
            calibratedKw[i] = 0.0;
        }

        calibrationPass = 0;
        calibratingRight = true;
        rightPassed = false;
        leftPassed = false;
        stableChecks = 0;
        calibrationFinished = false;

        startEndpoint(135.0);
        calibrationStatus = "Starting at +135 degrees";
    }

    private void startEndpoint(double target) {
        targetAngleDeg = target;
        stableChecks = 0;
        endpointTimer.reset();

        if (calibratingRight) {
            rightPassed = false;
        } else {
            leftPassed = false;
        }
    }

    private void runWireCalibration() {
        if (calibrationFinished) {
            robot.turret.setPower(0);
            return;
        }

        double heading = robot.turret.getHeading();
        double error = targetAngleDeg - heading;

        double staticPower = (Math.abs(error) < SETTLE_ERROR_DEG)
                ? 0.0
                : Math.signum(error) * CALIBRATION_KS;

        double power = Range.clip(
                CALIBRATION_KP * error + staticPower + getCalibrationKw(heading),
                -1.0,
                1.0
        );

        robot.turret.setPower(power);

        if (Math.abs(error) <= SETTLE_ERROR_DEG) {
            stableChecks++;
        } else {
            stableChecks = 0;
        }

        if (stableChecks >= REQUIRED_STABLE_CHECKS) {
            if (calibratingRight) {
                rightPassed = true;
                calibrationStatus = String.format(
                        Locale.US,
                        "Right endpoint %.0f passed (error %.2f)",
                        targetAngleDeg,
                        error
                );
            } else {
                leftPassed = true;
                calibrationStatus = String.format(
                        Locale.US,
                        "Left endpoint %.0f passed (error %.2f)",
                        targetAngleDeg,
                        error
                );
            }

            advanceWireCalibration();
            return;
        }

        if (endpointTimer.seconds() >= SETTLE_TIMEOUT_SECONDS) {
            int index = getEndpointIndex(targetAngleDeg);

            if (Math.abs(error) > SETTLE_ERROR_DEG) {
                calibratedKw[index] = Range.clip(
                        calibratedKw[index] + Math.signum(error) * KW_ADJUSTMENT,
                        -1.0,
                        1.0
                );

                calibrationStatus = String.format(
                        Locale.US,
                        "Endpoint %.0f failed (error %.2f): kW adjusted to %.4f",
                        targetAngleDeg,
                        error,
                        calibratedKw[index]
                );
            } else {
                calibrationStatus = String.format(
                        Locale.US,
                        "Endpoint %.0f timed out; error %.2f, no kW adjustment",
                        targetAngleDeg,
                        error
                );
            }

            advanceWireCalibration();
        }
    }

    private void advanceWireCalibration() {
        if (calibratingRight) {
            calibratingRight = false;
            startEndpoint(-225.0 + calibrationPass * 10.0);
            return;
        }

        if (rightPassed && leftPassed) {
            calibrationPass++;

            if (calibrationPass >= 10) {
                finishWireCalibration();
                return;
            }
        }

        calibratingRight = true;
        startEndpoint(135.0 - calibrationPass * 10.0);
    }

    private int getEndpointIndex(double angle) {
        return (int) Math.round((angle + 225.0) / 10.0);
    }

    private double getCalibrationKw(double heading) {
        double position = Range.clip((heading + 225.0) / 10.0, 0.0, 36.0);

        int lowerIndex = (int) Math.floor(position);
        int upperIndex = Math.min(lowerIndex + 1, 36);

        double fraction = position - lowerIndex;

        return calibratedKw[lowerIndex]
                + (calibratedKw[upperIndex] - calibratedKw[lowerIndex]) * fraction;
    }

    private void finishWireCalibration() {
        calibrationFinished = true;
        robot.turret.setPower(0);

        StringBuilder initializer = new StringBuilder("new double[] {");

        for (int i = 0; i < calibratedKw.length; i++) {
            if (i > 0) initializer.append(", ");
            initializer.append(String.format(Locale.US, "%.4f", calibratedKw[i]));
        }

        initializer.append("}");

        RobotLog.ii("TurretCalibration", "WIRE CALIBRATION COMPLETE");
        RobotLog.ii("TurretCalibration", "TRACKING_KW = " + initializer);

        calibrationStatus = "COMPLETE - kW array printed to Logcat";
    }

    private void updateTelemetry() {
        Pose pose = robot.drivetrain.follower.pose();
        double currentHeading = robot.turret.getHeading();

        telemetry.addData("=== ACTIVE STEP ===", currentStep.label);

        switch (currentStep) {
            case STEP_1_DIRECTION:
                telemetry.addLine("GOAL: Push G2 LS Left -> Turret must turn CCW & Heading +");
                telemetry.addLine("  [G2 LS X] Manual Turn | [G2 RB] Flip Motor Direction");
                telemetry.addLine("  [G2 Y] Zero Turret at Straight-Forward 0 deg");
                break;

            case STEP_2_PID_TUNING:
                telemetry.addLine("GOAL: Tune kP & test +135 <-> -225 full unwind");
                telemetry.addLine("  [G2 LB] Wraparound (+135 <-> -225)");
                telemetry.addLine("  [G2 D-Pad U/D] +/- 5 deg | [G2 A/B] +/- 45 deg");
                telemetry.addLine("  [G2 D-Pad L/R] Tune kP (+/- 0.001)");
                telemetry.addLine("  [G2 RT/LT] Tune kStatic (+/- 0.01)");
                break;

            case STEP_3_AIMING_AND_DRIVE:
                telemetry.addLine("GOAL: Drive & spin to verify auto-aim on closer goal");
                telemetry.addLine("  [G1 LS] Drive | [G1 RS X] Turn");
                break;

            case STEP_4_WIRE_CALIBRATION:
                telemetry.addLine("GOAL: Calibrate position-dependent wire feedforward");
                telemetry.addLine("  [G2 X] Exit calibration");
                telemetry.addData("  Pass", (calibrationPass + 1) + "/10");
                telemetry.addData("  Direction", calibratingRight ? "Moving to RIGHT endpoint" : "Moving to LEFT endpoint");
                telemetry.addData("  Target", String.format(Locale.US, "%.1f deg", targetAngleDeg));
                telemetry.addData("  Stable Checks", stableChecks + "/" + REQUIRED_STABLE_CHECKS);
                telemetry.addData("  Endpoint Timer", String.format(Locale.US, "%.2f s", endpointTimer.seconds()));
                telemetry.addData("  Right Passed", rightPassed);
                telemetry.addData("  Left Passed", leftPassed);
                telemetry.addData("  Current kW", String.format(Locale.US, "%.4f", getCalibrationKw(currentHeading)));
                telemetry.addData("  Status", calibrationStatus);
                break;
        }

        telemetry.addLine("=== LIVE VALUES ===");
        telemetry.addData("  Turret Direction", robot.turret.turret.getDirection());
        telemetry.addData("  Tunable kP", String.format(Locale.US, "%.4f", tunableKp));
        telemetry.addData("  Tunable kStatic", String.format(Locale.US, "%.3f", tunableKs));
        telemetry.addData("  Turret Heading", String.format(Locale.US,
                "%.1f deg (Target: %.1f | Err: %.1f)",
                currentHeading, targetAngleDeg, targetAngleDeg - currentHeading));
        telemetry.addData("  Robot Pose", String.format(Locale.US,
                "X: %.2f | Y: %.2f | H: %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));

        telemetry.addLine("=== GLOBAL CONTROLS ===");
        telemetry.addLine("  [G2 X] Next Step | [G2 Y] Zero Turret | [G1 RS Btn] Reset Pose (70.75, 70.75, 0)");
        telemetry.update();
    }

    @Override
    public void onStop() {
        currentStep = CalibrationStep.STEP_1_DIRECTION;
        robot.turret.setPower(0);
    }

    @Override
    public Robot createRobot() {
        return new Robot(hardwareMap, new Pose(70.75, 70.75, Math.toRadians(90)));
    }
}