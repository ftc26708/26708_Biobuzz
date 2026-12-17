
package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.cmd.ControlCommands;
import org.firstinspires.ftc.teamcode.cmd.TurretCommands;
import org.firstinspires.ftc.teamcode.opmode.BaseOpMode;

@TeleOp(name = "TeleOp")
public class Teleop extends BaseOpMode {

    private static final double RPM_ADJUSTMENT = 25.0;
    private static final double ANGLE_ADJUSTMENT = 8.1818/4.0;
    private static final double INTAKE_DEADBAND = 0.1;
    private static final long SWITCH_DELAY_NS = 1_000_000_000L;

    private static final Pose LEFT_RELOC_POSE = PoseFactory.degrees().of(56, 133.25, 90);
    private static final Pose RIGHT_RELOC_POSE = PoseFactory.degrees().of(85.5, 7.75, -90);

    private enum ControlState {
        PAUSED, PRIMING, FRONT, BACK,
        TRANSITION_FRONT, TRANSITION_BACK,
        FLOWER, TRANSFER, THROUGH, OUT
    }

    private double rpmOffset;
    private double angleOffset;

    private boolean flowerDown = false;
    private boolean zeroTurret = false;

    private boolean previousFlowerButton = false;
    private boolean previousTurretButton = false;
    private boolean previousTurretLeft = false;
    private boolean previousTurretRight = false;
    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;
    private boolean previousBack = false;
    private boolean previousStart = false;
    private boolean previousRelocalizeLeft = false;
    private boolean previousRelocalizeRight = false;

    private ControlState controlState = null;
    private long transitionStart;

    private Command closestGoalCommand;
    private Command zeroTurretCommand;

    @Override
    protected void onInit() {
        closestGoalCommand = TurretCommands
                .goalAimingMacro(robot.turret, robot.drivetrain.follower)
                .until(() -> zeroTurret);

        zeroTurretCommand = TurretCommands
                .turnToStaticAngleClipped(robot.turret, 0.0)
                .until(() -> !zeroTurret);
    }

    @Override
    protected void onStart() {
        setControlState(ControlState.PAUSED);
        Scheduler.schedule(closestGoalCommand);
    }

    @Override
    protected void onLoop() {
        // Drive
        DrivePowers drivePowers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                robot.drivetrain.follower.pose().heading()
        );

        robot.drivetrain.follower.manual(drivePowers);

        // Relocalize
        boolean relocalizeLeft = gamepad1.x;
        boolean relocalizeRight = gamepad1.b;

        if (relocalizeLeft && !previousRelocalizeLeft) {
            robot.drivetrain.follower.setPose(LEFT_RELOC_POSE);
        }
        previousRelocalizeLeft = relocalizeLeft;

        if (relocalizeRight && !previousRelocalizeRight) {
            robot.drivetrain.follower.setPose(RIGHT_RELOC_POSE);
        }
        previousRelocalizeRight = relocalizeRight;

        // Intake direction selection
        boolean intake = gamepad1.left_trigger > 0.1;
        boolean intakeClutch = gamepad1.left_bumper;

        double heading = robot.drivetrain.follower.pose().heading();

        // Convert field-centric stick input into robot-relative forward input
        double robotForwardInput =
                -gamepad1.left_stick_y * Math.cos(heading)
                        -gamepad1.left_stick_x * Math.sin(heading);

        // Flower toggle
        boolean flowerButton = gamepad1.right_bumper;
        if (flowerButton && !previousFlowerButton) {
            flowerDown = !flowerDown;
        }
        previousFlowerButton = flowerButton;

        // Control state
        ControlState requestedState;

        if (gamepad1.right_trigger > 0.1) {
            if (intake) {
                requestedState = ControlState.THROUGH;
            } else {
                requestedState = ControlState.TRANSFER;
            }
            flowerDown = false;
            previousFlowerButton = false;
        } else if (flowerDown) {
            requestedState = ControlState.FLOWER;
        } else if (intake) {
            if (intakeClutch) {
                requestedState = ControlState.PRIMING;
            } else {
                requestedState = updateIntakeDirection(robotForwardInput);
            }
        } else {
            if (intakeClutch) {
                requestedState = ControlState.OUT;
            } else {
                requestedState = ControlState.PAUSED;
            }
        }

        if (controlState != null || intake || flowerDown || gamepad1.right_trigger > 0.1) {
            setControlState(requestedState);
        }

        // Turret toggle
        boolean turretButton = gamepad1.a || gamepad2.a;
        if (turretButton && !previousTurretButton) {
            zeroTurret = !zeroTurret;
            Scheduler.schedule(
                    zeroTurret ? zeroTurretCommand : closestGoalCommand
            );
        }
        previousTurretButton = turretButton;

        // Turret offset
        boolean turretLeft = gamepad1.dpad_left || gamepad2.dpad_left;
        boolean turretRight = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean multiplier = gamepad1.y || gamepad2.y;

        if (turretLeft && !previousTurretLeft && zeroTurret) {
            if (multiplier) {
                robot.turret.degreesOffset += 15.0;
            } else {
                robot.turret.degreesOffset += 1.5;
            }
        }

        if (turretRight && !previousTurretRight && zeroTurret) {
            if (multiplier) {
                robot.turret.degreesOffset -= 15.0;
            } else {
                robot.turret.degreesOffset -= 1.5;
            }
        }

        previousTurretLeft = turretLeft;
        previousTurretRight = turretRight;

        // Shooter RPM adjustment
        boolean dpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean dpadDown = gamepad1.dpad_down || gamepad2.dpad_down;

        // Hood angle adjustment
        boolean back = gamepad1.back || gamepad2.back;
        boolean start = gamepad1.start || gamepad2.start;

        double targetRPM = robot.shooter.requiredRpmAndAngle(
                TurretCommands.distanceToGoal(robot.turret, robot.drivetrain.follower))[0];

        if (dpadUp && !previousDpadUp) {
            rpmOffset += RPM_ADJUSTMENT;
        }

        if (dpadDown && !previousDpadDown) {
            rpmOffset -= RPM_ADJUSTMENT;
        }

        double targetAngle = robot.shooter.requiredRpmAndAngle(
                TurretCommands.distanceToGoal(robot.turret, robot.drivetrain.follower))[1];

        if (back && !previousBack) {
            angleOffset -= ANGLE_ADJUSTMENT;
        }

        if (start && !previousStart) {
            angleOffset += ANGLE_ADJUSTMENT;
        }

        previousDpadUp = dpadUp;
        previousDpadDown = dpadDown;
        previousBack = back;
        previousStart = start;

        robot.shooter.setHoodAngle(targetAngle + angleOffset);
        robot.shooter.setTargetRPM(targetRPM + rpmOffset);

        // Telemetry
        telemetry.addData("Robot Forward Input", "%.2f", robotForwardInput);
        telemetry.addData("Distance to Goal", "%.2f in",
                TurretCommands.distanceToGoal(robot.turret, robot.drivetrain.follower));
        telemetry.addData("Control State", controlState);
        telemetry.addData("Target RPM", targetRPM + rpmOffset);
        telemetry.addData("Target Angle", targetAngle + angleOffset);
        telemetry.addData("Turret Mode",
                zeroTurret ? "Fixed Right" : "Tracking Goal");
        telemetry.addData("Turret Heading", robot.turret.getHeading());
        telemetry.addData("Flower", flowerDown);
        telemetry.update();
    }


    private ControlState updateIntakeDirection(double input) {
        ControlState requested = null;

        if (input > INTAKE_DEADBAND) {
            requested = ControlState.FRONT;
        } else if (input < -INTAKE_DEADBAND) {
            requested = ControlState.BACK;
        }

        boolean transitioning =
                controlState == ControlState.TRANSITION_FRONT
                        || controlState == ControlState.TRANSITION_BACK;

        // No direction established during this intake press
        if (controlState != ControlState.FRONT
                && controlState != ControlState.BACK
                && !transitioning) {
            return requested == null ? ControlState.PRIMING : requested;
        }

        // Recover the original direction if currently transitioning
        ControlState original = transitioning
                ? (controlState == ControlState.TRANSITION_FRONT
                   ? ControlState.BACK : ControlState.FRONT)
                : controlState;

        // Neutral: retain current state and let the timer continue
        if (requested == null) {
            return finishTransition();
        }

        // Driver returned to original direction: cancel transition
        if (requested == original) {
            return original;
        }

        ControlState transition = original == ControlState.FRONT
                ? ControlState.TRANSITION_BACK
                : ControlState.TRANSITION_FRONT;

        // Start timer only when entering a new transition
        if (!transitioning) {
            transitionStart = System.nanoTime();
            return transition;
        }

        return finishTransition();
    }

    private ControlState finishTransition() {
        if (controlState != ControlState.TRANSITION_FRONT
                && controlState != ControlState.TRANSITION_BACK) {
            return controlState;
        }

        if (System.nanoTime() - transitionStart < SWITCH_DELAY_NS) {
            return controlState;
        }

        return controlState == ControlState.TRANSITION_FRONT
                ? ControlState.FRONT
                : ControlState.BACK;
    }

    private void setControlState(ControlState state) {
        if (state == controlState) {
            return;
        }

        controlState = state;

        switch (state) {
            case PAUSED:
                Scheduler.schedule(ControlCommands.intakePause(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case PRIMING:
                Scheduler.schedule(ControlCommands.intakePrime(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case FRONT:
                Scheduler.schedule(ControlCommands.intakeFront(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case BACK:
                Scheduler.schedule(ControlCommands.intakeBack(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case TRANSITION_FRONT:
                Scheduler.schedule(ControlCommands.intakeTransitionFront(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case TRANSITION_BACK:
                Scheduler.schedule(ControlCommands.intakeTransitionBack(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case FLOWER:
                Scheduler.schedule(ControlCommands.intakeFlower(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case TRANSFER:
                Scheduler.schedule(ControlCommands.transfer(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case THROUGH:
                Scheduler.schedule(ControlCommands.passThrough(
                        robot.intake, robot.transfer, robot.flower));
                break;

            case OUT:
                Scheduler.schedule(ControlCommands.eject(
                        robot.intake, robot.transfer, robot.flower));
                break;
        }
    }
}