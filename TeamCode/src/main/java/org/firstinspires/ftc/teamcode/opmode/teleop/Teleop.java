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

    private static final double STARTING_RPM = 2150.0;
    private static final double RPM_ADJUSTMENT = 25.0;
    private static final double MAX_RPM = 6000.0;
    private static final double MIN_RPM = 0.0;

    private static final double STARTING_ANGLE = 55.0;
    private static final double ANGLE_ADJUSTMENT = 1.0;
    private static final double MAX_ANGLE = 90.0;
    private static final double MIN_ANGLE = 55.0;
    private static final double INTAKE_SPEED_THRESHOLD = 25.0;

    private static final Pose LEFT_RELOC_POSE = PoseFactory.degrees().of(59.75, 134.25, 90);
    private static final Pose RIGHT_RELOC_POSE = PoseFactory.degrees().of(81.75, 7.25, -90);

    private enum ControlState {
        PAUSED, DECIDE, FRONT, BACK, FLOWER, TRANSFER, THROUGH
    }

    private double targetRPM = STARTING_RPM;
    private double targetAngle = STARTING_ANGLE;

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
        robot.shooter.setTargetRPM(targetRPM);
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
        double forwardVelocity = robot.drivetrain.follower.twist().vx;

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
                requestedState = ControlState.DECIDE;
            } else if (forwardVelocity >= INTAKE_SPEED_THRESHOLD) {
                requestedState = ControlState.FRONT;
            } else if (forwardVelocity <= -INTAKE_SPEED_THRESHOLD) {
                requestedState = ControlState.BACK;
            } else {
                requestedState = ControlState.DECIDE;
            }
        } else {
            requestedState = ControlState.PAUSED;
        }

        if (controlState != null || intake || flowerDown || gamepad1.right_trigger > 0.1) {
            setControlState(requestedState);
        }

        // Turret toggle
        boolean turretButton = gamepad1.a;
        if (turretButton && !previousTurretButton) {
            zeroTurret = !zeroTurret;
            Scheduler.schedule(
                    zeroTurret ? zeroTurretCommand : closestGoalCommand
            );
        }
        previousTurretButton = turretButton;

        // Turret offset
        boolean turretLeft = gamepad1.dpad_left;
        boolean turretRight = gamepad1.dpad_right;
        boolean multiplier = gamepad1.y;

        if (turretLeft && !previousTurretLeft) {
            if (multiplier) {
                robot.turret.degreesOffset += 1.0;
            } else {
                robot.turret.degreesOffset += 10.0;
            }
        }

        if (turretRight && !previousTurretRight) {
            if (multiplier) {
                robot.turret.degreesOffset -= 1.0;
            } else {
                robot.turret.degreesOffset -= 10.0;
            }
        }

        previousTurretLeft = turretLeft;
        previousTurretRight = turretRight;

        // Shooter RPM adjustment
        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;

        // Hood angle adjustment
        boolean back = gamepad1.back;
        boolean start = gamepad1.start;

        if (dpadUp && !previousDpadUp) {
            targetRPM = Math.min(targetRPM + RPM_ADJUSTMENT, MAX_RPM);
        }

        if (dpadDown && !previousDpadDown) {
            targetRPM = Math.max(targetRPM - RPM_ADJUSTMENT, MIN_RPM);
        }

        if (back && !previousBack) {
            targetAngle = Math.min(targetAngle + ANGLE_ADJUSTMENT, MAX_ANGLE);
        }

        if (start && !previousStart) {
            targetAngle = Math.max(targetAngle - ANGLE_ADJUSTMENT, MIN_ANGLE);
        }

        previousDpadUp = dpadUp;
        previousDpadDown = dpadDown;
        previousBack = back;
        previousStart = start;

        robot.shooter.setHoodAngle(targetAngle);
        robot.shooter.setTargetRPM(targetRPM);

        // Telemetry
        telemetry.addData("Forward Velocity", "%.2f in/s", forwardVelocity);
        telemetry.addData("Distance to Goal", "%.2f in",
                TurretCommands.distanceToGoal(robot.turret, robot.drivetrain.follower));
        telemetry.addData("Control State", controlState);
        telemetry.addData("Target RPM", targetRPM);
        telemetry.addData("Target Angle", targetAngle);
        telemetry.addData("Turret Mode",
                zeroTurret ? "Fixed Right" : "Tracking Goal");
        telemetry.addData("Turret Heading", robot.turret.getHeading());
        telemetry.addData("Flower", flowerDown);
        telemetry.update();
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

            case DECIDE:
                Scheduler.schedule(ControlCommands.intakeDecide(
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
        }
    }
}