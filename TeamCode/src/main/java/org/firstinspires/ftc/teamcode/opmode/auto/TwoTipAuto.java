package org.firstinspires.ftc.teamcode.opmode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.cmd.ControlCommands;
import org.firstinspires.ftc.teamcode.cmd.TurretCommands;
import org.firstinspires.ftc.teamcode.opmode.BaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsys.Flower;
import org.firstinspires.ftc.teamcode.subsys.Intake;
import org.firstinspires.ftc.teamcode.subsys.Transfer;
import org.firstinspires.ftc.teamcode.util.PedroConstants;

import java.util.Locale;

/**
 * Autonomous OpMode for Two-Tip trajectory execution.
 * Controls intake, transfer, turret aiming, and shooter flywheel during autonomous.
 */
@Autonomous(name = "Two Tip Auto")
public class TwoTipAuto extends BaseOpMode {

    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();

    // Shoots after moving from start position
    private static final Pose START = POSE_FACTORY.of(47.16667, 7.36417, 180);
    private static final Pose SHOOT_INITIAL = POSE_FACTORY.of(58, 14, 180);

    // Intakes off garden
    private static final Pose PREPARE_INTAKE_GARDEN = POSE_FACTORY.of(7.36417, 20, -90);
    private static final Pose INTAKE_GARDEN = POSE_FACTORY.of(7.36417, 12.5, -90);

    // Shoots from other side
    private static final Pose I_GARDEN_TO_S_TIP2_C1 = POSE_FACTORY.of(48, 28.53333, 0);
    private static final Pose I_GARDEN_TO_S_TIP2_C2 = POSE_FACTORY.of(23, 94.33333, 0);
    private static final Pose SHOOT_TIP2 = POSE_FACTORY.of(40, 125.5, -90);

    // Intakes from flower (back and forth movement to clear all balls), then shoots again
    private static final Pose INTAKE_FLOWER = POSE_FACTORY.of(47.16667, 131, -90);
    private static final Pose PREPARE_INTAKE_FLOWER = POSE_FACTORY.of(47.16667, 125.5, -90);

    // Parks
    private static final Pose FINAL_PARK = POSE_FACTORY.of(14, 122, -90);


    // Timing constants
    private static final double INTAKE_TIME_MS = 800.0;
    private static final double SPIN_UP_MS = 1800.0;
    private static final double SHOOT_TIME_MS = 1500.0;

    // All paths
    private final Path startToShoot = Paths.line(START, SHOOT_INITIAL)
            .constant(SHOOT_INITIAL);
    private final Path shootToGarden = Paths.line(SHOOT_INITIAL, PREPARE_INTAKE_GARDEN)
            .linear(SHOOT_INITIAL, PREPARE_INTAKE_GARDEN);

    private final Path prepareIntakeGarden = Paths.line(INTAKE_GARDEN, PREPARE_INTAKE_GARDEN)
            .constant(PREPARE_INTAKE_GARDEN)
            .with(PedroConstants.foresightConfig.maxPathSpeed.at(0.5));

    private final Path repeatIntakeGarden = Paths.line(PREPARE_INTAKE_GARDEN, INTAKE_GARDEN)
            .constant(INTAKE_GARDEN)
            .with(PedroConstants.foresightConfig.maxPathSpeed.at(0.5));

    private final Path gardenToShoot =
            Paths.curve(INTAKE_GARDEN, I_GARDEN_TO_S_TIP2_C1, I_GARDEN_TO_S_TIP2_C2, SHOOT_TIP2)
                    .constant(SHOOT_TIP2);

    private final Path shootToFlower = Paths.line(SHOOT_TIP2, PREPARE_INTAKE_FLOWER)
            .constant(INTAKE_FLOWER);

    private final Path prepareIntakeFlower = Paths.line(INTAKE_FLOWER, PREPARE_INTAKE_FLOWER)
            .constant(PREPARE_INTAKE_FLOWER);

    private final Path repeatIntakeFlower = Paths.line(PREPARE_INTAKE_FLOWER, INTAKE_FLOWER)
            .constant(INTAKE_FLOWER);

    private final Path flowerToShoot = Paths.line(PREPARE_INTAKE_FLOWER, SHOOT_TIP2)
            .constant(SHOOT_TIP2);

    private final Path shootToPark = Paths.line(SHOOT_TIP2, FINAL_PARK)
            .constant(FINAL_PARK);

    @Override
    protected Robot createRobot() {
        return new Robot(hardwareMap, START);
    }

    @Override
    protected void onInit() {
        schedule(stopMechanisms());
    }

    @Override
    protected void onStart() {
        robot.drivetrain.follower.setPose(START);

        Intake i = robot.intake;
        Transfer t = robot.transfer;
        Flower w = robot.flower;
        Follower f = robot.drivetrain.follower;

        robot.turret.resetEncoder();

        Command twoTipSequence = sequential(
                follow(f, startToShoot),
                waitMs(SPIN_UP_MS),
                ControlCommands.transfer(i, t, w),
                waitMs(SHOOT_TIME_MS),
                ControlCommands.intakeFront(i, t, w),
                follow(f, shootToGarden),
                follow(f, repeatIntakeGarden).until(
                        () -> f.velocity().linSpeed() < 1.0 && f.pose().y() < 14.0),
                waitMs(INTAKE_TIME_MS),
                follow(f, prepareIntakeGarden),
                follow(f, repeatIntakeGarden).until(
                        () -> f.velocity().linSpeed() < 1.0 && f.pose().y() < 14.0),
                parallel(
                        sequential(
                                ControlCommands.intakeTransitionBack(i, t, w),
                                waitMs(INTAKE_TIME_MS),
                                ControlCommands.intakePause(i, t, w)
                        ),
                        follow(f, gardenToShoot)
                ),
                waitMs(INTAKE_TIME_MS),
                ControlCommands.transfer(i, t, w),
                waitMs(SHOOT_TIME_MS),
                ControlCommands.intakeFlower(i, t, w),
                waitMs(INTAKE_TIME_MS),
                follow(f, shootToFlower),
                repeat(sequential(follow(f, repeatIntakeFlower)
                        .until(() -> f.velocity().linSpeed() < 1.0 && f.pose().y() > 129.5),
                                follow(f, prepareIntakeFlower)), 4),
                follow(f, flowerToShoot),
                ControlCommands.transfer(i, t, w),
                waitMs(SHOOT_TIME_MS),
                ControlCommands.intakePause(i, t, w),
                follow(f, shootToPark)
        );

        // Schedule autonomous sequence while continuously tracking closest goal with turret
        schedule(deadline(twoTipSequence, parallel(
                TurretCommands.goalAimingMacro(robot.turret, robot.drivetrain.follower),
                infinite(() -> {
                    double distanceToGoal = TurretCommands.distanceToGoal(robot.turret, robot.drivetrain.follower);
                    robot.shooter.setTargetRPM(robot.shooter.requiredRpmAndAngle(distanceToGoal)[0]);
                    robot.shooter.setHoodAngle(robot.shooter.requiredRpmAndAngle(distanceToGoal)[1]);
                }))));
    }

    @Override
    protected void onLoop() {
        Pose currentPose = robot.drivetrain.follower.pose();

        telemetry.addLine("=== TWO TIP AUTO ===");
        telemetry.addData("Pose", String.format(
                Locale.US,
                "X: %.2f | Y: %.2f | H: %.1f deg",
                currentPose.x(),
                currentPose.y(),
                Math.toDegrees(currentPose.heading())
        ));
        telemetry.addData("Shooter RPM", String.format(Locale.US, "%.0f / %.0f", robot.shooter.getCurrentRPM(), robot.shooter.getTargetRPM()));
        telemetry.addData("Turret Heading", "%.1f deg", robot.turret.getHeading());
        telemetry.addData("Follower Mode", robot.drivetrain.follower.mode());
        telemetry.update();
    }
}