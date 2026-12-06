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
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.cmd.ControlCommands;
import org.firstinspires.ftc.teamcode.cmd.TurretCommands;
import org.firstinspires.ftc.teamcode.opmode.BaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsys.Flower;
import org.firstinspires.ftc.teamcode.subsys.Intake;
import org.firstinspires.ftc.teamcode.subsys.Transfer;

import java.util.Locale;

/**
 * Autonomous OpMode for Two-Tip trajectory execution.
 * Controls intake, transfer, turret aiming, and shooter flywheel during autonomous.
 */
@Autonomous(name = "Two Tip Auto")
public class TwoTipAuto extends BaseOpMode {

    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();

    // Shoots from start position
    private static final Pose SHOOT_INITIAL = POSE_FACTORY.of(47.16667, 7.36417, 180);

    // Intakes off garden
    private static final Pose INTAKE_GARDEN = POSE_FACTORY.of(10.00000, 7.36417, 180);

    // Shoots from other side
    private static final Pose I_GARDEN_TO_S_TIP2_C1 = POSE_FACTORY.of(54, 28.53333, 0);
    private static final Pose I_GARDEN_TO_S_TIP2_C2 = POSE_FACTORY.of(16, 94.33333, 0);
    private static final Pose SHOOT_TIP2 = POSE_FACTORY.of(47.16667, 121, -90);

    // Intakes from flower (back and forth movement to clear all balls), then shoots again
    private static final Pose INTAKE_FLOWER = POSE_FACTORY.of(47.16667, 131, -90);
    private static final Pose PREPARE_INTAKE_FLOWER = POSE_FACTORY.of(47.16667, 126, -90);

    // Goes to intake off side of stationary partner while also pushing them into park zone
    private static final Pose S_TIP2_TO_PI_PARTNER_C1 = POSE_FACTORY.of(16, 94.33333, 0);
    private static final Pose S_TIP2_TO_PI_PARTNER_C2 = POSE_FACTORY.of(48, 64, 0);
    private static final Pose PREPARE_INTAKE_PARTNER = POSE_FACTORY.of(7.36417, 64, -90);
    private static final Pose INTAKE_PARTNER = POSE_FACTORY.of(7.36417, 80, 0);

    // Shoots redundancy shots to make sure of second tip
    private static final Pose I_PARTNER_TO_S_BACKUP_C1 = POSE_FACTORY.of(7.36417, 60, 0);
    private static final Pose I_PARTNER_TO_S_BACKUP_C2 = POSE_FACTORY.of(36, 60, 0);
    private static final Pose I_PARTNER_TO_S_BACKUP_C3 = POSE_FACTORY.of(36, 100, 0);
    private static final Pose SHOOT_BACKUP = POSE_FACTORY.of(36, 127, -90);

    // Parks
    private static final Pose FINAL_PARK = POSE_FACTORY.of(14, 120, -180);



    // Timing constants
    private static final double INTAKE_TIME_MS = 500.0;
    private static final double SPIN_UP_MS = 3000.0;
    private static final double SHOOT_TIME_MS = 1500.0;

    // All paths
    private final Path intakeGarden = Paths.line(SHOOT_INITIAL, INTAKE_GARDEN)
            .constant(INTAKE_GARDEN);

    private final Path gardenToShoot =
            Paths.curve(INTAKE_GARDEN, I_GARDEN_TO_S_TIP2_C1, I_GARDEN_TO_S_TIP2_C2, SHOOT_TIP2).heading(
                    Interpolator.piecewise()
                            .until(0.05, Interpolator.constant(INTAKE_GARDEN))
                            .until(0.90, Interpolator.tangent.reverse())
                            .until(1.00, Interpolator.linear(-116, SHOOT_TIP2.heading())));

    private final Path shootToFlower = Paths.line(SHOOT_TIP2, INTAKE_FLOWER)
            .constant(INTAKE_FLOWER);

    private final Path prepareIntakeFlower = Paths.line(INTAKE_FLOWER, PREPARE_INTAKE_FLOWER)
            .constant(PREPARE_INTAKE_FLOWER);

    private final Path repeatIntakeFlower = Paths.line(PREPARE_INTAKE_FLOWER, INTAKE_FLOWER)
            .constant(INTAKE_FLOWER);

    private final Path flowerToShoot = Paths.line(INTAKE_FLOWER, SHOOT_TIP2)
            .constant(SHOOT_TIP2);

    private final Path shootToPreparePartner =
            Paths.curve(SHOOT_TIP2, S_TIP2_TO_PI_PARTNER_C1, S_TIP2_TO_PI_PARTNER_C2, PREPARE_INTAKE_PARTNER)
            .heading(Interpolator.piecewise()
                    .until(0.40, Interpolator.tangent)
                    .until(1.00, Interpolator.linear(-99, PREPARE_INTAKE_PARTNER.heading())));

    private final Path intakePartner = Paths.line(PREPARE_INTAKE_PARTNER, INTAKE_PARTNER)
            .constant(INTAKE_PARTNER);

    private final Path partnerToShoot = Paths.curve(
            INTAKE_PARTNER,
            I_PARTNER_TO_S_BACKUP_C1, I_PARTNER_TO_S_BACKUP_C2, I_PARTNER_TO_S_BACKUP_C3,
            SHOOT_BACKUP).heading(Interpolator.piecewise()
            .until(0.30, Interpolator.constant(INTAKE_PARTNER))
            .until(0.50, Interpolator.linear(INTAKE_PARTNER.heading(), -123))
            .until(1.00, Interpolator.tangent));

    private final Path shootToPark = Paths.line(SHOOT_BACKUP, FINAL_PARK)
            .linear(SHOOT_BACKUP, FINAL_PARK);

    @Override
    protected Robot createRobot() {
        return new Robot(hardwareMap, SHOOT_INITIAL);
    }

    @Override
    protected void onInit() {
        schedule(stopMechanisms());
    }

    @Override
    protected void onStart() {
        robot.drivetrain.follower.setPose(SHOOT_INITIAL);

        Intake i = robot.intake;
        Transfer t = robot.transfer;
        Flower w = robot.flower;
        Follower f = robot.drivetrain.follower;

        Command twoTipSequence = sequential(
                waitMs(SPIN_UP_MS),
                ControlCommands.transfer(i, t, w),
                waitMs(SHOOT_TIME_MS),
                ControlCommands.intakeFront(i, t, w),
                follow(f, intakeGarden),
                waitMs(INTAKE_TIME_MS),
                follow(f, gardenToShoot),
                ControlCommands.transfer(i, t, w),
                waitMs(SHOOT_TIME_MS),
                ControlCommands.intakeFlower(i, t, w),
                waitMs(INTAKE_TIME_MS),
                follow(f, shootToFlower),
                repeat(sequential(follow(f, prepareIntakeFlower),
                                follow(f, repeatIntakeFlower)), 3),
                follow(f, flowerToShoot),
                ControlCommands.transfer(i, t, w),
                waitMs(SHOOT_TIME_MS),
                ControlCommands.intakeBack(i, t, w),
                follow(f, shootToPreparePartner),
                follow(f, intakePartner),
                waitMs(INTAKE_TIME_MS),
                follow(f, partnerToShoot),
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

    @Override
    protected void onStop() {
        schedule(stopMechanisms());
    }
}