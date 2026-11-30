package org.firstinspires.ftc.teamcode.opmode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.cmd.ControlCommands;
import org.firstinspires.ftc.teamcode.cmd.TurretCommands;
import org.firstinspires.ftc.teamcode.opmode.BaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.Locale;

/**
 * Autonomous OpMode for Two-Tip trajectory execution.
 * Controls intake, transfer, turret aiming, and shooter flywheel during autonomous.
 */
@Autonomous(name = "Two Tip Auto")
public class TwoTipAuto extends BaseOpMode {

    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();

    // Autonomous Field Poses
    private static final Pose START = POSE_FACTORY.of(56.2792, 8.2684, 180);

    private static final Pose MOVETOINTAKEBALLS_END = POSE_FACTORY.of(7.9911, 12.5851, 90);
    private static final Pose MOVETOINTAKEBALLS_CONTROL = POSE_FACTORY.of(31.484, 23.7518, 0);

    private static final Pose MOVETOSHOOTPOSIT_START = POSE_FACTORY.of(7.9911, 12.5851, 90);
    private static final Pose MOVETOSHOOTPOSIT_END = POSE_FACTORY.of(63.2976, 133.5006, 180);
    private static final Pose MOVETOSHOOTPOSIT_CONTROL = POSE_FACTORY.of(29.8261, 104.361, 0);

    private static final Pose MOVETOINTAKEMOREBALLS_START = POSE_FACTORY.of(63.2976, 133.5006, 180);
    private static final Pose MOVETOINTAKEMOREBALLS_END = POSE_FACTORY.of(11.4035, 107.593, 0);
    private static final Pose MOVETOINTAKEMOREBALLS_CONTROL = POSE_FACTORY.of(53.1285, 95.248, 0);

    private static final Pose MOVETOSHOOTAGAIN_START = POSE_FACTORY.of(11.4035, 107.593, 0);
    private static final Pose MOVETOSHOOTAGAIN_END = POSE_FACTORY.of(62.966, 133.0572, 180);
    private static final Pose MOVETOSHOOTAGAIN_CONTROL = POSE_FACTORY.of(55.4355, 90.0791, 0);

    private static final Pose PARKEND_START = POSE_FACTORY.of(62.966, 133.0572, 180);
    private static final Pose PARKEND_END = POSE_FACTORY.of(15.1186, 90.3326, 180);
    private static final Pose PARKEND_CONTROL = POSE_FACTORY.of(60.5118, 98.1446, 0);

    // Timing & Shooter Constants aligned with TeleOp
    private static final double SHOOT_RPM = 2150.0;
    private static final double INTAKE_TIME_MS = 2000.0;
    private static final double SPIN_UP_MS = 4000.0;
    private static final double SHOOT_TIME_MS = 2500.0;

    // Generated Paths
    private Path movetointakeballsPath;
    private Path moveToShootPositPath;
    private Path moveToIntakeMoreBallsPath;
    private Path moveToShootAgainPath;
    private Path parkEndPath;

    @Override
    protected Robot createRobot() {
        return new Robot(hardwareMap, START);
    }

    @Override
    protected void onInit() {
        movetointakeballsPath = movetointakeballs();
        moveToShootPositPath = moveToShootPosit();
        moveToIntakeMoreBallsPath = moveToIntakeMoreBalls();
        moveToShootAgainPath = moveToShootAgain();
        parkEndPath = parkEnd();

        schedule(stopMechanisms());
    }

    @Override
    protected void onStart() {
        robot.drivetrain.follower.setPose(START);

        Command twoTipSequence = sequential(
                // 1. Move to intake position & run front intake for 2000 ms
                parallel(
                        follow(robot.drivetrain.follower, movetointakeballsPath),
                        sequential(
                                ControlCommands.intakeFront(robot.intake, robot.transfer, robot.flower),
                                waitMs(INTAKE_TIME_MS)
                        )
                ),

                // 2. Move to shoot position, spin up flywheel, then execute transfer & shoot
                parallel(
                        follow(robot.drivetrain.follower, moveToShootPositPath),
                        instant(() -> robot.shooter.setTargetRPM(SHOOT_RPM))
                ),
                waitMs(SPIN_UP_MS),
                ControlCommands.transfer(robot.intake, robot.transfer, robot.flower, robot.shooter),
                waitMs(SHOOT_TIME_MS),
                ControlCommands.intakePause(robot.intake, robot.transfer, robot.flower),

                // 3. Move to intake more balls & run front intake for 2000 ms
                parallel(
                        follow(robot.drivetrain.follower, moveToIntakeMoreBallsPath),
                        sequential(
                                ControlCommands.intakeFront(robot.intake, robot.transfer, robot.flower),
                                waitMs(INTAKE_TIME_MS)
                        )
                ),

                // 4. Move to shoot position again, spin up flywheel, then execute transfer & shoot
                parallel(
                        follow(robot.drivetrain.follower, moveToShootAgainPath),
                        instant(() -> robot.shooter.setTargetRPM(SHOOT_RPM))
                ),
                waitMs(SPIN_UP_MS),
                ControlCommands.transfer(robot.intake, robot.transfer, robot.flower, robot.shooter),
                waitMs(SHOOT_TIME_MS),

                // 5. Retract both intakes (front & back), stop mechanisms & follow park path
                stopMechanisms(),
                follow(robot.drivetrain.follower, parkEndPath)
        );

        // Schedule autonomous sequence while continuously tracking closest goal with turret
        schedule(deadline(twoTipSequence, TurretCommands.turnToClosestGoal(robot.turret, robot.drivetrain.follower)));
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

    public Path movetointakeballs() {
        return Paths.curve(START, MOVETOINTAKEBALLS_CONTROL, MOVETOINTAKEBALLS_END)
                    .linear(START, MOVETOINTAKEBALLS_END);
    }

    public Path moveToShootPosit() {
        return Paths.curve(MOVETOSHOOTPOSIT_START, MOVETOSHOOTPOSIT_CONTROL, MOVETOSHOOTPOSIT_END)
                    .linear(MOVETOSHOOTPOSIT_START, MOVETOSHOOTPOSIT_END);
    }

    public Path moveToIntakeMoreBalls() {
        return Paths.curve(MOVETOINTAKEMOREBALLS_START, MOVETOINTAKEMOREBALLS_CONTROL, MOVETOINTAKEMOREBALLS_END)
                    .linear(MOVETOINTAKEMOREBALLS_START, MOVETOINTAKEMOREBALLS_END);
    }

    public Path moveToShootAgain() {
        return Paths.curve(MOVETOSHOOTAGAIN_START, MOVETOSHOOTAGAIN_CONTROL, MOVETOSHOOTAGAIN_END)
                    .linear(MOVETOSHOOTAGAIN_START, MOVETOSHOOTAGAIN_END);
    }

    public Path parkEnd() {
        return Paths.curve(PARKEND_START, PARKEND_CONTROL, PARKEND_END)
                    .linear(PARKEND_START, PARKEND_END);
    }
}
