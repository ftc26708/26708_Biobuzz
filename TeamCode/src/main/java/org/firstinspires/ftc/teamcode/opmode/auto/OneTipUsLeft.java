package org.firstinspires.ftc.teamcode.opmode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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
import org.firstinspires.ftc.teamcode.opmode.BaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.Locale;

@Autonomous(name = "One Tip Us Left")
public class OneTipUsLeft extends BaseOpMode {

    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();
    private static final double SHOOT_RPM = 2160.0;
    private static final double SPIN_UP_MS = 4000.0;
    private static final double SHOOT_TIME_MS = 2500.0;

    private static final Pose START = POSE_FACTORY.of(60, 7.2, 90);
    private static final Pose PATH1_POSE = POSE_FACTORY.of(8.3939, 7.549, 179.6125);
    private static final double INTAKE_TIME_MS = 1500.0;
    private static final Pose POINT2 = POSE_FACTORY.of(10.742, 95.7672, 180);
    private static final Pose POINT2_CONTROL1 = POSE_FACTORY.of(23.6011, 62.3851, 0);

    private Path path1;
    private Path parkPath;

    @Override
    protected Robot createRobot() {
        return new Robot(hardwareMap, START);
    }

    @Override
    protected void onInit() {
        path1 = Paths.line(START, PATH1_POSE).tangent();
        parkPath = Paths.curve(PATH1_POSE, POINT2_CONTROL1, POINT2).constant(POINT2);
        schedule(stopMechanisms());
    }

    @Override
    protected void onStart() {
        Follower f = robot.drivetrain.follower;

        f.setPose(START);
        robot.turret.resetEncoder();

        Command shootThenPark = sequential(
                // 1. Spin up shooter flywheel
                instant(() -> robot.shooter.setTargetRPM(SHOOT_RPM)),

                // 2. Wait for flywheel to reach speed
                waitMs(SPIN_UP_MS),

                // 3. Run transfer & intake to shoot elements
                ControlCommands.transfer(robot.intake, robot.transfer, robot.flower),

                // 4. Hold transfer/intake to shoot for specified duration
                waitMs(SHOOT_TIME_MS),

                waitMs(INTAKE_TIME_MS),

                // 5. Stop intake, transfer, and shooter mechanisms
                stopMechanisms(),

                // 6. Follow paths
                follow(f, path1),
                follow(f, parkPath)
        );

        schedule(shootThenPark);
    }

    @Override
    protected void onLoop() {
        Pose currentPose = robot.drivetrain.follower.pose();

        telemetry.addLine("=== OneTipUsLeft ===");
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
