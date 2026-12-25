package org.firstinspires.ftc.teamcode.opmode.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.opmode.BaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Robot;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Locale;

@Autonomous(name = "Park Auto (Right)")
public class RightParkAuto extends BaseOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(7.37, 70.75, 90);
    private final Pose parkLocation = poseFactory.of(12, 92.54, 90);
    private final Path parkPath = Paths.line(start, parkLocation).constant(parkLocation);

    @Override
    protected Robot createRobot() {
        return new Robot(hardwareMap, start);
    }

    @Override
    protected void onInit() {
        schedule(stopMechanisms());
    }

    @Override
    protected void onStart() {
        robot.turret.resetEncoder();

        Follower f = robot.drivetrain.follower;

        Scheduler.schedule(follow(f, parkPath));
    }

    @Override
    protected void onLoop() {
        Pose currentPose = robot.drivetrain.follower.pose();

        telemetry.addLine("=== RightParkAuto ===");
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
