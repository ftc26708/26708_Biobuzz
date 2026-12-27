package org.firstinspires.ftc.teamcode.subsys;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.util.PedroConstants;
import org.firstinspires.ftc.teamcode.vision.AprilTagConfig;
import org.firstinspires.ftc.teamcode.vision.HiveRelocalizer;
import org.firstinspires.ftc.teamcode.vision.HiveSightings;
import org.firstinspires.ftc.teamcode.vision.LimelightBridge;

/**
 * Subsystem wrapper for Pedro Pathing that automatically persists the robot's
 * position across OpModes unless the constructor is given a new position to use.
 */
public class Drivetrain {
    public final Follower follower;
    public final Limelight3A ll;
    AprilTagConfig config = new AprilTagConfig();
    HiveRelocalizer relocalizer = new HiveRelocalizer(
            new HiveRelocalizer.Mount(0.1945, -5.5373, 10.8621, 180.0, 70.0), HiveRelocalizer.Odometry.FULL);

    // This constructor restores the robot's previous pose
    public Drivetrain(HardwareMap hardwareMap) {
        GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, "PC");
        ll = hardwareMap.get(Limelight3A.class, "LL");
        odo.update();
        Pose savedPose = new Pose (
                odo.getPosX(DistanceUnit.INCH),
                odo.getPosY(DistanceUnit.INCH),
                odo.getHeading(AngleUnit.RADIANS)
        );
        follower = PedroConstants.create(hardwareMap);
        follower.setPose(savedPose);
        follower.update();
    }

    // This constructor sets a new pose
    public Drivetrain(HardwareMap hardwareMap, Pose startPose) {
        ll = hardwareMap.get(Limelight3A.class, "LL");
        follower = PedroConstants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    // Run every loop to maintain accurate tracking
    public void periodic() {
        // Getting result from the Limelight
        LLResult result = ll.getLatestResult();

        // Every loop: x and y in inches, heading in radians.
        Pose p = follower.pose();
        relocalizer.odometry(System.nanoTime(), p.x(), p.y(), p.heading());

        // Getting the correct relocalization pose
        if (result != null && result.isValid()) {
            relocalizer.see(HiveSightings.captureNanos(result),
                    HiveSightings.fromLimelight(LimelightBridge.toDetections(result, config)));
        }

        // Set the relocalization pose back to the follower
        double[] fix = relocalizer.takeFix(1.0); // null while odometry is within an inch to prevent jitter
        if (fix != null) {
            follower.setPose(new Pose(fix[0], fix[1], fix[2]));
        }

        // Finally, send the updated pose to the follower
        follower.update();
    }
}