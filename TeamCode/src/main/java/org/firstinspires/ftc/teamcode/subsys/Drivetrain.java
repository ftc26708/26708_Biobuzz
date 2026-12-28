package org.firstinspires.ftc.teamcode.subsys;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.PedroConstants;
import org.firstinspires.ftc.teamcode.vision.AprilTagConfig;
import org.firstinspires.ftc.teamcode.vision.HiveRelocalizer;
import org.firstinspires.ftc.teamcode.vision.HiveSightings;
import org.firstinspires.ftc.teamcode.vision.LimelightBridge;
import org.firstinspires.ftc.teamcode.vision.LimelightConstants;

/**
 * Subsystem wrapper for Pedro Pathing that automatically persists the robot's
 * position across OpModes unless the constructor is given a new position to use.
 * Corrects that position from the hive tags whenever the Limelight sees them.
 */
public class Drivetrain {
    // Smaller corrections are not worth the jitter they cause
    private static final double MIN_FIX_INCHES = 1.0;

    public final Follower follower;
    public final Limelight3A ll; // null when the Limelight is not in the configuration

    private final AprilTagConfig config = new AprilTagConfig();
    private HiveRelocalizer relocalizer;
    private Alliance alliance;
    private boolean facingWrongWay;

    // This constructor restores the robot's previous pose
    public Drivetrain(HardwareMap hardwareMap) {
        this(hardwareMap, savedPose(hardwareMap));
    }

    // This constructor sets a new pose
    public Drivetrain(HardwareMap hardwareMap, Pose startPose) {
        follower = PedroConstants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // The robot can still play without a camera, so a missing one must not stop the OpMode
        ll = hardwareMap.tryGet(Limelight3A.class, "LL");
        if (ll != null) {
            ll.start(); // no results arrive until this is called
        }
        setAlliance(Alliance.RED);
    }

    // Has to run before the follower is created, because that can reset the Pinpoint
    private static Pose savedPose(HardwareMap hardwareMap) {
        GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, "PC");
        odo.update();
        return new Pose(
                odo.getPosX(DistanceUnit.INCH),
                odo.getPosY(DistanceUnit.INCH),
                odo.getHeading(AngleUnit.RADIANS)
        );
    }

    /**
     * Tells the hive tags which wall we are at. The robot's own pose does not change.
     */
    public void setAlliance(Alliance alliance) {
        if (alliance == this.alliance) {
            return;
        }
        this.alliance = alliance;
        facingWrongWay = false;
        // What it has learned so far is in the other alliance's coordinates, so start over
        relocalizer = new HiveRelocalizer(LimelightConstants::mount, HiveRelocalizer.Odometry.FULL);
    }

    // Run every loop to maintain accurate tracking
    public void periodic() {
        // Update first, so the pose below belongs to the time it is stamped with
        follower.update();
        if (ll == null) {
            return;
        }

        Pose now = alliance.toField(follower.pose());
        relocalizer.odometry(System.nanoTime(), now.x(), now.y(), now.heading());

        LLResult result = ll.getLatestResult();
        if (result != null && result.isValid()) {
            relocalizer.see(HiveSightings.captureNanos(result),
                    HiveSightings.fromLimelight(LimelightBridge.toDetections(result, config)));
        }

        // Odometry never drifts half a turn. If the tags disagree by that much, the wrong alliance is
        // selected, and using the fix would send the robot to the far side of the field.
        double[] seen = relocalizer.pose();
        facingWrongWay = seen != null && Math.cos(seen[2] - now.heading()) < 0;
        if (facingWrongWay) {
            return;
        }

        double[] fix = relocalizer.takeFix(MIN_FIX_INCHES); // null while odometry is close enough
        if (fix != null) {
            follower.setPose(alliance.fromField(new Pose(fix[0], fix[1], fix[2])));
        }
    }

    /**
     * One line for telemetry about what the hive tags are doing.
     */
    public String tagStatus() {
        if (ll == null) {
            return "no Limelight named LL in the configuration";
        }
        return facingWrongWay
                ? "IGNORED, robot faces the other way. Wrong alliance or start pose?"
                : relocalizer.status();
    }

    /**
     * Stops the Limelight's background polling.
     */
    public void stop() {
        if (ll != null) {
            ll.stop();
        }
    }
}
