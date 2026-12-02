package org.firstinspires.ftc.teamcode.cmd;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsys.Turret;

import java.util.function.DoubleSupplier;

/**
 * Command factory class creating reusable PedroPathing Ivy commands for {@link Turret}.
 */
public final class TurretCommands {

    private static final double TRACKING_KP = 0.015;
    private static final double TRACKING_KS = 0.09;
    private static final double STATIC_FRICTION_DEADBAND = 1.0;

    // Turret pivot offset from robot center in inches (97.40138 mm forward)
    private static final double TURRET_FORWARD_OFFSET_IN = 97.40138 / 25.4;
    private static final double TURRET_LATERAL_OFFSET_IN = 0.0;
    private static final double FIELD_SIZE = 141.5;
    private static final double DEAD_ZONE = FIELD_SIZE * (1.0 / 3.0);

    private static final Pose GOAL_1 = new Pose(58, 54.67, 0);
    private static final Pose GOAL_2 = new Pose(58, 86.83, 0);

    /*
     * Wire retractor mechanism feedforward values at 10-degree intervals:
     * Index 0  = -225 degrees
     * Index 36 = +135 degrees
     */
    private static final double[] TRACKING_KW = {
            -0.1800, -0.0600, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.1100
    };

    private TurretCommands() {
    }

    /**
     * Gets the interpolated wire feedforward at a given turret heading.
     *
     * @param heading turret heading in degrees
     * @return interpolated wire feedforward
     */
    private static double getWireFeedforward(double heading) {
        double clippedHeading = Range.clip(heading, -225, 135);

        double index = (clippedHeading + 225) / 10.0;
        int lowerIndex = (int) Math.floor(index);
        int upperIndex = Math.min(lowerIndex + 1, TRACKING_KW.length - 1);

        double fraction = index - lowerIndex;

        return TRACKING_KW[lowerIndex]
                + (TRACKING_KW[upperIndex] - TRACKING_KW[lowerIndex]) * fraction;
    }

    /**
     * Calculates turret motor power using proportional control,
     * static friction compensation, and wire feedforward.
     *
     * @param error   target heading minus current heading
     * @param heading current turret heading
     * @return motor power
     */
    private static double calculatePower(double error, double heading) {
        double power = TRACKING_KP * error;

        if (Math.abs(error) > STATIC_FRICTION_DEADBAND) {
            power += TRACKING_KS * Math.signum(error);
        }

        power += getWireFeedforward(heading);

        return Range.clip(power, -1, 1);
    }

    /**
     * Computes the turret pivot's field coordinates (in inches) from the robot's pose.
     *
     * @param pose current robot pose
     * @return Pose representing the turret pivot's field X, Y, and robot heading
     */
    private static Pose getTurretPose(Pose pose) {
        double headingRad = pose.heading();
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);

        double turretX = pose.x() + (TURRET_FORWARD_OFFSET_IN * cos) - (TURRET_LATERAL_OFFSET_IN * sin);
        double turretY = pose.y() + (TURRET_FORWARD_OFFSET_IN * sin) + (TURRET_LATERAL_OFFSET_IN * cos);

        return new Pose(turretX, turretY, headingRad);
    }

    /**
     * Rotates the turret to a static target angle in degrees.
     *
     * @param turret         turret subsystem instance
     * @param targetAngleDeg target heading in degrees
     * @return Ivy command
     */
    public static Command turnToStaticAngleClipped(Turret turret, double targetAngleDeg) {
        return infinite(() -> {
            double normalizedAngle = targetAngleDeg;
            while (normalizedAngle > 135) normalizedAngle -= 360;
            while (normalizedAngle < -225) normalizedAngle += 360;

            double heading = turret.getHeading();
            double error = normalizedAngle - heading;

            turret.setPower(calculatePower(error, heading));
        })
                .setEnd(interrupted -> turret.setPower(0))
                .requiring(turret);
    }

    /**
     * Rotates the turret to a changing target angle in degrees using a mix of feedforward and feedback.
     *
     * @param turret              turret subsystem instance
     * @param targetAngleSupplier continuously changing target heading supplier
     * @return Ivy command
     */
    public static Command turnToDynamicAngleClipped(Turret turret, DoubleSupplier targetAngleSupplier) {
        return infinite(() -> {
            double normalizedAngle = targetAngleSupplier.getAsDouble();
            while (normalizedAngle > 135) normalizedAngle -= 360;
            while (normalizedAngle < -225) normalizedAngle += 360;

            double heading = turret.getHeading();
            double error = normalizedAngle - heading;

            turret.setPower(calculatePower(error, heading));
        })
                .setEnd(interrupted -> turret.setPower(0))
                .requiring(turret);
    }

    /**
     * Continuously aims the turret at a fixed field coordinate (targetX, targetY).
     *
     * @param turret   turret subsystem instance
     * @param follower Pedro Pathing Follower instance for live robot pose
     * @param targetX  target X coordinate on the field (inches)
     * @param targetY  target Y coordinate on the field (inches)
     * @return Ivy command
     */
    public static Command turnToPoint(Turret turret, Follower follower, double targetX, double targetY) {
        return turnToDynamicAngleClipped(turret, () -> {
            Pose turretPose = getTurretPose(follower.pose());
            double dx = targetX - turretPose.x();
            double dy = targetY - turretPose.y();
            double fieldAngleRad = Math.atan2(dy, dx);

            double relativeRad = fieldAngleRad - turretPose.heading();
            return Math.toDegrees(Math.atan2(Math.sin(relativeRad), Math.cos(relativeRad)));
        });
    }

    /**
     * Continuously aims the turret at whichever of the two field goals is closer to the robot.
     *
     * @param turret   turret subsystem instance
     * @param follower Pedro Pathing Follower instance for live robot pose
     * @return Ivy command
     */
    public static Command goalAimingMacro(Turret turret, Follower follower) {
        return turnToDynamicAngleClipped(turret, () -> {
            Pose turretPose = getTurretPose(follower.pose());

            if (Math.abs(turretPose.y() - (FIELD_SIZE / 2.0)) < (DEAD_ZONE / 2.0)) {
                return turret.getHeading();
            }

            double dx1 = GOAL_1.x() - turretPose.x();
            double dy1 = GOAL_1.y() - turretPose.y();
            double distSq1 = dx1 * dx1 + dy1 * dy1;

            double dx2 = GOAL_2.x() - turretPose.x();
            double dy2 = GOAL_2.y() - turretPose.y();
            double distSq2 = dx2 * dx2 + dy2 * dy2;

            double dx = (distSq1 <= distSq2) ? dx1 : dx2;
            double dy = (distSq1 <= distSq2) ? dy1 : dy2;

            double angleToGoal = Math.atan2(dy, dx);
            double relativeAngle = angleToGoal - turretPose.heading();
            return Math.toDegrees(AngleUnit.RADIANS.normalize(relativeAngle));
        });
    }

    public static double distanceToGoal(Turret turret, Follower follower) {
        Pose turretPose = getTurretPose(follower.pose());

        double dx1 = GOAL_1.x() - turretPose.x();
        double dy1 = GOAL_1.y() - turretPose.y();
        double distSq1 = dx1 * dx1 + dy1 * dy1;

        double dx2 = GOAL_2.x() - turretPose.x();
        double dy2 = GOAL_2.y() - turretPose.y();
        double distSq2 = dx2 * dx2 + dy2 * dy2;

        double dx = (distSq1 <= distSq2) ? dx1 : dx2;
        double dy = (distSq1 <= distSq2) ? dy1 : dy2;

        return Math.sqrt(dx * dx + dy * dy);
    }
}