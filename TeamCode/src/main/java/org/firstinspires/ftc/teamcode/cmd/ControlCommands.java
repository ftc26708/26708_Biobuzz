package org.firstinspires.ftc.teamcode.cmd;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.subsys.Flower;
import org.firstinspires.ftc.teamcode.subsys.Intake;
import org.firstinspires.ftc.teamcode.subsys.Transfer;

public class ControlCommands {

    private ControlCommands() {}

    public static Command intakePrime(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.setDeploymentFront(true);
            i.setDeploymentBack(true);
            i.intake(1);
            t.transfer(0);
            t.setBlockerOpen(false);
            f.setDeployment(false);
        }).requiring(i, t, f);
    }

    public static Command intakeFront(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.setDeploymentFront(true);
            i.setDeploymentBack(false);
            i.intake(1);
            t.transfer(-0.5);
            t.setBlockerOpen(false);
            f.setDeployment(false);
        }).requiring(i, t, f);
    }

    public static Command intakeBack(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.setDeploymentFront(false);
            i.setDeploymentBack(true);
            i.intake(1);
            t.transfer(1);
            t.setBlockerOpen(false);
            f.setDeployment(false);
        }).requiring(i, t, f);
    }

    public static Command eject(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.setDeploymentFront(false);
            i.setDeploymentBack(false);
            i.intake(-1);
            t.transfer(-1);
            t.setBlockerOpen(false);
            f.setDeployment(false);
        }).requiring(i, t, f);
    }

    public static Command intakeTransitionFront(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.setDeploymentFront(true);
            i.setDeploymentBack(true);
            i.intake(1);
            t.transfer(-0.5);
            t.setBlockerOpen(false);
            f.setDeployment(false);
        }).requiring(i, t, f);
    }

    public static Command intakeTransitionBack(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.setDeploymentFront(true);
            i.setDeploymentBack(true);
            i.intake(1);
            t.transfer(1);
            t.setBlockerOpen(false);
            f.setDeployment(false);
        }).requiring(i, t, f);
    }

    public static Command intakeFlower(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.setDeploymentFront(false);
            i.setDeploymentBack(true);
            i.intake(1);
            t.transfer(1);
            t.setBlockerOpen(false);
            f.setDeployment(true);
        }).requiring(i, t, f);
    }

    public static Command transfer(Intake i, Transfer t, Flower f) {
        return sequential(
                instant(() -> {
                    t.setBlockerOpen(true);
                    t.transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    t.transfer.setTargetPosition(0);
                    t.transfer.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    t.transfer(1);
                    t.transfer.setTargetPosition(-20);
                }),
                waitMs(300),
                instant(() -> {
                    t.transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    i.setDeploymentFront(false);
                    i.setDeploymentBack(false);
                    i.intake(1);
                    t.transfer(1);
                    t.setBlockerOpen(true);
                    f.setDeployment(false);
                })
        ).requiring(i, t, f)
                .setEnd(end ->
                        t.transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER)
                );
    }

    public static Command passThrough(Intake i, Transfer t, Flower f) {
        return sequential(
                instant(() -> {
                    t.setBlockerOpen(true);
                    t.transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    t.transfer.setTargetPosition(0);
                    t.transfer.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    t.transfer(1);
                    t.transfer.setTargetPosition(-20);
                }),
                waitMs(300),
                instant(() -> {
                    t.transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    i.setDeploymentFront(true);
                    i.setDeploymentBack(true);
                    i.intake(1);
                    t.transfer(1);
                    t.setBlockerOpen(true);
                    f.setDeployment(false);
                })
        ).requiring(i, t, f)
                .setEnd(end ->
                        t.transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER)
                );
    }

    public static Command intakePause(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.setDeploymentFront(false);
            i.setDeploymentBack(false);
            i.intake(0);
            t.transfer(0);
            t.setBlockerOpen(false);
            f.setDeployment(false);
        }).requiring(i, t, f);
    }

    public static Command intakeStop(Intake i, Transfer t, Flower f) {
        return instant(() -> {
            i.frontDeployer.setPosition(0.74);
            i.backDeployer.setPosition(0.505);
            i.intake(0);
            t.transfer(0);
            t.setBlockerOpen(false);
            f.setDeployment(false);
        }).requiring(i, t, f);
    }
}