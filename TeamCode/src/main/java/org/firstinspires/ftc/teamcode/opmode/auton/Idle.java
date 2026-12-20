package org.firstinspires.ftc.teamcode.opmode.auton;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

@Autonomous(name = "idle")
public class Idle extends OpMode {
    Robot robot;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(133.5, 8, 180); // Corner facing away
    private final Pose point1 = poseFactory.of(130, 24, 180);

    public Path park() {
        return Paths.line(start, point1).constant(point1);
    }

    private Command autoSequence() {
        return race(
                robot.turret.autonPeriodic(),

                sequential(
                        follow(robot.drivetrain.getDrivetrain(), park())
                )
        );
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
        robot.drivetrain.getDrivetrain().setPose(start);
        robot.drivetrain.getDrivetrain().update();

        Scheduler.reset();

        PoseStorage.currentPose = start;
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Alliance Selection: " + PoseStorage.currentAlliance);
        telemetry.addLine("Left Bumper - Red");
        telemetry.addLine("Right Bumper - Blue");
        telemetry.update();

        if (gamepad1.leftBumperWasPressed()) {
            PoseStorage.currentAlliance = PoseStorage.Alliance.RED;
        }

        if (gamepad1.rightBumperWasPressed()) {
            PoseStorage.currentAlliance = PoseStorage.Alliance.BLUE;
        }
    }

    @Override
    public void start() {
        schedule(autoSequence());
    }

    @Override
    public void loop() {
        robot.drivetrain.getDrivetrain().update();
        Scheduler.execute();

        telemetry.addData("X", (int) robot.drivetrain.getDrivetrain().pose().x());
        telemetry.addData("Y", (int) robot.drivetrain.getDrivetrain().pose().y());
        telemetry.addData("Heading", (int) Math.toDegrees(robot.drivetrain.getDrivetrain().pose().heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        PoseStorage.currentPose = new Pose(robot.drivetrain.getDrivetrain().pose().x()-70.75, robot.drivetrain.getDrivetrain().pose().y()-70.75, robot.drivetrain.getDrivetrain().pose().heading());
    }
}