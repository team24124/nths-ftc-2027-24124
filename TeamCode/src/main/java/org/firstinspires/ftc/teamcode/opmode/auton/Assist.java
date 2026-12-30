package org.firstinspires.ftc.teamcode.opmode.auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.opmode.teleop.TeleOpTrajectories;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

@Autonomous(name = "Assist")
public class Assist extends OpMode {
    Robot robot;
    private TeleOpTrajectories trajectories;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private int waitTimeMS = 12000;

    private final Pose start = poseFactory.of(62, 132, 90);
    private final Pose path1 = poseFactory.of(61.8781, 126.8665, 90);
    private final Pose point2 = poseFactory.of(46.7263, 132.0308, 90);
    private final Pose point2Control1 = poseFactory.of(43.771, 112.8246, 0);
    private final Pose point3 = poseFactory.of(5.813, 117.926, 90);

    public Path moveToShoot1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path intake1() {
        return Paths.curve(path1, point2Control1, point2).constant(point2);
    }

    public Path park() {
        return Paths.line(point2, point3).constant(point3);
    }



    private Command autoSequence() {
        return race(
                robot.flywheel.autonPeriodic(),
                robot.turret.autonPeriodic(),

                sequential(
                        robot.flywheel.runFlywheel(),
                        robot.turret.zero(false),
                        robot.intake.extendWedge(false),
                        follow(robot.drivetrain.getDrivetrain(), moveToShoot1()),
                        robot.turret.track(trajectories.theta(robot.drivetrain.getPosition(), 14, 14), 0),

                        // shoot first volley
                        waitMs(3000),
                        parallel(robot.flywheel.openGate(), robot.intake.runIntake()),
                        waitMs(500),
                        parallel(robot.flywheel.closeGate(), robot.flywheel.stopFlywheel()),

                        robot.intake.extendWedge(true),
                        follow(robot.drivetrain.getDrivetrain(), intake1()),
                        waitMs(2000),
                        robot.flywheel.runFlywheel(),

                        // shoot second volley
                        robot.turret.track(trajectories.theta(robot.drivetrain.getPosition(), 14, -14), 0),
                        robot.flywheel.openGate(),
                        waitMs(700),
                        robot.flywheel.closeGate(),

                        parallel(robot.intake.stopIntake(), robot.flywheel.closeGate(), robot.flywheel.stopFlywheel(),robot.intake.extendWedge(false), robot.turret.zero(true)),

                        follow(robot.drivetrain.getDrivetrain(), park())
                )
        );
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
        robot.drivetrain.getDrivetrain().setPose(start);
        robot.drivetrain.getDrivetrain().update();

        trajectories = TeleOpTrajectories.INSTANCE;

        Scheduler.reset();

        PoseStorage.currentPose = start;
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Alliance Selection: " + PoseStorage.currentAlliance);
        telemetry.addLine("Left Bumper - Red");
        telemetry.addLine("Right Bumper - Blue");
        telemetry.addLine();
        telemetry.addLine("Wait time: " + ((double) waitTimeMS / 1000) + " seconds");
        telemetry.addLine("Left Dpad - Decrease by .5 second");
        telemetry.addLine("Right Dpad - Increase by .5 second");
        telemetry.update();

        if (gamepad1.dpadRightWasPressed()) {
            waitTimeMS += 500;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            if (waitTimeMS != 0) {
                waitTimeMS -= 500;
            }
        }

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