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
import com.pedropathing.paths.interpolator.Interpolator;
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

    private final Pose start = poseFactory.of(62, 131.5, 90); // about an inch left of center.
    private final Pose point1 = poseFactory.of(62, 130, 90);

    // point 2
    private final Pose point2 = poseFactory.of(46, 127, 90);
    private final Pose point2Control1 = poseFactory.of(56, 118, 0);
    private final Pose point2_3 = poseFactory.of(46, 127, 90);
    private final Pose point2_3Control1 = poseFactory.of(42, 127, 0);
    private final Pose point2_3Control2 = poseFactory.of(50, 127, 0);
    private final Pose point2_3Control3 = poseFactory.of(40, 127, 0);
    private final Pose point2_3Control4 = poseFactory.of(52, 127, 0);
    
    // point 3
    private final Pose point3 = poseFactory.of(12, 120, 0);
    private final Pose point3Segment1Heading = poseFactory.of(12, 120, 90);
    private final Pose point3Segment2Start = poseFactory.of(12, 120, 90);
    private final Pose point3Segment2End = poseFactory.of(12, 120, 0);

    public Path moveToShoot1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path intake1() {
        return Paths.curve(point1, point2Control1, point2).constant(point2);
    }

    public Path wiggle() {
        return Paths.curve(point2, point2_3Control1, point2_3Control2, point2_3Control3, point2_3Control4, new Pose(point2.x()+0.1, point2.y()+0.1, 270)).constant(point2_3);
    }

    public Path park() {
        return Paths.line(point2_3, point3).heading(Interpolator.piecewise().until(0.3, Interpolator.constant(point3Segment1Heading)).until(1, Interpolator.linear(point3Segment2Start, point3Segment2End)));
    }



    private Command autoSequence() {
        return race(
                robot.flywheel.autonPeriodic(),
                robot.turret.autonPeriodic(),

                sequential(
                        parallel(
                                robot.flywheel.setVls(57),
                                robot.flywheel.runFlywheel(),
                                robot.flywheel.openGate(),
                                robot.intake.extendWedge(false),
                                robot.turret.zero(false),
                                robot.turret.track(trajectories.theta(point1, 56.75, 84.75), 0)),
                        follow(robot.drivetrain.getDrivetrain(), moveToShoot1()),

                        // wait for teammate to tip first
                        waitMs(waitTimeMS),

                        // shoot first volley
                        robot.intake.runIntake(),
                        waitMs(600),
                        robot.flywheel.closeGate(),

                        // walk to quadrant II flower and intake
                        race(
                                follow(robot.drivetrain.getDrivetrain(), intake1()),
                                waitMs(1000)
                        ),
                        parallel(
                                race(
                                        follow(robot.drivetrain.getDrivetrain(), wiggle()),
                                        waitMs(2000)
                                ),
                                robot.intake.wiggleWedge()
                        ),
                        waitMs(1000),

                        // shoot second volley
                        robot.flywheel.openGate(),
                        waitMs(1500),
                        robot.flywheel.closeGate(),
                        robot.intake.stopIntake(),

                        parallel(robot.intake.stopIntake(),
                                robot.flywheel.closeGate(),
                                robot.flywheel.stopFlywheel(),
                                robot.intake.extendWedge(false),
                                robot.turret.zero(true)),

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