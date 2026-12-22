package org.firstinspires.ftc.teamcode.opmode.auton;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.opmode.teleop.TeleOpTrajectories;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

@Autonomous(name = "solo")
public class Solo extends OpMode {
    Robot robot;
    private TeleOpTrajectories trajectories;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final double wiggleFactor = 1.0; // Controls wiggle amplitude

    private final Pose start = poseFactory.of(103.5, 131.5, 0); // inch off edge of second tile
    private final Pose point1 = poseFactory.of(103.5, 130, 0);

    private final Pose point2 = poseFactory.of(131.5, 130.4, 90);
    private final Pose point2Control1 = poseFactory.of(119.5, 124.5, 0);

    private final Pose point3 = poseFactory.of(93.5, 19, -90);
    private final Pose point3Control1 = poseFactory.of(131.5, 114.5, 0);
    private final Pose point3Segment2Start = poseFactory.of(point3.x(), point3.y(), 69.9465);
    private final Pose point3Segment2End = poseFactory.of(point3.x(), point3.y(), 270);

    private final Pose point4 = poseFactory.of(91.8, 14.7, 270);

    private final Pose point4_5Control1 = poseFactory.of((point4.x() - (20 * wiggleFactor)), point4.y(), 0);
    private final Pose point4_5Control2 = poseFactory.of((point4.x() + (50 * wiggleFactor)), point4.y(), 0);
    private final Pose point4_5Control3 = poseFactory.of((point4.x() - (50 * wiggleFactor)), point4.y(), 0);
    private final Pose point4_5Control4 = poseFactory.of((point4.x() + (20 * wiggleFactor)), point4.y(), 0);

    private final Pose point5 = poseFactory.of(127.2, 91.5, 360);
    private final Pose point5Control1 = poseFactory.of(114.5, 26.5, 0);
    private final Pose point5Control2 = poseFactory.of(108.5, 91.5, 0);
    private final Pose point5Segment1Heading = poseFactory.of(point5.x(), point5.y(), 270);
    private final Pose point5Segment2Start = poseFactory.of(point5.x(), point5.y(), 270);
    private final Pose point5Segment2End = poseFactory.of(point5.x(), point5.y(), 360);

    private final Pose point5_5Control1 = poseFactory.of(point5.x(), (point5.y() - (20 * wiggleFactor)), 0);
    private final Pose point5_5Control2 = poseFactory.of(point5.x(), (point5.y() + (50 * wiggleFactor)), 0);
    private final Pose point5_5Control3 = poseFactory.of(point5.x(), (point5.y() - (50 * wiggleFactor)), 0);
    private final Pose point5_5Control4 = poseFactory.of(point5.x(), (point5.y() + (20 * wiggleFactor)), 0);

    private final Pose point6 = poseFactory.of(101.5, 14.5, 70.6553);
    private final Pose point6Segment1Start = poseFactory.of(point6.x(), point6.y(), 0);
    private final Pose point6Segment1End = poseFactory.of(point6.x(), point6.y(), 75);

    private final Pose point7 = poseFactory.of(127.5, 17.5, 90);

    public Path moveToShoot1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path intake1() {
        return Paths.curve(point1, point2Control1, point2).heading(Interpolator.linear(point1, point2));
    }

    public Path moveToShoot2() {
        return Paths.curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(0.5, Interpolator.tangent.reverse()).until(1, Interpolator.linear(point3Segment2Start, point3Segment2End)));
    }

    public Path intake2() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path wiggle() {
        return Paths.curve(point4, point4_5Control1, point4_5Control2, point4_5Control3, point4_5Control4, point4).constant(point4);
    }

    public Path intake3() {
        return Paths.curve(point4, point5Control1, point5Control2, point5).heading(Interpolator.piecewise().until(0.3, Interpolator.constant(point5Segment1Heading)).until(1, Interpolator.linear(point5Segment2Start, point5Segment2End)));
    }

    public Path wiggle2() {
        return Paths.curve(point5, point5_5Control1, point5_5Control2, point5_5Control3, point5_5Control4, point5).constant(point5);
    }

    public Path moveToShoot3() {
        return Paths.line(point5, point6).heading(Interpolator.piecewise().until(0.2, Interpolator.linear(point6Segment1Start, point6Segment1End)).until(1, Interpolator.tangent.reverse()));
    }

    public Path park() {
        return Paths.line(point6, point7).constant(point7);
    }

    private Command autoSequence() {
        return race(
                robot.flywheel.autonPeriodic(),
                robot.turret.autonPeriodic(),

                sequential(
                        parallel(robot.flywheel.setVls(57),
                                robot.flywheel.runFlywheel(),
                                robot.turret.zero(false),
                                robot.intake.extendWedge(false),
                                robot.flywheel.openGate(),
                                robot.turret.track(trajectories.theta(point1, 84.75, 84.75), 0)),
                        follow(robot.drivetrain.getDrivetrain(), moveToShoot1()),

                        // shoot first volley
                        waitMs(1500),
                        robot.intake.runIntake(),
                        waitMs(600),
                        parallel(robot.flywheel.closeGate(), robot.flywheel.stopFlywheel()),

                        // intake corner
                        race(
                                follow(robot.drivetrain.getDrivetrain(), intake1()),
                                waitMs(2000)
                        ),
                        waitMs(1000),
                        robot.flywheel.setVls(55),
                        robot.flywheel.runFlywheel(),
                        robot.turret.track(trajectories.theta(point3, 84.75, 56.75), 0),
                        robot.intake.stopIntake(),

                        // shoot second volley
                        parallel(
                                race(
                                        follow(robot.drivetrain.getDrivetrain(), moveToShoot2()),
                                        waitMs(4500)
                                ),
                                sequential(waitMs(2750), robot.intake.extendWedge(true), robot.intake.runIntake())
                        ),
                        robot.flywheel.openGate(),
                        waitMs(1400),
                        robot.flywheel.closeGate(),
                        robot.turret.track(trajectories.theta(point4, 84.75, 56.75), 0),

                        // intake first flower & shoot third volley
                        race(
                                follow(robot.drivetrain.getDrivetrain(), intake2()),
                                waitMs(1000)
                        ),
                        parallel(
                                race(
                                        follow(robot.drivetrain.getDrivetrain(), wiggle()),
                                        waitMs(2000)
                                ),
                                robot.intake.wiggleWedge()
                        ),
                        robot.flywheel.openGate(),
                        waitMs(1400),
                        robot.flywheel.closeGate(),
                        robot.flywheel.stopFlywheel(),
                        robot.intake.stopIntake(),

                        // intake second flower
                        parallel(
                                race(
                                        follow(robot.drivetrain.getDrivetrain(), intake3()),
                                        waitMs(4000)
                                ),
                                sequential(waitMs(700), robot.intake.extendWedge(false), waitMs(1700), robot.intake.extendWedge(true), robot.intake.runIntake())
                        ),
                        robot.flywheel.runFlywheel(),
                        robot.turret.track(trajectories.theta(point6, 84.75, 56.75), 0),
                        parallel(
                                race(
                                        follow(robot.drivetrain.getDrivetrain(), wiggle2()),
                                        waitMs(2000)
                                ),
                                robot.intake.wiggleWedge()
                        ),
                        waitMs(700),

                        // shoot last volley
                        parallel(
                                follow(robot.drivetrain.getDrivetrain(), moveToShoot3()),
                                sequential(waitMs(700), robot.intake.extendWedge(false))
                        ),
                        robot.flywheel.openGate(),
                        waitMs(1400),
                        parallel(robot.intake.stopIntake(), robot.flywheel.closeGate(), robot.flywheel.stopFlywheel(), robot.turret.zero(true)),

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