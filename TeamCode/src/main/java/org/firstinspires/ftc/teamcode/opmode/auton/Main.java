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

@Autonomous(name = "main")
public class Main extends OpMode {
    Robot robot;
    private TeleOpTrajectories trajectories;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(102, 131.5, 0); // inch off edge of second tile
    private final Pose point1 = poseFactory.of(102, 130, 0);

    private final Pose point2 = poseFactory.of(130, 130.4, 90);
    private final Pose point2Control1 = poseFactory.of(118, 124.5, 0);

    private final Pose point3 = poseFactory.of(92, 19, -90);
    private final Pose point3Control1 = poseFactory.of(130, 114.5, 0);
    private final Pose point3Segment2Start = poseFactory.of(point3.x(), point3.y(), 69.9465);
    private final Pose point3Segment2End = poseFactory.of(point3.x(), point3.y(), 270);

    private final Pose point4 = poseFactory.of(90.3, 14.7, 270);

    private final Pose point4_5 = poseFactory.of(90.3, 15.3, 270);

    private final Pose point5 = poseFactory.of(125.7, 91.5, 360);
    private final Pose point5Control1 = poseFactory.of(113, 26.5, 0);
    private final Pose point5Control2 = poseFactory.of(107, 91.5, 0);
    private final Pose point5Segment1Heading = poseFactory.of(point5.x(), point5.y(), 270);
    private final Pose point5Segment2Start = poseFactory.of(point5.x(), point5.y(), 270);
    private final Pose point5Segment2End = poseFactory.of(point5.x(), point5.y(), 0);

    private final Pose point6 = poseFactory.of(100, 14.5, 70.6553);
    private final Pose point6Segment1Start = poseFactory.of(point6.x(), point6.y(), 0);
    private final Pose point6Segment1End = poseFactory.of(point6.x(), point6.y(), 75);

    private final Pose point7 = poseFactory.of(126, 17.5, 90);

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
        return Paths.line(point4, point4_5).constant(point4_5);
    }
    public Path wiggle1() {
        return Paths.line(point4_5, point4).constant(point4);
    }
    public Path wiggle2() {
        return Paths.line(point4, point4_5).constant(point4_5);
    }
    public Path wiggle3() {
        return Paths.line(point4_5, point4).constant(point4);
    }
    public Path wiggle4() {
        return Paths.line(point4, point4_5).constant(point4_5);
    }
    public Path wiggle5() {
        return Paths.line(point4_5, point4).constant(point4);
    }

    public Path intake3() {
        return Paths.curve(point4, point5Control1, point5Control2, point5).heading(Interpolator.piecewise().until(0.3, Interpolator.constant(point5Segment1Heading)).until(1, Interpolator.linear(point5Segment2Start, point5Segment2End)));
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
                                robot.turret.track(trajectories.theta(point1, 80, 84.75), 0)),
                        follow(robot.drivetrain.getDrivetrain(), moveToShoot1()),

                        // shoot first volley
                        waitMs(2500),
                        robot.intake.runIntake(),
                        waitMs(750),
                        parallel(robot.flywheel.closeGate(), robot.flywheel.stopFlywheel()),

                        // intake corner
                        race(
                                follow(robot.drivetrain.getDrivetrain(), intake1()),
                        waitMs(2000)
                                ),
                        robot.flywheel.setVls(55),
                        robot.flywheel.runFlywheel(),
                        waitMs(1500),
                        robot.turret.track(trajectories.theta(point3, 84.75, 56.75), 0),
                        robot.intake.stopIntake(),

                        // shoot second volley
                        parallel(
                                follow(robot.drivetrain.getDrivetrain(), moveToShoot2()),
                                sequential(waitMs(2750), robot.intake.extendWedge(true), robot.intake.runIntake())
                        ),
                        robot.flywheel.openGate(),
                        waitMs(2000),
                        robot.flywheel.closeGate(),
                        robot.turret.track(trajectories.theta(point4, 84.75, 56.75), 0),
                        waitMs(200),

                        // intake first flower & shoot third volley
                        follow(robot.drivetrain.getDrivetrain(), intake2()),
                        parallel(
                                race(
                                        sequential(
                                                follow(robot.drivetrain.getDrivetrain(), wiggle()),
                                                follow(robot.drivetrain.getDrivetrain(), wiggle1()),
                                                follow(robot.drivetrain.getDrivetrain(), wiggle2()),
                                                follow(robot.drivetrain.getDrivetrain(), wiggle3()),
                                                follow(robot.drivetrain.getDrivetrain(), wiggle4()),
                                                follow(robot.drivetrain.getDrivetrain(), wiggle5())
                                        ),
                                        waitMs(2000)
                                ),

                                robot.intake.wiggleWedge()
                        ),
                        robot.flywheel.openGate(),
                        waitMs(1200),
                        robot.flywheel.closeGate(),
                        robot.flywheel.stopFlywheel(),
                        robot.intake.stopIntake(),

                        // intake second flower
                        parallel(
                                follow(robot.drivetrain.getDrivetrain(), intake3()),
                                sequential(waitMs(500), robot.intake.extendWedge(false), waitMs(2000), robot.intake.extendWedge(true), robot.intake.runIntake())
                        ),
                        robot.flywheel.runFlywheel(),
                        parallel(
                                robot.intake.wiggleWedge(),
                                waitMs(2500)
                        ),
                        robot.turret.track(trajectories.theta(point6, 84.75, 56.75), 0),

                        // shoot last volley
                        parallel(
                                follow(robot.drivetrain.getDrivetrain(), moveToShoot3()),
                                sequential(waitMs(500), robot.intake.extendWedge(false))
                        ),
                        robot.flywheel.openGate(),
                        waitMs(1600),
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
    public void start() {
        schedule(autoSequence());
    }

    @Override
    public void loop() {
        robot.drivetrain.getDrivetrain().update();
        Scheduler.execute();

        telemetry.addData("X", robot.drivetrain.getDrivetrain().pose().x());
        telemetry.addData("Y", robot.drivetrain.getDrivetrain().pose().y());
        telemetry.addData("Heading", Math.toDegrees(robot.drivetrain.getDrivetrain().pose().heading()));
        telemetry.addData("Follower Mode", robot.drivetrain.getDrivetrain().mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        PoseStorage.currentPose = new Pose(robot.drivetrain.getDrivetrain().pose().x()-70.75, robot.drivetrain.getDrivetrain().pose().y()-70.75, robot.drivetrain.getDrivetrain().pose().heading());
    }
}