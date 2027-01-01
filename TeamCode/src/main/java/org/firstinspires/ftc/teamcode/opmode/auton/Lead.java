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

@Autonomous(name = "Lead")
public class Lead extends OpMode {
    Robot robot;
    private TeleOpTrajectories trajectories;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private int waitTimeMS = 7000;

    /* poses for main path (limeLight.isTilted) */
    private final Pose start = poseFactory.of(56.19, 8, 90);
    private final Pose point1 = poseFactory.of(56, 12, 270);
    
    // point 2
    private final Pose point2 = poseFactory.of(14, 46, -180);
    private final Pose point2Control1 = poseFactory.of(55, 31, 0);
    private final Pose point2Segment1Heading = poseFactory.of(point2.x(), point2.y(), 270);
    private final Pose point2Segment2Start = poseFactory.of(point2.x(), point2.y(), -90);
    private final Pose point2Segment2End = poseFactory.of(point2.x(), point2.y(), 180);
    
    private final Pose point2_3Control1 = poseFactory.of(point2.x(), point2.y()-4, 0);
    private final Pose point2_3Control2 = poseFactory.of(point2.x(), point2.y()+4, 0);
    private final Pose point2_3Control3 = poseFactory.of(point2.x(), point2.y()-6, 0);
    private final Pose point2_3Control4 = poseFactory.of(point2.x(), point2.y()+6, 0);
    
    // point 3
    private final Pose point3 = poseFactory.of(56, 8.9, 270);
    private final Pose point3Control1 = poseFactory.of(55, 31, 0);
    private final Pose point3Segment1Heading = poseFactory.of(point3.x(), point3.y(), 180);
    private final Pose point3Segment2Start = poseFactory.of(point3.x(), point3.y(), 180);
    private final Pose point3Segment2End = poseFactory.of(point3.x(), point3.y(), 270);
    
    // point 4
    private final Pose point4 = poseFactory.of(10, 10, 270);
    private final Pose point4Control1 = poseFactory.of(27, 34, 0);
    
    // point 5
    private final Pose point5 = poseFactory.of(12, 94, 0);
    private final Pose point5Control1 = poseFactory.of(27.5954, 49.1411, 0);
    private final Pose point5Segment1Heading = poseFactory.of(point5.x(), point5.y(), 270);
    private final Pose point5Segment2Start = poseFactory.of(point5.x(), point5.y(), -90);
    private final Pose point5Segment2End = poseFactory.of(point5.x(), point5.y(), 0);

    /* poses for secondary paths */
    // point 6
    private final Pose point6 = poseFactory.of(60, 130, -90);
    private final Pose point6Control1 = poseFactory.of(60, 65, 0);
    //point 7
    private final Pose point7 = poseFactory.of(13, 94, 0);
    private final Pose point7Control1 = poseFactory.of(52, 100, 0);
    private final Pose point7Segment1Heading = poseFactory.of(point7.x(), point7.y(), 270);
    private final Pose point7Segment2Start = poseFactory.of(point7.x(), point7.y(), -90);
    private final Pose point7Segment2End = poseFactory.of(point7.x(), point7.y(), 0);

    public Path moveToShoot1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path intakeFlower() {
        return Paths.curve(point1, point2Control1, point2).heading(Interpolator.piecewise().until(0.3, Interpolator.constant(point2Segment1Heading)).until(1, Interpolator.linear(point2Segment2Start, point2Segment2End)));
    }

    public Path wiggle() {
        return Paths.curve(point2, point2_3Control1, point2_3Control2, point2_3Control3, point2_3Control4, new Pose(point2.x()+0.1, point2.y()+0.1, 180)).constant(point2);
    }

    public Path moveToShoot2() {
        return Paths.curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(0.3, Interpolator.constant(point3Segment1Heading)).until(1, Interpolator.linear(point3Segment2Start, point3Segment2End)));
    }

    public Path intakeCornerShoot() {
        return Paths.curve(point3, point4Control1, point4).constant(point4);
    }

    public Path park() {
        return Paths.curve(point4, point5Control1, point5).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(point5Segment1Heading)).until(1, Interpolator.linear(point5Segment2Start, point5Segment2End)));
    }

    // secondary paths
    public Path crossToShoot() {
        return Paths.curve(point3, point6Control1, point6).reverseTangent();
    }

    public Path endFromSplit() {
        return Paths.curve(point6, point7Control1, point7).heading(Interpolator.piecewise().until(0.3, Interpolator.constant(point7Segment1Heading)).until(1, Interpolator.linear(point7Segment2Start, point7Segment2End)));
    }

    private Command split() {
        if (robot.limelight.isTilted()) {
            // shoot if hive is tilted towards us, then collect pollen,
            // and shoot again, then point5
            return race(
                    robot.flywheel.autonPeriodic(),
                    robot.turret.autonPeriodic(),

                    sequential(
                            // shoot second volley
                            robot.flywheel.openGate(),
                            waitMs(1600),
                            robot.flywheel.closeGate(),
                            robot.flywheel.stopFlywheel(),
                            robot.intake.stopIntake(),

                            // move to quadrant III corner to collect, and try to shoot while at the
                            // corner
                            race(
                                    follow(robot.drivetrain.getDrivetrain(), intakeCornerShoot()),
                                    waitMs(2000)
                            ),
                            waitMs(1000),
                            robot.flywheel.setVls(60),
                            // ^ this'll save time by trying to shoot from the corner, but I don't
                            // know the real Vl needed to reach the hive from this distance, so a
                            // test is needed for accuracy.
                            robot.flywheel.runFlywheel(),
                            robot.intake.stopIntake(),
                            waitMs(500),

                            // shoot last volley, then point5
                            robot.flywheel.openGate(),
                            waitMs(1500),
                            parallel(robot.intake.stopIntake(),
                                    robot.flywheel.closeGate(),
                                    robot.flywheel.stopFlywheel(),
                                    robot.turret.zero(true)),
                            follow(robot.drivetrain.getDrivetrain(), park())
                    )
            );
        } else {
            return race(
                    // go to the other side to shoot if hive is tilted away from us, then point5
                    robot.flywheel.autonPeriodic(),
                    robot.turret.autonPeriodic(),

                    sequential(
                            // cross to other side
                            robot.turret.track(trajectories.theta(point4, 56.75, 84.75), 0),
                            follow(robot.drivetrain.getDrivetrain(), crossToShoot()),

                            // shoot and point5.
                            robot.intake.extendWedge(false),
                            robot.flywheel.openGate(),
                            waitMs(3000), // time to shoot
                            parallel(robot.intake.stopIntake(),
                                    robot.flywheel.closeGate(),
                                    robot.flywheel.stopFlywheel(),
                                    robot.turret.zero(true)),
                            follow(robot.drivetrain.getDrivetrain(), endFromSplit())
                    )
            );
        }
    }

    private Command autoSequence() {
        return race(
                robot.flywheel.autonPeriodic(),
                robot.turret.autonPeriodic(),

                sequential(
                        parallel(robot.flywheel.setVls(57),
                                robot.flywheel.runFlywheel(),
                                robot.flywheel.openGate(),
                                robot.intake.extendWedge(false),
                                robot.turret.zero(false),
                                robot.turret.track(trajectories.theta(point1, 56.75, 56.75), 0)),

                        // move to shoot first volley
                        follow(robot.drivetrain.getDrivetrain(), moveToShoot1()),
                        waitMs(1500),
                        robot.intake.runIntake(),
                        waitMs(600),
                        parallel(robot.flywheel.closeGate(), robot.flywheel.stopFlywheel()),

                        // walk to quadrant III flower and intake
                        // then, get into position and wait for teammate to tip
                        robot.intake.extendWedge(true),
                        race(
                                follow(robot.drivetrain.getDrivetrain(), intakeFlower()),
                                waitMs(1000)
                        ),
                        parallel(
                                race(
                                        follow(robot.drivetrain.getDrivetrain(), wiggle()),
                                        waitMs(3000)
                                ),
                                robot.intake.wiggleWedge()
                        ),

                        // move to shoot second volley after teammate has tipped
                        follow(robot.drivetrain.getDrivetrain(), moveToShoot2()),
                        waitMs(waitTimeMS),
                        robot.intake.extendWedge(false),
                        split()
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