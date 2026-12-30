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

    private final Pose start = poseFactory.of(56.1923, 8, 90);
    private final Pose moveToShoot1 = poseFactory.of(56, 12, 270);
    private final Pose intakeCorner = poseFactory.of(8, 8.9, 270);
    private final Pose intakeCornerControl1 = poseFactory.of(25.7983, 34.1568, 0);
    private final Pose moveToShoot2Start = poseFactory.of(8, 8.9, 270);
    private final Pose moveToShoot2 = poseFactory.of(56, 8.9, 270);
    private final Pose rotateForIntake = poseFactory.of(24, 46, -24.4529);
    private final Pose rotateForIntakeControl1 = poseFactory.of(54.9961, 31.905, 0);
    private final Pose intakeFlower = poseFactory.of(12, 46, 180);
    private final Pose rotateToShoot = poseFactory.of(24, 46, 180);
    private final Pose moveToShoot3 = poseFactory.of(56, 8.9, -87.8794);
    private final Pose moveToShoot3Control1 = poseFactory.of(55.1702, 31.3109, 0);
    private final Pose park = poseFactory.of(11.6048, 93.9137, 270);
    private final Pose parkControl1 = poseFactory.of(11.7136, 48.3948, 0);

    public Path moveToShoot1() {
        return Paths.line(start, moveToShoot1).constant(moveToShoot1);
    }

    public Path intakeCorner() {
        return Paths.curve(moveToShoot1, intakeCornerControl1, intakeCorner).constant(intakeCorner);
    }

    public Path moveToShoot2() {
        return Paths.line(moveToShoot2Start, moveToShoot2).linear(moveToShoot2Start, moveToShoot2);
    }

    public Path rotateForIntake() {
        return Paths.curve(moveToShoot2, rotateForIntakeControl1, rotateForIntake).reverseTangent();
    }

    public Path intakeFlower() {
        return Paths.line(rotateForIntake, intakeFlower).tangent();
    }

    public Path rotateToShoot() {
        return Paths.line(intakeFlower, rotateToShoot).reverseTangent();
    }

    public Path moveToShoot3() {
        return Paths.curve(rotateToShoot, moveToShoot3Control1, moveToShoot3).tangent();
    }

    public Path park() {
        return Paths.curve(moveToShoot3, parkControl1, park).constant(park);
    }

    private Command split() {
        if (robot.limelight.isTilted()) {
            return race(
                    robot.flywheel.autonPeriodic(),
                    robot.turret.autonPeriodic(),

                    sequential(
                            robot.flywheel.openGate(),
                            waitMs(6000),
                            robot.flywheel.closeGate(),

                            // move to quadrant III flower and collect
                            follow(robot.drivetrain.getDrivetrain(), rotateForIntake()),
                            follow(robot.drivetrain.getDrivetrain(), intakeFlower()),
                            waitMs(2000),

                            // shoot last volley
                            follow(robot.drivetrain.getDrivetrain(), rotateToShoot()),
                            follow(robot.drivetrain.getDrivetrain(), moveToShoot3()),
                            robot.intake.extendWedge(false),
                            robot.flywheel.openGate(),
                            waitMs(700),
                            parallel(robot.intake.stopIntake(), robot.flywheel.closeGate(), robot.flywheel.stopFlywheel()),

                            follow(robot.drivetrain.getDrivetrain(), park())
                    )
            );
        } else {
            return race(); // secondary path
        }
    }

    private Command autoSequence() {
        return race(
                robot.flywheel.autonPeriodic(),

                sequential(
                        robot.intake.extendWedge(false),
                        robot.flywheel.runFlywheel(),
                        follow(robot.drivetrain.getDrivetrain(), moveToShoot1()),

                        // move to shoot first volley
                        waitMs(3000),
                        parallel(robot.flywheel.openGate(), robot.intake.runIntake()),
                        waitMs(500),
                        parallel(robot.flywheel.closeGate(), robot.flywheel.stopFlywheel()),

                        // walk to corner and intake
                        robot.intake.extendWedge(true),
                        follow(robot.drivetrain.getDrivetrain(), intakeCorner()),
                        waitMs(2500),
                        robot.flywheel.runFlywheel(),

                        // move to shoot second volley and wait for teammate to tip
                        follow(robot.drivetrain.getDrivetrain(), moveToShoot2()),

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