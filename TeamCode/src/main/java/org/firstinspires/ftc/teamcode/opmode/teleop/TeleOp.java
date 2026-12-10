package org.firstinspires.ftc.teamcode.opmode.teleop;

import static com.pedropathing.ivy.groups.Groups.parallel;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

import java.util.List;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "!")
public class TeleOp extends OpMode {
    private List<LynxModule> hubs;
    private Robot robot;
    private GamepadEx driver, operator;
    private TeleOpTrajectories trajectories;
    private boolean extend = false;
    private double targetX = 14;
    private double targetY = 14;
    Timer timer = new Timer();
    double prevX, prevY, prevHeading = 0;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        trajectories = TeleOpTrajectories.INSTANCE;
        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);
        robot = new Robot(hardwareMap, telemetry);

        timer.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        // --------- DRIVER INPUTS ---------

        double x = driver.getLeftX();
        double y = -driver.getLeftY();
        double rx = -driver.getRightX();

        if (driver.wasJustPressed(GamepadKeys.Button.Y)) {
            extend = !extend;
            Scheduler.schedule(robot.intake.extendWedge(extend));
        }

        if (driver.wasJustPressed(GamepadKeys.Button.B)) {
            robot.drivetrain.getDrivetrain().setPose(new Pose(64, -64, Math.PI)); // Left back corner facing away from driver
        }

        if (driver.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
            Scheduler.schedule(robot.intake.runIntake());
        }
        if (driver.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) {
            Scheduler.schedule(robot.intake.reverseIntake());
        }
        if (driver.wasJustReleased(GamepadKeys.Button.LEFT_BUMPER) || driver.wasJustReleased(GamepadKeys.Button.RIGHT_BUMPER)) {
            Scheduler.schedule(robot.intake.stopIntake());
        }

        if (driver.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
            robot.turret.turret.setPower(-0.6);
            robot.turret.turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.turret.turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.turret.turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (driver.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
            robot.turret.turret.setPower(0.6);
            robot.turret.turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.turret.turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.turret.turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }


        // --------- OPERATOR INPUTS ---------

        if (operator.wasJustPressed(GamepadKeys.Button.B)) {
            Scheduler.schedule(robot.flywheel.runFlywheel());
            operator.gamepad.rumble(200);
        }

        if (operator.wasJustPressed(GamepadKeys.Button.A)) {
            Scheduler.schedule(robot.flywheel.stopFlywheel());
            operator.gamepad.rumble(200);
        }

        if (driver.wasJustPressed(GamepadKeys.Button.X)) {
            Scheduler.schedule(robot.turret.zero(!robot.turret.zero));
        }

        if (operator.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
            Scheduler.schedule(parallel(robot.flywheel.openGate()), robot.intake.runIntake());
        }
        if (operator.wasJustReleased(GamepadKeys.Button.RIGHT_BUMPER)) {
            Scheduler.schedule(parallel(robot.flywheel.closeGate()), robot.intake.stopIntake());
        }

        if (operator.wasJustPressed(GamepadKeys.Button.Y)) {
            targetY = -targetY;
        }

        // --- PERIODIC CALLS ---

        driver.readButtons();
        operator.readButtons();

        robot.flywheel.periodic();
        robot.drivetrain.periodic();

        robot.drivetrain.drive(x, y, rx);

        Pose pose = robot.drivetrain.getPosition();
        double seconds = timer.seconds();
        double velX = (pose.x() - prevX) / seconds;
        double velY = (pose.y() - prevY) / seconds;
        double angVel = (pose.heading() - prevHeading) / seconds;
        double projectileTime = 0;

        // TODO Think of only using robot.drivetrain.getDrivetrain().velocity().vx / vy
        double alteredX = targetX - projectileTime * velX;
        double alteredY = targetY - projectileTime * velY;
        double theta = trajectories.theta(pose, alteredX, alteredY);
        double d = trajectories.distanceToTarget(robot.drivetrain, alteredX, alteredY);

        prevX = pose.x();
        prevY = pose.y();
        prevHeading = pose.heading();
        timer.reset();

        Scheduler.schedule(robot.flywheel.setVls(d));
        Scheduler.schedule(robot.turret.track(theta, angVel));

        Scheduler.execute();

        robot.turret.periodic();
    }

    @Override
    public void stop() {
        robot.telemetryControl.unsubscribeAll();
    }
}