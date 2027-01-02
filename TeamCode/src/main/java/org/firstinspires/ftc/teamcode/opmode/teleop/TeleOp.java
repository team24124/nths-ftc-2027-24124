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
import org.firstinspires.ftc.teamcode.hardware.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

import java.util.List;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "!")
public class TeleOp extends OpMode {
    private List<LynxModule> hubs;
    private Robot robot;
    private GamepadEx driver, operator;
    private TeleOpTrajectories trajectories;
    private boolean extend, browning = false;
    private double targetX = 14;
    private double targetY = 14;
    Timer timer = new Timer();
    double prevHeading = 0;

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

        robot.limelight.setPipeline((PoseStorage.currentAlliance == PoseStorage.Alliance.BLUE) ? Limelight.Pipeline.AT3 : Limelight.Pipeline.AT1);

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

        if (driver.wasJustPressed(GamepadKeys.Button.A)) {
            Scheduler.schedule(robot.turret.zero(!robot.turret.zero));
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

        // --------- OPERATOR INPUTS ---------

        if (operator.wasJustPressed(GamepadKeys.Button.B)) {
            Scheduler.schedule(robot.flywheel.runFlywheel());
            operator.gamepad.rumble(200);
        }

        if (operator.wasJustPressed(GamepadKeys.Button.A)) {
            Scheduler.schedule(robot.flywheel.stopFlywheel());
            operator.gamepad.rumble(200);
        }

        if (operator.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
            Scheduler.schedule(parallel(robot.flywheel.openGate()), robot.intake.runIntake());
        }
        if (operator.wasJustReleased(GamepadKeys.Button.RIGHT_BUMPER)) {
            Scheduler.schedule(parallel(robot.flywheel.closeGate()), robot.intake.stopIntake());
        }

        if (operator.wasJustPressed(GamepadKeys.Button.Y)) {
            targetY = -targetY;
            boolean isBlue = PoseStorage.currentAlliance == PoseStorage.Alliance.BLUE;
            boolean positiveY = targetY > 0;

            Limelight.Pipeline pipeline = isBlue
                    ? (positiveY ? Limelight.Pipeline.AT4 : Limelight.Pipeline.AT3)
                    : (positiveY ? Limelight.Pipeline.AT1 : Limelight.Pipeline.AT2);
            robot.limelight.setPipeline(pipeline);
            operator.gamepad.rumble(200);
        }

        // --- PERIODIC CALLS ---

        browning = robot.turret.voltageSensor.getVoltage() < 8.5;

        driver.readButtons();
        operator.readButtons();

        robot.flywheel.periodic();
        robot.drivetrain.periodic();

        if (!browning) {
            robot.drivetrain.drive(x, y, rx);
        } else {
            Scheduler.schedule(parallel(robot.flywheel.stopFlywheel()), robot.intake.stopIntake());
            robot.turret.turret.setPower(0);
        }

        Pose pose = robot.drivetrain.getPosition();
        double seconds = timer.seconds();
        double velX = robot.drivetrain.getDrivetrain().velocity().vx;
        double velY = robot.drivetrain.getDrivetrain().velocity().vy;
        double angVel = (pose.heading() - prevHeading) / seconds;
        double projectileTime = 0;

        double alteredX = targetX - projectileTime * velX;
        double alteredY = targetY - projectileTime * velY;
        double theta;
        double d = trajectories.distanceToTarget(robot.drivetrain, alteredX, alteredY);
        if (robot.limelight.isDetected()) {
            double gamma = Math.toRadians(-robot.limelight.degreeOffset() + 180);

            double sinG = Math.sin(gamma);
            double cosG = Math.cos(gamma);

            // Distance rLimelight from Limelight (-7.047, 0) to target given chassis-center distance d
            double underRoot = Math.max(0.0, d * d - (-7.047)*(-7.047) * sinG * sinG);
            double rLimelight = (7.047) * cosG + Math.sqrt(underRoot);

            // Target relative to Limelight, then shifted by -4 inches to turret (-3, 0)
            theta = Math.atan2(rLimelight * sinG, rLimelight * cosG - (7.047 - 1.299));
        } else {
            theta = trajectories.theta(pose, alteredX, alteredY);

            double xFromCenter = d * Math.cos(theta);
            double yFromCenter = d * Math.sin(theta);

            // Turret is at x = -1.299 relative to chassis center (0, 0)
            theta = Math.atan2(yFromCenter, xFromCenter + 1.299);
        }

        prevHeading = pose.heading();
        timer.reset();

        Scheduler.schedule(robot.flywheel.setVls(d));
        Scheduler.schedule(robot.turret.track(theta, angVel));

        Scheduler.execute();

        if (driver.isDown(GamepadKeys.Button.DPAD_LEFT)) {
            robot.turret.turret.setPower(0.1);
        } else if (driver.isDown(GamepadKeys.Button.DPAD_RIGHT)) {
            robot.turret.turret.setPower(-0.1);
        } else if (!browning) {
            robot.turret.periodic();
        }
        if (driver.wasJustReleased(GamepadKeys.Button.DPAD_LEFT) || driver.wasJustReleased(GamepadKeys.Button.DPAD_RIGHT)) {
            robot.turret.turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.turret.turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.turret.turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    @Override
    public void stop() {
        robot.telemetryControl.unsubscribeAll();
    }
}