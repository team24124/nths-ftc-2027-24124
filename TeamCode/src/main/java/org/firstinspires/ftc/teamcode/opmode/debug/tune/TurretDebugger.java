package org.firstinspires.ftc.teamcode.opmode.debug.tune;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Turret;
import org.firstinspires.ftc.teamcode.opmode.teleop.TeleOpTrajectories;
import org.firstinspires.ftc.teamcode.util.TelemetryControl;

import java.util.List;

@Config
@TeleOp(name = "Turret", group = "tuning")
public class TurretDebugger extends OpMode {
    private GamepadEx driver;
    private List<LynxModule> hubs;
    private Turret turret;
    private Drivetrain drivetrain;
    private TelemetryControl telemetryControl;
    private TeleOpTrajectories trajectories;
    Timer timer = new Timer();
    public static double Kp = 0.0094;
    public static double Kd = 0.00019;
    public static double Kf = 0;
    private double prevHeading, prevX, prevY = 0;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        timer.reset();
        Scheduler.reset();
        driver = new GamepadEx(gamepad1);
        turret = new Turret(hardwareMap);
        telemetryControl = new TelemetryControl(telemetry);
        drivetrain = new Drivetrain(hardwareMap, new Pose(0, 0, 0)); // Start robot at the center of the field facing +X
        telemetryControl.subscribe(turret).subscribe(drivetrain);
        trajectories = TeleOpTrajectories.INSTANCE;
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        double y = driver.getLeftY();
        double x = driver.getLeftX();
        double rx = driver.getRightX();

        turret.setPID(Kp, Kd, Kf);

        if (driver.wasJustPressed(GamepadKeys.Button.A)) {
            Scheduler.schedule(turret.zero(!turret.zero));
        }

        Pose pose = drivetrain.getPosition();
        double seconds = timer.seconds();
        double velX = (pose.x() - prevX) / seconds;
        double velY = (pose.y() - prevY) / seconds;
        double angVel = (pose.heading() - prevHeading) / seconds;
        double projectileTime = 0;

        double alteredX = 14 - projectileTime * velX;
        double alteredY = 14 - projectileTime * velY;
        double theta = trajectories.theta(pose, alteredX, alteredY);

        prevX = pose.x();
        prevY = pose.y();
        prevHeading = pose.heading();
        timer.reset();

        Scheduler.schedule(turret.track(theta, angVel));

        drivetrain.drive(x, y, rx);
        telemetryControl.getTelemetry().addData("Distance", trajectories.distanceToTarget(drivetrain, 14, 14));
        telemetryControl.getTelemetry().addData("Theta", theta);
        driver.readButtons();
        drivetrain.periodic();
        Scheduler.execute();
        turret.periodic();
        telemetryControl.update();
    }
}
