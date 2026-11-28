package org.firstinspires.ftc.teamcode.opmode.teleop;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.hardware.subsystems.Drivetrain;

public enum TeleOpTrajectories {
    INSTANCE;

    // Aligns by strafing
    public Command vectorAlign(Drivetrain drivetrain, Pose targetPose) {
        Pose start = drivetrain.getPosition();
        return follow(drivetrain.getDrivetrain(), line(start, targetPose).linear(start, start));
    }

    // Aligns by strafing and turning
    public Command poseAlign(Drivetrain drivetrain, Pose targetPose) {
        Pose start = drivetrain.getPosition();
        return follow(drivetrain.getDrivetrain(), line(start, targetPose).linear(start, targetPose));
    }

    // Returns angle to target with robot heading being the base of the coordinate plane [0, 2pi]
    public double theta(Pose pose, double targetX, double targetY) {
        double twoPi = Math.PI * 2.0;
        double heading = pose.heading();
        double botX = pose.x();
        double botY = pose.y();

        double targetAngle = Math.atan2(targetY - botY, targetX - botX);
        double diff = (targetAngle - heading) % twoPi;

        if (diff < 0.0) {diff += twoPi;}

        return diff;
    }


    // Returns distance to target in inches
    public double distanceToTarget(Drivetrain drivetrain, double targetX, double targetY) {
        double dx = targetX - drivetrain.getPosition().x();
        double dy = targetY - drivetrain.getPosition().y();

        return Math.hypot(dx, dy);
    }
}
