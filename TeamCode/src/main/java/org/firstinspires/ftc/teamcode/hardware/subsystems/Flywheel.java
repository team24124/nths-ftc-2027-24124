package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.interfaces.SubsystemBase;
import org.firstinspires.ftc.teamcode.interfaces.TelemetryObservable;
import org.firstinspires.ftc.teamcode.util.Utilities;
import org.firstinspires.ftc.teamcode.util.controllers.PIDF;
import org.firstinspires.ftc.teamcode.util.plotting.InterpLUT;

public class Flywheel implements SubsystemBase, TelemetryObservable {
    public final DcMotorEx wheel;
    public final Servo gate;
    public boolean powered = false;
    public boolean primed = false;
    public PIDF pv = new PIDF();
    double[] dists = {55, 80}; // Inches
    double[] vels = {1050, 1260}; // Ticks/second max 2800
    public final VoltageSensor voltageSensor;
    public InterpLUT lut = new InterpLUT(dists, vels);
    private double distance = 1;
    public double targetVel = lut.get(distance);

    public Flywheel(HardwareMap hw) {
        wheel = hw.get(DcMotorEx.class, "wheel");
        wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        wheel.setDirection(DcMotorSimple.Direction.REVERSE);

        gate = hw.get(Servo.class, "gate");
        gate.setPosition(0.43);

        voltageSensor = hw.get(VoltageSensor.class, "Control Hub");

        pv.setPV(0.008, -0.00045);

        lut.setExtrapolation(InterpLUT.Extrapolation.CLAMP);
    }

    /**
     * Distance(Inches) = Distance to goal
     * Velocity(ticks/s) = tps of 5203 YellowJacket 6k rpm motor (1:1 GR, 1 x 28 tpr)
     */
    @Override
    public void periodic(){
        targetVel = lut.get(distance);
        if (powered) {
            power(targetVel);
            primed = Utilities.isBetween(wheel.getVelocity(), targetVel -100, targetVel + 50);
        } else {
            wheel.setPower(0);
            primed = false;
        }
    }

    public Command autonPeriodic() {
        return Command.build()
                .setExecute(this::periodic);
    }

    public Command runFlywheel() {
        return instant(() -> powered = true);
    }

    public Command stopFlywheel() {
        return instant(() -> {powered = false; primed = false;});
    }

    public Command setVls(double d) {
        return instant(() -> distance = d);
    }

    public void power(double vel) {
        double power = pv.calculate(-wheel.getVelocity(), vel, 0, voltageSensor.getVoltage());
        wheel.setPower(power);
    }

    public void setPID(double Kp, double Kv) {
        pv.setPV(Kp, Kv);
    }

    public Command openGate() {
        return instant(() -> gate.setPosition(0.68));
    }

    public Command closeGate() {
        return instant(() -> gate.setPosition(0.43));
    }

    @Override
    public void updateTelemetry(Telemetry telemetry) {
        telemetry.addData("Flywheel Powered", powered);
        telemetry.addData("Flywheel LUT Value", lut.get(distance));
        telemetry.addData("Flywheel Target Velocity (tps)", targetVel);
        telemetry.addData("Flywheel Velocity (tps)", -wheel.getVelocity());
        telemetry.addData("Flywheel Primed", primed);
        telemetry.addData("Servo State", gate.getPosition());
    }

    @Override
    public String getName() {
        return "Flywheel";
    }
}