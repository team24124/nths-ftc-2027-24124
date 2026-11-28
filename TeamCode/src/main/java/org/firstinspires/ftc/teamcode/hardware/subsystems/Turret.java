package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.interfaces.SubsystemBase;
import org.firstinspires.ftc.teamcode.interfaces.TelemetryObservable;
import org.firstinspires.ftc.teamcode.util.controllers.PIDF;

public class Turret implements SubsystemBase, TelemetryObservable {
    public final DcMotorEx turret;
    public PIDF pdf = new PIDF();
    public final VoltageSensor voltageSensor;
    public double targetTicks = 0;
    public boolean zero = true;
    private double theta, angVel = 0;
    // 0 - 2pi, rad/s
    double tpr = (((((1+((double) 46 /17))) * (1+((double) 46 /11))) * 28)) * ((double) 25 /45);

    public Turret(HardwareMap hw) {
        turret = hw.get(DcMotorEx.class, "turret");
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensor = hw.get(VoltageSensor.class, "Control Hub");

        pdf.setPDF(0, 0, 0, 0);
    }

    @Override
    public void periodic() {
        if (zero) {
            targetTicks = 0;
        } else {
            targetTicks = (-theta/(2*Math.PI)) * tpr;
        }

        double power = pdf.calculate(turret.getCurrentPosition(), targetTicks, angVel, voltageSensor.getVoltage());
        turret.setPower(power);
    }

    public Command autonPeriodic() {
        return Command.build()
                .setExecute(this::periodic);
    }

    public Command track(double theta, double angVel) {
        return instant(() -> {
            this.theta = theta;
            this.angVel = angVel;
        });
    }

    public Command zero(boolean zero) {
        return instant(() -> this.zero = zero);
    }

    public void setPID(double Kp, double Kd, double Kf) {
        pdf.setPDF(Kp, Kd, Kf, 0);
    }

    @Override
    public void updateTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret Target Ticks", targetTicks);
        telemetry.addData("Turret Position", turret.getCurrentPosition());
    }

    @Override
    public String getName() {
        return "Turret";
    }
}