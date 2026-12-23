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
    public double targetTicks = 0; // Target motor encoder position
    public boolean zero = true;
    private double theta, angVel = 0; // Angle to target relative to robot's heading [0, 2pi]. Angular velocity (rad/second)
    public double tpr = (((((1+((double) 46 /17))) * (1+((double) 46 /11))) * 28)) * ((double) 45 /25); // Ticks per revolution of a GoBilda 312 rpm yellowjacket

    public Turret(HardwareMap hw) {
        turret = hw.get(DcMotorEx.class, "turret");
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensor = hw.get(VoltageSensor.class, "Control Hub");

        pdf.setPDF(0.0094, 0.00019, 0, 0.4);
    }

    @Override
    public void periodic() {
        if (zero) {
            targetTicks = 0;
        } else {
            // Radian to encoder tick conversion
            targetTicks = ((theta/(2*Math.PI)) * tpr + ((3*tpr)/4)) % tpr;
            //targetTicks = (targetTicks >= tpr * 7 / 8) ? 0 : Math.min(targetTicks, tpr * 6 / 8);
        }

        double power = pdf.calculate(turret.getCurrentPosition(), targetTicks, angVel*angVel, voltageSensor.getVoltage());

        turret.setPower(Math.min(0.6, Math.max(-0.6, power)));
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

    // Toggle between aligning and facing ahead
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