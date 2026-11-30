package org.firstinspires.ftc.teamcode.teleOps.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

@TeleOp(name = "Shooter - Tune kP", group = "Shooter Tuning")
public class ShooterKPTuner extends ShooterTunerBase {
    private double kP = Shooter.DEFAULT_KP;
    private final double kS = Shooter.DEFAULT_KS;
    private final double kV = Shooter.DEFAULT_KV;
    private double targetRPM = 2300.0;

    @Override
    public void loop() {
        updateStep();
        if (gamepad1.a) targetRPM = 2300.0;
        if (gamepad1.b) targetRPM = 1500.0;
        if (gamepad1.dpadUpWasPressed()) kP += currentStep();
        if (gamepad1.dpadDownWasPressed()) kP = Math.max(0.0, kP - currentStep());

        double error = targetRPM - shooter.getRPM();
        double power = kS + (kV * targetRPM) + (kP * error);
        shooter.setMotorPower(Math.max(0.0, Math.min(1.0, power)));

        telemetry.addLine("Tune kP: A=2300 RPM, B=1500 RPM; cima/baixo ajusta kP; esquerda/direita escolhe passo.");
        telemetry.addData("kP", "%.7f", kP);
        telemetry.addData("kS / kV", "%.3f / %.6f", kS, kV);
        telemetry.addData("Erro RPM M1", "%.1f", error);
        addMotorTelemetry(targetRPM);
        telemetry.update();
    }
}
