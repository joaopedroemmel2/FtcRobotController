package org.firstinspires.ftc.teamcode.teleOps.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

@TeleOp(name = "Shooter - Tune kV", group = "Shooter Tuning")
public class ShooterKVTuner extends ShooterTunerBase {
    private double kV = 0.000180;
    private final double kS = Shooter.DEFAULT_KS;
    private double targetRPM = 2300.0;

    @Override
    public void init() {
        super.init();
        steps = new double[] {0.000001, 0.000002, 0.000005, 0.00001, 0.00002, 0.00005};
        stepIndex = 3;
    }

    @Override
    public void loop() {
        updateStep();
        if (gamepad1.a) targetRPM = 2300.0;
        if (gamepad1.b) targetRPM = 1500.0;
        if (gamepad1.dpadUpWasPressed()) kV += currentStep();
        if (gamepad1.dpadDownWasPressed()) kV = Math.max(0.0, kV - currentStep());

        shooter.setMotorPower((kV * targetRPM) + kS);

        telemetry.addLine("Tune kV: A=2300 RPM, B=1500 RPM; cima/baixo ajusta kV; esquerda/direita escolhe passo.");
        telemetry.addData("kV / kS", "%.7f / %.3f", kV, kS);
        addMotorTelemetry(targetRPM);
        telemetry.update();
    }
}
