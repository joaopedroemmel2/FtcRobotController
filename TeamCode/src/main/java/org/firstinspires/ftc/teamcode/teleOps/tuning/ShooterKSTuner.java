package org.firstinspires.ftc.teamcode.teleOps.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Shooter - Tune kS", group = "Shooter Tuning")
public class ShooterKSTuner extends ShooterTunerBase {
    private double kS = 0.0;

    @Override
    public void init() {
        super.init();
        steps = new double[] {0.001, 0.0025, 0.005, 0.01, 0.025, 0.05};
        stepIndex = 3;
    }

    @Override
    public void loop() {
        updateStep();
        if (gamepad1.dpadUpWasPressed()) kS += currentStep();
        if (gamepad1.dpadDownWasPressed()) kS = Math.max(0.0, kS - currentStep());
        shooter.setMotorPower(kS);

        telemetry.addLine("Tune kS: cima/baixo ajusta potencia estatica; esquerda/direita escolhe passo.");
        telemetry.addData("kS / potencia", "%.5f / %.3f", kS, shooter.getAppliedPower());
        addMotorTelemetry(0.0);
        telemetry.update();
    }
}
