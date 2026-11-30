package org.firstinspires.ftc.teamcode.teleOps.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

abstract class ShooterTunerBase extends OpMode {
    protected Shooter shooter;
    protected double[] steps = {0.0000001, 0.000001, 0.00001, 0.0001, 0.001, 0.01};
    protected int stepIndex = 3;

    @Override
    public void init() {
        shooter = new Shooter();
        shooter.init(hardwareMap);
    }

    protected void updateStep() {
        if (gamepad1.dpadRightWasPressed() && stepIndex < steps.length - 1) stepIndex++;
        if (gamepad1.dpadLeftWasPressed() && stepIndex > 0) stepIndex--;
    }

    protected double currentStep() { return steps[stepIndex]; }

    protected void addMotorTelemetry(double targetRPM) {
        telemetry.addData("RPM alvo/referencia", "%.0f", targetRPM);
        telemetry.addData("RPM M1", "%.1f", shooter.getRPM());
        telemetry.addData("RPM M2", "%.1f", shooter.getRPM2());
        telemetry.addData("Potencia", "%.3f", shooter.getAppliedPower());
        telemetry.addData("Corrente M1/M2", "%.2f A / %.2f A", shooter.getCurrent1Amps(), shooter.getCurrent2Amps());
        telemetry.addData("Passo", "%.7f", currentStep());
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
    }
}
