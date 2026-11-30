
package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {

    // CONFIGURACOES

    private static final String MOTOR_NAME = "hdrex";

    // Limite maximo de potencia
    private static final double MAX_POWER = 0.60;

    private static final double DEADZONE = 0.05;

    // MOTOR

    private DcMotorEx hdrex;

    private boolean initialized = false;

    // INICIALIZACAO

    public void init(HardwareMap hardwareMap) {

        hdrex = hardwareMap.get(
                DcMotorEx.class,
                MOTOR_NAME
        );

        hdrex.setDirection(
                DcMotorSimple.Direction.FORWARD
        );

        hdrex.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        hdrex.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        hdrex.setPower(0.0);

        initialized = true;
    }

    // CONTROLE POR POTENCIA

    public void setPower(double power) {

        ensureInitialized();

        power = clip(power, -1.0, 1.0);

        if (Math.abs(power) <= DEADZONE) {
            stop();
            return;
        }

        // Limite absoluto de 0.60
        double motorPower = power * MAX_POWER;

        hdrex.setPower(
                clip(
                        motorPower,
                        -MAX_POWER,
                        MAX_POWER
                )
        );
    }

    // CONTROLE PELOS GATILHOS

    public void update(double leftTrigger, double rightTrigger) {

        ensureInitialized();

        leftTrigger = clip(leftTrigger, 0.0, 1.0);
        rightTrigger = clip(rightTrigger, 0.0, 1.0);

        double power = rightTrigger - leftTrigger;

        setPower(power);
    }

    // PARADA

    public void stop() {

        if (hdrex != null) {
            hdrex.setPower(0.0);
        }
    }

    // DIAGNOSTICO

    public double getPower() {

        if (hdrex == null) {
            return 0.0;
        }

        return hdrex.getPower();
    }

    // UTILITARIOS

    private double clip(
            double value,
            double min,
            double max
    ) {

        return Math.max(
                min,
                Math.min(max, value)
        );
    }

    private void ensureInitialized() {

        if (!initialized) {
            throw new IllegalStateException(
                    "Intake nao foi inicializado. " +
                            "Execute init(hardwareMap)."
            );
        }
    }
}
