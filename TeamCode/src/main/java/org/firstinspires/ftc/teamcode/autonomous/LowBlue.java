package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "LowBlue", group = "Blue")
public class LowBlue extends PedroBlueAutoBase {

    @Override
    public void runOpMode() {
        if (!initializeBlueRobot()) {
            return;
        }

        telemetry.addLine("LowBlue pronto. Aguardando PLAY.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            stopAllMechanisms();
            return;
        }

        try {
            // 1. Espera 7 segundos.
            waitSeconds(7.0, "Espera inicial de 7 segundos");

            // 2. Liga Intake e Shooter.
            startIntakeAndShooter();

            // 3. Anda 8 cm para frente.
            moveForwardCm(8.0, "Avançar 8 cm");

            // 4. Vira 160 graus para a direita.
            turnRight(160.0, "Girar 160 graus à direita");

            // 5. Abaixa os servos.
            lowerCatch();

            // 6. Mantém/liga o Intake.
            startIntake();

            // 7. Sobe os servos.
            raiseCatch();

            // 8. Vira 160 graus para a esquerda.
            turnLeft(160.0, "Girar 160 graus à esquerda");

            // 9. Liga Intake e Shooter.
            startIntakeAndShooter();

            // 10. Vira 70 graus para a direita.
            turnRight(70.0, "Girar 70 graus à direita");

            // 11. Anda 110 cm para frente.
            moveForwardCm(110.0, "Avançar 110 cm");

        } catch (AutoMotionException e) {
            reportMotionFailure(e);
        } finally {
            stopAllMechanisms();
        }
    }
}
