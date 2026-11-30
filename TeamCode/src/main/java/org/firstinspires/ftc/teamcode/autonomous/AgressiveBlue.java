package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AgressiveBlue", group = "Blue")
public class AgressiveBlue extends PedroBlueAutoBase {

    @Override
    public void runOpMode() {
        if (!initializeBlueRobot()) {
            return;
        }

        telemetry.addLine("AgressiveBlue pronto. Aguardando PLAY.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            stopAllMechanisms();
            return;
        }

        try {
            // 1. Liga Intake e Shooter.
            startIntakeAndShooter();

            // 2. Vira 60 graus para a esquerda.
            turnLeft(60.0, "Girar 60 graus à esquerda");

            // 3. Anda 110 cm para frente.
            moveForwardCm(110.0, "Avançar 110 cm");

            // 4. Abaixa os servos em aproximadamente 80 graus.
            lowerCatchDegrees(80.0);

            // 5. Liga Intake.
            startIntake();

            // 6. Sobe os servos.
            raiseCatch();

            // 7. Vira 50 graus para a direita.
            turnRight(50.0, "Girar 50 graus à direita");

            // 8. Anda 180 cm para frente.
            moveForwardCm(180.0, "Avançar 180 cm");

            // 9. Gira 135 graus para a direita.
            turnRight(135.0, "Girar 135 graus à direita");

            // 10. Liga Shooter e Intake.
            startIntakeAndShooter();

            // 11. Vira 130 graus para a esquerda.
            turnLeft(130.0, "Girar 130 graus à esquerda");

            // 12. Anda 8 cm para trás.
            moveForwardCm(-8.0, "Recuar 8 cm");

            // 13. Abaixa os servos (posição nominal de 90 graus).
            lowerCatch();

            // 14. Liga Intake.
            startIntake();

            // 15. Sobe os servos.
            raiseCatch();

            // 16. Vira 80 graus para a direita.
            turnRight(80.0, "Girar 80 graus à direita");

            // 17. Liga Intake e Shooter.
            startIntakeAndShooter();

            // 18. Vira 150 graus para a direita.
            turnRight(150.0, "Girar 150 graus à direita");

            // 19. Anda 70 cm para frente.
            moveForwardCm(70.0, "Avançar 70 cm");

        } catch (AutoMotionException e) {
            reportMotionFailure(e);
        } finally {
            stopAllMechanisms();
        }
    }
}
