package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "HighBlue", group = "Blue")
public class HighBlue extends PedroBlueAutoBase {

    @Override
    public void runOpMode() {
        if (!initializeBlueRobot()) {
            return;
        }

        telemetry.addLine("HighBlue pronto. Aguardando PLAY.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            stopAllMechanisms();
            return;
        }

        try {
            // 1. Liga Intake e Shooter.
            startIntakeAndShooter();

            // 2. Anda 3 cm para frente.
            moveForwardCm(3.0, "Avançar 3 cm");

            // 3. Vira 90 graus para a esquerda.
            turnLeft(90.0, "Girar 90 graus à esquerda");

            // 4. Liga Intake e anda 115 cm.
            startIntake();
            moveForwardCm(115.0, "Avançar 115 cm");

            // 5. Anda 115 cm para trás.
            moveForwardCm(-115.0, "Recuar 115 cm");

            // 6. Gira 90 graus para a direita.
            turnRight(90.0, "Girar 90 graus à direita");

            // 7. Anda 3 cm para trás.
            moveForwardCm(-3.0, "Recuar 3 cm");

            // 8. Liga Intake e Outtake.
            // Interpretação atual: Outtake corresponde ao Shooter do projeto.
            startIntakeAndOuttake();

            // 9. Gira 60 graus para a esquerda.
            turnLeft(60.0, "Girar 60 graus à esquerda");

            // 10. Anda 110 cm para frente.
            moveForwardCm(110.0, "Avançar 110 cm");

            // 11. Abaixa os servos.
            lowerCatch();

            // 12. Liga Intake.
            startIntake();

            // 13. Sobe os servos.
            raiseCatch();

            // 14. Anda 110 cm para trás.
            moveForwardCm(-110.0, "Recuar 110 cm");

            // 15. Vira 60 graus para a direita.
            turnRight(60.0, "Girar 60 graus à direita");

            // 16. Ativa Intake e Shooter.
            startIntakeAndShooter();

            // 17. Gira 45 graus para a esquerda.
            turnLeft(45.0, "Girar 45 graus à esquerda");

            // 18. Anda 232 cm para frente.
            moveForwardCm(232.0, "Avançar 232 cm");

        } catch (AutoMotionException e) {
            reportMotionFailure(e);
        } finally {
            stopAllMechanisms();
        }
    }
}
