package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Pedro - Teste de Movimento 24in", group = "Pedro Test")
public class AutoMovementTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        if (!Constants.isAutonomousReady()) {
            telemetry.addLine("Pedro ainda nao liberado para movimento.");
            telemetry.addLine("Execute Mecanum, Pinpoint e Foresight AutoTune.");
            telemetry.update();
            return;
        }

        Follower follower = null;
        try {
            follower = Constants.create(hardwareMap);
            Pose start = Pose.zero();
            Pose end = new Pose(24.0, 0.0, 0.0); // 24 in para frente
            Path testPath = line(start, end).linear(start, end);
            follower.setPose(start);
            follower.update();

            telemetry.addLine("Pedro configurado. Robô precisa de 24in livres à frente.");
            telemetry.addLine("Aperte PLAY para iniciar.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;

            // Re-zero immediately before motion so the test starts from the real start pose.
            follower.setPose(Pose.zero());
            follower.update();
            follower.follow(testPath);
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && follower.following() && timer.seconds() < 10.0) {
                follower.update();
                telemetry.addData("X", "%.2f in", follower.pose().x());
                telemetry.addData("Y", "%.2f in", follower.pose().y());
                telemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
                telemetry.addData("Completude", "%.1f %%", follower.completion() * 100.0);
                telemetry.update();
                idle();
            }
            boolean completed = !follower.following();
            telemetry.addData("Caminho concluido", completed);
            telemetry.addLine("Teste de caminho encerrado.");
            telemetry.update();
        } catch (RuntimeException e) {
            telemetry.addLine("Falha no teste Pedro:");
            telemetry.addData("Erro", e.getMessage());
            telemetry.update();
        } finally {
            if (follower != null) {
                follower.stop();
                follower.update();
            }
        }
    }
}
