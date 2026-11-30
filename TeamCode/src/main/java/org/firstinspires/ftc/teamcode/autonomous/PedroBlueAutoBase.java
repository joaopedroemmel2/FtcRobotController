package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.mechanisms.Catch;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;

/**
 * Pedro Pathing implementation of the same relative blue-autonomous commands
 * used by the original BlueAutoBase. Distances passed by High/Low/AgressiveBlue
 * remain centimeters; Pedro's configured Pinpoint coordinates are inches.
 */
public abstract class PedroBlueAutoBase extends LinearOpMode {
    protected Follower follower;
    protected Intake intake;
    protected Shooter shooter;
    protected Catch catchMechanism;

    private static final double TARGET_POSITION_TOLERANCE_IN = 1.5;
    private static final double TARGET_HEADING_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double TARGET_HOLD_SECONDS = 0.15;
    private double autoShooterTargetRPM = 0.0;

    protected boolean initializeBlueRobot() {
        if (!Constants.isAutonomousReady()) {
            telemetry.addLine("PEDRO AINDA NAO FOI CALIBRADO.");
            telemetry.addLine("Execute Mecanum, Pinpoint e Foresight AutoTune.");
            telemetry.addData("MECANUM_TUNED", Constants.MECANUM_TUNED);
            telemetry.addData("PINPOINT_TUNED", Constants.PINPOINT_TUNED);
            telemetry.addData("FORESIGHT_TUNED", Constants.FORESIGHT_TUNED);
            telemetry.addLine("O autonomo foi bloqueado para evitar movimento com parametros provisórios.");
            telemetry.update();
            return false;
        }

        try {
            follower = Constants.create(hardwareMap);
            intake = new Intake();
            intake.init(hardwareMap);
            shooter = new Shooter();
            shooter.init(hardwareMap);
            catchMechanism = new Catch();
            catchMechanism.init(hardwareMap);

            // These current routines are relative, so the robot starts at (0,0,0).
            follower.setPose(Pose.zero());

            ElapsedTime initTimer = new ElapsedTime();
            while (!isStopRequested() && !isStarted() && initTimer.seconds() < 1.0) {
                follower.update();
                telemetry.addLine("Pedro + Pinpoint inicializados. Aguardando PLAY.");
                telemetry.addData("Pose X", "%.2f in", follower.pose().x());
                telemetry.addData("Pose Y", "%.2f in", follower.pose().y());
                telemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
                telemetry.update();
                sleep(20);
            }
            return !isStopRequested();
        } catch (RuntimeException e) {
            stopAllMechanisms();
            telemetry.addLine("Falha ao inicializar Pedro/autonomo:");
            telemetry.addData("Erro", e.getMessage());
            telemetry.update();
            return false;
        }
    }

    /** Positive distance = forward; negative = backward. Input unit is centimeters. */
    protected void moveForwardCm(double centimeters, String stepName) {
        ensureActive();
        if (Math.abs(centimeters) < 0.01) return;

        Pose start = follower.pose();
        double distanceInches = centimeters / 2.54;
        double heading = start.heading();
        Pose target = new Pose(
                start.x() + distanceInches * Math.cos(heading),
                start.y() + distanceInches * Math.sin(heading),
                heading
        );
        Path path = line(start, target).linear(start, target);
        double timeoutSeconds = 4.0 + Math.abs(centimeters) / 20.0;
        followPath(path, stepName, timeoutSeconds);
    }

    protected void turnLeft(double degrees, String stepName) {
        turnRelative(degrees, stepName);
    }

    protected void turnRight(double degrees, String stepName) {
        turnRelative(-degrees, stepName);
    }

    private void turnRelative(double degrees, String stepName) {
        ensureActive();
        Pose current = follower.pose();
        double targetHeading = normalizeRadians(current.heading() + Math.toRadians(degrees));
        Pose target = new Pose(current.x(), current.y(), targetHeading);

        follower.hold(target);
        ElapsedTime movementTimer = new ElapsedTime();
        ElapsedTime stableTimer = new ElapsedTime();
        boolean insideTolerance = false;
        double timeoutSeconds = 4.0 + Math.abs(degrees) / 30.0;

        while (opModeIsActive() && movementTimer.seconds() < timeoutSeconds) {
            follower.update();
            updateMechanismControllers();

            Pose pose = follower.pose();
            double headingError = normalizeRadians(targetHeading - pose.heading());
            double positionError = Math.hypot(target.x() - pose.x(), target.y() - pose.y());

            telemetry.addData("Etapa Pedro", stepName);
            telemetry.addData("Heading atual/alvo", "%.1f / %.1f deg", Math.toDegrees(pose.heading()), Math.toDegrees(targetHeading));
            telemetry.addData("Erro angular", "%.2f deg", Math.toDegrees(headingError));
            telemetry.addData("Erro posicao", "%.2f in", positionError);
            telemetry.addData("Tempo", "%.1f s", movementTimer.seconds());
            telemetry.update();

            boolean within = Math.abs(headingError) <= TARGET_HEADING_TOLERANCE_RAD
                    && positionError <= TARGET_POSITION_TOLERANCE_IN;
            if (within) {
                if (!insideTolerance) {
                    insideTolerance = true;
                    stableTimer.reset();
                } else if (stableTimer.seconds() >= TARGET_HOLD_SECONDS) {
                    stopFollower();
                    return;
                }
            } else {
                insideTolerance = false;
            }
            idle();
        }

        stopFollower();
        if (opModeIsActive()) throw new AutoMotionException("Timeout ao girar: " + stepName);
        throw new AutoMotionException("Autonomo interrompido durante: " + stepName);
    }

    private void followPath(Path path, String stepName, double timeoutSeconds) {
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && follower.following() && timer.seconds() < timeoutSeconds) {
            follower.update();
            updateMechanismControllers();
            Pose pose = follower.pose();
            telemetry.addData("Etapa Pedro", stepName);
            telemetry.addData("X / Y", "%.1f / %.1f in", pose.x(), pose.y());
            telemetry.addData("Heading", "%.1f deg", Math.toDegrees(pose.heading()));
            telemetry.addData("Progresso", "%.1f %%", follower.completion() * 100.0);
            telemetry.addData("Tempo", "%.1f s", timer.seconds());
            telemetry.update();
            idle();
        }

        boolean completed = !follower.following();
        stopFollower();
        if (completed) return;
        if (opModeIsActive()) throw new AutoMotionException("Timeout ao seguir caminho: " + stepName);
        throw new AutoMotionException("Autonomo interrompido durante: " + stepName);
    }

    protected void waitSeconds(double seconds, String stepName) {
        ensureActive();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateMechanismControllers();
            telemetry.addData("Etapa", stepName);
            telemetry.addData("Tempo restante", "%.1f s", seconds - timer.seconds());
            telemetry.update();
            idle();
        }
        ensureActive();
    }

    protected void startIntake() {
        ensureActive();
        intake.setPower(1.0);
    }

    protected void startShooter() {
        ensureActive();
        autoShooterTargetRPM = Shooter.MAX_RPM;
        shooter.setMotorRPM(autoShooterTargetRPM);
    }

    protected void startIntakeAndShooter() {
        startIntake();
        startShooter();
    }

    protected void startIntakeAndOuttake() {
        startIntakeAndShooter();
    }

    protected void lowerCatch() {
        ensureActive();
        catchMechanism.goDown();
    }

    protected void lowerCatchDegrees(double degrees) {
        ensureActive();
        catchMechanism.goDownDegrees(degrees);
    }

    protected void raiseCatch() {
        ensureActive();
        catchMechanism.goUp();
    }

    private void updateMechanismControllers() {
        if (shooter != null && autoShooterTargetRPM > 0.0) {
            shooter.setMotorRPM(autoShooterTargetRPM);
        }
    }

    private void stopFollower() {
        if (follower != null) {
            // Follower.stop() switches to IDLE; update() applies zero power to the drivetrain.
            follower.stop();
            follower.update();
        }
    }

    protected void stopAllMechanisms() {
        stopFollower();
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        autoShooterTargetRPM = 0.0;
    }

    protected void reportMotionFailure(AutoMotionException e) {
        telemetry.addLine("AUTONOMO ABORTADO");
        telemetry.addData("Motivo", e.getMessage());
        telemetry.update();
    }

    private void ensureActive() {
        if (!opModeIsActive()) throw new AutoMotionException("OpMode nao esta ativo.");
    }

    private double normalizeRadians(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    protected static class AutoMotionException extends RuntimeException {
        AutoMotionException(String message) { super(message); }
    }
}
