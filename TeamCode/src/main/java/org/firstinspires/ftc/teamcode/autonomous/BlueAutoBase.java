package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.drivePoint.DriveToPoint;
import org.firstinspires.ftc.teamcode.mechanisms.Catch;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

/**
 * Base compartilhada dos autônomos azuis.
 * Navegação por Pinpoint + DriveToPoint; não utiliza Limelight.
 */
public abstract class BlueAutoBase extends LinearOpMode {

    protected MecanumDrive drive;
    protected Intake intake;
    protected Shooter shooter;
    protected Catch catchMechanism;

    private DriveToPoint navigator;

    // Potência inicial conservadora. MecanumDrive ainda aplica seu teto de 0.60.
    private static final double AUTO_DRIVE_POWER = 0.45;
    private static final double TARGET_HOLD_SECONDS = 0.12;
    private static final double PINPOINT_READY_TIMEOUT_SECONDS = 6.0;

    /** Inicializa os mecanismos e exige Pinpoint pronto antes de liberar o PLAY. */
    protected boolean initializeBlueRobot() {
        try {
            drive = new MecanumDrive();
            drive.init(hardwareMap);

            intake = new Intake();
            intake.init(hardwareMap);

            shooter = new Shooter();
            shooter.init(hardwareMap);

            catchMechanism = new Catch();
            catchMechanism.init(hardwareMap);

            navigator = new DriveToPoint(this);
            navigator.setDriveType(DriveToPoint.DriveType.MECANUM);
            navigator.setXYCoefficients(
                    0.008, 0.00001, 10.0,
                    DistanceUnit.MM, 12.0
            );
            navigator.setYawCoefficients(
                    5.0, 0.0, 20.0,
                    AngleUnit.DEGREES, 2.0
            );

            // O robô precisa permanecer parado durante o reset/calibração.
            drive.resetPoseAndImu();

            ElapsedTime readyTimer = new ElapsedTime();
            while (!isStopRequested()
                    && !isStarted()
                    && readyTimer.seconds() < PINPOINT_READY_TIMEOUT_SECONDS) {

                drive.updateOdometry();
                telemetry.addLine("Inicializando autônomo azul...");
                telemetry.addData("Pinpoint", drive.getOdometryStatus());
                telemetry.addData("Shooter", "Pronto");
                telemetry.addData("Intake", "Pronto");
                telemetry.addData("Catch", "Pronto - posição elevada");
                telemetry.update();

                if (drive.isPinpointReady()) {
                    telemetry.addLine("Pinpoint pronto. Pode iniciar.");
                    telemetry.update();
                    return true;
                }

                sleep(20);
            }

            if (!drive.isPinpointReady()) {
                telemetry.addLine("ERRO: Pinpoint não ficou READY.");
                telemetry.addData("Status", drive.getOdometryStatus());
                telemetry.update();
                return false;
            }

            return true;

        } catch (RuntimeException e) {
            telemetry.addLine("Falha ao inicializar o robô:");
            telemetry.addData("Erro", e.getMessage());
            telemetry.update();
            return false;
        }
    }

    /** Anda para frente (positivo) ou para trás (negativo), em centímetros. */
    protected void moveForwardCm(double centimeters, String stepName) {
        ensureActive();

        Pose2D current = drive.getPose();
        double heading = current.getHeading(AngleUnit.RADIANS);
        double distanceMm = centimeters * 10.0;

        // No Pinpoint: X é avanço e Y é deslocamento lateral.
        double targetX = current.getX(DistanceUnit.MM)
                + distanceMm * Math.cos(heading);
        double targetY = current.getY(DistanceUnit.MM)
                + distanceMm * Math.sin(heading);

        Pose2D target = new Pose2D(
                DistanceUnit.MM,
                targetX,
                targetY,
                AngleUnit.RADIANS,
                heading
        );

        double timeout = 4.0 + Math.abs(centimeters) / 20.0;
        driveToTarget(target, stepName, timeout);
    }

    /** Vira para a esquerda/anti-horário com ângulo positivo. */
    protected void turnLeft(double degrees, String stepName) {
        turnRelative(degrees, stepName);
    }

    /** Vira para a direita/horário com ângulo negativo. */
    protected void turnRight(double degrees, String stepName) {
        turnRelative(-degrees, stepName);
    }

    private void turnRelative(double degrees, String stepName) {
        ensureActive();

        Pose2D current = drive.getPose();
        double currentHeading = current.getHeading(AngleUnit.RADIANS);
        double targetHeading = normalizeRadians(
                currentHeading + Math.toRadians(degrees)
        );

        Pose2D target = new Pose2D(
                DistanceUnit.MM,
                current.getX(DistanceUnit.MM),
                current.getY(DistanceUnit.MM),
                AngleUnit.RADIANS,
                targetHeading
        );

        double timeout = 4.0 + Math.abs(degrees) / 30.0;
        driveToTarget(target, stepName, timeout);
    }

    private void driveToTarget(
            Pose2D target,
            String stepName,
            double timeoutSeconds
    ) {
        navigator.reset();
        ElapsedTime movementTimer = new ElapsedTime();

        while (opModeIsActive() && movementTimer.seconds() < timeoutSeconds) {
            drive.updateOdometry();

            Pose2D current = drive.getPose();
            boolean atTarget = navigator.driveTo(
                    current,
                    target,
                    AUTO_DRIVE_POWER,
                    TARGET_HOLD_SECONDS
            );

            // A classe MecanumDrive aplica seu limitador central de +/-0.60.
            drive.setPowers(
                    navigator.getMotorPower(DriveToPoint.DriveMotor.LEFT_FRONT),
                    navigator.getMotorPower(DriveToPoint.DriveMotor.RIGHT_FRONT),
                    navigator.getMotorPower(DriveToPoint.DriveMotor.LEFT_BACK),
                    navigator.getMotorPower(DriveToPoint.DriveMotor.RIGHT_BACK)
            );

            telemetry.addData("Etapa", stepName);
            telemetry.addData("X (cm)", "%.1f", current.getX(DistanceUnit.CM));
            telemetry.addData("Y (cm)", "%.1f", current.getY(DistanceUnit.CM));
            telemetry.addData("Heading", "%.1f°", current.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Tempo da etapa", "%.1f s", movementTimer.seconds());
            telemetry.update();

            if (atTarget) {
                drive.stopMotors();
                return;
            }

            idle();
        }

        drive.stopMotors();
        if (opModeIsActive()) {
            throw new AutoMotionException(
                    "Tempo limite excedido em: " + stepName
            );
        }
        throw new AutoMotionException("Autônomo interrompido em: " + stepName);
    }

    protected void waitSeconds(double seconds, String stepName) {
        ensureActive();
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < seconds) {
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
        shooter.setPower(1.0);
    }

    protected void startIntakeAndShooter() {
        startIntake();
        startShooter();
    }

    /** No projeto atual, Shooter é o único mecanismo de saída/lançamento. */
    protected void startIntakeAndOuttake() {
        startIntake();
        startShooter();
    }

    protected void lowerCatch() {
        ensureActive();
        catchMechanism.goDown(); // curso nominal aproximado de 90 graus
    }

    protected void lowerCatchDegrees(double degrees) {
        ensureActive();
        catchMechanism.goDownDegrees(degrees);
    }

    protected void raiseCatch() {
        ensureActive();
        catchMechanism.goUp();
    }

    protected void stopAllMechanisms() {
        if (drive != null) {
            drive.stopMotors();
        }
        if (intake != null) {
            intake.stop();
        }
        if (shooter != null) {
            shooter.stop();
        }
    }

    protected void reportMotionFailure(AutoMotionException e) {
        telemetry.addLine("AUTÔNOMO ABORTADO");
        telemetry.addData("Motivo", e.getMessage());
        telemetry.update();
    }

    private void ensureActive() {
        if (!opModeIsActive()) {
            throw new AutoMotionException("OpMode não está ativo.");
        }
    }

    private double normalizeRadians(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    protected static class AutoMotionException extends RuntimeException {
        AutoMotionException(String message) {
            super(message);
        }
    }
}
