package org.firstinspires.ftc.teamcode.teleOps;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.mechanisms.Catch;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

@TeleOp(name = "BioBuzz - Dual Driver", group = "TeleOp")
public class TeleOpMain extends OpMode {
    private MecanumDrive drive;
    private Intake intake;
    private Shooter shooter;
    private Catch catchMechanism;

    private static final double DEADZONE = 0.08;
    private static final double SHOOTER_DEADZONE = 0.05;
    private static final double TELEMETRY_INTERVAL = 0.10;

    private boolean isFieldCentric = true;
    private int movementInverter = 1;
    private double nextTelemetryUpdate = 0.0;
    private double shooterTargetRPM = 0.0;

    private boolean lastRightBumper = false;
    private boolean lastStart = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadDown = false;
    private String lastActionMessage = "Sistema iniciado.";

    @Override
    public void init() {
        drive = new MecanumDrive();
        drive.init(hardwareMap);
        intake = new Intake();
        intake.init(hardwareMap);
        shooter = new Shooter();
        shooter.init(hardwareMap);
        catchMechanism = new Catch();
        catchMechanism.init(hardwareMap);

        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("======== BIOBUZZ - TELEOP ========");
        telemetry.addLine("Mecanum + Pinpoint inicializados.");
        telemetry.addLine("Intake, Shooter e Catch inicializados.");
        telemetry.addData("Drivetrain max power", "%.2f", MecanumDrive.MAX_MOTOR_POWER);
        telemetry.addLine("Gamepad 1: Mecanum, FCD e Catch.");
        telemetry.addLine("Gamepad 2: Intake e Shooter por RPM.");
        telemetry.addData("Shooter RPM máximo", "%.0f", Shooter.MAX_RPM);
        telemetry.update();
    }

    @Override
    public void loop() {
        drive.updateOdometry();
        boolean pinpointReady = drive.isPinpointReady();
        updateDriveMode();
        updateMovementDirection();
        updateHeadingReset(pinpointReady);

        double strafe = shapeInput(gamepad1.left_stick_x) * movementInverter;
        double forward = shapeInput(-gamepad1.left_stick_y) * movementInverter;
        double turn = shapeInput(gamepad1.right_stick_x);

        if (strafe == 0.0 && forward == 0.0 && turn == 0.0) {
            drive.stopMotors();
        } else if (isFieldCentric && pinpointReady) {
            drive.moveFieldCentric(strafe, forward, turn);
        } else {
            drive.moveRobotCentric(strafe, forward, turn);
        }

        // Gamepad 2 - Intake (X = forward, Y = reverse).
        if (gamepad2.x) intake.setPower(1.0);
        else if (gamepad2.y) intake.setPower(-1.0);
        else intake.stop();

        // Gamepad 2 - Shooter: R2 is a proportional RPM setpoint.
        double trigger = gamepad2.right_trigger;
        if (trigger > SHOOTER_DEADZONE) {
            shooterTargetRPM = trigger * Shooter.MAX_RPM;
            shooter.setMotorRPM(shooterTargetRPM); // update every loop
        } else {
            shooterTargetRPM = 0.0;
            shooter.stop();
        }

        // Gamepad 1 - Catch (L3 down, R3 up).
        if (gamepad1.left_stick_button) catchMechanism.goDown();
        else if (gamepad1.right_stick_button) catchMechanism.goUp();

        updateTelemetry();
    }

    private void updateDriveMode() {
        boolean pressed = gamepad1.right_bumper;
        if (pressed && !lastRightBumper) {
            isFieldCentric = !isFieldCentric;
            lastActionMessage = isFieldCentric ? "Controle Field Centric ativado." : "Controle Robot Centric ativado.";
        }
        lastRightBumper = pressed;
    }

    private void updateMovementDirection() {
        boolean pressed = gamepad1.dpad_left;
        if (pressed && !lastDpadLeft) {
            movementInverter *= -1;
            lastActionMessage = movementInverter == 1 ? "Direcao normal." : "Direcao invertida.";
        }
        lastDpadLeft = pressed;
    }

    private void updateHeadingReset(boolean pinpointReady) {
        boolean startPressed = gamepad1.start;
        if (startPressed && !lastStart) {
            if (pinpointReady) {
                drive.zeroFieldHeading();
                lastActionMessage = "Referencia do heading zerada.";
            } else lastActionMessage = "Pinpoint ainda nao esta pronto.";
        }
        lastStart = startPressed;

        boolean resetPressed = gamepad1.dpad_down;
        if (resetPressed && !lastDpadDown) {
            if (pinpointReady) {
                drive.resetPoseAndImu();
                lastActionMessage = "Pose e IMU reiniciados.";
            } else lastActionMessage = "Pinpoint ainda nao esta pronto.";
        }
        lastDpadDown = resetPressed;
    }

    private double shapeInput(double value) {
        if (Math.abs(value) <= DEADZONE) return 0.0;
        return Math.copySign((Math.abs(value) - DEADZONE) / (1.0 - DEADZONE), value);
    }

    private void updateTelemetry() {
        double now = getRuntime();
        if (now < nextTelemetryUpdate) return;
        nextTelemetryUpdate = now + TELEMETRY_INTERVAL;

        Pose2D pose = drive.getPose();
        telemetry.addData("Modo", isFieldCentric ? "Field Centric" : "Robot Centric");
        telemetry.addData("Pinpoint", drive.getOdometryStatus());
        telemetry.addData("Heading", "%.1f°", pose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Posicao", "X %.1f in | Y %.1f in", pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH));
        telemetry.addData("Drivetrain", drive.getPowers());

        telemetry.addLine("------------- SHOOTER -------------");
        telemetry.addData("RPM alvo", "%.0f", shooterTargetRPM);
        telemetry.addData("RPM Shooter1", "%.0f", shooter.getRPM());
        telemetry.addData("RPM Shooter2", "%.0f", shooter.getRPM2());
        telemetry.addData("Erro RPM M1", "%.0f", shooterTargetRPM - shooter.getRPM());
        telemetry.addData("Potencia aplicada", "%.3f", shooter.getAppliedPower());
        telemetry.addData("Corrente M1 / M2", "%.2f A / %.2f A", shooter.getCurrent1Amps(), shooter.getCurrent2Amps());
        telemetry.addData("kS / kV / kP", "%.3f / %.6f / %.6f", shooter.getKS(), shooter.getKV(), shooter.getKP());
        telemetry.addData("R2", "%.2f", gamepad2.right_trigger);

        telemetry.addData("Acao", lastActionMessage);
        telemetry.addData("Gamepads", "1: drive/catch | 2: intake/shooter");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (drive != null) drive.stopMotors();
    }
}
