package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Locale;

public class MecanumDrive {

    // =====================================================
    // CONFIGURACAO GERAL
    // =====================================================

    // Limite absoluto de potencia dos motores.
    public static final double MAX_MOTOR_POWER = 0.60;

    private static final double ZERO_EPSILON = 0.000001;

    private static final String LF_NAME = "LBMotor";
    private static final String RF_NAME = "RFMotor";
    private static final String LB_NAME = "LFMotor";
    private static final String RB_NAME = "RBMotor";

    private static final String PINPOINT_NAME = "pinpoint";

    // =====================================================
    // CONFIGURACAO FISICA DO PINPOINT
    // =====================================================

    /*
     * Valores iniciais do projeto.
     *
     * ATENCAO:
     * Confirme as medidas no seu chassi.
     *
     * X: posicao lateral do pod longitudinal.
     * Y: posicao longitudinal do pod lateral.
     */

    // Measured relative to the robot's geometric center. Keep in sync with
    // pedro/Constants.java. Pinpoint X = lateral offset of forward pod;
    // Pinpoint Y = forward offset of strafe pod.
    private static final double X_OFFSET_MM = -151.650;
    private static final double Y_OFFSET_MM = -81.300;

    // =====================================================
    // MOTORES
    // =====================================================

    public DcMotorEx LFMotor;
    public DcMotorEx RFMotor;

    public DcMotorEx LBMotor;
    public DcMotorEx RBMotor;

    // =====================================================
    // PINPOINT
    // =====================================================

    public GoBildaPinpointDriver odo;

    private GoBildaPinpointDriver.DeviceStatus pinpointStatus;

    private double fieldHeadingOffset = 0.0;

    private boolean initialized = false;

    // =====================================================
    // INICIALIZACAO
    // =====================================================

    public void init(HardwareMap hardwareMap) {

        // Recupera os quatro motores.

        LFMotor = hardwareMap.get(DcMotorEx.class, LF_NAME);
        RFMotor = hardwareMap.get(DcMotorEx.class, RF_NAME);

        LBMotor = hardwareMap.get(DcMotorEx.class, LB_NAME);
        RBMotor = hardwareMap.get(DcMotorEx.class, RB_NAME);

        // Configuracao dos sentidos dos motores.
        // Verifique fisicamente se os sentidos estao corretos.

        configureMotor(
                LFMotor,
                DcMotorSimple.Direction.FORWARD
        );

        configureMotor(
                RFMotor,
                DcMotorSimple.Direction.FORWARD
        );

        configureMotor(
                LBMotor,
                DcMotorSimple.Direction.FORWARD
        );

        configureMotor(
                RBMotor,
                DcMotorSimple.Direction.REVERSE
        );

        // Recupera o Pinpoint.

        odo = hardwareMap.get(
                GoBildaPinpointDriver.class,
                PINPOINT_NAME
        );

        // Configura os offsets.

        odo.setOffsets(
                X_OFFSET_MM,
                Y_OFFSET_MM,
                DistanceUnit.MM
        );

        // Configura o modelo dos pods.

        odo.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods
                        .goBILDA_4_BAR_POD
        );

        // Configura os sentidos iniciais dos encoders.
        // Confirme os sentidos com testes fisicos.

        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        /*
         * Nao executamos resetPosAndIMU automaticamente.
         * Isso evita apagar a localizacao do Autonomous.
         */

        fieldHeadingOffset = 0.0;

        initialized = true;

        stopMotors();
    }

    // =====================================================
    // CONFIGURACAO DOS MOTORES
    // =====================================================

    private void configureMotor(
            DcMotorEx motor,
            DcMotorSimple.Direction direction
    ) {

        motor.setDirection(direction);

        // Freio ativo quando a potencia chega a zero.

        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        motor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        motor.setPower(0.0);
    }

    // =====================================================
    // ODOMETRIA
    // =====================================================

    /*
     * Chamar uma vez por ciclo do OpMode.
     */

    public void updateOdometry() {

        ensureInitialized();

        odo.update();

        // Guarda o status para evitar consultas repetidas.

        pinpointStatus = odo.getDeviceStatus();
    }

    public boolean isPinpointReady() {

        return pinpointStatus ==
                GoBildaPinpointDriver.DeviceStatus.READY;
    }

    public String getOdometryStatus() {

        if (pinpointStatus == null) {
            return "AGUARDANDO LEITURA";
        }

        return pinpointStatus.toString();
    }

    // =====================================================
    // ROBOT CENTRIC
    // =====================================================

    /*
     * strafe:
     * Positivo = direita.
     * Negativo = esquerda.
     *
     * forward:
     * Positivo = frente.
     * Negativo = tras.
     *
     * turn:
     * Positivo = anti-horario.
     * Negativo = horario.
     */

    public void moveRobotCentric(
            double strafe,
            double forward,
            double turn
    ) {

        ensureInitialized();

        strafe = clip(strafe, -1.0, 1.0);
        forward = clip(forward, -1.0, 1.0);
        turn = clip(turn, -1.0, 1.0);

        calculateMotorPowers(
                strafe,
                forward,
                turn
        );
    }

    // =====================================================
    // FIELD CENTRIC
    // =====================================================

    public void moveFieldCentric(
            double strafe,
            double forward,
            double turn
    ) {

        ensureInitialized();

        /*
         * Seguranca:
         * Se o Pinpoint nao estiver pronto,
         * utiliza Robot Centric.
         */

        if (!isPinpointReady()) {

            moveRobotCentric(
                    strafe,
                    forward,
                    turn
            );

            return;
        }

        strafe = clip(strafe, -1.0, 1.0);
        forward = clip(forward, -1.0, 1.0);
        turn = clip(turn, -1.0, 1.0);

        // Leitura do heading.

        Pose2D pose = odo.getPosition();

        double heading = pose.getHeading(
                AngleUnit.RADIANS
        );

        // Corrige a referencia angular.

        heading = normalizeRadians(
                heading - fieldHeadingOffset
        );

        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        /*
         * Transformacao das coordenadas do campo
         * para as coordenadas locais do robo.
         */

        double robotStrafe =
                strafe * cos + forward * sin;

        double robotForward =
                -strafe * sin + forward * cos;

        calculateMotorPowers(
                robotStrafe,
                robotForward,
                turn
        );
    }

    // =====================================================
    // CALCULO MECANUM
    // =====================================================

    private void calculateMotorPowers(
            double strafe,
            double forward,
            double turn
    ) {

        /*
         * Se todos os comandos estiverem zerados,
         * os quatro motores recebem zero imediatamente.
         */

        if (Math.abs(strafe) <= ZERO_EPSILON &&
                Math.abs(forward) <= ZERO_EPSILON &&
                Math.abs(turn) <= ZERO_EPSILON) {

            stopMotors();
            return;
        }

        // Mistura mecanum.

        double lf = forward + strafe + turn;

        double rf = forward - strafe - turn;

        double lb = forward - strafe + turn;

        double rb = forward + strafe - turn;

        // Envia para o limitador central.

        applyMotorPowers(lf, rf, lb, rb);
    }

    // =====================================================
    // LIMITADOR ABSOLUTO DE POTENCIA
    // =====================================================

    /*
     * Este metodo e a unica via para aplicar potencia
     * aos motores durante a movimentacao.
     *
     * Nenhum motor ultrapassara +/- 0.60.
     */

    private void applyMotorPowers(
            double lf,
            double rf,
            double lb,
            double rb
    ) {

        double maxPower = Math.max(
                Math.max(Math.abs(lf), Math.abs(rf)),
                Math.max(Math.abs(lb), Math.abs(rb))
        );

        // Se todos os valores forem zero.

        if (maxPower <= ZERO_EPSILON) {

            stopMotors();
            return;
        }

        /*
         * Mantem a proporcao entre as quatro rodas,
         * reduzindo todas igualmente quando necessario.
         */

        double scale = 1.0;

        if (maxPower > MAX_MOTOR_POWER) {

            scale = MAX_MOTOR_POWER / maxPower;
        }

        lf = clip(
                lf * scale,
                -MAX_MOTOR_POWER,
                MAX_MOTOR_POWER
        );

        rf = clip(
                rf * scale,
                -MAX_MOTOR_POWER,
                MAX_MOTOR_POWER
        );

        lb = clip(
                lb * scale,
                -MAX_MOTOR_POWER,
                MAX_MOTOR_POWER
        );

        rb = clip(
                rb * scale,
                -MAX_MOTOR_POWER,
                MAX_MOTOR_POWER
        );

        // Aplicacao final.

        LFMotor.setPower(lf);
        RFMotor.setPower(rf);

        LBMotor.setPower(lb);
        RBMotor.setPower(rb);
    }

    // =====================================================
    // REFERENCIA FIELD CENTRIC
    // =====================================================

    /*
     * Define o heading atual como zero do controle.
     *
     * Nao reinicia o IMU.
     * Nao apaga X/Y.
     */

    public void zeroFieldHeading() {

        ensureInitialized();

        if (!isPinpointReady()) {
            return;
        }

        Pose2D pose = odo.getPosition();

        fieldHeadingOffset = pose.getHeading(
                AngleUnit.RADIANS
        );
    }

    // =====================================================
    // RESET COMPLETO DO PINPOINT
    // =====================================================

    /*
     * Usar somente com o robo completamente parado.
     *
     * Reinicia posicao e recalibra o IMU.
     */

    public void resetPoseAndImu() {

        ensureInitialized();

        stopMotors();

        odo.resetPosAndIMU();

        fieldHeadingOffset = 0.0;
        pinpointStatus = null;
    }

    // =====================================================
    // PARADA DOS MOTORES
    // =====================================================

    public void stopMotors() {

        if (LFMotor != null) {
            LFMotor.setPower(0.0);
        }

        if (RFMotor != null) {
            RFMotor.setPower(0.0);
        }

        if (LBMotor != null) {
            LBMotor.setPower(0.0);
        }

        if (RBMotor != null) {
            RBMotor.setPower(0.0);
        }
    }

    // =====================================================
    // POTENCIAS MANUAIS COM PROTECAO
    // =====================================================

    public void setPowers(
            double lf,
            double rf,
            double lb,
            double rb
    ) {

        ensureInitialized();

        applyMotorPowers(lf, rf, lb, rb);
    }

    // =====================================================
    // ENCODERS E MODOS DOS MOTORES
    // =====================================================

    public void setMotorModes(DcMotor.RunMode mode) {

        ensureInitialized();

        LFMotor.setMode(mode);
        RFMotor.setMode(mode);

        LBMotor.setMode(mode);
        RBMotor.setMode(mode);
    }

    public void setTargetPositions(
            int lf,
            int rf,
            int lb,
            int rb
    ) {

        ensureInitialized();

        LFMotor.setTargetPosition(lf);
        RFMotor.setTargetPosition(rf);

        LBMotor.setTargetPosition(lb);
        RBMotor.setTargetPosition(rb);
    }

    public boolean LFMotorIsBusy() {
        return LFMotor.isBusy();
    }

    public boolean RFMotorIsBusy() {
        return RFMotor.isBusy();
    }

    public boolean LBMotorIsBusy() {
        return LBMotor.isBusy();
    }

    public boolean RBMotorIsBusy() {
        return RBMotor.isBusy();
    }

    // =====================================================
    // DIAGNOSTICO
    // =====================================================

    public String getPowers() {

        ensureInitialized();

        return String.format(
                Locale.US,
                "LF %.2f | RF %.2f | LB %.2f | RB %.2f",

                LFMotor.getPower(),
                RFMotor.getPower(),

                LBMotor.getPower(),
                RBMotor.getPower()
        );
    }

    public String getCurrents() {

        ensureInitialized();

        return String.format(
                Locale.US,
                "LF %.2f | RF %.2f | LB %.2f | RB %.2f A",

                LFMotor.getCurrent(CurrentUnit.AMPS),
                RFMotor.getCurrent(CurrentUnit.AMPS),

                LBMotor.getCurrent(CurrentUnit.AMPS),
                RBMotor.getCurrent(CurrentUnit.AMPS)
        );
    }

    public String getPositions() {

        ensureInitialized();

        return String.format(
                Locale.US,
                "LF %d | RF %d | LB %d | RB %d",

                LFMotor.getCurrentPosition(),
                RFMotor.getCurrentPosition(),

                LBMotor.getCurrentPosition(),
                RBMotor.getCurrentPosition()
        );
    }

    public Pose2D getPose() {

        ensureInitialized();

        return odo.getPosition();
    }

    public int getPinpointLoopTimeMicros() {

        ensureInitialized();

        return odo.getLoopTime();
    }

    // =====================================================
    // COMPATIBILIDADE COM O METODO ANTIGO
    // =====================================================

    /*
     * Recebe os eixos no formato antigo:
     * Y positivo do Gamepad = tras.
     *
     * O novo TeleOp utiliza moveRobotCentric diretamente.
     */

    public void moveDriveTrain(
            double gamepadX,
            double gamepadY,
            double gamepadTurn
    ) {

        moveRobotCentric(
                gamepadX,
                -gamepadY,
                gamepadTurn
        );
    }

    // =====================================================
    // FUNCOES AUXILIARES
    // =====================================================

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

    private double normalizeRadians(double angle) {

        return Math.atan2(
                Math.sin(angle),
                Math.cos(angle)
        );
    }

    private void ensureInitialized() {

        if (!initialized) {

            throw new IllegalStateException(
                    "MecanumDrive nao foi inicializado. " +
                            "Execute init(hardwareMap)."
            );
        }
    }
}