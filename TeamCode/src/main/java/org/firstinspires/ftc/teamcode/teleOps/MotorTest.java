
package org.firstinspires.ftc.teamcode.teleOps;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Motor Test", group = "Test")
public class MotorTest extends LinearOpMode {

    private static final double TEST_POWER = 1;

    private DcMotorEx leftFront;
    private DcMotorEx rightFront;
    private DcMotorEx leftBack;
    private DcMotorEx rightBack;

    @Override
    public void runOpMode() {

        // Mapeamento físico corrigido conforme informado:
        // LBMotor é fisicamente Left Front
        // LFMotor é fisicamente Left Back

        leftFront = hardwareMap.get(DcMotorEx.class, "LBMotor");
        rightFront = hardwareMap.get(DcMotorEx.class, "RFMotor");
        leftBack = hardwareMap.get(DcMotorEx.class, "LFMotor");
        rightBack = hardwareMap.get(DcMotorEx.class, "RBMotor");

        // Configuração inicial: todos FORWARD
        configureMotor(leftFront);
        configureMotor(rightFront);
        configureMotor(leftBack);
        configureMotor(rightBack);

        telemetry.addLine("MOTOR TEST");
        telemetry.addLine("A = Left Front");
        telemetry.addLine("B = Right Front");
        telemetry.addLine("X = Left Back");
        telemetry.addLine("Y = Right Back");
        telemetry.addLine("Potencia: 30%");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Começa cada ciclo com todos os motores parados
            stopAllMotors();

            String selectedMotor = "Nenhum";

            // A = Left Front
            if (gamepad1.a) {
                leftFront.setPower(TEST_POWER);
                selectedMotor = "Left Front";
            }

            // B = Right Front
            else if (gamepad1.b) {
                rightFront.setPower(TEST_POWER);
                selectedMotor = "Right Front";
            }

            // X = Left Back
            else if (gamepad1.x) {
                leftBack.setPower(TEST_POWER);
                selectedMotor = "Left Back";
            }

            // Y = Right Back
            else if (gamepad1.y) {
                rightBack.setPower(TEST_POWER);
                selectedMotor = "Right Back";
            }

            telemetry.addData("Motor testado", selectedMotor);
            telemetry.addData("Potencia", TEST_POWER);
            telemetry.addLine("Solte o botao para parar o motor.");
            telemetry.update();
        }

        stopAllMotors();
    }

    private void configureMotor(DcMotorEx motor) {
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
    }

    private void stopAllMotors() {
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }
}
