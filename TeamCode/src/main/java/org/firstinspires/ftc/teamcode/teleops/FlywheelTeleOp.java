package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Flywheel;

@TeleOp
public class FlywheelTeleOp extends OpMode {

    boolean flywheelLigado = false;
    Flywheel flywheel;

    public void init() {

        flywheel = new Flywheel();
        flywheel.init(hardwareMap);
    }

    public void loop() {

        if (gamepad1.rightBumperWasPressed()) {
            flywheelLigado = !flywheelLigado;
        }

        if (flywheelLigado) {
            flywheel.setMotorRPM(2300);
        } else {
            flywheel.stopMotors();
        }


        telemetry.addData("RPM atual", "%.2f RPM", flywheel.getRPM());

        if (flywheel.m1.getCurrent(CurrentUnit.AMPS) > 4.5 | flywheel.m2.getCurrent(CurrentUnit.AMPS) > 4.5) {
            telemetry.addLine("CORRENTE ACIMA DE 4.5");
        } else { telemetry.addLine("Corrente normal"); }
        telemetry.addData("Corrente M1", flywheel.m1.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Corrente M2", flywheel.m2.getCurrent(CurrentUnit.AMPS));

        telemetry.update();

    }
}

