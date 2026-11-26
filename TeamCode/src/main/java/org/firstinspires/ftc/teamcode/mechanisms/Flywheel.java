package org.firstinspires.ftc.teamcode.mechanisms;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Flywheel {

    public DcMotorEx m1;
    public DcMotorEx m2;

    private static final double TICKS_PER_REV = 28.0;

    private double kS = 0.25,   // kS overcome friction
                   kV=0.000190, // kV Overshoot/undershoot target rpm = close as possible
                   kP=0.000950; // kP reduce time it takes to get to goal rpm:
                                // Undershooting = kP is too low
                                // Overshooting = kP is too high

    public void init(HardwareMap hwmap) {
        m1 = hwmap.get(DcMotorEx.class, "leftFlywheel");
        m2 = hwmap.get(DcMotorEx.class, "rightFlywheel");

        m1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        m1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        m1.setDirection(DcMotorSimple.Direction.FORWARD);
        m2.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void setMotorPower(double power) {
        m1.setPower(power);
        m2.setPower(power);
    }

    public void setLeftMotorPower(double power) {
        m2.setPower(power); //metodo criado para testar a direção do motor
    }

    public void setRightMotorPower(double power) {
        m1.setPower(power); //metodo criado para testar a direção do motor
    }

    public void stopMotors() {
        m1.setPower(0);
        m2.setPower(0);
    }

    public void setMotorRPM(double targetRPM) {
        //esse comando tem que estar em todos os loops
        double error = targetRPM - getRPM();
        double ff = (kV * targetRPM) + kS;
        double fb = error * kP;
        double power = ff + fb;

        setMotorPower(power);
    }

    public double getTicksPerSecond() {return m1.getVelocity();}

    public double getRPM() {
        return (getTicksPerSecond() / TICKS_PER_REV) * 60.0;
    }

}
