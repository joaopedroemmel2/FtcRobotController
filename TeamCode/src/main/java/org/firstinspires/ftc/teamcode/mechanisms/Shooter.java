package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Dual-motor shooter using the active version3 control law:
 * output = kS + kV * targetRPM + kP * (targetRPM - measuredRPM).
 *
 * IMPORTANT: this is feedforward + P control, not a complete PIDF controller.
 * The constants are copied from the active Flywheel.java in FtcRobotController-version3.
 */
public class Shooter {
    private static final String MOTOR_1_NAME = "Shooter1";
    private static final String MOTOR_2_NAME = "Shooter2";

    public static final double MAX_RPM = 2300.0;
    public static final double TICKS_PER_REV = 28.0;
    public static final double DEFAULT_KS = 0.25;
    public static final double DEFAULT_KV = 0.000190;
    public static final double DEFAULT_KP = 0.000950;

    private static final double MAX_POWER = 1.0;
    private static final double RPM_EPSILON = 1.0;

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private boolean initialized = false;

    private double kS = DEFAULT_KS;
    private double kV = DEFAULT_KV;
    private double kP = DEFAULT_KP;
    private double targetRPM = 0.0;
    private double appliedPower = 0.0;

    public void init(HardwareMap hardwareMap) {
        shooter1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME);

        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        initialized = true;
        stop();
    }

    /** Call this every OpMode loop while the shooter is active. */
    public void setMotorRPM(double requestedRPM) {
        checkInitialization();
        if (!Double.isFinite(requestedRPM)) requestedRPM = 0.0;

        targetRPM = clip(requestedRPM, 0.0, MAX_RPM);
        if (targetRPM <= RPM_EPSILON) {
            stop();
            return;
        }

        // Deliberately follows version3: M1 encoder is the feedback reference.
        double error = targetRPM - getRPM();
        double feedForward = (kV * targetRPM) + kS;
        double feedback = error * kP;
        appliedPower = clip(feedForward + feedback, 0.0, MAX_POWER);
        shooter1.setPower(appliedPower);
        shooter2.setPower(appliedPower);
    }

    /** RPM calculated from Shooter1, matching version3 Flywheel.getRPM(). */
    public double getRPM() {
        checkInitialization();
        return (shooter1.getVelocity() / TICKS_PER_REV) * 60.0;
    }

    public double getRPM2() {
        checkInitialization();
        return (shooter2.getVelocity() / TICKS_PER_REV) * 60.0;
    }

    public double getTicksPerSecond() {
        checkInitialization();
        return shooter1.getVelocity();
    }

    public double getTargetRPM() { return targetRPM; }
    public double getAppliedPower() { return appliedPower; }
    public double getKS() { return kS; }
    public double getKV() { return kV; }
    public double getKP() { return kP; }

    /** Used by the tuning OpModes; values are runtime-only until copied here as defaults. */
    public void setCoefficients(double newKS, double newKV, double newKP) {
        checkInitialization();
        if (!Double.isFinite(newKS) || !Double.isFinite(newKV) || !Double.isFinite(newKP)) {
            throw new IllegalArgumentException("Shooter coefficients must be finite numbers.");
        }
        if (newKS < 0.0 || newKV < 0.0 || newKP < 0.0) {
            throw new IllegalArgumentException("Shooter coefficients cannot be negative.");
        }
        kS = newKS;
        kV = newKV;
        kP = newKP;
    }

    /** Manual power output used by the kS/kV/kP calibration OpModes. */
    public void setMotorPower(double power) {
        checkInitialization();
        targetRPM = 0.0;
        appliedPower = clip(power, -MAX_POWER, MAX_POWER);
        shooter1.setPower(appliedPower);
        shooter2.setPower(appliedPower);
    }

    /** Legacy API retained for compatibility with the original Quickstart autonomous. */
    public void setPower(double power) {
        setMotorPower(power);
    }

    public void setPowers(double power1, double power2) {
        checkInitialization();
        targetRPM = 0.0;
        double p1 = clip(power1, -MAX_POWER, MAX_POWER);
        double p2 = clip(power2, -MAX_POWER, MAX_POWER);
        shooter1.setPower(p1);
        shooter2.setPower(p2);
        appliedPower = (p1 + p2) / 2.0;
    }

    public double getCurrent1Amps() {
        checkInitialization();
        return shooter1.getCurrent(CurrentUnit.AMPS);
    }

    public double getCurrent2Amps() {
        checkInitialization();
        return shooter2.getCurrent(CurrentUnit.AMPS);
    }

    public void stop() {
        targetRPM = 0.0;
        appliedPower = 0.0;
        if (shooter1 != null) shooter1.setPower(0.0);
        if (shooter2 != null) shooter2.setPower(0.0);
    }

    private void checkInitialization() {
        if (!initialized) throw new IllegalStateException("Shooter não foi inicializado!");
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
