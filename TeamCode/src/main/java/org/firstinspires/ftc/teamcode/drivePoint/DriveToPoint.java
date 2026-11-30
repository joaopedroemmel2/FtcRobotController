package org.firstinspires.ftc.teamcode.drivePoint;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS;
import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class DriveToPoint {

    public enum DriveType {
        MECANUM,
        TANK
    }

    public enum DriveMotor {
        LEFT_FRONT,
        RIGHT_FRONT,
        LEFT_BACK,
        RIGHT_BACK
    }

    private enum Direction {
        x,
        y,
        h
    }

    private enum InBounds {
        NOT_IN_BOUNDS,
        IN_X_Y,
        IN_HEADING,
        IN_BOUNDS
    }

    private static double xyTolerance = 12;
    private static double yawTolerance = 0.0349066;

    private static double pGain = 0.008;
    private static double dGain = 0.00001;
    private static double accel = 10.0;

    private static double yawPGain = 5.0;
    private static double yawDGain = 0.0;
    private static double yawAccel = 20.0;

    private double leftFrontMotorOutput = 0;
    private double rightFrontMotorOutput = 0;
    private double leftBackMotorOutput = 0;
    private double rightBackMotorOutput = 0;

    private final ElapsedTime holdTimer = new ElapsedTime();
    private final ElapsedTime PIDTimer = new ElapsedTime();

    private final LinearOpMode myOpMode;

    private final PIDLoop xPID = new PIDLoop();
    private final PIDLoop yPID = new PIDLoop();
    private final PIDLoop hPID = new PIDLoop();
    private final PIDLoop xTankPID = new PIDLoop();

    private DriveType selectedDriveType = DriveType.MECANUM;

    public DriveToPoint(LinearOpMode opmode) {
        myOpMode = opmode;
    }

    public void setDriveType(DriveType driveType) {
        selectedDriveType = driveType;
    }

    /**
     * Reseta os controladores PID, temporizadores e saídas dos motores.
     * Deve ser chamado antes de iniciar cada novo deslocamento.
     */
    public void reset() {
        xPID.reset();
        yPID.reset();
        hPID.reset();
        xTankPID.reset();

        holdTimer.reset();
        PIDTimer.reset();

        leftFrontMotorOutput = 0.0;
        rightFrontMotorOutput = 0.0;
        leftBackMotorOutput = 0.0;
        rightBackMotorOutput = 0.0;
    }

    public void setXYCoefficients(
            double p,
            double d,
            double acceleration,
            DistanceUnit unit,
            double tolerance
    ) {
        // Atribuir os valores recebidos. Multiplicar os valores anteriores
        // faria os ganhos/tolerâncias acumularem a cada inicialização.
        pGain = p;
        dGain = d;
        accel = acceleration;
        xyTolerance = unit.toMm(tolerance);
    }

    public void setYawCoefficients(
            double p,
            double d,
            double acceleration,
            AngleUnit unit,
            double tolerance
    ) {
        yawPGain = p;
        yawDGain = d;
        yawAccel = acceleration;
        yawTolerance = unit.toRadians(tolerance);
    }

    public double getMotorPower(DriveMotor driveMotor) {
        if (driveMotor == DriveMotor.LEFT_FRONT) {
            return leftFrontMotorOutput;
        } else if (driveMotor == DriveMotor.RIGHT_FRONT) {
            return rightFrontMotorOutput;
        } else if (driveMotor == DriveMotor.LEFT_BACK) {
            return leftBackMotorOutput;
        } else {
            return rightBackMotorOutput;
        }
    }

    public boolean driveTo(
            Pose2D currentPosition,
            Pose2D targetPosition,
            double power,
            double holdTime
    ) {
        boolean atTarget;

        if (selectedDriveType == DriveType.TANK) {
            double headingTowardsTarget = calculateTargetHeading(currentPosition, targetPosition);
            double lengthToTarget = Math.hypot(
                    targetPosition.getX(MM) - currentPosition.getX(MM),
                    targetPosition.getY(MM) - currentPosition.getY(MM)
            );
            Pose2D temp = new Pose2D(
                    MM,
                    targetPosition.getX(MM),
                    targetPosition.getY(MM),
                    RADIANS,
                    headingTowardsTarget
            );

            if (headingTowardsTarget > (Math.PI / 2)
                    || headingTowardsTarget < -(Math.PI / 2)) {
                headingTowardsTarget = targetPosition.getHeading(RADIANS);
                lengthToTarget = -lengthToTarget;
            }

            double xPWR = xTankPID.calculateAxisPID(
                    lengthToTarget, pGain, dGain, accel, PIDTimer.seconds()
            );
            double hPWR = calculatePID(currentPosition, temp, Direction.h);

            calculateTankOutput(xPWR * power, hPWR * power);

        } else {
            double xPWR = calculatePID(currentPosition, targetPosition, Direction.x);
            double yPWR = calculatePID(currentPosition, targetPosition, Direction.y);
            double hOutput = calculatePID(currentPosition, targetPosition, Direction.h);

            double heading = currentPosition.getHeading(RADIANS);
            double cosine = Math.cos(heading);
            double sine = Math.sin(heading);

            double xOutput = (xPWR * cosine) + (yPWR * sine);
            double yOutput = (xPWR * sine) - (yPWR * cosine);

            calculateMecanumOutput(
                    xOutput * power,
                    yOutput * power,
                    hOutput * power
            );
        }

        if (inBounds(currentPosition, targetPosition) == InBounds.IN_BOUNDS) {
            atTarget = true;
        } else {
            holdTimer.reset();
            atTarget = false;
        }

        return atTarget && holdTimer.seconds() > holdTime;
    }

    private void calculateMecanumOutput(double forward, double strafe, double yaw) {
        double leftFront = forward - -strafe - yaw;
        double rightFront = forward + -strafe + yaw;
        double leftBack = forward + -strafe - yaw;
        double rightBack = forward - -strafe + yaw;

        double max = Math.max(Math.abs(leftFront), Math.abs(rightFront));
        max = Math.max(max, Math.abs(leftBack));
        max = Math.max(max, Math.abs(rightBack));

        if (max > 1.0) {
            leftFront /= max;
            rightFront /= max;
            leftBack /= max;
            rightBack /= max;
        }

        leftFrontMotorOutput = leftFront;
        rightFrontMotorOutput = rightFront;
        leftBackMotorOutput = leftBack;
        rightBackMotorOutput = rightBack;
    }

    private void calculateTankOutput(double forward, double yaw) {
        double left = forward - yaw;
        double right = forward + yaw;

        double max = Math.max(Math.abs(left), Math.abs(right));

        if (max > 1.0) {
            left /= max;
            right /= max;
        }

        leftFrontMotorOutput = left;
        rightFrontMotorOutput = right;
        leftBackMotorOutput = left;
        rightBackMotorOutput = right;
    }

    private double calculatePID(
            Pose2D currentPosition,
            Pose2D targetPosition,
            Direction direction
    ) {
        if (direction == Direction.x) {
            double xError = targetPosition.getX(MM) - currentPosition.getX(MM);
            return xPID.calculateAxisPID(xError, pGain, dGain, accel, PIDTimer.seconds());
        }

        if (direction == Direction.y) {
            double yError = targetPosition.getY(MM) - currentPosition.getY(MM);
            return yPID.calculateAxisPID(yError, pGain, dGain, accel, PIDTimer.seconds());
        }

        if (direction == Direction.h) {
            double rawHeadingError = targetPosition.getHeading(RADIANS)
                    - currentPosition.getHeading(RADIANS);
            double headingError = normalizeRadians(rawHeadingError);
            return hPID.calculateAxisPID(
                    headingError, yawPGain, yawDGain, yawAccel, PIDTimer.seconds()
            );
        }

        return 0;
    }

    private InBounds inBounds(Pose2D currPose, Pose2D trgtPose) {
        boolean xInBounds = Math.abs(
                trgtPose.getX(MM) - currPose.getX(MM)
        ) < xyTolerance;

        boolean yInBounds = Math.abs(
                trgtPose.getY(MM) - currPose.getY(MM)
        ) < xyTolerance;

        double headingError = normalizeRadians(
                trgtPose.getHeading(RADIANS) - currPose.getHeading(RADIANS)
        );
        boolean hInBounds = Math.abs(headingError) < yawTolerance;

        if (xInBounds && yInBounds && hInBounds) {
            return InBounds.IN_BOUNDS;
        } else if (xInBounds && yInBounds) {
            return InBounds.IN_X_Y;
        } else if (hInBounds) {
            return InBounds.IN_HEADING;
        } else {
            return InBounds.NOT_IN_BOUNDS;
        }
    }

    public double calculateTargetHeading(Pose2D currPose, Pose2D trgtPose) {
        double xDelta = trgtPose.getX(MM) - currPose.getX(MM);
        double yDelta = trgtPose.getY(MM) - currPose.getY(MM);

        if (Math.abs(xDelta) > xyTolerance || Math.abs(yDelta) > xyTolerance) {
            return Math.atan2(yDelta, xDelta);
        } else {
            return currPose.getHeading(RADIANS);
        }
    }

    private double normalizeRadians(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}

class PIDLoop {
    private double previousError = 0;
    private double previousTime = 0;
    private double previousOutput = 0;
    private boolean hasPreviousSample = false;

    public void reset() {
        previousError = 0;
        previousTime = 0;
        previousOutput = 0;
        hasPreviousSample = false;
    }

    public double calculateAxisPID(
            double error,
            double pGain,
            double dGain,
            double accel,
            double currentTime
    ) {
        double p = error * pGain;
        double cycleTime = currentTime - previousTime;

        // Evita derivada inválida e o pico derivativo na primeira amostra.
        double d = 0;
        if (hasPreviousSample && cycleTime > 0) {
            d = dGain * (error - previousError) / cycleTime;
        }

        double output = p + d;
        double dV = Math.max(0, cycleTime) * accel;

        // Limita a aceleração (Slew Rate) para evitar solavancos.
        if ((output - previousOutput) > dV) {
            output = previousOutput + dV;
        } else if ((output - previousOutput) < -dV) {
            output = previousOutput - dV;
        }

        // Normalização para garantir potência entre -1.0 e 1.0.
        double max = Math.abs(output);
        if (max > 1.0) {
            output /= max;
        }

        previousOutput = output;
        previousError = error;
        previousTime = currentTime;
        hasPreviousSample = true;

        return output;
    }
}
