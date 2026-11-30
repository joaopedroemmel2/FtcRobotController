package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3.0.1 configuration for this Quickstart robot.
 *
 * The motor names/directions and Pinpoint offsets start from the existing
 * Quickstart MecanumDrive.java. Run AutoTune and replace the provisional
 * values before enabling a match autonomous.
 */
public final class Constants {
    private Constants() { }

    // These remain false until each corresponding AutoTune output is copied here.
    public static boolean MECANUM_TUNED = false;
    public static boolean PINPOINT_TUNED = false;
    public static boolean FORESIGHT_TUNED = false;

    // Mechanical reference data supplied for this robot. Pedro's Mecanum +
    // Pinpoint configs do not consume these fields directly; they are kept here
    // for field-clearance calculations and later motion constraints.
    public static final double ROBOT_MASS_MIN_KG = 12.0;
    public static final double ROBOT_MASS_MAX_KG = 16.0;
    public static final double ROBOT_LENGTH_RETRACTED_MM = 451.0;
    public static final double ROBOT_LENGTH_EXTENDED_MM = 563.0;
    public static final double ROBOT_WIDTH_MM = 409.6;
    public static final double DISTANCE_BETWEEN_WHEELS_MM = 231.0;
    public static final double DISTANCE_BETWEEN_AXLES_MM = 90.5;
    public static final double DRIVE_WHEEL_DIAMETER_MM = 104.0;
    public static final double DRIVE_REDUCTION = 5.0;
    public static final double INTAKE_REDUCTION = 5.0;
    public static final double OUTTAKE_REDUCTION = 1.0;

    public static boolean isAutonomousReady() {
        return MECANUM_TUNED && PINPOINT_TUNED && FORESIGHT_TUNED;
    }

    /**
     * Physical front-left is HardwareMap "LBMotor" and physical back-left is
     * HardwareMap "LFMotor" (the cross-labeling already documented in the project).
     */
    public static final MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("LBMotor");
        c.frontRightName.set("RFMotor");
        c.backLeftName.set("LFMotor");
        c.backRightName.set("RBMotor");

        // Initial directions copied from Quickstart MecanumDrive.java.
        // MecanumTuner must confirm these physically before MECANUM_TUNED=true.
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);
    });

    /**
     * Pinpoint offsets measured from the robot's geometric center (tracking point).
     * Measurements were supplied from an underside view. The user clarified that
     * BOTH pods are behind the geometric center along the robot's longitudinal axis.
     * Positions used for the offset calculation:
     *   X/forward pod: lateral coordinate Y = -151.650 mm
     *   Y/strafe pod: longitudinal coordinate X = -81.300 mm (behind center)
     *
     * Pinpoint does NOT use the coordinate along each pod's rolling direction:
     * xPodOffset is the lateral coordinate of the forward pod (-151.650 mm),
     * yPodOffset is the forward coordinate of the strafe pod (-81.300 mm).
     * The lateral sign still needs verification against the robot's left/right
     * convention with Pinpoint AutoTune. Pedro stores these values in inches below.
     * Encoder directions and pod type also require physical confirmation, so
     * PINPOINT_TUNED stays false.
     */
    public static final double PINPOINT_X_OFFSET_MM = -151.650;
    public static final double PINPOINT_Y_OFFSET_MM = -81.300;

    public static final PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(PINPOINT_X_OFFSET_MM / 25.4);
        c.yPodOffset.set(PINPOINT_Y_OFFSET_MM / 25.4);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.encoderResolutionUnit.set(DistanceUnit.INCH);
    });

    /**
     * Bootstrap values only. They satisfy ForesightConfig's required fields so
     * the project can construct the Follower and expose AutoTune. They are NOT
     * tuned to this robot. The autonomous classes remain locked until the real
     * Foresight output is pasted here and FORESIGHT_TUNED is set true.
     */
    public static final ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller forwardPrimary = Controller.proportional(0.15);
        Controller forwardSecondary = Controller.proportional(0.05);
        Controller strafePrimary = Controller.proportional(0.15);
        Controller strafeSecondary = Controller.proportional(0.05);

        c.forwardTranslational.set(Controller.piecewise(forwardSecondary).put(2.5, forwardPrimary));
        c.strafeTranslational.set(Controller.piecewise(strafeSecondary).put(2.5, strafePrimary));
        c.coast.set(Controller.proportionalFeedforward(0.01));
        c.brake.set(Controller.proportionalFeedforward(0.02));
        c.headingFeedback.set(Controller.proportional(2.0));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05, 0.005));
        c.linearBrakeCoefficients.set(Matrix.diag(0.10, 0.10));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));

        // Conservative bootstrap limits in inches/s and inches/s^2, not final values.
        c.maxAchievableForwardVelocity.set(24.0);
        c.maxAchievableStrafeVelocity.set(18.0);
        c.naturalForwardDeceleration.set(24.0);
        c.naturalStrafeDeceleration.set(18.0);
    });

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
