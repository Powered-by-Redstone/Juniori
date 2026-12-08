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

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.533670374315265);
        c.yPodOffset.set(-3.9381656191584775);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.CM);
        c.offsetUnits.set(DistanceUnit.CM);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.05770231782423048);
                Controller secondaryTranslationalForward = Controller.proportional(0.02131946460172453);
                Controller primaryTranslationalLateral = Controller.proportional(0.07998905215097937);
                Controller secondaryTranslationalLateral = Controller.proportional(0.029553817422949324);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.0065030283256071394));
                c.brake.set(Controller.proportionalFeedforward(0.005527574076766069));

                c.headingFeedback.set(Controller.proportional(1.1730707114654055));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05813283996977821, 0.0038882356601498335));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06868817636417007, 0.04897005591744624));
                c.quadraticBrakeCoefficients.set(Matrix.diag(5.460945448458177E-4, 7.85318172348729E-4));

                c.maxAchievableForwardVelocity.set(125.66051379807443);
                c.maxAchievableStrafeVelocity.set(108.07878789486787);
                c.naturalForwardDeceleration.set(54.55285375962647);
                c.naturalStrafeDeceleration.set(67.71385483180138);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}