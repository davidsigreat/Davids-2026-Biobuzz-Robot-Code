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
import org.firstinspires.ftc.teamcode.RobotConstants;

public class Constants {
    // Replace with the Mecanum Tuner output (directions below are a starting guess)
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(RobotConstants.FRONT_LEFT_NAME);
        c.frontRightName.set(RobotConstants.FRONT_RIGHT_NAME);
        c.backLeftName.set(RobotConstants.BACK_LEFT_NAME);
        c.backRightName.set(RobotConstants.BACK_RIGHT_NAME);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        //c.manualBrakeMode.set(true);
    });



    public static PinpointConfig localizerConfig = new PinpointConfig(
        c -> {
            c.name.set(RobotConstants.PINPOINT_NAME);
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            // goBILDA convention: xPodOffset = sideways distance of the X (forward) pod, left +;
            // yPodOffset = forward distance of the Y (strafe) pod, forward +.
            c.xPodOffset.set(-4.471457); // X pod is 4.47" right of center
            c.yPodOffset.set(1.738704);  // Y pod is 1.74" forward of center
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        }
    );

    // Replace with the Foresight Tuner output. Until then create() throws "Config variable has not been set".
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.45104162983654184);
                Controller secondaryTranslationalForward = Controller.proportional(0.16664783017028714);
                Controller primaryTranslationalLateral = Controller.proportional(0.3931237309691334);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1452487141335399);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012835171382033436));
                c.brake.set(Controller.proportionalFeedforward(0.01090989567472842));

                c.headingFeedback.set(Controller.proportional(6.226642448227112));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06839295401283962, 0.00432221958954681));

                c.linearBrakeCoefficients.set(Matrix.diag(0.134116353734652, 0.10930203207568102));
                c.quadraticBrakeCoefficients.set(Matrix.diag(5.053446428047473E-4, 0.0010867769473742058));

                c.maxAchievableForwardVelocity.set(80.00);
                c.maxAchievableStrafeVelocity.set(60.5);
                c.naturalForwardDeceleration.set(37.75);
                c.naturalStrafeDeceleration.set(73.50);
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
