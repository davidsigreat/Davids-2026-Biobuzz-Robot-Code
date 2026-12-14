package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// Field poses for ThreeTipSoloAuto, in Pedro's coordinates: inches and degrees. The robot must really
// start at start, or the aiming will be off.
public class ThreeTipSoloPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.7, 6.25, 180);
    private final Pose point1 = poseFactory.of(56.3521, 18.035, 180);
    private final Pose path2Start = poseFactory.of(56.3521, 18.035, 180);
    private final Pose path2 = poseFactory.of(9.75, 6.25, 180);
    // Path 2 is the curve from path2Start through control (56.3727, 6.7659) to path2, split in half
    // (at t = 0.5) so each half can have its own top speed.
    private final Pose path2Mid = poseFactory.of(44.71187, 9.4542, 180);
    private final Pose path2FirstControl = poseFactory.of(56.3624, 12.40045, 0);
    private final Pose path2SecondControl = poseFactory.of(33.06135, 6.50795, 0);
    private final Pose point3 = poseFactory.of(56.718, 118.9789, 90);
    private final Pose point3Control1 = poseFactory.of(53.4919, 24.8539, 0);
    private final Pose point3Control2 = poseFactory.of(16.5712, 122.3646, 0);
    private final Pose point3Segment1Start = poseFactory.of(56.718, 118.9789, 180);
    private final Pose point3Segment1End = poseFactory.of(56.718, 118.9789, 90);
    private final Pose point3Segment3Start = poseFactory.of(56.718, 118.9789, 90);
    private final Pose point3Segment3End = poseFactory.of(56.718, 118.9789, 90);
    private final Pose point4Start = poseFactory.of(56.718, 118.9789, 90);
    private final Pose point4 = poseFactory.of(46.5, 126.75, 90);
    private final Pose point4Control1 = poseFactory.of(46.8336, 120.9427, 0);
    private final Pose point5Start = poseFactory.of(46.5, 126.75, 90);
    private final Pose point5 = poseFactory.of(46.5, 125, 90);
    private final Pose point6Start = poseFactory.of(46.5, 125, 90);
    private final Pose point6 = poseFactory.of(46.5, 126.75, 90);
    private final Pose point7Start = poseFactory.of(46.5, 126.75, 90);
    private final Pose point7 = poseFactory.of(57.7468, 118.5023, 90);
    private final Pose point7Control1 = poseFactory.of(45.0455, 121.2462, 0);
    private final Pose point8Start = poseFactory.of(57.7468, 118.5023, 90);
    private final Pose point8 = poseFactory.of(15.1519, 55.141, 90);
    private final Pose point8Control1 = poseFactory.of(22.8927, 123.3082, 0);
    private final Pose point8Control2 = poseFactory.of(51.1598, 64.3753, 0);
    private final Pose point9Start = poseFactory.of(15.1519, 55.141, 90);
    private final Pose point9 = poseFactory.of(7.8505, 86.5, 90);
    private final Pose point9Control1 = poseFactory.of(6.9749, 64.9602, 0);
    private final Pose point9Control2 = poseFactory.of(8.582, 73.946, 0);
    private final Pose point10 = poseFactory.of(54.2719, 14.577, -170.7932);
    private final Pose point10Control1 = poseFactory.of(7.2036, 35.6597, 0);
    private final Pose point10Control2 = poseFactory.of(39.5858, 74.1153, 0);
    private final Pose point10Control3 = poseFactory.of(30.6085, 10.7415, 0);
    private final Pose point10Segment1Start = poseFactory.of(54.2719, 14.577, 90);
    private final Pose point10Segment1End = poseFactory.of(54.2719, 14.577, 90);
    private final Pose point11Start = poseFactory.of(54.2719, 14.577, 180);
    private final Pose point11 = poseFactory.of(16.75, 46.87, 180);
    private final Pose point11Control1 = poseFactory.of(30.153, 14.738, 0);
    private final Pose point11Control2 = poseFactory.of(31.7499, 51.8021, 0);
    private final Pose point12Start = poseFactory.of(16.75, 46.87, 180);
    private final Pose point12 = poseFactory.of(17.25, 46.87, 180);
    private final Pose point13Start = poseFactory.of(17.25, 46.87, 180);
    private final Pose point13 = poseFactory.of(16.75, 46.87, 180);
    private final Pose point14 = poseFactory.of(56.1307, 18.0864, -173.8344);
    private final Pose point14Control1 = poseFactory.of(36.1149, 48.9239, 0);
    private final Pose point14Control2 = poseFactory.of(29.1659, 15.1735, 0);
    private final Pose point15 = poseFactory.of(12.6363, 98.6369, 92.6325);
    private final Pose point15Control1 = poseFactory.of(27.6152, 10.4827, 0);
    private final Pose point15Control2 = poseFactory.of(14.1206, 66.3538, 0);

    public Pose start() {
        return start;
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    // The first half of the curve into the corner, at full speed. Heading stays at 180.
    public Path path2FirstHalf() {
        return Paths.curve(path2Start, path2FirstControl, path2Mid).linear(path2Start, path2Mid);
    }

    // The second half of the curve into the corner, at reduced speed.
    public Path path2SecondHalf() {
        return Paths.curve(path2Mid, path2SecondControl, path2).linear(path2Mid, path2)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SOLO_CORNER_SPEED));
    }

    public Path path3() {
        return Paths.curve(path2, point3Control1, point3Control2, point3).heading(Interpolator.piecewise()
                .until(0.3867, Interpolator.linear(point3Segment1Start, point3Segment1End))
                .until(0.7185, Interpolator.tangent)
                .until(1, Interpolator.linear(point3Segment3Start, point3Segment3End)));
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8Control2, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.curve(point9Start, point9Control1, point9Control2, point9).linear(point9Start, point9)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.THREE_TIP_SOLO_PATH9_SPEED));
    }

    public Path path10() {
        return Paths.curve(point9, point10Control1, point10Control2, point10Control3, point10).heading(Interpolator.piecewise()
                .until(0.1756, Interpolator.linear(point10Segment1Start, point10Segment1End))
                .until(1, Interpolator.tangent.reverse()));
    }

    public Path path11() {
        return Paths.curve(point11Start, point11Control1, point11Control2, point11).linear(point11Start, point11);
    }

    public Path path12() {
        return Paths.line(point12Start, point12).linear(point12Start, point12)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SOLO_WALL_INTAKE_SPEED));
    }

    public Path path13() {
        return Paths.line(point13Start, point13).linear(point13Start, point13)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SOLO_WALL_INTAKE_SPEED));
    }

    public Path path14() {
        return Paths.curve(point13, point14Control1, point14Control2, point14).reverseTangent();
    }

    public Path path15() {
        return Paths.curve(point14, point15Control1, point15Control2, point15).tangent();
    }
}
