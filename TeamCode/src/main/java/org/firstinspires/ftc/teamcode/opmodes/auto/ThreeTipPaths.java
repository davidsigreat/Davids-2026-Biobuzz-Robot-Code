package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// Field poses for ThreeTipAuto, in Pedro's coordinates: inches and degrees. The robot must really
// start at start, or the aiming will be off.
public class ThreeTipPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(39, 6, 180);
    private final Pose point1 = poseFactory.of(39.04, 14.9968, 180);
    private final Pose point2Start = poseFactory.of(39.04, 14.9968, 180);
    private final Pose point2 = poseFactory.of(9.3521, 6, 180);
    private final Pose point2Control1 = poseFactory.of(34.2788, 5.9946, 0);
    private final Pose point3Start = poseFactory.of(9.3521, 6, 180);
    private final Pose point3 = poseFactory.of(9.4589, 6, 180);
    private final Pose point4Start = poseFactory.of(9.4589, 6, 180);
    private final Pose point4 = poseFactory.of(22.8598, 26.243, 80);
    private final Pose point5 = poseFactory.of(37.4742, 116.6841, 80.8209);
    private final Pose point6Start = poseFactory.of(37.4742, 116.6841, 90);
    private final Pose point6 = poseFactory.of(46.45, 127.37, 90);
    private final Pose point6Control1 = poseFactory.of(47.6446, 119.2118, 0);
    private final Pose point7Start = poseFactory.of(46.45, 127.37, 90);
    private final Pose point7 = poseFactory.of(6.55, 111.0477, -90);
    private final Pose point7Control1 = poseFactory.of(10.9872, 126.2255, 0);
    private final Pose point8Start = poseFactory.of(6.55, 111.0477, -90);
    private final Pose point8 = poseFactory.of(6.55, 104.2704, -90);
    private final Pose point9Start = poseFactory.of(6.55, 104.2704, -90);
    private final Pose point9 = poseFactory.of(6.5958, 104.362, -90);
    private final Pose point10 = poseFactory.of(38.8782, 23.8581, -225);
    private final Pose point10Control1 = poseFactory.of(51.4135, 129.6206, 0);
    private final Pose point10Control2 = poseFactory.of(16.9047, 53.3361, 0);
    private final Pose point10Segment1Start = poseFactory.of(38.8782, 23.8581, -90);
    private final Pose point10Segment1End = poseFactory.of(38.8782, 23.8581, -90);
    private final Pose point10Segment2Start = poseFactory.of(38.8782, 23.8581, -90);
    private final Pose point10Segment2End = poseFactory.of(38.8782, 23.8581, -90);
    private final Pose point10Segment3Start = poseFactory.of(38.8782, 23.8581, -90);
    private final Pose point10Segment3End = poseFactory.of(38.8782, 23.8581, -225);
    private final Pose point11Start = poseFactory.of(38.8782, 23.8581, -225);
    private final Pose point11 = poseFactory.of(15.1261, 46.9164, 180);
    private final Pose point11Control1 = poseFactory.of(26.1294, 48.1685, 0);
    private final Pose point12Start = poseFactory.of(15.1261, 46.9164, 180);
    private final Pose point12 = poseFactory.of(40.5267, 21.9348, -225);
    private final Pose point13 = poseFactory.of(6.64, 101.8892, 90);
    private final Pose point13Control1 = poseFactory.of(20.8031, 49.8953, 0);
    private final Pose point13Control2 = poseFactory.of(6.0821, 72.6015, 0);
    private final Pose point13Segment2Start = poseFactory.of(6.64, 101.8892, 101.5959);
    private final Pose point13Segment2End = poseFactory.of(6.64, 101.8892, 90);

    public Pose start() {
        return start;
    }

    // Where each shooting step happens: the ends of paths 1, 5, 6, 10 and 12.
    public Pose volley1Pose() {
        return point1;
    }

    public Pose volley2Pose() {
        return point5;
    }

    public Pose burstPose() {
        return point6;
    }

    public Pose volley3Pose() {
        return point10;
    }

    public Pose volley4Pose() {
        return point12;
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.THREE_TIP_PATH2_SPEED));
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.THREE_TIP_PATH6_SPEED));
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.curve(point9, point10Control1, point10Control2, point10).heading(Interpolator.piecewise()
                .until(0.3066, Interpolator.linear(point10Segment1Start, point10Segment1End))
                .until(0.778, Interpolator.linear(point10Segment2Start, point10Segment2End))
                .until(1, Interpolator.linear(point10Segment3Start, point10Segment3End)));
    }

    public Path path11() {
        return Paths.curve(point11Start, point11Control1, point11).linear(point11Start, point11);
    }

    public Path path12() {
        return Paths.line(point12Start, point12).linear(point12Start, point12);
    }

    public Path path13() {
        return Paths.curve(point12, point13Control1, point13Control2, point13).heading(Interpolator.piecewise()
                .until(0.7941, Interpolator.tangent)
                .until(1, Interpolator.linear(point13Segment2Start, point13Segment2End)));
    }
}
