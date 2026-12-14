package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// Field poses for TwoTipParkAuto, in Pedro's coordinates: inches and degrees. The robot must really
// start at start, or the aiming will be off.
public class TwoTipParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(39, 6, 180);
    private final Pose point1 = poseFactory.of(39.04, 14.9968, 180);
    private final Pose point2Start = poseFactory.of(39.04, 14.9968, 180);
    private final Pose point2 = poseFactory.of(9.3521, 6, 180);
    private final Pose point2Control1 = poseFactory.of(34.2788, 5.9946, 0);
    private final Pose point3Start = poseFactory.of(9.3521, 6, 180);
    private final Pose point3 = poseFactory.of(16.777, 6, 180);
    private final Pose point4Start = poseFactory.of(16.777, 6, 180);
    private final Pose point4 = poseFactory.of(9.4589, 6, 180);
    private final Pose point5Start = poseFactory.of(9.4589, 6, 180);
    private final Pose point5 = poseFactory.of(46.4496, 117.6, 90);
    private final Pose point5Control1 = poseFactory.of(52.6054, 6, 0);
    private final Pose point5Control2 = poseFactory.of(11.658, 97.9479, 0);
    private final Pose point6Start = poseFactory.of(46.4496, 117.6, 90);
    private final Pose point6 = poseFactory.of(46.45, 127.37, 90);
    private final Pose point7Start = poseFactory.of(46.45, 127.37, 90);
    private final Pose point7 = poseFactory.of(7.0063, 68.7351, -90);
    private final Pose point7Control1 = poseFactory.of(41.2105, 116.151, 0);
    private final Pose point7Control2 = poseFactory.of(22.3815, 126.0043, 0);
    private final Pose point7Control3 = poseFactory.of(46.8118, 79.2913, 0);
    private final Pose point8 = poseFactory.of(7.0979, 99.05, -90.1731);

    public Pose start() {
        return start;
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.TWO_TIP_PARK_PATH2_SPEED));
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5Control2, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.TWO_TIP_PARK_PATH6_SPEED));
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7Control2, point7Control3, point7)
                .linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).reverseTangent();
    }
}
