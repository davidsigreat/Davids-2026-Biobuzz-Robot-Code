package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// Field poses for AssetsComplimentaryAuto, in Pedro's coordinates: inches and degrees. The robot must
// really start at start, or the aiming will be off.
public class AssetsComplimentaryPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(37, 132, -90);
    private final Pose path1 = poseFactory.of(54.92, 119.56, -270);
    private final Pose path1Control1 = poseFactory.of(35.731, 113.5642, 0);
    private final Pose path1Segment1Start = poseFactory.of(54.92, 119.56, -90);
    private final Pose path1Segment1End = poseFactory.of(54.92, 119.56, -90);
    private final Pose path1Segment2Start = poseFactory.of(54.92, 119.56, -90);
    private final Pose path1Segment2End = poseFactory.of(54.92, 119.56, 90);
    private final Pose point2Start = poseFactory.of(54.92, 119.56, 90);
    private final Pose point2 = poseFactory.of(46.5, 124, 90);
    private final Pose point2Control1 = poseFactory.of(45.568, 117.9231, 0);
    private final Pose point3Start = poseFactory.of(46.5, 124, 90);
    private final Pose point3 = poseFactory.of(46.5, 123, 90);
    private final Pose point4Start = poseFactory.of(46.5, 123, 90);
    private final Pose point4 = poseFactory.of(46.5, 124, 90);
    private final Pose point5Start = poseFactory.of(46.5, 124, 90);
    private final Pose point5 = poseFactory.of(54.92, 119.56, 90);
    private final Pose point5Control1 = poseFactory.of(48.3896, 116.2115, 0);
    private final Pose point6Start = poseFactory.of(54.92, 119.56, 90);
    private final Pose point6 = poseFactory.of(14, 117.5, 0);

    public Pose start() {
        return start;
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).heading(Interpolator.piecewise()
                .until(0.1716, Interpolator.linear(path1Segment1Start, path1Segment1End))
                .until(1, Interpolator.linear(path1Segment2Start, path1Segment2End)));
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.ASSETS_COMPLIMENTARY_INTAKE_SPEED));
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.ASSETS_COMPLIMENTARY_INTAKE_SPEED));
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.ASSETS_COMPLIMENTARY_INTAKE_SPEED));
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.ASSETS_COMPLIMENTARY_INTAKE_SPEED));
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }
}
