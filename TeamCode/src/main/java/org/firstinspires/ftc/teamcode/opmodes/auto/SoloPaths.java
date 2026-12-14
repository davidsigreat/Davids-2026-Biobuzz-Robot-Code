package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// Field poses for SoloAuto, in Pedro's coordinates: inches and degrees. The robot must really start at
// start, or the aiming will be off.
public class SoloPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.7, 6.25, 180);
    private final Pose point1 = poseFactory.of(54.7036, 14.5548, 180);
    private final Pose path2Start = poseFactory.of(54.7036, 14.5548, 180);
    private final Pose path2 = poseFactory.of(9.75, 6.25, 180);
    private final Pose path2Control1 = poseFactory.of(56.3727, 6.7659, 0);
    // Path 2 split in half (at t = 0.5 of its curve), so each half can have its own top speed.
    private final Pose path2Mid = poseFactory.of(44.29975, 8.58415, 180);
    private final Pose path2FirstControl = poseFactory.of(55.53815, 10.66035, 0);
    private final Pose path2SecondControl = poseFactory.of(33.06135, 6.50795, 0);
    private final Pose point3 = poseFactory.of(46.43, 118, 90);
    private final Pose point3Control1 = poseFactory.of(53.4919, 24.8539, 0);
    private final Pose point3Control2 = poseFactory.of(20.0514, 118.1516, 0);
    private final Pose point3Segment1Start = poseFactory.of(46.43, 118, 180);
    private final Pose point3Segment1End = poseFactory.of(46.43, 118, 90);
    private final Pose point3Segment3Start = poseFactory.of(46.43, 118, 90);
    private final Pose point3Segment3End = poseFactory.of(46.43, 118, 90);
    private final Pose point4Start = poseFactory.of(46.43, 118, 90);
    private final Pose point4 = poseFactory.of(46.5, 126.75, 90);
    private final Pose point5Start = poseFactory.of(46.5, 126.75, 90);
    private final Pose point5 = poseFactory.of(46.5, 125, 90);
    private final Pose point6Start = poseFactory.of(46.5, 125, 90);
    private final Pose point6 = poseFactory.of(46.5, 126.75, 90);
    private final Pose point7 = poseFactory.of(22.6, 46.87, 180);
    private final Pose point7Control1 = poseFactory.of(24.9075, 127.8875, 0);
    private final Pose point7Control2 = poseFactory.of(46.031, 47.3404, 0);
    private final Pose point7Segment1Start = poseFactory.of(22.6, 46.87, 90);
    private final Pose point7Segment1End = poseFactory.of(22.6, 46.87, 90);
    private final Pose point7Segment2Start = poseFactory.of(22.6, 46.87, 90);
    private final Pose point7Segment2End = poseFactory.of(22.6, 46.87, 180);
    private final Pose point8Start = poseFactory.of(22.6, 46.87, 180);
    private final Pose point8 = poseFactory.of(16.5, 46.87, 180);
    private final Pose point9Start = poseFactory.of(16.5, 46.87, 180);
    private final Pose point9 = poseFactory.of(17.5, 46.87, 180);
    private final Pose point10Start = poseFactory.of(17.5, 46.87, 180);
    private final Pose point10 = poseFactory.of(16.5, 46.87, 180);
    private final Pose point11 = poseFactory.of(46.6629, 120.7558, 175.0028);
    private final Pose point11Control1 = poseFactory.of(51.6845, 44.5277, 0);
    private final Pose point11Control2 = poseFactory.of(22.3885, 122.8783, 0);
    private final Pose point12Start = poseFactory.of(46.6629, 120.7558, -170);
    private final Pose point12 = poseFactory.of(11.9036, 118.7858, 0);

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
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7Control2, point7).heading(Interpolator.piecewise()
                .until(0.7185, Interpolator.linear(point7Segment1Start, point7Segment1End))
                .until(1, Interpolator.linear(point7Segment2Start, point7Segment2End)));
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SOLO_WALL_INTAKE_SPEED));
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SOLO_WALL_INTAKE_SPEED));
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SOLO_WALL_INTAKE_SPEED));
    }

    public Path path11() {
        return Paths.curve(point10, point11Control1, point11Control2, point11).reverseTangent();
    }

    public Path path12() {
        return Paths.line(point12Start, point12).linear(point12Start, point12);
    }
}
