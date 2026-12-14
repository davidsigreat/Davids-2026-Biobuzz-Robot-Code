package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// Field poses for TwoHalfTipSoloAuto, in Pedro's coordinates: inches and degrees. The robot must really
// start at start, or the aiming will be off.
public class TwoHalfTipSoloPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.7, 6.25, 180);
    private final Pose point1 = poseFactory.of(54.7036, 14.5548, 180);
    private final Pose path2Start = poseFactory.of(54.7036, 14.5548, 180);
    private final Pose path2 = poseFactory.of(9.75, 6.25, 180);
    // Path 2 is the curve from path2Start through control (56.3727, 6.7659) to path2, split in half
    // (at t = 0.5) so each half can have its own top speed.
    private final Pose path2Mid = poseFactory.of(44.29975, 8.58415, 180);
    private final Pose path2FirstControl = poseFactory.of(55.53815, 10.66035, 0);
    private final Pose path2SecondControl = poseFactory.of(33.06135, 6.50795, 0);
    private final Pose point3 = poseFactory.of(54.1232, 119.4654, 90);
    private final Pose point3Control1 = poseFactory.of(53.4919, 24.8539, 0);
    private final Pose point3Control2 = poseFactory.of(16.5712, 122.3646, 0);
    private final Pose point3Segment1Start = poseFactory.of(54.1232, 119.4654, 180);
    private final Pose point3Segment1End = poseFactory.of(54.1232, 119.4654, 90);
    private final Pose point3Segment3Start = poseFactory.of(54.1232, 119.4654, 90);
    private final Pose point3Segment3End = poseFactory.of(54.1232, 119.4654, 90);
    private final Pose point4Start = poseFactory.of(54.1232, 119.4654, 90);
    private final Pose point4 = poseFactory.of(46.5, 126.75, 90);
    private final Pose point4Control1 = poseFactory.of(46.8336, 120.9427, 0);
    private final Pose point5Start = poseFactory.of(46.5, 126.75, 90);
    private final Pose point5 = poseFactory.of(46.5, 125, 90);
    private final Pose point6Start = poseFactory.of(46.5, 125, 90);
    private final Pose point6 = poseFactory.of(46.5, 126.75, 90);
    private final Pose point7Start = poseFactory.of(46.5, 126.75, 90);
    private final Pose point7 = poseFactory.of(53.5303, 119.4754, 90);
    private final Pose point7Control1 = poseFactory.of(45.0455, 121.2462, 0);
    private final Pose point8 = poseFactory.of(22.6, 46.87, 180);
    private final Pose point8Control1 = poseFactory.of(22.8927, 123.3082, 0);
    private final Pose point8Control2 = poseFactory.of(46.031, 47.3404, 0);
    private final Pose point8Segment1Start = poseFactory.of(22.6, 46.87, 90);
    private final Pose point8Segment1End = poseFactory.of(22.6, 46.87, 90);
    private final Pose point8Segment2Start = poseFactory.of(22.6, 46.87, 90);
    private final Pose point8Segment2End = poseFactory.of(22.6, 46.87, 180);
    private final Pose point9Start = poseFactory.of(22.6, 46.87, 180);
    private final Pose point9 = poseFactory.of(16.25, 46.87, 180);
    private final Pose point10Start = poseFactory.of(16.25, 46.87, 180);
    private final Pose point10 = poseFactory.of(17.25, 46.87, 180);
    private final Pose point11Start = poseFactory.of(17.25, 46.87, 180);
    private final Pose point11 = poseFactory.of(16.25, 46.87, 180);
    private final Pose point12 = poseFactory.of(55.6384, 17.0807, -175.8791);
    private final Pose point12Control1 = poseFactory.of(36.1149, 48.9239, 0);
    private final Pose point12Control2 = poseFactory.of(29.1659, 15.1735, 0);
    private final Pose point13 = poseFactory.of(8.9729, 99.3696, 99.9683);
    private final Pose point13Control1 = poseFactory.of(27.6152, 10.4827, 0);
    private final Pose point13Control2 = poseFactory.of(11.5563, 84.671, 0);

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
        return Paths.curve(point7, point8Control1, point8Control2, point8).heading(Interpolator.piecewise()
                .until(0.7185, Interpolator.linear(point8Segment1Start, point8Segment1End))
                .until(1, Interpolator.linear(point8Segment2Start, point8Segment2End)));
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
        return Paths.line(point11Start, point11).linear(point11Start, point11)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SOLO_WALL_INTAKE_SPEED));
    }

    public Path path12() {
        return Paths.curve(point11, point12Control1, point12Control2, point12).reverseTangent();
    }

    public Path path13() {
        return Paths.curve(point12, point13Control1, point13Control2, point13).tangent();
    }
}
