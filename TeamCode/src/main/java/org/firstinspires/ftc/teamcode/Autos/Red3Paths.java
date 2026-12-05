package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * red3 poses and path (copied from the visualizer).
 * Not named "Paths" so it doesn't clash with com.pedropathing.api.Paths.
 */
public class Red3Paths {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start         = poseFactory.of(60.1083, 133.2617, 270);
    public static final Pose path1         = poseFactory.of(9.3771, 114.5577, 0);
    public static final Pose path1Control1 = poseFactory.of(67.391, 86.8718, 0);   // only X/Y matter

    public static Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}
