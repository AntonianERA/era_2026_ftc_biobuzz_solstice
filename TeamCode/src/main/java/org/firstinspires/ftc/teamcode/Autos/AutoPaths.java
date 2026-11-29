package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Poses and paths shared by the Pedro autos (copied from the visualizer).
 * Not named "Paths" so it doesn't clash with com.pedropathing.api.Paths.
 */
public class AutoPaths {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start         = poseFactory.of(56, 8, 90);
    public static final Pose path1         = poseFactory.of(8.7015, 96.7584, 90);
    public static final Pose path1Control1 = poseFactory.of(13.6901, 19.9867, 0);   // only X/Y matter

    public static Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}
