package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * RED side poses and paths, shared by red1 and red2 (copied from the visualizer).
 * Not named "Paths" so it doesn't clash with com.pedropathing.api.Paths.
 */
public class AutoPaths {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start         = poseFactory.of(57.2903, 9.4709, 270);
    public static final Pose path1         = poseFactory.of(13.1234, 95.1963, 0);
    public static final Pose path1Control1 = poseFactory.of(14.7073, 21.5854, 0);   // only X/Y matter

    public static Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}
