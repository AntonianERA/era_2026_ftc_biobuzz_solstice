package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * BLUE side poses and paths, shared by blue1 and blue2 (copied from the visualizer).
 * Not named "Paths" so it doesn't clash with com.pedropathing.api.Paths.
 */
public class BluePaths {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start         = poseFactory.of(83.181, 133.1178, 90);
    public static final Pose path1         = poseFactory.of(133.9422, 41.8535, 180);
    public static final Pose path1Control1 = poseFactory.of(114.4782, 115.3818, 0);   // only X/Y matter

    public static Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}
