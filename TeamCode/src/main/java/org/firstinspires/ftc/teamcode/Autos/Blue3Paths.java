package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * blue3 poses and path (copied from the visualizer).
 * Not named "Paths" so it doesn't clash with com.pedropathing.api.Paths.
 */
public class Blue3Paths {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start         = poseFactory.of(79.4824, 9.7234, 90);
    public static final Pose path1         = poseFactory.of(129.4593, 26.9096, 180);
    public static final Pose path1Control1 = poseFactory.of(68.799, 49.6047, 0);   // only X/Y matter

    public static Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}
