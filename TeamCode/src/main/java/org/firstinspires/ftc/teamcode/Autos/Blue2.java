package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** blue2: just follows the blue path (BluePaths.path1()), no shooting. */
@Autonomous(name = "blue2", group = "Autonomous")
public class Blue2 extends LinearOpMode {

    private Follower follower;

    @Override
    public void runOpMode() {
        // ---- INIT (robot still - Pinpoint calibrates) ----
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(BluePaths.start);
        follower.update();

        telemetry.addData("Status", "Initialized - place robot at start pose");
        telemetry.update();

        waitForStart();

        schedule(follow(follower, BluePaths.path1()));

        // ---- LOOP ----
        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", "%.1f", follower.pose().x());
            telemetry.addData("y", "%.1f", follower.pose().y());
            telemetry.addData("heading", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
    }
}
