package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Outtake;
import org.firstinspires.ftc.teamcode.mechanisms.ShootSequence;
import org.firstinspires.ftc.teamcode.mechanisms.Flower;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** blue1: shoots the preloads from the blue start pose, then follows BluePaths.path1(). */
@Autonomous(name = "blue1", group = "Autonomous")
public class Blue1 extends LinearOpMode {

    // true = both balls (same as TeleOp right trigger), false = one ball (left trigger)
    private static final boolean SHOOT_BOTH_BALLS = true;

    private Follower follower;
    private Flower flower;
    private Intake intake;
    private Outtake outtake;
    private ShootSequence shooter;

    @Override
    public void runOpMode() {
        // ---- INIT (robot still - Pinpoint calibrates) ----
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(BluePaths.start);
        follower.update();

        flower = new Flower(hardwareMap);
        flower.up();   // flower stays UP for the whole auto

        intake  = new Intake(hardwareMap);
        outtake = new Outtake(hardwareMap);
        shooter = new ShootSequence(outtake, intake);
        outtake.resetKicker();

        telemetry.addData("Status", "Initialized - place robot at start pose");
        telemetry.update();

        waitForStart();
        flower.up();   // re-command after start; servo holds it there

        // ---- STEP 1: SHOOT (robot stays parked at the start pose) ----
        if (SHOOT_BOTH_BALLS) {
            shooter.shootDouble();
        } else {
            shooter.shootOnce();
        }
        while (opModeIsActive() && shooter.isRunning()) {
            shooter.update();
            follower.update();   // keep odometry current while we wait
            telemetry.addData("Step", "Shooting");
            shooter.addTelemetry(telemetry);
            outtake.addTelemetry(telemetry);
            telemetry.update();
        }
        shooter.cancel();        // make sure shooter, kicker and intake are off

        // ---- STEP 2: FOLLOW THE PATH ----
        schedule(follow(follower, BluePaths.path1()));

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("Step", "Following path");
            telemetry.addData("x", "%.1f", follower.pose().x());
            telemetry.addData("y", "%.1f", follower.pose().y());
            telemetry.addData("heading", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
    }
}
