package org.firstinspires.ftc.teamcode.pedro.auton;


import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class SimpleAuto extends OpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(34.97, 8.26, 90);
    private final Pose park = p.of(36.93, 11.15, 50);

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose); //Set robot start pose to where the robot is currently
    }
    @Override
    public void start() {
        schedule(follow(follower, park())); //Call the path to follow
    }
    @Override
    public void loop() {
        follower.update();

        // Execute Ivy commands
        Scheduler.execute();

        // Display robot position
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());

        telemetry.addData("Heading",Math.toDegrees(follower.pose().heading()));

        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Busy", follower.isBusy());

        telemetry.update();
    }

    private Path park() {
        return line(startPose, park); //Use constant for not moving the angle
    }
}