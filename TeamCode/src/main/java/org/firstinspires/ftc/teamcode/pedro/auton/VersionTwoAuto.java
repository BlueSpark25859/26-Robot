package org.firstinspires.ftc.teamcode.pedro.auton;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous(name = "1VersionTwoAuto", group = "Autonomous")
public class VersionTwoAuto extends LinearOpMode {


    private Follower follower;
    private Shooter shooter;
    private Intake intake;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(34.9744, 7.266, 90);
    private final Pose toShoot = poseFactory.of(35.11, 8.47, 62);
    private final Pose point2Start = poseFactory.of(36.9262, 11.1519, 0);
    private final Pose point2 = poseFactory.of(27, .1, 0);//Start of the intake route
    private final Pose point3 = poseFactory.of(.2, .0, 0); //Where the intake route should end
    private final Pose point4Start = poseFactory.of(5, 7.25, 0);
    private final Pose point4 = poseFactory.of(29.165, 37.1715, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower,toShoot()), //Go to shooting position
                waitMs(1500), //Wait for jittering to stop
                instant(() -> shooter.start()),
                waitMs(500),

                race(waitMs(2700), infinite(() -> { //Do non-stop shooting for 2.7s

                            if (shooter.isAtSpeed()) {
                                shooter.openGate();
                                intake.feed();

                            } else {
                                shooter.closeGate();
                                intake.stop();
                            }
                        })),

                instant(() -> shooter.stop()),
                instant(() -> intake.stop()),

                waitMs(600),

                follow(follower, path2()), //Go to intake starting position

                waitMs(1200),

                race( //While the robot is following the path, run the intake
                        follow(follower, path3()),
                        infinite(() -> intake.collect()),
                        waitMs(3000)//(If command takes longer than 3s the skip to next coomand)
                ),

                waitMs(1000),

                instant(() -> intake.stop()),

                follow(follower, path4()) //Next stage
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        follower.setPose(start); //Here is where the auto is going to start
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path toShoot() {
        return Paths.line(start, toShoot).constant(toShoot);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2).
                with(Constants.foresightConfig.maxPathSpeed.at(0.75)); //Move slower
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.20)); //Move slower
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }
}

