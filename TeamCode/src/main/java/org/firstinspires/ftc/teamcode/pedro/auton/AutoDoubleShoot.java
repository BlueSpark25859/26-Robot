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
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous(name = "1AutoDoubleShoot")
public class AutoDoubleShoot extends LinearOpMode {

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private DriveTrain driveTrain;


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(34.9744, 8.266, 90);
    private final Pose toShoot = poseFactory.of(36.0326, 10.9663, 63);
    private final Pose point2Start = poseFactory.of(37.7326, 12.9663, 0);
    private final Pose point2 = poseFactory.of(5, 13.1052, 90);
    private final Pose point2Control1 = poseFactory.of(21.8016, 22.3118, 0);
    private final Pose point3Start = poseFactory.of(5, 13.1052, 90);
    private final Pose point3 = poseFactory.of(5, 6.3431, 90);
    private final Pose point4Start = poseFactory.of(5, 6.3431, 90);
    private final Pose point4 = poseFactory.of(15, 36.7292, 180);
    private final Pose point5 = poseFactory.of(13, 83.5047, 180);
    private final Pose point6Start = poseFactory.of(13, 83.5047, 180);
    private final Pose point6 = poseFactory.of(9.82, 120, 270);
    private final Pose point7Start = poseFactory.of(9.82, 120, 270);
    private final Pose point7 = poseFactory.of(8, 123, 310);
    private final Pose point8Start = poseFactory.of(8, 123, 300);
    private final Pose point8 = poseFactory.of(8, 110, 0);
    private final Pose point9Start = poseFactory.of(8, 110, 0);
    private final Pose point9 = poseFactory.of(0, 110, 0);
    public Command autoRoutine() {
        return sequential(
                follow(follower, toShoot()),
                waitMs(800), //Wait for jittering to stop
                instant(() -> shooter.start()),
                instant(() -> shooter.openGate()),
                waitMs(800),
                race(waitMs(5500), infinite(() -> { //Do non-stop shooting for 5.5s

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
                follow(follower, path2()),
                waitMs(800),
                race( //While the robot is following the path, run the intake
                        follow(follower, path3()),
                        infinite(() -> intake.collect()),
                        waitMs(2700)//(If command takes longer than 3s the skip to next coomand)
                ),
                instant(() -> intake.stop()),
                follow(follower, path4()),
                follow(follower, path5()),
                race(follow(follower, path6()), waitMs(1000)),
                race(follow(follower, path7()), waitMs(1000)),
                waitMs(800), //Wait for jittering to stop
                instant(() -> shooter.start()),
                waitMs(500),
                race(waitMs(3800), infinite(() -> { //Do non-stop shooting for 3.8s
                        shooter.openGate();
                        intake.feed();
                })),
                instant(() -> shooter.stop()),
                instant(() -> intake.stop()),
                waitMs(600),
                follow(follower, path8()),
                race(follow(follower, path9()), waitMs(1000)),
                infinite(() -> driveTrain.backMovement())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        driveTrain = new DriveTrain(hardwareMap);
        follower.setPose(start);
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
        return Paths.line(start, toShoot).linear(start, toShoot);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3).
                with(Constants.foresightConfig.maxPathSpeed.at(0.55));
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6).with(Constants.foresightConfig.maxPathSpeed.at(0.65));
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7).with(Constants.foresightConfig.maxPathSpeed.at(0.65));
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8).with(Constants.foresightConfig.maxPathSpeed.at(0.55));
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }
}
