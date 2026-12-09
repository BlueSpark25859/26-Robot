package org.firstinspires.ftc.teamcode.pedro.auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous(name = "2Lateral_Backstab")
public class BackstabLateral extends LinearOpMode {

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private DriveTrain driveTrain;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(38, 8, 90);
    private final Pose path1 = poseFactory.of(20, 23, 90);
    private final Pose point2 = poseFactory.of(20, 105, 90);
    private final Pose point3Start = poseFactory.of(20, 105, 90);
    private final Pose point3 = poseFactory.of(25, 125, 280);
    private final Pose point4Start = poseFactory.of(25, 125, 280);
    private final Pose point4 = poseFactory.of(0, 110, 0);
    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> shooter.closeGate()),
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                waitMs(8000),
                instant(() -> shooter.start()),
                waitMs(1000),
                race(waitMs(6000), infinite(() -> { //Do non-stop shooting for 6s
                    shooter.start();
                    shooter.openGate();
                    intake.feed();
                })),
                instant(() -> shooter.closeGate()),
                instant(() -> intake.stop()),
                waitMs(1000),
                instant(() -> shooter.stop()),

                follow(follower, path4())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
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

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }
}
