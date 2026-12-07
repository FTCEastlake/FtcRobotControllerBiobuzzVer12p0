package org.firstinspires.ftc.teamcode.ham;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ham.HamRobot;
import org.firstinspires.ftc.teamcode.ham.pedro.Constants;

@Autonomous
@Disabled
public class HamAuto extends OpMode {

    private HamRobot robot;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final ElapsedTime shooterTimer = new ElapsedTime();

    //*************************************************************
    // Creating the poses
    //*************************************************************
    // poses (x, y, heading/degrees)
    private final Pose startPose = poseFactory.of(0, 0, 0);
    private final Pose shootPose1 = poseFactory.of(40, 0, -90);
    private final Pose shootPose2 = poseFactory.of(40, -15, -180);
    private final Pose shootPose3 = poseFactory.of(0, -15, -270);
    private final Pose parkPose = poseFactory.of(0, 0, 0);
    private Pose currentPosition;   // This will be updated as the robot moves through the routine. Initially, it is set to the startPose in init().


    //*************************************************************
    // Creating the routine
    //*************************************************************
    // Follow the single path from start to park.
    private Command autoRoutine() {
        return sequential(

                MoveTo(shootPose1),
                runForDuration(() -> robot.runShooter(true, 1.0), 3.0),

                MoveTo(shootPose2),
                runForDuration(() -> robot.runShooter(true, 1.0), 3.0),

                MoveTo(shootPose3),
                runForDuration(() -> robot.runShooter(true, 1.0), 3.0),

                MoveTo(parkPose)
        );
    }

    private CommandBuilder MoveTo(Pose nextPosition) {
        Path path = line(currentPosition, nextPosition).linear(currentPosition, nextPosition);
        currentPosition = nextPosition;
        return follow(follower, path);
    }

    private CommandBuilder runForDuration(Runnable execute, double timeoutSeconds) {
        return Command.build()
                .setStart(shooterTimer::reset)
                .setExecute(execute)
                .setDone(() -> shooterTimer.seconds() >= timeoutSeconds);
    }

    @Override
    public void init()      // runs when the OpMode is initialized, but before the Start button is pressed.
    {
        // Reset Ivy and create the follower
        Scheduler.reset();
        robot = new HamRobot(hardwareMap);
        follower = Constants.create(hardwareMap);
        currentPosition = startPose;
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start()
    {
        // Schedule the routine
        schedule(autoRoutine());
    }

    @Override
    public void loop()
    {
        follower.update();
        Scheduler.execute();
        // add your other methods needed in the loop here

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stopShooter();
    }

}
