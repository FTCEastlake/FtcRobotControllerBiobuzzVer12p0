package org.firstinspires.ftc.teamcode.egg;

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

import org.firstinspires.ftc.teamcode.egg.EggRobot;
import org.firstinspires.ftc.teamcode.egg.pedro.Constants;

@Autonomous
@Disabled
public class EggAuto extends OpMode {

    private EggRobot robot;
    private EggIntake intake;
    private EggFlyWheel flywheel;
    private Follower follower;      // note: Follower must be in the Constants.java file
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final ElapsedTime shooterTimer = new ElapsedTime();

    //*************************************************************
    // Creating the poses
    //*************************************************************
    // poses (x, y, heading/degrees)
    private final Pose startPose = poseFactory.of(0, 0, 0);
    private final Pose shootPose1 = poseFactory.of(17.25, 0, 90);
    private final Pose shootPose2 = poseFactory.of(17.25, 39, -180);
    private final Pose shootPose3 = poseFactory.of(0, 39, -90);
    private final Pose parkPose = poseFactory.of(0, 0, 0);
    private Pose currentPosition;   // This will be updated as the robot moves through the routine. Initially, it is set to the startPose in init().

    //*************************************************************
    // Creating the routine
    //*************************************************************
    // Follow the single path from start to park.
    private Command autoRoutine() {
        return sequential(

                MoveTo(shootPose1),
                shoot(),

                MoveTo(shootPose2),
                shoot(),

                MoveTo(shootPose3),
                shoot(),

                MoveTo(parkPose)
        );
    }

    private CommandBuilder MoveTo(Pose nextPosition) {
        Path path = line(currentPosition, nextPosition).linear(currentPosition, nextPosition);
        currentPosition = nextPosition;
        return follow(follower, path);
    }

    // Run the intake and flywheel for 2 seconds, stop them, then wait 3 seconds.
    private Command shoot() {
        return sequential(
                instant(() -> {
                    intake.setOn();
                    intake.setVelocity(150);
                    flywheel.setOn();
                    flywheel.setVelocity(150);
                }),
                waitSeconds(2.0),
                instant(() -> {
                    intake.setOff();
                    flywheel.setOff();
                }),
                waitSeconds(3.0)
        );
    }

    private CommandBuilder waitSeconds(double seconds) {
        return runForDuration(() -> { }, seconds);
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
        robot = new EggRobot(hardwareMap);
        intake = new EggIntake(hardwareMap);
        flywheel = new EggFlyWheel(hardwareMap);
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
        intake.setOff();
        flywheel.setOff();
    }

}
