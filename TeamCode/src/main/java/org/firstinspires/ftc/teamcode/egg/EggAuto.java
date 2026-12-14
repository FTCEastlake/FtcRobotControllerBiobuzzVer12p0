package org.firstinspires.ftc.teamcode.egg;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeDegrees;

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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.egg.EggRobot;
import org.firstinspires.ftc.teamcode.egg.pedro.Constants;

@Autonomous
//@Disabled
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
    private final Pose shootPose1 = poseFactory.of(14.36, 6.55, 2.85);
    private final Pose shootPose2 = poseFactory.of(16.7, 24.4, 2.47);
    private final Pose parkPose = poseFactory.of(1.06, 40.28, 2.38);
    private boolean tagAligned;
    private Pose currentPosition;   // This will be updated as the robot moves through the routine. Initially, it is set to the startPose in init().

    // Camera-relative AprilTag targets {x (in), z (in), yaw (deg)}, same values as EggTeleOp.
    private static final double[] tagPoseLeft = {10.35, 61.1, 11.2};
    private static final double[] tagPoseRight = {0.52, 60.0, -16.2};
    private static final double ALIGN_TOLERANCE = 0.5;   // inches for x/z, degrees for yaw

    //*************************************************************
    // Creating the routine
    //*************************************************************
    // Follow the single path from start to park.
    private Command autoRoutine() {
        return sequential(

                MoveTo(shootPose1),
                alignTo(tagPoseRight),
                shoot(),

                MoveTo(shootPose2),
                alignTo(tagPoseLeft),
                shoot(),

                MoveTo(parkPose)
        );
    }

    private CommandBuilder MoveTo(Pose nextPosition) {
        Path path = line(currentPosition, nextPosition).linear(currentPosition, nextPosition);
        currentPosition = nextPosition;
        return follow(follower, path);
    }

    // Stop the follower so it releases the motors, drive with the Limelight until the tag's
    // x, z and yaw are each within ALIGN_TOLERANCE of the target, then stop the drive.
    private Command alignTo(final double[] target) {
        return sequential(
                instant(() -> follower.stop()),
                Command.build()
                        .setExecute(() -> {
                            Pose3D tagPose = robot.tagAligner.alignToTag(
                                    target[0], target[1], target[2], telemetry);
                            tagAligned = isTagAligned(tagPose, target);
                        })
                        .setStart(() -> tagAligned = false)
                        .setDone(() -> tagAligned),
                instant(() -> robot.drive.stop())
        );
    }

    private boolean isTagAligned(Pose3D tagPose, double[] target) {
        if (tagPose == null) {
            return false;
        }
        Position position = tagPose.getPosition().toUnit(DistanceUnit.INCH);
        double yawError = normalizeDegrees(
                tagPose.getOrientation().getYaw(AngleUnit.DEGREES) - target[2]);
        return Math.abs(position.x - target[0]) <= ALIGN_TOLERANCE
                && Math.abs(position.z - target[1]) <= ALIGN_TOLERANCE
                && Math.abs(yawError) <= ALIGN_TOLERANCE;
    }

    // Hold the robot's current pose, run the intake and flywheel for 2 seconds, stop them,
    // then wait 3 seconds.
    private Command shoot() {
        return sequential(
                instant(() -> {
                    follower.hold(follower.pose());   // read the pose now, when shooting starts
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
        // Start the Limelight, then schedule the routine
        if (robot.vision != null) {
            robot.vision.start();
        }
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
