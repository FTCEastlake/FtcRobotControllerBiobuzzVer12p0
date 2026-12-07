package org.firstinspires.ftc.teamcode.burrito;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.common.FourBarOdometry;


@TeleOp(name = "Burrito: TeleOp", group = "Burrito")
@Disabled
public class BurritoTeleOp extends OpMode {

    private BurritoRobot robot;

    private BurritoIntake intake;
    private BurritoShooter shooter;
    private double maxSpeed = 1.0;

    private double flywheelincrementscale = 0.1;
    private boolean leftBumperWasPressed;

    @Override
    public void init() {
        robot = new BurritoRobot(hardwareMap);
        intake = new BurritoIntake(hardwareMap);
        shooter = new BurritoShooter(hardwareMap);
        telemetry.addLine("Burrito ready. Options resets field heading.");
    }

    // Called repeatedly after you press the Init button, but before you press the Play button on the Driver Station.
    @Override
    public void init_loop() {

        // We're using this loop for testing individual motors.  
        // The driver can press X/Y/A/B (LF/RF/LR/RR) to run each motor at 15% power.
        // All of the wheels should be spinning forward when the X/Y/A/B buttons are pressed.  
        // If any of the wheels are spinning backwards, then the motor direction for that 
        // wheel needs to be reversed in BurritoRobot.java.
        robot.drive.testIndividualMotors(gamepad1);

        // Add other motor/servo tests here if needed, e.g.:
        // robot.arm.testArmMotors(gamepad2);
    }

    // Called one time as soon as you press the Play button on the Driver Station.
    @Override
    public void start() {

        //robot.vision.start();
    }

    // Called repeatedly after you press the Play button on the Driver Station.
    @Override
    public void loop() {
        robot.drive.update();

        //dpad inputs are to change the speed of the flywheel.
        if (gamepad1.dpadUpWasPressed())
        {
            shooter.addTurretSpeed(flywheelincrementscale);
        }
        if (gamepad1.dpadDownWasPressed())
        {
            shooter.addTurretSpeed(-flywheelincrementscale);
        }
        if (gamepad1.right_trigger >= 0.4

        )
        {
            shooter.unjaminator();
            intake.intakeOut();
        }


        // Toggle the drive speed once per left-bumper press.
        boolean leftBumperPressed = gamepad1.left_bumper;
//        if (leftBumperPressed && !leftBumperWasPressed) {
//            maxSpeed = maxSpeed == 1.0 ? 0.5 : maxSpeed == 0.5 ? 0.25 : 1.0;
//        }
        leftBumperWasPressed = leftBumperPressed;





        if (gamepad1.a)
        {
            flywheelincrementscale = 0.05;
        } else {
            flywheelincrementscale = 0.1;
        }


        if (gamepad1.start) {
            robot.drive.resetHeading();
        }

        //scuffed intake

        if (gamepad1.right_bumper)
        {
            intake.intakeIn();
        }
        if (!gamepad1.right_bumper && !(gamepad1.right_trigger >= 0.4))
        {
            intake.stop();
        }

        //scuffed shooter

        if (gamepad1.left_bumper)
        {
            shooter.shooterOn();
            intake.backIntakeIn();
        } else {
            shooter.stop();
            intake.backIntakeStop();
        }

        robot.drive.driveFieldCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                gamepad1.right_stick_x, maxSpeed);

        //flywheel speed display
        telemetry.addData("Flywheel Speed", "%.2f", shooter.FlywheelSpeed);

        telemetry.addData("Max speed", "%.2f", maxSpeed);

        telemetry.addData("Heading (deg)", "%.2f", robot.drive.getHeading(AngleUnit.DEGREES));
        FourBarOdometry odometry = robot.drive.getOdometry();
        if (odometry != null) {
            telemetry.addData("Position (in)", "X %.2f  Y %.2f", odometry.getX(), odometry.getY());
        }
//        Pose2D visionPose = robot.vision.getFieldPose(robot.drive.getHeading(AngleUnit.DEGREES), AngleUnit.DEGREES);
//        if (visionPose != null) {
//            telemetry.addData("Limelight (in)", "X %.2f  Y %.2f",
//                    visionPose.getX(DistanceUnit.INCH), visionPose.getY(DistanceUnit.INCH));
//        } else {
//            telemetry.addData("Limelight", "no tags");
//        }
    }


    @Override
    public void stop() {
        robot.drive.stop();
        //robot.vision.stop();
    }
}
