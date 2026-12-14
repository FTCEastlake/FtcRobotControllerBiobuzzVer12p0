package org.firstinspires.ftc.teamcode.frankenstein;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.common.AprilTagAligner;
import org.firstinspires.ftc.teamcode.common.LimelightVision;
import org.firstinspires.ftc.teamcode.common.MecanumDrive;
import org.firstinspires.ftc.teamcode.frankenstein.pedro.Constants;

/**
 * Frankenstein's hardware. Robot-specific constants live here; OpModes construct this in init().
 */
public class FrankensteinRobot {

    DcMotorSimple.Direction leftFrontDirection = Constants.drivetrainConfig.frontLeftDirection.get();   // REVERSE
    DcMotorSimple.Direction leftRearDirection = Constants.drivetrainConfig.backLeftDirection.get();     // REVERSE
    DcMotorSimple.Direction rightFrontDirection = Constants.drivetrainConfig.frontRightDirection.get(); // FORWARD
    DcMotorSimple.Direction rightRearDirection = Constants.drivetrainConfig.backRightDirection.get();   // FORWARD

    // Pod offsets and encoder directions come from pedro.Constants.localizerConfig, the single source of truth.
    // Offsets are inches from the tracking center (see FourBarOdometry); localizerConfig sets offsetUnits to INCH.
    public static final double XPOD_OFFSET = org.firstinspires.ftc.teamcode.egg.pedro.Constants.localizerConfig.xPodOffset.get();   // sideways offset of the X (forward) pod, left positive.
    public static final double YPOD_OFFSET = org.firstinspires.ftc.teamcode.egg.pedro.Constants.localizerConfig.yPodOffset.get();   // forward offset of the Y (strafe) pod, forward positive.
    // X counts up driving forward and Y counts up strafing left.
    public static final GoBildaPinpointDriver.EncoderDirection X_ENCODER = org.firstinspires.ftc.teamcode.egg.pedro.Constants.localizerConfig.xPodDirection.get();
    public static final GoBildaPinpointDriver.EncoderDirection Y_ENCODER = org.firstinspires.ftc.teamcode.egg.pedro.Constants.localizerConfig.yPodDirection.get();

    public static final double MAX_SPEED = 1.0;

    public static final boolean USE_LIMELIGHT = true;
    public static final int LIMELIGHT_PIPELINE = 0;

    //private static final boolean USE_PINPOINT_ODOMETRY = false;
    private static final boolean USE_PINPOINT_ODOMETRY = false;

    public final MecanumDrive drive;
    public final LimelightVision vision;
    public final AprilTagAligner tagAligner;

    public FrankensteinRobot(HardwareMap hardwareMap) {

        // Initialize the drive system.
        if (USE_PINPOINT_ODOMETRY)
        {
            // Uses the Pinpoint odometry instead of Control Hub IMU.
            drive = new MecanumDrive(hardwareMap, XPOD_OFFSET, YPOD_OFFSET, X_ENCODER, Y_ENCODER,
                    leftFrontDirection, leftRearDirection,
                    rightFrontDirection, rightRearDirection, MAX_SPEED);
        }
        else
        {
            // Uses the Control Hub IMU instead of Pinpoint odometry.
             drive = new MecanumDrive(hardwareMap,
                     RevHubOrientationOnRobot.LogoFacingDirection.UP,
                     RevHubOrientationOnRobot.UsbFacingDirection.FORWARD,
                     leftFrontDirection, leftRearDirection,
                     rightFrontDirection, rightRearDirection, MAX_SPEED);
        }

        // Initialize the vision system.
        vision = USE_LIMELIGHT ? new LimelightVision(hardwareMap, LIMELIGHT_PIPELINE) : null;
        tagAligner = USE_LIMELIGHT ? new AprilTagAligner(drive, vision) : null;

        // Initialize the tag aligner.
        if (USE_LIMELIGHT) {
            // Note: adjust these parameters to tune the tag alignment behavior. The defaults are reasonable.
            double alignToleranceIn = 0.50;         // position tolerance (inches)
            double alignYawToleranceDeg = 0.5;      // yaw tolerance (degrees)    
            double alignPowerPerInch = 0.15;        // drive power per inch of error (default 0.15)
            double alignTurnPowerPerDegree = 0.015; // turn power per degree of yaw error (default 0.015)
            double alignMaxPower = 0.30;            // maximum forward/strafe power (default 0.30)
            double alignMaxTurnPower = 0.25;        // maximum turn power (default 0.25)
            tagAligner.Init(
                    alignToleranceIn, alignYawToleranceDeg, alignPowerPerInch, 
                    alignTurnPowerPerDegree, alignMaxPower, alignMaxTurnPower);
        }
    }
}
