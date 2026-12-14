package org.firstinspires.ftc.teamcode.egg;

import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.common.AprilTagAligner;
import org.firstinspires.ftc.teamcode.common.LimelightVision;
import org.firstinspires.ftc.teamcode.common.MecanumDrive;
import org.firstinspires.ftc.teamcode.egg.pedro.Constants;

/**
 * Egg's hardware. Robot-specific constants live here; OpModes construct this in init().
 */
public class EggRobot {

    DcMotorSimple.Direction leftFrontDirection = Constants.drivetrainConfig.frontLeftDirection.get();   // FORWARD
    DcMotorSimple.Direction leftRearDirection = Constants.drivetrainConfig.backLeftDirection.get();     // FORWARD
    DcMotorSimple.Direction rightFrontDirection = Constants.drivetrainConfig.frontRightDirection.get(); // REVERSE
    DcMotorSimple.Direction rightRearDirection = Constants.drivetrainConfig.backRightDirection.get();   // REVERSE

    // Pod offsets and encoder directions come from pedro.Constants.localizerConfig, the single source of truth.
    // Offsets are inches from the tracking center (see FourBarOdometry); localizerConfig sets offsetUnits to INCH.
    public static final double XPOD_OFFSET = Constants.localizerConfig.xPodOffset.get();   // sideways offset of the X (forward) pod, left positive.
    public static final double YPOD_OFFSET = Constants.localizerConfig.yPodOffset.get();   // forward offset of the Y (strafe) pod, forward positive.
    // X counts up driving forward and Y counts up strafing left.
    public static final GoBildaPinpointDriver.EncoderDirection X_ENCODER = Constants.localizerConfig.xPodDirection.get();
    public static final GoBildaPinpointDriver.EncoderDirection Y_ENCODER = Constants.localizerConfig.yPodDirection.get();

    public static final double MAX_SPEED = 1.0;
    public static final boolean USE_LIMELIGHT = true;
    public static final int LIMELIGHT_PIPELINE = 0;
    // AprilTag alignment command directions (see AprilTagAligner.setDirections).
    // Measured on Ham: tag square in front reads yaw -180; sliding left makes X more negative
    // (upside-down camera mirrors X); turning right moves yaw from -180 toward -160.
    public static final boolean ALIGN_REVERSE_FORWARD = false;  // camera faces the drive's back (intake side)
    public static final boolean ALIGN_REVERSE_STRAFE = false;  // camera mirror cancels the drive's reversed strafe
    public static final boolean ALIGN_REVERSE_TURN = false;     // drive turn is mirrored (TeleOp inverts it too)

    public static final boolean USE_PINPOINT_ODOMETRY = true;



    public final MecanumDrive drive;

    public final LimelightVision vision;
    public final AprilTagAligner tagAligner;

    public EggRobot(HardwareMap hardwareMap) {
        if (USE_PINPOINT_ODOMETRY)
        {
            // Uses the Pinpoint odometry instead of Control Hub IMU.
            drive = new MecanumDrive(hardwareMap,
                    XPOD_OFFSET, YPOD_OFFSET, X_ENCODER, Y_ENCODER,
                    leftFrontDirection, leftRearDirection,
                    rightFrontDirection, rightRearDirection, MAX_SPEED);
        }
        else
        {
            // Uses the Control Hub IMU instead of Pinpoint odometry.
            drive = new MecanumDrive(hardwareMap,
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD,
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

            // See the ALIGN_REVERSE_* constants above for why each axis is set the way it is.
            tagAligner.setDirections(ALIGN_REVERSE_FORWARD, ALIGN_REVERSE_STRAFE, ALIGN_REVERSE_TURN);
        }

    }
}
