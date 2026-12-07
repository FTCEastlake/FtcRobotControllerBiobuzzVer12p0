
package org.firstinspires.ftc.teamcode.burrito;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Burrito: Leave Auto", group = "Burrito")
@Disabled
public class BurritoLeaveAuto extends LinearOpMode {

    private BurritoRobot robot;

    @Override
    public void runOpMode() {

        robot = new BurritoRobot(hardwareMap);

        telemetry.addLine("Burrito Leave Auto Ready");
        telemetry.addLine("Press PLAY to leave starting area.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Drive forward
        robot.drive.driveFieldCentric(
                0.8, 0, 0, 0.4
        );

        sleep(1500);

        // Stop
        robot.drive.stop();

        sleep(250);

        telemetry.addLine("Leave Auto Complete!");
        telemetry.update();
    }
}
