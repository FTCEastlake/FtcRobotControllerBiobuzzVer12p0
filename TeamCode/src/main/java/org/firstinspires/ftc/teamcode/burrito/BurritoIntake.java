
package org.firstinspires.ftc.teamcode.burrito;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class BurritoIntake {

    private DcMotor intakeMotor;
    private DcMotor intakeMotor_Back;

    // Initialize the intake motor
    public BurritoIntake(HardwareMap hardwareMap) {

        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        intakeMotor_Back = hardwareMap.get(DcMotor.class, "intakeBack");

        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);

        intakeMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );
        intakeMotor_Back.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        intakeMotor.setPower(0);
        intakeMotor_Back.setPower(0);
    }

    // Run intake forward
    public void intakeIn() {
        intakeMotor.setPower(1.0);
        //intakeMotor_Back.setPower(1.0);
    }

    public void backIntakeIn()
    {
        intakeMotor_Back.setPower(1.0);
    }

    // Run intake backward (reverse)
    public void intakeOut() {
        intakeMotor.setPower(-1.0);
        intakeMotor_Back.setPower(-1.0);
    }

    // Stop intake
    public void stop() {
        intakeMotor.setPower(0);
        //intakeMotor_Back.setPower(0);
    }
    public void backIntakeStop()
    {
        intakeMotor_Back.setPower(0);
    }
}
