
package org.firstinspires.ftc.teamcode.burrito;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;

public class BurritoShooter {

    public double FlywheelSpeed;

    private DcMotor shooterMotor;
    private CRServo turretServo;

    // Turret rotation speed
    private static final double TURRET_SPEED = 0.5;

    // Initialize shooter and turret
    public BurritoShooter(HardwareMap hardwareMap) {

        // Shooter motor
        shooterMotor = hardwareMap.get(DcMotor.class, "shooter");

        shooterMotor.setDirection(DcMotor.Direction.REVERSE);

        shooterMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        shooterMotor.setPower(0);
        FlywheelSpeed = 0.7;

        // goBILDA Torque Dual Mode Servo
        // Must be configured in continuous rotation mode
        turretServo = hardwareMap.get(CRServo.class, "Aim");

        turretServo.setPower(0);
    }

    // =========================
    // SHOOTER CONTROLS
    // =========================

    public void shooterOn() {
        shooterMotor.setPower(FlywheelSpeed);
    }

    public void unjaminator()
    {
        shooterMotor.setPower(-1);
    }

    public void stop() {
        shooterMotor.setPower(0);
    }

    // =========================
    // TURRET CONTROLS
    // =========================

    // Rotate turret left
    public void rotateTurretLeft() {
        turretServo.setPower(-TURRET_SPEED);
    }

    // Rotate turret right
    public void rotateTurretRight() {
        turretServo.setPower(TURRET_SPEED);
    }

    // Stop turret
    public void stopTurret() {
        turretServo.setPower(0);
    }

    // Set custom turret speed
    public void setTurretSpeed(double speed) {
        FlywheelSpeed = Math.max(0+.0, Math.min(1.0, speed));
    }

    public void addTurretSpeed(double amount)
    {
        setTurretSpeed(FlywheelSpeed + amount);
    }
}
