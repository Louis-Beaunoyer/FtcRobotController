package org.firstinspires.ftc.teamcode.utilities;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class Shooter {
    private DcMotorEx Shooter_Motor;
    private CRServo servo;
    private Gamepad gamepad1;
    private Gamepad gamepad2;
    public Shooter(DcMotorEx motor, CRServo servo, Gamepad gamepad1) {
        this.Shooter_Motor = motor;
        this.gamepad1 = gamepad1;
        this.servo = servo;
    }
    public void init() {
        Shooter_Motor.setPower(0);
        servo.setPower(0);
    }
    public void runShooter() {
        if (gamepad1.left_trigger > 0.01) {
            Shooter_Motor.setPower(gamepad1.left_trigger*1.5);
            servo.setPower(1);
        }
        else {
            Shooter_Motor.setPower(0);
            servo.setPower(0);
        }
    }


}
