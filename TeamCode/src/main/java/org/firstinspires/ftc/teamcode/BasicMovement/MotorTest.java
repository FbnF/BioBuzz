package org.firstinspires.ftc.teamcode.BasicMovement;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Sensor: MotorTest", group = "Sensor")
public class MotorTest extends LinearOpMode{
    DcMotor motor;
    double power = 0.5;

    @Override
    public void runOpMode() {
        motor = hardwareMap.get(DcMotor.class, "motor");
        waitForStart();

        while (opModeIsActive()) {
            if(gamepad1.dpad_up){
                if (power+0.1 > 1){
                    power = 1;
                }
                else{
                    power += 0.1;
                }
            }
            if(gamepad1.dpad_down){
                if (power-0.1 < 0){
                    power = 0;
                }
                else{
                    power -= 0.1;
                }
            }
            if(gamepad1.a){
                motor.setPower(power);
            }
        }

    }
}
