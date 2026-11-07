package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp
public class cambio extends OpMode {
    DcMotor motorSimple;
    DcMotorEx motorEncoder;

    @Override
    public void init() {
        motorSimple = hardwareMap.get(DcMotor.class, "nombreMotorSimple");
        motorEncoder = hardwareMap.get(DcMotorEx.class, "nombreMotorEncoder");

        motorEncoder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {
        if (gamepad1.cross) {
            motorSimple.setPower(1);
        } else {
            motorSimple.setPower(0);
        }
        if (gamepad1.circle) {
            motorEncoder.setVelocity(1200);
        } else {
            motorEncoder.setVelocity(0);
        }



    }
}




