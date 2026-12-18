package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.mechanism.DcMotor;

@Disabled
@TeleOp

public class IntakeTest extends OpMode {
    private DcMotorEx intake;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
    }

    @Override
    public void loop() {
        intake.setPower(-1.0);
        telemetry.addData("intake speed", (intake.getVelocity() / 145.1) * 60.0);
    }
}
