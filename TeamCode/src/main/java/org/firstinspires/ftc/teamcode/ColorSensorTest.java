package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanism.ColorMechanism;

@Disabled
@TeleOp
public class ColorSensorTest extends OpMode {
    ColorMechanism colorMechanism = new ColorMechanism();

    @Override
    public void init() {
        colorMechanism.init(hardwareMap);
    }

    @Override
    public void loop() {
        telemetry.addData("Color", colorMechanism.getDetectedColor(telemetry));
        telemetry.update();
    }
}
