package org.firstinspires.ftc.teamcode.mechanism;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class ColorMechanism {
    NormalizedColorSensor colorSensor;

    public enum DetectedColor {
        RED,
        BLUE,
        YELLOW,
        UNKNOWN
    }

    public void init(HardwareMap hwMap) {
        colorSensor = hwMap.get(NormalizedColorSensor.class, "sensor_color_distance");
        colorSensor.setGain(10);
    }

    public DetectedColor getDetectedColor(Telemetry telemetry) {
        NormalizedRGBA colors = colorSensor.getNormalizedColors(); // return 4 values

        float normRed, normGreen, normBlue;
        normRed = colors.red / colors.alpha;
        normGreen = colors.green / colors.alpha;
        normBlue = colors.blue / colors.alpha;

        telemetry.addData("red", normRed);
        telemetry.addData("blue", normBlue);
        telemetry.addData("green", normGreen);

        // TODO add if statements for specific colors added
        /*
        red, blue, green
        RED = >0.24, <0.1, <0.16
        YELLOW = >0.2, <0.12, >0.36
        BLUE = <0.07, >0.35, <0.13
         */
        if (normRed > 0.24 && normBlue < 0.1 && normGreen < 0.16) {
            return DetectedColor.RED;
        } else if (normRed > 0.2 && normBlue < 0.12 && normGreen > 0.36) {
            return DetectedColor.YELLOW;
        } else if (normRed < 0.07 && normBlue > 0.35 && normGreen < 0.13) {
            return DetectedColor.BLUE;
        } else {
            return DetectedColor.UNKNOWN;
        }
    }
}
